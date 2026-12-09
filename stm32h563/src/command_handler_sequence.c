/*
 * command_handler_sequence.c — the `sequence` verb (docs/API.md "Timed sequences"): the pod's side of
 * seq_cmd.c. Compile goes to the sequence compiler (seq_port.c), steps run through the normal
 * handlers (command_handler_seq_exec), the clock is TIM5 (seq_clock.c).
 */
#include "command_handler_internal.h"
#include "command_handler.h"
#include "bp_errors.h"
#include "at_driver.h"
#include "bp_json.h"
#include "bp_limits.h"
#include "bp_log.h"
#include "seq_clock.h"
#include "seq_cmd.h"
#include "seq_port.h"
#include "seq_pod.h"
#include "i2c_bus.h"          /* i2c_bus_seq_start: bounded power steps */
#include "can_bus.h"          /* can_seq_tx: bounded can.write */
#include "watchdog.h"
#include "gw_caps.h"
#include "cmd_opcodes.h"

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

static void p_exec(int conn, const char *json, char *reply, size_t cap) { command_handler_seq_exec(conn, json, reply, cap); }
static bool p_gate(int conn, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ return command_handler_seq_gate(conn, verb, json, code, cc, why, wc); }
static uint32_t p_ticks(void) { return seq_clock_ticks(); }
static void p_idle(void)
{
    watchdog_heartbeat(WD_TASK_WORKER, "worker");
    vTaskDelay(pdMS_TO_TICKS(1));
}
static void *p_alloc(size_t n) { return pvPortMalloc(n); }
static void p_free(void *p) { vPortFree(p); }
/* The profile's I/O voltage, if none is set yet (the first LA step would take it, 2 to 4 ms after a boot).
   A profile without la_mv changes nothing here; that step then refuses as it would outside a sequence. */
static void p_before_body(void) { (void)la_voltage_from_profile(); }

/* The run holds the sequence clock and the hw worker runs at the top task priority (below the timer task):
   phase 0 measured steps up to 185 us late under LAN load at the normal priority, none over 0.2 us at the
   top one. The worker still sleeps between deadlines (p_idle), so the network and the watchdog run. */
static UBaseType_t s_prio;
static bool p_clock_acquire(void)
{
    if (!seq_clock_acquire()) return false;
    s_prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);
    return true;
}
static void p_clock_release(void)
{
    seq_clock_release();
    vTaskPrioritySet(NULL, s_prio);
}

/* Split steps: BASEPRI masks every interrupt the RTOS manages (SysTick included: a window is at most
   60 us, the tick waits); faults and anything above configMAX_SYSCALL_INTERRUPT_PRIORITY stay. */
static uint32_t p_mask(void *c) { (void)c; return (uint32_t)portSET_INTERRUPT_MASK_FROM_ISR(); }
static void p_unmask(void *c, uint32_t prev) { (void)c; portCLEAR_INTERRUPT_MASK_FROM_ISR(prev); }
/* The frame's head (frame 0 of a non-FPGA kind, seq_split.h), then its FPGA frames. -2: the head did not start,
   -1: an FPGA write timed out. */
static int p_split_exec(void *c, const seq_frame_t *f)
{
    (void)c;
    unsigned o = 0;
    if (f->kind == SEQ_FK_I2C) {
        if (f->len < 3u || f->b[0] < 2u || i2c_bus_seq_start(f->b[1], f->b + 2, f->b[0] - 1u) != 0) return -2;
        o = 1u + f->b[0];
    } else if (f->kind == SEQ_FK_CAN) {
        if (f->len < 7u || can_seq_tx(f->b + 1, f->b[0]) != 0) return -2;
        o = 1u + f->b[0];
    } else if (f->kind != SEQ_FK_FPGA) return -2;
    return o < f->len ? fpga_seq_write(f->b + o, f->len - o) : 0;
}
static int p_split_poll(void *c, bool stop) { (void)c; return i2c_bus_seq_poll(stop); }
static int p_split_post(void *c, const seq_frame_t *f, double *v, char *why, size_t wc) { (void)c; return seq_pod_post(f, v, why, wc); }
static int p_split_pre(void *c, const seq_frame_t *f, bool undo) { (void)c; return seq_pod_pre(f, undo); }
static int p_cap_facts(void *c, seq_cap_facts_t *f, char *why, size_t wc) { (void)c; return seq_cap_pod_facts(f, why, wc); }
static int p_cap(void *c, int op, seq_cap_t *cp) { (void)c; return seq_cap_pod(op, cp); }
static uint32_t p_link_bit_ns(void *c) { (void)c; return fpga_link_div() * 4u; }   /* SPI1 kernel 250 MHz: 4 ns a divider step */

/* Hard timing (phase 4): the apply pulse on PF15 (signal_engine.c, gateware v70). */
static bool p_hard_avail(void *c) { (void)c; return gw_caps()->strobe && fpga_strobe_init() == 0; }
static int p_hard_arm(void *c, const seq_frame_t *f)
{
    (void)c;
    uint8_t b[SEQ_FRAME_MAX + 1u];
    if (!f) return fpga_strobe_xfer(CMD_STROBE_ARM, NULL, 0, NULL);
    if (f->len + 1u > sizeof(b)) return -1;
    memcpy(b, f->b, f->len);
    b[f->len] = 0;   /* the end of the armed frames */
    return fpga_strobe_xfer(CMD_STROBE_ARM, b, f->len + 1u, NULL);
}
/* At least 2 us ahead: the compare and the DMA are set up in well under that. */
static int p_hard_fire(void *c, uint32_t at) { (void)c; return fpga_strobe_fire(at, 500u); }
static int p_hard_wait(void *c, uint32_t at) { (void)c; return fpga_strobe_done(at, 2500u); }
static int p_hard_status(void *c, uint8_t st[8]) { (void)c; return fpga_strobe_xfer(CMD_STROBE_STATUS, NULL, 8u, st); }

static const seq_ports_t k_ports = {
    .compile = seq_port_compile, .prepare = seq_port_prepare, .result = seq_port_result, .exec = p_exec, .gate = p_gate, .ticks = p_ticks,
    .idle = p_idle, .alloc = p_alloc, .release = p_free, .clock_acquire = p_clock_acquire, .clock_release = p_clock_release,
    .before_body = p_before_body,
    /* split_prep, split_session and wire_profile live in the seqp image: xip_seqp_mod.c sets them around prepare */
    .link_bit_ns = p_link_bit_ns, .mask = p_mask, .unmask = p_unmask, .split_exec = p_split_exec, .split_post = p_split_post,
    .split_poll = p_split_poll, .split_pre = p_split_pre, .cap_facts = p_cap_facts, .cap = p_cap,
    .hard_avail = p_hard_avail, .hard_arm = p_hard_arm, .hard_fire = p_hard_fire, .hard_wait = p_hard_wait, .hard_status = p_hard_status,
};

void seq_poll(void) { seq_cmd_poll(&k_ports); }

static void send_fail(int conn_id, const seq_fail_t *f)
{
    const seq_err_t *e = &f->err;
    switch (f->kind) {
    case SEQ_X_NO_PROGRAM: bp_err_seq_no_program(conn_id); return;
    case SEQ_X_BUSY: bp_err_seq_running(conn_id); return;
    case SEQ_X_GONE: bp_err_seq_result_gone(conn_id, (int32_t)f->run_id); return;
    case SEQ_X_BLOB: bp_err_seq_blob_missing(conn_id); return;
    case SEQ_X_BAD: send_error(conn_id, f->msg); return;
    default: break;
    }
    const int32_t line = e->line, step = e->step;
    switch (e->code) {
    case SEQ_E_SYNTAX: bp_err_seq_compile_error(conn_id, line, e->col, e->msg, e->fix); break;
    case SEQ_E_UNKNOWN_BUILTIN: bp_err_seq_unknown_builtin(conn_id, line, e->msg, e->fix); break;
    case SEQ_E_NOT_YET: bp_err_seq_not_supported_yet(conn_id, line, e->msg); break;
    case SEQ_E_BAD_ARG: bp_err_seq_bad_argument(conn_id, step, line, e->msg, ""); break;
    case SEQ_E_STEP: {
        char m[SEQ_MSG_MAX + 16];
        snprintf(m, sizeof(m), "%s%s%s", e->msg, e->bp[0] ? " " : "", e->bp);
        bp_err_seq_bad_argument(conn_id, step, line, m, e->bp);
        break;
    }
    case SEQ_E_SCHEDULE: bp_err_seq_schedule_conflict(conn_id, step, line, e->other, e->bp, e->msg); break;
    case SEQ_E_LEVEL:
        bp_err_seq_level_not_met(conn_id, step, line, e->other == SEQ_LV_BOUNDED ? "bounded" : "best_effort",
                                 e->res == SEQ_REQ_HARD ? "hard" : "bounded", e->msg);
        break;
    case SEQ_E_CAPTURE: bp_err_seq_capture_unavailable(conn_id, e->bp, e->msg, e->fix); break;
    case SEQ_E_TOO_MANY_STEPS: bp_err_seq_too_many_steps(conn_id, e->msg); break;
    case SEQ_E_NOT_TIMED: bp_err_seq_step_not_timed(conn_id, step, line, e->msg); break;
    case SEQ_E_TIME_BACKWARDS: bp_err_seq_time_backwards(conn_id, step, line, e->msg); break;
    case SEQ_E_TOO_LONG: bp_err_seq_too_long(conn_id, e->msg); break;
    case SEQ_E_TABLE: bp_err_seq_table_mismatch(conn_id); break;
    default: send_error(conn_id, e->msg[0] ? e->msg : "sequence error"); break;
    }
}

void handle_sequence(int conn_id, const char *json)
{
    char *resp = pvPortMalloc(BP_CLOUD_REPLY_MAX);
    if (!resp) { send_error(conn_id, "out of memory"); return; }
    bp_emit_t e;
    bp_emit_init(&e, resp, BP_CLOUD_REPLY_MAX);
    seq_fail_t f;
    if (seq_cmd(&k_ports, conn_id, json, &e, &f) != 0) send_fail(conn_id, &f);
    else if (!bp_emit_ok(&e)) bp_err_reply_too_large(conn_id);
    else {
        LOG_D("[cmd] -> ok  sequence (%u bytes)\n", (unsigned)bp_emit_len(&e));
        if (at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e)) != 0) at_close_connection(conn_id);
    }
    vPortFree(resp);
}
