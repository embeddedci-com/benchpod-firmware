/*
 * command_handler_sequence.c — the `sequence` verb (docs/API.md "Timed sequences"): the pod's side of
 * seq_cmd.c. Compile goes to the sequence compiler (seq_port.c), steps run through the normal
 * handlers (command_handler_seq_exec), the clock is TIM5 (seq_clock.c).
 */
#include "ext_heat.h"
#include "heat_off.h"
#include "command_handler_internal.h"
#include "command_handler.h"
#include "bp_errors.h"
#include "at_driver.h"
#include "bp_json.h"
#include "bp_limits.h"
#include "bp_log.h"
#include "seq_clock.h"
#include "power_profile.h"
#include "stm32h5xx.h"        /* TIM2: the microsecond clock the run checks the counter against */
#include "seq_cmd.h"
#include "sensor_mgr.h"
#include "seq_port.h"
#include "seq_pod.h"
#include "i2c_bus.h"          /* i2c_bus_seq_start: bounded power steps */
#include "can_bus.h"          /* can_seq_tx: bounded can.write */
#include "watchdog.h"
#include "gw_caps.h"
#include "cmd_opcodes.h"
#include "la_pins.h"          /* p_wait_pin */
#include "signal_engine.h"    /* p_uart: the soft UART */
#include "hw_worker.h"        /* hw_worker_serve_light */
#include "cal_data.h"         /* p_dac_code */
#include "dac_limits.h"       /* p_dac_load */
#include "pico_compat.h"      /* time_us_64: a timeline's clock */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "task.h"

static void p_exec(int conn, const char *json, char *reply, size_t cap) { command_handler_seq_exec(conn, json, reply, cap); }
static bool p_gate(int conn, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ return command_handler_seq_gate(conn, verb, json, code, cc, why, wc); }
SEQ_PATH_TEXT static uint32_t p_ticks(void) { return seq_clock_ticks(); }
SEQ_PATH_TEXT static uint32_t p_us(void) { return TIM2->CNT; }   /* the 1 MHz clock (pico_compat), a register: no flash fetch */
static void p_idle(void)
{
    watchdog_heartbeat(WD_TASK_WORKER, "worker");
    vTaskDelay(pdMS_TO_TICKS(1));
}
/* The wake timer (phase 5b): the gaps between the executor's items go to the other tasks. A monitor scope can keep
   the executor inside seq_pump for the whole body: the watchdog hears from it here. */
static void p_sleep_until(uint32_t at)
{
    watchdog_heartbeat(WD_TASK_WORKER, "worker");
    seq_clock_sleep_until(at);
}
/* A reading takes the idle tick's place, like a current read. */
static bool p_supply_poll(void) { return heat_off_poll() || ext_heat_poll(); }
static void *p_alloc(size_t n) { return pvPortMalloc(n); }
static void p_free(void *p) { vPortFree(p); }
/* The profile's I/O voltage, if none is set yet (the first LA step would take it, 2 to 4 ms after a boot).
   A profile without la_mv changes nothing here; that step then refuses as it would outside a sequence. */
/* the hard steps' code into the cache before the body (main's first run after a boot missed step 2 of steps 41 us apart) */
static void p_before_body(void) { (void)la_voltage_from_profile(); seq_clock_warm(); }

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
SEQ_PATH_TEXT static uint32_t p_mask(void *c) { (void)c; return (uint32_t)portSET_INTERRUPT_MASK_FROM_ISR(); }
SEQ_PATH_TEXT static void p_unmask(void *c, uint32_t prev) { (void)c; portCLEAR_INTERRUPT_MASK_FROM_ISR(prev); }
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
    else if ((f->flags & SEQ_FF_READ) && f->len >= 4u && f->b[0] == 3u) {   /* gpio.read: GPIO_GET, full duplex */
        uint8_t rx[2];
        if (fpga_strobe_xfer(f->b[1], NULL, 2u, rx) != 0) return -1;
        seq_pod_levels = (uint16_t)((rx[0] | ((unsigned)rx[1] << 8)) & 0x3FFFu);
        o = 4u;
    }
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
SEQ_PATH_TEXT static int p_hard_arm(void *c, const seq_frame_t *f)
{
    (void)c;
    uint8_t b[SEQ_FRAME_MAX + 1u];
    if (!f) return fpga_strobe_xfer(CMD_STROBE_ARM, NULL, 0, NULL);
    if (f->len + 1u > sizeof(b)) return -1;
    for (unsigned k = 0; k < f->len; k++) b[k] = f->b[k];   /* not memcpy: the copy stays in the path's block */
    b[f->len] = 0;   /* the end of the armed frames */
    return fpga_strobe_xfer(CMD_STROBE_ARM, b, f->len + 1u, NULL);
}
/* The compare is checked after the DMA is enabled: only the request enable follows (a few cycles). */
SEQ_PATH_TEXT static int p_hard_fire(void *c, uint32_t at) { (void)c; return fpga_strobe_fire(at, SEQ_HARD_FIRE_AHEAD_TICKS); }
SEQ_PATH_TEXT static int p_hard_wait(void *c, uint32_t at) { (void)c; return fpga_strobe_done(at, 2500u); }
SEQ_PATH_TEXT static int p_hard_status(void *c, uint8_t st[4]) { (void)c; return fpga_strobe_xfer(CMD_STROBE_STATUS, NULL, 4u, st); }

/* Waits (phase 4): the edge latch, and whether the pod drives a pin (its function, or a GPIO output). */
static int p_hard_edge(void *c, uint8_t cfg) { (void)c; return fpga_strobe_xfer(CMD_STROBE_EDGE, &cfg, 1u, NULL); }
/* v71: an edge set's latch on BUSY (PG1) while STROBE_EDGE bit 6 is set: a GPIO read, no frame to defer the replay */
static bool p_fs_edge_avail(void *c) { (void)c; return gw_caps()->strobe_edge_busy && fpga_strobe_init() == 0; }
static int p_fs_edge_hit(void *c) { (void)c; return signal_engine_busy_line() ? 1 : 0; }
static int p_sensor_param(void *c, const char *inst, const char *param, uint8_t *slot, uint8_t *pidx) { (void)c; return sm_seq_param(inst, param, slot, pidx); }
static int p_sensor_tick(void *c, unsigned n, const uint8_t *slot, const uint8_t *pidx, const double *val) { (void)c; return sm_seq_tick(n, slot, pidx, val); }
static uint32_t p_sensor_cost(void *c) { (void)c; return sm_seq_cost_us(); }
/* A stimulus on a DAC output (5c-2b): the BRAM replay's rate, the calibrated codes, the DAC limits, the load */
static int p_dac_plan(void *c, double *rate, uint16_t *div_wire, uint8_t *sclk) { (void)c; return dac_stim_plan(rate, div_wire, sclk); }
static uint16_t p_dac_code(void *c, int ch, double volts) { (void)c; return dac_code16_for_volts(ch, (float)volts); }
static int p_dac_load(void *c, const char *path, double vmin, double vmax, const uint16_t *codes, unsigned n, char *why, size_t wc)
{
    (void)c;
    const char *lim = dac_limits_check_volts(path, (float)vmin);
    if (!lim) lim = dac_limits_check_volts(path, (float)vmax);
    if (lim) { snprintf(why, wc, "%s", lim); return -1; }
    return dac_stim_load(codes, n) == 0 ? 0 : -2;
}
static int p_wait_pin(void *c, unsigned la) { (void)c; return la_fn_drives(la_pins_fn(la), la_pins_gpio(la)) ? 1 : 0; }

/* bp.uart.wait_for: the soft UART, armed for the wait unless a UART session holds it. As a UART session opens it:
   the pins claimed and RX held high by its pull-up (the DUT's TX floats until its firmware sets the UART up). */
static bool s_seq_uart;
static uart_pins_t s_seq_upins;
static int p_uart(void *c, int op, unsigned rx, unsigned tx, uint32_t baud, uint8_t *buf, size_t cap)
{
    (void)c;
    switch (op) {
    case SEQ_UART_CHECK: return fpga_uart_armed() ? -1 : 0;
    case SEQ_UART_BEGIN: {
        static char err[LA_PINS_ERR_MAX];
        if (!uart_pins_claim(&s_seq_upins, rx, tx, 0, false, err, sizeof(err))) {
            LOG_W("[seq] uart.wait_for: %s\n", err);
            return -1;
        }
        uart_pins_hold_rx(&s_seq_upins);
        if (fpga_uart_config(rx, tx, baud, true) != 0) { uart_pins_release(&s_seq_upins); return -1; }
        s_seq_uart = true;
        return 0;
    }
    case SEQ_UART_READ: return (int)fpga_uart_read(buf, cap);
    default:
        if (s_seq_uart) fpga_uart_disable();
        s_seq_uart = false;
        uart_pins_release(&s_seq_upins);
        return 0;
    }
}

/* bp.can.wait_for: the CAN receive ring (the frames before the wait dropped). */
static int p_can(void *c, int op, uint8_t *buf, size_t cap)
{
    (void)c;
    can_frame_t f;
    if (op == SEQ_UART_BEGIN) {
        can_status_t st;
        (void)can_get_status(&st);
        if (!st.enabled) return -1;
        while (can_rx_pop(&f, 1) > 0) { }
        return 0;
    }
    if (op != SEQ_UART_READ || can_rx_pop(&f, 1) <= 0 || cap < 6u + f.dlc) return 0;
    memcpy(buf, &f.id, 4);   /* little endian */
    buf[4] = f.ext ? 1u : 0u;
    buf[5] = f.dlc;
    memcpy(buf + 6, f.data, f.dlc);
    return 6 + f.dlc;
}

static uint32_t p_heap_free(void) { return (uint32_t)xPortGetFreeHeapSize(); }

/* In RAM, not const: the executor calls through it in its spin loops (seq_cmd.c h_ticks: s.ports->ticks), and a
   flash read of the table took a cache line that the hard steps' code needs (timing.fpga.cache_misses 43 to 51
   between two steps 41 us apart, bench b0573c21). */
static seq_ports_t k_ports = {
    .compile = seq_port_compile, .prepare = seq_port_prepare, .result = seq_port_result, .exec = p_exec, .gate = p_gate, .ticks = p_ticks, .us = p_us,
    .idle = p_idle, .alloc = p_alloc, .release = p_free, .clock_acquire = p_clock_acquire, .clock_release = p_clock_release,
    .before_body = p_before_body,
    /* split_prep, split_session and wire_profile live in the seqp image: xip_seqp_mod.c sets them around prepare */
    .link_bit_ns = p_link_bit_ns, .mask = p_mask, .unmask = p_unmask, .split_exec = p_split_exec, .split_post = p_split_post,
    .split_poll = p_split_poll, .split_pre = p_split_pre, .cap_facts = p_cap_facts, .cap = p_cap,
    .hard_avail = p_hard_avail, .hard_arm = p_hard_arm, .hard_fire = p_hard_fire, .hard_wait = p_hard_wait, .hard_status = p_hard_status,
    .hard_edge = p_hard_edge, .wait_pin = p_wait_pin, .uart = p_uart, .can = p_can,
    .fs_edge_avail = p_fs_edge_avail, .fs_edge_hit = p_fs_edge_hit,
    .sensor_param = p_sensor_param, .sensor_tick = p_sensor_tick, .sensor_cost = p_sensor_cost,
    .dac_plan = p_dac_plan, .dac_code = p_dac_code, .dac_load = p_dac_load,
    .power_start = power_profile_sequence_start, .power_poll = power_profile_sequence_poll, .supply_poll = p_supply_poll, .power_end = power_profile_sequence_end,
    .now_us = time_us_64, .epoch_us = seq_clock_epoch_us, .heap_free = p_heap_free, .tl = seq_port_tl,
    .sleep_until = p_sleep_until, .serve = hw_worker_serve_light, .head_len = hw_worker_head_len, .busy_head = hw_worker_busy_head, .serve_parts = hw_worker_serve_parts, .warm = seq_clock_warm, .misses = seq_clock_misses,
};

bool seq_poll(void) { return seq_cmd_poll(&k_ports); }

/* A seq_err_t's BP code and args, from a table (one bp_err_seq_* call each took more internal flash): the same
   keys, order and values as those functions (errors/catalog.toml). */
enum { SA_STEP = 1, SA_LINE, SA_COL, SA_OTHER, SA_OLINE, SA_MSG, SA_FIX, SA_BP, SA_NONE, SA_LEVEL, SA_REQ, SA_STEPMSG, SA_TASK, SA_OTASK };
enum { SK_STEP, SK_LINE, SK_COL, SK_OTHER, SK_MESSAGE, SK_NAME, SK_DETAIL, SK_FIX, SK_GATE, SK_RESOURCE, SK_LEVEL, SK_REQUIRED, SK_REASON,
       SK_TASK, SK_OTHER_TASK, SK_OTHER_LINE };
static const char *const k_sa_keys[] = { "step", "line", "col", "other", "message", "name", "detail", "fix", "gate_code", "resource",
                                         "level", "required", "reason", "task", "other_task", "other_line" };
#define SA(k, v) (uint8_t)((SK_##k) << 4 | (SA_##v))
static const struct { uint8_t e, bp, a[BP_ERR_ARGS_MAX]; } k_sa[] = {
    { SEQ_E_SYNTAX, BP_E_SEQ_COMPILE_ERROR, { SA(LINE, LINE), SA(COL, COL), SA(MESSAGE, MSG), SA(FIX, FIX) } },
    { SEQ_E_UNKNOWN_BUILTIN, BP_E_SEQ_UNKNOWN_BUILTIN, { SA(LINE, LINE), SA(NAME, MSG), SA(DETAIL, FIX) } },
    { SEQ_E_NOT_YET, BP_E_SEQ_NOT_SUPPORTED_YET, { SA(LINE, LINE), SA(DETAIL, MSG) } },
    { SEQ_E_BAD_ARG, BP_E_SEQ_BAD_ARGUMENT, { SA(STEP, STEP), SA(LINE, LINE), SA(DETAIL, MSG), SA(GATE, NONE) } },
    { SEQ_E_STEP, BP_E_SEQ_BAD_ARGUMENT, { SA(STEP, STEP), SA(LINE, LINE), SA(DETAIL, STEPMSG), SA(GATE, BP) } },
    { SEQ_E_SCHEDULE, BP_E_SEQ_SCHEDULE_CONFLICT, { SA(STEP, STEP), SA(LINE, LINE), SA(OTHER, OTHER), SA(RESOURCE, BP), SA(DETAIL, MSG) } },
    { SEQ_E_LEVEL, BP_E_SEQ_LEVEL_NOT_MET, { SA(STEP, STEP), SA(LINE, LINE), SA(LEVEL, LEVEL), SA(REQUIRED, REQ), SA(DETAIL, MSG) } },
    { SEQ_E_CAPTURE, BP_E_SEQ_CAPTURE_UNAVAILABLE, { SA(REASON, BP), SA(DETAIL, MSG), SA(FIX, FIX) } },
    { SEQ_E_WAIT, BP_E_SEQ_WAIT_UNAVAILABLE, { SA(STEP, STEP), SA(LINE, LINE), SA(REASON, BP), SA(DETAIL, MSG), SA(FIX, FIX) } },
    { SEQ_E_MONITOR, BP_E_SEQ_MONITOR_UNAVAILABLE, { SA(STEP, STEP), SA(LINE, LINE), SA(REASON, BP), SA(DETAIL, MSG), SA(FIX, FIX) } },
    { SEQ_E_FSET, BP_E_SEQ_FAULT_SET_UNAVAILABLE, { SA(STEP, STEP), SA(LINE, LINE), SA(REASON, BP), SA(DETAIL, MSG), SA(FIX, FIX) } },
    { SEQ_E_STIM, BP_E_SEQ_STIMULUS_UNAVAILABLE, { SA(STEP, STEP), SA(LINE, LINE), SA(REASON, BP), SA(DETAIL, MSG), SA(FIX, FIX) } },
    { SEQ_E_RESOURCE, BP_E_SEQ_RESOURCE_SHARED, { SA(STEP, STEP), SA(LINE, LINE), SA(TASK, TASK), SA(RESOURCE, BP), SA(OTHER, OTHER), SA(OTHER_TASK, OTASK),
                                                  SA(OTHER_LINE, OLINE), SA(FIX, FIX) } },
    { SEQ_E_TOO_MANY_STEPS, BP_E_SEQ_TOO_MANY_STEPS, { SA(LINE, LINE), SA(DETAIL, MSG), SA(FIX, FIX) } },
    { SEQ_E_NOT_TIMED, BP_E_SEQ_STEP_NOT_TIMED, { SA(STEP, STEP), SA(LINE, LINE), SA(NAME, MSG) } },
    { SEQ_E_TIME_BACKWARDS, BP_E_SEQ_TIME_BACKWARDS, { SA(STEP, STEP), SA(LINE, LINE), SA(DETAIL, MSG) } },
    { SEQ_E_TOO_LONG, BP_E_SEQ_TOO_LONG, { SA(DETAIL, MSG) } },
    { SEQ_E_TABLE, BP_E_SEQ_TABLE_MISMATCH, { 0 } },
};
#undef SA

static void send_fail(int conn_id, const seq_fail_t *f)
{
    const seq_err_t *e = &f->err;
    switch (f->kind) {
    case SEQ_X_NO_PROGRAM: bp_err_seq_no_program(conn_id); return;
    case SEQ_X_BUSY: bp_err_seq_running(conn_id); return;
    case SEQ_X_GONE: bp_err_seq_result_gone(conn_id, (int32_t)f->run_id); return;
    case SEQ_X_BLOB: bp_err_seq_blob_missing(conn_id); return;
    case SEQ_X_BAD: send_error(conn_id, f->msg); return;
    case SEQ_X_BUS: bp_err_storage_bus_busy(conn_id, f->msg); return;   /* another client's capture, upload or output */
    case SEQ_X_TL_OPT: bp_err_seq_timeline_option(conn_id, e->bp, f->msg); return;
    default: break;
    }
    if (e->code >= SEQ_E_TL_STOPPED && e->code <= SEQ_E_TL_FULL) {   /* a timeline's (the table's keys are 4 bits, all used) */
        const unsigned k = (unsigned)(e->code - SEQ_E_TL_STOPPED);
        bp_err_arg_t a[2] = { { .key = k == 0 ? "reason" : k == 1 ? "n" : "free", .is_str = k == 0, .s = e->msg, .i = f->tl_a },
                              { .key = "expected", .i = f->tl_b } };
        bp_error_send(conn_id, k == 0 ? BP_E_SEQ_TIMELINE_STOPPED : k == 1 ? BP_E_SEQ_TIMELINE_GAP : BP_E_SEQ_TIMELINE_FULL, a, k == 1 ? 2u : 1u);
        return;
    }
    unsigned t = 0;
    while (t < sizeof(k_sa) / sizeof(k_sa[0]) && k_sa[t].e != e->code) t++;
    if (t == sizeof(k_sa) / sizeof(k_sa[0])) { send_error(conn_id, e->msg[0] ? e->msg : "sequence error"); return; }
    char m[SEQ_MSG_MAX + 16];
    bp_err_arg_t a[BP_ERR_ARGS_MAX];
    size_t n = 0;
    for (; n < BP_ERR_ARGS_MAX && k_sa[t].a[n]; n++) {
        const unsigned v = k_sa[t].a[n] & 0x0Fu;
        bp_err_arg_t *x = &a[n];
        x->key = k_sa_keys[k_sa[t].a[n] >> 4];
        x->is_str = v >= SA_MSG;
        x->s = NULL;
        x->i = v == SA_STEP ? (f->tl_n ? f->tl_a : e->step) : v == SA_LINE ? e->line : v == SA_COL ? e->col : v == SA_OTHER ? e->other : v == SA_OLINE ? e->oline : 0;
        switch (v) {
        case SA_MSG: x->s = e->msg; break;
        case SA_FIX: x->s = e->fix; break;
        case SA_BP: x->s = e->bp; break;
        case SA_NONE: x->s = ""; break;
        case SA_LEVEL: x->s = e->other == SEQ_LV_BOUNDED ? "bounded" : "best_effort"; break;
        case SA_REQ: x->s = e->res == SEQ_REQ_HARD ? "hard" : "bounded"; break;
        case SA_TASK: x->s = e->task; break;
        case SA_OTASK: x->s = e->otask; break;
        case SA_STEPMSG: snprintf(m, sizeof(m), "%s%s%s", e->msg, e->bp[0] ? " " : "", e->bp); x->s = m; break;
        default: break;
        }
    }
    bp_error_send(conn_id, (bp_errcode_t)k_sa[t].bp, n ? a : NULL, n);
}

#ifndef BENCHPOD_RELEASE
/* Development builds only: {"cmd":"sequence","op":"probe_hard","la":N,"n":4}. Where does a GPIO_SET land, on the
   FPGA's counter, when it is written over the link (the bounded path) and when it is armed and strobed (the hard
   path)? The edge latch (STROBE_EDGE) timestamps the pin's rising edge; unarmed strobe edges map the counter to
   TIM5. Each result: the pin edge minus the write's issue tick (bounded) or minus the strobe tick (hard), in ns,
   next to the models. Both include the edge latch's synchronizer (2 to 3 clocks) and minus the strobe path's
   own delay (the DMA, the line, its synchronizer), so the models' difference is what to compare. Drives LA<la>.
   "link": fpga_seq_write of 1, 2, 4 and 8 GPIO_SETs (the pin low) in one chip select, the fastest of 4 each:
   entry to CSTART, CSTART to EOT, EOT to the return. The per-byte slope against the constant part tells a slow
   bit (or a gap between bytes) from a slow start. Each bounded run gives the same split for its write. */
static uint32_t pr_now(void) { return seq_clock_ticks(); }
static void pr_spin_to(uint32_t at) { while ((int32_t)(pr_now() - at) < 0) { } }
static int pr_status(uint8_t st[4]) { return fpga_strobe_xfer(CMD_STROBE_STATUS, NULL, 4u, st); }
/* an unarmed edge 4 us ahead: its tick and the counter (raw 16 bits) */
static int pr_sync(uint32_t *tick, uint32_t *ts)
{
    const uint32_t at = pr_now() + 1000u;
    if (fpga_strobe_fire(at, SEQ_HARD_FIRE_AHEAD_TICKS) != 0) return -1;
    int w;
    while ((w = fpga_strobe_done(at, 2500u)) == 0) { }
    uint8_t st[4];
    if (w < 0 || pr_status(st) != 0 || !(st[0] & 0x01u)) return -2;
    *tick = at; *ts = (uint32_t)st[2] | (uint32_t)st[3] << 8;
    return 0;
}
static int pr_gpio(unsigned wire, unsigned level)
{
    const uint8_t fr[4] = { 3u, CMD_GPIO_SET, (uint8_t)wire, (uint8_t)level };
    const uint32_t m = p_mask(NULL);
    const int rc = fpga_seq_write(fr, sizeof(fr));
    p_unmask(NULL, m);
    return rc;
}
/* the TIM5 tick of an event timestamped ts_ev, from a sync edge after it (the nominal ratio: 30 us, < 2 ns off) */
static int32_t pr_at(uint32_t sync_tick, uint32_t sync_ts, uint32_t ts_ev)
{
    const int16_t d = (int16_t)(uint16_t)(sync_ts - ts_ev);
    return (int32_t)(sync_tick - (uint32_t)((double)d * (double)SEQ_TICKS_PER_S / (double)SEQ_HARD_CLK_HZ + 0.5));
}
static int probe_hard(const char *json, bp_emit_t *e)
{
    char v[16];
    const long la = bp_json_get(json, "la", v, sizeof(v)) ? strtol(v, NULL, 10) : 0;
    long n = bp_json_get(json, "n", v, sizeof(v)) ? strtol(v, NULL, 10) : 4;
    if (la < 1 || la > 14) return -1;
    if (n < 1) n = 1;
    if (n > 16) n = 16;
    if (!gw_caps()->strobe || fpga_strobe_init() != 0) return -2;
    p_before_body();
    if (!p_clock_acquire()) return -3;
    const unsigned w = (unsigned)la - 1u;
    const uint8_t edge_on = (uint8_t)(w | 0x10u), edge_off = 0u;
    /* one GPIO_SET frame; the models as seq_frame_cost and seq_hard_lat_hclk give them (those live in the
       planner's XIP image, not callable from here) */
    const uint8_t fb[4] = { 3u, CMD_GPIO_SET, (uint8_t)w, 1u };
    const unsigned flen = sizeof(fb);
    const uint32_t lat_ns = SEQ_FPGA_SETUP_NS + 8u * 3u * fpga_link_div() * 4u + SEQ_FPGA_DECODE_NS;
    const uint32_t hlat_ns = (uint32_t)((2u * 3u * SEQ_HARD_P + SEQ_HARD_DECODE_HCLK) * 1000000000ull / (2ull * SEQ_HARD_CLK_HZ));
    bp_emit(e, "{\"status\":\"ok\",\"data\":{\"la\":%ld,\"bounded_model_ns\":%lu,\"hard_model_ns\":%lu,\"link_div\":%u,\"link\":[",
            la, (unsigned long)lat_ns, (unsigned long)hlat_ns, fpga_link_div());
    int err = 0;
    for (unsigned k = 1u; k <= 8u && !err; k *= 2u) {
        uint8_t lf[25];
        lf[0] = (uint8_t)(3u * k);
        for (unsigned j = 0; j < k; j++) { lf[1u + 3u * j] = CMD_GPIO_SET; lf[2u + 3u * j] = (uint8_t)w; lf[3u + 3u * j] = 0u; }
        uint32_t best[4] = { UINT32_MAX, 0, 0, 0 };
        for (unsigned rep = 0; rep < 4u; rep++) {
            const uint32_t m = p_mask(NULL);
            const uint32_t t_in = pr_now();
            const int wr = fpga_seq_write(lf, 1u + 3u * k);
            const uint32_t t_out = pr_now();
            p_unmask(NULL, m);
            if (wr) { err = 10; break; }
            if (t_out - t_in < best[0]) {
                best[0] = t_out - t_in;
                best[1] = fpga_seq_w_stamp[1] - t_in;
                best[2] = fpga_seq_w_stamp[2] - fpga_seq_w_stamp[1];
                best[3] = t_out - fpga_seq_w_stamp[2];
            }
            pr_spin_to(pr_now() + 2500u);
        }
        bp_emit(e, "%s{\"bytes\":%u,\"write_ns\":%lu,\"start_ns\":%lu,\"wire_ns\":%lu,\"tail_ns\":%lu}", k > 1u ? "," : "", 3u * k,
                (unsigned long)best[0] * 4ul, (unsigned long)best[1] * 4ul, (unsigned long)best[2] * 4ul, (unsigned long)best[3] * 4ul);
    }
    bp_emit(e, "],\"runs\":[");
    for (long i = 0; i < n && !err; i++) {
        uint32_t tk, ts, ts_ev;
        uint8_t st[4];
        /* bounded: the pin low, the latch on, the write at a known tick */
        if (pr_gpio(w, 0) || fpga_strobe_xfer(CMD_STROBE_ARM, NULL, 0, NULL) || pr_status(st)) { err = 1; break; }
        if (fpga_strobe_xfer(CMD_STROBE_EDGE, &edge_on, 1u, NULL)) { err = 2; break; }
        uint32_t b = pr_now() + 2500u;
        uint32_t m = p_mask(NULL);
        pr_spin_to(b);
        const int wr = fpga_seq_write(fb, flen);
        const uint32_t b_end = pr_now();
        p_unmask(NULL, m);
        const uint32_t b_cs = fpga_seq_w_stamp[1], b_eot = fpga_seq_w_stamp[2];
        pr_spin_to(pr_now() + 2500u);
        if (wr || pr_status(st) || !(st[0] & 0x20u)) { err = 3; break; }
        ts_ev = (uint32_t)st[2] | (uint32_t)st[3] << 8;
        if (pr_sync(&tk, &ts)) { err = 4; break; }
        const int32_t pin_b = pr_at(tk, ts, ts_ev);
        /* hard: the pin low, the latch on, the frame armed, the strobe at a known tick */
        if (pr_gpio(w, 0) || fpga_strobe_xfer(CMD_STROBE_EDGE, &edge_on, 1u, NULL)) { err = 5; break; }
        uint8_t arm[5];
        memcpy(arm, fb, flen); arm[flen] = 0;
        const uint32_t a0 = pr_now();
        if (fpga_strobe_xfer(CMD_STROBE_ARM, arm, flen + 1u, NULL)) { err = 6; break; }
        const uint32_t a1 = pr_now();
        const uint32_t fire = a1 + 2500u;
        if (fpga_strobe_fire(fire, SEQ_HARD_FIRE_AHEAD_TICKS)) { err = 7; break; }
        const uint32_t f1 = pr_now();
        int wt;
        while ((wt = fpga_strobe_done(fire, 2500u)) == 0) { }
        pr_spin_to(pr_now() + 2500u);
        const uint32_t s0 = pr_now();
        if (wt < 0 || pr_status(st) || !(st[0] & 0x20u)) { err = 8; break; }
        const uint32_t s1 = pr_now();
        ts_ev = (uint32_t)st[2] | (uint32_t)st[3] << 8;
        if (pr_sync(&tk, &ts)) { err = 9; break; }
        const int32_t pin_h = pr_at(tk, ts, ts_ev);
        bp_emit(e, "%s{\"bounded_ns\":%ld,\"bounded_write_ns\":%lu,\"bounded_start_ns\":%lu,\"bounded_wire_ns\":%lu,\"pin_after_cstart_ns\":%ld,"
                "\"hard_ns\":%ld,\"arm_ns\":%lu,\"fire_setup_ns\":%lu,\"status_ns\":%lu}",
                i ? "," : "", (long)(pin_b - (int32_t)b) * 4L, (unsigned long)(b_end - b) * 4ul, (unsigned long)(b_cs - b) * 4ul,
                (unsigned long)(b_eot - b_cs) * 4ul, (long)(pin_b - (int32_t)b_cs) * 4L, (long)(pin_h - (int32_t)fire) * 4L,
                (unsigned long)(a1 - a0) * 4ul, (unsigned long)(f1 - a1) * 4ul, (unsigned long)(s1 - s0) * 4ul);
    }
    (void)fpga_strobe_xfer(CMD_STROBE_EDGE, &edge_off, 1u, NULL);
    (void)fpga_strobe_xfer(CMD_STROBE_ARM, NULL, 0, NULL);
    (void)pr_gpio(w, 0);
    p_clock_release();
    bp_emit(e, "],\"error\":%d}}\n", err);   /* the reply's line ends it (no newline: the client waited for its timeout) */
    return 0;
}
#endif

void handle_sequence(int conn_id, const char *json)
{
#ifndef BENCHPOD_RELEASE
    {
        char op[16];
        if (bp_json_get(json, "op", op, sizeof(op)) && !strcmp(op, "probe_hard")) {
            char *out = pvPortMalloc(4096);   /* n = 16 runs and the link sweep (USB or LAN; not over the cloud) */
            if (!out) { send_error(conn_id, "out of memory"); return; }
            bp_emit_t pe;
            bp_emit_init(&pe, out, 4096);
            const int rc = probe_hard(json, &pe);
            if (rc == 0 && bp_emit_ok(&pe)) { if (at_send_data(conn_id, (const uint8_t *)out, bp_emit_len(&pe)) != 0) at_close_connection(conn_id); }
            else send_error(conn_id, rc == -1 ? "probe_hard: la 1..14" : rc == -2 ? "probe_hard: no strobe (gateware < 70)" :
                                     rc == -3 ? "probe_hard: a sequence runs" : "probe_hard: reply too large");
            vPortFree(out);
            return;
        }
    }
#endif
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
