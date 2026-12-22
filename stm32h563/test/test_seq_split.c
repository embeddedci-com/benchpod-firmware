/*
 * test_seq_split.c: timed sequences, phase 2 (split steps), on the real pin handlers.
 *
 *   - the frame prepare builds for a gpio / la_step step is byte for byte what the handler writes to the
 *     FPGA (fake SPI: fpga_la_set / fpga_la_step record their frames), and the post step leaves the pin
 *     table exactly as the handler does; prepare itself changes nothing;
 *   - refusals carry the handler's code;
 *   - the schedule check: link conflicts, the guard, the window cap, the stepper, allow_overlap;
 *   - require="bounded" names the step and line; "hard" is refused;
 *   - trigger_out (the builtin and the run option) and mark_steps frames;
 *   - the result's level / effect_us / masked_ns / timing fields, a late step's timing fault;
 *   - after a run, a later unsplit la_pins read sees what the split steps did.
 *
 * Real code: seq_prep/seq_run/seq_result/seq_split, seq_split_pod.c + seq_pod.c (the pod's split), the
 * pin handlers (command_handler_pins.c), la_pins.c, the pull layer. Fakes: the FPGA, the clock, the board.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "command_handler_internal.h"
#include "board_caps.h"
#include "board_rev.h"
#include "i2c_bus.h"
#include "la_pull.h"
#include "la_pull_auto.h"
#include "la_pins.h"
#include "signal_engine.h"
#include "la_io.h"
#include "la_rate.h"
#include "pull_exp.h"
#include "vref_out.h"
#include "bp_errors.h"
#include "cmd_opcodes.h"
#include "seq_cmd.h"
#include "stm32h5xx_hal.h"   /* shim_pull */
#include "seq_run.h"
#include "seq_pod.h"
#include "seq_tl.h"
#include "seq_builtins.h"
#include "dac_quad.h"
#include "cal_data.h"
#include "target_power.h"
#include "can_bus.h"
#include "can_timing.h"
#include "i2c_txn.h"
#include "sensor_mgr.h"

static int checks, fails;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- fakes: the reply path (as test_ch_pins.c) ------------------------------------------ */
static char g_reply[4096];
static int  g_code;
void (send_ok_str)(int c, const char *p) { (void)c; g_code = 0; snprintf(g_reply, sizeof(g_reply), "{\"status\":\"ok\",\"data\":%s}", p); }
void bp_error_send(int c, bp_errcode_t code, const bp_err_arg_t *args, size_t n) {
    (void)c;
    g_code = (int)code;
    char t[256];
    bp_err_render(t, sizeof(t), code, args, n);
    snprintf(g_reply, sizeof(g_reply), "{\"status\":\"error\",\"code\":\"BP%04u\",\"message\":\"%s\"}", (unsigned)code, t);
}
void send_error(int c, const char *m) {
    bp_errcode_t code; size_t n;
    const bp_err_arg_t *a = bp_err_noted(m, &code, &n);
    if (a) { bp_error_send(c, code, a, n); return; }
    g_code = 0;
    snprintf(g_reply, sizeof(g_reply), "{\"status\":\"error\",\"message\":\"%s\"}", m);
}
int  at_send_data(int c, const uint8_t *b, size_t n) {
    (void)c; size_t k = n < sizeof(g_reply) - 1 ? n : sizeof(g_reply) - 1;
    memcpy(g_reply, b, k); g_reply[k] = 0; return 0;
}
int  at_close_connection(int c) { (void)c; return 0; }
bool require_la_voltage(int c) { (void)c; return true; }
static bool g_voltage_ok = true;
bool la_voltage_from_profile(void) { return g_voltage_ok; }
static uint64_t g_time_us;
uint64_t time_us_64(void) { return g_time_us; }

/* ---- fakes: the FPGA, recording each SPI frame as [n][bytes] ------------------------------ */
static uint8_t  g_wire[2048];
static unsigned g_wn;
static bool     g_busy;
static void wire(const uint8_t *b, unsigned n) {
    if (g_wn + 1u + n > sizeof(g_wire)) return;
    g_wire[g_wn++] = (uint8_t)n;
    memcpy(g_wire + g_wn, b, n);
    g_wn += n;
}
uint8_t signal_engine_fpga_version(void) { return 59; }
uint8_t signal_engine_fpga_features_cached(void) { return 0; }
int  fpga_la_set(unsigned ch, int mode) {
    const uint8_t b[3] = { CMD_GPIO_SET, (uint8_t)(ch - 1u), (uint8_t)mode };
    wire(b, 3);
    return 0;
}
int  fpga_la_step(unsigned ch, uint32_t steps, uint32_t delay_us) {   /* signal_engine.c's encoding */
    const uint16_t w = step_delay_wire(delay_us, 59);
    const uint8_t b[6] = { CMD_GPIO_STEP, (uint8_t)(ch - 1u), (uint8_t)steps, (uint8_t)(steps >> 8), (uint8_t)w, (uint8_t)(w >> 8) };
    wire(b, 6);
    g_busy = true;
    return 0;
}
bool fpga_la_step_busy(void) { return g_busy; }
int  fpga_gpio_get(uint16_t *levels) { *levels = 0; return 0; }

/* ---- fakes: the board (3.3 V, a board before digital v4) -------------------------------- */
static int  g_vccio = LA_VCCIO_3V3, g_io = LA_VCCIO_3V3;
int  la_vccio_get_mv(void) { return g_vccio; }
int  la_io_get_mv(void) { return g_io; }
int  la_vccio_set_mv(int mv) { g_vccio = g_io = mv; return 0; }
int  la_vccio_status_pin(void) { return 1; }
int  la_vccio_readback_mv(void) { return 3290; }
GPIO_TypeDef shim_gpiog;
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint32_t pin, GPIO_PinState st) { (void)port; (void)pin; (void)st; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) { (void)port; (void)init; }
void HAL_Delay(uint32_t ms) { (void)ms; }
/* ---- fakes: I2C1 behind i2c_bus (the real tca9554.c and target_power.c on top): the power expander's
   register file, its writes recorded as [reg][val] ------------------------------------------------- */
static uint8_t  g_pwr_regs[4] = { 0, 0, 0, 0x7E };
static uint8_t  g_i2cw[64];
static unsigned g_i2cn;
static bool g_fail_pwr_write;
int  i2c_bus_write(uint8_t addr, const uint8_t *buf, size_t len) {
    if (addr == I2C_ADDR_TCA9554_PWR && len == 2) {
        if (g_fail_pwr_write) return -1;
        g_pwr_regs[buf[0] & 3u] = buf[1];
        if (g_i2cn + 2u <= sizeof(g_i2cw)) { g_i2cw[g_i2cn++] = buf[0]; g_i2cw[g_i2cn++] = buf[1]; }
    }
    return 0;
}
int  i2c_bus_write_read(uint8_t addr, const uint8_t *w, size_t wl, uint8_t *rb, size_t rl) {
    if (addr == I2C_ADDR_TCA9554_PWR && wl == 1 && rl == 1) rb[0] = g_pwr_regs[w[0] & 3u];
    else if (rl) memset(rb, 0, rl);
    return 0;
}
/* ---- fakes: a bounded adc_read's capture (command_handler_analog.c, signal_engine.c) ---- */
static int  g_adc_armed, g_adc_posts, g_adc_mv = 1250, g_adc_be_mv = 1300;
static bool g_adc_off, g_adc_busy, g_adc_bad;
unsigned adc_seq_frame(uint8_t out[12]) {
    if (g_adc_off) return 0;
    static const uint8_t f[12] = { 11, 0x31, 16, 0, 0, 0x3C, 0, 0, 0, 0, 0, 0 };
    memcpy(out, f, sizeof(f));
    return 12;
}
int  adc_read_seq_pre(void) { if (g_adc_busy) return -1; g_adc_armed++; return 0; }
void adc_read_seq_undo(void) { g_adc_armed--; }
int  adc_read_seq_post(int path, double *mv, char *why, size_t wc) {
    g_adc_posts++;
    g_adc_armed--;
    if (g_adc_bad) { snprintf(why, wc, "adc_read: input not settled on %s", analog_path_name((analog_path_t)path)); return -1; }
    *mv = g_adc_mv;
    return 0;
}
/* ---- fakes: the bus engine's sessions and the handlers' tails (command_handler_spi.c / _i2c.c) ---- */
static bool g_spi_armed, g_i2c_armed, g_cs_held, g_bus_fail;
static int  g_spi_posts, g_i2c_posts, g_bus_n, g_cs_low;
bool fpga_spi_armed(void) { return g_spi_armed; }
bool fpga_i2c_armed(void) { return g_i2c_armed; }
void fpga_spi_cs(bool a) { if (!a) g_cs_low = 0; }
bool spi_seq_cs_held(void) { return g_cs_held; }
uint32_t spi_seq_hz(void) { return 1000000u; }
unsigned i2c_seq_half(void) { return 120u; }   /* 100 kHz */
int spi_seq_post(unsigned n, char *why, size_t wc) { g_spi_posts++; g_bus_n = (int)n; if (g_bus_fail) { snprintf(why, wc, "spi transfer failed"); return -1; } return 0; }
int i2c_seq_post(unsigned nw, char *why, size_t wc) { g_i2c_posts++; g_bus_n = (int)nw; if (g_bus_fail) { snprintf(why, wc, "i2c transfer failed"); return -1; } return 0; }
static int g_prof_cleared;
void target_power_rail_profile_clear(int efuse) { g_prof_cleared = efuse; }
bool vref_out_present(void) { return board_caps()->vref_out; }
bool vref_out_rail_up(void) { return true; }
int  vref_out_last_mv(void) { return 3300; }
int  vref_out_measure_mv(void) { return 3300; }
vref_src_t vref_out_source(void) { return VREF_SRC_BANK; }
int  la_io_set_vref_dut(void) { return 0; }
int  la_io_set_vref_pod(void) { return 0; }
void la_io_restore(int io_mv) { g_vccio = g_io = io_mv; }
void vref_out_set_rail_hook(void (*hook)(bool up)) { (void)hook; }
void vref_out_emit(bp_emit_t *e) { bp_emit(e, "\"vref_out\":{\"mv\":3300}"); }

/* ---- fakes: the analog module (DAC8554, signal_engine.c / i2c_bus.c state) ----------------- */
static analog_path_t g_path = ANALOG_PATH_DAC_5V;
static int  g_qch = DAC_QUAD_B, g_hold_ready, g_note_ch = -9, g_status_reads;
static uint16_t g_note_code;
static adc_range_t g_range = ADC_RANGE_NORMAL;
analog_path_t analog_path_get(void) { return g_path; }
static uint32_t g_settle_left;   /* analog_path_settle_ms: the route moved this long less than 20 ms before */
uint32_t analog_path_settle_ms(void) { return g_settle_left; }
int  dac_quad_channel(void) { return g_qch; }
int  dac_quad_hold_ready(bool idle_known) { if (!idle_known) g_status_reads++; return (g_hold_ready == 3 && idle_known) ? 0 : g_hold_ready; }
void dac_quad_hold_note(int ch, uint16_t code) { g_note_ch = ch; g_note_code = code; }
static int g_stream_ch = -9;
void dac_quad_stream_note(int ch) { g_stream_ch = ch; }
adc_range_t adc_range_get(void) { return g_range; }
/* What handle_dac_out writes with the path already routed: dac_set_constant16 -> dac_quad_hold -> dac_quad_write
   -> fpga_dac_ctrl(0x02, dac_quad_ctrl(ch), code), one spi_cmd_write (signal_engine.c). */
static void dac_handler_frame(int idx, const char *v, uint8_t out[DAC_QUAD_FRAME_LEN])
{
    dac_quad_ctrl_frame(0x02u, dac_quad_ctrl(idx), dac_code16_for_volts(idx, (float)atof(v)), out);
}

/* ---- helpers ---------------------------------------------------------------------------- */
static void board(void) {
    board_caps_init(BOARD_REV_V3);
    la_pull_init();
    la_pull_auto_init();
    la_pins_reset();
    la_step_finish_now();
    g_busy = false;
    g_vccio = g_io = LA_VCCIO_3V3;
}
/* ---- the sensor manager (sensor_mgr.h), faked: one instance "imu" in slot 3. test_sensor_mgr.c checks the real
   config frames and the post against the handler. ---- */
static bool g_sm_run = true, g_sm_i2c = true;
static uint8_t g_sm_state;                 /* SM_SEQ_* the manager reports */
static unsigned g_sm_posts, g_sm_cmds;     /* posts; sensor_fault handler runs (best effort) */
static uint8_t g_sm_post_type = 0xFF;
int sm_seq_fault_state(const char *inst, uint8_t *slot, uint8_t *state, bool *i2c)
{
    if (strcmp(inst, "imu") || !g_sm_run) return -1;
    *slot = 3; *state = g_sm_state; *i2c = g_sm_i2c;
    return 0;
}
unsigned sm_seq_config_frame(uint8_t slot, uint8_t state, uint8_t fr[9])
{
    const uint8_t a[9] = { CMD_I2C_CONFIG, slot, 0x48, 2, 3,
                           (uint8_t)(0x01u | ((state & SM_SEQ_MUTE) ? 0x10u : 0u) | ((state & SM_SEQ_STUCK) ? 0x20u : 0u)), 0, 0, 0 };
    memcpy(fr, a, sizeof(a));
    return sizeof(a);
}
static uint32_t g_sm_post_us;
int sm_seq_fault_post(uint8_t slot, uint8_t type, uint32_t dur_us)
{
    g_sm_posts++;
    g_sm_post_type = type;
    g_sm_post_us = dur_us;
    return g_sm_run && slot == 3 ? 0 : -1;
}

static void cmd(const char *json) {
    g_reply[0] = 0; g_code = 0;
    if (strstr(json, "\"cmd\":\"sensor_")) { g_sm_cmds++; send_ok_str(0, "{}"); return; }
    if (strstr(json, "\"cmd\":\"la_step\"")) handle_la_step_cmd(0, json);
    else if (strstr(json, "\"cmd\":\"la_pins\"")) handle_la_pins(0, json);
    else if (strstr(json, "\"cmd\":\"la_pull\"")) handle_la_pull_cmd(0, json);
    else if (strstr(json, "\"cmd\":\"spi_start\"")) { g_spi_armed = true; g_i2c_armed = false; send_ok_str(0, "{}"); }
    else if (strstr(json, "\"cmd\":\"i2c_start\"")) { g_i2c_armed = true; g_spi_armed = false; send_ok_str(0, "{}"); }
    else if (strstr(json, "\"cmd\":\"spi_stop\"") || strstr(json, "\"cmd\":\"i2c_stop\"")) { g_spi_armed = g_i2c_armed = false; send_ok_str(0, "{}"); }
    else if (strstr(json, "\"cmd\":\"spi_xfer\"") || strstr(json, "\"cmd\":\"i2c_xfer\"")) send_ok_str(0, "{\"rx\":\"\"}");
    else if (strstr(json, "\"cmd\":\"adc_read\"")) {   /* routes the source, then reads */
        char v[16] = "ext", o[32];
        analog_path_t p;
        (void)bp_json_get(json, "source", v, sizeof(v));
        if (analog_path_from_name(v, &p) == 0) g_path = p;
        snprintf(o, sizeof(o), "{\"mv\":%d}", g_adc_be_mv);
        send_ok_str(0, o);
    }
    else if (strstr(json, "\"cmd\":\"dac_out\"") || strstr(json, "\"cmd\":\"analog_path\"")) {   /* routes (the analog fakes) */
        char v[16] = "";
        analog_path_t p;
        if (bp_json_get(json, "path", v, sizeof(v)) && analog_path_from_name(v, &p) == 0) { g_path = p; g_qch = dac_quad_path_channel(p); }
        send_ok_str(0, "{}");
    }
    else handle_gpio(0, json);
}
static bool snap_eq(const la_pins_snap_t *a, const la_pins_snap_t *b) { return memcmp(a, b, sizeof(*a)) == 0; }
static void dump(const char *what, const uint8_t *b, unsigned n) {
    printf("    %s:", what);
    for (unsigned i = 0; i < n; i++) printf(" %02x", b[i]);
    printf("\n");
}

/* One step: prepare's frame (split_prep in a session) against the handler on the same state; then the
   post step against the handler's table. setup: commands that set the state first. */
static void same_as_handler(const char *setup[], const char *req, int want)
{
    board();
    for (unsigned i = 0; setup && setup[i]; i++) { cmd(setup[i]); CHECK(g_code == 0 && strstr(g_reply, "\"ok\""), "setup %s: %s", setup[i], g_reply); }
    la_pins_snap_t before, after_prep, after_handler, after_post;
    la_pins_snap_save(&before);
    seq_frame_t f;
    char code[8], why[160];
    seq_pod_split_session(NULL, true);
    const int rc = seq_pod_split_prep(NULL, req, SQ_SEC_BODY, 0, &f, code, sizeof(code), why, sizeof(why));
    seq_pod_split_session(NULL, false);
    la_pins_snap_save(&after_prep);
    CHECK(snap_eq(&before, &after_prep), "%s: prepare changed the pin table", req);
    CHECK(rc == want, "%s: level %d, want %d (%s)", req, rc, want, why);
    /* the handler on the same state */
    g_wn = 0;
    cmd(req);
    la_pins_snap_save(&after_handler);
    if (rc == SEQ_SPLIT_REFUSE) {
        CHECK(strstr(g_reply, "\"error\""), "%s: the handler did not refuse: %s", req, g_reply);
        char hc[8] = "";
        if (g_code) snprintf(hc, sizeof(hc), "BP%04u", (unsigned)g_code);
        CHECK(!strcmp(hc, code), "%s: code %s, the handler's %s", req, code, hc);
        return;
    }
    if (rc != SEQ_SPLIT_BOUNDED) return;
    const bool same = g_wn == f.len && memcmp(g_wire, f.b, f.len) == 0;
    CHECK(same, "%s: the frame differs from the handler's bytes", req);
    if (!same) { dump("prepare", f.b, f.len); dump("handler", g_wire, g_wn); }
    /* the split path: the executor writes the frame, then the post step */
    la_pins_snap_restore(&before);
    la_step_finish_now();
    g_busy = false;
    char pw[96] = "";
    CHECK(seq_pod_post(&f, NULL, pw, sizeof(pw)) == 0, "%s: post: %s", req, pw);
    la_pins_snap_save(&after_post);
    CHECK(snap_eq(&after_handler, &after_post), "%s: the table after the post step differs from the handler's", req);
}

static void test_frames(void)
{
    printf("  frames = the handlers' bytes\n");
    const char *none[] = { NULL };
    const char *out_hi[] = { "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}", NULL };
    const char *step5[] = { "{\"cmd\":\"la_step\",\"la\":5,\"steps\":3,\"delay_us\":10}", NULL };
    const char *gp5[] = { "{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":0}", NULL };
    same_as_handler(none, "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}", SEQ_SPLIT_BOUNDED);
    same_as_handler(out_hi, "{\"cmd\":\"gpio\",\"la\":3,\"level\":0}", SEQ_SPLIT_BOUNDED);
    same_as_handler(out_hi, "{\"cmd\":\"gpio\",\"la\":3,\"level\":1}", SEQ_SPLIT_BOUNDED);          /* writes nothing */
    same_as_handler(out_hi, "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"input\"}", SEQ_SPLIT_BOUNDED);
    same_as_handler(none, "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"open_drain\",\"level\":1}", SEQ_SPLIT_BOUNDED);
    same_as_handler(none, "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"open_drain\",\"level\":0}", SEQ_SPLIT_BOUNDED);
    same_as_handler(out_hi, "{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"off\"}", SEQ_SPLIT_BOUNDED);
    same_as_handler(none, "{\"cmd\":\"la_step\",\"la\":5,\"steps\":10,\"delay_us\":100}", SEQ_SPLIT_BOUNDED);
    same_as_handler(none, "{\"cmd\":\"la_step\",\"la\":5,\"steps\":10,\"delay_us\":100,\"dir_la\":6,\"direction\":1}", SEQ_SPLIT_BOUNDED);
    same_as_handler(gp5, "{\"cmd\":\"la_step\",\"la\":5,\"steps\":2,\"delay_us\":50}", SEQ_SPLIT_BOUNDED);   /* pulsed in place */
    /* refusals: the handler's code */
    same_as_handler(step5, "{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}", SEQ_SPLIT_REFUSE);
    same_as_handler(none, "{\"cmd\":\"la_step\",\"la\":5,\"steps\":0,\"delay_us\":100}", SEQ_SPLIT_REFUSE);
    /* best effort: several pins in one step */
    same_as_handler(none, "{\"cmd\":\"gpio\",\"la\":[3,4],\"mode\":\"output\",\"level\":1}", SEQ_SPLIT_BEST);
    /* the voltage is not set: BP0001 */
    {
        board();
        g_voltage_ok = false;
        seq_frame_t f; char code[8], why[96];
        CHECK(seq_pod_split_prep(NULL, "{\"cmd\":\"gpio\",\"la\":3,\"level\":1}", SQ_SEC_BODY, 0, &f, code, sizeof(code), why, sizeof(why)) == SEQ_SPLIT_REFUSE &&
              !strcmp(code, "BP0001"), "no voltage: %s", code);
        g_voltage_ok = true;
    }
}

/* ---- full runs: prepare + executor on the pod's hooks ----------------------------------- */
static uint64_t g_clock;
static bool g_slept;   /* a wake-timer sleep less than 400 us ago: no step may run (SEQ_WAKE_STEP_NS) */
static uint64_t g_wake_clock;
static unsigned g_step_after_sleep;
static uint64_t g_cap_exec_clock;   /* when the capture's start write ran */
static unsigned g_masked, g_unmasked, g_execs, g_alloc_live;
static uint32_t g_exec_extra;
static uint64_t g_post_cost;           /* ticks one post step takes (the pod's measured cost, about 10 us) */
static unsigned g_posts_seen, g_posts_at_exec[8];          /* extra ticks a split write takes (a late step) */
static uint64_t g_exec_cost = 2500;   /* ticks one best-effort command takes */
static void h_exec(void *c, const char *json, char *reply, size_t cap)
{
    (void)c;
    g_clock += g_exec_cost;
    cmd(json);
    snprintf(reply, cap, "%s\n", g_reply);
}
static bool h_gate(void *c, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ (void)c; (void)verb; (void)json; (void)code; (void)cc; (void)why; (void)wc; return true; }
static uint32_t h_ticks(void *c) { (void)c; g_clock += 25; return (uint32_t)g_clock; }
/* seq_run.c's CPU_COST: the target's time for the float math (several us of software doubles from XIP), so a
   computation inside the arm's window shows up as a late arm here as it did on the bench (b2c82039). */
/* after a wake-timer sleep the other tasks have run: the executor's code is out of the cache. The bench: a hard step's
   checks (CPU_COST 700) 5.5 us instead of 2.1 us, once (g_cold, set by the sleep) */
static bool g_cold;
void seq_host_cost(uint32_t ns)
{
    if (g_cold && ns == 700u) { g_cold = false; ns += 3400u; }
    g_clock += (uint64_t)ns * 250u / 1000u;
}
static uint64_t g_idle_ticks = SEQ_TICKS_PER_S / 10000;   /* the worker's sleep (the pod: a 1 ms tick) */
static void h_idle(void *c) { (void)c; g_clock += g_idle_ticks; }
static uint64_t g_loop_cost;          /* ticks the executor's loop costs per pass (abort check) */
static uint64_t g_abort_at;           /* the run is aborted from this clock on (0 never) */
static bool h_aborted(void *c) { (void)c; g_clock += g_loop_cost; return g_abort_at && g_clock >= g_abort_at; }
static int h_wire(void *c, const char *name, char *out, size_t cap)
{
    (void)c;
    if (!strcmp(name, "TRIG")) { snprintf(out, cap, "LA1"); return 0; }
    if (!strcmp(name, "uart_rx")) { snprintf(out, cap, "LA3"); return 0; }
    if (!strcmp(name, "uart_tx")) { snprintf(out, cap, "LA4"); return 0; }
    if (!strcmp(name, "uart_baud")) { snprintf(out, cap, "115200"); return 0; }
    return -1;
}
/* a fake soft UART: "APP_OK" once the clock passes g_uart_at (0: never) */
static uint64_t g_uart_at;
static bool g_uart_sent;
static const char *g_ustream;   /* a stream of bytes at 115200 baud from g_uart_at (NULL: "APP_OK" at once) */
static size_t g_ulen, g_upos;
static uint64_t g_uread_at[400];   /* the clock at the end of the read that returned byte k */
#define UART_BYTE_TICKS (10u * SEQ_TICKS_PER_S / 115200u)   /* 86.8 us */
static unsigned g_uart_ends;
static bool g_uart_on;
#define UART_END_COST (1400u * (SEQ_TICKS_PER_S / 1000000u))   /* the pod: pins and the pull-up over I2C, about 1.4 ms */
static int h_uart(void *c, int op, unsigned rx, unsigned tx, uint32_t baud, uint8_t *buf, size_t cap)
{
    (void)c; (void)rx; (void)tx; (void)baud;
    if (op == SEQ_UART_BEGIN) { CHECK(!g_uart_on, "armed twice"); g_uart_on = true; g_uart_sent = false; return 0; }
    if (op == SEQ_UART_END) { if (g_uart_on) { g_uart_ends++; g_clock += UART_END_COST; } g_uart_on = false; return 0; }
    if (op != SEQ_UART_READ) return 0;
    if (g_ustream) {   /* a stream: byte k's stop bit ends at g_uart_at + (k + 1) byte times */
        size_t n = 0;
        const size_t p0 = g_upos;
        while (n < cap && g_upos < g_ulen && g_clock >= g_uart_at + (uint64_t)(g_upos + 1u) * UART_BYTE_TICKS) buf[n++] = (uint8_t)g_ustream[g_upos++];
        g_clock += 5000u;   /* the read: 20 us */
        for (size_t q = p0; q < g_upos && q < 400u; q++) g_uread_at[q] = g_clock;
        return (int)n;
    }
    if (!g_uart_at || g_clock < g_uart_at || g_uart_sent || cap < 6) return 0;
    g_uart_sent = true;
    memcpy(buf, "APP_OK", 6);
    return 6;
}
static void *h_alloc(size_t n) { g_alloc_live++; return calloc(1, n); }
static void h_free(void *p) { if (p) g_alloc_live--; free(p); }
static size_t h_result(void *c, const seq_run_t *r, char *out, size_t cap) { (void)c; return seq_result_json(r, out, cap); }
static uint32_t h_mask(void *c) { (void)c; g_masked++; return 7u; }
static void h_unmask(void *c, uint32_t prev) { (void)c; CHECK(prev == 7u, "unmask value"); g_unmasked++; }
static uint8_t  g_head[SEQ_FRAME_MAX];
static unsigned g_async_polls = 40, g_async_left, g_polls;   /* polls until the I2C transfer ends */
static bool     g_async_on, g_head_fail;
static int      g_async_rc;                                  /* how it ends: 0 well, -1 a NACK */
static int h_split_poll(void *c, bool stop)
{
    (void)c;
    g_polls++;
    g_clock += SEQ_TICKS_PER_S / 100000u;   /* 10 us a poll: 40 polls is about the write's 0.3 ms */
    if (!g_async_on) return -1;
    if (stop) { g_async_on = false; return -1; }
    if (g_async_left) { g_async_left--; return 1; }
    g_async_on = false;
    if (g_async_rc == 0) { g_pwr_regs[1] = g_head[3]; if (g_i2cn + 2u <= sizeof(g_i2cw)) { g_i2cw[g_i2cn++] = g_head[2]; g_i2cw[g_i2cn++] = g_head[3]; } }
    return g_async_rc;
}
static void edge_cfg(uint8_t cfg);
static uint16_t g_levels;   /* what a read frame (GPIO_GET) answers; g_reads counts them */
static unsigned g_reads;
static uint64_t g_lv_from, g_lv_until = UINT64_MAX;   /* the reads answer g_lv_alt in [from, until) (0: never) */
static uint16_t g_lv_alt;
static uint64_t g_exec_clock[64];
static uint64_t *g_sim_exec;
static unsigned g_sim_nexec;   /* the ticks of the bounded writes (FPGA frames) */
static uint64_t g_read_cost;   /* ticks a monitor's read frame takes beyond the window */
static unsigned g_cap_execs;   /* capture commands written (an ADC read's frame) */
static int h_split_exec(void *c, const seq_frame_t *f)
{
    (void)c;
    if (!(f->flags & SEQ_FF_READ) && g_slept && g_clock - g_wake_clock < 100000u) g_step_after_sleep++;
    if (g_execs < 64 && f->kind == SEQ_FK_FPGA) g_exec_clock[g_execs] = g_clock;
    if (g_sim_exec && f->kind == SEQ_FK_FPGA && !(f->flags & SEQ_FF_READ)) g_sim_exec[g_sim_nexec++] = g_clock;
    if (g_execs < 8) g_posts_at_exec[g_execs] = g_posts_seen;
    g_execs++;
    unsigned o0 = 0;
    if (f->flags & SEQ_FF_READ) {
        CHECK(f->b[0] == 3u && f->b[1] == CMD_GPIO_GET, "read frame");
        seq_pod_levels = g_lv_from && g_clock >= g_lv_from && g_clock < g_lv_until ? g_lv_alt : g_levels;
        g_reads++; o0 = 4u;
        g_clock += g_read_cost;
    }
    if (f->kind != SEQ_FK_FPGA) {   /* the head: an I2C write starts (the bytes go out as the poll feeds them) */
        if (g_head_fail) return -2;
        memcpy(g_head, f->b, 1u + f->b[0]);
        o0 = 1u + f->b[0];
        if (f->flags & SEQ_FF_ASYNC) { g_async_left = g_async_polls; g_async_on = true; }
    }
    for (unsigned o = o0; o < f->len; o += 1u + f->b[o]) {
        if (f->b[o + 1] == CMD_CAPTURE) { g_cap_exec_clock = g_clock; g_cap_execs++; }
        if (f->b[o + 1] == 0x48u) edge_cfg(f->b[o + 2]);
        wire(f->b + o + 1, f->b[o]);
        if (f->b[o + 1] == CMD_GPIO_STEP) g_busy = true;
    }
    uint32_t lat, ex;
    seq_frame_cost(f, 0, &lat, &ex);
    g_clock += (uint64_t)ex * SEQ_TICKS_PER_S / 1000000000ull + g_exec_extra;
    return 0;
}
static uint64_t g_pre_cost;   /* ticks the pre-window work takes (the ADC's arm: 23 us on the bench) */
static int h_split_pre(void *c, const seq_frame_t *f, bool undo) { (void)c; if (!undo) g_clock += g_pre_cost; return seq_pod_pre(f, undo); }
static int h_split_post(void *c, const seq_frame_t *f, double *v, char *why, size_t wc) { (void)c; g_clock += g_post_cost; g_posts_seen++; return seq_pod_post(f, v, why, wc); }
static uint32_t g_bit = 256u;   /* the link: /64 (256 ns a bit), /128 before gateware 52 */
static uint32_t h_bit(void *c) { (void)c; return g_bit; }

/* ---- a fake FPGA with the apply pulse (gateware v70, strobe_apply.v): its 24 MHz counter runs g_ppm fast against
   the sequence clock; an edge applies the armed frames (onto g_wire, as the bounded write would) ---- */
static bool     g_hard;                 /* hard_avail */
static double   g_ppm = 39.0;
static uint32_t g_fpga_off = 0xF000u;   /* the counter wraps early in a run */
static int      g_skew_clk;             /* added to the apply timestamp of the next apply (a late edge) */
static bool     g_arm_fail, g_disarm_fail_once, g_hard_defer;
static seq_frame_t g_armed;
static bool     g_is_armed;
static uint8_t  g_hcount, g_hflags;
static uint32_t g_ts_apply;
static unsigned g_bad_reads, g_ack_reads;
static uint8_t g_bad_flags, g_bad_count;
static bool g_status_io_error, g_wait_error;
static unsigned g_early_status, g_drop_edge, g_stale_edge, g_drop_restore;
static uint64_t g_replay_end;
static unsigned g_unarmed_edges, g_applies;
static uint64_t g_sync_clock[16];   /* the sync edges' ticks, from index 1 */
static uint64_t g_edge_clock[64];       /* the ticks of the applies */
static uint32_t fpga_at(uint64_t tick) { return (uint32_t)(g_fpga_off + (uint64_t)((double)tick * 0.096 * (1.0 + g_ppm * 1e-6))) & 0xFFFFu; }
static bool h_hard_avail(void *c) { (void)c; return g_hard; }
/* the edge latch (STROBE_EDGE 0x48): g_edge_delay ticks after the latch is set, the pin's edge comes (0 never); the
   timestamp is the FPGA counter at the edge plus the synchronizer's 2 clocks; the flag stays until the next write */
static uint8_t  g_ecfg;
static bool     g_ehit;
static uint64_t g_edge_delay, g_edge_at, g_eset, g_edge_last;
static unsigned g_edge_writes;
static uint16_t g_drives;               /* wait_pin: the pins the pod drives (bit la - 1) */
static void edge_cfg(uint8_t cfg)
{
    g_ecfg = cfg; g_ehit = false; g_eset = g_clock; g_edge_writes++;
    g_edge_at = cfg && g_edge_delay ? g_clock + g_edge_delay : 0;
    if (g_edge_at) g_edge_last = g_edge_at;
}
static int h_hard_edge(void *c, uint8_t cfg) { (void)c; g_clock += 1000u; edge_cfg(cfg); return 0; }
static int h_wait_pin(void *c, unsigned la) { (void)c; return (g_drives >> (la - 1u)) & 1u; }
static void edge_check(void)
{
    if (g_ecfg && !g_ehit && g_edge_at && g_edge_at <= g_clock) { g_ehit = true; g_ts_apply = (fpga_at(g_edge_at) + 2u) & 0xFFFFu; }
}
static uint64_t g_stat_clock, g_arm_gap_min = UINT64_MAX;   /* the least time from a status read to the next arm */
static const seq_run_t *g_hl_run;   /* set: h_hard_arm notes which apply the ratio update followed (bench 7c) */
static unsigned g_hl_even;
static uint64_t g_hl_last;
static int h_hard_arm(void *c, const seq_frame_t *f)
{
    if (g_hl_run && f && g_hl_run->hl_tick != g_hl_last) {
        g_hl_last = g_hl_run->hl_tick;
        for (unsigned j = 0; j < g_applies && j < 64u; j++) if (g_edge_clock[j] == g_hl_last && !(j & 1u)) g_hl_even++;
    }
    (void)c;
    if (f && g_slept && g_clock - g_wake_clock < 100000u) g_step_after_sleep++;
    if (f && g_stat_clock && g_applies && g_clock - g_stat_clock < g_arm_gap_min) {   /* after the run's sync edges */ g_arm_gap_min = g_clock - g_stat_clock; }
    if (!f && g_disarm_fail_once) { g_disarm_fail_once = false; return -1; }
    if (g_arm_fail && f) return -1;
    /* the link as the bench measured it (b2c82039, arm_ns 15.8 us with the timer's 0.46 us): 15.3 us for the
       6 bytes of a GPIO_SET arm, where the model says 13.1 us */
    g_clock += 200u + (uint64_t)(f ? f->len + 2u : 1u) * 605u;
    if (!f) { g_is_armed = false; return 0; }
    if (g_is_armed) g_hflags |= SEQ_HS_REPLACED;
    g_armed = *f;
    g_is_armed = true;
    return 0;
}
static uint64_t g_fire;
static int h_hard_fire(void *c, uint32_t at)
{
    (void)c;
    if ((int32_t)(at - (uint32_t)g_clock) < (int32_t)SEQ_HARD_FIRE_AHEAD_TICKS) return -1;   /* as fpga_strobe_fire */
    g_clock += 115u;   /* the compare and the DMA set up: 460 ns on the bench */
    g_fire = g_clock + (uint32_t)(at - (uint32_t)g_clock);
    return 0;
}
static int h_hard_wait(void *c, uint32_t at)
{
    (void)c; (void)at;
    if (g_clock < g_fire) g_clock = g_fire + 10u;
    if (!g_is_armed) {   /* a latched edge before the sync edge: its timestamp is replaced (PROTOCOL.md 0x49) */
        edge_check();
        g_hflags |= SEQ_HS_UNARMED; g_ts_apply = (fpga_at(g_fire) + 2u) & 0xFFFFu; g_unarmed_edges++;
        if (g_unarmed_edges < 16u) g_sync_clock[g_unarmed_edges] = g_fire;
        return 1;
    }
    /* Independent model of the FPGA's serializer. An overlapping MCU
       transaction loses its entire response, including the running bit. */
    unsigned clocks = 5;
    for (unsigned i = 0; i < g_armed.len; i += g_armed.b[i] + 1u)
        clocks += 8u * (g_armed.b[i] + 2u);
    g_replay_end = g_fire + (clocks * 250u + 23u) / 24u;
    g_is_armed = false;
    g_hcount = (uint8_t)((g_hcount + 1u) & 0x0Fu);
    g_ts_apply = (fpga_at(g_fire) + 2u + (uint32_t)g_skew_clk) & 0xFFFFu;
    g_skew_clk = 0;
    if (g_hard_defer) { g_hflags |= SEQ_HS_DEFERRED; g_hard_defer = false; }
    if (g_applies < 64u) g_edge_clock[g_applies] = g_fire;
    g_applies++;
    for (unsigned o = 0; o < g_armed.len; o += 1u + g_armed.b[o]) {
        wire(g_armed.b + o + 1, g_armed.b[o]);
        if (g_armed.b[o + 1] == CMD_GPIO_STEP) g_busy = true;
    }
    return g_wait_error ? -1 : 1;
}
static int h_hard_status(void *c, uint8_t st[4])
{
    (void)c;
    g_stat_clock = g_clock;
    g_clock += (SEQ_FPGA_SETUP_NS + 5u * 8u * 256u + 400u + 150u) / 4u;   /* the bench: 12.7 us */
    edge_check();
    if (g_stat_clock < g_replay_end) {
        g_early_status++;
        memset(st, 0, 4);
        return 0;
    }
    g_replay_end = 0;  /* prep resets the fake clock between runs */
    if ((g_ecfg & 0x40u) && g_ehit && g_drop_edge) {
        g_drop_edge--;
        memset(st, 0, 4);
        return 0;
    }
    if (g_applies) g_ack_reads++;
    if (g_applies && g_drop_restore) {
        g_drop_restore--;
        memset(st, 0, 4);
        return 0;
    }
    st[0] = (uint8_t)(g_hflags | (g_is_armed ? SEQ_HS_ARMED : 0u) | (g_ehit ? SEQ_HS_EDGE : 0u));
    st[1] = g_hcount;
    if (g_ehit && (g_ecfg & SEQ_EDGE_FINE)) {
        const double clocks = (double)g_edge_at * 0.096 * (1 + g_ppm * 1e-6);
        st[1] |= SEQ_PHASE_VALID | (clocks - (uint64_t)clocks < 0.5 ? SEQ_PHASE_EARLY : 0u);
    }
    if (g_applies && g_bad_reads) {
        g_bad_reads--;
        if (g_status_io_error) return -1;
        st[0] |= g_bad_flags;
        st[1] ^= g_bad_count;
    }
    if (g_ehit && g_stale_edge) { g_stale_edge--; st[1] ^= 1u; }
    st[2] = (uint8_t)g_ts_apply; st[3] = (uint8_t)(g_ts_apply >> 8);
    g_hflags = 0;
    return 0;
}
/* gateware v71: STROBE_EDGE bit 6 replays the armed frames on the latch's edge (the timestamp the edge's), BUSY the latch.
   g_no_v71: the gateware is older. g_edge_replay_at: the clock of the last such replay. */
static bool g_no_v71;
static uint64_t g_edge_replay_at;
static unsigned g_edge_replays;
static bool h_fs_edge_avail(void *c) { (void)c; return !g_no_v71; }
static int h_fs_edge_hit(void *c)
{
    (void)c;
    edge_check();
    if (!(g_ecfg & 0x40u) || !g_ehit) return 0;
    if (g_is_armed) {   /* the replay ran at the edge */
        g_is_armed = false;
        g_hcount = (uint8_t)((g_hcount + 1u) & 0x0Fu);
        g_edge_replay_at = g_edge_at;
        g_edge_replays++;
        for (unsigned o = 0; o < g_armed.len; o += 1u + g_armed.b[o]) wire(g_armed.b + o + 1, g_armed.b[o]);
    }
    return 1;
}
/* the instruction cache's miss monitor: g_miss_val each read, the clears counted */
static uint32_t g_miss_val, g_miss_clears;
static void hard_reset(void)
{
    g_ecfg = 0; g_ehit = false; g_edge_delay = g_edge_at = 0; g_edge_writes = 0; g_drives = 0;
    g_hard = true; g_skew_clk = 0; g_arm_fail = g_disarm_fail_once = g_hard_defer = false; g_is_armed = false; g_hflags = 0;
    g_bad_reads = g_ack_reads = g_bad_flags = g_bad_count = 0;
    g_wait_error = g_status_io_error = false;
    g_miss_val = g_miss_clears = 0;
    g_unarmed_edges = g_applies = 0; seq_hard_k_cache = 0;
    g_replay_end = g_early_status = g_drop_edge = g_stale_edge = g_drop_restore = 0;
    g_no_v71 = false; g_edge_replay_at = 0; g_edge_replays = 0;
}

/* the wake timer (phase 5b): the clock jumps to `at`, plus the RTOS's wake latency (the IRQ, the semaphore, the switch) */
static uint64_t g_wake_lat = 10000u;   /* 40 us: a late wake (an interrupt-masked stretch in another task) */
static unsigned g_sleeps;
static void h_sleep_until(void *c, uint32_t at)
{
    (void)c;
    const int32_t d = (int32_t)(at - (uint32_t)g_clock);
    if (d > 0) g_clock += (uint64_t)d;
    g_clock += g_wake_lat;
    g_sleeps++;
    g_cold = true;
    g_slept = true;
    g_wake_clock = g_clock;
}

static unsigned g_warms;
static uint64_t g_warm_end;   /* the clock after the last warm */
static void h_warm(void *c) { (void)c; g_warms++; g_clock += 16u * (SEQ_TICKS_PER_S / 1000000u); g_warm_end = g_clock; }
static unsigned g_serves;
static int g_serve_rc = 1;
static uint64_t g_serve_cost;   /* ticks a serve takes */
static int h_serve(void *c) { (void)c; g_serves++; g_clock += g_serve_cost; return g_serve_rc; }
static unsigned g_short_left;   /* clock reads queued */
static size_t h_head_short(void *c) { (void)c; return g_short_left ? 64u : 0u; }   /* a clock read at the queue's head */
static int h_serve_short(void *c) { (void)c; if (!g_short_left) return 0; g_short_left--; g_serves++; g_clock += g_serve_cost; return 1; }

static uint32_t h_misses(void *c, bool clear) { (void)c; if (clear) g_miss_clears++; return g_miss_val; }

/* 5c-2a: the sensor manager's side of a stimulus. Instance "t1" (slot 1) has params temp (2) and hum (3); "ld" is
   driven by a loaded stimulus. The tick records the values it was given and costs g_tick_cost. */
static unsigned g_ticks_n, g_tick_vals;
static double g_tick_last[4];
static uint64_t g_tick_cost = 12500u;   /* 50 us */
static int h_sensor_param(void *c, const char *inst, const char *param, uint8_t *slot, uint8_t *pidx)
{
    (void)c;
    if (!strcmp(inst, "ld")) return -3;
    if (strcmp(inst, "t1")) return -1;
    if (!strcmp(param, "temp")) *pidx = 2;
    else if (!strcmp(param, "hum")) *pidx = 3;
    else return -2;
    *slot = 1;
    return 0;
}
static uint32_t g_tick_cost_us = 40u;   /* what the pod measured (sensor_cost) */
static uint32_t h_sensor_cost(void *c) { (void)c; return g_tick_cost_us; }
static int h_sensor_tick(void *c, unsigned n, const uint8_t *slot, const uint8_t *pidx, const double *val)
{
    (void)c;
    g_ticks_n++;
    for (unsigned i = 0; i < n; i++) {
        CHECK(slot[i] == 1 && (pidx[i] == 2 || pidx[i] == 3), "tick target %u.%u", slot[i], pidx[i]);
        g_tick_last[pidx[i]] = val[i];
        g_tick_vals++;
    }
    g_clock += g_tick_cost;
    return 0;
}

/* the DAC stimulus's hooks (signal_engine.c dac_stim_plan / dac_stim_load, cal_data.c, dac_limits.c) */
static int g_dplan_rc, g_dload_rc, g_dloads;
static unsigned g_dload_n;
static uint16_t g_dload[2048];
static double g_dload_min, g_dload_max;
static int h_dac_plan(void *c, double *rate, uint16_t *div, uint8_t *sclk)
{
    (void)c;
    if (g_dplan_rc) return g_dplan_rc;
    uint32_t d = (uint32_t)(48e6 / (*rate > 608000 ? 608000 : *rate) + 0.5);
    if (d > 65535u) d = 65535u;
    *rate = 48e6 / d;
    *div = (uint16_t)(d - 1u);
    *sclk = 0x04u;
    return 0;
}
static uint16_t h_dac_code(void *c, int ch, double v) { (void)c; return dac_code16_for_volts(ch, (float)v); }
static int h_dac_load(void *c, const char *path, double vmin, double vmax, const uint16_t *codes, unsigned n, char *why, size_t wc)
{
    (void)c; (void)path;
    g_dloads++;
    g_dload_min = vmin; g_dload_max = vmax;
    g_dload_n = n;
    memcpy(g_dload, codes, (n > 2048u ? 2048u : n) * 2u);
    if (g_dload_rc == -1) snprintf(why, wc, "cal1 is limited to 0 .. 2 V");
    return g_dload_rc;
}

static const seq_hooks_t k_pod = {
    .exec = h_exec, .gate = h_gate, .ticks = h_ticks, .idle = h_idle, .aborted = h_aborted, .wire = h_wire, .alloc = h_alloc,
    .release = h_free, .result = h_result, .split_prep = seq_pod_split_prep, .split_session = seq_pod_split_session,
    .link_bit_ns = h_bit, .mask = h_mask, .unmask = h_unmask, .split_exec = h_split_exec, .split_post = h_split_post, .split_poll = h_split_poll, .split_pre = h_split_pre,
    .hard_avail = h_hard_avail, .hard_arm = h_hard_arm, .hard_fire = h_hard_fire, .hard_wait = h_hard_wait, .hard_status = h_hard_status,
    .hard_edge = h_hard_edge, .wait_pin = h_wait_pin, .uart = h_uart, .sleep_until = h_sleep_until, .misses = h_misses,
    .fs_edge_avail = h_fs_edge_avail, .fs_edge_hit = h_fs_edge_hit,
    .sensor_param = h_sensor_param, .sensor_tick = h_sensor_tick, .sensor_cost = h_sensor_cost,
    .dac_plan = h_dac_plan, .dac_code = h_dac_code, .dac_load = h_dac_load,
};

static _Alignas(8) uint8_t g_work[SEQ_CC_WORK + 64];
static uint8_t g_prog[SQ_PROG_MAX];
static size_t g_plen;

static bool compile(const char *src)
{
    seq_err_t e;
    const int rc = seq_compile(g_work, sizeof(g_work), src, strlen(src), 0, g_prog, sizeof(g_prog), &g_plen, &e);
    CHECK(rc == 0, "compile: %s", e.msg);
    return rc == 0;
}
static int prep(seq_run_t *r, const char *src, const seq_opts_t *o, seq_err_t *e)
{
    board();
    g_clock = 0x1000; g_wn = 0; g_masked = g_unmasked = g_execs = 0; g_exec_extra = 0;
    if (!compile(src)) return -99;
    return seq_prepare(r, &k_pod, g_prog, g_plen, NULL, o, e);
}
static seq_opts_t opts(const char *trig, const char *mark, uint8_t req, bool ov)
{
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    if (trig) snprintf(o.trigger_out, sizeof(o.trigger_out), "%s", trig);
    if (mark) snprintf(o.mark_steps, sizeof(o.mark_steps), "%s", mark);
    o.require = req;
    o.allow_overlap = ov;
    return o;
}

static const char *k_prog =
    "def f(bp):\n"
    "    bp.gpio(3).high()\n"           /* step 0 */
    "    sleep(1 * ms)\n"
    "    bp.gpio(3).low()\n"            /* step 2 */
    "    sleep(1 * ms)\n"
    "    bp.gpio.pulse(5, 100 * us, 20)\n"  /* step 4: a 4 ms train, still running at the end */
    "    sleep(1 * ms)\n"
    "    bp.gpio(4).high()\n";          /* step 6 */

static void test_run(void)
{
    printf("  run: frames, result fields, state after\n");
    seq_run_t r; seq_err_t e;
    CHECK(prep(&r, k_prog, NULL, &e) == 0, "prepare: %s", e.msg);
    la_pins_snap_t s0, s1;
    la_pins_snap_save(&s0);
    CHECK(g_wn == 0, "prepare wrote to the FPGA");
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "step %u level %u", i, r.steps[i].level);
    seq_run_sync(&r);
    CHECK(g_execs == 4 && g_masked == 4 && g_unmasked == 4, "execs %u masked %u unmasked %u", g_execs, g_masked, g_unmasked);
    /* the wire: what the four handlers would write, in order */
    const uint16_t w = step_delay_wire(100, 59);
    const uint8_t want[] = { 3, CMD_GPIO_SET, 2, 1, 3, CMD_GPIO_SET, 2, 0, 6, CMD_GPIO_STEP, 4, 20, 0, (uint8_t)w, (uint8_t)(w >> 8),
                             3, CMD_GPIO_SET, 3, 1 };
    CHECK(g_wn == sizeof(want) && !memcmp(g_wire, want, sizeof(want)), "wire");
    if (g_wn != sizeof(want) || memcmp(g_wire, want, sizeof(want))) { dump("got ", g_wire, g_wn); dump("want", want, sizeof(want)); }
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"level\":\"bounded\",\"resource\":\"fpga\",\"effect_us\":"), "level/resource: %s", res);
    CHECK(strstr(res, "\"resource\":\"stepper\""), "stepper: %s", res);
    CHECK(strstr(res, "\"masked_ns\":"), "masked_ns: %s", res);
    CHECK(strstr(res, "\"timing\":{\"bounded_steps\":4,\"hard_steps\":0,\"max_late_us\":"), "timing: %s", res);
    CHECK(strstr(res, "\"faults\":[]"), "faults: %s", res);
    CHECK(!strstr(res, "\"unsplit\":true"), "bounded steps are not unsplit: %s", res);
    CHECK(strstr(res, "\"status\":\"done\""), "status: %s", res);
    /* the masked window: guard + the write */
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL) CHECK(r.res[i].masked_ns >= SEQ_GUARD_NS - 100u && r.res[i].masked_ns < 25000u, "step %u masked %u ns", i, r.res[i].masked_ns);
    /* the effect: the write starts comp before the planned time */
    CHECK(r.res[2].issued_us >= 990 && r.res[2].issued_us <= 1000, "step 2 issued at %ld us", (long)r.res[2].issued_us);
    /* the state after the run: what the unsplit handlers would have left */
    la_pins_snap_save(&s1);
    CHECK(!snap_eq(&s0, &s1), "the run changed nothing on the table");
    CHECK(la_pins_fn(3) == LA_FN_GPIO && la_pins_gpio(3) == LA_GPIO_OUTPUT && la_pins_level(3) == 0, "LA3 after the run");
    CHECK(la_pins_fn(4) == LA_FN_GPIO && la_pins_level(4) == 1, "LA4 after the run");
    CHECK(la_pins_fn(5) == LA_FN_STEP, "LA5 claimed by the train");
    cmd("{\"cmd\":\"la_pins\"}");
    CHECK(strstr(g_reply, "\"ok\""), "la_pins: %s", g_reply);
    /* a later unsplit gpio on the train's pin is refused like after an unsplit la_step */
    cmd("{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}");
    CHECK(g_code == BP_E_LA_PIN_IN_USE, "LA5 in use: %d %s", g_code, g_reply);
    /* the train ends: the poll puts its pin back, as after the handler */
    g_busy = false;
    g_time_us += 100000;
    la_step_poll();
    CHECK(la_pins_fn(5) == LA_FN_NONE, "LA5 released after the train: fn %d", (int)la_pins_fn(5));
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);

    /* the same program once more: prepare starts from the table the last run left */
    CHECK(prep(&r, k_prog, NULL, &e) == 0, "prepare 2: %s", e.msg);
    seq_run_free(&r);
}

/* The post step of step 0 (several us on the pod) must not run between step 0 and a step 20 us later. */
static void test_post_deferred(void)
{
    printf("  post operations wait for a close window\n");
    seq_run_t r; seq_err_t e;
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(20 * us)\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    bp.gpio(3).high()\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    g_post_cost = 15000u * (SEQ_TICKS_PER_S / 1000000u) / 1000u;   /* 15 us per post */
    g_posts_seen = 0;
    seq_run_sync(&r);
    g_post_cost = 0;
    CHECK(r.res[2].late_ns < 500 && r.res[2].masked_ns >= SEQ_GUARD_NS, "step 2 late %d ns, masked %u ns", r.res[2].late_ns, r.res[2].masked_ns);
    CHECK(g_posts_at_exec[1] == 0 && g_posts_at_exec[2] == 2, "posts before the 2nd write %u, before the 3rd %u", g_posts_at_exec[1], g_posts_at_exec[2]);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && strstr(r.result, "\"max_post_ns\":"), "result: %s", r.result ? r.result : "");
    CHECK(la_pins_level(3) == 1, "state after");
    seq_run_free(&r);
}

/* Programs: the plan follows the path from step to step. */
static bool prep_level_check(void)
{
    const int f0 = fails;
    seq_run_t r; seq_err_t e;
    g_hold_ready = 0;
    g_path = ANALOG_PATH_OFF; g_qch = DAC_QUAD_NONE; g_status_reads = 0;
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.dac_output(\"3v3\", 0.5)\n    bp.dac_output(\"3v3\", 1.0)\n    sleep(1 * ms)\n"
                   "    bp.dac_output(\"3v3\", 2.0)\n    sleep(1 * ms)\n    bp.dac_output(\"5v\", 1.0)\n    sleep(1 * ms)\n    bp.dac_output(\"5v\", 1.5)\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    unsigned lv[8], n = 0;
    for (unsigned i = 0; i < r.nsteps && n < 8; i++) if (r.steps[i].kind == SQ_K_CALL && r.steps[i].sec == SQ_SEC_BODY) lv[n++] = r.steps[i].level;
    CHECK(n == 4 && lv[0] == SEQ_LV_BOUNDED && lv[1] == SEQ_LV_BOUNDED && lv[2] == SEQ_LV_BEST_EFFORT && lv[3] == SEQ_LV_BOUNDED,
          "levels %u %u %u %u", lv[0], lv[1], lv[2], lv[3]);
    CHECK(g_status_reads == 1, "STATUS read %d times (once per prepare)", g_status_reads);
    g_wn = 0; g_note_ch = -9;
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && strstr(r.result, "\"level\":\"bounded\",\"resource\":\"fpga\""), "run: %s", r.result ? r.result : "");
    CHECK(g_execs == 3 && g_wn == 3u * (1u + DAC_QUAD_FRAME_LEN) && g_wire[1] == CMD_DAC_CTRL, "execs %u wire %u", g_execs, g_wn);
    CHECK(g_note_ch == DAC_QUAD_B && g_note_code == dac_code16_for_volts(1, 1.5f), "post: ch %d", g_note_ch);
    seq_run_free(&r);
    /* a dac_output that only routes: the plan follows it (it stays best effort itself) */
    g_path = ANALOG_PATH_DAC_5V; g_qch = DAC_QUAD_B;
    CHECK(prep(&r, "def f(bp):\n    bp.dac_output(\"3v3\")\n    sleep(1 * ms)\n    bp.dac_output(\"5v\", 1.0)\n    sleep(1 * ms)\n"
                   "    bp.dac_output(\"5v\")\n    sleep(1 * ms)\n    bp.dac_output(\"5v\", 2.0)\n", NULL, &e) == 0, "prepare: %s", e.msg);
    n = 0;
    for (unsigned i = 0; i < r.nsteps && n < 8; i++) if (r.steps[i].kind == SQ_K_CALL) lv[n++] = r.steps[i].level;
    CHECK(n == 4 && lv[0] == SEQ_LV_BEST_EFFORT && lv[1] == SEQ_LV_BEST_EFFORT && lv[2] == SEQ_LV_BEST_EFFORT && lv[3] == SEQ_LV_BOUNDED,
          "route-only levels %u %u %u %u", lv[0], lv[1], lv[2], lv[3]);
    seq_run_free(&r);
    /* another analog command before: the plan cannot follow it */
    g_path = ANALOG_PATH_DAC_5V; g_qch = DAC_QUAD_B;
    CHECK(prep(&r, "def f(bp):\n    bp.analog_path(\"3v3\")\n    sleep(1 * ms)\n    bp.dac_output(\"5v\", 1.0)\n", NULL, &e) == 0, "prepare: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BEST_EFFORT, "step %u after analog_path", i);
    seq_run_free(&r);
    /* the ADC low range: the handler refuses more than +-5 V on the 12v output */
    g_path = ANALOG_PATH_DAC_12V; g_qch = DAC_QUAD_C; g_range = ADC_RANGE_LOW;
    CHECK(prep(&r, "def f(bp):\n    bp.dac_output(\"12v\", 9.0)\n", NULL, &e) == SEQ_E_STEP, "low range: %d %s", e.code, e.msg);
    seq_run_free(&r);
    g_range = ADC_RANGE_NORMAL;
    return fails == f0;
}

static void test_dac(void)
{
    printf("  dac_out: one DAC_CTRL frame when routed\n");
    dac_quad_set_present(true);
    seq_frame_t f; char code[8], why[160];
    static const struct { const char *path; int idx; analog_path_t p; const char *v; } k[] = {
        { "5v", 1, ANALOG_PATH_DAC_5V, "2.5" }, { "3v3", 0, ANALOG_PATH_DAC_3V3, "1.25" },
        { "12v", 2, ANALOG_PATH_DAC_12V, "-3.3" }, { "cal1", 1, ANALOG_PATH_CAL1, "0.5" },
    };
    for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        board();
        g_path = k[i].p; g_qch = dac_quad_path_channel(k[i].p); g_hold_ready = 0;
        char req[96];
        snprintf(req, sizeof(req), "{\"cmd\":\"dac_out\",\"path\":\"%s\",\"v\":%s}", k[i].path, k[i].v);
        seq_pod_split_session(NULL, true);
        const int rc = seq_pod_split_prep(NULL, req, SQ_SEC_BODY, 0, &f, code, sizeof(code), why, sizeof(why));
        seq_pod_split_session(NULL, false);
        uint8_t want[1 + DAC_QUAD_FRAME_LEN];
        want[0] = DAC_QUAD_FRAME_LEN;
        dac_handler_frame(k[i].idx, k[i].v, want + 1);
        CHECK(rc == SEQ_SPLIT_BOUNDED && f.len == sizeof(want) && !memcmp(f.b, want, sizeof(want)) && (f.flags & SEQ_FF_DAC),
              "%s: level %d (%s), the frame differs from the handler's", req, rc, why);
        if (f.len != sizeof(want) || memcmp(f.b, want, sizeof(want))) { dump("prepare", f.b, f.len); dump("handler", want, sizeof(want)); }
        g_note_ch = -9;
        char pw[96] = "";
        CHECK(seq_pod_post(&f, NULL, pw, sizeof(pw)) == 0 && g_note_ch == k[i].idx && g_note_code == dac_code16_for_volts(k[i].idx, (float)atof(k[i].v)),
              "%s: post noted ch %d code %u", req, g_note_ch, g_note_code);
        /* the static split (the planner) gives the same frame but the code */
        seq_frame_t g;
        CHECK(seq_split_static(req, &g, 0) == 1 && g.len == f.len && !memcmp(g.b, f.b, 4), "%s: static split", req);
    }
    /* the cost: the 5-byte frame + the DAC's update */
    {
        uint32_t lat, ex;
        seq_frame_cost(&f, 256u, &lat, &ex);
        CHECK(lat == SEQ_SPLIT_CALL_NS + SEQ_FPGA_SETUP_NS + 40u * 256u + SEQ_FPGA_DECODE_NS + SEQ_DAC_UPDATE_NS &&
              ex == SEQ_SPLIT_CALL_NS + SEQ_FPGA_SETUP_NS + 40u * 256u + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS, "dac cost lat %u exec %u", lat, ex);
    }
    /* best effort: not routed, no level, no DAC8554, a stream plays */
    struct { analog_path_t path; int ready; const char *req; const char *why; } be[] = {
        { ANALOG_PATH_DAC_3V3, 0, "{\"cmd\":\"dac_out\",\"path\":\"5v\",\"v\":1}", "routes the output first" },
        { ANALOG_PATH_CAL1, 0, "{\"cmd\":\"dac_out\",\"path\":\"5v\",\"v\":1}", "routes the output first" },   /* same channel, K1 moves */
        { ANALOG_PATH_DAC_5V, 0, "{\"cmd\":\"dac_out\",\"path\":\"5v\"}", "only routes" },
        { ANALOG_PATH_DAC_5V, 1, "{\"cmd\":\"dac_out\",\"path\":\"5v\",\"v\":1}", "one-sample waveform" },
        { ANALOG_PATH_DAC_5V, 3, "{\"cmd\":\"dac_out\",\"path\":\"5v\",\"v\":1}", "waveform plays" },
    };
    for (unsigned i = 0; i < sizeof(be) / sizeof(be[0]); i++) {
        board();
        g_path = be[i].path; g_qch = dac_quad_path_channel(be[i].path); g_hold_ready = be[i].ready;
        seq_pod_split_session(NULL, true);
        const int rc = seq_pod_split_prep(NULL, be[i].req, SQ_SEC_BODY, 0, &f, code, sizeof(code), why, sizeof(why));
        seq_pod_split_session(NULL, false);
        CHECK(rc == SEQ_SPLIT_BEST && strstr(why, be[i].why), "case %u: level %d, why %s", i, rc, why);
    }
    CHECK(prep_level_check(), "programs");
    g_hold_ready = 0; g_path = ANALOG_PATH_DAC_5V; g_qch = DAC_QUAD_B;
    dac_quad_set_present(false);
}

/* ---- target_power (power_on / power_off) ---- */
static void test_power(void)
{
    printf("  power: the expander write = the handler's, schedule, async end, state after\n");
    target_power_init();
    /* A delayed USB1 power-on must not revive a DUT after immediate cleanup. */
    CHECK(target_power_schedule(1, true, 50) == 0, "arm 5v");
    CHECK(target_power_schedule(2, true, 50) == 0, "arm external");
    CHECK(target_power_schedule(1, false, 0) == 0, "immediate off");
    CHECK(!target_power_pending(1) && target_power_pending(2), "cancel only 5v");
    g_time_us += 51000;
    target_power_poll();
    CHECK(g_pwr_regs[1] == 0x01, "only external fires: %02x", g_pwr_regs[1]);
    CHECK(target_power_schedule(2, false, 50) == 0, "arm delayed off");
    CHECK(target_power_schedule(2, true, 0) == 0, "immediate on");
    g_time_us += 51000;
    target_power_poll();
    CHECK(g_pwr_regs[1] == 0x01 && !target_power_pending(2), "stale off cancelled");
    target_power_init();
    CHECK(target_power_schedule(1, true, 50) == 0, "queue on before NACK");
    CHECK(target_power_schedule(2, false, 50) == 0, "queue off before NACK");
    g_fail_pwr_write = true;
    CHECK(target_power_schedule(1, false, 0) != 0, "off NACK");
    CHECK(target_power_schedule(2, true, 0) != 0, "on NACK");
    g_fail_pwr_write = false;
    CHECK(!target_power_pending(1) && target_power_pending(2), "only queued off survives NACK");
    g_time_us += 51000;
    target_power_poll();
    CHECK(g_pwr_regs[1] == 0, "both off after deadline");
    /* every register state x every request: the frame's write is the handler's (tca9554_write_pin's RMW) */
    static const char *const req[] = {
        "{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":true}",
        "{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":false}",
        "{\"cmd\":\"target_power\",\"supply\":\"external\",\"enabled\":true}",
        "{\"cmd\":\"target_power\",\"supply\":\"external\",\"enabled\":false}",
    };
    static const uint8_t outs[] = { 0x00, 0x80, 0x01, 0x81 };
    for (unsigned k = 0; k < sizeof(outs); k++) {
        for (unsigned q = 0; q < 4; q++) {
            g_pwr_regs[1] = outs[k];
            seq_frame_t f; char code[8], why[160];
            CHECK(seq_split_static(req[q], &f, 0) == 1 && f.kind == SEQ_FK_I2C && f.res == SEQ_RES_POWER_I2C && (f.flags & SEQ_FF_ASYNC) &&
                  f.b[0] == 3 && f.b[1] == I2C_ADDR_TCA9554_PWR, "%s: static split", req[q]);
            seq_pod_split_session(NULL, true);
            g_i2cn = 0;
            const int rc = seq_pod_split_prep(NULL, req[q], SQ_SEC_BODY, 0, &f, code, sizeof(code), why, sizeof(why));
            seq_pod_split_session(NULL, false);
            CHECK(rc == SEQ_SPLIT_BOUNDED && g_i2cn == 0, "%s: level %d (%s), prepare wrote %u bytes", req[q], rc, why, g_i2cn);
            /* the handler on the same register */
            const int ef = q < 2 ? 1 : 2;
            const bool on = (q & 1u) == 0;
            CHECK(target_power_schedule(ef, on, 0) == 0, "handler");
            CHECK(g_i2cn == 2 && g_i2cw[0] == f.b[2] && g_i2cw[1] == f.b[3], "out %02x %s: frame %02x %02x, handler %02x %02x", outs[k], req[q],
                  f.b[2], f.b[3], g_i2cw[0], g_i2cw[1]);
            /* the post records what target_power_enable records */
            bool en_h = false, en_p = true;
            (void)target_power_get_cached(ef, &en_h, NULL);
            target_power_split_done(ef, !on);
            char pw[96] = "";
            g_prof_cleared = 0;
            CHECK(seq_pod_post(&f, NULL, pw, sizeof(pw)) == 0 && g_prof_cleared == ef, "post: %s", pw);
            (void)target_power_get_cached(ef, &en_p, NULL);
            CHECK(en_p == en_h, "%s: enabled after the post %d, after the handler %d", req[q], en_p, en_h);
        }
    }
    /* a J1 supply or a delay: best effort */
    {
        seq_frame_t f;
        CHECK(seq_split_static("{\"cmd\":\"target_power\",\"supply\":\"3v3\",\"enabled\":true}", &f, 0) == 0, "3v3");
        CHECK(seq_split_static("{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":true,\"delay_ms\":10}", &f, 0) == 0, "delay");
        uint32_t lat, ex;
        CHECK(seq_split_static("{\"cmd\":\"target_power\",\"supply\":\"5v\",\"enabled\":true}", &f, 0) == 1, "5v");
        seq_frame_cost(&f, 0, &lat, &ex);
        CHECK(lat == SEQ_I2C_START_NS + 28u * SEQ_I2C_BIT_NS && ex == SEQ_I2C_START_NS, "power cost lat %u exec %u", lat, ex);
    }
    /* a program: power on at t0, a gpio 5 ms later, power off 1 ms after that */
    seq_run_t r; seq_err_t e;
    g_pwr_regs[1] = 0x00;
    target_power_split_done(1, false);
    CHECK(prep(&r, "def f(bp):\n    bp.power_on(\"5v\")\n    sleep(5 * ms)\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.power_off(\"5v\")\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "step %u level", i);
    CHECK(r.steps[0].comp_ns == SEQ_I2C_START_NS + 28u * SEQ_I2C_BIT_NS && r.steps[0].res == SEQ_RES_POWER_I2C, "power step comp %u", r.steps[0].comp_ns);
    g_i2cn = 0; g_polls = 0; g_async_rc = 0;
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"faults\":[]") && strstr(res, "\"resource\":\"power_i2c\""), "run: %s", res);
    CHECK(g_i2cn == 4 && g_i2cw[1] == 0x80 && g_i2cw[3] == 0x00, "the two writes: %u bytes", g_i2cn);
    CHECK(g_polls >= 2u * 40u, "polled %u times", g_polls);
    CHECK(r.res[0].end_us > r.res[0].issued_us + 300, "power step end %ld issued %ld", (long)r.res[0].end_us, (long)r.res[0].issued_us);
    CHECK(r.res[0].issued_us <= -270 && r.res[0].issued_us >= -300, "issued %ld us before t0 (its write takes 0.28 ms)", (long)r.res[0].issued_us);
    bool en = true;
    (void)target_power_get_cached(1, &en, NULL);
    CHECK(!en, "eFuse 1 off after the run");
    seq_run_free(&r);
    /* a NACK: the step fails and records nothing */
    target_power_split_done(1, false);
    CHECK(prep(&r, "def f(bp):\n    bp.power_on(\"5v\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_async_rc = -1;
    seq_run_sync(&r);
    g_async_rc = 0;
    CHECK(r.result && strstr(r.result, "\"status\":\"failed\"") && strstr(r.result, "I2C transfer failed"), "nack: %s", r.result ? r.result : "");
    (void)target_power_get_cached(1, &en, NULL);
    CHECK(!en, "a failed write records nothing");
    seq_run_free(&r);
    /* two power steps 0.3 ms apart: refused, or a warning with allow_overlap */
    static const char *two = "def f(bp):\n    bp.power_on(\"5v\")\n    sleep(300 * us)\n    bp.power_on(\"external\")\n";
    CHECK(prep(&r, two, NULL, &e) == SEQ_E_SCHEDULE && e.step == 2 && e.other == 0 && !strcmp(e.bp, "power_i2c"),
          "0.3 ms: %d step %d other %d %s | %s", e.code, e.step, e.other, e.bp, e.msg);
    seq_run_free(&r);
    seq_opts_t o = opts(NULL, NULL, 0, true);
    CHECK(prep(&r, two, &o, &e) == 0 && r.steps[2].conflict == 0, "allow_overlap: %d %s", e.code, e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"conflict_with\":0") && g_pwr_regs[1] == 0x81, "overlap run: %s", r.result ? r.result : "");
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.power_on(\"5v\")\n    sleep(600 * us)\n    bp.power_off(\"5v\")\n", NULL, &e) == 0, "0.6 ms: %s", e.msg);
    seq_run_free(&r);
    /* chained: the second moves 0.6 ms on */
    CHECK(prep(&r, "def f(bp):\n    bp.power_on(\"5v\")\n    bp.power_off(\"5v\")\n", NULL, &e) == 0 && (r.steps[1].xf & SEQ_XF_CHAIN) &&
          r.steps[1].t >= (uint64_t)SEQ_POWER_GAP_NS * (SEQ_TICKS_PER_S / 1000000u) / 1000u, "chained: %s", e.msg);
    seq_run_free(&r);
    /* a delayed power change in the program: the plan cannot follow the register afterwards */
    CHECK(prep(&r, "def f(bp):\n    bp.power_on(\"external\", 0.01)\n    sleep(1 * ms)\n    bp.power_on(\"5v\")\n", NULL, &e) == 0, "delay: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_BEST_EFFORT && r.steps[2].level == SEQ_LV_BEST_EFFORT, "after a delay: %u %u", r.steps[0].level, r.steps[2].level);
    seq_run_free(&r);
    /* the bus not free at the step's time */
    CHECK(prep(&r, "def f(bp):\n    bp.power_on(\"5v\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_head_fail = true;
    seq_run_sync(&r);
    g_head_fail = false;
    CHECK(r.result && strstr(r.result, "the I2C bus was not free"), "busy: %s", r.result ? r.result : "");
    seq_run_free(&r);
    g_pwr_regs[1] = 0;
    target_power_split_done(1, false);
    target_power_split_done(2, false);
}

/* ---- sensor faults ---- */

static void test_sensor(void)
{
    printf("  sensor faults: the emulation's config write, the plan follows the bus faults\n");
    seq_frame_t f;
    CHECK(seq_split_static("{\"cmd\":\"sensor_fault\",\"instance\":\"imu\",\"type\":\"no_response\"}", &f, 0) == 1 && f.len == 10 &&
          f.b[1] == CMD_I2C_CONFIG && f.res == SEQ_RES_FPGA, "static: no_response");
    CHECK(seq_split_static("{\"cmd\":\"sensor_fault\",\"instance\":\"imu\",\"type\":\"bus_stuck\"}", &f, 0) == 1, "static: bus_stuck");
    CHECK(seq_split_static("{\"cmd\":\"sensor_fault_clear\",\"instance\":\"imu\"}", &f, 0) == 1, "static: clear");
    CHECK(seq_split_static("{\"cmd\":\"sensor_fault\",\"instance\":\"imu\",\"type\":\"stuck\"}", &f, 0) == 0, "static: an engine fault");
    CHECK(seq_split_static("{\"cmd\":\"sensor_fault\",\"instance\":\"imu\",\"type\":\"no_response\",\"duration_s\":0.01}", &f, 0) == 1,
          "static: a duration (the start is bounded)");

    /* mute at t0, unmute 5 ms later: two bounded config writes, the manager told after each */
    seq_run_t r; seq_err_t e;
    g_sm_run = true; g_sm_i2c = true; g_sm_state = 0; g_sm_posts = g_sm_cmds = 0;
    CHECK(prep(&r, "def f(bp):\n    bp.sensor.fault(\"imu\", \"no_response\")\n    sleep(5 * ms)\n    bp.sensor.fault_clear(\"imu\")\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "step %u level", i);
    g_wn = 0;
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"faults\":[]") != NULL, "run: %s", res);
    CHECK(g_wn == 20 && g_wire[0] == 9 && g_wire[1] == CMD_I2C_CONFIG && g_wire[6] == 0x11 && g_wire[11] == CMD_I2C_CONFIG && g_wire[16] == 0x01,
          "the two config writes (%u bytes): flags %02x then %02x", g_wn, g_wire[6], g_wire[16]);
    CHECK(g_sm_posts == 2 && g_sm_post_type == 0 && g_sm_cmds == 0, "posts %u (last type %u), handler runs %u", g_sm_posts, g_sm_post_type, g_sm_cmds);
    CHECK(r.res[0].late_ns < 2000 && r.res[2].late_ns < 2000, "late %ld %ld ns", (long)r.res[0].late_ns, (long)r.res[2].late_ns);
    CHECK(r.res[0].masked_ns > 20000 && r.res[0].masked_ns < 30000, "masked %u ns (the 9-byte config frame and the guard)", (unsigned)r.res[0].masked_ns);
    seq_run_free(&r);

    /* muted before the run, then bus_stuck: the write keeps the mute; bus_stuck ends by itself, so the clear after it
       runs best effort */
    g_sm_state = SM_SEQ_MUTE; g_sm_posts = g_sm_cmds = 0;
    CHECK(prep(&r, "def f(bp):\n    bp.sensor.fault(\"imu\", \"bus_stuck\", 0.5)\n    sleep(1 * ms)\n    bp.sensor.fault_clear(\"imu\")\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_BOUNDED && r.steps[2].level == SEQ_LV_BEST_EFFORT, "levels %u %u", r.steps[0].level, r.steps[2].level);
    g_wn = 0;
    seq_run_sync(&r);
    CHECK(g_wn == 10 && g_wire[6] == 0x31, "mute and stuck: flags %02x", g_wire[6]);
    CHECK(g_sm_posts == 1 && g_sm_post_type == 6 && g_sm_post_us == 500000u && g_sm_cmds == 1, "posts %u type %u (%u us), handler runs %u",
          g_sm_posts, g_sm_post_type, (unsigned)g_sm_post_us, g_sm_cmds);
    seq_run_free(&r);
    /* bus_stuck over 1 s: refused before anything runs, as the handler refuses it */
    g_sm_state = 0;
    CHECK(prep(&r, "def f(bp):\n    bp.sensor.fault(\"imu\", \"bus_stuck\", 2)\n", NULL, &e) == SEQ_E_STEP && strstr(e.msg, "at most 1 s"), "bus_stuck 2 s: %d %s",
          e.code, e.msg);
    seq_run_free(&r);
    /* no_response with a duration: bounded start, then the plan stops following the instance */
    CHECK(prep(&r, "def f(bp):\n    bp.sensor.fault(\"imu\", \"no_response\", 0.002)\n    sleep(1 * ms)\n    bp.sensor.fault_clear(\"imu\")\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_BOUNDED && r.steps[2].level == SEQ_LV_BEST_EFFORT, "levels %u %u", r.steps[0].level, r.steps[2].level);
    seq_run_free(&r);

    /* an engine fault (best effort) first: the plan stops following the manager */
    g_sm_state = 0;
    CHECK(prep(&r, "def f(bp):\n    bp.sensor.fault(\"imu\", \"stuck\")\n    sleep(1 * ms)\n    bp.sensor.fault(\"imu\", \"no_response\")\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_BEST_EFFORT && r.steps[2].level == SEQ_LV_BEST_EFFORT, "levels %u %u", r.steps[0].level, r.steps[2].level);
    seq_run_free(&r);
    /* other faults on already, an SPI sensor's bus_stuck, a sensor that does not run: best effort */
    static const struct { uint8_t state; bool i2c, run; const char *src; } be[] = {
        { SM_SEQ_OTHER, true, true, "def f(bp):\n    bp.sensor.fault_clear(\"imu\")\n" },
        { 0, false, true, "def f(bp):\n    bp.sensor.fault(\"imu\", \"bus_stuck\")\n" },
        { 0, true, false, "def f(bp):\n    bp.sensor.fault(\"imu\", \"no_response\")\n" },
        { 0, true, true, "def f(bp):\n    bp.sensor.fault(\"other\", \"no_response\")\n" },
    };
    for (unsigned k = 0; k < sizeof(be) / sizeof(be[0]); k++) {
        g_sm_state = be[k].state; g_sm_i2c = be[k].i2c; g_sm_run = be[k].run;
        CHECK(prep(&r, be[k].src, NULL, &e) == 0 && r.steps[0].level == SEQ_LV_BEST_EFFORT, "case %u: level %u (%s)", k, r.steps[0].level, e.msg);
        seq_run_free(&r);
    }
    /* the instance stopped between prepare and the step: the write went out, the step fails */
    g_sm_state = 0; g_sm_i2c = true; g_sm_run = true;
    CHECK(prep(&r, "def f(bp):\n    bp.sensor.fault(\"imu\", \"no_response\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_sm_run = false;
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "stopped before its fault was recorded"), "gone: %s", r.result ? r.result : "");
    seq_run_free(&r);
    g_sm_run = true;
}

/* ---- can.write ---- */
typedef struct { const char *json; bool bus_fd; int rc; uint32_t id; bool ext, rtr, fd, brs; uint8_t dlc; } can_case_t;
static void test_can(void)
{
    printf("  can.write: the head resolves to the handler's frame at the step\n");
    /* what handle_can_write's can_parse_frame makes of each request on a classic or an FD bus */
    static const can_case_t k[] = {
        { "{\"cmd\":\"can_write\",\"id\":291,\"ext\":false,\"rtr\":false,\"data\":[1,2]}", false, 0, 291, false, false, false, true, 2 },
        { "{\"cmd\":\"can_write\",\"id\":291,\"ext\":false,\"rtr\":false,\"data\":[1,2]}", true, 0, 291, false, false, true, true, 2 },
        { "{\"cmd\":\"can_write\",\"id\":256,\"ext\":false,\"rtr\":true}", true, 0, 256, false, true, false, true, 0 },
        { "{\"cmd\":\"can_write\",\"id\":256,\"ext\":false,\"rtr\":true,\"fd\":true}", true, -1, 0, false, false, false, false, 0 },
        { "{\"cmd\":\"can_write\",\"id\":417001744,\"ext\":true,\"rtr\":false,\"data\":[1,2,3],\"fd\":false,\"brs\":false}", true, 0, 417001744, true, false, false, false, 3 },
        { "{\"cmd\":\"can_write\",\"id\":2047,\"ext\":false,\"rtr\":false,\"data\":[0,1,2,3,4,5,6,7,8,9,10,11],\"brs\":false}", false, -1, 0, false, false, false, false, 0 },
        { "{\"cmd\":\"can_write\",\"id\":2047,\"ext\":false,\"rtr\":false,\"data\":[0,1,2,3,4,5,6,7,8,9,10,11],\"brs\":false}", true, 0, 2047, false, false, true, false, 12 },
        { "{\"cmd\":\"can_write\",\"id\":5,\"ext\":false,\"rtr\":false,\"data\":[9],\"fd\":true}", false, 0, 5, false, false, true, true, 1 },
    };
    for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        seq_frame_t f;
        CHECK(seq_split_static(k[i].json, &f, 0) == 1 && f.kind == SEQ_FK_CAN && f.res == SEQ_RES_CAN1 && !(f.flags & SEQ_FF_ASYNC), "%u: split", i);
        can_frame_t c;
        const int rc = can_seq_decode(f.b + 1, f.b[0], k[i].bus_fd, &c);
        CHECK(rc == k[i].rc, "%u: decode %d", i, rc);
        if (rc == 0)
            CHECK(c.id == k[i].id && c.ext == k[i].ext && c.rtr == k[i].rtr && c.fd == k[i].fd && c.brs == k[i].brs && c.dlc == k[i].dlc &&
                  (c.dlc == 0 || (c.data[0] == (i == 7 ? 9 : i == 6 ? 0 : 1) && c.data[c.dlc - 1] == (i == 6 ? 11 : i == 4 ? 3 : i == 7 ? 9 : 2))),
                  "%u: id %u ext %d rtr %d fd %d brs %d dlc %u", i, c.id, c.ext, c.rtr, c.fd, c.brs, c.dlc);
    }
    {   /* 33 data bytes: best effort */
        char j[256] = "{\"cmd\":\"can_write\",\"id\":1,\"data\":[0";
        for (int b = 1; b < 33; b++) snprintf(j + strlen(j), sizeof(j) - strlen(j), ",%d", b);
        strncat(j, "],\"fd\":true}", sizeof(j) - strlen(j) - 1);
        seq_frame_t f;
        CHECK(seq_split_static(j, &f, 0) == 0, "33 bytes");
        j[strlen(j) - 15] = 0;   /* drop the 33rd byte and the tail: 32 bytes */
        strncat(j, "],\"fd\":true}", sizeof(j) - strlen(j) - 1);
        CHECK(seq_split_static(j, &f, 0) == 1 && f.b[0] == 6 + 32, "32 bytes: %s", j);
        uint32_t lat, ex;
        seq_frame_cost(&f, 0, &lat, &ex);
        CHECK(lat == SEQ_CAN_PUT_NS + SEQ_CAN_SOF_NS && ex == SEQ_CAN_PUT_NS, "can cost lat %u exec %u", lat, ex);
    }
    /* a program: two frames chained, one 1 ms later; then the bus refusing one */
    seq_run_t r; seq_err_t e;
    CHECK(prep(&r, "def f(bp):\n    bp.can.write(0x123, b\"\\x01\\x02\")\n    bp.can.write(0x124, [3])\n    sleep(1 * ms)\n    bp.can.write(0x7FF, [1, 2, 3, 4], fd=True)\n", NULL, &e) == 0,
          "prepare: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED && r.steps[i].res == SEQ_RES_CAN1, "step %u", i);
    CHECK(r.steps[1].xf & SEQ_XF_CHAIN, "chained");
    g_execs = 0;
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && strstr(r.result, "\"resource\":\"can1\"") && g_execs == 3, "run: %s", r.result ? r.result : "");
    CHECK(g_head[0] == 10 && g_head[1] == 0xFF && g_head[2] == 0x07 && g_head[5] == (SEQ_CAN_FD | SEQ_CAN_FD_SET | SEQ_CAN_BRS) && g_head[6] == 4, "last head");
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.can.write(0x123, [1])\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_head_fail = true;
    seq_run_sync(&r);
    g_head_fail = false;
    CHECK(r.result && strstr(r.result, "\"status\":\"failed\"") && strstr(r.result, "CAN frame was refused"), "refused: %s", r.result ? r.result : "");
    seq_run_free(&r);
}

/* ---- adc_read ---- */
static void test_adc(void)
{
    printf("  adc_read: the capture command timed, the value read back after\n");
    seq_run_t r; seq_err_t e;
    seq_frame_t f;
    CHECK(seq_split_static("{\"cmd\":\"adc_read\",\"source\":\"ext\"}", &f, 0) == 1 && f.res == SEQ_RES_ADC && (f.flags & SEQ_FF_PRE) &&
          (f.flags & SEQ_FF_VALUE) && f.b[0] == 11 && f.b[1] == 0x31, "static split");
    CHECK(seq_split_static("{\"cmd\":\"adc_read\",\"source\":\"ext\"}", &f, 39) == 1 && f.b[0] == 5 && f.b[1] == 0x20, "static split, gateware 39");
    CHECK(seq_split_static("{\"cmd\":\"adc_read\",\"source\":\"ext\",\"range\":\"low\"}", &f, 0) == 0, "range: best effort");
    CHECK(seq_split_static("{\"cmd\":\"adc_read\",\"source\":\"3v3\"}", &f, 0) == 0, "a DAC path: the handler refuses");
    /* routed before the run: bounded; the check and the return see the read-back value */
    g_path = ANALOG_PATH_ADC_EXT; g_adc_armed = g_adc_posts = 0;
    static const char *one = "def f(bp):\n    v = bp.adc_read(\"ext\")\n    check(v > 1.0, \"low\")\n    return v * 2\n";
    CHECK(prep(&r, one, NULL, &e) == 0 && r.steps[0].level == SEQ_LV_BOUNDED && r.steps[0].res == SEQ_RES_ADC, "prepare: %s", e.msg);
    uint32_t lat, ex;
    seq_frame_cost((const seq_frame_t *)(const void *)(r.pool + r.steps[0].frame), 256u, &lat, &ex);
    CHECK(r.steps[0].comp_ns == lat && lat > 22000u + 3000u && lat < 30000u && r.steps[0].win_ns < SEQ_WINDOW_MAX_NS, "lat %u win %u", lat, r.steps[0].win_ns);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"faults\":[]") && strstr(res, "\"resource\":\"adc\"") && g_adc_posts == 1 && g_adc_armed == 0 && r.res[0].value == 1.25 &&
          strstr(res, "\"value\":2.5") && strstr(res, "\"data\":{\"value\":1.25}"), "run: %s", res);
    seq_run_free(&r);
    /* the arm before the window takes 23 us (bench): a read at t0 and one chained after it are still on time */
    g_pre_cost = 23u * (SEQ_TICKS_PER_S / 1000000u);
    CHECK(prep(&r, "def f(bp):\n    v = bp.adc_read(\"ext\")\n    w = bp.adc_read(\"ext\")\n    sleep(1 * ms)\n    x = bp.adc_read(\"ext\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]"), "pre cost: %s", r.result ? r.result : "");
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL) CHECK(r.res[i].late_ns < 2000, "step %u late %ld ns with a 23 us arm", i, (long)r.res[i].late_ns);
    g_pre_cost = 0;
    seq_run_free(&r);
    /* a failing check: the value came back before it */
    g_adc_mv = 800;
    CHECK(prep(&r, one, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "check failed: low"), "check: %s", r.result ? r.result : "");
    g_adc_mv = 1250;
    seq_run_free(&r);
    /* not routed: best effort (the handler routes and settles) */
    g_path = ANALOG_PATH_DAC_5V; g_qch = DAC_QUAD_B;
    CHECK(prep(&r, one, NULL, &e) == 0 && r.steps[0].level == SEQ_LV_BEST_EFFORT, "unrouted: %u", r.steps[0].level);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"value\":2.6"), "best effort: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* routed 5 ms before the run (15 ms left to settle): a read 10 ms into the body runs best effort, 16 ms in bounded */
    g_path = ANALOG_PATH_ADC_EXT; g_settle_left = 15;
    CHECK(prep(&r, "def f(bp):\n    sleep(10 * ms)\n    v = bp.adc_read(\"ext\")\n", NULL, &e) == 0 && r.steps[1].level == SEQ_LV_BEST_EFFORT,
          "10 ms after a fresh route: %u", r.steps[1].level);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    sleep(16 * ms)\n    v = bp.adc_read(\"ext\")\n", NULL, &e) == 0 && r.steps[1].level == SEQ_LV_BOUNDED,
          "16 ms after a fresh route: %u", r.steps[1].level);
    seq_run_free(&r);
    g_settle_left = 0;
    /* a level change on the route it has is no route change: the read right after it stays bounded */
    g_path = ANALOG_PATH_CAL1; g_qch = DAC_QUAD_B;
    CHECK(prep(&r, "def f(bp):\n    bp.dac_output(\"cal1\", 2.0)\n    sleep(1 * ms)\n    v = bp.adc_read(\"cal1\")\n", NULL, &e) == 0 &&
          r.steps[0].level == SEQ_LV_BOUNDED && r.steps[2].level == SEQ_LV_BOUNDED, "level change: %u %u %s", r.steps[0].level, r.steps[2].level, e.msg);
    seq_run_free(&r);
    /* routed in the program: bounded only 20 ms after */
    g_path = ANALOG_PATH_DAC_5V; g_qch = DAC_QUAD_B;
    CHECK(prep(&r, "def f(bp):\n    bp.dac_output(\"cal1\")\n    sleep(5 * ms)\n    v = bp.adc_read(\"cal1\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(r.steps[2].level == SEQ_LV_BEST_EFFORT, "5 ms: %u", r.steps[2].level);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.dac_output(\"cal1\")\n    sleep(25 * ms)\n    v = bp.adc_read(\"cal1\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(r.steps[2].level == SEQ_LV_BOUNDED, "25 ms: %u", r.steps[2].level);
    seq_run_free(&r);
    /* the burst not settled: the step fails with the handler's text */
    g_path = ANALOG_PATH_ADC_EXT; g_adc_bad = true; g_adc_posts = 0;
    CHECK(prep(&r, one, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    g_adc_bad = false;
    CHECK(r.result && strstr(r.result, "\"status\":\"failed\"") && strstr(r.result, "input not settled on adc_ext") && g_adc_posts == 1, "not settled: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* the ADC busy at the step: no window, a fault */
    g_adc_busy = true; g_execs = 0;
    CHECK(prep(&r, one, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    g_adc_busy = false;
    CHECK(r.result && strstr(r.result, "the ADC busy") && g_execs == 0, "busy: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* two reads 0.1 ms apart: refused; chained: 0.2 ms apart */
    CHECK(prep(&r, "def f(bp):\n    v = bp.adc_read(\"ext\")\n    sleep(100 * us)\n    w = bp.adc_read(\"ext\")\n", NULL, &e) == SEQ_E_SCHEDULE && !strcmp(e.bp, "adc"),
          "0.1 ms: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    g_adc_posts = 0;
    CHECK(prep(&r, "def f(bp):\n    v = bp.adc_read(\"ext\")\n    w = bp.adc_read(\"ext\")\n    return w - v\n", NULL, &e) == 0 && (r.steps[1].xf & SEQ_XF_CHAIN) &&
          r.steps[1].t >= (uint64_t)SEQ_ADC_BUSY_NS * (SEQ_TICKS_PER_S / 1000000u) / 1000u, "chained: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && g_adc_posts == 2 && g_adc_armed == 0, "two: %s", r.result ? r.result : "");
    seq_run_free(&r);
    g_path = ANALOG_PATH_DAC_5V; g_qch = DAC_QUAD_B;
}

/* ---- spi.xfer / i2c.write ---- */
static void test_bus(void)
{
    printf("  bus writes: the handler's first frames timed, its tail after\n");
    seq_frame_t f;
    /* spi.xfer: CMD_SPI_CS 1, then SWD_FEED with the bytes bit-reversed (fpga_spi_cs, fpga_spi_xfer) */
    CHECK(seq_split_static("{\"cmd\":\"spi_xfer\",\"tx\":\"AQID\"}", &f, 0) == 1 && f.res == SEQ_RES_BUS && (f.flags & SEQ_FF_PRE), "spi split");
    static const uint8_t spi_want[] = { 2, 0x56, 1, 6, 0x51, 3, 0, 0x80, 0x40, 0xC0 };
    CHECK(f.len == sizeof(spi_want) && !memcmp(f.b, spi_want, sizeof(spi_want)), "spi frames");
    if (f.len != sizeof(spi_want) || memcmp(f.b, spi_want, sizeof(spi_want))) dump("spi", f.b, f.len);
    CHECK(seq_split_static("{\"cmd\":\"spi_xfer\",\"tx\":\"AQIDBAUGBwgJCgsM\"}", &f, 0) == 1, "12 bytes");
    CHECK(seq_split_static("{\"cmd\":\"spi_xfer\",\"tx\":\"AQIDBAUGBwgJCgsMDQ\"}", &f, 0) == 0, "13 bytes: best effort");
    CHECK(seq_split_static("{\"cmd\":\"spi_xfer\",\"tx\":\"AQID\",\"cs\":\"hold\"}", &f, 0) == 0, "cs hold: best effort");
    /* i2c.write: i2c_txn_xfer's tokens in one SWD_FEED */
    static const uint8_t w[] = { 0x10, 0xAB };
    i2c_txn_t t;
    CHECK(i2c_txn_xfer(&t, 0x50, w, 2, 0) == 0, "txn");
    CHECK(seq_split_static("{\"cmd\":\"i2c_xfer\",\"addr\":80,\"write\":\"EKs\"}", &f, 0) == 1 && f.b[0] == 3 + t.ntok && f.b[1] == 0x51 &&
          f.b[2] == t.ntok && f.b[3] == 0 && !memcmp(f.b + 4, t.tok, t.ntok), "i2c tokens");
    {   /* the START: the token (4th byte) + its two half bits (10 us at 100 kHz), over the link and replayed */
        uint32_t lat, ex;
        seq_frame_cost(&f, 0, &lat, &ex);
        CHECK(f.extra_us == SEQ_I2C_START_US_DEF && lat == SEQ_SPLIT_CALL_NS + SEQ_FPGA_SETUP_NS + 32u * 256u + SEQ_FPGA_DECODE_NS + 10000u + SEQ_I2C_START_FIX_NS,
              "i2c START lat %u", lat);
        const uint32_t h = seq_hard_lat_hclk(&f);   /* 4 * 8 clocks + 7.5 + 10.3 us: about 11.97 us */
        CHECK(h == 2u * 4u * SEQ_HARD_P + SEQ_HARD_DECODE_HCLK + 494u, "i2c START hard %u hclk", h);
    }
    CHECK(seq_split_static("{\"cmd\":\"i2c_xfer\",\"addr\":80,\"write\":\"EKs\",\"read\":2}", &f, 0) == 0, "write_read: best effort");
    CHECK(seq_split_static("{\"cmd\":\"i2c_xfer\",\"addr\":80,\"write\":\"AQIDBAUGBw\"}", &f, 0) == 0, "7 bytes: best effort");
    /* a session before the run: bounded, the tail after */
    seq_run_t r; seq_err_t e;
    g_spi_armed = true; g_i2c_armed = false; g_cs_held = false; g_spi_posts = 0;
    CHECK(prep(&r, "def f(bp):\n    bp.spi.xfer(b\"\\x01\\x02\\x03\")\n    bp.spi.xfer(b\"\\x04\")\n", NULL, &e) == 0 &&
          r.steps[0].level == SEQ_LV_BOUNDED && r.steps[1].level == SEQ_LV_BOUNDED && r.steps[0].res == SEQ_RES_BUS, "prepare: %s", e.msg);
    CHECK((r.steps[1].xf & SEQ_XF_CHAIN) && r.steps[1].t >= 25u * (SEQ_TICKS_PER_S / 1000000u), "chained after the transfer (24 us at 1 MHz)");
    CHECK(r.steps[0].win_ns < 30000u, "spi window %u", r.steps[0].win_ns);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && strstr(r.result, "\"resource\":\"bus\"") && g_spi_posts == 2 && g_bus_n == 1, "spi run: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* no session before the run, opened in setup: the plan follows it */
    g_spi_armed = false;
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.spi.start(1, 2, 3, 4)\n    bp.spi.xfer(b\"\\x01\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].sec == SQ_SEC_BODY && r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "after spi.start: %u", r.steps[i].level);
    g_spi_posts = 0;
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && g_spi_posts == 1, "setup run: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* stopped in the program, or CS held before the run: best effort */
    g_spi_armed = true;
    CHECK(prep(&r, "def f(bp):\n    bp.spi.stop()\n    sleep(1 * ms)\n    bp.spi.xfer(b\"\\x01\")\n", NULL, &e) == 0 && r.steps[2].level == SEQ_LV_BEST_EFFORT, "after stop: %s", e.msg);
    seq_run_free(&r);
    g_cs_held = true;
    CHECK(prep(&r, "def f(bp):\n    bp.spi.xfer(b\"\\x01\")\n", NULL, &e) == 0 && r.steps[0].level == SEQ_LV_BEST_EFFORT, "cs held");
    g_cs_held = false;
    seq_run_free(&r);
    /* the tail fails: the step fails with the handler's text */
    CHECK(prep(&r, "def f(bp):\n    bp.spi.xfer(b\"\\x01\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_bus_fail = true;
    seq_run_sync(&r);
    g_bus_fail = false;
    CHECK(r.result && strstr(r.result, "\"status\":\"failed\"") && strstr(r.result, "spi transfer failed"), "tail fails: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* the session gone at the step: no window */
    CHECK(prep(&r, "def f(bp):\n    bp.spi.xfer(b\"\\x01\")\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_spi_armed = false; g_execs = 0;
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "bus session gone") && g_execs == 0, "gone: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* i2c.write bounded, i2c.read best effort */
    g_i2c_armed = true; g_i2c_posts = 0;
    CHECK(prep(&r, "def f(bp):\n    bp.i2c.write(0x50, b\"\\x10\\xab\")\n    sleep(1 * ms)\n    bp.i2c.read(0x50, 2)\n", NULL, &e) == 0 &&
          r.steps[0].level == SEQ_LV_BOUNDED && r.steps[2].level == SEQ_LV_BEST_EFFORT, "i2c prepare: %s", e.msg);
    CHECK(r.steps[0].win_ns < 40000u, "i2c window %u", r.steps[0].win_ns);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && g_i2c_posts == 1 && g_bus_n == 2, "i2c run: %s", r.result ? r.result : "");
    seq_run_free(&r);
    g_i2c_armed = g_spi_armed = false;
}

static void test_late(void)
{
    printf("  a late step: a timing warning\n");
    seq_run_t r; seq_err_t e;
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    bp.gpio(3).high()\n", NULL, &e) == 0, "prepare: %s", e.msg);
    g_exec_extra = 1500u * (SEQ_TICKS_PER_S / 1000000u);   /* every write takes 1.5 ms longer: the next is late */
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"cat\":\"timing\",\"step\":2,"), "timing fault: %s", res);
    CHECK(strstr(res, "\"status\":\"done\"") && strstr(res, "\"ok\":true"), "a warning only: %s", res);
    seq_run_free(&r);
}

static void test_schedule(void)
{
    printf("  schedule: link, guard, window cap, stepper, allow_overlap\n");
    seq_run_t r; seq_err_t e;
    /* two writes 2 us apart on the link */
    static const char *close = "def f(bp):\n    bp.gpio(3).high()\n    sleep(2 * us)\n    bp.gpio(4).high()\n";
    CHECK(prep(&r, close, NULL, &e) == SEQ_E_SCHEDULE && e.step == 2 && e.line == 4 && e.other == 0 && !strcmp(e.bp, "fpga"),
          "link conflict: %d step %d line %u other %d %s | %s", e.code, e.step, e.line, e.other, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(strstr(e.msg, "two pin writes on the FPGA link (lines 2 and 4) come 2 us apart; they need ") && strstr(e.fix, "sleep at least ") &&
          strstr(e.fix, "us between them, or pass allow_overlap=True"), "link conflict wording: %s | %s", e.msg, e.fix);
    /* far enough: the write (~8.7 us with the executor's call) + the guard (5 us) + the loop's margin (2.5 us) */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(17 * us)\n    bp.gpio(4).high()\n", NULL, &e) == 0, "17 us: %s", e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(16 * us)\n    bp.gpio(4).high()\n", NULL, &e) == SEQ_E_SCHEDULE, "16 us: %d", e.code);
    seq_run_free(&r);
    /* inside the guard */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(9 * us)\n    bp.gpio(4).high()\n", NULL, &e) == SEQ_E_SCHEDULE, "guard: %d", e.code);
    seq_run_free(&r);
    /* no sleep between them: the second chains (moved after the first write + the guard), later steps move too */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    bp.gpio(4).high()\n", NULL, &e) == 0,
          "chained: %s", e.msg);
    {
        const double t1 = (double)r.steps[1].t * 1e6 / SEQ_TICKS_PER_S, t3 = (double)r.steps[3].t * 1e6 / SEQ_TICKS_PER_S;
        CHECK((r.steps[1].xf & SEQ_XF_CHAIN) && !(r.steps[0].xf & SEQ_XF_CHAIN) && !(r.steps[3].xf & SEQ_XF_CHAIN), "chain flags");
        CHECK(t1 > 15.5 && t1 < 16.5, "chained step at %.2f us (write end + guard + margin)", t1);
        CHECK(t3 > 1015.5 && t3 < 1016.5, "the step after the sleep moved with it: %.2f us", t3);
        CHECK(r.steps[1].level == SEQ_LV_BOUNDED, "chained stays bounded");
    }
    g_loop_cost = 2 * (SEQ_TICKS_PER_S / 1000000u);   /* the executor's loop: 2 us between two windows */
    seq_run_sync(&r);
    g_loop_cost = 0;
    CHECK(r.res[1].late_ns < 300 && r.res[1].masked_ns >= SEQ_GUARD_NS, "chained step late %d ns, masked %u ns", r.res[1].late_ns, r.res[1].masked_ns);
    CHECK(r.result && strstr(r.result, "\"chained\":true") && strstr(r.result, "\"faults\":[]"), "chained result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* chained trains: the second starts after the first ends */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio.pulse(5, 100 * us, 3)\n    bp.gpio.pulse(5, 100 * us)\n", NULL, &e) == 0, "chained trains: %s", e.msg);
    CHECK((r.steps[1].xf & SEQ_XF_CHAIN) && (double)r.steps[1].t * 1e6 / SEQ_TICKS_PER_S >= 605.0, "second train at %.1f us",
          (double)r.steps[1].t * 1e6 / SEQ_TICKS_PER_S);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]") && la_pins_fn(5) == LA_FN_STEP, "chained trains ran: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* an at() is explicit: a chain does not move it, a collision is refused */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    bp.gpio(3).low()\n    at(15 * us)\n    bp.gpio(4).high()\n", NULL, &e) == SEQ_E_SCHEDULE,
          "at after a chain: %d %s", e.code, e.msg);
    seq_run_free(&r);
    /* allow_overlap: it runs, the result marks the pair */
    seq_opts_t o = opts(NULL, NULL, 0, true);
    CHECK(prep(&r, close, &o, &e) == 0, "allow_overlap: %s", e.msg);
    CHECK(r.steps[2].conflict == 0, "conflict_with %d", r.steps[2].conflict);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"conflict_with\":0"), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* a second train while the first runs (100 steps x 200 us = 20 ms) */
    static const char *trains = "def f(bp):\n    bp.la_step(5, 100, 100 * us)\n    sleep(1 * ms)\n    bp.la_step(6, 1, 100 * us)\n";
    CHECK(prep(&r, trains, NULL, &e) == SEQ_E_SCHEDULE && !strcmp(e.bp, "stepper") && e.other == 0, "stepper: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    /* a train longer than 73.8 s ends where it ends (train_ns * ticks/s passed 2^64): 1000 steps x 80 ms = 80 s; its pin is
       the train's until then */
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 1000, 40 * ms)\n    sleep(75)\n    bp.gpio(5).high()\n", NULL, &e) != 0,
          "a gpio on the train's pin at 75 s");
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 1000, 40 * ms)\n    sleep(81)\n    bp.gpio(5).high()\n", NULL, &e) == 0,
          "a gpio on the train's pin after it ended at 80 s: %s", e.msg);
    seq_run_free(&r);
    /* the stepper engine through a train longer than 4.29 s (its frame holds 32 bits of ns): 80 s here */
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 1000, 40 * ms)\n    sleep(10)\n    bp.la_step(6, 1, 100 * us)\n", NULL, &e) == SEQ_E_SCHEDULE &&
          !strcmp(e.bp, "stepper"), "a second train 10 s into an 80 s one: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 1000, 40 * ms)\n    sleep(81)\n    bp.la_step(6, 1, 100 * us)\n", NULL, &e) == 0,
          "a second train after an 80 s one: %s", e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 2, 100 * us)\n    sleep(1 * ms)\n    bp.la_step(6, 1, 100 * us)\n", NULL, &e) == 0, "trains apart: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"faults\":[]"), "two trains: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* the window cap: trigger_out + mark_steps + a la_step with its direction pin in one write */
    o = opts("TRIG", "LA2", 0, false);
    const int rc = prep(&r, "def f(bp):\n    bp.la_step(5, 1, 100 * us, 6, 1)\n", &o, &e);
    CHECK(rc == 0 || rc == SEQ_E_SCHEDULE, "cap: %d %s", rc, e.msg);
    if (rc == 0) CHECK(r.steps[0].win_ns <= SEQ_WINDOW_MAX_NS, "window %u ns", r.steps[0].win_ns);
    seq_run_free(&r);
    /* the same on the slower link (/128): longer than the cap, refused whatever allow_overlap says */
    g_bit = 512u;
    o.allow_overlap = true;
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 1, 100 * us, 6, 1)\n", &o, &e) == SEQ_E_SCHEDULE && strstr(e.msg, "bp.la_step at line 2 would mask interrupts"),
          "window cap: %d %s", e.code, e.msg);
    seq_run_free(&r);
    g_bit = 256u;
}

static void test_require(void)
{
    printf("  require\n");
    seq_run_t r; seq_err_t e;
    seq_opts_t o = opts(NULL, NULL, SEQ_REQ_BOUNDED, false);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.adc_read(\"ext\")\n", &o, &e) == SEQ_E_LEVEL &&
          e.step == 2 && e.line == 4 && strstr(e.msg, "adc_read"), "require: %d step %d line %u %s", e.code, e.step, e.line, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, k_prog, &o, &e) == 0, "all bounded: %s", e.msg);
    seq_run_free(&r);
    o.require = SEQ_REQ_HARD;
    CHECK(prep(&r, k_prog, &o, &e) == SEQ_E_LEVEL && strstr(e.msg, "the gateware has no hard timing") && e.res == SEQ_REQ_HARD &&
          e.other == SEQ_LV_BOUNDED && e.step == 0 && e.line == 2, "hard: %d %s", e.code, e.msg);
    seq_run_free(&r);
    o.require = SEQ_REQ_NONE;
    /* a pin an unsplit step changed is not known any more: best effort after it */
    CHECK(prep(&r, "def f(bp):\n    bp.pull(1, \"up\")\n    sleep(1 * ms)\n    bp.gpio(1).low()\n    sleep(1 * ms)\n    bp.gpio(5).low()\n", &o, &e) == 0,
          "unknown: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_BEST_EFFORT && r.steps[2].level == SEQ_LV_BEST_EFFORT && r.steps[4].level == SEQ_LV_BOUNDED,
          "levels %u %u %u", r.steps[0].level, r.steps[2].level, r.steps[4].level);
    seq_run_sync(&r);
    CHECK(la_pins_fn(1) == LA_FN_GPIO && la_pins_level(1) == 0 && la_pins_fn(5) == LA_FN_GPIO, "state after a mixed run");
    CHECK(r.result && strstr(r.result, "\"level\":\"best_effort\"") && strstr(r.result, "\"unsplit\":true"), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* a refused step in the body: the handler's code */
    CHECK(prep(&r, "def f(bp):\n    bp.la_step(5, 100, 100 * us)\n    sleep(1 * ms)\n    bp.gpio(5).high()\n", NULL, &e) == SEQ_E_STEP &&
          !strcmp(e.bp, "BP0031") && e.step == 2, "refused: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
}

static void test_trigger_mark(void)
{
    printf("  trigger_out and mark_steps\n");
    seq_run_t r; seq_err_t e;
    /* the builtin: a 1 us pulse (one step of the stepper) */
    CHECK(prep(&r, "def f(bp):\n    bp.trigger_out(\"LA7\")\n    sleep(1 * ms)\n    bp.gpio(3).high()\n", NULL, &e) == 0, "builtin: %s", e.msg);
    CHECK((r.steps[0].xf & SEQ_XF_TRIGGER) && r.steps[0].level == SEQ_LV_BOUNDED, "trigger step");
    seq_run_sync(&r);
    const uint16_t w1 = step_delay_wire(1, 59);
    const uint8_t want[] = { 6, CMD_GPIO_STEP, 6, 1, 0, (uint8_t)w1, (uint8_t)(w1 >> 8), 3, CMD_GPIO_SET, 2, 1 };
    CHECK(g_wn == sizeof(want) && !memcmp(g_wire, want, sizeof(want)), "trigger wire");
    if (g_wn != sizeof(want) || memcmp(g_wire, want, sizeof(want))) dump("got", g_wire, g_wn);
    CHECK(r.result && strstr(r.result, "\"trigger\":true"), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* the builtin as a level: the pin's asserted state */
    CHECK(prep(&r, "def f(bp):\n    bp.trigger_out(\"LA7\", level=1)\n", NULL, &e) == 0, "level: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_wn == 4 && g_wire[1] == CMD_GPIO_SET && g_wire[2] == 6 && g_wire[3] == 1, "level wire");
    seq_run_free(&r);
    /* the run option: a pulse on TRIG (LA1) at t0, its own write when the first step is far */
    seq_opts_t o = opts("TRIG", NULL, 0, false);
    CHECK(prep(&r, "def f(bp):\n    sleep(1 * ms)\n    bp.gpio(3).high()\n", &o, &e) == 0, "option: %s", e.msg);
    CHECK(r.trig_la == 1 && r.trig_step < 0, "trig la %d step %d", r.trig_la, r.trig_step);
    seq_run_sync(&r);
    const uint8_t want2[] = { 6, CMD_GPIO_STEP, 0, 1, 0, (uint8_t)w1, (uint8_t)(w1 >> 8), 3, CMD_GPIO_SET, 2, 1 };
    CHECK(g_wn == sizeof(want2) && !memcmp(g_wire, want2, sizeof(want2)), "option wire");
    if (g_wn != sizeof(want2) || memcmp(g_wire, want2, sizeof(want2))) dump("got", g_wire, g_wn);
    CHECK(r.result && strstr(r.result, "\"trigger_out\":{\"la\":1,\"issued_us\":"), "result: %s", r.result ? r.result : "");
    CHECK(la_pins_fn(1) == LA_FN_NONE, "LA1 back after the pulse (the plan put the ended pulse away): fn %d", (int)la_pins_fn(1));
    seq_run_free(&r);
    /* the first step right at t0: the pulse rides in its write */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", &o, &e) == 0, "merged: %s", e.msg);
    CHECK(r.trig_step == 0, "merged into step %d", r.trig_step);
    seq_run_sync(&r);
    CHECK(g_execs == 1 && g_wn == sizeof(want2) && !memcmp(g_wire, want2, sizeof(want2)), "merged wire (%u writes)", g_execs);
    CHECK(r.result && strstr(r.result, "\"with_step\":0"), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* mark_steps: LA2 low before t0, toggled with each body step (best effort ones too) */
    o = opts(NULL, "LA2", 0, false);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.pull(1, \"up\")\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", &o, &e) == 0,
          "mark: %s", e.msg);
    seq_run_sync(&r);
    const uint8_t want3[] = { 3, CMD_GPIO_SET, 1, 0,                       /* the mark's start */
                              3, CMD_GPIO_SET, 2, 1, 3, CMD_GPIO_SET, 1, 1, /* step 0, mark high */
                              3, CMD_GPIO_SET, 1, 0,                       /* step 2 (best effort): mark low */
                              3, CMD_GPIO_SET, 2, 0, 3, CMD_GPIO_SET, 1, 1, /* step 4, mark high */
                              3, CMD_GPIO_SET, 1, 0 };                     /* the body ended: mark low again */
    CHECK(g_wn == sizeof(want3) && !memcmp(g_wire, want3, sizeof(want3)), "mark wire");
    if (g_wn != sizeof(want3) || memcmp(g_wire, want3, sizeof(want3))) dump("got", g_wire, g_wn);
    CHECK(la_pins_fn(2) == LA_FN_GPIO && la_pins_level(2) == 0, "LA2 after: fn %d level %d", (int)la_pins_fn(2), la_pins_level(2));
    CHECK(r.result && strstr(r.result, "\"mark_steps\":{\"la\":2}"), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* a fault in the body: the mark pin goes back low too (step 2 is refused at run: LA9 has no pull) */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.pull(9, \"up\")\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", &o, &e) == 0,
          "mark fault: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.failed && la_pins_level(2) == 0 && g_wn >= 4 && !memcmp(g_wire + g_wn - 4, "\x03\x40\x01\x00", 4), "mark low after a fault (failed %d)", r.failed);
    seq_run_free(&r);
    /* the next run starts from low: its first toggle drives it high */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", &o, &e) == 0, "mark again: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_wn == 16 && g_wire[11] == 1 && g_wire[15] == 0, "second run: mark high with the step, low at the end");
    seq_run_free(&r);
    /* the mark pin used by a step */
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(2).high()\n", &o, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "mark_steps"), "mark pin: %s", e.msg);
    seq_run_free(&r);
    /* a trigger that cannot run bounded (in setup) */
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.trigger_out(\"LA7\")\n    bp.gpio(3).high()\n", NULL, &e) == SEQ_E_BAD_ARG &&
          strstr(e.msg, "trigger_out"), "trigger in setup: %d %s", e.code, e.msg);
    seq_run_free(&r);
}

/* ---- phase 3: the run's capture (seq_cap.c planned, a fake engine) ---- */

static seq_cap_facts_t g_capf = { 60, true, 0 };
static int g_cap_facts_rc, g_cap_arm_rc, g_cap_poll_rc, g_cap_arms, g_cap_starts, g_cap_polls, g_cap_stops;
static uint64_t g_cap_arm_clock, g_cap_done_at;
static uint32_t g_cap_stop_la, g_cap_stop_adc;
static int hc_facts(void *c, seq_cap_facts_t *f, char *why, size_t wc)
{
    (void)c;
    *f = g_capf;
    if (g_cap_facts_rc) snprintf(why, wc, "capture: busy");
    return g_cap_facts_rc;
}
static int hc_cap(void *c, int op, seq_cap_t *cp)
{
    (void)c;
    switch (op) {
    case SEQ_CAP_ARM: g_cap_arms++; g_cap_arm_clock = g_clock; g_clock += SEQ_TICKS_PER_S / 50; return g_cap_arm_rc;   /* 20 ms settle */
    case SEQ_CAP_STARTED:
        g_cap_starts++;
        g_cap_done_at = g_clock + (uint64_t)cp->dur_ms * (SEQ_TICKS_PER_S / 1000u);
        return 0;
    case SEQ_CAP_POLL:
        g_cap_polls++;
        if (g_clock < g_cap_done_at) return 1;
        if (g_cap_poll_rc) return g_cap_poll_rc;
        cp->la_got = cp->la_n; cp->adc_got = cp->adc_n;
        return 0;
    case SEQ_CAP_STOP: g_cap_stops++; g_cap_stop_la = cp->la_got; g_cap_stop_adc = cp->adc_got; return 0;
    default: return -1;
    }
}

static int prep_cap(seq_run_t *r, const char *src, const char *cap, seq_err_t *e, seq_hooks_t *h)
{
    *h = k_pod;
    h->cap_facts = hc_facts;
    h->cap = hc_cap;
    board();
    g_clock = 0x1000; g_wn = 0; g_masked = g_unmasked = g_execs = 0; g_exec_extra = 0; g_cap_exec_clock = 0;
    g_cap_arms = g_cap_starts = g_cap_polls = g_cap_stops = 0;
    if (!compile(src)) return -99;
    seq_opts_t o = opts(NULL, NULL, 0, false);
    o.capture = cap;
    return seq_prepare(r, h, g_prog, g_plen, NULL, &o, e);
}

static double jnum(const char *json, const char *key)
{
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = json ? strstr(json, pat) : NULL;
    return p ? strtod(p + strlen(pat), NULL) : -1e300;
}

static void test_cap_plan(void)
{
    printf("  capture: option, plan, t0 math\n");
    seq_cap_t c;
    char names[14][SEQ_CAP_NAME_MAX], m[SEQ_MSG_MAX], why[96], reason[12];
    unsigned nn;
    seq_frame_t fr;
    CHECK(seq_edge_q16(0, 0x60) == -16384 && seq_edge_q16(0, 0x40) == 16384,
          "edge phase centers straddle zero");
    CHECK(seq_edge_q16(65536, 0x60) - seq_edge_q16(65535, 0x40) == 32768,
          "phase across the 16-bit wrap");
    CHECK(seq_edge_q16(3, 0) == 32768, "pre-v75 legacy edge correction");
    for (unsigned gw = 74; gw <= 75; gw++) {
        const seq_cap_facts_t facts = { gw, true, 0 };
        const unsigned rates[] = { 0, 400000, 420000, 444444, 450000 };
        for (unsigned j = 0; j < sizeof(rates) / sizeof(*rates); j++) {
            CHECK(seq_cap_parse("{\"adc\":true}", &c, names, &nn, m, sizeof(m)) == 0, "parse ADC");
            c.adc_req_hz = rates[j];
            const int rc = seq_cap_plan(&c, &facts, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why));
            if (rates[j] > (gw == 75 ? 444444u : 400000u))
                CHECK(rc != 0 && !strcmp(reason, "rate"), "unsupported ADC rate");
            else
                CHECK(rc == 0 && c.adc_div == (j < 2 ? 60 : j == 2 ? 57 : 54), "ADC divider v%u %u", gw, rates[j]);
        }
    }
    /* the option */
    CHECK(seq_cap_parse("{\"la\":[1,\"LA6\",\"CLK\"],\"rate_hz\":12000000,\"pre_us\":50,\"post_us\":200,\"adc\":{\"source\":\"cal1\",\"rate_hz\":100000}}",
                        &c, names, &nn, m, sizeof(m)) == 0, "parse: %s", m);
    CHECK(c.la_mask == 0x21 && nn == 1 && !strcmp(names[0], "CLK") && c.la_req_hz == 12000000u && c.pre_req_us == 50 && c.post_us == 200 &&
          c.adc_on && c.adc_src == SEQ_CAP_SRC_CAL1 && c.adc_req_hz == 100000u && !c.auto_rate, "parsed");
    CHECK(seq_cap_parse("{\"la\":[2]}", &c, names, &nn, m, sizeof(m)) == 0 && c.pre_req_us == 100 && c.post_us == 1000 && c.auto_rate && !c.adc_on,
          "defaults");
    CHECK(seq_cap_parse("{\"adc\":true}", &c, names, &nn, m, sizeof(m)) == 0 && c.adc_on && !c.adc_src && !c.la_mask, "adc only");
    CHECK(seq_cap_parse("{\"adc\":\"current_in\"}", &c, names, &nn, m, sizeof(m)) == 0 && c.adc_src == SEQ_CAP_SRC_CURRENT_IN, "adc source text");
    static const char *const bad[] = { "{}", "{\"la\":[15]}", "{\"la\":3}", "{\"la\":[1],\"pre\":5}", "{\"la\":[1],\"pre_us\":-1}",
                                       "{\"la\":[1],\"post_us\":20000000}", "{\"adc\":{\"source\":\"dac\"}}", "{\"la\":[1],\"rate_hz\":10}",
                                       "{\"adc\":{\"src\":\"ext\"}}", "[1]", 0 };
    for (const char *const *b = bad; *b; b++) CHECK(seq_cap_parse(*b, &c, names, &nn, m, sizeof(m)) != 0 && !strncmp(m, "capture: ", 9), "%s refused (%s)", *b, m);

    /* no rate, a long window: the slowest rate that holds it; with waits in it, not below 1 MS/s (truncated instead) */
    {
        const seq_cap_facts_t f0 = { 60, false, 0 };
        CHECK(seq_cap_parse("{\"la\":[6,13]}", &c, names, &nn, m, sizeof(m)) == 0, "parse auto");
        c.body_end_ns = 60000000000ll;   /* a 60 s wait's timeout */
        CHECK(seq_cap_plan(&c, &f0, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 && c.la_div > 24u && c.err == SEQ_CAPE_NONE,
              "auto rate for 60 s: div %lu err %u (%s)", (unsigned long)c.la_div, c.err, why);
        CHECK(seq_cap_parse("{\"la\":[6,13]}", &c, names, &nn, m, sizeof(m)) == 0, "parse auto 2");
        c.body_end_ns = 60000000000ll;
        c.auto_div_max = SEQ_CAP_WAIT_DIV_MAX;
        CHECK(seq_cap_plan(&c, &f0, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 && c.la_div == SEQ_CAP_WAIT_DIV_MAX && c.err == SEQ_CAPE_MEMORY,
              "waits: 1 MS/s, truncated: div %lu err %u (%s)", (unsigned long)c.la_div, c.err, why);
    }
    /* t0: sample 0 of the LA pre_us before t0, the ADC's (60 - 2) clocks after it */
    const seq_cap_facts_t f = { 60, true, 0 };
    CHECK(seq_cap_parse("{\"la\":[1],\"rate_hz\":12000000,\"pre_us\":100,\"post_us\":1000,\"adc\":{\"rate_hz\":400000}}", &c, names, &nn, m, sizeof(m)) == 0, "parse");
    c.body_end_ns = 1000000;
    CHECK(seq_cap_plan(&c, &f, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0, "plan: %s", why);
    CHECK(c.la_div == 2 && c.adc_div == 60 && c.pre_ns == 100000, "divs %lu %lu pre %lu", (unsigned long)c.la_div, (unsigned long)c.adc_div, (unsigned long)c.pre_ns);
    CHECK(fabs(seq_cap_t0_sample(&c, 0, 2) - 1200.0) < 1e-9, "la t0 sample %f", seq_cap_t0_sample(&c, 0, 2));
    CHECK(fabs(seq_cap_t0_sample(&c, 0, 60) - (100000.0 / 2500.0 - 58.0 / 60.0)) < 1e-9, "adc t0 sample %f", seq_cap_t0_sample(&c, 0, 60));
    CHECK(fabs(seq_cap_t0_sample(&c, 500, 2) - 1194.0) < 1e-9, "a late start moves it: %f", seq_cap_t0_sample(&c, 500, 2));
    CHECK(fabs(seq_cap_sample_ns(&c, 0, 2, 1200)) < 1e-6, "sample 1200 is t0");
    {   /* the bench's run (2026-12-09): last step ended 2522 us after t0, post 500, the capture stopped at 3020 us:
           not late, not truncated; only a capture that ends before the last step did is late */
        seq_cap_t b;
        char out[1024];
        bp_emit_t em;
        seq_frame_t bfr;
        CHECK(seq_cap_parse("{\"la\":[6,13],\"rate_hz\":12000000,\"pre_us\":100,\"post_us\":500}", &b, names, &nn, m, sizeof(m)) == 0, "parse bench");
        b.body_end_ns = 2520000;
        CHECK(seq_cap_plan(&b, &f, 0, 0, &bfr, reason, sizeof(reason), why, sizeof(why)) == 0 && b.err == SEQ_CAPE_NONE, "plan bench: %s", why);
        b.state = SEQ_CAPS_DONE;
        b.la_got = b.la_n - 24u;   /* 2 us short of the planned end */
        const double stop = seq_cap_sample_ns(&b, 0, 2, b.la_got - 1u);
        CHECK(stop > 3017000.0 && stop < 3020500.0, "bench stop %f ns", stop);
        bp_emit_init(&em, out, sizeof(out));
        seq_cap_json(&b, &em, true, 2522000);
        CHECK(strstr(out, "\"truncated\":false,\"error\":null}") != NULL, "bench run is not late: %s", out);
        bp_emit_init(&em, out, sizeof(out));
        seq_cap_json(&b, &em, true, 3100000);
        CHECK(strstr(out, "\"truncated\":true,\"error\":{\"reason\":\"late\"") != NULL, "a body past the capture is late: %s", out);
    }
    /* the window: pre + the body (1 ms) + post (1 ms) at 12 MS/s */
    CHECK(c.la_want == 25202 && c.la_n == c.la_want && c.adc_want == 841 && c.adc_n == c.adc_want && c.err == SEQ_CAPE_NONE,
          "samples la %lu/%lu adc %lu/%lu", (unsigned long)c.la_n, (unsigned long)c.la_want, (unsigned long)c.adc_n, (unsigned long)c.adc_want);
    CHECK(seq_cap_sample_ns(&c, 0, 2, c.la_n - 1u) >= 2000000.0 && seq_cap_sample_ns(&c, 0, 60, c.adc_n - 1u) >= 2000000.0, "the window's end is in");
    CHECK(c.start_ns > -100000 && c.start_ns < -99900 && c.dur_ms == 3, "start %lld dur %lu", (long long)c.start_ns, (unsigned long)c.dur_ms);
    /* the frame: CMD_CAPTURE with both counts and the wire dividers */
    const uint16_t aw = cap_divider_wire(60, 60), lw = la_divider_wire(2, 60);
    const uint8_t want[] = { 11, CMD_CAPTURE, (uint8_t)c.adc_n, (uint8_t)(c.adc_n >> 8), 0, (uint8_t)aw, (uint8_t)(aw >> 8),
                             (uint8_t)c.la_n, (uint8_t)(c.la_n >> 8), (uint8_t)(c.la_n >> 16), (uint8_t)lw, (uint8_t)(lw >> 8) };
    CHECK(fr.kind == SEQ_FK_FPGA && fr.len == sizeof(want) && !memcmp(fr.b, want, sizeof(want)), "frame");
    CHECK(c.win_ns <= SEQ_WINDOW_MAX_NS && c.comp_ns > 0, "window %lu", (unsigned long)c.win_ns);
    /* pre is raised so the start's window ends before the first body window (at t0 - 2 us here) */
    CHECK(seq_cap_parse("{\"la\":[1],\"pre_us\":0}", &c, names, &nn, m, sizeof(m)) == 0, "parse");
    CHECK(seq_cap_plan(&c, &f, -2000, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0, "plan: %s", why);
    CHECK(c.pre_ns > 0 && c.start_ns - (int64_t)c.comp_ns + (int64_t)(c.win_ns - SEQ_GUARD_NS) + SEQ_CHAIN_MARGIN_NS <= -2000, "raised pre %lu", (unsigned long)c.pre_ns);
    /* no rate: the fastest that holds the window (100 ms does not fit the burst buffer at 12 MS/s) */
    CHECK(seq_cap_parse("{\"la\":[1]}", &c, names, &nn, m, sizeof(m)) == 0, "parse");
    c.body_end_ns = 100000000;
    CHECK(seq_cap_plan(&c, &f, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 && c.la_div > 2 && c.la_n == c.la_want && !c.err,
          "auto rate: div %lu n %lu want %lu", (unsigned long)c.la_div, (unsigned long)c.la_n, (unsigned long)c.la_want);
    /* an explicit rate whose memory ends before the window: truncated (memory), not refused */
    CHECK(seq_cap_parse("{\"la\":[1],\"rate_hz\":12000000}", &c, names, &nn, m, sizeof(m)) == 0, "parse");
    c.body_end_ns = 100000000;
    CHECK(seq_cap_plan(&c, &f, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 && c.err == SEQ_CAPE_MEMORY && c.la_n < c.la_want, "truncated");
    /* refusals */
    struct { const char *opt; seq_cap_facts_t f; const char *reason; } const ref[] = {
        { "{\"la\":[1],\"rate_hz\":24000000}", { 60, true, 0 }, "rate" },
        { "{\"la\":[1],\"rate_hz\":12000000,\"adc\":true}", { 50, true, 0 }, "rate" },       /* 8 MS/s with the ADC before gateware 53 */
        { "{\"adc\":{\"rate_hz\":1000000}}", { 60, true, 0 }, "rate" },
        { "{\"la\":[1],\"rate_hz\":12000000,\"pre_us\":10000}", { 60, true, 0 }, "memory" },  /* 120000 samples before t0 */
        { "{\"adc\":true}", { 60, false, 0 }, "board" },
        { "{\"la\":[1]}", { 39, true, 0 }, "gateware" },
    };
    for (unsigned i = 0; i < sizeof(ref) / sizeof(ref[0]); i++) {
        CHECK(seq_cap_parse(ref[i].opt, &c, names, &nn, m, sizeof(m)) == 0, "parse %u", i);
        c.body_end_ns = 0;
        reason[0] = '\0';
        CHECK(seq_cap_plan(&c, &ref[i].f, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) != 0 && !strcmp(reason, ref[i].reason),
              "refusal %u: %s (%s)", i, reason, why);
    }
    CHECK(seq_cap_parse("{\"la\":[1],\"rate_hz\":12000000,\"adc\":true}", &c, names, &nn, m, sizeof(m)) == 0 &&
          seq_cap_plan(&c, &(seq_cap_facts_t){ 50, true, 0 }, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) != 0, "old dual");
    CHECK(seq_cap_parse("{\"la\":[1],\"rate_hz\":8000000,\"adc\":true}", &c, names, &nn, m, sizeof(m)) == 0 &&
          seq_cap_plan(&c, &(seq_cap_facts_t){ 50, true, 0 }, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 && c.la_div == 3, "8 MS/s on 50");
    /* a resident DAC waveform takes memory: a deep ADC window is cut sooner */
    CHECK(seq_cap_parse("{\"adc\":true,\"post_us\":0}", &c, names, &nn, m, sizeof(m)) == 0, "parse");
    c.body_end_ns = 20000000000ll;   /* 20 s at 400 kS/s: 8M samples, more than the 2M a stream holds */
    CHECK(seq_cap_plan(&c, &f, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 && c.adc_n == SEQ_CAP_STREAM_MAX_N && c.err == SEQ_CAPE_MEMORY, "adc cap");
    CHECK(seq_cap_parse("{\"adc\":true,\"post_us\":0}", &c, names, &nn, m, sizeof(m)) == 0, "parse");
    c.body_end_ns = 20000000000ll;
    CHECK(seq_cap_plan(&c, &(seq_cap_facts_t){ 60, true, 6u * 1024u * 1024u }, 0, 0, &fr, reason, sizeof(reason), why, sizeof(why)) == 0 &&
          c.adc_n < 1100000u && c.adc_n > 900000u, "adc under a DAC waveform: %lu", (unsigned long)c.adc_n);
    /* recorded samples when a capture is stopped early */
    CHECK(seq_cap_recorded(0, 2, 100, 0) == 0 && seq_cap_recorded(3, 2, 100, 0) == 0 && seq_cap_recorded(21, 2, 100, 0) == 9 &&
          seq_cap_recorded(100000, 2, 100, 0) == 100 && seq_cap_recorded(120, 60, 10, 59) == 0 && seq_cap_recorded(600, 60, 10, 59) == 8,
          "recorded %lu %lu", (unsigned long)seq_cap_recorded(21, 2, 100, 0), (unsigned long)seq_cap_recorded(600, 60, 10, 59));
}

/* ---- phase 4: hard timing ---- */
static long json_long(const char *s, const char *key, const char *after)
{
    const char *p = after ? strstr(s, after) : s;
    p = p ? strstr(p, key) : NULL;
    return p ? strtol(p + strlen(key), NULL, 10) : -999999;
}
static void test_hard(void)
{
    printf("  hard: levels, the arm, the strobe, timestamps, drift\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    CHECK(prep(&r, k_prog, NULL, &e) == 0, "prepare: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_HARD, "step %u level %u", i, r.steps[i].level);
    CHECK(r.nhard == 4 && r.steps[0].lat_hclk == 2u * 3u * SEQ_HARD_P + SEQ_HARD_DECODE_HCLK, "nhard %u lat %u", r.nhard, r.steps[0].lat_hclk);
    CHECK(g_wn == 0, "prepare wrote to the FPGA");
    const uint64_t c0 = g_clock;
    seq_run_sync(&r);
    CHECK(g_clock - c0 > SEQ_TICKS_PER_S / 100u, "the second sync edge, 10 ms after the first");
    CHECK(g_unarmed_edges == 2 && g_applies == 4, "edges: %u sync, %u applies", g_unarmed_edges, g_applies);
    CHECK(g_masked == 0, "no masked window: %u", g_masked);
    const uint8_t want[] = { 3, CMD_GPIO_SET, 3, 1,  3, CMD_GPIO_SET, 3, 0,  8, CMD_GPIO_STEP, 5, 20, 0, 0x0C, 0x30, 0x0C, 0x30,
                             3, CMD_GPIO_SET, 4, 1 };
    (void)want;
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"level\":\"hard\""), "level hard: %s", res);
    CHECK(strstr(res, "\"fpga_ts\":"), "fpga_ts: %s", res);
    CHECK(!strstr(res, "guarantee_broken"), "no broken guarantee: %s", res);
    CHECK(strstr(res, "\"hard_steps\":4"), "hard_steps: %s", res);
    CHECK(strstr(res, "\"fpga\":{\"clk_hz\":24000000,\"t0_ts\":"), "timing.fpga: %s", res);
    /* the cache misses between a status read and the next arm: the monitor cleared at each status read, read at each
       arm after one (k_prog's steps are 1 ms apart and more: none counted) */
    CHECK(g_miss_clears == 4 && (strstr(res, "\"cache_misses\":0}") || strstr(res, "\"cache_misses\":0,")), "cache misses: %u clears: %s", g_miss_clears, res);
    const long ppm = json_long(res, "\"ppm\":", NULL);
    CHECK(ppm >= 37 && ppm <= 41, "ppm %ld: %s", ppm, res);
    for (unsigned i = 0; i < r.nsteps; i++) {
        if (r.steps[i].kind != SQ_K_CALL) continue;
        CHECK(r.res[i].hard == SEQ_HR_APPLIED && r.res[i].ran == 1, "step %u: hard %u ran %u", i, r.res[i].hard, r.res[i].ran);
        CHECK(r.res[i].late_ns >= -(int32_t)SEQ_HARD_TOL_NS && r.res[i].late_ns <= (int32_t)SEQ_HARD_TOL_NS, "step %u late %ld", i, (long)r.res[i].late_ns);
        /* the effect on the FPGA counter: t0 + the plan on the sequence clock, at the FPGA's ratio, within a clock */
        const double want_clk = r.ht0 + (double)r.steps[i].t * 0.096 * (1 + g_ppm * 1e-6);
        const double d = (double)r.res[i].fpga_ts - want_clk;
        CHECK(d > -1.5 && d < 1.5, "step %u: fpga_ts %lld, plan %.1f", i, (long long)r.res[i].fpga_ts, want_clk);
    }
    /* 1 s of body without the correction would be 39 us off: a step 3 ms in is 0.1 us off uncorrected, so check the fire ticks */
    {
        const double k = r.hk;
        CHECK(k > 0.096 * (1 + 37e-6) && k < 0.096 * (1 + 41e-6), "hk %.9f", k);
    }
    /* review 15: a ratio measured over a few ms is not kept for the next run; one over 100 ms is */
    CHECK(seq_hard_k_cache == 0, "a short base is not cached: %.9f", seq_hard_k_cache);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(150 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare long: %s", e.msg);
    seq_run_sync(&r);
    CHECK(seq_hard_k_cache == r.hk && fabs(r.hk / 0.096 - 1 - g_ppm * 1e-6) < 0.5e-6, "a 150 ms base is cached: %.9f", seq_hard_k_cache);
    seq_run_free(&r);

    /* a cached ratio: one sync edge */
    g_unarmed_edges = g_applies = 0;
    CHECK(prep(&r, k_prog, NULL, &e) == 0, "prepare 2: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_unarmed_edges == 1 && g_applies == 4, "cached: %u sync edges", g_unarmed_edges);
    seq_run_free(&r);

    /* a late edge (the timestamp 3 clocks off) and a deferred one: guarantee_broken, a timing fault, the run still ok */
    hard_reset();
    CHECK(prep(&r, k_prog, NULL, &e) == 0, "prepare 3: %s", e.msg);
    g_skew_clk = 0;
    seq_run_sync(&r);
    seq_run_free(&r);
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare 4: %s", e.msg);
    g_skew_clk = 3;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.res[0].hard == (SEQ_HR_APPLIED | SEQ_HR_BROKEN) && r.res[2].hard == SEQ_HR_APPLIED, "skew: %u %u", r.res[0].hard, r.res[2].hard);
    CHECK(r.res[0].late_ns >= 100 && r.res[0].late_ns <= 150, "skew late %ld", (long)r.res[0].late_ns);
    CHECK(strstr(res, "\"cat\":\"timing\",\"step\":0") && strstr(res, "\"guarantee_broken\":true") && strstr(res, "\"status\":\"done\""), "skew result: %s", res);
    seq_run_free(&r);
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare 5: %s", e.msg);
    g_hard_defer = true;
    seq_run_sync(&r);
    CHECK(r.res[0].hard == (SEQ_HR_APPLIED | SEQ_HR_BROKEN), "deferred: %u", r.res[0].hard);
    seq_run_free(&r);

    /* Ordinary hard steps, including apply count 15 -> 0. Retry the
       observation only. A second execution would write eight bytes. */
    for (unsigned trial = 0; trial < 12; trial++) {
        hard_reset();
        g_hcount = 15;
        CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", NULL, &e) == 0, "ack prepare: %s", e.msg);
        g_wn = 0;
        switch (trial) {
        case 0: break;
        case 1: g_drop_restore = 1; break;
        case 2: g_bad_reads = 2; g_bad_count = 15; break;
        case 3: g_bad_reads = 1; g_status_io_error = true; break;
        case 4: g_bad_reads = 1; g_bad_flags = SEQ_HS_RUNNING | SEQ_HS_REPLACED; break;
        case 5: g_drop_restore = 3; break;
        case 6: g_bad_reads = 3; g_bad_count = 15; break;
        case 7: g_bad_reads = 3; g_bad_count = 0x10; break; /* v72 rejection */
        case 8: g_bad_reads = 3; g_bad_flags = SEQ_HS_ARMED; break;
        case 9: g_bad_reads = 3; g_bad_flags = SEQ_HS_RUNNING; break;
        case 10: g_bad_reads = 3; g_status_io_error = true; break;
        case 11: g_wait_error = true; break;
        }
        seq_run_sync(&r);
        CHECK(g_applies == 1 && g_wn == 4 && !g_is_armed, "ack %u duplicate or armed: %u bytes", trial, g_wn);
        CHECK(g_ack_reads == (trial == 0 || trial == 11 ? 1u : trial == 1 || trial == 3 || trial == 4 ? 2u : 3u),
              "ack %u reads: %u", trial, g_ack_reads);
        if (trial < 5) {
            CHECK(!r.failed && r.hcount == 0 && r.res[0].hard == (SEQ_HR_APPLIED | (trial == 4 ? SEQ_HR_BROKEN : 0)),
                  "ack %u lost completion or sticky flag: %u", trial, r.res[0].hard);
        } else {
            CHECK(r.failed && r.fault_id == SEQ_FM_FPGA && r.res[0].hard == SEQ_HR_BROKEN && r.res[0].ran == 2,
                  "ack %u uncertain completion reported as success", trial);
        }
        seq_run_free(&r);
    }

    /* Shift the free-running clock by the first run's timestamp so the
       second run has both count and timestamp zero. A failed read is
       not evidence for the wrap, so require two successful zero replies. */
    const uint32_t saved_off = g_fpga_off;
    for (unsigned pass = 0; pass < 2; pass++) {
        hard_reset();
        g_hcount = 15;
        CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", NULL, &e) == 0, "wrap prepare: %s", e.msg);
        if (pass) { g_bad_reads = 1; g_status_io_error = true; }
        seq_run_sync(&r);
        CHECK(!r.failed && r.res[0].hard == SEQ_HR_APPLIED && g_applies == 1, "wrap pass %u", pass);
        if (!pass) g_fpga_off = (saved_off - g_ts_apply) & 0xFFFFu;
        else CHECK(!g_ts_apply && !g_hcount && g_ack_reads == 3, "double wrap: ts %u reads %u", g_ts_apply, g_ack_reads);
        seq_run_free(&r);
    }
    g_fpga_off = saved_off;

    /* the arm fails: the frame runs bounded right away, late, guarantee_broken + ran_bounded */
    hard_reset();
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare 6: %s", e.msg);
    g_arm_fail = true; g_wn = 0;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.res[0].hard == (SEQ_HR_BROKEN | SEQ_HR_FALLBACK) && r.res[0].ran == 1, "fallback: %u ran %u", r.res[0].hard, r.res[0].ran);
    CHECK(strstr(res, "\"ran_bounded\":true") && g_wn == 8, "fallback result: %s (%u bytes)", res, g_wn);
    seq_run_free(&r);

    /* the sync fails (no edge timestamps): every hard step runs bounded */
    hard_reset();
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", NULL, &e) == 0, "prepare 7: %s", e.msg);
    g_fpga_off = 0xF000u;
    r.h.hard_status = NULL;   /* (the executor checks it at the sync) */
    r.h.hard_arm = NULL;
    seq_run_sync(&r);
    CHECK(r.res[0].hard == (SEQ_HR_BROKEN | SEQ_HR_FALLBACK) && r.res[0].ran == 1 && !r.hard_ok, "no sync: %u", r.res[0].hard);
    seq_run_free(&r);

    /* steps closer than the arm stay bounded; require="hard" names the first */
    hard_reset();
    const char *close = "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n    sleep(20 * us)\n    bp.gpio(3).high()\n";
    CHECK(prep(&r, close, NULL, &e) == 0, "close: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_HARD && r.steps[2].level == SEQ_LV_BOUNDED && r.steps[4].level == SEQ_LV_BOUNDED, "close levels %u %u %u",
          r.steps[0].level, r.steps[2].level, r.steps[4].level);
    seq_run_free(&r);

    /* 50 us apart: every step hard (latency 1.3 us + arm 20.6 with its margin + status 15.0 + prep 3.3, 40.2 us a
       GPIO_SET at /64: 41 us all hard, 40 us not); 30 us: every other one */
    {
        static const char *k40 = "def f(bp):\n    bp.gpio(3).high()\n    sleep(41 * us)\n    bp.gpio(3).low()\n    sleep(41 * us)\n"
                                 "    bp.gpio(3).high()\n";
        static const char *k39 = "def f(bp):\n    bp.gpio(3).high()\n    sleep(40 * us)\n    bp.gpio(3).low()\n    sleep(40 * us)\n"
                                 "    bp.gpio(3).high()\n";
        hard_reset();
        CHECK(prep(&r, k40, NULL, &e) == 0 && r.nhard == 3, "41 us: %u hard %s", r.nhard, e.msg);
        seq_run_free(&r);
        hard_reset();
        CHECK(prep(&r, k39, NULL, &e) == 0 && r.nhard < 3, "40 us: %u hard %s", r.nhard, e.msg);
        seq_run_free(&r);
    }
    /* bench b0573c21: a first run after a boot (no cached ratio: the sync edges 10 ms apart) with steps 41 us apart from
       t0. The refinement ran after every apply (each one past the 10 ms span) and every second step lost its edge. */
    {
        static const char *k8 = "def f(bp):\n    bp.gpio(3).high()\n    sleep(41 * us)\n    bp.gpio(3).low()\n    sleep(41 * us)\n"
                                "    bp.gpio(3).high()\n    sleep(41 * us)\n    bp.gpio(3).low()\n    sleep(41 * us)\n"
                                "    bp.gpio(3).high()\n    sleep(41 * us)\n    bp.gpio(3).low()\n    sleep(41 * us)\n"
                                "    bp.gpio(3).high()\n    sleep(41 * us)\n    bp.gpio(3).low()\n";
        hard_reset();
        CHECK(prep(&r, k8, NULL, &e) == 0 && r.nhard == 8, "41 us x8: %u hard %s", r.nhard, e.msg);
        seq_run_sync(&r);
        res = r.result ? r.result : "";
        CHECK(strstr(res, "\"hard_steps\":8") && !strstr(res, "guarantee_broken") && !strstr(res, "ran_bounded") && g_applies == 8,
              "no cached ratio, 41 us apart: %u applied: %s", g_applies, res);
        seq_run_free(&r);
    }
    /* bench 7c: the hard path back into the cache before a hard step when other code ran (here: the pump's entry and the
       wake timer's sleep 3 ms ahead), only with room for it (16 us); not between steps 41 us apart */
    {
        seq_hooks_t h = k_pod;
        h.warm = h_warm;
        hard_reset();
        g_warms = 0;
        board();
        g_clock = 0x1000; g_wn = 0;
        CHECK(compile("def f(bp):\n    sleep(3 * ms)\n    bp.gpio(3).high()\n    sleep(41 * us)\n    bp.gpio(3).low()\n    sleep(41 * us)\n"
                      "    bp.gpio(3).high()\n") && seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare warm: %s", e.msg);
        seq_run_sync(&r);
        res = r.result ? r.result : "";
        CHECK(g_warms >= 1 && g_warms <= 2 && strstr(res, "\"warms\":") && strstr(res, "\"hard_steps\":3") && !strstr(res, "guarantee_broken") &&
              !strstr(res, "ran_bounded"), "warm: %u: %s", g_warms, res);
        /* right before the step (bench 7c: an async run warmed 4.5 ms ahead, then spun and posted: no help) */
        CHECK(g_applies >= 1 && g_edge_clock[0] > g_warm_end && g_edge_clock[0] - g_warm_end < (SEQ_WARM_NS + 20000u) / 4u,
              "warm: %.1f us before the edge", (double)(g_edge_clock[0] - g_warm_end) / 250.0);
        seq_run_free(&r);
    }
    /* bench 7c: a loop's high, its low 41 us later, then 10 ms: the ratio update (base doubled) after the low, never
       after the high (it ate the low's slack on iterations 1 and 3) */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    for i in range(20):\n        bp.gpio(3).high()\n        sleep(41 * us)\n        bp.gpio(3).low()\n"
                   "        sleep(10 * ms)\n", NULL, &e) == 0, "7c: %s", e.msg);
    {
        g_hl_run = &r; g_hl_even = 0; g_hl_last = r.hl_tick;
        seq_run_sync(&r);
        g_hl_run = NULL;
        CHECK(g_unarmed_edges >= 20u, "7c: a fresh anchor before each pass's high: %u sync edges", g_unarmed_edges);
        CHECK(g_applies == 40u && g_hl_even == 0 && r.misses == 0 && strstr(r.result ? r.result : "", "\"lead_min_ns\":") && !strstr(r.result ? r.result : "", "guarantee_broken"),
              "7c: %u applies, %u ratio updates right after a high, misses %u: %s", g_applies, g_hl_even, r.misses, r.result ? r.result : "");
    }
    seq_run_free(&r);
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    static const char *k50 = "def f(bp):\n    bp.gpio(3).high()\n    sleep(50 * us)\n    bp.gpio(3).low()\n    sleep(50 * us)\n"
                             "    bp.gpio(3).high()\n    sleep(50 * us)\n    bp.gpio(3).low()\n";
    CHECK(prep(&r, k50, NULL, &e) == 0, "50 us: %s", e.msg);
    CHECK(r.nhard == 4, "50 us: %u hard", r.nhard);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(strstr(res, "\"hard_steps\":4") && !strstr(res, "guarantee_broken") && !strstr(res, "ran_bounded"), "50 us run: %s", res);
    CHECK(strstr(res, "\"arm_ns\":") && strstr(res, "\"status_ns\":") && strstr(res, "\"slack_ns\":") && strstr(res, "\"gap_ns\":"), "executor times: %s", res);
    seq_run_free(&r);
    /* drift: the cached ratio 5 ppm off the FPGA's (34 against 39), 12 hard steps 15 ms apart (180 ms). Unrefined,
       the last edge would be 0.9 us off; the integer refinement on each apply keeps every one within a clock */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 34e-6);
    {
        static char kd[1024];
        size_t o = (size_t)snprintf(kd, sizeof(kd), "def f(bp):\n");
        for (int k = 0; k < 12; k++)
            o += (size_t)snprintf(kd + o, sizeof(kd) - o, "    bp.gpio(3).%s()\n    sleep(15 * ms)\n", (k & 1) ? "low" : "high");
        CHECK(prep(&r, kd, NULL, &e) == 0, "drift: %s", e.msg);
        CHECK(r.nhard == 12, "drift: %u hard", r.nhard);
        seq_run_sync(&r);
        res = r.result ? r.result : "";
        CHECK(!strstr(res, "guarantee_broken") && !strstr(res, "ran_bounded"), "drift run: %s", res);
        for (unsigned i = 0; i < 24u; i += 2u) {   /* step 2 still on the cached ratio (75 ns at 15 ms), refined from there */
            const long lim = i == 2u ? 90 : 45;
            CHECK(r.res[i].late_ns >= -lim && r.res[i].late_ns <= lim, "drift step %u late %ld", i, (long)r.res[i].late_ns);
        }
        const long ppm = json_long(res, "\"ppm\":", NULL);
        CHECK(ppm >= 38 && ppm <= 40, "drift: ppm %ld refined", ppm);
        CHECK(strstr(res, "\"prep_ns\":"), "prep_ns: %s", res);
        seq_run_free(&r);
    }
    static const char *k30 = "def f(bp):\n    bp.gpio(3).high()\n    sleep(30 * us)\n    bp.gpio(3).low()\n    sleep(30 * us)\n"
                             "    bp.gpio(3).high()\n";
    CHECK(prep(&r, k30, NULL, &e) == 0, "30 us: %s", e.msg);
    CHECK(r.steps[0].level == SEQ_LV_HARD && r.steps[2].level == SEQ_LV_BOUNDED && r.steps[4].level == SEQ_LV_HARD, "30 us levels %u %u %u",
          r.steps[0].level, r.steps[2].level, r.steps[4].level);
    seq_run_free(&r);
    seq_opts_t o = opts(NULL, NULL, SEQ_REQ_HARD, false);
    CHECK(prep(&r, close, &o, &e) == SEQ_E_LEVEL && e.step == 2 && strstr(e.msg, "too close") && e.other == SEQ_LV_BOUNDED, "require hard: %d %d %s", e.code, e.step, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, k_prog, &o, &e) == 0, "require hard met: %s", e.msg);
    seq_run_free(&r);
    o.require = SEQ_REQ_NONE;
    /* a best-effort step: require hard names it */
    o.require = SEQ_REQ_HARD;
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.adc_read(\"ext\")\n", &o, &e) == SEQ_E_LEVEL && e.step == 2, "require hard, best effort: %s", e.msg);
    CHECK(strstr(e.fix, "runs hard") != NULL, "require hard fix: %s", e.fix);
    seq_run_free(&r);
    g_hard = false;
    seq_hard_k_cache = 0;
}

/* 5c-3: bp.capture(...) as a step: its window from its step, the start write as a timer item (or before t0), the
   trigger on the edge latch, the refusals */
/* B2 bench: a print right before a hard step (same planned time, a called function's print between two hard
   steps 2 ms apart) runs in the slack after the step before it, never in the hard step's window. */
static void test_print_hard(void)
{
    printf("  print: before a hard step, no lateness\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    CHECK(prep(&r, "def say(bp, w, n):\n    print(w, n)\n"
                   "def f(bp):\n    bp.gpio(3).high()\n    print(\"body A\", 1.5, b\"\\x01\", [1, 2.5])\n    sleep(2 * ms)\n"
                   "    say(bp, \"mid\", 7)\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    log(\"body B\", 0.1, 1e-3, 3)\n"
                   "    bp.gpio(3).high()\n", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(!strstr(res, "guarantee_broken") && !strstr(res, "not applied"), "no broken guarantee: %s", res);
    unsigned nh = 0;
    for (unsigned i = 0; i < r.nsteps; i++) {
        if (r.steps[i].kind != SQ_K_CALL) continue;
        nh++;
        CHECK(r.res[i].hard == SEQ_HR_APPLIED && r.res[i].late_ns <= (int32_t)SEQ_HARD_TOL_NS, "step %u: hard %u late %ld", i, r.res[i].hard, (long)r.res[i].late_ns);
    }
    CHECK(nh == 3, "hard steps %u", nh);
    CHECK(strstr(res, "\"t_us\":0,\"text\":\"body A 1.5 b'\\\\x01' [1, 2.5]\"") && strstr(res, "\"t_us\":2000,\"text\":\"mid 7\"") &&
          strstr(res, "\"t_us\":3000,\"text\":\"body B 0.1 0.001 3\"}],\"prints_dropped\":0"), "prints: %s", res);
    seq_run_free(&r);
    /* review: a loop variable printed right before a step (its window close) is each pass's, not the last */
    hard_reset();
    CHECK(prep(&r, "def f(bp):\n    for i in range(3):\n        bp.gpio(3).high()\n        sleep(60 * us)\n        print(\"i\", i, i * 2)\n"
                   "        bp.gpio(3).low()\n        sleep(1 * ms)\n", NULL, &e) == 0, "prepare loop: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(strstr(res, "\"text\":\"i 0 0\"") && strstr(res, "\"text\":\"i 1 2\"") && strstr(res, "\"text\":\"i 2 4\"}],\"prints_dropped\":0"),
          "loop prints: %s", res);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL) CHECK(r.res[i].ran == 1 && r.res[i].late_ns <= (int32_t)SEQ_HARD_TOL_NS, "loop step %u late %ld", i, (long)r.res[i].late_ns);
    seq_run_free(&r);
}

static void test_cap_step(void)
{
    printf("  capture: a capture step\n");
    seq_run_t r; seq_err_t e; seq_hooks_t h;
    hard_reset();
    g_hard = false;
    /* no trigger: [T - pre, T + post], T = 10 ms; the start write between the steps, after t0 */
    const char *p1 = "def f(bp):\n    try:\n        bp.gpio(3).high()\n        sleep(10 * ms)\n"
                     "        bp.capture(la=[\"LA5\", 6], rate_hz=1_000_000, pre=1 * ms, post=2 * ms)\n"
                     "        sleep(5 * ms)\n        bp.gpio(3).low()\n    finally:\n        pass\n";
    CHECK(prep_cap(&r, p1, NULL, &e, &h) == 0, "prepare: %s", e.msg);
    CHECK(r.cap.state == SEQ_CAPS_PLANNED && r.cap.step_on && r.cap.cstep == 2 && r.cap.la_mask == 0x30 && r.cap.org_ns == 10000000 &&
          r.cap.back_ns == 0 && r.cap.la_div == 24, "planned: state %u step %u mask %#x org %lld back %lu div %lu", r.cap.state, r.cap.cstep,
          r.cap.la_mask, (long long)r.cap.org_ns, (unsigned long)r.cap.back_ns, (unsigned long)r.cap.la_div);
    CHECK(r.cap.la_want >= 3000 && r.cap.la_want < 3010 && r.cap.la_n == r.cap.la_want, "window samples %lu", (unsigned long)r.cap.la_want);
    seq_run_sync(&r);
    CHECK(g_cap_arms == 1 && g_cap_starts == 1 && g_cap_stops == 0, "ops arm %d start %d stop %d", g_cap_arms, g_cap_starts, g_cap_stops);
    {
        const int64_t at_ns = ((int64_t)r.cap.issued - (int64_t)r.t0b) * 4;   /* the start write's issue, from t0 */
        const int64_t want = r.cap.org_ns + r.cap.start_ns - (int64_t)r.cap.comp_ns;
        CHECK(at_ns >= want && at_ns < want + 2000 && r.cap.late_ns < 1000, "start at %lld ns want %lld (late %ld)", (long long)at_ns, (long long)want, (long)r.cap.late_ns);
    }
    const char *res = r.result ? r.result : "";
    CHECK(strstr(res, "\"step\":2,\"window_us\":[9000,12000]") && strstr(res, "\"ok\":true") && strstr(res, "\"truncated\":false,\"error\":null}"), "result: %s", res);
    {
        const double t0s = jnum(strstr(res, "\"capture\":"), "la_t0_sample"), st = jnum(strstr(res, "\"capture\":"), "start_us");
        CHECK(t0s < -8990 && t0s > -9010 && st > 8990 && st < 9001, "t0 sample %f start %f", t0s, st);
    }
    seq_run_free(&r);

    /* at t0: the start write before t0, as the run option's (lead), no trigger */
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[3], post=1 * ms)\n        bp.gpio(3).high()\n    finally:\n        pass\n", NULL, &e, &h) == 0,
          "prepare at t0: %s", e.msg);
    CHECK(r.cap.back_ns > 0 && r.lead[1] * 4ull >= (uint64_t)r.cap.back_ns, "early: back %lu lead %lu", (unsigned long)r.cap.back_ns, (unsigned long)r.lead[1]);
    seq_run_sync(&r);
    CHECK(g_cap_starts == 1 && r.res[1].ran == 1 && r.res[1].late_ns < 1000 && r.result && strstr(r.result, "\"window_us\":[0,1000]"), "at t0: %s", r.result ? r.result : "");
    seq_run_free(&r);

    /* a step before a trigger capture's start never waits for it (bench: a gpio at t0, a capture 50 us after: the gpio
       ran 73.5 us late, the start write's timer item came 1.5 ms early and spun to its time), nor one right after it */
    {
        static const char *const srcs[] = {
            "def f(bp):\n    try:\n        bp.gpio(3).high()\n        sleep(50 * us)\n"
            "        bp.capture(la=[13], trigger=rising(\"LA13\"), post=1 * ms, timeout=20 * ms)\n        sleep(5 * ms)\n    finally:\n        pass\n",
            "def f(bp):\n    try:\n        bp.gpio(3).high()\n        sleep(400 * us)\n"
            "        bp.capture(la=[13], trigger=rising(\"LA13\"), post=1 * ms, timeout=20 * ms)\n        sleep(5 * ms)\n    finally:\n        pass\n",
            "def f(bp):\n    try:\n        sleep(1 * ms)\n        bp.gpio(3).high()\n"
            "        bp.capture(la=[13], trigger=rising(\"LA13\"), post=1 * ms, timeout=20 * ms)\n        sleep(5 * ms)\n    finally:\n        pass\n",
            "def f(bp):\n    try:\n        sleep(1 * ms)\n        bp.capture(la=[13], trigger=rising(\"LA13\"), post=1 * ms, timeout=20 * ms)\n"
            "        sleep(5 * us)\n        bp.gpio(3).high()\n        sleep(5 * ms)\n    finally:\n        pass\n",
        };
        for (unsigned k = 0; k < sizeof(srcs) / sizeof(srcs[0]); k++) {
            hard_reset();
            seq_hard_k_cache = 0.096 * (1 + 39e-6);
            g_edge_delay = 250000u;   /* 1 ms after the latch */
            CHECK(prep_cap(&r, srcs[k], NULL, &e, &h) == 0, "prepare near %u: %s", k, e.msg);
            seq_run_sync(&r);
            for (unsigned i = 0; i < r.nsteps; i++)
                if (r.steps[i].kind == SQ_K_CALL && r.steps[i].sec == SQ_SEC_BODY)
                    CHECK(r.res[i].ran == 1 && r.res[i].late_ns <= (int32_t)r.steps[i].late_max_100ns * 100, "near %u: step %u late %ld ns (bound %u ns)",
                          k, i, (long)r.res[i].late_ns, r.steps[i].late_max_100ns * 100u);
            if (k >= 2) {   /* the start write and the latch's arm end before the gpio's window opens */
                int64_t gpio_ns = -1;
                for (unsigned i = 0; i < r.nsteps; i++)
                    if (r.steps[i].kind == SQ_K_CALL && r.steps[i].sec == SQ_SEC_BODY) gpio_ns = (int64_t)r.steps[i].t * 4;
                const int64_t at_ns = ((int64_t)r.cap.issued - (int64_t)r.t0b) * 4;
                CHECK(gpio_ns >= 0 && at_ns + (int64_t)r.cap.win_ns + SEQ_CAP_ARM_ROOM_NS + SEQ_GUARD_NS <= gpio_ns, "near %u: start at %lld ns, gpio at %lld ns",
                      k, (long long)at_ns, (long long)gpio_ns);
            }
            seq_run_free(&r);
        }
    }

    /* the refusals */
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        sleep(1 * ms)\n        bp.capture(la=[3], pre=2 * ms)\n    finally:\n        pass\n", NULL, &e, &h) == SEQ_E_CAPTURE &&
          !strcmp(e.bp, "pre_before_t0"), "pre before t0: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[3])\n    finally:\n        pass\n", "{\"la\":[4]}", &e, &h) == SEQ_E_CAPTURE &&
          !strcmp(e.bp, "one_capture"), "with the run option: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[\"NOPE\"])\n    finally:\n        pass\n", NULL, &e, &h) == SEQ_E_CAPTURE &&
          strstr(e.msg, "NOPE"), "unknown la: %d %s", e.code, e.msg);
    seq_run_free(&r);
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[3], rate_hz=12_000_000, post=100 * ms)\n    finally:\n        pass\n", NULL, &e, &h) == SEQ_E_CAPTURE &&
          !strcmp(e.bp, "memory") && strstr(e.msg, "S/s or less fits") && strstr(e.fix, "rate_hz="), "memory: %d %s %s | %s", e.code, e.bp, e.msg, e.fix);
    {   /* the rate it names fits */
        const char *q = strstr(e.fix, "rate_hz=");
        const unsigned long fit = q ? strtoul(q + 8, NULL, 10) : 0;
        char src[256];
        snprintf(src, sizeof(src), "def f(bp):\n    try:\n        bp.capture(la=[3], rate_hz=%lu, post=100 * ms)\n    finally:\n        pass\n", fit);
        seq_run_free(&r);
        CHECK(fit > 1000 && prep_cap(&r, src, NULL, &e, &h) == 0, "the named rate %lu fits: %s", fit, e.msg);
    }
    seq_run_free(&r);
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(adc=True, post=1 * ms)\n        bp.adc_read()\n    finally:\n        pass\n", NULL, &e, &h) == SEQ_E_CAPTURE &&
          !strcmp(e.bp, "engine"), "adc_read: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    hard_reset();
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.wait_for(rising(\"LA6\"), timeout=1 * ms)\n        bp.capture(la=[3])\n    finally:\n        pass\n", NULL, &e, &h) == SEQ_E_CAPTURE &&
          !strcmp(e.bp, "anchor"), "after a wait: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);

    /* a trigger: the latch from the start, the edge 20 ms after it, the stop at the edge + post */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    const char *p2 = "def f(bp):\n    try:\n        bp.capture(la=[5, 6], trigger=rising(\"LA13\"), pre=1 * ms, post=2 * ms, timeout=50 * ms)\n"
                     "        sleep(60 * ms)\n        bp.gpio(3).high()\n    finally:\n        pass\n";
    CHECK(prep_cap(&r, p2, NULL, &e, &h) == 0, "prepare trigger: %s", e.msg);
    CHECK(r.cap.trig == ((13 - 1) | (1 << 4)) && r.cap.timeout_us == 50000 && r.cap.tpre_us == 1000 && r.cap.pre_req_us < 100 && r.hard_ok, "trigger plan: %02x", r.cap.trig);
    g_edge_delay = 5000000u;   /* 20 ms after the latch */
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(g_cap_stops == 1 && r.cap.triggered && g_edge_writes == 2 && g_ecfg == 0, "triggered: stops %d writes %u: %s", g_cap_stops, g_edge_writes, res);
    {
        const int64_t e_ns = ((int64_t)g_edge_last - (int64_t)r.t0b) * 4;
        CHECK(r.cap.e_ns - e_ns > -2000 && r.cap.e_ns - e_ns < 2000, "edge at %lld ns, seen %lld (exact %u)", (long long)e_ns, (long long)r.cap.e_ns, r.cap.t_exact);
        /* stopped at the edge + post: about (20 + 2) ms of samples */
        const double kept_us = (double)g_cap_stop_la * r.cap.la_div / 24.0;
        CHECK(kept_us > 21900 && kept_us < 22300, "kept %f us (%lu samples)", kept_us, (unsigned long)g_cap_stop_la);
    }
    CHECK(strstr(res, "\"trigger\":{\"kind\":\"rising\",\"la\":13,\"timeout_us\":50000,\"triggered\":true") && strstr(res, "\"ok\":true"), "trigger result: %s", res);
    {
        const char *tr = strstr(res, "\"trigger\":");
        const double tus = jnum(tr, "t_us"), smp = jnum(tr, "sample");
        const double want = (tus - jnum(strstr(res, "\"capture\":"), "start_us")) * (24.0 / r.cap.la_div);
        CHECK(fabs(smp - want) <= 1.0, "trigger sample %f want %f", smp, want);
    }
    seq_run_free(&r);

    /* no edge: stopped at the timeout, not triggered; require_trigger=True makes it a fault */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[5], trigger=falling(13), post=1 * ms, timeout=10 * ms)\n        sleep(20 * ms)\n    finally:\n        pass\n",
                   NULL, &e, &h) == 0, "prepare no edge: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(!r.failed && g_cap_stops == 1 && strstr(res, "\"triggered\":false,\"t_us\":null,\"sample\":null") && strstr(res, "\"window_us\":[0,10000]"), "no edge: %s", res);
    seq_run_free(&r);
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[5], trigger=falling(13), post=1 * ms, timeout=10 * ms, require_trigger=True)\n        sleep(20 * ms)\n    finally:\n        pass\n",
                   NULL, &e, &h) == 0, "prepare require: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.failed && strstr(res, "capture_timeout") && strstr(res, "require_trigger"), "require_trigger: %s", res);
    seq_run_free(&r);
    /* after the body: the stop at edge + post and at the timeout, not at the worker's next tick (bench #367: 0.95 ms
       late) */
    for (int k = 0; k < 2; k++) {
        hard_reset();
        seq_hard_k_cache = 0.096 * (1 + 39e-6);
        CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[5], trigger=rising(13), post=2 * ms, timeout=30 * ms)\n        sleep(1 * ms)\n    finally:\n        pass\n",
                       NULL, &e, &h) == 0, "prepare after the body: %s", e.msg);
        if (k == 0) g_edge_delay = 5000000u;   /* the edge at 20 ms: the stop at 22 ms; else the timeout at 30 ms */
        const uint64_t idle0 = g_idle_ticks;
        g_idle_ticks = 250000u;   /* the pod's idle: a 1 ms tick */
        seq_run_sync(&r);
        g_idle_ticks = idle0;
        const double kept_us = (double)g_cap_stop_la * r.cap.la_div / 24.0, want = k == 0 ? 22000.0 : 30000.0;
        CHECK(g_cap_stops == 1 && kept_us > want - 50 && kept_us < want + 100, "after the body (%s): kept %f us want %f", k ? "timeout" : "edge", kept_us, want);
        seq_run_free(&r);
    }
    /* the latch is the program's one: an edge wait after it is refused */
    hard_reset();
    CHECK(prep_cap(&r, "def f(bp):\n    try:\n        bp.capture(la=[5], trigger=rising(13), timeout=10 * ms)\n        bp.wait_for(rising(\"LA6\"), timeout=1 * ms)\n    finally:\n        pass\n",
                   NULL, &e, &h) == SEQ_E_CAPTURE && !strcmp(e.bp, "latch_in_use"), "latch in use: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    g_hard = false;
    seq_hard_k_cache = 0;
}

static void test_cap_run(void)
{
    printf("  capture: a run with one\n");
    seq_run_t r; seq_err_t e; seq_hooks_t h;
    const char *prog = "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n";
    CHECK(prep_cap(&r, prog, "{\"la\":[3],\"rate_hz\":12000000,\"pre_us\":100,\"post_us\":1000}", &e, &h) == 0, "prepare: %s", e.msg);
    CHECK(r.cap.state == SEQ_CAPS_PLANNED && r.lead[1] * 4ull >= (uint64_t)r.cap.back_ns, "lead %lu back %lu", (unsigned long)r.lead[1], (unsigned long)r.cap.back_ns);
    seq_run_sync(&r);
    CHECK(g_cap_arms == 1 && g_cap_starts == 1 && g_cap_polls >= 1 && g_cap_stops == 0, "ops arm %d start %d poll %d stop %d", g_cap_arms, g_cap_starts, g_cap_polls, g_cap_stops);
    /* the start write first, at t0 - pre - its latency; armed before t0 was set */
    CHECK(g_wn >= 12 && g_wire[1] == CMD_CAPTURE, "start write first");
    const int64_t at = (int64_t)(g_cap_exec_clock - r.cap.issued);
    CHECK(at >= 0 && at < 250 && r.cap.late_ns >= 0 && r.cap.late_ns < 1000, "start at +%lld ticks (late %ld ns)", (long long)at, (long)r.cap.late_ns);
    CHECK(g_cap_arm_clock < r.cap.issued, "armed before the start");
    /* step 0 (gpio at t0) ran its write after the start: t0 = the start's target + back_ns */
    CHECK(r.res[0].ran == 1 && r.res[0].late_ns >= 0 && r.res[0].late_ns < 1000, "step 0 on time (late %ld)", (long)r.res[0].late_ns);
    CHECK(r.cap.masked_ns > 0 && r.cap.masked_ns <= SEQ_WINDOW_MAX_NS, "masked %lu", (unsigned long)r.cap.masked_ns);
    const char *res = r.result;
    CHECK(res && strstr(res, "\"capture\":{\"la\":[3],\"la_rate_hz\":12000000,\"la_samples\":25202,") && strstr(res, "\"truncated\":false,\"error\":null}"),
          "result: %s", res ? res : "");
    const double t0s = jnum(res, "la_t0_sample");
    CHECK(fabs(t0s - (1200.0 - r.cap.late_ns * 0.012)) < 1e-3, "la_t0_sample %f late %ld", t0s, (long)r.cap.late_ns);
    CHECK(strstr(res, "\"ok\":true") && !strstr(res, "\"cat\":\"capture\""), "ok, no capture fault");
    seq_run_free(&r);

    /* review 8: a captured run without hard steps reports the FPGA's ppm too (the SDK scales the capture's times) */
    seq_hard_k_cache = 0;
    CHECK(prep_cap(&r, "def f(bp):\n    bp.ping()\n    sleep(30 * ms)\n    bp.ping()\n", "{\"la\":[3]}", &e, &h) == 0, "prepare ppm: %s", e.msg);
    CHECK(r.nhard == 0, "ppm: %u hard", r.nhard);
    seq_run_sync(&r);
    {
        const char *f = r.result ? strstr(r.result, "\"fpga\":{") : NULL;
        const double ppm = f ? jnum(f, "ppm") : 0;
        CHECK(f && ppm > 35 && ppm < 43, "ppm without hard steps: %f %s", ppm, r.result ? r.result : "");
    }
    seq_run_free(&r);

    /* the ADC with it, and its source */
    CHECK(prep_cap(&r, prog, "{\"la\":[3],\"adc\":{\"source\":\"ext\"}}", &e, &h) == 0, "prepare adc: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"adc_rate_hz\":400000") && strstr(r.result, "\"adc_source\":\"ext\",\"adc_range\":\"normal\""), "adc result: %s", r.result ? r.result : "");
    seq_run_free(&r);

    /* the memory ends first: truncated, a capture warning, the run still ok */
    CHECK(prep_cap(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(100 * ms)\n    bp.gpio(3).low()\n", "{\"la\":[3],\"rate_hz\":12000000}", &e, &h) == 0, "prepare long: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"truncated\":true,\"error\":{\"reason\":\"memory\"") && strstr(r.result, "{\"cat\":\"capture\",\"step\":-1,\"line\":0,\"code\":\"\",\"message\":\"the sample memory") &&
          strstr(r.result, "\"status\":\"done\""), "memory: %s", r.result ? r.result : "");
    seq_run_free(&r);

    /* an overflow: nothing kept, the run completes */
    g_cap_poll_rc = -SEQ_CAPE_OVERFLOW;
    CHECK(prep_cap(&r, prog, "{\"la\":[3]}", &e, &h) == 0, "prepare ovf: %s", e.msg);
    {   /* the window covers a fault set switched on at the body's end, and its duration= */
        seq_run_t q;
        CHECK(prep_cap(&q, "def f(bp):\n    with fault_set(\"a\", duration=5 * ms):\n        bp.gpio(6).low()\n    try:\n"
                           "        bp.gpio(3).high()\n        sleep(2 * ms)\n        fault_on(\"a\")\n    finally:\n        pass\n",
                      "{\"la\":[3]}", &e, &h) == 0, "prepare fset window: %s | %s", e.msg, e.fix);
        CHECK(q.cap.body_end_ns >= 7000000 && q.cap.body_end_ns < 7100000, "the window ends after the set's duration: %lld",
              (long long)q.cap.body_end_ns);
        seq_run_free(&q);
    }
    seq_run_sync(&r);
    CHECK(r.result && strstr(r.result, "\"la_samples\":0,") && strstr(r.result, "\"reason\":\"overflow\"") && strstr(r.result, "\"ok\":true"), "overflow: %s", r.result ? r.result : "");
    g_cap_poll_rc = 0;
    seq_run_free(&r);

    /* not armed (the engine was taken): the body runs, the result says so */
    g_cap_arm_rc = -1;
    CHECK(prep_cap(&r, prog, "{\"la\":[3]}", &e, &h) == 0, "prepare arm: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_cap_starts == 0 && g_execs == 2 && r.result && strstr(r.result, "\"reason\":\"arm\""), "arm failed: %s", r.result ? r.result : "");
    g_cap_arm_rc = 0;
    seq_run_free(&r);

    /* aborted in the body: stopped at once, the samples up to then kept */
    CHECK(prep_cap(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(50 * ms)\n    bp.gpio(3).low()\n", "{\"la\":[3],\"rate_hz\":1000000}", &e, &h) == 0, "prepare abort: %s", e.msg);
    g_abort_at = g_clock + SEQ_TICKS_PER_S / 20;   /* 50 ms: after the arm's 20 ms and t0 */
    seq_run_sync(&r);
    g_abort_at = 0;
    CHECK(r.aborted && g_cap_stops == 1 && g_cap_stop_la > 1000 && g_cap_stop_la < r.cap.la_n, "abort: stops %d kept %lu of %lu", g_cap_stops,
          (unsigned long)g_cap_stop_la, (unsigned long)r.cap.la_n);
    CHECK(r.result && strstr(r.result, "\"reason\":\"aborted\"") && strstr(r.result, "\"truncated\":true"), "abort result: %s", r.result ? r.result : "");
    seq_run_free(&r);

    /* refused at prepare: a step that needs the capture engine; the engine in use; a pod without the hooks */
    CHECK(prep_cap(&r, "def f(bp):\n    bp.gpio(3).high()\n    bp.adc_read(\"ext\")\n", "{\"la\":[3]}", &e, &h) == SEQ_E_CAPTURE && !strcmp(e.bp, "engine") && e.step == 1,
          "adc_read: %d %s", e.code, e.msg);
    CHECK(prep_cap(&r, "def f(bp):\n    bp.adc_read(\"ext\")\n    bp.gpio(3).high()\n", "{\"la\":[3]}", &e, &h) == SEQ_E_CAPTURE, "adc_read first: %s", e.msg);
    g_cap_facts_rc = -1;
    CHECK(prep_cap(&r, prog, "{\"la\":[3]}", &e, &h) == SEQ_E_CAPTURE && !strcmp(e.bp, "engine"), "busy: %s", e.msg);
    g_cap_facts_rc = 0;
    CHECK(prep_cap(&r, prog, "{\"la\":[\"TRIG\",3]}", &e, &h) == 0 && r.cap.la_mask == 0x5, "a wiring name: %s", e.msg);
    seq_run_free(&r);
    CHECK(prep_cap(&r, prog, "{\"la\":[\"NOPE\"]}", &e, &h) == SEQ_E_BAD_ARG, "an unknown name: %s", e.msg);
    seq_hooks_t h2 = k_pod;
    seq_opts_t o = opts(NULL, NULL, 0, false);
    o.capture = "{\"la\":[3]}";
    CHECK(compile(prog) && seq_prepare(&r, &h2, g_prog, g_plen, NULL, &o, &e) == SEQ_E_CAPTURE && !strcmp(e.bp, "board"), "no hooks: %s", e.msg);
    /* with trigger_out at t0: the start comes first, the trigger keeps its time */
    CHECK(prep_cap(&r, "def f(bp):\n    bp.trigger_out(\"LA7\")\n    sleep(1 * ms)\n    bp.gpio(3).high()\n", "{\"la\":[3,7],\"pre_us\":0}", &e, &h) == 0, "trigger: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_wire[1] == CMD_CAPTURE && g_wire[13] == CMD_GPIO_STEP && r.res[0].ran == 1 && r.cap.pre_ns > 0, "capture, then the trigger (pre %lu)", (unsigned long)r.cap.pre_ns);
    CHECK(r.result && strstr(r.result, "\"truncated\":false"), "trigger result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak: %u", g_alloc_live);
}


/* ---- waits (phase 4): wait_for and start_on on the fake latch ---- */
/* The hard steps after a UART wait: armed on the time the bytes were seen and applied by the strobe; the fast
   reaction even with a long timeout (the wait's time is when the executor saw them). */
static void test_uart_wait_hard(void)
{
    printf("  uart wait: the hard steps after it applied, the fast reaction\n");
    seq_run_t r; seq_err_t e;
    static const char *k =
        "def f(bp):\n"
        "    with setup():\n"
        "        bp.gpio(5).low()\n"
        "    try:\n"
        "        bp.power_on(\"5v\")\n"
        "        bp.power_status()\n"
        "        bp.uart.wait_for(b\"APP_OK\", timeout=5 * s)\n"
        "        bp.gpio(5).high()\n"
        "        sleep(100 * us)\n"
        "        bp.gpio(5).low()\n"
        "    finally:\n"
        "        bp.gpio(5).input()\n"
        "        bp.power_off(\"5v\")\n";
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 38.8e-6);   /* the cached ratio 0.2 ppm off the FPGA's: 0.47 us over the 2.35 s wait */
    CHECK(prep(&r, k, NULL, &e) == 0, "prepare: %s", e.msg);
    unsigned w = 0;
    while (w < r.nsteps && !(r.steps[w].xf & SEQ_XF_WAIT)) w++;
    CHECK(w + 3 < r.nsteps && r.steps[w].wedge == SEQ_EDGE_UART, "the wait step %u", w);
    if (w + 3 >= r.nsteps) { seq_run_free(&r); return; }
    const int64_t react = (int64_t)(r.steps[w + 1].t - r.steps[w].t) * 4;
    CHECK(react >= (int64_t)SEQ_WAIT_REACT_NS && react < (int64_t)SEQ_WAIT_REACT_NS + 20000, "reaction %lld ns", (long long)react);
    CHECK(r.steps[w + 1].level == SEQ_LV_HARD && r.steps[w + 3].level == SEQ_LV_HARD, "hard after the wait: %u %u", r.steps[w + 1].level, r.steps[w + 3].level);
    g_uart_at = g_clock + 2350u * (SEQ_TICKS_PER_S / 1000u);   /* 2.35 s */
    g_uart_ends = 0; g_uart_on = false;
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(!r.failed && r.res[w].ran == 1, "the wait met: %s", res);
    for (unsigned i = w + 1; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL && r.steps[i].sec == SQ_SEC_BODY) {
            CHECK(r.res[i].hard == SEQ_HR_APPLIED && r.res[i].ran == 1, "step %u: hard %u (%s)", i, r.res[i].hard, res);
            CHECK(r.res[i].late_ns >= -60 && r.res[i].late_ns <= 60, "step %u: late %ld ns (the time base after the wait)", i, (long)r.res[i].late_ns);
        }
    CHECK(!strstr(res, "guarantee_broken") && !strstr(res, "not applied") && !strstr(res, "\"cat\":\"timing\""), "result: %s", res);
    CHECK(g_uart_ends == 1 && !g_uart_on, "the UART put back once, after the steps: %u", g_uart_ends);
    seq_run_free(&r);
    /* bounded steps (no strobe), a best-effort one, then a second UART wait: the teardown never on a bounded step's path */
    static const char *k2 =
        "def f(bp):\n"
        "    bp.uart.wait_for(b\"APP_OK\", timeout=5 * s)\n"
        "    bp.gpio(5).high()\n"
        "    sleep(100 * us)\n"
        "    bp.gpio(5).low()\n"
        "    sleep(10 * ms)\n"
        "    bp.gpio(6).high()\n"
        "    bp.uart.wait_for(b\"APP_OK\", timeout=5 * s)\n"
        "    bp.gpio(6).low()\n";
    hard_reset();
    g_hard = false;
    CHECK(prep(&r, k2, NULL, &e) == 0, "prepare 2: %s", e.msg);
    g_uart_at = g_clock + 100u * (SEQ_TICKS_PER_S / 1000u);
    g_uart_ends = 0; g_uart_on = false;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(!r.failed && !strstr(res, "\"cat\":\"timing\""), "bounded after the waits: %s", res);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL && r.steps[i].level == SEQ_LV_BOUNDED && r.res[i].ran)
            CHECK(r.res[i].late_ns <= 2000, "step %u late %ld ns", i, (long)r.res[i].late_ns);
    CHECK(g_uart_ends == 2 && !g_uart_on, "two waits, two teardowns: %u", g_uart_ends);
    g_uart_at = 0;
    seq_run_free(&r);
}

/* A UART wait polls without a break while bytes arrive: APP_OK at the end of a 280-byte burst, with the worker's 1 ms
   sleep between polls and the hard steps' sync edges every 20 ms, is seen within 0.35 ms of its last stop bit. */
static void test_uart_detect(void)
{
    printf("  uart wait: detection within 0.35 ms of the last byte\n");
    static char stream[400];
    size_t n = 0;
    for (; n < 280; n++) stream[n] = (char)('a' + n % 26);
    memcpy(stream + n, "APP_OK\r\nmore text after it\r\n", 30); n += 30;
    static const char *k =
        "def f(bp):\n"
        "    bp.gpio(5).high()\n"
        "    bp.uart.wait_for(b\"APP_OK\", timeout=5 * s)\n"
        "    bp.gpio(5).low()\n";
    long worst = 0;
    for (unsigned ph = 0; ph < 12; ph++) {
        seq_run_t r; seq_err_t e;
        hard_reset();
        seq_hard_k_cache = 0.096 * (1 + 39e-6);
        g_idle_ticks = SEQ_TICKS_PER_S / 1000u;
        CHECK(prep(&r, k, NULL, &e) == 0, "prepare: %s", e.msg);
        g_ustream = stream; g_ulen = n; g_upos = 0;
        g_uart_at = g_clock + 1234567u + ph * 21013u;   /* about 5 ms in, a different phase against the ticks each pass */
        g_uart_on = false;
        seq_run_sync(&r);
        unsigned w = 0;
        while (w < r.nsteps && !(r.steps[w].xf & SEQ_XF_WAIT)) w++;
        CHECK(!r.failed && w < r.nsteps && r.res[w].ran == 1, "pass %u: met (%s)", ph, r.result ? r.result : "");
        /* the 'K' (byte 285) ends at g_uart_at + 286 byte times; the match was seen at t0's move (s1) */
        const uint64_t kend = g_uart_at + 286u * UART_BYTE_TICKS;
        const uint64_t seen = g_uread_at[285];
        const long d = (long)((int64_t)(seen - kend) * 4 / 1000);
        if (d > worst) worst = d;
        CHECK(d >= 0 && d <= 350, "pass %u: seen %ld us after the 'K'", ph, d);
        seq_run_free(&r);
    }
    printf("    worst %ld us\n", worst);
    g_ustream = NULL; g_uart_at = 0;
    g_idle_ticks = SEQ_TICKS_PER_S / 10000;
}

static void test_wait(void)
{
    printf("  wait: wait_for, start_on, timeouts, refusals\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    at(3 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare at: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.res[2].hard == SEQ_HR_APPLIED, "a hard step right after at(): %u", r.res[2].hard);
    seq_run_free(&r);
    static const char *k_w =
        "def f(bp):\n"
        "    try:\n"
        "        bp.gpio(3).high()\n"                               /* 0 */
        "        sleep(1 * ms)\n"                                   /* 1 */
        "        bp.wait_for(rising(6), timeout=20 * ms)\n"         /* 2 */
        "        bp.gpio(3).low()\n"                                /* 3: moved to the reaction time */
        "        sleep(1 * ms)\n"                                   /* 4 */
        "        bp.gpio(4).high()\n"                               /* 5 */
        "        at(3 * ms)\n"                                      /* 6: from the edge */
        "        bp.gpio(4).low()\n"                                /* 7 */
        "    finally:\n"
        "        bp.gpio(5).low()\n";                               /* 8 */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, k_w, NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(r.nwait == 1 && (r.steps[2].xf & SEQ_XF_WAIT) && r.steps[2].pin == 6 && r.steps[2].wedge == SEQ_EDGE_RISING && r.steps[2].dur_us == 20000u,
          "the wait step: xf %02x pin %d", r.steps[2].xf, r.steps[2].pin);
    CHECK(r.steps[3].xf & SEQ_XF_REACT, "the first step after it moved: xf %02x", r.steps[3].xf);
    {
        const int64_t gap = (int64_t)(r.steps[3].t - r.steps[2].t) * 4;
        CHECK(gap >= (int64_t)SEQ_WAIT_REACT_NS && gap < (int64_t)SEQ_WAIT_REACT_NS + 20000, "reaction %lld ns", (long long)gap);
        CHECK((int64_t)(r.steps[5].t - r.steps[3].t) * 4 == 1000000, "the next keeps its sleep");
        CHECK((int64_t)(r.steps[7].t - r.steps[2].t) * 4 == 3000000, "at() counts from the wait");
    }
    CHECK(r.steps[3].level == SEQ_LV_HARD && r.steps[5].level == SEQ_LV_HARD && r.steps[7].level == SEQ_LV_HARD, "hard after the wait");
    g_edge_delay = 1234567u;   /* 4.9 ms after the latch */
    seq_run_sync(&r);
    /* bench wait A: an anchor under 20 ms old at the edge, no sync edge between the edge seen and the step after it
       (it took 22 us, the step ran past its bound) */
    {   /* (a sync edge may come later, at least 1.5 ms before a hard step: the fresh anchor of loop7c) */
        bool between = false;
        for (unsigned k = 2; k <= g_unarmed_edges && k < 16u; k++)
            if (g_sync_clock[k] >= g_edge_last && g_sync_clock[k] <= g_edge_last + (SEQ_WAIT_REACT_NS + 20000u) / 4u) between = true;
        CHECK(!between && g_unarmed_edges <= 2, "a short wait: %u sync edges, one between the edge and the step after it %d",
              g_unarmed_edges, between);
    }
    const char *res = r.result ? r.result : "";
    CHECK(!r.failed && r.res[2].ran == 1 && r.res[2].hard == SEQ_HR_APPLIED, "the wait ran: %s", res);
    CHECK(g_edge_writes == 2 && g_ecfg == 0, "the latch set, then off (%u writes, cfg %02x)", g_edge_writes, g_ecfg);
    {
        /* the steps after it on the edge: the plan offset (sequence clock, at the FPGA's ratio) from the edge's timestamp */
        const double base = (double)r.res[2].fpga_ts;   /* the two synchronizers cancel in the difference */
        for (unsigned i = 3; i < 8; i++) {
            if (r.steps[i].kind != SQ_K_CALL) continue;
            CHECK(r.res[i].hard == SEQ_HR_APPLIED && r.res[i].ran == 1, "step %u: hard %u", i, r.res[i].hard);
            const double want = base + (double)(r.steps[i].t - r.steps[2].t) * 0.096 * (1 + g_ppm * 1e-6);
            const double d = (double)r.res[i].fpga_ts - want;
            CHECK(d > -1.5 && d < 1.5, "step %u: fpga_ts %lld want %.1f", i, (long long)r.res[i].fpga_ts, want);
        }
        const uint32_t ts16 = (fpga_at(g_edge_last) + 2u) & 0xFFFFu;
        CHECK(((uint32_t)r.res[2].fpga_ts & 0xFFFFu) == ts16, "the edge's timestamp %lld (%04x)", (long long)r.res[2].fpga_ts, ts16);
    }
    CHECK(strstr(res, "\"cmd\":\"wait_for\"") && strstr(res, "\"la\":6,\"edge\":\"rising\",\"timeout_us\":20000"), "wait json: %s", res);
    CHECK(strstr(res, "\"measured_us\":") && strstr(res, "\"waited_us\":") && strstr(res, "\"after_edge\":true"), "wait json 2: %s", res);
    {
        const long waited = json_long(res, "\"waited_us\":", "\"wait_for\"");
        CHECK(waited >= 4930 && waited <= 4950, "waited_us %ld", waited);
        const long pl = json_long(res, "\"planned_us\":", "\"i\":5,");
        const long me = json_long(res, "\"measured_us\":", "\"wait_for\"");
        CHECK(pl - me > 1000 && pl - me < 1100, "a later step's planned_us is on the edge: %ld vs %ld", pl, me);
    }
    CHECK(strstr(res, "\"t0_source\":\"timer\"") && !strstr(res, "guarantee_broken"), "result: %s", res);
    seq_run_free(&r);

    /* a 100 ms wait (spun) whose edge comes after 61 ms: the anchor kept fresh between the polls (a sync edge every
       20 ms), none between the edge seen and the step after it; an edge in the few us between a poll and its sync
       edge (whose timestamp replaces the edge's) is taken at the sync edge, not exact */
    static const char *k_wl =
        "def f(bp):\n"
        "    bp.gpio(3).high()\n"                                  /* 0 */
        "    bp.wait_for(rising(6), timeout=100 * ms)\n"           /* 1 */
        "    bp.gpio(3).low()\n"                                   /* 2 */
        "    sleep(100 * us)\n"                                    /* 3 */
        "    bp.gpio(4).high()\n";                                 /* 4 */
    {
        uint64_t sync3 = 0, set = 0;
        for (int pass = 0; pass < 2; pass++) {
            hard_reset();
            seq_hard_k_cache = 0.096 * (1 + 39e-6);
            CHECK(prep(&r, k_wl, NULL, &e) == 0, "prepare long: %s", e.msg);
            g_edge_delay = 61u * SEQ_TICKS_PER_S / 1000u;
            seq_run_sync(&r);
            const char *rl = r.result ? r.result : "";
            CHECK(!r.failed && r.res[1].ran == 1 && r.res[1].hard == SEQ_HR_APPLIED, "long wait %d: %s", pass, rl);
            CHECK(g_unarmed_edges >= 3 && g_unarmed_edges <= 5, "long wait %d: %u sync edges (the start's, then every 20 ms)", pass, g_unarmed_edges);
            for (unsigned i = 2; i < 5; i += 2)
                CHECK(r.res[i].hard == SEQ_HR_APPLIED && r.res[i].late_ns > -1000 && r.res[i].late_ns < 1000, "long wait step %u: hard %u late %d ns",
                      i, r.res[i].hard, (int)r.res[i].late_ns);
            CHECK(!strstr(rl, "guarantee_broken") && !strstr(rl, "\"cat\":\"timing\""), "long wait %d: %s", pass, rl);
            if (pass == 0) { sync3 = g_unarmed_edges >= 3 ? g_sync_clock[3] : 0; set = g_edge_last - g_edge_delay; }   /* the latch's tick */
            seq_run_free(&r);
        }
        /* the overwrite: the edge just before the third sync edge (after the poll that came before it) */
        CHECK(sync3 > set, "the third sync edge after the latch");
        hard_reset();
        seq_hard_k_cache = 0.096 * (1 + 39e-6);
        CHECK(prep(&r, k_wl, NULL, &e) == 0, "prepare over 2: %s", e.msg);
        g_edge_delay = sync3 - 200u - set;   /* 0.8 us before it */
        seq_run_sync(&r);
        const char *ro = r.result ? r.result : "";
        CHECK(!r.failed && r.res[1].ran == 1 && r.res[1].hard == 0, "over: the wait ran, not exact (hard %u): %s", r.res[1].hard, ro);
        {
            const double d = (double)(int16_t)(uint16_t)((uint32_t)r.res[1].fpga_ts - (fpga_at(sync3) + 2u));
            CHECK(d > -3.0 && d < 3.0, "over: the edge at the sync edge (%+.1f clocks)", d);
        }
        CHECK(r.res[2].hard == SEQ_HR_APPLIED && r.res[2].late_ns < 2000, "over: the step after it: hard %u late %d", r.res[2].hard, (int)r.res[2].late_ns);
        seq_run_free(&r);
    }

    /* the timeout: wait_timeout, the steps after it do not run, finally does */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, k_w, NULL, &e) == 0, "prepare 2: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.failed && r.res[2].ran == 2 && !r.res[3].ran && !r.res[7].ran && r.res[8].ran == 1, "timeout: ran %u %u %u", r.res[2].ran, r.res[3].ran, r.res[8].ran);
    CHECK(strstr(res, "\"cat\":\"wait_timeout\",\"step\":2") && strstr(res, "no rising edge on LA6 within 20000 us"), "timeout json: %s", res);
    CHECK(g_ecfg == 0, "the latch off after a timeout");
    seq_run_free(&r);

    /* a slow wait (timeout over 100 ms): the reaction grows by the idle */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    bp.wait_for(falling(6), timeout=2)\n    bp.gpio(3).high()\n", NULL, &e) == 0, "prepare 3: %s", e.msg);
    CHECK((int64_t)(r.steps[1].t - r.steps[0].t) * 4 >= (int64_t)(SEQ_WAIT_REACT_NS + SEQ_WAIT_SLOW_NS), "slow reaction");
    g_edge_delay = 50u * SEQ_TICKS_PER_S / 1000u;
    seq_run_sync(&r);
    CHECK(!r.failed && r.res[0].ran == 1 && r.res[1].ran == 1 && r.res[1].hard == SEQ_HR_APPLIED, "slow wait: %s", r.result ? r.result : "");
    seq_run_free(&r);

    /* a bounded write right before it at the same time: its frame sets the latch first, it is not hard */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    bp.wait_for(edge(6), timeout=5 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare 4: %s", e.msg);
    {
        const seq_frame_t *f = (const seq_frame_t *)(const void *)(r.pool + r.steps[0].frame);
        CHECK((r.steps[0].xf & SEQ_XF_LATCH) && (r.steps[1].xf & SEQ_XF_ARMED) && r.steps[0].level == SEQ_LV_BOUNDED, "pre-armed: xf %02x %02x level %u",
              r.steps[0].xf, r.steps[1].xf, r.steps[0].level);
        CHECK(f->b[0] == 2 && f->b[1] == 0x48 && f->b[2] == (SEQ_EDGE_FINE | 5u | SEQ_EDGE_EITHER << 4) && f->b[4] == CMD_GPIO_SET, "the latch first: %02x %02x %02x", f->b[0], f->b[1], f->b[2]);
    }
    g_edge_delay = 400000u;
    seq_run_sync(&r);
    CHECK(!r.failed && r.res[1].ran == 1 && r.res[2].hard == SEQ_HR_APPLIED && g_edge_writes == 2, "pre-armed run (%u writes): %s", g_edge_writes, r.result ? r.result : "");
    seq_run_free(&r);

    /* a best-effort step right before it: the executor sets the latch before that step runs */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    sleep(1 * ms)\n    bp.ping()\n    bp.wait_for(rising(6), timeout=5 * ms)\n    bp.gpio(3).low()\n", NULL, &e) == 0, "prepare 4b: %s", e.msg);
    CHECK((r.steps[1].xf & SEQ_XF_PRELATCH) && (r.steps[2].xf & SEQ_XF_ARMED), "pre-latched: xf %02x %02x", r.steps[1].xf, r.steps[2].xf);
    g_edge_delay = 2000u;   /* 8 us after the latch: during the ping (10 us) */
    seq_run_sync(&r);
    CHECK(!r.failed && r.res[2].ran == 1 && r.res[3].ran == 1 && g_edge_writes == 2 && r.res[2].issued_us < r.res[1].issued_us,
          "pre-latched run (%u writes, latch %d us, ping end %d us): %s", g_edge_writes, (int)r.res[2].issued_us, (int)r.res[1].end_us, r.result ? r.result : "");
    seq_run_free(&r);

    /* the bench's case (a pull-up through the I2C expander right before the wait): the edge comes early in a long
       best-effort step, the pod sees it when that step is done. The steps after it move by the difference
       (seen_late_us) and keep their reaction time instead of running late. */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    sleep(1 * ms)\n    bp.ping()\n    bp.wait_for(rising(6), timeout=5 * ms)\n    bp.gpio(3).low()\n"
                   "    sleep(100 * us)\n    bp.gpio(3).high()\n", NULL, &e) == 0, "prepare 4c: %s", e.msg);
    g_edge_delay = 4000u;      /* 16 us after the latch */
    g_exec_cost = 75000u;      /* the step takes 300 us */
    seq_run_sync(&r);
    g_exec_cost = 2500u;
    res = r.result ? r.result : "";
    CHECK(!r.failed && r.res[2].ran == 1 && r.res[3].ran == 1 && r.res[5].ran == 1 && !strstr(res, "\"cat\":\"timing\""), "seen late: %s", res);
    CHECK(r.res[2].late_ns > 250000 && r.res[2].late_ns < 300000 && strstr(res, "\"seen_late_us\":"), "seen_late %ld", (long)r.res[2].late_ns);
    {
        const long me = json_long(res, "\"measured_us\":", "\"wait_for\"");
        CHECK(me >= 1010 && me <= 1020, "measured_us is the edge: %ld", me);
        CHECK(r.res[3].late_ns < 2000 && r.res[5].late_ns < 2000, "the steps after it on time: %ld %ld", (long)r.res[3].late_ns, (long)r.res[5].late_ns);
    }
    seq_run_free(&r);

    /* start_on: t0 is the edge; the first step comes the reaction after it, hard */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    seq_opts_t o = opts(NULL, NULL, 0, false);
    snprintf(o.start_on, sizeof(o.start_on), "6");
    o.start_edge = SEQ_EDGE_FALLING;
    o.start_timeout_ms = 50;
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", &o, &e) == 0, "prepare 5: %s", e.msg);
    CHECK(r.start_la == 6 && r.lead[1] == 0 && (r.steps[0].xf & SEQ_XF_REACT) && r.steps[0].level == SEQ_LV_HARD, "start_on plan: la %d lead %lu xf %02x",
          r.start_la, (unsigned long)r.lead[1], r.steps[0].xf);
    g_edge_delay = 3000000u;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(!r.failed && r.start_ok == 1 && r.res[0].hard == SEQ_HR_APPLIED && r.res[2].hard == SEQ_HR_APPLIED, "start_on run: %s", res);
    CHECK(strstr(res, "\"t0_source\":\"start_on\",\"start_on\":{\"la\":6,\"edge\":\"falling\",\"timeout_us\":50000,\"seen\":true,\"waited_us\":") &&
          strstr(res, "\"t0_edge_fpga_ts\":"), "start_on json: %s", res);
    {
        const double want = (double)r.start_ts + (double)r.steps[0].t * 0.096;
        CHECK((double)r.res[0].fpga_ts - want > -1.5 && (double)r.res[0].fpga_ts - want < 1.5, "first step on the edge: %lld want %.1f", (long long)r.res[0].fpga_ts, want);
        const long w = json_long(res, "\"waited_us\":", "\"start_on\":{");
        CHECK(w >= 11990 && w <= 12010, "start waited_us %ld", w);
    }
    seq_run_free(&r);

    /* review 4: a 60 s start_on, the cached ratio 3 ppm off the FPGA's (180 us at the edge), polled once a 1 ms tick:
       the edge's 16-bit timestamp must not unwrap a counter period (2.73 ms) early, whatever the edge's phase to the poll */
    {
        const uint64_t idle0 = g_idle_ticks;
        g_idle_ticks = SEQ_TICKS_PER_S / 1000u;
        unsigned bad = 0;
        for (unsigned k = 0; k < 8; k++) {
            hard_reset();
            seq_hard_k_cache = 0.096 * (1 + 36e-6);
            seq_opts_t o4 = opts(NULL, NULL, 0, false);
            snprintf(o4.start_on, sizeof(o4.start_on), "6");
            o4.start_edge = SEQ_EDGE_RISING;
            o4.start_timeout_ms = 65000;
            if (prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", &o4, &e) != 0) { CHECK(0, "prepare 60 s: %s", e.msg); break; }
            g_edge_delay = 60ull * SEQ_TICKS_PER_S + k * 31250u;   /* 125 us steps over the 1 ms poll */
            seq_run_sync(&r);
            /* the edge on the extended FPGA counter, from the first sync edge (hs) at the fake's true rate */
            const double want = (double)r.hs_ts + ((double)g_edge_last * 0.096 * (1 + g_ppm * 1e-6) - (double)r.hs_tick * 0.096 * (1 + g_ppm * 1e-6));
            const double off = (double)r.start_ts - want;
            if (r.start_ok != 1 || off < -2.5 || off > 2.5) {
                bad++;
                printf("    60 s start_on %u: ok %u, the edge's timestamp %+.1f clocks off\n", k, r.start_ok, off);
            }
            seq_run_free(&r);
        }
        CHECK(bad == 0, "60 s start_on: %u of 8 edges time-stamped off", bad);
        /* polls 3 ms apart (a busy worker): the 16-bit timestamp cannot tell which period, not exact */
        g_idle_ticks = 3u * SEQ_TICKS_PER_S / 1000u;
        hard_reset();
        seq_hard_k_cache = 0.096 * (1 + 39e-6);
        seq_opts_t o5 = opts(NULL, NULL, 0, false);
        snprintf(o5.start_on, sizeof(o5.start_on), "6");
        o5.start_edge = SEQ_EDGE_RISING;
        o5.start_timeout_ms = 1000;
        if (prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", &o5, &e) == 0) {
            g_edge_delay = 100ull * SEQ_TICKS_PER_S / 1000u;
            seq_run_sync(&r);
            CHECK(r.start_ok == 2, "polls 3 ms apart: start_ok %u (2: not exact)", r.start_ok);
            CHECK(r.res[0].ran == 1 && r.ht0_q != 0, "polls 3 ms apart: t0 on the FPGA counter, the step ran");
            seq_run_free(&r);
        }
        g_idle_ticks = idle0;
    }

    /* start_on's timeout: nothing in the body ran */
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    try:\n        bp.gpio(3).high()\n    finally:\n        bp.gpio(3).low()\n", &o, &e) == 0, "prepare 6: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.failed && !r.res[0].ran && r.res[1].ran == 1 && strstr(res, "\"cat\":\"start_timeout\"") && strstr(res, "\"seen\":false") &&
          strstr(res, "\"message\":\"start_on: no falling edge on LA6 within 50000 us\""), "start timeout: %s", res);
    seq_run_free(&r);

    /* refusals: gateware, the pod's own pin, trigger_out, start_on with trigger_out, a bad timeout */
    hard_reset();
    g_hard = false;
    CHECK(prep(&r, "def f(bp):\n    bp.wait_for(rising(6), timeout=1 * ms)\n", NULL, &e) == SEQ_E_WAIT && !strcmp(e.bp, "gateware") && e.step == 0,
          "no latch: %d %s %s", e.code, e.bp, e.msg);
    hard_reset();
    g_drives = 1u << 5;
    CHECK(prep(&r, "def f(bp):\n    bp.wait_for(rising(6), timeout=1 * ms)\n", NULL, &e) == SEQ_E_WAIT && !strcmp(e.bp, "pin") && strstr(e.msg, "drives LA6"),
          "driven: %d %s %s", e.code, e.bp, e.msg);
    hard_reset();
    seq_opts_t o2 = opts("6", NULL, 0, false);
    CHECK(prep(&r, "def f(bp):\n    bp.wait_for(rising(6), timeout=1 * ms)\n", &o2, &e) == SEQ_E_WAIT && strstr(e.msg, "trigger_out pin"), "trigger pin: %s", e.msg);
    seq_opts_t o3 = opts("1", NULL, 0, false);
    snprintf(o3.start_on, sizeof(o3.start_on), "6");
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n", &o3, &e) == SEQ_E_WAIT && !strcmp(e.bp, "trigger_out") && e.step == -1, "start_on + trigger: %s", e.msg);
    CHECK(prep(&r, "def f(bp):\n    bp.wait_for(rising(6), timeout=0)\n", NULL, &e) == SEQ_E_BAD_ARG, "timeout 0: %s", e.msg);
    /* the planner (no hooks): hard_plan stands for the gateware */
    hard_reset();
}

/* gpio.read in the body: a bounded GPIO_GET, the pin's bit the value; polled at 100 us in a while loop. */
static void test_read(void)
{
    printf("  gpio.read: bounded GPIO_GET, polled in a loop\n");
    seq_run_t r; seq_err_t e;
    const char *src = "def f(bp):\n    bp.gpio(3).high()\n    with deadline(2 * ms):\n        while bp.gpio(1).read() == 0:\n            sleep(100 * us)\n"
                      "    v = bp.gpio(2).read()\n    check(v == 1, \"LA2\")\n    bp.gpio(3).low()\n";
    g_levels = 0x2u; g_reads = 0;   /* LA2 high, LA1 low: the loop runs to the deadline */
    if (prep(&r, src, NULL, &e) == 0) {
        for (unsigned i = 0; i < r.nsteps; i++)
            if (r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level != SEQ_LV_BEST_EFFORT, "step %u level %u", i, r.steps[i].level);
        seq_run_sync(&r);
        CHECK(!r.failed && g_reads >= 17 && g_reads <= 22, "reads %u failed %d: %.400s", g_reads, r.failed, r.result ? r.result : "");
        CHECK(r.result && strstr(r.result, "\"expired\":true") && !strstr(r.result, "\"unsplit\":true"), "result: %.600s", r.result ? r.result : "");
        seq_run_free(&r);
    } else CHECK(0, "prepare: %s", e.msg);
    g_levels = 0x1u; g_reads = 0;   /* LA1 high: the first read ends the loop; LA2 low fails the check */
    if (prep(&r, src, NULL, &e) == 0) {
        seq_run_sync(&r);
        CHECK(g_reads == 2 && r.failed && r.result && strstr(r.result, "\"cat\":\"check\""), "reads %u: %.400s", g_reads, r.result ? r.result : "");
        seq_run_free(&r);
    } else CHECK(0, "prepare: %s", e.msg);
    seq_frame_t f = { .kind = SEQ_FK_FPGA, .len = 6, .b = {3, CMD_GPIO_SET, 6, CMD_STROBE_ARM, 1, CMD_STROBE_ARM} };
    CHECK(!seq_hard_fits(&f), "reject nested arm after an ordinary frame");
    f.len = 4;
    CHECK(seq_hard_fits(&f), "arm opcode in payload data is harmless");
    CHECK(seq_split_static("{\"cmd\":\"gpio\"}", &f, 0) == 1 && (f.flags & SEQ_FF_READ) && !seq_hard_fits(&f), "static read frame");
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}


/* A loop of N iterations against its unrolled form, the FPGA 39 ppm fast: the same applies at the same FPGA
   times (the back edge moves the FPGA's t0 by the plan, at the nominal ratio, not by sequence-clock time). */
static void loop_applies(const char *src, uint64_t *out, unsigned *n, const char **lv)
{
    seq_run_t r; seq_err_t e;
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, src, NULL, &e) == 0, "loop drift prepare: %s", e.msg);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(!r.failed && !strstr(res, "guarantee_broken"), "loop drift run: %s", res);
    *lv = strstr(res, "\"level\":\"bounded\"") ? "bounded" : "hard";
    *n = g_applies < 64u ? g_applies : 64u;
    for (unsigned i = 0; i < *n; i++) out[i] = g_edge_clock[i];
    seq_run_free(&r);
}
static void test_loop_drift(void)
{
    printf("  loop drift: a loop lands where its unrolled form does\n");
    static char ku[4096];
    size_t o = (size_t)snprintf(ku, sizeof(ku), "def f(bp):\n");
    for (int k = 0; k < 8; k++)
        o += (size_t)snprintf(ku + o, sizeof(ku) - o, "    bp.gpio(3).high()\n    sleep(50 * us)\n    bp.gpio(3).low()\n    sleep(10 * ms - 50 * us)\n");
    static const char *kl = "def f(bp):\n    for i in range(8):\n        bp.gpio(3).high()\n        sleep(50 * us)\n"
                            "        bp.gpio(3).low()\n        sleep(10 * ms - 50 * us)\n";
    uint64_t a[64], b[64];
    unsigned na = 0, nb = 0;
    const char *la = "", *lb = "";
    loop_applies(ku, a, &na, &la);
    loop_applies(kl, b, &nb, &lb);
    CHECK(na == 16u && nb == 16u, "applies: unrolled %u (%s), loop %u (%s)", na, la, nb, lb);
    for (unsigned i = 1; i < na && i < nb; i++) {
        const int64_t d = (int64_t)(b[i] - b[0]) - (int64_t)(a[i] - a[0]);
        CHECK(d >= -1 && d <= 1, "apply %u: loop %lld ticks from the unrolled form", i, (long long)d);
    }
    /* one time base: 10 ms on the sequence clock (2.5M ticks), the FPGA's 39 ppm fast clock corrected */
    if (nb >= 16u) {
        const int64_t d = (int64_t)(b[14] - b[0]) - 7 * 2500000;
        CHECK(d >= -2 && d <= 2, "7 periods: %lld ticks off 70 ms on the sequence clock", (long long)d);
    }
}

/* Hard and bounded steps on one clock: 20 pulses 10 ms apart, hard (the strobe at the FPGA's 39 ppm fast clock) and
   bounded (no strobe): every edge at its plan on the sequence clock, both runs alike. */
static void test_one_timebase(void)
{
    printf("  one time base: hard and bounded steps on the sequence clock\n");
    static const char *k = "def f(bp):\n    for i in range(20):\n        bp.gpio(3).high()\n        sleep(10 * ms)\n";
    seq_run_t r; seq_err_t e;
    uint64_t hard[64], bnd[64];
    unsigned nh = 0, nbd = 0;
    for (int pass = 0; pass < 2; pass++) {
        hard_reset();
        seq_hard_k_cache = 0;   /* measured: two sync edges */
        g_hard = pass == 0;
        g_execs = 0;
        CHECK(prep(&r, k, NULL, &e) == 0, "prepare: %s", e.msg);
        seq_run_sync(&r);
        const char *res = r.result ? r.result : "";
        CHECK(!r.failed && !strstr(res, "guarantee_broken") && !strstr(res, "\"cat\":\"timing\""), "pass %d: %s", pass, res);
        if (pass == 0) { nh = g_applies < 64u ? g_applies : 64u; for (unsigned i = 0; i < nh; i++) hard[i] = g_edge_clock[i]; }
        else { nbd = g_execs < 64u ? g_execs : 64u; for (unsigned i = 0; i < nbd; i++) bnd[i] = g_exec_clock[i]; }
        seq_run_free(&r);
    }
    g_hard = true;
    CHECK(nh == 20u && nbd >= 20u, "hard applies %u, bounded writes %u", nh, nbd);
    for (unsigned i = 1; i < nh && i < 20u; i++) {
        const int64_t dh = (int64_t)(hard[i] - hard[0]) - (int64_t)i * 2500000;
        CHECK(dh >= -2 && dh <= 2, "hard %u: %lld ticks off its plan", i, (long long)dh);
    }
    for (unsigned i = 1; i < nbd && i < 20u; i++) {
        const int64_t db = (int64_t)(bnd[i] - bnd[0]) - (int64_t)i * 2500000;
        CHECK(db >= -40 && db <= 40, "bounded %u: %lld ticks off its plan (the fake clock steps)", i, (long long)db);
    }
}

/* A bounded adc_read in a loop: every pass's value read back (the post operations after a jump), and the bounded
   steps after the decisions on time. */
static void test_loop_reads(void)
{
    printf("  loop reads: a bounded adc_read every pass, the steps after decisions on time\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_path = ANALOG_PATH_ADC_EXT; g_adc_armed = g_adc_posts = 0; g_adc_mv = 1250;
    g_pre_cost = 23u * (SEQ_TICKS_PER_S / 1000000u);
    static const char *k =
        "def f(bp):\n"
        "    sleep(25 * ms)\n"
        "    with deadline(3 * ms):\n"
        "        while bp.adc_read(\"ext\") < 5.0:\n"
        "            sleep(200 * us)\n"
        "    bp.gpio(3).high()\n"
        "    bp.wait_for(bp.adc_read(\"ext\") > 1.0, timeout=5 * ms)\n"
        "    bp.gpio(3).low()\n";
    CHECK(prep(&r, k, NULL, &e) == 0, "prepare: %s", e.msg);
    unsigned rd = 0;
    for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].kind == SQ_K_CALL && r.steps[i].res == SEQ_RES_ADC) { rd++; CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "read %u level %u", i, r.steps[i].level); }
    CHECK(rd == 2, "two read steps: %u", rd);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    unsigned n = 0, good = 0;
    for (const char *p = strstr(res, "\"cmd\":\"adc_read\""); p; p = strstr(p + 1, "\"cmd\":\"adc_read\"")) {
        n++;
        const char *v = strstr(p, "\"data\":{\"value\":");
        const char *nx = strstr(p + 1, "\"cmd\":");
        if (v && (!nx || v < nx) && strtod(v + 16, NULL) == 1.25) good++;
    }
    CHECK(n >= 8 && good == n, "every pass read 1.25: %u of %u", good, n);
    CHECK(g_adc_posts == (int)n && g_adc_armed == 0, "posts %d for %u reads, armed %d", g_adc_posts, n, g_adc_armed);
    CHECK(!strstr(res, "\"cat\":\"timing\"") && !strstr(res, "guarantee_broken"), "the bounded steps on time: %s", res);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL && r.steps[i].level == SEQ_LV_BOUNDED && r.res[i].ran)
            CHECK(r.res[i].late_ns <= 2000, "step %u late %ld ns", i, (long)r.res[i].late_ns);
    seq_run_free(&r);
    /* the read-backs take 40 us each (the gpio's post must not eat the next read's lead):, the bounded steps stay on time */
    g_post_cost = 40u * (SEQ_TICKS_PER_S / 1000000u);
    CHECK(prep(&r, k, NULL, &e) == 0, "prepare 2: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(!strstr(res, "\"cat\":\"timing\"") && strstr(res, "\"value\":0}") == NULL, "slow posts: %s", res);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].kind == SQ_K_CALL && r.steps[i].level == SEQ_LV_BOUNDED && r.res[i].ran)
            CHECK(r.res[i].late_ns <= 2000, "slow posts: step %u late %ld ns", i, (long)r.res[i].late_ns);
    g_post_cost = 0;
    g_pre_cost = 0;
    seq_run_free(&r);
}


/* ---- safety (phase 5b): monitors, max_misses, the bounded safe step ---- */
/* GPIO_SET of LA `la` to `lv` on the wire: how often */
static unsigned wire_has(uint8_t cmd_, uint8_t la, uint8_t lv)
{
    unsigned n = 0;
    for (unsigned o = 0; o + 3u < g_wn; o += 1u + g_wire[o]) if (g_wire[o + 1] == cmd_ && g_wire[o + 2] == la - 1u && g_wire[o + 3] == lv) n++;
    return n;
}
static int prep_json(seq_run_t *r, const char *src, const char *json, seq_err_t *e)
{
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    o.run_json = json;
    return prep(r, src, json ? &o : NULL, e);
}


/* The wake timer sleeps toward monitor samples and timers only: a hard step right after a sleep ran on cold code, and
   the next hard step 41 us later lost its slack (bench 181e34ef: not applied by the strobe, 12.8 us late). */
static void test_wake_steps(void)
{
    printf("  the wake timer: never within 0.5 ms of a step; tight hard pairs keep their slack\n");
    seq_run_t r; seq_err_t e;
    static const char *k_h1 =
        "def f(bp):\n    sleep(2 * ms)\n    bp.gpio(13).high()\n    sleep(41 * us)\n    bp.gpio(13).low()\n    sleep(41 * us)\n"
        "    bp.gpio(13).high()\n    sleep(41 * us)\n    bp.gpio(13).low()\n";
    for (int pass = 0; pass < 2; pass++) {
        hard_reset();
        seq_hard_k_cache = pass ? 0.096 * (1 + 39e-6) : 0;
        g_sleeps = g_step_after_sleep = 0; g_slept = g_cold = false;
        g_miss_val = 9;
        CHECK(prep(&r, k_h1, NULL, &e) == 0, "prepare: %s", e.msg);
        seq_run_sync(&r);
        const char *res = r.result ? r.result : "";
        CHECK(!strstr(res, "guarantee_broken") && strstr(res, "\"hard_steps\":4"), "pass %d: %s", pass, res);
        CHECK(g_applies == 4, "pass %d: applies %u", pass, g_applies);
        CHECK(g_sleeps == 0 && g_step_after_sleep == 0, "pass %d: no sleep toward a step (%u sleeps)", pass, g_sleeps);
        /* steps 41 us apart: the cache misses before each arm after the first are read (the monitor's 9) */
        CHECK(g_miss_clears == 4 && (strstr(res, "\"cache_misses\":9}") || strstr(res, "\"cache_misses\":9,")), "pass %d: cache misses: %s", pass, res);
        seq_run_free(&r);
    }
    /* with a monitor: the executor sleeps between its samples, a step never follows a sleep directly */
    hard_reset();
    g_sleeps = g_step_after_sleep = 0; g_slept = g_cold = false;
    g_levels = 0;
    CHECK(prep(&r, "def f(bp):\n    with safe_state():\n        bp.gpio(6).high()\n"
                   "    with monitor(lambda: bp.gpio(5).read() == 0, every=200 * us, on_fail=\"safe_state\"):\n"
                   "        sleep(3 * ms)\n        bp.gpio(13).high()\n        sleep(41 * us)\n        bp.gpio(13).low()\n"
                   "        sleep(2 * ms)\n        bp.gpio(13).high()\n        sleep(41 * us)\n        bp.gpio(13).low()\n", NULL, &e) == 0,
          "prepare monitor: %s", e.msg);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(g_sleeps > 5, "the executor slept between samples: %u", g_sleeps);
    CHECK(g_step_after_sleep == 0, "a step right after a sleep: %u", g_step_after_sleep);
    CHECK(!strstr(res, "guarantee_broken") && strstr(res, "\"hard_steps\":4"), "monitor: %s", res);
    seq_run_free(&r);
}

/* Bench (ss_base.py, 2026-12-10): a monitor's trip 20 ms into the body reacted in 948 us instead of 44 us. The executor
   had spun 20 ms (samples 100 us apart leave no room to sleep), and the yield's tick (SEQ_YIELD_NS) came between the
   trip and safe_state's first write. A trip's safe_state never waits for the yield. */
static void test_trip_no_yield(void)
{
    printf("  a trip's safe_state: never behind the executor's yield (violation at 3, 20, 50 ms)\n");
    seq_run_t r; seq_err_t e;
    static const unsigned k_d[] = { 3, 20, 50, 19, 21 };
    for (unsigned k = 0; k < sizeof(k_d) / sizeof(k_d[0]); k++) {
        char src[400];
        snprintf(src, sizeof(src), "def f(bp):\n    with safe_state():\n        bp.gpio(6).high()\n"
                 "    monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail=\"safe_state\")\n    sleep(%u * ms)\n    bp.gpio(4).high()\n    sleep(20 * ms)\n", k_d[k]);
        uint64_t t0b = 0;
        for (int pass = 0; pass < 2; pass++) {   /* pass 0 learns where t0 is (the run is deterministic), pass 1 trips */
            g_levels = 0; g_reads = 0;
            CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s", e.msg);
            g_lv_from = pass ? t0b + (uint64_t)k_d[k] * (SEQ_TICKS_PER_S / 1000u) : 0; g_lv_alt = 1u << 12; g_lv_until = UINT64_MAX;
            g_read_cost = 30u * (SEQ_TICKS_PER_S / 1000000u);   /* no 80 us left between two samples: no sleep */
            const uint64_t it = g_idle_ticks;
            g_idle_ticks = SEQ_TICKS_PER_S / 1000u;   /* the tick a yield gives away */
            seq_run_sync(&r);
            g_idle_ticks = it; g_read_cost = 0; g_lv_from = 0;
            t0b = r.t0b;
            if (pass) {
                const double us_ = (double)(r.safe_first - r.mon[0].first_viol) * 1e6 / (double)SEQ_TICKS_PER_S;
                CHECK(r.trip == SEQ_TRIP_MONITOR && r.safe_first >= 0 && r.mon[0].first_viol >= 0, "%u ms: trip %u", k_d[k], r.trip);
                CHECK(us_ < 400.0, "%u ms: safe_state's write %.1f us after the violating sample", k_d[k], us_);
            }
            if (pass == 0) seq_run_free(&r);
        }
        seq_run_free(&r);
    }
}

/* Bench 59b9eef0 (tasks): the body's hard steps while a task waits on an edge (4a); a task's hard loop with a monitor
   (5a); a task's 45 us loop and a body step inside it (6). */
static const char *k_t4 =
    "def f(bp):\n    with setup():\n        bp.gpio(13).low()\n        bp.gpio(6).low()\n    try:\n"
    "        with task(name=\"ack\", join=True):\n            bp.wait_for(rising(5), timeout=30 * ms)\n            bp.gpio(6).high()\n"
    "        for i in range(20):\n            bp.gpio(13).high()\n            sleep(1 * ms)\n            bp.gpio(13).low()\n            sleep(1 * ms)\n"
    "    finally:\n        bp.gpio(6).low()\n";
static const char *k_t5 =
    "def f(bp):\n    with setup():\n        bp.gpio(13).low()\n        bp.gpio(8).low()\n        bp.gpio(6).low()\n"
    "    with safe_state():\n        bp.gpio(6).high()\n    try:\n"
    "        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail=\"fault\", name=\"m\")\n"
    "        with task(name=\"hb\"):\n            for i in range(50):\n                bp.gpio(8).high()\n                sleep(500 * us)\n"
    "                bp.gpio(8).low()\n                sleep(500 * us)\n"
    "        sleep(60 * ms)\n        bp.gpio(13).high()\n        sleep(1 * ms)\n"
    "    finally:\n        bp.gpio(13).low()\n        bp.gpio(8).low()\n";
static const char *k_t6 =
    "def f(bp):\n    with setup():\n        bp.gpio(8).low()\n        bp.gpio(6).low()\n    try:\n"
    "        with task(name=\"fast\", join=True):\n            for i in range(100):\n                bp.gpio(8).high()\n                sleep(45 * us)\n"
    "                bp.gpio(8).low()\n                sleep(45 * us)\n"
    "        sleep(2 * ms)\n        bp.gpio(6).high()\n        sleep(10 * ms)\n"
    "    finally:\n        bp.gpio(6).low()\n";
extern uint32_t seq_host_xchg_ns;
static unsigned g_tr_misses;
static void task_run(const char *src)
{
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_levels = 0; g_reads = 0; g_lv_from = 0;
    seq_hooks_t h = k_pod;
    h.warm = h_warm;
    board();
    g_clock = 0x1000; g_wn = 0; g_masked = g_unmasked = g_execs = 0; g_exec_extra = 0;
    g_tr_misses = UINT32_MAX;
    CHECK(compile(src) && seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    g_tr_misses = r.misses;
    seq_run_free(&r);
}
static void test_task_hard(void)
{
    printf("  tasks and hard steps (bench 59b9eef0 A, B, C)\n");
    /* a cursor switch (and a task's start) on the pod: cold code, about 10 us (bench 6138bb8d: 4a, 5a, 6) */
    for (unsigned xc = 0; xc <= 20000u; xc += 5000u) {
    seq_host_xchg_ns = xc;
    task_run(k_t4);
    CHECK(g_tr_misses == 0, "4a (switch %u ns): %u misses", xc, g_tr_misses);
    /* the polls against the body's steps at every alignment: never a miss */
    for (unsigned us = 950; us <= 1050; us += 7) {
        char src[700], hp[16];
        snprintf(hp, sizeof(hp), "%u * us", us);
        const char *p = strstr(k_t4, "1 * ms"), *q = strstr(p + 1, "1 * ms");
        snprintf(src, sizeof(src), "%.*s%s%.*s%s%s", (int)(p - k_t4), k_t4, hp, (int)(q - p - 6), p + 6, hp, q + 6);
        g_arm_gap_min = UINT64_MAX; g_stat_clock = 0;
        task_run(src);
        CHECK(g_tr_misses == 0, "4a at %u us: %u misses", us, g_tr_misses);
        /* the wait's polls (a status read each) keep away from the body's arms */
        CHECK(g_arm_gap_min > 150u * (SEQ_TICKS_PER_S / 1000000u), "4a at %u us: a poll %.1f us before an arm", us, (double)g_arm_gap_min / 250.0);
    }
    for (unsigned rc_us = 0; rc_us <= 40; rc_us += 5) {   /* the monitor's read frame: 0 to 40 us */
        g_read_cost = rc_us * (SEQ_TICKS_PER_S / 1000000u);
        task_run(k_t5);
        g_read_cost = 0;
        CHECK(g_tr_misses == 0, "5a (read %u us, switch %u ns): %u misses", rc_us, xc, g_tr_misses);
    }
    /* 6: the task's loop passes meet the body's step at 2 ms as hard steps (their arms): none of them hard (as bounded
       steps they keep apart);
       require="hard" refuses, naming the other task */
    {
        seq_run_t r; seq_err_t e;
        hard_reset();
        CHECK(prep(&r, k_t6, NULL, &e) == 0, "prepare 6: %s", e.msg);
        unsigned nh = 0;
        for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].level == SEQ_LV_HARD) nh++;
        CHECK(nh == 0, "6: %u hard steps", nh);
        CHECK(r.tk && r.tk->ncp > 0, "6: the plan lists the passes that meet the body's step (%u)", r.tk ? r.tk->ncp : 0u);
        seq_run_sync(&r);
        /* a switch slower than the 9 us between the body's step and the loop's next: those run late, marked */
        unsigned bad = 0;
        for (unsigned i = 0; i < r.nsteps; i++)
            if (r.steps[i].kind == SQ_K_CALL && r.res[i].ran && r.res[i].late_us > 2 && !(r.tk && r.tk->coll[i])) bad++;
        CHECK(bad == 0 && (r.misses == 0 || seq_host_xchg_ns > 9000u), "6: %u misses, %u late without collided_with", r.misses, bad);
        seq_run_free(&r);
        CHECK(prep_json(&r, k_t6, "{\"require\":\"hard\"}", &e) == SEQ_E_LEVEL && strstr(e.msg, "another task"), "6 require: %d %s", e.code, e.msg);
        /* the body's step between the passes (the loop ends at 9 ms, the step at 10 ms): the loop stays hard */
        char src[700];
        const char *p = strstr(k_t6, "sleep(2 * ms)");
        snprintf(src, sizeof(src), "%.*ssleep(10 * ms)%s", (int)(p - k_t6), k_t6, p + 13);
        CHECK(prep(&r, src, NULL, &e) == 0, "prepare 6 late: %s", e.msg);
        nh = 0;
        for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].level == SEQ_LV_HARD) nh++;
        CHECK(nh == 3, "6 late: %u hard steps", nh);
        seq_run_free(&r);
    }
    }
    seq_host_xchg_ns = 0;
}

static int h_pin_before13(void *c, unsigned la) { (void)c; return la == 13u ? 0 : -1; }   /* LA13 an output, low, before the run */

/* Bench 181e34ef: a body's last sleep held nothing (power_on(max_duration=50 ms) then sleep(100 ms) ended at 7.8 ms, the
   timer reset at the run's end); a GPIO's max_duration reset went through the handler (123 us late); an ADC monitor
   with an LA-only capture was refused as if it were a body step. */
static void test_safety_bench(void)
{
    printf("  safety (bench 181e34ef): the body's last sleep, a bounded GPIO reset, an ADC monitor and a capture\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_hard = false;
    CHECK(prep(&r, "def f(bp):\n    try:\n        bp.gpio(3).high()\n        sleep(100 * ms)\n    finally:\n        bp.gpio(3).low()\n", NULL, &e) == 0, "prepare: %s", e.msg);
    uint64_t c0 = g_clock;
    seq_run_sync(&r);
    CHECK(g_clock - c0 >= 100u * (SEQ_TICKS_PER_S / 1000u), "the body holds its last sleep: %.1f ms", (double)(g_clock - c0) / (SEQ_TICKS_PER_S / 1000u));
    seq_run_free(&r);

    /* bench 5d (86373bc0): power_on(max_duration=50 ms), sleep(100 ms) in a try, finally reads and switches off */
    CHECK(prep(&r, "def f(bp, rail=\"5v\"):\n    try:\n        bp.power_on(rail, max_duration=50 * ms)\n        sleep(100 * ms)\n"
                   "    finally:\n        sleep(50 * ms)\n        bp.power_status()\n        bp.power_off(rail)\n", NULL, &e) == 0, "prepare 5d: %s", e.msg);
    {
        const unsigned i0 = g_i2cn;
        seq_run_sync(&r);
        const char *res5 = r.result ? r.result : "";
        CHECK(r.res[0].ran == 1 && g_i2cn > i0 && strstr(res5, "\"cat\":\"max_duration\"") && !strstr(res5, "did not end in time"),
              "5d: the power write ends in time, the timer expires: %s", res5);
    }
    seq_run_free(&r);

    seq_hooks_t h = k_pod;
    h.pin_before = h_pin_before13;
    static const char *kmd = "def f(bp):\n    bp.gpio(13).high(max_duration=2 * ms)\n    sleep(5 * ms)\n    bp.gpio(4).high()\n";
    board();
    g_clock = 0x1000; g_wn = 0; g_masked = g_unmasked = g_execs = 0; g_exec_extra = 0;
    CHECK(compile(kmd) && seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare md: %s", e.msg);
    CHECK(r.nmd == 1 && r.md[0].frame != SQ_NONE, "the GPIO reset is a bounded frame (%u)", r.md[0].frame);
    const unsigned m0 = g_masked;
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(r.md[0].expired == 1 && wire_has(CMD_GPIO_SET, 13, 0) == 1 && wire_has(CMD_GPIO_SET, 4, 1) == 0, "md: expired %u, reset %u: %s",
          r.md[0].expired, wire_has(CMD_GPIO_SET, 13, 0), res);
    CHECK(g_masked > m0 + 1u, "the reset ran masked (bounded)");
    CHECK(r.md[0].reset_at - r.md[0].expiry < 15u * (SEQ_TICKS_PER_S / 1000000u), "reset %.1f us after the expiry",
          (double)(r.md[0].reset_at - r.md[0].expiry) / (SEQ_TICKS_PER_S / 1000000u));
    CHECK(strstr(res, "\"cat\":\"max_duration\"") && strstr(res, "\"reset_ok\":true"), "md result: %s", res);
    seq_run_free(&r);
    /* ... a pin the body also makes an input: the request, best effort */
    board();
    CHECK(compile("def f(bp):\n    bp.gpio(13).high(max_duration=2 * ms)\n    sleep(1 * ms)\n    bp.gpio(13).input()\n    sleep(5 * ms)\n") &&
          seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare md 2: %s", e.msg);
    CHECK(r.nmd == 1 && r.md[0].frame == SQ_NONE, "a pin the body reconfigures: the request");
    seq_run_free(&r);

    /* an ADC monitor and the run's capture (LA only): refused at prepare, saying it is the monitor */
    CHECK(prep_cap(&r, "def f(bp):\n    sleep(25 * ms)\n    with monitor(bp.adc_read(\"ext\") < 1.5, every=500 * us):\n        sleep(5 * ms)\n",
                   "{\"la\":[3]}", &e, &h) == SEQ_E_CAPTURE && !strcmp(e.bp, "engine") && strstr(e.msg, "monitor") && strstr(e.fix, "without the run's capture"),
          "ADC monitor + capture: %d %s | %s | %s", e.code, e.bp, e.msg, e.fix);
    seq_run_free(&r);

    /* an ADC monitor is one (its every from 500 us, its cost; mon_check never matched the verb before) */
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.dac_output(\"cal1\", 1.0)\n    sleep(25 * ms)\n"
                   "    with monitor(bp.adc_read(\"cal1\") < 1.5, every=500 * us):\n        sleep(5 * ms)\n", NULL, &e) == 0, "prepare adc mon: %s", e.msg);
    {
        const unsigned c0 = g_cap_execs;
        seq_run_sync(&r);
        CHECK(r.nmon == 1 && r.mon[0].adc && r.mon[0].samples >= 8 && g_cap_execs - c0 == r.mon[0].samples,
              "adc monitor: %u samples, %u captures: %s", r.mon[0].samples, g_cap_execs - c0, r.result ? r.result : "");
    }
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.dac_output(\"cal1\", 1.0)\n    sleep(25 * ms)\n"
                   "    with monitor(bp.adc_read(\"cal1\") < 1.5, every=100 * us):\n        sleep(5 * ms)\n", NULL, &e) != 0 && strstr(e.msg, "500 us"),
          "an ADC monitor every 100 us: %s", e.msg);
    seq_run_free(&r);

    /* a DAC level's reset (bench 5e: the handler was 745 us late): bounded when no body step moves the path */
    CHECK(prep(&r, "def f(bp):\n    try:\n        bp.dac_output(\"cal1\", 2.0, max_duration=5 * ms)\n        sleep(30 * ms)\n"
                   "    finally:\n        bp.dac_output(\"off\")\n", NULL, &e) == 0, "prepare dac md: %s", e.msg);
    CHECK(r.nmd == 1 && r.md[0].frame != SQ_NONE, "the DAC reset is a bounded frame (%u)", r.md[0].frame);
    {
        const unsigned m1 = g_masked, x1 = g_execs;
        seq_run_sync(&r);
        res = r.result ? r.result : "";
        CHECK(r.md[0].expired == 1 && g_masked > m1, "dac md: expired %u, masked %u: %s", r.md[0].expired, g_masked - m1, res);
        CHECK(r.md[0].reset_at - r.md[0].expiry < 15u * (SEQ_TICKS_PER_S / 1000000u), "dac reset %.1f us after the expiry",
              (double)(r.md[0].reset_at - r.md[0].expiry) / (SEQ_TICKS_PER_S / 1000000u));
        CHECK(strstr(res, "\"output\":\"dac:cal1\"") && strstr(res, "\"reset_ok\":true"), "dac md result: %s", res);
        (void)x1;
    }
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    bp.dac_output(\"cal1\", 2.0, max_duration=5 * ms)\n    sleep(10 * ms)\n    bp.dac_output(\"5v\", 1.0)\n"
                   "    sleep(30 * ms)\n", NULL, &e) == 0, "prepare dac md 2: %s", e.msg);
    CHECK(r.nmd == 1 && r.md[0].frame == SQ_NONE, "a body that moves the DAC's path: the request (%u)", r.md[0].frame);
    seq_run_free(&r);
    g_hard = true;
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_fset_restore_pins(void)
{
    printf("  fault sets: restores put pins back as the run found them\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_hard = false;
    board();
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.gpio(13).high()\n    with fault_set(\"bad\"):\n        bp.gpio(13).low()\n"
                   "    with fault_set(\"lost\"):\n        bp.gpio(6).high()\n    try:\n        fault_on(\"bad\")\n        fault_on(\"lost\")\n"
                   "        sleep(5 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    if (getenv("PEEK")) printf("%s\n", r.result ? r.result : "");
    CHECK(la_pins_fn(6) == LA_FN_NONE, "LA6 released after the run: fn %d gpio %d level %d", (int)la_pins_fn(6), (int)la_pins_gpio(6), (int)la_pins_level(6));
    CHECK(la_pins_fn(13) == LA_FN_GPIO && la_pins_level(13) == 1, "LA13 high (setup) after the run");
    seq_run_free(&r);
}

/* 5c-1c: a fault set's when= and until= (sampled reads, as monitors) and duration=. */
static void test_fset_conditions(void)
{
    printf("  fault sets: when=, until=, duration=\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_hard = false;
    g_levels = 0; g_reads = 0;
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"hi\", when=bp.gpio(13).read() == 1, duration=2 * ms, every=100 * us):\n        bp.gpio(6).low()\n"
                   "    try:\n        sleep(10 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare when: %s | %s", e.msg, e.fix);
    CHECK(r.nmon == 1 && r.mon[0].sw_ns >= SEQ_GUARD_NS + SEQ_FS_POST_NS && r.mon[0].sw_ns < SEQ_FS_BEST_NS, "the switch's room: %u ns", r.nmon ? r.mon[0].sw_ns : 0);
    g_lv_from = g_clock + 3u * (SEQ_TICKS_PER_S / 1000u); g_lv_alt = 1u << 12; g_lv_until = UINT64_MAX;
    seq_run_sync(&r);
    g_lv_from = 0;
    const char *res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    const seq_fset_t *f = r.fsx ? &r.fsx->s[0] : NULL;
    CHECK(!r.failed && f && f->nsw == 2 && f->sw[0].on && f->sw[0].src == SEQ_FSS_WHEN && f->sw[1].src == SEQ_FSS_DURATION, "switches: %s", res);
    if (f && f->nsw == 2) CHECK(f->sw[1].t_us - f->sw[0].t_us >= 1990 && f->sw[1].t_us - f->sw[0].t_us < 2150, "on for %ld us", (long)(f->sw[1].t_us - f->sw[0].t_us));
    CHECK(r.mon[0].state == 2u && r.mon[0].samples < 45u, "when= samples until it switched: %lu", (unsigned long)r.mon[0].samples);
    CHECK(strstr(res, "\"took_us\":"), "the switch's own time in the result: %s", res);
    CHECK(strstr(res, "\"source\":\"when\"") && strstr(res, "\"source\":\"duration\"") && strstr(res, "\"duration_us\":2000") &&
          strstr(res, "\"on_fail\":\"fault_set\",\"confirm\":1,\"switch\":\"when\""), "result: %s", res);
    seq_run_free(&r);
    /* until= switches a set a step switched on; a when= that never holds leaves its set off */
    g_levels = 0; g_reads = 0;
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"a\", until=bp.gpio(13).read() == 1):\n        bp.gpio(6).low()\n"
                   "    with fault_set(\"b\", when=bp.gpio(2).read() == 1):\n        bp.gpio(7).low()\n"
                   "    try:\n        fault_on(\"a\")\n        sleep(10 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare until: %s | %s", e.msg, e.fix);
    g_lv_from = g_clock + 3u * (SEQ_TICKS_PER_S / 1000u); g_lv_alt = 1u << 12; g_lv_until = UINT64_MAX;
    seq_run_sync(&r);
    g_lv_from = 0;
    res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    CHECK(!r.failed && r.fsx && r.fsx->s[0].nsw == 2 && r.fsx->s[0].sw[1].src == SEQ_FSS_UNTIL && r.fsx->s[1].nsw == 0, "until: %s", res);
    seq_run_free(&r);
    /* bench #356 7-9: the body reads the set's pin; the set's GPIO action stays bounded (a read leaves the pin as it is) */
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.gpio(13).low()\n        bp.gpio(6).high()\n"
                   "    with fault_set(\"hi\", when=bp.gpio(13).read() == 1, every=100 * us):\n        bp.gpio(6).low()\n"
                   "    try:\n        a = bp.gpio(6).read()\n        sleep(1 * ms)\n    finally:\n        b = bp.gpio(6).read()\n", NULL, &e) == 0, "prepare read: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++)
        if (r.steps[i].sec == SQ_SEC_FSET && r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "set step %u level %u", i, r.steps[i].level);
    CHECK(r.nmon == 1 && r.mon[0].sw_ns < 50000u, "the switch's room %u ns", r.nmon ? r.mon[0].sw_ns : 0);
    seq_run_free(&r);
    /* a best-effort body step of 300 us next to a 100 us monitor: the planned step is no monitor gap */
    g_levels = 0; g_reads = 0;
    CHECK(prep(&r, "def f(bp):\n    try:\n        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail=\"fault\")\n        sleep(1 * ms)\n"
                   "        bp.ping()\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare gap: %s", e.msg);
    g_exec_cost = 75000u;
    seq_run_sync(&r);
    g_exec_cost = 2500u;
    res = r.result ? r.result : "";
    CHECK(!r.failed && r.mon[0].gaps == 0 && !strstr(res, "monitor_gap"), "no gap for the planned step: %s", res);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* 5c-1c: a fault set switched by an edge (gateware v71): the gateware replays its FPGA actions on the edge. */
static void test_fset_edges(void)
{
    printf("  fault sets: when= and until= on an edge\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    board();
    const char *src = "def f(bp):\n    with fault_set(\"hi\", when=rising(\"LA13\"), duration=1 * ms):\n        bp.gpio(6).low()\n"
                      "    try:\n        sleep(10 * ms)\n    finally:\n        pass\n";
    g_edge_delay = 5u * (SEQ_TICKS_PER_S / 1000u);
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    CHECK(r.fs_edge == 0 && r.fsx && r.fsx->ecfg[0] == (0x40u | 0x10u | 12u) && r.fsx->elen[0] == 4u && r.fsx->ecov[0] == 1u,
          "the set's arm image: edge %d cfg %02x len %u cov %u", r.fs_edge, r.fsx ? r.fsx->ecfg[0] : 0, r.fsx ? r.fsx->elen[0] : 0, r.fsx ? r.fsx->ecov[0] : 0);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    const seq_fset_t *f = r.fsx ? &r.fsx->s[0] : NULL;
    CHECK(!r.failed && g_edge_replays == 1u, "one replay on the edge: %u, %s", g_edge_replays, res);
    CHECK(f && f->nsw == 2 && f->sw[0].src == SEQ_FSS_WHEN && (f->sw[0].edge & SEQ_FSE_EDGE) && f->sw[1].src == SEQ_FSS_DURATION, "switches: %s", res);
    if (f && f->nsw == 2) {
        const double te = (double)(int64_t)(g_edge_replay_at - r.t0b) * 1e6 / SEQ_TICKS_PER_S;
        const double ton = f->sw[0].t_us + f->sw[0].t_ns / 1000.0;
        CHECK(ton > te - 0.2 && ton < te + 0.3, "the switch at the edge's time: %.3f us, the edge %.3f us", ton, te);
        const double toff = f->sw[1].t_us + f->sw[1].t_ns / 1000.0;
        CHECK(toff - ton > 999.9 && toff - ton < 1000.1 && (f->sw[1].edge & SEQ_FSE_TIMED), "off by the strobe 1 ms later: %.3f us, flags %u",
              toff - ton, f->sw[1].edge);
        const double tr = (double)(int64_t)(g_edge_replay_at - r.t0b) * 1e6 / SEQ_TICKS_PER_S;
        CHECK(g_applies >= 1u, "the off image replayed by a strobe (%u applies, the last at %.3f us)", g_applies, tr);
    }
    CHECK(strstr(res, "\"source\":\"when\"") && strstr(res, "\"edge\":true,\"level\":\"hard\"") &&
          strstr(res, "\"source\":\"duration\""), "result: %s", res);
    CHECK(r.fsx && r.fsx->elen[1] == 4u && r.fsx->ecov[1] == 1u && r.fsx->ecfg[1] == 0u, "the duration's off image: len %u cov %u",
          r.fsx ? r.fsx->elen[1] : 0, r.fsx ? r.fsx->ecov[1] : 0);
    CHECK(g_ecfg == 0 && !g_is_armed, "the latch off and nothing armed after the run (cfg %02x)", g_ecfg);
    CHECK(la_pins_fn(6) == LA_FN_NONE, "LA6 released again: fn %d", (int)la_pins_fn(6));
    seq_run_free(&r);

    const char *two = "def f(bp):\n    with fault_set(\"hi\", when=rising(13), duration=1 * ms):\n"
                      "        bp.gpio(6).low()\n        bp.gpio(7).low()\n"
                      "    try:\n        sleep(10 * ms)\n    finally:\n        pass\n";
    hard_reset(); board();
    CHECK(prep(&r, two, NULL, &e) == 0, "sync failure setup: %s", e.msg);
    g_ecfg = 0x5c;
    g_is_armed = g_disarm_fail_once = true;  /* the initial disarm fails during sync */
    seq_run_sync(&r);
    CHECK(r.failed && !g_ecfg && !g_is_armed && !r.fsx->armed && !g_edge_replays, "clear stale latch and list on failed sync");
    seq_run_free(&r);

    for (unsigned trial = 0; trial < 5; trial++) {
        hard_reset(); board();
        g_hcount = 14;   /* timed off rolls the count to zero */
        g_edge_delay = SEQ_TICKS_PER_S / 200u;
        if (trial == 1) { g_drop_edge = 1; g_stale_edge = 1; g_drop_restore = 1; }
        if (trial == 2) g_drop_edge = 3;
        if (trial == 3) g_stale_edge = 3;
        if (trial == 4) g_drop_restore = 3;
        CHECK(prep(&r, two, NULL, &e) == 0, "two GPIOs: %s", e.msg);
        seq_run_sync(&r);
        f = &r.fsx->s[0];
        CHECK(g_ecfg == 0 && !g_is_armed, "cleanup after trial %u", trial);
        if (trial < 2) {
            CHECK(!r.failed && f->nsw == 2 && (f->sw[1].edge & SEQ_FSE_TIMED), "two outputs: %s", r.result);
            CHECK(g_edge_replays == 1 && g_applies == 1 && !g_hcount && !g_early_status,
                  "exactly once, no status overlap: %u early", g_early_status);
            CHECK(!g_drop_edge && !g_drop_restore && !g_stale_edge, "missing status retry");
        } else if (trial == 4) {
            CHECK(r.failed && r.fault_id == SEQ_FM_FPGA && g_applies == 1 && !g_drop_restore,
                  "three lost restore replies must fault even at count zero: %s", r.result);
        } else {
            CHECK(r.failed && r.fault_id == SEQ_FM_FPGA && !g_applies, "no success on missing/stale edge: %s", r.result);
        }
        seq_run_free(&r);
    }

    /* a fault_off before duration='s end: the armed off image is dropped, the step's switch runs the restores */
    hard_reset(); board();
    g_edge_delay = 5u * (SEQ_TICKS_PER_S / 1000u);
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"hi\", when=rising(\"LA13\"), duration=1 * ms):\n        bp.gpio(6).low()\n"
                   "    try:\n        sleep(5500 * us)\n        fault_off(\"hi\")\n        sleep(4 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare off: %s", e.msg);
    const unsigned ap0 = g_applies;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    f = r.fsx ? &r.fsx->s[0] : NULL;
    CHECK(!r.failed && f && f->nsw == 2 && f->sw[1].src == SEQ_FSS_STEP && !(f->sw[1].edge & SEQ_FSE_TIMED) && g_applies == ap0 && !g_is_armed,
          "fault_off first: %s", res);
    seq_run_free(&r);

    /* the edge never comes: the set stays off, the latch off at the end */
    hard_reset(); board();
    g_edge_delay = 0;
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(!r.failed && r.fsx && r.fsx->s[0].nsw == 0 && g_ecfg == 0 && g_edge_replays == 0, "no edge: no switch");
    seq_run_free(&r);

    /* until= on an edge: a step switches it on, the edge off (the restores replayed) */
    hard_reset(); board();
    g_edge_delay = 3u * (SEQ_TICKS_PER_S / 1000u);
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"x\", until=falling(13)):\n        bp.gpio(6).high()\n"
                   "    try:\n        fault_on(\"x\")\n        sleep(10 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare until: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    f = r.fsx ? &r.fsx->s[0] : NULL;
    CHECK(!r.failed && f && f->nsw == 2 && f->sw[1].src == SEQ_FSS_UNTIL && (f->sw[1].edge & SEQ_FSE_EDGE) && g_edge_replays == 1u, "until: %s", res);
    CHECK(la_pins_fn(6) == LA_FN_NONE, "LA6 released by the replayed restore: fn %d", (int)la_pins_fn(6));
    seq_run_free(&r);

    /* refusals: gateware older than v71, require="hard", an edge wait, start_on */
    hard_reset(); board();
    g_no_v71 = true;
    CHECK(prep(&r, src, NULL, &e) == SEQ_E_FSET && !strcmp(e.bp, "gateware"), "v70: %d %s %s", e.code, e.bp, e.msg);
    g_no_v71 = false;
    seq_opts_t o = opts(NULL, NULL, SEQ_REQ_HARD, false);
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"hi\", when=rising(13)):\n        bp.gpio(6).low()\n    try:\n        sleep(1 * ms)\n"
                   "        bp.gpio(7).high()\n    finally:\n        pass\n", &o, &e) == SEQ_E_SCHEDULE && !strcmp(e.bp, "latch_in_use"),
          "require hard: %d %s %s", e.code, e.bp, e.msg);
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"hi\", when=rising(13)):\n        bp.gpio(6).low()\n    try:\n"
                   "        bp.wait_for(rising(5), timeout=5 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_WAIT && !strcmp(e.bp, "latch_in_use"),
          "edge wait: %d %s %s", e.code, e.bp, e.msg);
    /* the body's bounded steps stay (the hard pass skipped): a gpio step is bounded, not hard */
    CHECK(prep(&r, "def f(bp):\n    with fault_set(\"hi\", when=rising(13)):\n        bp.gpio(6).low()\n    try:\n        sleep(1 * ms)\n"
                   "        bp.gpio(7).high()\n    finally:\n        pass\n", NULL, &e) == 0, "bounded body: %s", e.msg);
    for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].sec == SQ_SEC_BODY && r.steps[i].kind == SQ_K_CALL) CHECK(r.steps[i].level == SEQ_LV_BOUNDED, "step %u level %u", i, r.steps[i].level);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_safety(void)
{
    printf("  safety: monitors, safe_state, max_misses\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_hard = false;
    static const char *k =
        "def f(bp):\n"
        "    with safe_state():\n"
        "        bp.gpio(6).high()\n"
        "    try:\n"
        "        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail=\"%s\", confirm=%d, name=\"estop\")\n"
        "        bp.gpio(3).high()\n"
        "        sleep(5 * ms)\n"
        "        bp.gpio(3).low()\n"
        "    finally:\n"
        "        bp.gpio(4).low()\n";
    char src[600];

    /* no violation: about 50 samples on the grid, the body on time, nothing tripped */
    snprintf(src, sizeof(src), k, "safe_state", 1);
    g_levels = 0; g_lv_from = 0; g_reads = 0;
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    CHECK(r.nmon == 1 && r.steps[r.safe0].level == SEQ_LV_BOUNDED, "nmon %u, the safe step level %u", r.nmon, r.steps[r.safe0].level);
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    CHECK(!r.failed && r.mon[0].samples >= 45 && r.mon[0].samples <= 52, "samples %lu: %s", (unsigned long)r.mon[0].samples, res);
    CHECK(r.mon[0].max_gap < 2u * r.mon[0].every, "max gap %lu ticks", (unsigned long)r.mon[0].max_gap);
    seq_run_free(&r);
    /* bench item 9: samples with no room to sleep between them; the yield (every 20 ms) answers the pings and sleeps
       to the next sample instead of giving a tick away (a 1 to 2.4 ms gap), other work waiting (pass 1) or not */
    {
        seq_hooks_t h = k_pod;
        h.serve = h_serve;
        static const char *k9 = "def f(bp):\n    monitor(bp.gpio(13).read() == 0, every=100 * us)\n    for i in range(10):\n"
                                "        bp.gpio(6).high()\n        sleep(5 * ms)\n        bp.gpio(6).low()\n        sleep(5 * ms)\n";
        /* the answer's cost is learned where a serve costs no sample its cadence (a sleep of a run without monitors) */
        {
            g_serve_rc = 1; g_serve_cost = 10u * (SEQ_TICKS_PER_S / 1000000u); g_serves = 0;
            board();
            CHECK(compile("def f(bp):\n    bp.gpio(6).high()\n    sleep(5 * ms)\n    bp.gpio(6).low()\n") &&
                  seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare learn: %s", e.msg);
            seq_run_sync(&r);
            CHECK(g_serves >= 1u && r.y_serve_max >= g_serve_cost && r.y_serve_max < g_serve_cost + 100u, "learn: %u serves, %u ticks", g_serves, (unsigned)r.y_serve_max);
            seq_run_free(&r);
        }
        for (int pass = 0; pass < 5; pass++) {
            g_serves = 0; g_serve_rc = pass == 1 ? 2 : 1;
            /* pass 2: a serve takes 25 us, it fits between samples; pass 3: 90 us, tried once (the estimate was 25 us),
               then never; pass 4: the estimate is 90 us, an answer is never tried (the pings wait for the run's end) */
            g_serve_cost = pass == 2 ? 25u * (SEQ_TICKS_PER_S / 1000000u) : pass == 3 ? 90u * (SEQ_TICKS_PER_S / 1000000u) : 0;
            const uint64_t lat = g_wake_lat;
            g_wake_lat = 5u * (SEQ_TICKS_PER_S / 1000000u);
            board();
            g_clock = 0x1000; g_wn = 0;
            CHECK(compile(k9) && seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare k9: %s", e.msg);
            g_read_cost = 30u * (SEQ_TICKS_PER_S / 1000000u);   /* no 80 us left between two samples */
            const uint64_t it = g_idle_ticks;
            g_idle_ticks = SEQ_TICKS_PER_S / 1000u;   /* the tick the yield gives away */
            seq_run_sync(&r);
            g_idle_ticks = it;
            g_read_cost = 0;
            g_wake_lat = lat;
            res = r.result ? r.result : "";
            g_serve_cost = 0;
            /* bench 9 (f7337f34): pings served only at the 20 ms yields (17 in 2 s); now between samples, at most one a ms */
            if (pass == 0 || pass == 2)
                CHECK(strstr(res, "\"yield\":{\"tick\":0,\"mon_sleep\":") && r.y_mon == r.yields && r.y_served >= 60u && r.y_served <= 110u,
                      "k9 %d yield counters: %s", pass, strstr(res, "\"yield\"") ? strstr(res, "\"yield\"") : res);
            else if (pass == 1)
                CHECK(r.y_tick == 0 && r.y_mon == r.yields && r.y_busy >= r.yields, "k9 busy: tick %u mon_sleep %u busy %u",
                      (unsigned)r.y_tick, (unsigned)r.y_mon, (unsigned)r.y_busy);
            else if (pass == 3) CHECK(g_serves <= 1u, "k9 3: a 90 us serve tried %u times", g_serves);
            else CHECK(g_serves == 0u && r.y_served == 0u, "k9 4: tried %u times with a 90 us estimate", g_serves);
            /* other work waiting too (bench 9 after d434e818: 6 tick yields, 2 ms gaps): never a tick with monitors */
            CHECK(r.yields >= 3 && (pass >= 3 || g_serves >= r.yields) && r.mon[0].max_gap <= 2u * r.mon[0].every + (pass == 3 ? 23000u : 0u),
                  "k9 %d: yields %u serves %u max gap %.1f us", pass, (unsigned)r.yields, g_serves, (double)r.mon[0].max_gap / 250.0);
            seq_run_free(&r);
        }
    }
    snprintf(src, sizeof(src), k, "safe_state", 1);
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare again: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(strstr(res, "\"monitors\":[{\"m\":0,\"name\":\"estop\"") && strstr(res, "\"tripped\":false") && strstr(res, "\"safe_state\":null"), "result: %s", res);
    CHECK(wire_has(CMD_GPIO_SET, 6, 1) == 0 && wire_has(CMD_GPIO_SET, 3, 0) == 1, "safe ran without a trip");
    seq_run_free(&r);

    /* LA13 goes high 2 ms into the body: the trip, safe_state bounded (LA6 high), the body's low never runs, finally */
    g_lv_from = 0x1000 + 2 * (SEQ_TICKS_PER_S / 1000u); g_lv_until = UINT64_MAX; g_lv_alt = 1u << 12;
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.failed && r.mon[0].tripped && wire_has(CMD_GPIO_SET, 6, 1) == 1 && wire_has(CMD_GPIO_SET, 3, 0) == 0 && wire_has(CMD_GPIO_SET, 4, 0) == 1,
          "trip: tripped %d safe %u body low %u finally %u", r.mon[0].tripped, wire_has(CMD_GPIO_SET, 6, 1), wire_has(CMD_GPIO_SET, 3, 0), wire_has(CMD_GPIO_SET, 4, 0));
    CHECK(strstr(res, "\"cat\":\"monitor\"") && strstr(res, "\"safe_state\":{\"reason\":\"monitor\",\"monitor\":0"), "trip result: %s", res);
    const char *rx = strstr(res, "\"reaction_us\":");
    CHECK(rx && strtod(rx + 14, NULL) >= 0.0 && strtod(rx + 14, NULL) < 100.0, "reaction: %s", rx ? rx : "(none)");
    CHECK(r.mon[0].first_viol >= 2000 * (int64_t)(SEQ_TICKS_PER_S / 1000000u) - 2000 && r.mon[0].first_viol < 2200 * (int64_t)(SEQ_TICKS_PER_S / 1000000u),
          "first violation at %lld ticks", (long long)r.mon[0].first_viol);
    seq_run_free(&r);

    /* on_fail fault: the body goes on, the run fails */
    snprintf(src, sizeof(src), k, "fault", 1);
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.failed || r.mon_fault, "fault: failed");
    CHECK(!strcmp(seq_run_status(&r), "failed") && wire_has(CMD_GPIO_SET, 3, 0) == 1 && wire_has(CMD_GPIO_SET, 6, 1) == 0, "fault: the body went on: %s", r.result);
    CHECK(r.result && strstr(r.result, "\"tripped\":true") && strstr(r.result, "\"cat\":\"monitor\""), "fault result: %s", r.result);
    CHECK(r.result && strstr(r.result, "\"read_ns\":[") && r.mon[0].rd_max[2] > 0, "the sample's parts (read_ns): %s", r.result);
    seq_run_free(&r);

    /* on_fail abort: the body stops, no safe_state, finally runs */
    snprintf(src, sizeof(src), k, "abort", 1);
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(wire_has(CMD_GPIO_SET, 3, 0) == 0 && wire_has(CMD_GPIO_SET, 6, 1) == 0 && wire_has(CMD_GPIO_SET, 4, 0) == 1, "abort: body stopped, finally ran");
    seq_run_free(&r);

    /* confirm=3: a 150 us glitch (at most two samples) does not trip */
    snprintf(src, sizeof(src), k, "safe_state", 3);
    g_lv_until = g_lv_from + 150 * (SEQ_TICKS_PER_S / 1000000u);
    CHECK(prep(&r, src, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(!r.mon[0].tripped && r.mon[0].violations >= 1 && r.mon[0].violations <= 2 && wire_has(CMD_GPIO_SET, 3, 0) == 1,
          "confirm: tripped %d violations %lu", r.mon[0].tripped, (unsigned long)r.mon[0].violations);
    seq_run_free(&r);
    g_lv_from = 0; g_lv_until = UINT64_MAX;

    /* BP0115: every below the read's minimum; the load */
    CHECK(prep(&r, "def f(bp):\n    monitor(bp.gpio(13).read() == 0, every=10 * us)\n    sleep(1 * ms)\n", NULL, &e) == SEQ_E_MONITOR && !strcmp(e.bp, "period"),
          "period: %d %s", e.code, e.bp);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    monitor(bp.gpio(13).read() == 0, every=50 * us)\n    monitor(bp.gpio(12).read() == 0, every=50 * us)\n    sleep(1 * ms)\n",
               NULL, &e) == SEQ_E_MONITOR && !strcmp(e.bp, "load"), "load: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);

    /* max_misses: every bounded step 100 us late; the second miss stops the body (max_misses=1) */
    static const char *km = "def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    bp.gpio(3).high()\n"
                             "    sleep(1 * ms)\n    bp.gpio(4).high()\n";
    g_exec_extra = 0;
    CHECK(prep_json(&r, km, "{\"max_misses\":1}", &e) == 0, "prepare: %s", e.msg);
    g_exec_extra = 1500u * (SEQ_TICKS_PER_S / 1000000u);
    seq_run_sync(&r);
    g_exec_extra = 0;
    CHECK(r.misses == 2 && r.miss_step == 4 && wire_has(CMD_GPIO_SET, 4, 1) == 0, "max_misses: %lu misses at %d", (unsigned long)r.misses, r.miss_step);
    CHECK(r.result && strstr(r.result, "\"max_misses_exceeded\":true"), "max_misses result: %s", r.result);
    seq_run_free(&r);
    /* ... the same with the steps in miss_ignore: the body runs to its end */
    CHECK(prep_json(&r, km, "{\"max_misses\":1,\"miss_ignore\":[0,2,4]}", &e) == 0, "prepare: %s", e.msg);
    g_exec_extra = 1500u * (SEQ_TICKS_PER_S / 1000000u);
    seq_run_sync(&r);
    g_exec_extra = 0;
    CHECK(r.miss_step < 0 && wire_has(CMD_GPIO_SET, 4, 1) == 1, "miss_ignore: stopped at %d", r.miss_step);
    seq_run_free(&r);

    /* the safe step is best effort when the body may change what its frame depends on: a pin not yet an output when
       the body starts, a pin the body makes an input */
    CHECK(prep(&r, "def f(bp):\n    with safe_state():\n        bp.gpio(3).low()\n    bp.gpio(3).high()\n    sleep(1 * ms)\n", NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(r.steps[r.safe0].level == SEQ_LV_BEST_EFFORT, "safe on a body pin: level %u", r.steps[r.safe0].level);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.gpio(3).low()\n    with safe_state():\n        bp.gpio(3).low()\n    bp.gpio(3).high()\n    sleep(1 * ms)\n"
               "    bp.gpio(3).input()\n", NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(r.steps[r.safe0].level == SEQ_LV_BEST_EFFORT, "safe on a pin the body makes an input: level %u", r.steps[r.safe0].level);
    seq_run_free(&r);
    /* ... and bounded on an output (set in setup) the body only writes levels to */
    CHECK(prep(&r, "def f(bp):\n    with setup():\n        bp.gpio(6).low()\n    with safe_state():\n        bp.gpio(6).high()\n    bp.gpio(6).low()\n    sleep(1 * ms)\n"
               "    bp.gpio(6).high()\n", NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(r.steps[r.safe0].level == SEQ_LV_BOUNDED, "safe on an output the body writes: level %u", r.steps[r.safe0].level);
    seq_run_free(&r);
    g_hard = true;
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* review 7: an async run (the worker's loop, its I2C polls and a 1 ms tick, between two pumps: 2.4 ms here) keeps the
   sync timing: hard steps applied, a max_duration reset within 15 us of its expiry */
static void run_async(seq_run_t *r, uint64_t loop)
{
    r->bg = true;
    for (unsigned n = 0; n < 100000u; n++) {
        const int rc = seq_pump(r);
        if (rc == SEQ_PUMP_DONE) return;
        g_clock += loop;
    }
}
/* Bench 7p/9p (2c262570): a bounded or hard step at t0 next to a monitor was late every run (the scopes' start and the
   first sample's check ran cold right before it). t0's lead holds SEQ_MON_START_NS for them, and the samples' cost is
   the bench's. */
static void test_mon_lead(void)
{
    printf("  monitors: t0's lead, the samples' cost\n");
    seq_run_t r; seq_err_t e;
    uint32_t lead[2];
    for (int m = 0; m < 2; m++) {
        hard_reset();
        g_hard = false;
        char src[400];
        snprintf(src, sizeof(src), "def f(bp):\n    try:\n%s        bp.gpio(6).high()\n        sleep(5 * ms)\n    finally:\n        pass\n",
                 m ? "        monitor(bp.gpio(13).read() <= 1, every=100 * us)\n" : "");
        memset(&e, 0, sizeof(e));
        int rc = prep(&r, src, NULL, &e);
        CHECK(rc == 0, "mon_lead %d: prep %d %s", m, rc, e.msg);
        if (rc) return;
        lead[m] = r.lead[1];
        if (m) CHECK(r.nmon == 1 && r.mon[0].cost_ns == SEQ_MON_GPIO_NS && SEQ_MON_GPIO_NS >= 16000u, "mon cost %lu", (unsigned long)r.mon[0].cost_ns);
        seq_run_free(&r);
    }
    CHECK((uint64_t)lead[1] >= (uint64_t)lead[0] + (uint64_t)SEQ_MON_START_NS * SEQ_TICKS_PER_S / 1000000000ull,
          "a monitor adds to t0's lead: %lu vs %lu ticks", (unsigned long)lead[1], (unsigned long)lead[0]);
    CHECK(SEQ_MON_ADC_NS >= 132000u, "an ADC sample's cost covers the bench's 132 us");
}

static void test_async_timing(void)
{
    printf("  async: hard steps and max_duration with a slow worker loop\n");
    const uint64_t loop = 24u * (SEQ_TICKS_PER_S / 10000u);   /* 2.4 ms */
    seq_run_t r; seq_err_t e;
    hard_reset();
    seq_hard_k_cache = 0.096 * (1 + 39e-6);
    CHECK(prep(&r, "def f(bp):\n    bp.gpio(3).high()\n    sleep(10 * ms)\n    bp.gpio(3).low()\n    sleep(10 * ms)\n    bp.gpio(3).high()\n    sleep(10 * ms)\n    bp.gpio(3).low()\n",
               NULL, &e) == 0 && r.nhard == 4, "prepare async hard: %s", e.msg);
    run_async(&r, loop);
    const char *res = r.result ? r.result : "";
    CHECK(g_applies == 4 && !strstr(res, "guarantee_broken") && !strstr(res, "ran_bounded"), "async hard: %u applies %s", g_applies, res);
    seq_run_free(&r);

    seq_hooks_t h = k_pod;
    h.pin_before = h_pin_before13;
    board();
    g_clock = 0x1000; g_wn = 0; g_exec_extra = 0;
    CHECK(compile("def f(bp):\n    bp.gpio(13).high(max_duration=7 * ms)\n    sleep(20 * ms)\n    bp.gpio(4).high()\n") &&
          seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare async md: %s", e.msg);
    run_async(&r, loop);
    CHECK(r.md[0].expired == 1 && r.md[0].reset_at - r.md[0].expiry < 15u * (SEQ_TICKS_PER_S / 1000000u), "async md: reset %.1f us after the expiry",
          (double)(r.md[0].reset_at - r.md[0].expiry) / (SEQ_TICKS_PER_S / 1000000u));
    seq_run_free(&r);
}

/* 5c-2a: stimulus() on an emulated sensor's param, stepped by the sensor tick */
static void test_stimulus(void)
{
    printf("  stimulus: the sensor tick, segments, stop, refusals\n");
    seq_run_t r; seq_err_t e;
    hard_reset();
    g_hard = false;
    /* no stimulus: no tick */
    CHECK(prep(&r, "def f(bp):\n    try:\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "plain: %s", e.msg);
    CHECK(r.ntick == 0 && !r.stx, "no tick without a stimulus");
    seq_run_free(&r);
    /* a ramp 20 -> 30 over 100 ms in a 200 ms body: it ends at 30 and holds */
    g_ticks_n = g_tick_vals = 0;
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"t1.temp\", hold(20, 10 * ms), ramp(20, 30, 90 * ms), name=\"warm\")\n"
                   "        sleep(200 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare ramp: %s | %s", e.msg, e.fix);
    CHECK(r.ntick == 1 && r.stx && r.stx->n == 1 && r.mon[r.nmon].on_fail == SEQ_MON_TICK, "the tick entry");
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    const seq_stim_t *s = r.stx ? &r.stx->s[0] : NULL;
    CHECK(!r.failed && s && s->state == SEQ_STS_END && s->ticks >= 9 && s->ticks <= 12, "ramp ran: ticks %lu state %u: %s",
          s ? (unsigned long)s->ticks : 0ul, s ? s->state : 0u, res);
    CHECK(g_tick_last[2] == 30.0 && g_ticks_n >= 18 && g_ticks_n <= 22, "tick values: last %g, %u ticks", g_tick_last[2], g_ticks_n);
    CHECK(strstr(res, "\"stimuli\":[{\"target\":\"t1.temp\",\"name\":\"warm\"") && strstr(res, "\"stopped\":\"end\"") &&
          strstr(res, "\"last\":30") && strstr(res, "\"sensor_tick\":{\"tick_hz\":100"), "result: %s", res);
    seq_run_free(&r);
    /* a repeating sine, then a second stimulus on the same target restarts it; stimulus_stop on hum */
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"t1.temp\", sine(25, 2, 20 * ms, 0, 20 * ms), repeat=True)\n"
                   "        stimulus(\"t1.hum\", hold(40, 1 * ms))\n        sleep(50 * ms)\n"
                   "        stimulus(\"t1.temp\", step(10))\n        stimulus_stop(\"t1.hum\")\n        sleep(50 * ms)\n"
                   "    finally:\n        stimulus_stop(\"t1.temp\")\n", NULL, &e) == 0, "prepare sine: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    CHECK(!r.failed && r.stx && r.stx->n == 3 && r.stx->s[0].state == SEQ_STS_STOP && r.stx->s[0].stop_step == 2u &&
          r.stx->s[2].tgt == r.stx->s[0].tgt, "restart: %s", res);
    CHECK(g_tick_last[2] == 10.0 && g_tick_last[3] == 40.0 && strstr(res, "\"stopped\":\"restart\""), "values after the restart: %g %g", g_tick_last[2], g_tick_last[3]);
    seq_run_free(&r);
    /* refusals: BP0117 reasons */
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"t9.temp\", step(1))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "target") && strstr(e.msg, "t9"), "no instance: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"t1.nope\", step(1))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "target") && strstr(e.msg, "nope"), "no param: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"ld.temp\", step(1))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "stim_loaded"), "loaded: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"t1.temp\", sine(1, 1, 0 * ms, 0, 10 * ms))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "segments"), "period 0: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    /* a loaded stimulus started by the sequence gets the tick too (the manager's update runs on it) */
    CHECK(prep(&r, "def f(bp):\n    try:\n        bp.sensor.stimulus_start()\n        sleep(30 * ms)\n    finally:\n        bp.sensor.stimulus_stop()\n", NULL, &e) == 0,
          "prepare loaded: %s", e.msg);
    CHECK(r.ntick == 1 && r.stx && r.stx->n == 0, "a tick for sensor_stimulus_start");
    g_ticks_n = 0;
    seq_run_sync(&r);
    CHECK(!r.failed && g_ticks_n >= 2, "ticks %u", g_ticks_n);
    seq_run_free(&r);
    /* the tick's cost is what the pod measures (x 1.25 + 50 us), and its period the shortest of 10/20/25/50/100 ms
       that keeps it at 25 %: a BME280's 3 ms update ticks at 50 Hz, with no monitor or with a slow one; against a
       100 us monitor it is refused (BP0115 period), never a gap fault */
    const char *k_plain = "def f(bp):\n    try:\n        stimulus(\"t1.temp\", ramp(20, 30, 100 * ms))\n        sleep(120 * ms)\n"
                          "    finally:\n        pass\n";
    g_tick_cost_us = 3000u;
    g_tick_cost = 750000u;   /* the tick runs 3 ms */
    g_ticks_n = 0;
    CHECK(prep(&r, k_plain, NULL, &e) == 0 && r.stx && r.stx->tick_hz == 50 && r.stx->tick_plan_ns == 3800000u, "BME280-like, no monitor: %s | hz %u",
          e.msg, r.stx ? r.stx->tick_hz : 0u);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(!r.failed && strstr(res, "\"tick_hz\":50") && strstr(res, "\"planned_us\":3800") && g_ticks_n >= 6 && g_ticks_n <= 8,
          "50 Hz ticks: %u: %s", g_ticks_n, res);
    seq_run_free(&r);
    g_tick_cost = 12500u;
    g_tick_cost_us = 0u;
    CHECK(prep(&r, k_plain, NULL, &e) == 0 && r.stx && r.stx->tick_hz == 100, "cheap: 100 Hz (%u)", r.stx ? r.stx->tick_hz : 0u);
    seq_run_free(&r);
    g_tick_cost_us = 9000u;   /* 11.3 ms: 20 Hz */
    CHECK(prep(&r, k_plain, NULL, &e) == 0 && r.stx && r.stx->tick_hz == 20, "9 ms: %u Hz", r.stx ? r.stx->tick_hz : 0u);
    seq_run_free(&r);
    g_tick_cost_us = 30000u;   /* 37.6 ms: over 25 % even at 10 Hz */
    CHECK(prep(&r, k_plain, NULL, &e) == SEQ_E_MONITOR && !strcmp(e.bp, "load") && strstr(e.msg, "even every 100 ms"), "too slow: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    const char *k_mon = "def f(bp):\n    try:\n        with monitor(lambda: bp.gpio(5).read() == 0, every=%s):\n"
                        "            stimulus(\"t1.temp\", ramp(20, 30, 100 * ms))\n            sleep(120 * ms)\n    finally:\n        pass\n";
    char src[512];
    g_tick_cost_us = 3000u;
    snprintf(src, sizeof(src), k_mon, "100 * us");
    CHECK(prep(&r, src, NULL, &e) == SEQ_E_MONITOR && !strcmp(e.bp, "period") && strstr(e.msg, "sensor tick takes about 3.8 ms"),
          "tick longer than a monitor's every: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    g_tick_cost = 250000u;   /* the tick runs 1 ms */
    g_tick_cost_us = 700u;   /* planned 925 us */
    snprintf(src, sizeof(src), k_mon, "1200 * us");
    CHECK(prep(&r, src, NULL, &e) == 0 && r.stx && r.stx->tick_plan_ns == 925000u && r.stx->tick_hz == 100, "1.2 ms monitor: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    CHECK(!r.failed && r.mon[0].gaps == 0 && !strstr(res, "monitor_gap") && strstr(res, "\"planned_us\":925") && r.mon[r.nmon].slipped == 0,
          "the tick's time is planned: gaps %lu slipped %lu: %s", (unsigned long)r.mon[0].gaps, (unsigned long)r.mon[r.nmon].slipped, res);
    seq_run_free(&r);
    g_tick_cost = 750000u;   /* a tick of 3 ms against the plan's 0.9 ms: the overrun is not hidden */
    CHECK(prep(&r, src, NULL, &e) == 0, "overrun: %s", e.msg);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(r.mon[0].gaps > 0 && strstr(res, "monitor_gap") && strstr(res, "\"max_us\":3000"), "overrun shows: gaps %lu: %s", (unsigned long)r.mon[0].gaps, res);
    seq_run_free(&r);
    g_tick_cost = 12500u;
    g_tick_cost_us = 40u;
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* the wire after `from`: the first frame starting with op (its offset, -1 none) */
static int wire_find(unsigned from, uint8_t op, uint8_t b1)
{
    for (unsigned o = from; o < g_wn; o += 1u + g_wire[o])
        if (g_wire[o + 1] == op && (b1 == 0xFF || g_wire[o + 2] == b1)) return (int)o;
    return -1;
}

static void dac_bench(analog_path_t p)
{
    board();
    dac_quad_set_present(true);
    g_path = p; g_qch = dac_quad_path_channel(p); g_hold_ready = 0;
    g_dplan_rc = g_dload_rc = 0; g_dloads = 0; g_dload_n = 0; g_stream_ch = -9; g_note_ch = -9;
}

static void test_dac_stimulus(void)
{
    printf("  stimulus on a DAC output: waveform memory, start frame, end and stop levels, refusals\n");
    seq_run_t r; seq_err_t e;
    const analog_path_t path0 = g_path;
    const int qch0 = g_qch, hr0 = g_hold_ready;
    hard_reset();
    g_hard = false;
    const int c1 = dac_quad_path_channel(ANALOG_PATH_CAL1);
    /* a 1 ms ramp 0 -> 1 V on cal1: the fastest rate that holds it, 2 % pad of the last sample, the end holds 1 V */
    dac_bench(ANALOG_PATH_CAL1);
    CHECK(prep(&r, "def f(bp):\n    try:\n        sleep(1 * ms)\n        stimulus(\"cal1\", ramp(0, 1, 1 * ms), name=\"ramp\")\n        sleep(5 * ms)\n"
                   "    finally:\n        pass\n", NULL, &e) == 0, "prepare ramp: %s | %s", e.msg, e.fix);
    const seq_stim_t *s = r.stx ? &r.stx->s[0] : NULL;
    CHECK(s && s->dac == c1 + 1 && r.ntick == 0 && r.stx->dac == 0, "a DAC stimulus, no tick (ntick %u)", r.ntick);
    CHECK(s && s->rate > 607000 && s->rate < 608001 && s->nreal == 608 && s->n == 621 && g_dloads == 1 && g_dload_n == 621,
          "rate %g samples %u/%u loaded %u", s ? s->rate : 0, s ? s->nreal : 0, s ? s->n : 0, g_dload_n);
    CHECK(g_dload[0] == dac_code16_for_volts(c1, 0) && g_dload[607] == dac_code16_for_volts(c1, 1) && g_dload[620] == g_dload[607] &&
          g_dload[300] > g_dload[0] && g_dload[300] < g_dload[607] && g_dload_min == 0 && g_dload_max == 1, "codes %u %u %u", g_dload[0], g_dload[300], g_dload[607]);
    {
        unsigned si = 0;
        while (si < r.nsteps && r.steps[si].kind != SQ_K_STIM) si++;
        CHECK(si < r.nsteps && r.steps[si].level == SEQ_LV_BOUNDED && r.steps[si].frame != SQ_NONE && r.steps[si].md == SEQ_MD_STIM, "the STIM step is bounded");
    }
    CHECK(g_wn == 0, "prepare wrote to the FPGA");
    seq_run_sync(&r);
    const char *res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    const int st0 = wire_find(0, 0x11, 0xFF);
    CHECK(st0 >= 0 && g_wire[st0 + 2] == (621 & 0xFF) && g_wire[st0 + 3] == (621 >> 8), "START_DAC with the sample count");
    CHECK(st0 >= 12 && g_wire[st0 - 12] == 5 && g_wire[st0 - 11] == 0x38 && g_wire[st0 - 10] == 0x01 && g_wire[st0 - 5] == 0x38 && g_wire[st0 - 4] == 0x04,
          "DAC_CTRL stream + SCLK before START_DAC");
    const int en = st0 >= 0 ? wire_find((unsigned)st0, 0x12, 0xFF) : -1;
    const int hold = en >= 0 ? wire_find((unsigned)en, 0x38, 0x02) : -1;
    const uint16_t c_end = dac_code16_for_volts(c1, 1);
    CHECK(en >= 0 && hold >= 0 && g_wire[hold + 4] == (c_end & 0xFF) && g_wire[hold + 5] == (c_end >> 8), "the end: STOP_DAC, hold 1 V");
    CHECK(s && s->state == SEQ_STS_END && s->stop_step == 0 && s->end_late_us >= 0 && s->end_late_us < 100 && g_stream_ch == c1 && g_note_ch == c1 && g_note_code == c_end,
          "ended: state %u late %d us, notes %d %d", s ? s->state : 0, s ? s->end_late_us : -1, g_stream_ch, g_note_ch);
    CHECK(s && s->start_us >= 1000 && s->start_us < 1100 && s->stop_us >= 1999 && s->stop_us < 2100, "start %d us (planned 1000), stop %d", s ? s->start_us : 0, s ? s->stop_us : 0);
    CHECK(!r.failed && strstr(res, "\"dac\":{\"rate_hz\":") && strstr(res, "\"stopped\":\"end\"") && strstr(res, "\"last\":1") && !strstr(res, "sensor_tick"), "result: %s", res);
    seq_run_free(&r);
    {   /* bench 1c: the run's capture covers the stimulus's program (a 10 ms ramp at 1 ms, post 4 ms: to 15 ms), not
           only post after its step */
        seq_hooks_t hc;
        dac_bench(ANALOG_PATH_CAL1);
        CHECK(prep_cap(&r, "def f(bp):\n    try:\n        sleep(1 * ms)\n        stimulus(\"cal1\", ramp(0, 1.5, 10 * ms))\n        sleep(15 * ms)\n"
                           "    finally:\n        stimulus_stop(\"cal1\")\n", "{\"adc\":{\"source\":\"cal1\",\"rate_hz\":400000},\"pre_us\":2000,\"post_us\":4000}", &e, &hc) == 0,
              "prepare ramp + capture: %s", e.msg);
        CHECK(r.cap.body_end_ns >= 11000000 && r.cap.adc_want > 400u * 16u, "window to the ramp's end + post: body end %lld, %lu ADC samples",
              (long long)r.cap.body_end_ns, (unsigned long)r.cap.adc_want);
        seq_run_free(&r);
    }
    /* a repeating sine on 5v with rate=, stopped by stimulus_stop: it holds the level it played */
    dac_bench(ANALOG_PATH_DAC_5V);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"5v\", sine(2, 1, 1 * ms, 0, 1 * ms), repeat=True, rate=100_000)\n        sleep(3.25 * ms)\n"
                   "        stimulus_stop(\"5v\")\n        sleep(1 * ms)\n    finally:\n        stimulus_stop(\"5v\")\n", NULL, &e) == 0, "prepare sine: %s | %s", e.msg, e.fix);
    s = r.stx ? &r.stx->s[0] : NULL;
    CHECK(s && s->repeat && s->n == 100 && s->nreal == 100 && s->rate == 100000.0 && g_dload_n == 100, "sine: %u samples at %g", s ? s->n : 0, s ? s->rate : 0);
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    if (getenv("PEEK")) printf("%s\n", res);
    CHECK(!r.failed && s && s->state == SEQ_STS_STOP && s->stop_step == 1 && fabs(s->last - 3.0) < 0.2, "stopped at the crest: %g (%s)", s ? s->last : 0, res);
    CHECK(g_note_code == dac_code16_for_volts(dac_quad_path_channel(ANALOG_PATH_DAC_5V), (float)s->last), "the stop holds the level it played");
    CHECK(strstr(res, "\"stopped\":\"step\""), "result: %s", res);
    seq_run_free(&r);
    /* the body's end stops it (run_end); bp.dac_stop ends it too */
    dac_bench(ANALOG_PATH_CAL1);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", ramp(0, 1, 10 * ms))\n        sleep(2 * ms)\n    finally:\n        pass\n", NULL, &e) == 0, "prepare run_end: %s", e.msg);
    seq_run_sync(&r);
    CHECK(r.stx && r.stx->s[0].state == SEQ_STS_STOP && r.stx->s[0].stop_step == 3 && fabs(r.stx->s[0].last - 0.2) < 0.05 && strstr(r.result, "\"run_end\""),
          "run_end at %g", r.stx ? r.stx->s[0].last : 0);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_CAL1);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", ramp(0, 1, 10 * ms))\n        sleep(2 * ms)\n        bp.dac_stop()\n        sleep(1 * ms)\n"
                   "    finally:\n        pass\n", NULL, &e) == 0, "prepare dac_stop: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    CHECK(r.stx && r.stx->s[0].state == SEQ_STS_STOP && r.stx->s[0].stop_step == 4 && strstr(r.result, "\"dac_stop\""), "dac_stop: %s", r.result ? r.result : "");
    seq_run_free(&r);
    /* refusals */
    dac_bench(ANALOG_PATH_CAL1);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", ramp(0, 1, 5 * us))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "resolution") && strstr(e.msg, "ramp"), "too fast: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", ramp(0, 1, 10))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "resolution") && strstr(e.msg, "does not fit"), "too long: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", sine(0, 1, 100 * us, 0, 1 * ms), rate=50_000)\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "resolution") && strstr(e.msg, "rate="), "rate too low: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_DAC_5V);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", step(1))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "target") && strstr(e.msg, "not routed"), "not routed: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_DAC_5V);
    CHECK(prep(&r, "def f(bp):\n    try:\n        bp.dac_output(\"cal1\", 0)\n        stimulus(\"cal1\", step(1))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == 0,
          "routed by the body: %s | %s", e.msg, e.fix);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_CAL1);
    g_dplan_rc = -3;
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", step(1))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "engine_busy"), "engine busy: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_CAL1);
    g_dload_rc = -1;
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", step(5))\n        sleep(1 * ms)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_STIM &&
          !strcmp(e.bp, "target") && strstr(e.msg, "limited"), "limits: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_CAL1);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", step(1))\n        sleep(1 * ms)\n        bp.dac_output(\"cal1\", 0.5)\n    finally:\n        pass\n", NULL, &e) == SEQ_E_RESOURCE &&
          !strcmp(e.bp, "dac_path") && strstr(e.msg, "move the DAC"), "dac_output while it plays: %d %s %s", e.code, e.bp, e.msg);
    seq_run_free(&r);
    dac_bench(ANALOG_PATH_CAL1);
    CHECK(prep(&r, "def f(bp):\n    try:\n        stimulus(\"cal1\", step(1))\n        sleep(1 * ms)\n    finally:\n        stimulus_stop(\"cal1\")\n        bp.dac_output(\"cal1\", 0)\n", NULL, &e) == 0,
          "dac_output in finally: %s | %s", e.msg, e.fix);
    seq_run_free(&r);
    /* the planner (simulate: no pod hooks): the start frame's cost, the fastest rate, no load */
    {
        const seq_hooks_t ph = { .wire = h_wire, .alloc = h_alloc, .release = h_free };
        g_dloads = 0;
        CHECK(compile("def f(bp):\n    try:\n        stimulus(\"cal1\", ramp(0, 1, 10 * ms))\n        sleep(20 * ms)\n    finally:\n        pass\n") &&
              seq_prepare(&r, &ph, g_prog, g_plen, NULL, NULL, &e) == 0, "planner: %s | %s", e.msg, e.fix);
        CHECK(r.stx && r.stx->s[0].dac == c1 + 1 && r.stx->s[0].nreal <= 2007 && r.stx->s[0].rate > 200000 && g_dloads == 0, "planner: %u samples at %g",
              r.stx ? r.stx->s[0].nreal : 0, r.stx ? r.stx->s[0].rate : 0);
        seq_run_free(&r);
    }
    dac_quad_set_present(false);
    g_path = path0; g_qch = qch0; g_hold_ready = hr0;   /* the bench the tests after it expect */
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* ---- a timeline's plan across pushes (seq_split_pod_t.c, the seqt copy; seq_tl.h) ---- */
static void test_timeline_plan(void)
{
    printf("  a timeline's plan across pushes\n");
    board();
    seq_tl_t *tl = calloc(1, sizeof(*tl));
    la_pins_snap_t live0, live1;
    seq_frame_t f;
    char code[8], why[96];
    const uint64_t us = SEQ_TICKS_PER_S / 1000000u;
    la_pins_snap_save(&live0);
    /* push 1: a 2 ms train on LA5 (10 steps, 100 us high and low), from 1 ms */
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_RESYNC);
    memset(&f, 0, sizeof(f));
    CHECK(seq_pod_split_prep_x(NULL, "{\"cmd\":\"la_step\",\"la\":5,\"steps\":10,\"delay_us\":100}", SQ_SEC_BODY, 1000 * us, &f, code, sizeof(code), why,
                               sizeof(why)) == SEQ_SPLIT_BOUNDED, "train: %s", why);
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_END);
    la_pins_snap_save(&live1);
    CHECK(snap_eq(&live0, &live1) && tl->plan_valid, "the live table is back after a push");
    /* push 2, the train still queued: its pin is the train's until it ends */
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_BEGIN);
    memset(&f, 0, sizeof(f));
    CHECK(seq_pod_split_prep_x(NULL, "{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}", SQ_SEC_BODY, 1500 * us, &f, code, sizeof(code), why,
                               sizeof(why)) == SEQ_SPLIT_REFUSE, "a gpio on the queued train's pin: %s", why);
    memset(&f, 0, sizeof(f));
    CHECK(seq_pod_split_prep_x(NULL, "{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}", SQ_SEC_BODY, 3100 * us, &f, code, sizeof(code), why,
                               sizeof(why)) == SEQ_SPLIT_BOUNDED, "after the train: %s", why);
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_END);
    la_pins_snap_save(&live1);
    CHECK(snap_eq(&live0, &live1), "the live table is back after push 2");
    /* push 3 after the ring ran empty: from the live table (no train there) */
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_RESYNC);
    memset(&f, 0, sizeof(f));
    CHECK(seq_pod_split_prep_x(NULL, "{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}", SQ_SEC_BODY, 0, &f, code, sizeof(code), why,
                               sizeof(why)) == SEQ_SPLIT_BOUNDED, "resync: %s", why);
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_END);
    /* sensor faults stay best effort in the seqt copy */
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_RESYNC);
    CHECK(seq_pod_split_prep_x(NULL, "{\"cmd\":\"sensor_fault\",\"instance\":\"t\",\"type\":\"no_response\"}", SQ_SEC_BODY, 0, &f, code, sizeof(code), why,
                               sizeof(why)) == SEQ_SPLIT_BEST, "sensor fault: %s", why);
    seq_pod_tl_plan(tl, SEQ_TL_PLAN_END);
    free(tl);
}

/* A timeline's bounded items through the executor (seq_tl.c planning with the seqt copy of the split). */
static void test_timeline_run(void)
{
    printf("  a timeline: bounded items at their times\n");
    seq_run_t r;
    seq_err_t e;
    seq_opts_t o = opts(NULL, NULL, 0, false);
    o.link_timeout_ms = 60000;
    CHECK(prep(&r, "def f(bp):\n    try:\n        pass\n    finally:\n        bp.gpio(4).low()\n", &o, &e) == 0, "prepare: %s", e.msg);
    r.h.split_prep = seq_pod_split_prep_x;   /* as xip_seqx_mod.c's tl_entry */
    r.h.split_session = NULL;
    static char buf[2048];
    bp_emit_t em;
    seq_tl_args_t a;
    bp_emit_init(&em, buf, sizeof(buf));
    memset(&a, 0, sizeof(a));
    a.r = &r; a.op = SEQ_TL_OP_OPEN; a.e = &em; a.heap_free = 65536; a.now_us = g_clock / 250u;
    a.json = "{\"async\":true,\"timeline\":{\"lead_us\":50000,\"report\":\"all\"}}";
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"depth\":32"), "open: %s %s", a.msg, buf);
    for (int i = 0; i < 5; i++) { (void)seq_pump(&r); h_idle(NULL); }
    /* three edges on LA3, 1 ms apart, from 2 ms on */
    const uint64_t t1 = g_clock + 2u * (SEQ_TICKS_PER_S / 1000u), ms = SEQ_TICKS_PER_S / 1000u;
    char items[900];
    snprintf(items, sizeof(items),
             "{\"items\":[{\"n\":1,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}},"
             "{\"n\":2,\"t_ns\":%llu,\"bi\":\"gpio.low\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":0}},"
             "{\"n\":3,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}}]}",
             (unsigned long long)t1 * 4u, (unsigned long long)(t1 + ms) * 4u, (unsigned long long)(t1 + 2u * ms) * 4u);
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_PUSH; a.json = items; a.plan = seq_pod_tl_plan; a.now_us = g_clock / 250u;
    la_pins_snap_t s0, s1;
    la_pins_snap_save(&s0);
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"refused\":[]") && strstr(buf, "\"acc\":3"), "push: %s %s", a.msg, buf);
    la_pins_snap_save(&s1);
    CHECK(snap_eq(&s0, &s1), "the push left the live table as it was");
    const seq_tl_t *tl = r.tl;
    for (unsigned k = 0; k < 3; k++) CHECK(r.steps[tl->base + k].level == SEQ_LV_BOUNDED, "item %u level %u", k, r.steps[tl->base + k].level);
    g_execs = 0; g_wn = 0; g_sleeps = 0;
    /* queued short commands (a clock read) between the items: answered on their own estimate, the pushes' 1.1 ms
       one stays as it was */
    const uint32_t est_push = 1100u * (SEQ_TICKS_PER_S / 1000000u);
    seq_serve_est = est_push; seq_serve_est_s = 0;
    r.h.serve = h_serve_short; r.h.head_len = h_head_short;
    g_short_left = 2; g_serve_cost = 50u * (SEQ_TICKS_PER_S / 1000000u); g_serves = 0;
    for (int i = 0; i < 20000 && tl->done_n < 3; i++) { (void)seq_pump(&r); h_idle(NULL); }
    r.h.serve = NULL; r.h.head_len = NULL; g_serve_cost = 0;
    CHECK(tl->done_n == 3 && g_execs == 3, "ran: done %lu execs %u", (unsigned long)tl->done_n, g_execs);
    CHECK(g_serves >= 1u && seq_serve_est == est_push && seq_serve_est_s >= 50u * (SEQ_TICKS_PER_S / 1000000u) &&
          seq_serve_est_s < 60u * (SEQ_TICKS_PER_S / 1000000u), "short estimate: %u serves, est %u short %u", g_serves,
          (unsigned)seq_serve_est, (unsigned)seq_serve_est_s);
    seq_serve_est = seq_serve_est_s = 0;
    /* between the items the executor slept (the network brings the next push meanwhile), the last 0.5 ms spun */
    CHECK(g_sleeps >= 2, "slept between the items: %u", g_sleeps);
    for (unsigned k = 0; k < 3 && k < g_execs; k++) {
        const uint64_t at = t1 + k * ms;
        CHECK(g_exec_clock[k] <= at && g_exec_clock[k] + 20u * (SEQ_TICKS_PER_S / 1000000u) >= at, "item %u written %lld ticks before its time", k,
              (long long)(at - g_exec_clock[k]));
    }
    const uint8_t want[] = { 3, CMD_GPIO_SET, 2, 1, 3, CMD_GPIO_SET, 2, 0, 3, CMD_GPIO_SET, 2, 1 };
    CHECK(g_wn == sizeof(want) && !memcmp(g_wire, want, sizeof(want)), "wire");
    CHECK(la_pins_fn(3) == LA_FN_GPIO && la_pins_gpio(3) == LA_GPIO_OUTPUT && la_pins_level(3) == 1, "LA3 after the items (the posts)");
    /* poll: every item (report all), bounded, on time */
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_POLL; a.json = "{\"ack\":0}";
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"done\":3") && strstr(buf, "\"o\":7,\"n\":3,\"ok\":true") && strstr(buf, "\"level\":\"bounded\"") &&
          strstr(buf, "\"faults\":[]"), "poll: %s", buf);
    /* close (drain): finally runs, the run ends */
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_CLOSE; a.json = "{\"drain\":true}";
    CHECK(seq_tl_op(&a) == 0, "close");
    int rc = SEQ_PUMP_PENDING;
    for (int i = 0; i < 20000 && rc != SEQ_PUMP_DONE; i++) { rc = seq_pump(&r); h_idle(NULL); }
    CHECK(rc == SEQ_PUMP_DONE && la_pins_level(4) == 0 && la_pins_gpio(4) == LA_GPIO_OUTPUT, "finally: rc %d", rc);
    CHECK(r.result && strstr(r.result, "\"status\":\"done\""), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* A guard on a timeline (rev 43): its monitors and tasks run next to the queued items. */
static int tl_op(seq_run_t *r, int op, const char *json, char *buf, size_t cap);
static seq_run_t *g_srv_r;
static char g_srv_json[4][1600], g_srv_buf[2048];
static int g_srv_op[4];
static unsigned g_srv_n, g_srv_done;
static int h_tl_serve(void *c)   /* the light path: the next scripted timeline op */
{
    (void)c;
    if (g_srv_done >= g_srv_n) return 0;
    g_clock += 100u * (SEQ_TICKS_PER_S / 1000000u);   /* a push: about 100 us */
    (void)tl_op(g_srv_r, g_srv_op[g_srv_done], g_srv_json[g_srv_done], g_srv_buf, sizeof(g_srv_buf));
    g_srv_done++;
    return 1;
}
static int tl_op(seq_run_t *r, int op, const char *json, char *buf, size_t cap)
{
    bp_emit_t em;
    seq_tl_args_t a;
    bp_emit_init(&em, buf, cap);
    memset(&a, 0, sizeof(a));
    a.r = r; a.op = op; a.json = json; a.e = &em; a.heap_free = 65536; a.now_us = g_clock / 250u; a.plan = seq_pod_tl_plan;
    const int rc = seq_tl_op(&a);
    if (rc) snprintf(buf, cap, "%d %s", a.code, a.msg);
    return rc;
}
static int tl_guard_open(seq_run_t *r, const char *src, const char *stop_on, char *buf, size_t cap)
{
    seq_err_t e;
    seq_opts_t o = opts(NULL, NULL, 0, false);
    o.link_timeout_ms = 60000;
    if (prep(r, src, &o, &e) != 0) { snprintf(buf, cap, "prepare: %s", e.msg); return -1; }
    r->h.split_prep = seq_pod_split_prep_x;
    r->h.split_session = NULL;
    char o2[160];
    snprintf(o2, sizeof(o2), "{\"async\":true,\"timeline\":{\"lead_us\":50000,\"report\":\"faults\"},\"stop_on\":[%s]}", stop_on);
    return tl_op(r, SEQ_TL_OP_OPEN, o2, buf, cap);
}
static size_t tl_items(char *o, size_t cap, unsigned n0, unsigned cnt, unsigned la, uint64_t t1, uint64_t dt)
{
    size_t k = (size_t)snprintf(o, cap, "{\"items\":[");
    for (unsigned i = 0; i < cnt; i++)
        k += (size_t)snprintf(o + k, cap - k, "%s{\"n\":%u,\"t_ns\":%llu,\"bi\":\"gpio.%s\",\"req\":{\"cmd\":\"gpio\",\"la\":%u,\"mode\":\"output\",\"level\":%u}}",
                              i ? "," : "", n0 + i, (unsigned long long)(t1 + i * dt) * 4u, i & 1u ? "low" : "high", la, (i & 1u) ? 0u : 1u);
    k += (size_t)snprintf(o + k, cap - k, "]}");
    return k;
}

/* ---- a dense timeline against a model of the host and the network (bench #357 round 8: 2000 items 2 ms apart) ---- */
enum { SIM_PUSH, SIM_POLL };
typedef struct { uint64_t at; int kind; unsigned n0, cnt; } sim_cmd_t;
static sim_cmd_t g_sq[256];
static unsigned g_sq_h, g_sq_t;
static seq_run_t *g_sim_r;
static uint64_t g_sim_t1, g_sim_dt, g_sim_host, g_sim_lead, g_sim_lat, g_sim_poll_next;
static uint64_t g_sim_cost[2], g_sim_reply_at[256];
static int g_sim_reply_kind[256];
static unsigned g_sim_reply_n[256], g_sim_rh, g_sim_rt;
static unsigned g_sim_items, g_sim_next_n, g_sim_push_fl, g_sim_poll_fl, g_sim_done_known, g_sim_late, g_sim_lmax, g_sim_wl, g_sim_srv;
static unsigned g_sim_len[2] = { 950u, 163u };
static unsigned g_sim_batch = 8;
static unsigned g_sim_prefill;
extern uint32_t seq_serve_rate;
static void sim_send(int kind, unsigned n0, unsigned cnt, uint64_t at)
{
    g_sq[g_sq_t % 256u] = (sim_cmd_t){ at + g_sim_lat, kind, n0, cnt };
    g_sq_t++;
}
/* the host up to `to`: replies in, items generated in real time (each stamped its time - lead), pushes of up to 8
   (two in flight), a poll every 20 ms */
static void sim_host(uint64_t to)
{
    const uint64_t step = 50u * (SEQ_TICKS_PER_S / 1000000u);
    while (g_sim_host < to) {
        g_sim_host += step;
        while (g_sim_rh != g_sim_rt && g_sim_reply_at[g_sim_rh % 256u] <= g_sim_host) {
            const unsigned k = g_sim_rh % 256u;
            if (g_sim_reply_kind[k] == SIM_PUSH) g_sim_push_fl--;
            else { g_sim_poll_fl--; g_sim_done_known = g_sim_reply_n[k]; }
            g_sim_rh++;
        }
        /* items whose stamp time - lead has come: ready to push */
        unsigned ready = 0;
        while (g_sim_next_n + ready <= g_sim_items && g_sim_t1 + (g_sim_next_n + ready - 1u) * g_sim_dt <= g_sim_host + g_sim_lead) ready++;
        if (ready > g_sim_batch) ready = g_sim_batch;
        const unsigned room = 32u - (g_sim_next_n - 1u - (g_sim_r ? (unsigned)g_sim_r->tl->done_n : g_sim_done_known));
        if (ready && (ready == g_sim_batch || g_sim_next_n + ready - 1u == g_sim_items) && g_sim_push_fl < 2u && room >= ready) {
            sim_send(SIM_PUSH, g_sim_next_n, ready, g_sim_host);
            g_sim_next_n += ready;
            g_sim_push_fl++;
        }
        if (!g_sim_poll_fl && g_sim_host >= g_sim_poll_next) {
            sim_send(SIM_POLL, 0, 0, g_sim_host);
            g_sim_poll_fl = 1;
            g_sim_poll_next = g_sim_host + 20u * (SEQ_TICKS_PER_S / 1000u);
        }
    }
}
static const sim_cmd_t *sim_head(void) { sim_host(g_clock); return g_sq_h != g_sq_t && g_sq[g_sq_h % 256u].at <= g_clock ? &g_sq[g_sq_h % 256u] : NULL; }
static size_t h_sim_head_len(void *c) { (void)c; const sim_cmd_t *q = sim_head(); return q ? g_sim_len[q->kind] : 0u; }
static void sim_answer(void)
{
    const sim_cmd_t q = g_sq[g_sq_h % 256u];
    g_sq_h++;
    static char items[8192], buf[8192];
    if (q.kind == SIM_PUSH) {
        tl_items(items, sizeof(items), q.n0, q.cnt, 3, g_sim_t1 + (q.n0 - 1u) * g_sim_dt, g_sim_dt);
        const int rc = tl_op(g_sim_r, SEQ_TL_OP_PUSH, items, buf, sizeof(buf));
        CHECK(rc == 0 && strstr(buf, "\"refused\":[]"), "sim push %u: %s", q.n0, buf);
    } else {
        char a[48];
        snprintf(a, sizeof(a), "{\"ack\":%lu}", (unsigned long)g_sim_r->tl->o_next);
        (void)tl_op(g_sim_r, SEQ_TL_OP_POLL, a, buf, sizeof(buf));
    }
    g_clock += g_sim_cost[q.kind];
    const unsigned k = g_sim_rt % 256u;
    g_sim_reply_at[k] = g_clock + g_sim_lat;
    g_sim_reply_kind[k] = q.kind;
    g_sim_reply_n[k] = (unsigned)g_sim_r->tl->done_n;
    g_sim_rt++;
}
static int h_sim_serve(void *c)
{
    (void)c;
    if (!sim_head()) return 0;
    sim_answer();
    g_sim_srv++;
    return sim_head() ? 2 | 13 << 4 : 1;
}
static void h_sim_sleep(void *c, uint32_t at)
{
    (void)c;
    const uint64_t step = 50u * (SEQ_TICKS_PER_S / 1000000u);
    const int32_t d = (int32_t)(at - (uint32_t)g_clock);
    const uint64_t to = d > 0 ? g_clock + (uint64_t)d : g_clock;
    const uint64_t s0 = g_clock;
    while (g_clock < to) {
        g_clock = g_clock + step < to ? g_clock + step : to;
        sim_host(g_clock);
        bool kick = false;
        for (unsigned j = g_sq_h; j != g_sq_t; j++) if (g_sq[j % 256u].at > s0 && g_sq[j % 256u].at <= g_clock) kick = true;
        if (seq_sleep_kick && kick) break;
    }
    g_clock += g_wake_lat;
    g_sleeps++;
}
/* the worker's loop (the pump returned pending): one queued command, else a wait for one */
static void h_sim_idle(void *c)
{
    (void)c;
    while (sim_head()) {
        sim_answer();
        if (g_clock < g_sim_t1) g_sim_prefill++;
        g_sim_wl++;
    }   /* the worker's loop drains the queue (a bounded batch) */
    const uint64_t tick = SEQ_TICKS_PER_S / 1000u;   /* then vTaskDelay(1): to the next 1 ms tick */
    g_clock = (g_clock / tick + 1u) * tick;
}
static void sim_run(unsigned n, unsigned spacing_us, unsigned cost_push_us, unsigned cost_poll_us)
{
    const uint64_t us = SEQ_TICKS_PER_S / 1000000u;
    hard_reset();
    seq_run_t r;
    static char buf[4096];
    CHECK(tl_guard_open(&r, "def f(bp):\n    try:\n        pass\n    finally:\n        bp.gpio(4).low()\n", "", buf, sizeof(buf)) == 0, "sim open: %s", buf);
    g_sim_r = &r;
    r.bg = true;   /* async, as seq_cmd starts it */
    g_sq_h = g_sq_t = g_sim_rh = g_sim_rt = 0;
    g_sim_items = n; g_sim_next_n = 1; g_sim_push_fl = g_sim_poll_fl = 0; g_sim_done_known = 0;
    g_sim_dt = spacing_us * us; g_sim_lead = 50000u * us; g_sim_lat = 300u * us;
    g_sim_cost[SIM_PUSH] = cost_push_us * us; g_sim_cost[SIM_POLL] = cost_poll_us * us;
    g_sim_host = g_clock; g_sim_t1 = g_clock + 60000u * us; g_sim_poll_next = g_clock;
    g_sim_late = g_sim_lmax = g_sim_wl = g_sim_prefill = g_sim_srv = 0;
    seq_serve_est = 0; seq_serve_est_s = 0; seq_serve_rate = 0;
    g_sim_exec = calloc(n + 8u, sizeof(uint64_t)); g_sim_nexec = 0;
    g_execs = 0;
    r.h.serve = h_sim_serve; r.h.head_len = h_sim_head_len; r.h.sleep_until = h_sim_sleep; r.h.idle = h_sim_idle;
    int rc = SEQ_PUMP_PENDING;
    for (long i = 0; i < 50000000L && r.tl->done_n < n && rc != SEQ_PUMP_DONE; i++) { rc = seq_pump(&r); if (rc == SEQ_PUMP_PENDING) h_sim_idle(NULL); }
    for (unsigned k = 0; k < g_sim_nexec && k < n; k++) {
        const uint64_t want = g_sim_t1 + k * g_sim_dt;
        const int64_t late = (int64_t)(g_sim_exec[k] - want);
        if (late > (int64_t)(20u * us)) { g_sim_late++; if ((unsigned)(late / (int64_t)us) > g_sim_lmax) g_sim_lmax = (unsigned)(late / (int64_t)us); }
    }
    printf("    sim %u items %u us apart (push %u us, poll %u us): ran %u, late %u (max %u us), served %u, worker loop %u, est %u rate %u\n",
           n, spacing_us, cost_push_us, cost_poll_us, g_sim_nexec, g_sim_late, g_sim_lmax, g_sim_srv, g_sim_wl,
           (unsigned)(seq_serve_est / us), (unsigned)seq_serve_rate);
    CHECK(g_sim_nexec >= n && g_sim_late == 0, "sim %u us apart: %u of %u items late (max %u us)", spacing_us, g_sim_late, n, g_sim_lmax);
    /* the pushes answered between the items where they fit, not left to the worker's loop (it answers a batch with no
       eye on the next item) */
    /* Five-item pushes need six prefill requests for a 32-slot queue.
       Require all worker-loop answers to finish before the first deadline. */
    if (g_sim_batch < 8u)
        CHECK(g_sim_wl == g_sim_prefill, "worker handled %u commands during playback", g_sim_wl - g_sim_prefill);
    else CHECK(g_sim_wl <= 8u, "sim %u us apart: %u commands left to the worker's loop", spacing_us, g_sim_wl);
    char cl[48];
    snprintf(cl, sizeof(cl), "{\"drain\":false}");
    (void)tl_op(&r, SEQ_TL_OP_CLOSE, cl, buf, sizeof(buf));
    r.h.idle = h_idle; r.h.serve = NULL; r.h.head_len = NULL;
    for (int i = 0; i < 200000 && rc != SEQ_PUMP_DONE; i++) { rc = seq_pump(&r); h_idle(NULL); }
    seq_run_free(&r);
    free(g_sim_exec); g_sim_exec = NULL;
    seq_serve_est = 0; seq_serve_est_s = 0; seq_serve_rate = 0;
}
static void test_timeline_chain(void)
{
    printf("  a timeline: equal times chain, an overlap at another time is collided_with\n");
    seq_run_t r;
    seq_err_t e;
    seq_opts_t o = opts(NULL, NULL, 0, false);
    o.link_timeout_ms = 60000;
    CHECK(prep(&r, "def f(bp):\n    try:\n        pass\n    finally:\n        bp.gpio(4).low()\n", &o, &e) == 0, "prepare: %s", e.msg);
    r.h.split_prep = seq_pod_split_prep_x;
    r.h.split_session = NULL;
    static char buf[2048];
    bp_emit_t em;
    seq_tl_args_t a;
    bp_emit_init(&em, buf, sizeof(buf));
    memset(&a, 0, sizeof(a));
    a.r = &r; a.op = SEQ_TL_OP_OPEN; a.e = &em; a.heap_free = 65536; a.now_us = g_clock / 250u;
    a.json = "{\"async\":true,\"timeline\":{\"lead_us\":50000,\"report\":\"all\"}}";
    CHECK(seq_tl_op(&a) == 0, "open: %s %s", a.msg, buf);
    for (int i = 0; i < 5; i++) { (void)seq_pump(&r); h_idle(NULL); }
    const uint64_t t1 = g_clock + 2u * (SEQ_TICKS_PER_S / 1000u), us = SEQ_TICKS_PER_S / 1000000u;
    char items[900];
    snprintf(items, sizeof(items),
             "{\"items\":[{\"n\":1,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}},"
             "{\"n\":2,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}},"
             "{\"n\":3,\"t_ns\":%llu,\"bi\":\"gpio.low\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":0}}]}",
             (unsigned long long)t1 * 4u, (unsigned long long)t1 * 4u, (unsigned long long)(t1 + 10u * us) * 4u);
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_PUSH; a.json = items; a.plan = seq_pod_tl_plan; a.now_us = g_clock / 250u;
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"refused\":[]") && strstr(buf, "\"acc\":3"), "push: %s %s", a.msg, buf);
    const seq_tl_t *tl = r.tl;
    const seq_pstep_t *s1 = &r.steps[tl->base], *s2 = &r.steps[tl->base + 1u];
    CHECK(!(s1->xf & SEQ_XF_CHAIN) && s1->t == t1, "item 1 stays at its time");
    CHECK((s2->xf & SEQ_XF_CHAIN) && s2->t > t1 && s2->t < t1 + 40u * us, "item 2 chained after item 1: +%lld ticks", (long long)(s2->t - t1));
    for (int i = 0; i < 20000 && tl->done_n < 3; i++) { (void)seq_pump(&r); h_idle(NULL); }
    CHECK(tl->done_n == 3, "ran: done %lu", (unsigned long)tl->done_n);
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_POLL; a.json = "{\"ack\":0}";
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"cat\":\"timing\",\"n\":3,") && strstr(buf, "\"collided_with\":2") &&
          strstr(buf, "comes too soon after item 2") && !strstr(buf, "\"n\":2,\"code\""), "poll: %s", buf);
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_CLOSE; a.json = "{\"drain\":true}";
    CHECK(seq_tl_op(&a) == 0, "close");
    int rc = SEQ_PUMP_PENDING;
    for (int i = 0; i < 20000 && rc != SEQ_PUMP_DONE; i++) { rc = seq_pump(&r); h_idle(NULL); }
    CHECK(rc == SEQ_PUMP_DONE, "finally: rc %d", rc);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_timeline_sim(void)
{
    printf("  a dense timeline against a model of the host\n");
    sim_run(2000, 2000, 935, 370);
    sim_run(500, 1500, 935, 370);
    sim_run(500, 1000, 935, 370);
    /* Retain the eight-item compatibility cases above. Also exercise the
       advertised push size at 1 kHz with the measured USB dispatch cost. */
    g_sim_batch = SEQ_TL_BATCH_ANN;
    g_sim_len[SIM_PUSH] = 650u;
    sim_run(2000, 1000, 810, 370);
    g_sim_batch = 8;
    g_sim_len[SIM_PUSH] = 950u;
}
static void test_timeline_guard(void)
{
    printf("  a guard on a timeline: a monitor's trip drops the queue, a task's pin is refused, join at close\n");
    static char buf[4096], items[4096];
    const uint64_t ms = SEQ_TICKS_PER_S / 1000u;
    seq_run_t r;
    /* 1: a monitor trips while 20 items are queued: none runs, safe_state, finally; the fault goes out through tl_poll
       (line and m, no n) and not again in the result. With a monitor the executor keeps the worker: the pushes come
       through its serve hook. */
    hard_reset();
    g_levels = 0; g_lv_from = 0; g_lv_until = UINT64_MAX;
    CHECK(tl_guard_open(&r, "def f(bp):\n    with safe_state():\n        bp.gpio(6).high()\n    try:\n"
                            "        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail=\"safe_state\", name=\"estop\")\n"
                            "    finally:\n        bp.gpio(4).low()\n", "\"step_error\",\"monitor\"", buf, sizeof(buf)) == 0, "open 1: %s", buf);
    g_srv_r = &r; g_srv_n = 0; g_srv_done = 0;
    const uint64_t t1 = g_clock + 30u * ms;
    for (unsigned b = 0; b < 3; b++) {
        tl_items(g_srv_json[b], sizeof(g_srv_json[b]), 1u + b * 8u, b < 2 ? 8u : 4u, 3, t1 + b * 8u * ms, ms);
        g_srv_op[b] = SEQ_TL_OP_PUSH;
        g_srv_n++;
    }
    r.h.serve = h_tl_serve;
    g_lv_alt = 1u << 12;   /* LA13 high from 15 ms on (the pushes are in by then) */
    g_lv_from = g_clock + 15u * ms;
    int rc = SEQ_PUMP_PENDING;
    for (int i = 0; i < 2000 && rc != SEQ_PUMP_DONE; i++) { rc = seq_pump(&r); h_idle(NULL); }
    const seq_tl_t *tl = r.tl;
    CHECK(g_srv_done == 3, "the pushes were served during the run: %u (%s)", g_srv_done, g_srv_buf);
    CHECK(rc == SEQ_PUMP_DONE && tl->done_n == 0 && tl->skipped == 20, "trip: rc %d done %lu skipped %lu", rc, (unsigned long)tl->done_n,
          (unsigned long)tl->skipped);
    CHECK(la_pins_level(6) == 1 && la_pins_level(4) == 0 && la_pins_level(3) != 1, "safe_state and finally ran, no item: LA6 %d LA4 %d LA3 %d",
          la_pins_level(6), la_pins_level(4), la_pins_level(3));
    CHECK(tl_op(&r, SEQ_TL_OP_POLL, "{\"ack\":0}", buf, sizeof(buf)) == 0 && strstr(buf, "\"cat\":\"monitor\",\"line\":5,\"m\":0,\"code\":") &&
          strstr(buf, "\"state\":\"stopped\"") && strstr(buf, "\"reason\":\"monitor \\\"estop\\\"\"") && strstr(buf, "\"skipped\":20"), "poll 1: %s", buf);
    (void)tl_op(&r, SEQ_TL_OP_POLL, "{\"ack\":0}", buf, sizeof(buf));
    {   /* once: a second poll from ack 0 has it once */
        const char *f1 = strstr(buf, "\"cat\":\"monitor\"");
        CHECK(f1 && !strstr(f1 + 1, "\"cat\":\"monitor\""), "the monitor fault once: %s", buf);
    }
    CHECK(r.result && !strstr(r.result, "\"cat\":\"monitor\"") && strstr(r.result, "\"reason\":\"monitor\""), "result: %s", r.result ? r.result : "");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak 1: %u", g_alloc_live);

    /* 2: a task next to the timeline: an item on its pin is refused (BP0114), the others run; close waits for the
       joined task, then finally */
    hard_reset();
    g_levels = 0; g_lv_from = 0;
    CHECK(tl_guard_open(&r, "def f(bp):\n    try:\n        with task(name=\"hb\", join=True):\n            for i in range(10):\n"
                            "                bp.gpio(8).high()\n                sleep(500 * us)\n                bp.gpio(8).low()\n                sleep(500 * us)\n"
                            "    finally:\n        bp.gpio(4).low()\n", "\"monitor\"", buf, sizeof(buf)) == 0, "open 2: %s", buf);
    const uint64_t c0 = g_clock;   /* the task starts with the run's first pump: 10 ms */
    const uint64_t t2 = g_clock + 3u * ms;
    tl_items(items, sizeof(items), 1, 1, 8, t2, ms);
    CHECK(tl_op(&r, SEQ_TL_OP_PUSH, items, buf, sizeof(buf)) == 0 && strstr(buf, "\"code\":\"BP0114\",\"name\":\"seq_resource_shared\"") &&
          strstr(buf, "LA8") && strstr(buf, "task \\\"hb\\\"") &&
          strstr(buf, "\"task\":\"hb\",\"resource\":\"LA8\",\"line\":"), "the task's pin: %s", buf);
    /* the line is the task's clashing step (bp.gpio(8).high(), line 5), not the task's start (line 3) */
    CHECK(strstr(buf, "and task \\\"hb\\\" (line 5) both use LA8") && strstr(buf, "\"resource\":\"LA8\",\"line\":5"), "the step's line: %s", buf);
    tl_items(items, sizeof(items), 2, 4, 3, t2, ms);
    CHECK(tl_op(&r, SEQ_TL_OP_PUSH, items, buf, sizeof(buf)) == 0 && strstr(buf, "\"refused\":[]"), "push 2: %s", buf);
    CHECK(tl_op(&r, SEQ_TL_OP_CLOSE, "{\"drain\":true}", buf, sizeof(buf)) == 0, "close: %s", buf);
    rc = SEQ_PUMP_PENDING;
    uint64_t fin = 0;
    for (int i = 0; i < 400000 && rc != SEQ_PUMP_DONE; i++) {
        rc = seq_pump(&r);
        if (!fin && la_pins_fn(4) == LA_FN_GPIO && la_pins_gpio(4) == LA_GPIO_OUTPUT) fin = g_clock;
        h_idle(NULL);
    }
    tl = r.tl;
    CHECK(rc == SEQ_PUMP_DONE && tl->done_n == 5 && tl->skipped == 0, "run 2: rc %d done %lu", rc, (unsigned long)tl->done_n);
    CHECK(fin && fin >= c0 + 9u * ms, "finally after the joined task (10 ms): %.2f ms after the open", fin ? (double)(fin - c0) / (double)ms : -1.0);
    CHECK(r.result && strstr(r.result, "\"end\":\"done\"") && strstr(r.result, "\"status\":\"done\""), "result 2: %s", r.result ? r.result : "");
    CHECK(tl_op(&r, SEQ_TL_OP_POLL, "{\"ack\":0}", buf, sizeof(buf)) == 0 && !strstr(buf, "step_error") && strstr(buf, "\"done\":5"), "poll 2: %s", buf);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak 2: %u", g_alloc_live);
}

/* A capture's latch poll (a status read, 12.7 us) never starts within SEQ_CAP_POLL_ROOM_NS of a bounded step's write,
   whatever its phase against the step: the pump's timer check ran it there (bench: step 3 ran 4.2 us late) */
static uint64_t g_rm_stat[1024], g_rm_exec[16];
static unsigned g_rm_ns, g_rm_ne;
static int rm_status(void *c, uint8_t st[4]) { if (g_rm_ns < 1024u) g_rm_stat[g_rm_ns++] = g_clock; return h_hard_status(c, st); }
static int rm_exec(void *c, const seq_frame_t *f) { if (g_rm_ne < 16u) g_rm_exec[g_rm_ne++] = g_clock; return h_split_exec(c, f); }
static void test_cap_poll_room(void)
{
    printf("  capture latch poll: never within its room before a bounded step\n");
    unsigned bad = 0, runs = 0;
    for (unsigned k = 0; k < 64; k++) {
        char src[400];
        snprintf(src, sizeof(src), "def f(bp):\n    try:\n        bp.capture(la=[13, 6], trigger=rising(13), pre=1 * ms, post=2 * ms, timeout=50 * ms)\n"
                                   "        sleep(%u * us)\n        bp.gpio(13).high()\n        sleep(1 * ms)\n    finally:\n        pass\n", 5000u + k);
        seq_run_t r; seq_err_t e; seq_hooks_t h;
        hard_reset();
        seq_hard_k_cache = 0.096 * (1 + 39e-6);
        if (prep_cap(&r, src, NULL, &e, &h) != 0) { CHECK(0, "prepare %u: %s", k, e.msg); continue; }
        h.hard_status = rm_status;
        h.split_exec = rm_exec;
        r.h = h;
        g_edge_delay = 0;   /* no edge: the polls go on to the step */
        g_rm_ns = g_rm_ne = 0;
        seq_run_sync(&r);
        runs++;
        for (unsigned b = 0; g_rm_ne && b < g_rm_ns; b++)   /* the gpio step's write (the last): no poll in its room */
            if (g_rm_stat[b] <= g_rm_exec[g_rm_ne - 1u] && g_rm_exec[g_rm_ne - 1u] - g_rm_stat[b] < SEQ_CAP_POLL_ROOM_NS / 4u) { bad++; break; }
        CHECK(!strstr(r.result ? r.result : "", "\"cat\":\"timing\""), "%u: a timing fault: %s", k, r.result ? r.result : "");
        seq_run_free(&r);
    }
    CHECK(runs == 64 && bad == 0, "a poll in the room before the step in %u of %u runs (%u polls)", bad, runs, g_rm_ns);
}

/* The 4.1.0 review (H1, H4, M1, M14): run src with an idle hook that counts (1 ms each); the run is left for the caller
   (seq_run_free). */
static unsigned g_rv_idles;
static void rv_idle(void *c) { (void)c; g_rv_idles++; g_clock += SEQ_TICKS_PER_S / 1000; }
static size_t rv_noresult(void *c, const seq_run_t *r, char *out, size_t cap) { (void)c; (void)r; (void)out; (void)cap; return 0; }
static bool rv_run(seq_run_t *r, const char *src, bool noresult)
{
    seq_err_t e;
    hard_reset(); g_hard = false;
    board();
    g_clock = 0x1000; g_wn = 0;
    if (!compile(src)) return false;
    seq_hooks_t h = k_pod;
    h.idle = rv_idle;
    if (noresult) h.result = rv_noresult;
    g_rv_idles = 0;
    const int rc = seq_prepare(r, &h, g_prog, g_plen, NULL, NULL, &e);
    CHECK(rc == 0, "review prepare: %s | %s", e.msg, e.fix);
    if (rc) return false;
    seq_run_sync(r);
    return r->result != NULL;
}
static bool utf8_ok(const char *s)
{
    const unsigned char *p = (const unsigned char *)s;
    while (*p) {
        int n = *p < 0x80 ? 0 : (*p & 0xE0) == 0xC0 ? 1 : (*p & 0xF0) == 0xE0 ? 2 : (*p & 0xF8) == 0xF0 ? 3 : -1;
        if (n < 0) return false;
        p++;
        while (n-- > 0) { if ((*p & 0xC0) != 0x80) return false; p++; }
    }
    return true;
}
static char g_rv_src[16000];

/* The 4.1.0 review's lows: a push refused because the request ring is full leaves the plan as it was (L2), and a gap
   or time-backwards refusal keeps the item's full 32-bit n (L1); the open options get their own code (L4). */
static void test_review_410_lows(void)
{
    printf("  4.1.0 review lows: a full request ring, item numbers, open options\n");
    seq_run_t r;
    seq_err_t e;
    seq_opts_t o = opts(NULL, NULL, 0, false);
    o.link_timeout_ms = 60000;
    CHECK(prep(&r, "def f(bp):\n    try:\n        pass\n    finally:\n        bp.gpio(4).low()\n", &o, &e) == 0, "prepare: %s", e.msg);
    r.h.split_prep = seq_pod_split_prep_x;
    r.h.split_session = NULL;
    static char buf[2048];
    char items[600];
    bp_emit_t em;
    seq_tl_args_t a;
    seq_fail_t f;
    memset(&a, 0, sizeof(a));
    a.r = &r; a.e = &em; a.heap_free = 65536; a.now_us = g_clock / 250u; a.fail = &f;
    /* L4: open options */
    static const struct { const char *json; const char *opt; } bad[] = {
        { "{\"async\":true,\"timeline\":1}", "timeline" },
        { "{\"timeline\":{}}", "async" },
        { "{\"async\":true,\"timeline\":{\"report\":\"some\"}}", "report" },
        { "{\"async\":true,\"timeline\":{},\"stop_on\":\"timing\"}", "stop_on" },
    };
    for (unsigned k = 0; k < sizeof(bad) / sizeof(bad[0]); k++) {
        bp_emit_init(&em, buf, sizeof(buf));
        memset(&f, 0, sizeof(f));
        a.op = SEQ_TL_OP_OPEN; a.json = bad[k].json;
        CHECK(seq_tl_op(&a) < 0 && f.kind == SEQ_X_TL_OPT && !strcmp(f.err.bp, bad[k].opt) && f.msg[0], "option %s: kind %d %s %s", bad[k].opt, f.kind,
              f.err.bp, f.msg);
    }
    r.opts.link_timeout_ms = 0;
    bp_emit_init(&em, buf, sizeof(buf));
    memset(&f, 0, sizeof(f));
    a.json = "{\"async\":true,\"timeline\":{}}";
    CHECK(seq_tl_op(&a) < 0 && f.kind == SEQ_X_TL_OPT && !strcmp(f.err.bp, "link_timeout_ms"), "no link timeout: %d %s", f.kind, f.err.bp);
    r.opts.link_timeout_ms = 60000;
    r.mark_la = 3;
    bp_emit_init(&em, buf, sizeof(buf));
    memset(&f, 0, sizeof(f));
    CHECK(seq_tl_op(&a) < 0 && f.kind == SEQ_X_ERR && f.err.code == SEQ_E_NOT_YET && f.err.line == 0, "mark_steps: %d %d", f.kind, f.err.code);
    r.mark_la = 0;
    bp_emit_init(&em, buf, sizeof(buf));
    a.json = "{\"async\":true,\"timeline\":{\"lead_us\":50000}}";
    CHECK(seq_tl_op(&a) == 0 && r.tl, "open: %s %s", a.msg, buf);
    for (int i = 0; i < 5; i++) { (void)seq_pump(&r); h_idle(NULL); }
    seq_tl_t *tl = r.tl;
    const uint64_t far = (g_clock + 2u * SEQ_TICKS_PER_S) * 4u;
    /* L1: a gap at item 40000 says 40000 */
    bp_emit_init(&em, buf, sizeof(buf));
    memset(&f, 0, sizeof(f));
    snprintf(items, sizeof(items), "{\"items\":[{\"n\":40000,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}}]}",
             (unsigned long long)far);
    a.op = SEQ_TL_OP_PUSH; a.json = items; a.plan = seq_pod_tl_plan;
    CHECK(seq_tl_op(&a) < 0 && f.kind == SEQ_X_ERR && f.err.code == SEQ_E_TL_GAP && f.tl_n && f.tl_a == 40000 && f.tl_b == 1, "gap: %d %ld %ld", f.err.code,
          (long)f.tl_a, (long)f.tl_b);
    /* L2: item 1 queued (far ahead), then the request ring full: item 2 is refused and leaves no trace in the plan */
    bp_emit_init(&em, buf, sizeof(buf));
    snprintf(items, sizeof(items), "{\"items\":[{\"n\":1,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":3,\"mode\":\"output\",\"level\":1}}]}",
             (unsigned long long)far);
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"refused\":[]") && tl->plan_valid, "push 1: %s %s", a.msg, buf);
    static uint8_t plan0[SEQ_TL_PLAN_BYTES];
    memcpy(plan0, tl->plan, sizeof(plan0));
    const uint16_t unk0 = tl->unknown;
    tl->pwr = (uint16_t)(tl->pool1 - 4u);   /* as if the queued requests filled it */
    const uint16_t pwr0 = tl->pwr, prd0 = tl->prd;
    bp_emit_init(&em, buf, sizeof(buf));
    snprintf(items, sizeof(items), "{\"items\":[{\"n\":2,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":5,\"mode\":\"output\",\"level\":1}},"
             "{\"n\":3,\"t_ns\":%llu,\"bi\":\"dac_stop\",\"req\":{\"cmd\":\"dac_stop\"}}]}",
             (unsigned long long)far + 4000u, (unsigned long long)far + 8000u);
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "{\"n\":2,\"code\":\"BP0103\"") && strstr(buf, "{\"n\":3,\"code\":\"BP0103\""), "push 2: %s", buf);
    CHECK(!memcmp(plan0, tl->plan, sizeof(plan0)), "a refused item changed the plan's pin table");
    CHECK(tl->unknown == unk0 && tl->pwr == pwr0 && tl->prd == prd0, "unknown %x (was %x), pwr %u (was %u)", tl->unknown, unk0, tl->pwr, pwr0);
    tl->pwr = (uint16_t)(tl->slots[0].pend);   /* back to item 1's end */
    /* a step train over 4.29 s: its frame caps dur_ns, the item still holds the stepper for its whole length */
    bp_emit_init(&em, buf, sizeof(buf));
    snprintf(items, sizeof(items), "{\"items\":[{\"n\":4,\"t_ns\":%llu,\"bi\":\"la_step\",\"req\":{\"cmd\":\"la_step\",\"la\":6,\"steps\":10000,\"delay_us\":500}}]}",
             (unsigned long long)far + 12000u);
    a.op = SEQ_TL_OP_PUSH; a.json = items;
    CHECK(seq_tl_op(&a) == 0 && strstr(buf, "\"refused\":[]"), "train: %s %s", a.msg, buf);
    {
        const seq_pstep_t *ts = &r.steps[tl->base + ((tl->head - 1u) & (tl->depth - 1u))];
        CHECK(ts->res == SEQ_RES_STEPPER && ts->dur_us == 10000000u, "a 10 s train holds the stepper %lu us (res %u)", (unsigned long)ts->dur_us, ts->res);
    }
    bp_emit_init(&em, buf, sizeof(buf));
    a.op = SEQ_TL_OP_CLOSE; a.json = "{\"drain\":false}";
    CHECK(seq_tl_op(&a) == 0, "close");
    r.aborted = true;
    int rc = SEQ_PUMP_PENDING;
    for (int i = 0; i < 20000 && rc != SEQ_PUMP_DONE; i++) { rc = seq_pump(&r); h_idle(NULL); }
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_review_410(void)
{
    printf("  review 4.1.0: result room, forced yields, max_duration after the body, print UTF-8\n");
    seq_run_t r;
    /* H1: 80 bounded steps, every one late: the result lists what fits and says what was cut (it was an empty result
       with ok:true) */
    char *p = g_rv_src;
    p += sprintf(p, "def f(bp):\n");
    for (int k = 0; k < 80; k++) p += sprintf(p, "    bp.gpio(%d).%s()\n    sleep(200 * us)\n", 3 + (k % 4), (k & 1) ? "low" : "high");
    g_loop_cost = 30000;   /* 120 us a pass: every step late */
    if (rv_run(&r, g_rv_src, false)) {
        CHECK(!strstr(r.result, "steps_unavailable") && strstr(r.result, "\"timing_faults_cut\":") && strstr(r.result, "\"timing\":{") &&
              r.result_len < SEQ_RESULT_MAX, "80 late steps: %u %.200s", (unsigned)r.result_len, r.result);
    }
    seq_run_free(&r);
    g_loop_cost = 0;
    /* H1: no result written (the image busy or missing): ok false, with a fault */
    if (rv_run(&r, "def f(bp):\n    bp.gpio(3).high()\n", true))
        CHECK(strstr(r.result, "{\"ok\":false,") && strstr(r.result, "\"steps_unavailable\":true") && strstr(r.result, "\"cat\":\"result\""),
              "no result: %s", r.result);
    seq_run_free(&r);
    /* H4: bounded steps under 1.5 ms apart, a bounded step after the loop: it yields (forced, every 100 ms) */
    if (rv_run(&r, "def f(bp):\n    for i in range(5000):\n        bp.gpio(3).high()\n        sleep(500 * us)\n        bp.gpio(3).low()\n"
                   "        sleep(500 * us)\n    bp.gpio(4).high()\n", false)) {
        CHECK(r.y_forced >= 40 && r.yields >= r.y_forced && g_rv_idles >= 40 && r.dec_late_n >= r.y_forced && strstr(r.result, "\"yields_forced\":") &&
              strstr(r.result, "\"late_decisions\":"), "5000 loops: yields %u forced %u idles %u late %u", (unsigned)r.yields, (unsigned)r.y_forced,
              g_rv_idles, (unsigned)r.dec_late_n);
    }
    seq_run_free(&r);
    if (rv_run(&r, "def f(bp):\n    for i in range(10000):\n        bp.gpio(3).high()\n        sleep(1400 * us)\n        bp.gpio(3).low()\n"
                   "        sleep(1400 * us)\n        bp.gpio(5).high()\n        sleep(1400 * us)\n    bp.gpio(4).high()\n", false))
        CHECK(r.y_forced >= 400 && g_rv_idles >= 400, "42 s: forced %u idles %u", (unsigned)r.y_forced, g_rv_idles);
    seq_run_free(&r);
    /* M1: a max_duration that runs out in finally: reset at its limit, expired */
    if (rv_run(&r, "def f(bp):\n    try:\n        bp.gpio(13).high(max_duration=20 * ms)\n        sleep(1 * ms)\n    finally:\n        sleep(2 * s)\n"
                   "        bp.gpio(4).high()\n", false)) {
        const char *m = strstr(r.result, "\"max_duration\":");
        CHECK(m && strstr(m, "\"expired\":true,\"at_run_end\":false") && r.md[0].reset_at - r.md[0].expiry < SEQ_TICKS_PER_S / 200u,
              "max_duration in finally: %.300s", m ? m : r.result);
    }
    seq_run_free(&r);
    /* M14: a print cut at 120 bytes in a two-byte character: the result stays UTF-8 */
    p = g_rv_src;
    p += sprintf(p, "def f(bp):\n    print(\"a");
    for (int k = 0; k < 70; k++) p += sprintf(p, "\xc3\xa9");
    p += sprintf(p, "\")\n    bp.gpio(3).high()\n");
    if (rv_run(&r, g_rv_src, false)) CHECK(utf8_ok(r.result) && strstr(r.result, "\"prints\":[{"), "print UTF-8: %s", r.result);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "review leak %u", g_alloc_live);
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("test_seq_split\n");
    test_frames();
    test_run();
    test_post_deferred();
    test_late();
    test_dac();
    test_power();
    test_can();
    test_adc();
    test_bus();
    test_sensor();
    test_schedule();
    test_require();
    test_trigger_mark();
    test_cap_plan();
    test_cap_run();
    test_cap_step();
    test_hard();
    test_print_hard();
    test_wait();
    test_loop_drift();
    test_one_timebase();
    test_loop_reads();
    test_uart_wait_hard();
    test_uart_detect();
    test_read();
    test_safety();
    test_fset_restore_pins();
    test_fset_conditions();
    test_fset_edges();
    test_stimulus();
    test_dac_stimulus();
    test_wake_steps();
    test_trip_no_yield();
    test_task_hard();
    test_timeline_plan();
    test_timeline_run();
    test_timeline_chain();
    test_timeline_guard();
    test_timeline_sim();
    test_safety_bench();
    test_async_timing();
    test_mon_lead();
    test_review_410();
    test_review_410_lows();
    test_cap_poll_room();
    if (fails) { printf("test_seq_split: %d of %d checks FAILED\n", fails, checks); return 1; }
    printf("test_seq_split: all %d checks passed\n", checks);
    return 0;
}
