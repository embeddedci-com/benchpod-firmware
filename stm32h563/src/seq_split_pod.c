/* ============================================================================
 * seq_split_pod.c: the pod's split of a sequence step (seq_hooks_t.split_prep), before t0.
 *
 * Runs in the xip_seq image (it only parses and checks): xip_seq_mod.c installs it around prepare. Every
 * step of the program is tried, in order, on the LA pin table with the same checks and the same commits
 * as its handler (la_gpio_req_parse + la_pins_gpio_apply for gpio, la_pins_plan_step + la_step_args_ok for
 * la_step). The table is saved at the start of prepare and put back at the end, with its changed hook (the
 * 5 V pull rule) held off, so prepare changes nothing a later command reads; the executor's post step
 * commits each bounded step after its write (command_handler_sequence.c).
 *
 * The frame holds exactly the SPI frames the handler writes: GPIO_SET per changed pin in pin order
 * (la_pins_drive_mask), and for la_step the direction pin first, then GPIO_STEP (la_step_begin,
 * fpga_la_step). test_seq_split.c compares them with the handlers run on a fake FPGA.
 * ========================================================================== */
#include "seq_run.h"
#include "seq_split.h"
#include "seq_pod.h"
#include "la_pins.h"
#include "la_io.h"
#include "la_rate.h"
#include "board_caps.h"
#include "gw_caps.h"
#include "bp_errors.h"
#include "bp_json.h"
#include "cmd_opcodes.h"
#include "command_handler.h"            /* la_voltage_from_profile */
#include "command_handler_internal.h"   /* la_step_* */
#include "signal_engine.h"              /* signal_engine_fpga_version, dac_quad_* */
#include "i2c_bus.h"                    /* analog_path_get, adc_range_get */
#include "dac_quad.h"
#include "cal_data.h"                   /* dac_code16_for_volts */
#include "target_power.h"               /* target_power_pending */
#include "tca9554.h"
#include "supply.h"
#include "sensor_mgr.h"                 /* sm_seq_*: the sensor faults */
#include "sensor_def.h"                 /* SD_FAULT_* */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The table at the start of prepare, and the step train the plan has running. Resident RAM, one for both copies:
   prepare's (the seqp image) and a timeline's (seq_split_pod_t.c, the seqt image), which never run at once. */
typedef struct {
    la_pins_snap_t snap;
    bool     train;          /* a split train is running in the plan */
    uint8_t  la, dir_la, flags;
    uint64_t end_t;          /* body ticks when it ends */
    uint64_t shift;          /* how much later than planned chained trains made the steps after them */
    int8_t   path, ch;       /* dac_out: the analog path and DAC channel in the plan (-3: not read yet) */
    bool     dac_idle;       /* no DAC stream plays (after a dac_out with a level) */
    bool     alone;          /* planning a step alone: the table it runs on is not the plan's (a fault set's restore after
                                its action, safe_state after any body step), so a gpio step writes its pin even when the
                                plan's table already shows that state */
    int16_t  pwr_out;        /* target_power: the power expander's output register in the plan (-1: not read yet) */
    bool     pwr_bad;        /* a delayed change: the plan cannot follow the register */
    int64_t  path_t;         /* ticks: when the plan last moved the analog path (long before t0: before the run) */
    int8_t   spi, i2c;       /* the bus engine's session in the plan: -1 not read yet, 0 none, 1 open */
    bool     cs_held;        /* spi: CS held by an earlier spi.xfer(cs="hold") */
    int8_t   sens[SM_MAX_INST];   /* sensor faults: each instance's bus faults in the plan (SM_SEQ_*), -1 not read yet */
    int8_t   before[LA_PINS_COUNT + 1u];   /* each pin before the run: its level when a driven GPIO output, else -1 */
    void    *xmemo;          /* a timeline's push: its gpio requests as read (seq_tl_t.xmemo), NULL otherwise */
} seq_pod_plan_t;
#if defined(SEQ_SPLIT_POD_X)
extern seq_pod_plan_t seq_pod_plan;
#else
seq_pod_plan_t seq_pod_plan;
#endif

int seq_pod_pin_before(void *ctx, unsigned la)
{
    (void)ctx;
    return la >= 1u && la <= LA_PINS_COUNT ? seq_pod_plan.before[la] : -1;
}

void seq_pod_split_session(void *ctx, bool begin)
{
    (void)ctx;
    if (begin) {
        la_step_settle();     /* a train that ended but was not polled yet: as la_step_begin does */
        la_pins_snap_save(&seq_pod_plan.snap);
        for (unsigned p = 1; p <= LA_PINS_COUNT; p++)
            seq_pod_plan.before[p] = (int8_t)(la_pins_fn(p) == LA_FN_GPIO && la_pins_gpio(p) == LA_GPIO_OUTPUT ? (int)la_pins_level(p) : -1);
        la_pins_mute(true);
        seq_pod_plan.train = false;
        seq_pod_plan.shift = 0;
        seq_pod_plan.path = seq_pod_plan.ch = -3;
        seq_pod_plan.dac_idle = false;
        seq_pod_plan.pwr_out = -1;
        seq_pod_plan.pwr_bad = false;
        seq_pod_plan.path_t = INT64_MIN / 2;
        seq_pod_plan.spi = seq_pod_plan.i2c = -1;
        memset(seq_pod_plan.sens, -1, sizeof(seq_pod_plan.sens));
    } else {
        la_pins_snap_restore(&seq_pod_plan.snap);
        la_pins_mute(false);
    }
}

/* A refusal text from la_pins: its catalog code (when the text carries one) and the text. */
static int refuse(const char *err, char *code, size_t cc, char *why, size_t wc)
{
    bp_errcode_t c = BP_E_NONE;
    size_t n = 0;
    const bp_err_arg_t *a = bp_err_noted(err, &c, &n);
    if (a && c != BP_E_NONE) snprintf(code, cc, "BP%04u", (unsigned)c);
    snprintf(why, wc, "%s", err);
    return SEQ_SPLIT_REFUSE;
}

static int best(char *why, size_t wc, const char *m) { snprintf(why, wc, "%s", m); return SEQ_SPLIT_BEST; }

/* The plan's train ended before this step: put it away on the table, as the post step will. */
static bool reap_now(void);
static bool reap(uint8_t sec, uint64_t t)
{
    if (!seq_pod_plan.train || sec != SQ_SEC_BODY || t < seq_pod_plan.end_t) return false;
    return reap_now();
}
static bool reap_now(void)
{
    if ((seq_pod_plan.flags & 1u) && la_pins_fn(seq_pod_plan.la) == LA_FN_STEP) la_pins_release(seq_pod_plan.la);
    if ((seq_pod_plan.flags & 2u) && la_pins_fn(seq_pod_plan.dir_la) == LA_FN_STEP_DIR) la_pins_release(seq_pod_plan.dir_la);
    seq_pod_plan.train = false;
    return true;
}

#if defined(SEQ_SPLIT_POD_X)
/* A timeline's gpio requests as read, the last two: a pin toggled high, low, high reads each request once (reading
   JSON is most of a push's time on the pod). The table and the pulls are the plan's at each item: not kept. */
typedef struct { uint8_t len; bool trig; la_gpio_req_t req; char json[56]; } gpio_memo_t;
_Static_assert(2u * sizeof(gpio_memo_t) + 1u <= SEQ_TL_XMEMO_BYTES, "seq_tl_t.xmemo is too small");
static bool gpio_read(const char *json, la_gpio_req_t *req, bool *trig, char *err, size_t cap)
{
    gpio_memo_t *m = (gpio_memo_t *)seq_pod_plan.xmemo;   /* two entries, then the next one's index */
    const size_t n = seq_pod_plan.xmemo ? strlen(json) : 0u;
    if (n)
        for (unsigned i = 0; i < 2u; i++)
            if (m[i].len == n && !memcmp(m[i].json, json, n)) { *req = m[i].req; *trig = m[i].trig; return true; }
    if (!la_gpio_req_parse(json, req, err, cap)) return false;
    *trig = bp_json_flag(json, "trigger");
    if (n && n < sizeof(m->json)) {
        uint8_t *next = (uint8_t *)seq_pod_plan.xmemo + SEQ_TL_XMEMO_BYTES - 1u;
        gpio_memo_t *e = &m[(*next)++ & 1u];
        e->len = (uint8_t)n; e->trig = *trig; e->req = *req;
        memcpy(e->json, json, n);
    }
    return true;
}
#else
static bool gpio_read(const char *json, la_gpio_req_t *req, bool *trig, char *err, size_t cap)
{
    if (!la_gpio_req_parse(json, req, err, cap)) return false;
    *trig = bp_json_flag(json, "trigger");
    return true;
}
#endif

static int prep_gpio(const char *json, bool reaped, seq_frame_t *f, char *code, size_t cc, char *why, size_t wc)
{
    char err[LA_PINS_ERR_MAX];
    la_gpio_req_t req;
    bool trig;
    if (!gpio_read(json, &req, &trig, err, sizeof(err))) return refuse(err, code, cc, why, wc);
    if (req.all || req.n != 1) return best(why, wc, "only one pin per step runs bounded");
    const unsigned la = req.las[0];
    const int io = la_io_get_mv();
    pull_str_t s0 = PULL_STR_NONE, s1 = PULL_STR_NONE;
    const bool p0 = board_caps()->la_5v && la_pins_pull_auto(la, io, &s0);
    uint16_t changed = 0, affected = 0;
    if (!la_pins_gpio_apply(&req, la_pull_mask_now(), &changed, &affected, err, sizeof(err))) return refuse(err, code, cc, why, wc);
    if (seq_pod_plan.alone && (req.has_mode || req.has_level)) changed |= (uint16_t)(1u << (la - 1u));
    const bool p1 = board_caps()->la_5v && la_pins_pull_auto(la, io, &s1);
    if (p0 != p1 || s0 != s1) return best(why, wc, "the step changes the pin's pull-up (5 V mode)");
    memset(f, 0, sizeof(*f));
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_FPGA;
    if (trig) f->flags |= SEQ_FF_TRIGGER;
    for (unsigned p = 1; p <= LA_PINS_COUNT; p++) {   /* la_pins_drive_mask's order */
        if (!(changed & (1u << (p - 1u)))) continue;
        const uint8_t fr[3] = { CMD_GPIO_SET, (uint8_t)(p - 1u), (uint8_t)la_pins_drive(p) };
        if (!seq_frame_add(f, fr, 3)) return best(why, wc, "too many pins");
    }
    const uint8_t po[SEQ_PO_GPIO_LEN] = { SEQ_PO_GPIO, (uint8_t)changed, (uint8_t)((changed >> 8) | (reaped ? 0x80u : 0u)),
                                          (uint8_t)(req.has_mode ? 1u + (unsigned)req.mode : 0u),
                                          (uint8_t)(req.has_level ? 1u + req.level : 0u) };
    return seq_frame_post(f, po, sizeof(po)) ? SEQ_SPLIT_BOUNDED : best(why, wc, "too many pins");
}

static int prep_step(const char *json, uint64_t t, bool reaped, seq_frame_t *f, char *code, size_t cc, char *why, size_t wc)
{
    char v[16], err[LA_PINS_ERR_MAX];
    uint32_t steps = 0, us = 0, dir_la = 0;
    unsigned la = 0;
    const bool trig = bp_json_flag(json, "trigger");
    if (!bp_json_get(json, "la", v, sizeof(v))) return refuse("missing la", code, cc, why, wc);
    la = (unsigned)atoi(v);
    if (!bp_json_get(json, "steps", v, sizeof(v)) || !la_step_parse_u32(v, &steps)) return refuse("invalid steps", code, cc, why, wc);
    if (!bp_json_get(json, "delay_us", v, sizeof(v)) || !la_step_parse_u32(v, &us)) return refuse("invalid delay_us", code, cc, why, wc);
    bool dir = false;
    if (bp_json_get(json, "dir_la", v, sizeof(v))) {
        dir_la = (uint32_t)atoi(v);
        if (bp_json_get(json, "direction", v, sizeof(v))) dir = atoi(v) != 0;
    }
    la_step_plan_t plan;
    if (!la_pins_plan_step(la, dir_la, &plan, err, sizeof(err))) return refuse(err, code, cc, why, wc);
    /* trigger_out may pulse 1 us (the stepper's shortest half-phase); the la_step command keeps its 4 us floor */
    if (trig ? (steps != 1u || us < 1u || us > LA_STEP_MAX_DELAY_US) : !la_step_args_ok(steps, us, err, sizeof(err)))
        return refuse(trig ? "trigger_out: pulse must be 1 us to 65.535 ms" : err, code, cc, why, wc);
    if (!seq_pod_plan.train && la_step_running()) return best(why, wc, "a step train started before the run may still be running");
    char pol[8] = "";
    const bool low = bp_json_get(json, "polarity", pol, sizeof(pol)) && !strcmp(pol, "low");
    if (low && !(la_pins_fn(la) == LA_FN_GPIO && la_pins_gpio(la) == LA_GPIO_OUTPUT && la_pins_level(la) == 1))
        return refuse("trigger_out with polarity=\"low\" needs the pin driven high first (gpio high)", code, cc, why, wc);
    memset(f, 0, sizeof(*f));
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_FPGA;
    if (trig) f->flags |= SEQ_FF_TRIGGER;
    if (dir_la) {
        const uint8_t fr[3] = { CMD_GPIO_SET, (uint8_t)(dir_la - 1u), dir ? 1u : 0u };
        (void)seq_frame_add(f, fr, 3);
        f->eff = 1;
    }
    const uint16_t w = step_delay_wire(us, signal_engine_fpga_version());
    const uint8_t fr[6] = { CMD_GPIO_STEP, (uint8_t)(la - 1u), (uint8_t)steps, (uint8_t)(steps >> 8), (uint8_t)w, (uint8_t)(w >> 8) };
    (void)seq_frame_add(f, fr, 6);
    const uint64_t train_ns = (uint64_t)steps * 2u * us * 1000u;
    f->dur_ns = train_ns > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)train_ns;
    if (low) f->extra_us = (uint16_t)us;
    const uint8_t fl = (uint8_t)((plan.claim_step ? 1u : 0u) | (plan.claim_dir ? 2u : 0u) | (dir ? 4u : 0u) | (reaped ? 0x80u : 0u));
    const uint32_t train_us = (uint32_t)((train_ns + 999u) / 1000u > 0xFFFFFFFFull ? 0xFFFFFFFFull : (train_ns + 999u) / 1000u);
    const uint8_t po[SEQ_PO_STEP_LEN] = { SEQ_PO_STEP, (uint8_t)la, (uint8_t)dir_la, fl, (uint8_t)train_us, (uint8_t)(train_us >> 8),
                                          (uint8_t)(train_us >> 16), (uint8_t)(train_us >> 24) };
    (void)seq_frame_post(f, po, sizeof(po));
    /* the plan: what la_step_begin records */
    if (dir_la && !plan.claim_dir) la_pins_set_level(dir_la, dir ? 1u : 0u);
    uint8_t p = (uint8_t)la, d = (uint8_t)dir_la;
    if (plan.claim_step) la_pins_claim(LA_FN_STEP, LA_GPIO_NONE, 0, &p, 1);
    if (plan.claim_dir) la_pins_claim(LA_FN_STEP_DIR, LA_GPIO_NONE, 0, &d, 1);
    seq_pod_plan.train = true;
    seq_pod_plan.la = p; seq_pod_plan.dir_la = d; seq_pod_plan.flags = fl;
    seq_pod_plan.end_t = t + train_ns / SEQ_NS_PER_TICK - (uint64_t)f->extra_us * (SEQ_TICKS_PER_S / 1000000ull);
    return SEQ_SPLIT_BOUNDED;
}

/* The analog path before the run, and when it last moved: a route set less than 20 ms before prepare still
   settles at the body's start (t0 comes later still: the plan errs on the safe side). */
static void path_known(void)
{
    if (seq_pod_plan.path != -3) return;
    seq_pod_plan.path = (int8_t)analog_path_get();
    seq_pod_plan.ch = (int8_t)dac_quad_channel();
    const uint32_t left = analog_path_settle_ms();
    if (left) seq_pod_plan.path_t = ((int64_t)left - (int64_t)ADC_ROUTE_SETTLE_MS) * (int64_t)(SEQ_TICKS_PER_S / 1000u);
}

/* dac_out with a level (handle_dac_out -> dac_set_constant16 -> dac_quad_hold): one DAC_CTRL frame when the
   path is already routed (the handler's analog_path_set changes nothing then), no stream plays and the board
   has the DAC8554. Any other dac_out runs best effort: it moves relays over I2C first. */
static int prep_dac(const char *json, uint64_t t, seq_frame_t *f, char *code, size_t cc, char *why, size_t wc)
{
    char name[16] = "", vs[24] = "";
    analog_path_t p;
    if (!bp_json_get(json, "path", name, sizeof(name))) return refuse("missing path", code, cc, why, wc);
    if (analog_path_from_name(name, &p) != 0) return refuse("unknown path", code, cc, why, wc);
    const int ch = p == ANALOG_PATH_DAC_3V3 ? 0 : (p == ANALOG_PATH_DAC_5V || p == ANALOG_PATH_CAL1) ? 1 : p == ANALOG_PATH_DAC_12V ? 2 : -1;
    if (ch < 0 && p != ANALOG_PATH_OFF) return refuse("path must be 3v3|5v|12v|cal1|off", code, cc, why, wc);
    path_known();
    const bool routed = seq_pod_plan.path == (int8_t)p && seq_pod_plan.ch == (int8_t)dac_quad_path_channel(p);
    const bool idle = seq_pod_plan.dac_idle;
    if (seq_pod_plan.path != (int8_t)p) seq_pod_plan.path_t = (int64_t)t;
    seq_pod_plan.path = (int8_t)p;                       /* after the step, whatever its level */
    seq_pod_plan.ch = (int8_t)dac_quad_path_channel(p);
    const bool has_v = ch >= 0 && bp_json_get(json, "v", vs, sizeof(vs)) && vs[0] && strcmp(vs, "null");
    if (!has_v) return best(why, wc, "dac_output without a level only routes the output");
    seq_pod_plan.dac_idle = true;                        /* dac_quad_hold stops a stream first */
    switch (dac_quad_hold_ready(idle)) {
    case 0: break;
    case 1: return best(why, wc, "this analog module or gateware sets a level as a one-sample waveform");
    case 2: return best(why, wc, "the analog module is off");
    default: return best(why, wc, "a DAC waveform plays: the step stops it first");
    }
    if (!routed) return best(why, wc, "the step routes the output first (relays over I2C); route it with an earlier dac_output");
    const uint16_t c16 = dac_code16_for_volts(ch, (float)atof(vs));
    const char *low = dac_quad_low_check_hold(adc_range_get() == ADC_RANGE_LOW, ch, c16);
    if (low) return refuse(low, code, cc, why, wc);
    memset(f, 0, sizeof(*f));
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_FPGA;
    f->flags = SEQ_FF_DAC;
    uint8_t fr[DAC_QUAD_FRAME_LEN];
    dac_quad_ctrl_frame(0x02u, dac_quad_ctrl(ch), c16, fr);
    (void)seq_frame_add(f, fr, sizeof(fr));
    const uint8_t po[SEQ_PO_DAC_LEN] = { SEQ_PO_DAC, (uint8_t)ch, (uint8_t)c16, (uint8_t)(c16 >> 8) };
    (void)seq_frame_post(f, po, sizeof(po));
    return SEQ_SPLIT_BOUNDED;
}

/* A stimulus on a DAC output (5c-2b), {"cmd":"dac_stim","path":...} from prepare: its start frame (seq_dacstim_start, the
   rate's bytes filled in by the third part), on the channel the plan has the path routed to, with the stream's low-range
   rule. Refusals: code "target" or "engine_busy". From here the plan has a stream playing (a later dac_out stops it first). */
static int prep_dacstim(const char *json, seq_frame_t *f, char *code, size_t cc, char *why, size_t wc)
{
    char name[16] = "";
    analog_path_t p;
    snprintf(code, cc, "target");
    if (!bp_json_get(json, "path", name, sizeof(name)) || analog_path_from_name(name, &p) != 0) { snprintf(why, wc, "unknown DAC output"); return SEQ_SPLIT_REFUSE; }
    const int ch = p == ANALOG_PATH_DAC_3V3 ? 0 : (p == ANALOG_PATH_DAC_5V || p == ANALOG_PATH_CAL1) ? 1 : p == ANALOG_PATH_DAC_12V ? 2 : -1;
    if (ch < 0) { snprintf(why, wc, "a stimulus plays on 3v3, 5v, 12v or cal1"); return SEQ_SPLIT_REFUSE; }
    switch (dac_quad_hold_ready(true)) {
    case 0: break;
    case 2: snprintf(why, wc, "the analog module is off"); return SEQ_SPLIT_REFUSE;
    default: snprintf(why, wc, "a stimulus on a DAC output needs the analog v3r2 module (DAC8554) and gateware 49 or later"); return SEQ_SPLIT_REFUSE;
    }
    path_known();
    if (seq_pod_plan.path != (int8_t)p || seq_pod_plan.ch != (int8_t)dac_quad_path_channel(p)) {
        snprintf(why, wc, "%s is not routed before the stimulus: set a level first, bp.dac_output(\"%s\", 0), in prepare() or before the run", name, name);
        return SEQ_SPLIT_REFUSE;
    }
    const char *low = dac_quad_low_check_stream(adc_range_get() == ADC_RANGE_LOW, ch);
    if (low) { snprintf(why, wc, "%s", low); return SEQ_SPLIT_REFUSE; }
    seq_pod_plan.dac_idle = false;
    seq_dacstim_start(f, (unsigned)ch, 0, 0, 0);
    code[0] = '\0';
    return SEQ_SPLIT_BOUNDED;
}

/* adc_read without a range (f: the static split). The handler routes the source (relays over I2C) and waits
   20 ms before its capture: bounded only when the plan has had the source routed for that long already (the
   state before the run, or an earlier dac_output to cal1), so routing it again changes nothing. The frame is
   the handler's capture command; the capture is armed just before the window and read back after it. */
static int prep_adc(const char *json, uint64_t t, seq_frame_t *f, char *why, size_t wc)
{
    char name[16] = "ext";
    analog_path_t p;
    if (!bp_json_get(json, "source", name, sizeof(name)) || !strcmp(name, "null")) strcpy(name, "ext");
    if (analog_path_from_name(name, &p) != 0) return best(why, wc, "unknown source");
    path_known();
    if (seq_pod_plan.path != (int8_t)p) return best(why, wc, "the step routes the input first (relays over I2C, then 20 ms to settle)");
    if ((int64_t)t - seq_pod_plan.path_t < (int64_t)((uint64_t)SEQ_ADC_SETTLE_NS * SEQ_TICKS_PER_S / 1000000000ull))
        return best(why, wc, "the input was routed less than 20 ms before");
    uint8_t fr[12];
    const unsigned n = adc_seq_frame(fr);
    if (!n) return best(why, wc, "the analog module is off");
    const uint8_t fl = f->flags, ex = (uint8_t)f->extra_us;
    const uint32_t dur = f->dur_ns;
    memset(f, 0, sizeof(*f));
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_ADC;
    f->flags = fl;
    f->extra_us = ex;
    f->dur_ns = dur;
    memcpy(f->b, fr, n);
    f->len = (uint8_t)n;
    const uint8_t po[SEQ_PO_ADC_LEN] = { SEQ_PO_ADC, (uint8_t)p };
    return seq_frame_post(f, po, sizeof(po)) ? SEQ_SPLIT_BOUNDED : best(why, wc, "the frame does not fit");
}

/* The bus engine's sessions through the plan: spi_start / i2c_start open one (a failure fails the run anyway),
   spi_stop / i2c_stop and fpga_image end them (the engine is one: opening one ends the other). spi.xfer and
   i2c.write: bounded with the session open and, for SPI, CS not held by an earlier spi.xfer(cs="hold"). */
static void bus_known(void)
{
    if (seq_pod_plan.spi < 0) { seq_pod_plan.spi = fpga_spi_armed() ? 1 : 0; seq_pod_plan.i2c = fpga_i2c_armed() ? 1 : 0; seq_pod_plan.cs_held = spi_seq_cs_held(); }
}
static int prep_bus(const char *verb, const char *json, seq_frame_t *f, char *why, size_t wc)
{
    bus_known();
    if (!strcmp(verb, "spi_start") || !strcmp(verb, "i2c_start")) { seq_pod_plan.spi = verb[0] == 's'; seq_pod_plan.i2c = !seq_pod_plan.spi; seq_pod_plan.cs_held = false; return SEQ_SPLIT_BEST; }
    if (strcmp(verb, "spi_xfer") && strcmp(verb, "i2c_xfer")) { seq_pod_plan.spi = seq_pod_plan.i2c = 0; seq_pod_plan.cs_held = false; return SEQ_SPLIT_BEST; }   /* stops, fpga_image */
    const bool spi = verb[0] == 's';
    if (spi) {
        char cs[12] = "release";
        (void)bp_json_get(json, "cs", cs, sizeof(cs));
        const bool held = seq_pod_plan.cs_held;
        seq_pod_plan.cs_held = seq_pod_plan.spi && !strcmp(cs, "hold");
        if (!seq_pod_plan.spi) return best(why, wc, "no SPI session in the plan");
        if (held) return best(why, wc, "CS is held by an earlier spi.xfer");
    } else if (!seq_pod_plan.i2c) return best(why, wc, "no I2C session in the plan");
    if (!f->len) return SEQ_SPLIT_BEST;   /* only followed (the static split ran it best effort) */
    /* the feed frame: [n][SWD_FEED][count][0][bytes] */
    const uint8_t *fd = spi ? f->b + 3 : f->b;
    const unsigned cnt = fd[2];
    const unsigned nw = spi ? cnt : (cnt - 4u) / 2u;
    if (spi) { const uint32_t hz = spi_seq_hz(); if (hz) f->dur_ns = (uint32_t)((uint64_t)cnt * 8u * 1000000000ull / hz) + 1000u; }
    else {
        const unsigned half = i2c_seq_half();   /* FPGA clocks a half bit */
        if (half) {
            f->dur_ns = (4u + 9u * (nw + 1u)) * 2u * half * 1000u / 24u + 1000u;
            f->extra_us = (uint16_t)((2u * half + 12u) / 24u);   /* the START condition: two half bits */
        }
    }
    const uint8_t po[SEQ_PO_BUS_LEN] = { spi ? SEQ_PO_SPI : SEQ_PO_I2C, (uint8_t)nw };
    return seq_frame_post(f, po, sizeof(po)) ? SEQ_SPLIT_BOUNDED : best(why, wc, "the frame does not fit");
}

/* target_power now on 5v or external (f arrives with the static split: [addr][0x01][value]). The handler's
   tca9554_write_pin reads the power expander's output register and writes it back with the eFuse's EN bit
   changed (eFuse 1: P7, eFuse 2: P0). The register is read here once and followed through the program (only
   target_power writes it), so the frame is exactly that write. A delayed change still pending would land in
   the middle of the run: best effort then. */
static int prep_power(const char *json, seq_frame_t *f, char *why, size_t wc)
{
    char sup[12], en[8], dl[12];
    supply_t sp;
    if (!bp_json_get(json, "supply", sup, sizeof(sup)) || supply_resolve(sup, NULL, false, &sp) != SUPPLY_REQ_OK || supply_is_j1(sp) ||
        !bp_json_get(json, "enabled", en, sizeof(en)) || (strcmp(en, "true") && strcmp(en, "false")))
        return best(why, wc, "only the 5v and external supplies run bounded");
    if (bp_json_get(json, "delay_ms", dl, sizeof(dl)) && strtoul(dl, NULL, 0) > 0) seq_pod_plan.pwr_bad = true;   /* lands at a time of its own */
    if (seq_pod_plan.pwr_bad || target_power_pending(1) || target_power_pending(2)) {
        seq_pod_plan.pwr_bad = true;
        return best(why, wc, "a delayed power change is pending");
    }
    const int efuse = supply_efuse(sp);
    if (seq_pod_plan.pwr_out < 0) {
        uint8_t out = 0;
        if (tca9554_read_reg(I2C_ADDR_TCA9554_PWR, 0x01u, &out) != 0) return best(why, wc, "the power expander did not answer");
        seq_pod_plan.pwr_out = out;
    }
    const uint8_t bit = efuse == 1 ? 0x80u : 0x01u;
    const bool on = !strcmp(en, "true");
    if (on && target_power_blocked(efuse)) return best(why, wc, "the supply is blocked");   /* the handler refuses it */
    seq_pod_plan.pwr_out = (int16_t)(on ? (seq_pod_plan.pwr_out | bit) : (seq_pod_plan.pwr_out & (uint8_t)~bit));
    f->b[3] = (uint8_t)seq_pod_plan.pwr_out;
    const uint8_t po[SEQ_PO_POWER_LEN] = { SEQ_PO_POWER, (uint8_t)efuse, on ? 1u : 0u };
    return seq_frame_post(f, po, sizeof(po)) ? SEQ_SPLIT_BOUNDED : best(why, wc, "the frame does not fit");
}

/* sensor_fault no_response / bus_stuck and sensor_fault_clear on a running I2C or SPI emulation (f: the static
   split): the one write the handler makes (regs_config: I2C_CONFIG or SPIT_CONFIG with the mute and bus-stuck
   flags), for the instance's bus faults followed through the plan. Read once per instance, then followed; any
   other sensor step makes prepare stop asking (SQ_UNK_SENSOR). A fault with a duration (bus_stuck always has
   one) ends at the manager's poll, so the plan stops following that instance after it. */
static int prep_sensor(const char *verb, const char *json, seq_frame_t *f, char *code, size_t cc, char *why, size_t wc)
{
#if defined(SEQ_SPLIT_POD_X)
    (void)verb; (void)json; (void)f; (void)code; (void)cc;
    return best(why, wc, "sensor faults run best effort on a timeline");
#else
    char inst[SM_NAME_MAX + 2] = "", ty[16] = "", ds[24] = "";
    const bool clear = verb[12] != '\0';
    uint8_t slot = 0, st = 0;
    bool i2c = false;
    if (!bp_json_get(json, "instance", inst, sizeof(inst)) || sm_seq_fault_state(inst, &slot, &st, &i2c) != 0)
        return best(why, wc, "not a running I2C or SPI sensor emulation");
    if (seq_pod_plan.sens[slot] >= 0) st = (uint8_t)seq_pod_plan.sens[slot];
    seq_pod_plan.sens[slot] = SM_SEQ_OTHER;   /* unless the step below is bounded */
    uint8_t type = SD_FAULT_NONE;
    double dur = -1.0;
    if (!clear) {
        (void)bp_json_get(json, "type", ty, sizeof(ty));
        type = !strcmp(ty, "no_response") ? SD_FAULT_NO_RESPONSE : SD_FAULT_BUS_STUCK;
        if (type == SD_FAULT_BUS_STUCK && !i2c) return best(why, wc, "bus_stuck applies to I2C sensors");
        if (bp_json_get(json, "duration_s", ds, sizeof(ds)) && ds[0] && strcmp(ds, "null")) dur = atof(ds);
        if (type == SD_FAULT_BUS_STUCK && (dur < 0 || dur > 1.0)) {   /* the handler's check (sensor_stim.c), no catalog code */
            (void)code; (void)cc;
            snprintf(why, wc, "invalid fault: bus_stuck lasts at most 1 s ('duration_s')");
            return SEQ_SPLIT_REFUSE;
        }
    }
    if (st & SM_SEQ_OTHER) return best(why, wc, "other faults are on (or end by themselves, or the stimulus switches them): they change at the manager's update");
    const uint8_t nst = clear ? 0u : (uint8_t)(st | (type == SD_FAULT_NO_RESPONSE ? SM_SEQ_MUTE : SM_SEQ_STUCK));
    uint8_t fr[9];
    const unsigned n = sm_seq_config_frame(slot, nst, fr);
    if (!n) return best(why, wc, "the emulation has no config write");
    seq_pod_plan.sens[slot] = dur >= 0 || type == SD_FAULT_BUS_STUCK ? (int8_t)SM_SEQ_OTHER : (int8_t)nst;
    const uint32_t dus = dur > 0 ? (uint32_t)(dur * 1e6 + 0.5) : 0u;
    const uint8_t fl = f->flags;
    memset(f, 0, sizeof(*f));
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_FPGA;
    f->flags = fl;
    (void)seq_frame_add(f, fr, n);
    const uint8_t po[SEQ_PO_SENSOR_LEN] = { SEQ_PO_SENSOR, slot, type, (uint8_t)dus, (uint8_t)(dus >> 8), (uint8_t)(dus >> 16), (uint8_t)(dus >> 24) };
    return seq_frame_post(f, po, sizeof(po)) ? SEQ_SPLIT_BOUNDED : best(why, wc, "the frame does not fit");
#endif
}

int seq_pod_split_prep(void *ctx, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t cc,
                       char *why, size_t wc)
{
    (void)ctx;
    code[0] = why[0] = '\0';
    if (sec & SEQ_SEC_ALONE) {   /* the pin table and the analog path as they were after it */
        la_pins_snap_t k;
        la_pins_snap_save(&k);
        path_known();
        const int8_t path = seq_pod_plan.path, ch = seq_pod_plan.ch;
        const bool idle = seq_pod_plan.dac_idle;
        const int64_t path_t = seq_pod_plan.path_t;
        analog_path_t p;
        char name[16];
        if ((sec & SEQ_SEC_MD) && bp_json_get(json, "path", name, sizeof(name)) && analog_path_from_name(name, &p) == 0) {
            seq_pod_plan.path = (int8_t)p;   /* the step that set the level routed it */
            seq_pod_plan.ch = (int8_t)dac_quad_path_channel(p);
            seq_pod_plan.dac_idle = true;
        }
        seq_pod_plan.alone = true;
        const int rc = seq_pod_split_prep(ctx, json, (uint8_t)(sec & ~(SEQ_SEC_ALONE | SEQ_SEC_MD)), t, f, code, cc, why, wc);
        seq_pod_plan.alone = false;
        la_pins_snap_restore(&k);
        seq_pod_plan.path = path; seq_pod_plan.ch = ch; seq_pod_plan.dac_idle = idle; seq_pod_plan.path_t = path_t;
        return rc;
    }
    char verb[24];
    if (!strncmp(json, "{\"cmd\":\"", 8)) {   /* cmd first (a timeline's requests, prepare's): no search */
        size_t n = 0;
        while (json[8 + n] && json[8 + n] != '"' && n + 1u < sizeof(verb)) { verb[n] = json[8 + n]; n++; }
        verb[n] = 0;
        if (json[8 + n] != '"') return SEQ_SPLIT_BEST;
    } else if (!bp_json_get(json, "cmd", verb, sizeof(verb))) return SEQ_SPLIT_BEST;
    if (!strcmp(verb, "dac_out")) return prep_dac(json, t, f, code, cc, why, wc);
    if (!strcmp(verb, "dac_stim")) return prep_dacstim(json, f, code, cc, why, wc);
    if (!strcmp(verb, "adc_read")) return prep_adc(json, t, f, why, wc);
    static const char *const bus[] = { "spi_xfer", "i2c_xfer", "spi_start", "i2c_start", "spi_stop", "i2c_stop", "fpga_image", 0 };
    for (const char *const *v = bus; *v; v++) if (!strcmp(*v, verb)) return prep_bus(verb, json, f, why, wc);
    if (!strcmp(verb, "target_power")) return prep_power(json, f, why, wc);
    if (!strcmp(verb, "can_write")) return SEQ_SPLIT_BOUNDED;   /* resolved against the bus at the step */
    if (!strncmp(verb, "sensor_fault", 12)) return prep_sensor(verb, json, f, code, cc, why, wc);
    /* the handlers' require_la_voltage: the profile's voltage now (what the first LA step would take) */
    if (!la_voltage_from_profile()) {
        snprintf(code, cc, "BP%04u", (unsigned)BP_E_LA_VOLTAGE_NOT_SET);
        snprintf(why, wc, "the I/O voltage is not set");
        return SEQ_SPLIT_REFUSE;
    }
    if (!strcmp(json, "{\"cmd\":\"gpio\"}")) return gw_caps()->gpio_get ? SEQ_SPLIT_BOUNDED : best(why, wc, "the gateware has no GPIO_GET");   /* gpio.read */
    const bool chained = (sec & SEQ_SEC_CHAINED) != 0;
    sec &= (uint8_t)~SEQ_SEC_CHAINED;
    t += seq_pod_plan.shift;
    bool reaped;
    if (chained && seq_pod_plan.train && !strcmp(verb, "la_step")) {
        /* schedule() starts it after the train before it (+ the guard): that train has ended */
        const uint64_t start = seq_pod_plan.end_t + (uint64_t)SEQ_GUARD_NS * SEQ_TICKS_PER_S / 1000000000ull;
        if (start > t) { seq_pod_plan.shift += start - t; t = start; }
        reaped = reap_now();
    } else reaped = reap(sec, t);
    if (!strcmp(verb, "gpio")) return prep_gpio(json, reaped, f, code, cc, why, wc);
    if (!strcmp(verb, "la_step")) return prep_step(json, t, reaped, f, code, cc, why, wc);
    return SEQ_SPLIT_BEST;
}

#if defined(SEQ_SPLIT_POD_X)
/* A timeline's plan around a push (seq_tl.h SEQ_TL_PLAN_*): the plan after the queued items is kept in the
   timeline (the pin table as planned and this plan state), the live table restored after each push. */
_Static_assert(sizeof(seq_pod_plan_t) + sizeof(la_pins_snap_t) <= SEQ_TL_PLAN_BYTES, "seq_tl_t.plan is too small");
void seq_pod_tl_plan(seq_tl_t *tl, int op)
{
    if (op == SEQ_TL_PLAN_END) {
        la_pins_snap_t k;
        la_pins_snap_save(&k);   /* the table as planned */
        memcpy(tl->plan, &seq_pod_plan, sizeof(seq_pod_plan));
        memcpy(tl->plan + sizeof(seq_pod_plan), &k, sizeof(k));
        tl->plan_valid = true;
        seq_pod_plan.xmemo = NULL;
        seq_pod_split_session(NULL, false);
        return;
    }
    seq_pod_split_session(NULL, true);   /* the live table saved, the plan reset */
    if (op == SEQ_TL_PLAN_BEGIN && tl->plan_valid) {   /* go on from the queued items' plan */
        la_pins_snap_t live = seq_pod_plan.snap, k;
        memcpy(&seq_pod_plan, tl->plan, sizeof(seq_pod_plan));
        memcpy(&k, tl->plan + sizeof(seq_pod_plan), sizeof(k));
        seq_pod_plan.snap = live;
        la_pins_snap_restore(&k);
    }
    seq_pod_plan.xmemo = tl->xmemo;
}
#endif
