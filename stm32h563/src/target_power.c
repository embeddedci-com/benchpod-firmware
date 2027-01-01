/*
 * target_power.c — dual eFuse control via the TCA9554 power expander (0x22).
 *
 * Ported from the RP2350B target_power.c: same public API and scheduling
 * behaviour, but EN/V/FLT now live on expander pins instead of native GPIO.
 */
#include "link_stats.h"
#include "target_power.h"
#include "i2c_bus.h"
#include "tca9554.h"
#include "signal_engine.h"
#include "pico_compat.h"
#include "bp_log.h"
#include <stdio.h>

#define PWR_ADDR  I2C_ADDR_TCA9554_PWR

/* TCA9554 register indices (1 = input dir, 0 = output dir in CONFIG). */
#define TCA_REG_INPUT   0x00u
#define TCA_REG_OUTPUT  0x01u
#define TCA_REG_CONFIG  0x03u

typedef struct { uint8_t en, v, flt; } efuse_pins_t;

/* Index 0 = eFuse1 (internal), index 1 = eFuse2 (external). */
static const efuse_pins_t efuses[2] = {
    { 7, 6, 5 },   /* eFuse1: EN=P7, V=P6, FLT=P5 */
    { 0, 1, 2 },   /* eFuse2: EN=P0, V=P1, FLT=P2 */
};

/* The two EN pins (P7 = eF1, P0 = eF2) are the only outputs; V/FLT are inputs.
   CONFIG: 1 = input, 0 = output, so outputs get a 0 bit. */
#define PWR_EN_MASK   ((uint8_t)((1u << 7) | (1u << 0)))
#define PWR_CONFIG    ((uint8_t)~PWR_EN_MASK)   /* 0x7E: P7,P0 output; rest input */

static bool            enabled_state[2];
static bool            last_fault[2];        /* FLT confirmed (debounced) in poll, for edge detection */
static uint8_t         flt_run[2];           /* consecutive samples that read FLT asserted (stops at FLT_CONFIRM_SAMPLES) */
static uint8_t         flt_recheck[2];       /* samples until a held FLT is looked at again */

/* FLT counts only when it reads asserted on this many 10 ms samples in a row. A real trip holds
   FLT for the eFuse's whole fault and retry time (over 100 ms); measured on a digital v3r2 pod,
   FLT on eFuse 1 read asserted for single samples while its output stayed at 5.1 V with no load,
   during LA captures and the EMI build's Ethernet stream (pickup on the FLT line), and each one
   counted as a trip. */
#define FLT_CONFIRM_SAMPLES 3u
/* While FLT stays held but was called reverse-current blocking, look again this often (samples),
   so a real fault that follows (an overload while blocked) is still seen. */
#define FLT_RECHECK_SAMPLES 10u

static target_power_flt_check_fn flt_check;
static uint32_t reverse_blocks[2];

void target_power_set_flt_check(target_power_flt_check_fn fn) { flt_check = fn; }

uint32_t target_power_reverse_blocks(int efuse)
{
    return (efuse == 1 || efuse == 2) ? reverse_blocks[efuse - 1] : 0u;
}
static struct {
    bool            armed;
    bool            on;
    absolute_time_t at;
    uint16_t        retry_ms;    /* the OFF was due and its write failed: tried again after this long; 0 = not tried yet */
} pending[2];

/* A due OFF whose write failed is tried again until it lands: 10 ms, doubling up to 1 s. */
#define OFF_RETRY_MIN_MS 10u
#define OFF_RETRY_MAX_MS 1000u

/* Optional async change notification (cloud-agnostic; NULL until registered). */
static target_power_event_fn event_cb;

void target_power_set_event_cb(target_power_event_fn cb)
{
    event_cb = cb;
}

/* FLT is active-low: asserted when the pin reads 0. */
static bool flt_asserted(uint8_t in, int idx) { return ((in >> efuses[idx].flt) & 1u) == 0u; }

/* The FLT pin now, for the change notification.  Unreadable: the last confirmed state. */
static bool efuse_fault_now(int idx)
{
    uint8_t in = 0;
    if (tca9554_read_reg(PWR_ADDR, TCA_REG_INPUT, &in) != 0) return last_fault[idx];
    return flt_asserted(in, idx);
}

static int efuse_index(int efuse)
{
    if (efuse == 1) return 0;
    if (efuse == 2) return 1;
    return -1;
}

void target_power_init(void)
{
    for (int i = 0; i < 2; i++) {
        enabled_state[i] = false; last_fault[i] = false; flt_run[i] = 0; flt_recheck[i] = 0;
        pending[i].armed = false; pending[i].retry_ms = 0;
        reverse_blocks[i] = 0;
    }

    /* Glitch-free bring-up.  The TCA9554 powers up with ALL pins as inputs
       (high-Z) and the output latch = 0xFF, so from power-on until we run, the
       eFuse EN pins are undriven — a DUT rail can float on if the EN net isn't
       held low in hardware.  Minimise that: (1) main() calls us FIRST after the
       I2C bus is up; (2) write the WHOLE output register to the safe value (both
       EN latches = 0) in one unconditional write — not a read-modify-write of the
       0xFF default — so the OFF state can't depend on a correct read; then (3)
       switch the EN pins to outputs.  Order is critical: OUTPUT-latch-low BEFORE
       CONFIG-as-output, and if the latch write fails we must NOT enable the
       outputs (that would drive the 0xFF default HIGH = eFuse ON), so leave the
       pins as inputs (POR) and warn.
       NOTE: the pre-firmware POR window still needs a hardware pulldown on each
       EN net for full elimination — same as the U53 relay note in i2c_bus.c. */
    if (tca9554_write_reg(PWR_ADDR, TCA_REG_OUTPUT, 0x00) != 0) {
        LOG_W("[pwr] WARN: TCA9554@0x%02x output preset failed — leaving EN pins "
               "as inputs (both eFuses stay OFF)\n", PWR_ADDR);
        return;   /* do not enable outputs off a possibly-0xFF latch */
    }
    if (tca9554_write_reg(PWR_ADDR, TCA_REG_CONFIG, PWR_CONFIG) != 0) {
        LOG_W("[pwr] WARN: TCA9554@0x%02x config write failed\n", PWR_ADDR);
        return;
    }
    log_printf("[pwr] eFuse control via TCA9554@0x%02x (eF1 EN=P7, eF2 EN=P0), both OFF\n",
           PWR_ADDR);
}

static target_power_gate_fn enable_gate;
void target_power_set_gate(target_power_gate_fn fn) { enable_gate = fn; }
static bool hold_off;
void target_power_hold_off(bool hold) { hold_off = hold; }
bool target_power_blocked(int efuse) { return hold_off || (enable_gate && enable_gate(efuse)); }

/* A newer change reached the expander: an overdue OFF that still waits for its retry is over.  A
   change that is not due yet stays. */
static void retry_done(int idx)
{
    if (pending[idx].armed && pending[idx].retry_ms) pending[idx].armed = false;
}

int target_power_enable(int efuse, bool on)
{
    int idx = efuse_index(efuse);
    if (idx < 0) return -1;
    if (on && target_power_blocked(efuse)) return TARGET_POWER_BLOCKED;
    if (tca9554_write_pin(PWR_ADDR, efuses[idx].en, on) != 0) return -1;
    enabled_state[idx] = on;   /* the status LED shows it (status_led.h) */
    retry_done(idx);
    /* Notify only on a confirmed EN change (I2C write succeeded).  Report the
       current FLT alongside the new EN state. */
    if (event_cb) event_cb(efuse, on, efuse_fault_now(idx));
    return 0;
}

uint32_t g_supply_off_retries;
static bool notify_pending[2];   /* a sequence switched the eFuse: target_power_poll notifies */

bool target_power_pending(int efuse)
{
    const int idx = efuse_index(efuse);
    return idx >= 0 && pending[idx].armed;
}

void target_power_split_done(int efuse, bool on)
{
    const int idx = efuse_index(efuse);
    if (idx < 0) return;
    enabled_state[idx] = on;
    retry_done(idx);
    notify_pending[idx] = true;
    if (on && target_power_blocked(efuse)) {   /* the write went out before the block: off at the next poll */
        pending[idx].armed = true;
        pending[idx].on = false;
        pending[idx].retry_ms = 0;
        pending[idx].at = make_timeout_time_ms(0);
    }
}

void target_power_notify(int efuse)
{
    const int idx = efuse_index(efuse);
    if (idx >= 0) notify_pending[idx] = true;
}

int target_power_en_driven(int efuse)
{
    const int idx = efuse_index(efuse);
    uint8_t out = 0;
    if (idx < 0 || tca9554_read_reg(PWR_ADDR, TCA_REG_OUTPUT, &out) != 0) return -1;
    return (int)((out >> efuses[idx].en) & 1u);
}

int target_power_schedule(int efuse, bool on, uint32_t delay_ms)
{
    int idx = efuse_index(efuse);
    if (idx < 0) return -1;
    if (on && target_power_blocked(efuse)) return TARGET_POWER_BLOCKED;
    if (delay_ms == 0) {
        /* Cancel queued ON even if the immediate write fails. Preserve a
           scheduled shutdown until its replacement actually succeeds. */
        if (pending[idx].on) pending[idx].armed = false;
        int rc = target_power_enable(efuse, on);
        if (rc == 0) pending[idx].armed = false;
        return rc;
    }
    pending[idx].armed = true;
    pending[idx].on = on;
    pending[idx].retry_ms = 0;
    pending[idx].at = make_timeout_time_ms(delay_ms);
    return 0;
}

/* A scheduled change is due.  An OFF is a safety action: it stays armed until its write lands.  An ON
   that fails is dropped: switching a DUT on at some later moment would surprise whoever asked. */
static void run_due(int i)
{
    if (!pending[i].on) {
        const uint16_t was = pending[i].retry_ms;
        if (was) g_supply_off_retries++;
        if (target_power_enable(i + 1, false) == 0) {
            pending[i].armed = false;
            if (was) LOG_W("[pwr] eFuse %d: the delayed switch-off went through on a retry\n", i + 1);
            return;
        }
        if (!was) LOG_E("[pwr] eFuse %d: the delayed switch-off failed (I2C), trying again until it lands\n", i + 1);
        pending[i].retry_ms = !was ? OFF_RETRY_MIN_MS : was * 2u > OFF_RETRY_MAX_MS ? OFF_RETRY_MAX_MS : (uint16_t)(was * 2u);
        pending[i].at = make_timeout_time_ms(pending[i].retry_ms);
        return;
    }
    pending[i].armed = false;
    const int rc = target_power_enable(i + 1, true);
    if (rc != 0) LOG_W("[pwr] eFuse %d: the delayed switch-on %s\n", i + 1,
                       rc == TARGET_POWER_BLOCKED ? "was refused: the supply is blocked" : "failed (I2C): dropped");
}

/* Runs on the hw worker task, the only task that drives I2C1 (the net task reads the
   cached state through target_power_get_cached). */
void target_power_poll(void)
{
    for (int i = 0; i < 2; i++) {
        if (pending[i].armed && time_reached(pending[i].at)) run_due(i);
        if (notify_pending[i]) {
            notify_pending[i] = false;
            if (event_cb) event_cb(i + 1, enabled_state[i], efuse_fault_now(i));
        }
    }

    /* Sample FLT (active-low) every 10 ms and notify on a rising edge — there is
       no other periodic FLT sampling, so this is what makes a fault async.
       One read has both pins.  Not every worker pass: at 100 kHz it costs ~0.5 ms, which held the
       power_profile sampler (same bus, same task) to ~400 reads/s.  FLT stays asserted
       through the eFuse's ~110 ms auto-retry, so 10 ms sampling still sees every trip. */
    static uint64_t next_flt_us;
    uint64_t now_us = time_us_64();
    if (now_us < next_flt_us) return;
    next_flt_us = now_us + 10000u;
    uint8_t in = 0;
    if (tca9554_read_reg(PWR_ADDR, TCA_REG_INPUT, &in) != 0) return;   /* unknown: neither a fault nor the end of one */
    for (int i = 0; i < 2; i++) {
        bool confirming = false;   /* the sample that makes the run long enough */
        if (!flt_asserted(in, i)) flt_run[i] = 0;
        else if (flt_run[i] < FLT_CONFIRM_SAMPLES) confirming = ++flt_run[i] == FLT_CONFIRM_SAMPLES;
        bool flt = flt_run[i] >= FLT_CONFIRM_SAMPLES;
        /* Held, and not yet known to be a real fault: ask whether it is reverse-current blocking
           (on the confirming sample, then every FLT_RECHECK_SAMPLES while it stays held). */
        if (flt && !last_fault[i] && flt_check) {
            const bool look = confirming || flt_recheck[i] <= 1u;
            flt_recheck[i] = look ? FLT_RECHECK_SAMPLES : (uint8_t)(flt_recheck[i] - 1u);
            if (!look || !flt_check(i + 1)) {
                if (confirming) reverse_blocks[i]++;
                flt = false;
            }
        }
        if (flt && !last_fault[i] && event_cb)
            event_cb(i + 1, enabled_state[i], true);
        last_fault[i] = flt;
    }
}

/* in: the expander's input register, valid when read_ok. */
static void fill_status(int idx, bool read_ok, uint8_t in, target_power_status_t *out)
{
    out->enabled = enabled_state[idx];
    out->status_supported = true;
    out->read_ok = read_ok;
    out->valid = read_ok && ((in >> efuses[idx].v) & 1u);   /* active-high. On the TPS259470A pin 3 is AUXOFF, not power good:
                                   high once the INPUT is valid and the inrush is done; no output
                                   fault takes it low (datasheet 7.3.10) */
    /* fault: the confirmed one (held 30 ms, not reverse-current blocking); flt_pin: the pin now */
    out->flt_pin = read_ok && flt_asserted(in, idx);
    out->fault = last_fault[idx];
    out->reverse_blocks = reverse_blocks[idx];
}

int target_power_get_status(int efuse, target_power_status_t *out)
{
    const int idx = efuse_index(efuse);
    if (idx < 0 || !out) return -1;
    uint8_t in = 0;
    const bool ok = tca9554_read_reg(PWR_ADDR, TCA_REG_INPUT, &in) == 0;
    fill_status(idx, ok, in, out);
    return 0;
}

void target_power_get_status_all(target_power_status_t out[2])
{
    uint8_t in = 0;
    const bool ok = tca9554_read_reg(PWR_ADDR, TCA_REG_INPUT, &in) == 0;
    for (int i = 0; i < 2; i++) fill_status(i, ok, in, &out[i]);
}

int target_power_get_cached(int efuse, bool *enabled, bool *fault)
{
    int idx = efuse_index(efuse);
    if (idx < 0) return -1;
    /* Plain RAM reads — no I2C — so this is safe from the net task.  enabled_state is
       the last commanded EN (authoritative even when a disabled rail reads power-good
       low); last_fault is the FLT sampled by the most recent target_power_poll pass. */
    if (enabled) *enabled = enabled_state[idx];
    if (fault)   *fault   = last_fault[idx];
    return 0;
}
