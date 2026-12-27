/* ext_heat_hw.c — reads the two supply monitors and switches the external supply off (ext_heat.h).
   Runs on the hw worker, the only task that drives I2C1. */
#include "ext_heat.h"
#include "bp_log.h"
#include "board_caps.h"
#include "i2c_bus.h"
#include "ina238.h"
#include "target_power.h"
#include "stm32h5xx_hal.h"   /* HAL_GetTick */

static ext_heat_t s_heat;
static bool       s_on;        /* this board has the limit */
static uint32_t   s_next_ms;
static bool       s_have_5v;   /* the 5v half of this sample is read */
static int32_t    s_5v_ma;
static uint32_t   s_5v_at;     /* when it was read */
static int32_t    s_last_5v_ma, s_last_ext_ma;   /* the last pair that was read */

/* The two halves of a pair are read in two polls. Further apart than this (something held the worker)
   they are no pair: a load that moved from one supply to the other in between would count on both. */
#define EXT_HEAT_PAIR_MS 60u

/* 12 to 27 ms, changing: a load that switches at the sample rate must not show only its peaks, or
   only its lows. */
static uint32_t next_gap(void)
{
    static uint32_t r = 1u;
    r = r * 1664525u + 1013904223u;
    return EXT_HEAT_SAMPLE_MS - 8u + (r >> 16) % 16u;
}

static bool gate(int efuse) { return efuse == 2 && s_heat.blocked; }

void ext_heat_init(void)
{
    s_heat = (ext_heat_t){ 0 };
    s_have_5v = false;
    s_next_ms = HAL_GetTick();
    s_on = board_caps()->ext_heat && !ina_pod_present();
    target_power_set_gate(s_on ? gate : NULL);
    if (s_on) LOG_I("[pwr] first v3 layout: 5v and external together are limited to short peaks\n");
}

const ext_heat_t *ext_heat_get(void) { return s_on ? &s_heat : NULL; }

static void sample(int32_t i5v, int32_t iext, uint32_t now)
{
    const ext_heat_state_t before = s_heat.state;
    if (ext_heat_step(&s_heat, i5v, iext, now))
        LOG_W("[pwr] 5v and external together were over the board's heat limit too long: external off\n");
    if (s_heat.state != before) target_power_notify(2);
}

/* A monitor did not answer.  Over the limit at the last sample: the load is still there as far as we
   know, so the time counts and external goes off.  Under it: nothing is known, wait. */
static void unread(uint32_t now)
{
    s_have_5v = false;
    if (s_heat.over) sample(s_last_5v_ma, s_last_ext_ma, now);
    if (s_heat.blocked) (void)target_power_enable(2, false);
}

bool ext_heat_poll(void)
{
    if (!s_on) return false;
    const uint32_t now = HAL_GetTick();
    if (!s_have_5v && (int32_t)(now - s_next_ms) < 0) return false;

    bool on5 = false, onx = false;
    (void)target_power_get_cached(1, &on5, NULL);
    (void)target_power_get_cached(2, &onx, NULL);

    if (s_heat.blocked) {
        /* Off, and it stays off: again after a failed write, and when a running sequence's prepared
           expander write (it carries both supplies' bits) switched it back on. */
        s_have_5v = false;
        s_next_ms = now + next_gap();
        const int driven = onx ? 1 : target_power_en_driven(2);
        if (driven < 0 || (driven && target_power_enable(2, false) != 0)) {
            s_heat.last_ms = now;   /* still on, or nobody knows: no cooling yet */
            return true;
        }
        sample(0, 0, now);
        return true;
    }
    if (onx && s_heat.state == EXT_HEAT_OFF) {
        ext_heat_note_on(&s_heat);
        target_power_notify(2);
    }
    if (!on5 || !onx) {
        s_have_5v = false;
        s_next_ms = now + next_gap();
        sample(0, 0, now);
        return false;
    }
    int32_t ua = 0;
    if (!s_have_5v) {
        s_next_ms = now + next_gap();
        if (ina238_read_shunt_ua(I2C_ADDR_INA238_INTERNAL, &ua) != 0) { unread(now); return true; }
        s_5v_ma = ua / 1000;
        s_5v_at = now;
        s_have_5v = true;
        return true;
    }
    s_have_5v = false;
    if (now - s_5v_at > EXT_HEAT_PAIR_MS) {   /* both now, in one call: waiting again could go on forever */
        if (ina238_read_shunt_ua(I2C_ADDR_INA238_INTERNAL, &ua) != 0) { unread(now); return true; }
        s_5v_ma = ua / 1000;
    }
    if (ina238_read_shunt_ua(I2C_ADDR_INA238_EXTERNAL, &ua) != 0) { unread(now); return true; }
    s_last_5v_ma = s_5v_ma;
    s_last_ext_ma = ua / 1000;
    sample(s_5v_ma, ua / 1000, now);
    if (s_heat.blocked) (void)target_power_enable(2, false);
    return true;
}
