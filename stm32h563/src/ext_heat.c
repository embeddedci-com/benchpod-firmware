/* ext_heat.c — the 5v + external heat limit of the first v3 boards (pure, host-tested).  The
   hardware side is ext_heat_hw.c.  See ext_heat.h. */
#include "ext_heat.h"

#define USED_MAX  (EXT_HEAT_PEAK_MS * EXT_HEAT_RECOVER_DIV)

uint32_t ext_heat_load(int32_t i5v_ma, int32_t iext_ma)
{
    const int64_t a = i5v_ma, b = iext_ma;
    if (a < EXT_HEAT_MIN_5V_MA) return 0;
    if (b <= 0) return 0;
    return (uint32_t)((uint64_t)(4 * a * a + 5 * b * b) / (EXT_HEAT_LIMIT_A2 * 1000u));
}

bool ext_heat_step(ext_heat_t *s, int32_t i5v_ma, int32_t iext_ma, uint32_t now_ms)
{
    const uint32_t load = ext_heat_load(i5v_ma, iext_ma);
    if (!s->started) {
        s->started = true;
        s->last_ms = now_ms;
    }
    uint32_t dt = now_ms - s->last_ms;
    s->last_ms = now_ms;
    /* Smoothed over about a second, as the parts themselves are: a fast switching load counts with
       its average heat.  After a gap the old average says nothing. */
    s->avg = dt > EXT_HEAT_GAP_MS ? load : (s->avg * 7u + load) / 8u;
    const bool was = s->over;
    s->over = s->avg > 1000u;

    if (s->over) {
        s->over_ms = now_ms;
        if (dt > EXT_HEAT_GAP_MS && !was) dt = EXT_HEAT_GAP_MS;
        if (dt > EXT_HEAT_PEAK_MS) dt = EXT_HEAT_PEAK_MS;
        s->used += dt * EXT_HEAT_RECOVER_DIV;
        if (s->used > USED_MAX) s->used = USED_MAX;
    } else {
        s->used = s->used > dt ? s->used - dt : 0u;
        if (s->used == 0u) s->blocked = false;
    }

    if (s->over && s->used >= USED_MAX && !s->blocked) {
        s->blocked = true;
        s->state = EXT_HEAT_OFF;
        s->trips++;
        return true;
    }
    if (s->state != EXT_HEAT_OFF) {
        if (s->over && s->used >= EXT_HEAT_WARN_MS * EXT_HEAT_RECOVER_DIV) s->state = EXT_HEAT_WARNING;
        else if (!s->over && (uint32_t)(now_ms - s->over_ms) >= EXT_HEAT_WARN_HOLD_MS) s->state = EXT_HEAT_OK;
    }
    return false;
}

void ext_heat_note_on(ext_heat_t *s)
{
    if (!s->blocked && s->state == EXT_HEAT_OFF) s->state = EXT_HEAT_OK;
}

uint32_t ext_heat_retry_s(const ext_heat_t *s)
{
    return s->blocked ? (s->used + 999u) / 1000u : 0u;
}

const char *ext_heat_state_name(ext_heat_state_t st)
{
    return st == EXT_HEAT_WARNING ? "warning" : st == EXT_HEAT_OFF ? "off" : "ok";
}
