#ifndef TIME_MATH_H
#define TIME_MATH_H
/*
 * time_math — the pure arithmetic of the firmware's two clocks (host-tested, test_time_math.c).
 *
 * time_us_64 is TIM2 at 1 MHz: a 32-bit count (wraps every 71.6 min) plus a high word the update
 * interrupt bumps. HAL_GetTick (ms) runs from the DWT cycle counter until TIM2 is up, then from
 * the same 64-bit microsecond clock, so a stretch nobody calls it (interrupts off, a long flash
 * burst) cannot lose time the way the 32-bit cycle counter does (a wrap every ~17 s at 250 MHz).
 */
#include <stdbool.h>
#include <stdint.h>

/* The 64-bit microsecond count from the high word, the 32-bit counter and the timer's update flag.
   A wrap whose interrupt has not run yet (PRIMASK set, or the ISR still pending) shows as a small
   `lo` with the flag set and the old `hi`: count it here, or the clock steps back 2^32 us. A flag
   set with `lo` high is a wrap that happened after the counter was read: `hi` is still right. */
static inline uint64_t time_ext_us64(uint32_t hi, uint32_t lo, bool update_pending)
{
    if (update_pending && lo < 0x80000000u) hi++;
    return ((uint64_t)hi << 32) | lo;
}

/* HAL ticks (ms, 32-bit, wraps after 49.7 days like any HAL tick) from the microsecond clock and
   the offset that made it continuous with the cycle-counter ticks it replaced. */
static inline uint32_t tick_ms_from_us(uint64_t us, uint32_t offset_ms)
{
    return (uint32_t)(us / 1000u) + offset_ms;
}

/* The offset for that switch: the tick the cycle counter reported at the moment `us` was read. */
static inline uint32_t tick_offset_ms(uint32_t tick_now, uint64_t us_now)
{
    return tick_now - (uint32_t)(us_now / 1000u);
}

/* The cycle-counter fallback (before TIM2 runs): the ms count advanced by the cycles since the
   last call. Exact only if called at least once per 2^32 cycles, which boot code always does. */
typedef struct {
    uint32_t last_cyc;   /* CYCCNT at the last call */
    uint32_t rem;        /* sub-ms cycle remainder */
    uint32_t ms;         /* milliseconds since the count started */
} dwt_tick_t;

static inline uint32_t dwt_tick_advance(dwt_tick_t *t, uint32_t now_cyc, uint32_t cyc_per_ms)
{
    /* The delta fits in 32 bits, but adding the previous fraction can carry. */
    uint64_t cycles = (uint64_t)t->rem + (uint32_t)(now_cyc - t->last_cyc);
    t->last_cyc = now_cyc;
    t->ms += (uint32_t)(cycles / cyc_per_ms);
    t->rem = (uint32_t)(cycles % cyc_per_ms);
    return t->ms;
}

#endif /* TIME_MATH_H */
