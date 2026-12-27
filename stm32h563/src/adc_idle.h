#ifndef ADC_IDLE_H
#define ADC_IDLE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "cmd_opcodes.h"

/*
 * adc_idle: how fast the free-running ADC converts while no capture runs.
 *
 * The gateware converts all the time, at the rate of the last ADC capture (400 kS/s from
 * configuration), and only a capture or the control loop uses the result. The conversions are the
 * main source of the pod's 24 MHz multiples at 400-1000 MHz, so the rate is ADC_IDLE_DIV unless
 * something reads the ADC:
 * The idle rate and the loop's are set with ADC_RATE (gateware v79). On older gateware the ADC keeps the
 * last capture's rate, as it always did.
 *   - a capture sends its own rate, and the gateware restarts the conversion on its t0;
 *   - the control loop with the ADC as its input reads the live sample once a tick, so it gets
 *     ADC_LOOP_PER_TICK conversions a tick, up to the full rate (the default tick needs that). With
 *     a fixed or sweep input it does not read the ADC.
 */
#define ADC_IDLE_DIV       60000u   /* 24 MHz / 60000 = 400 S/s */
#define ADC_IDLE_AFTER_MS  5u       /* after the last capture: a burst of readings is not slowed in between */

#define ADC_LOOP_PER_TICK  4u       /* so a tick's sample is at most a quarter tick old */
#define ADC_LOOP_TICK_CLK  11u      /* clk48 a tick takes on top of tick_div (dac_loop.v: 1 + 10 states) */

/* The divider the control loop needs, 0 = it does not read the ADC (not armed, fixed or sweep input).
   `fast` is the full-rate divider. 24 MHz clocks: half the tick's clk48. */
static inline uint32_t adc_loop_div(bool loop, bool adc_input, uint32_t tick_div, uint32_t fast) {
    if (!loop || !adc_input) return 0u;
    const uint32_t d = (tick_div + ADC_LOOP_TICK_CLK) / (2u * ADC_LOOP_PER_TICK);
    return d < fast ? fast : d;
}

/* The divider to set now, or 0 for nothing to do. `cur` is what the gateware runs (0 = not known),
   `loop_div` from adc_loop_div, `now`/`used` in ms (`used` = the last ADC capture command). */
static inline uint32_t adc_idle_want(uint32_t cur, uint32_t loop_div, uint32_t now, uint32_t used) {
    if (loop_div) return cur == loop_div ? 0u : loop_div;
    if (cur == ADC_IDLE_DIV || (uint32_t)(now - used) < ADC_IDLE_AFTER_MS) return 0u;
    return ADC_IDLE_DIV;
}

/* A capture slower than the loop needs the ADC (gateware v79, ADC_DECIM): the ADC converts every
   period / n clocks and the capture stores one conversion of n, so the loop keeps its input rate and
   sample i keeps its time. */
#define ADC_DECIM_MAX      4096u    /* the skip field is 12 bits */

/* The n for a capture at `period`. It always divides the period exactly, so the capture's timebase does
   not change: the smallest n that gives the loop its rate, else the largest below it. 1 = store every
   conversion (no loop reads the ADC, or the capture is fast enough). */
static inline uint32_t adc_decim_for(uint32_t period, uint32_t loop_div, uint32_t fast) {
    if (!loop_div || period <= loop_div) return 1u;
    const uint32_t need = (period + loop_div - 1u) / loop_div;
    uint32_t n;
    for (n = need; n <= ADC_DECIM_MAX && period / n >= fast; n++) if (period % n == 0u) return n;
    for (n = need - 1u; n > 1u; n--) if (period % n == 0u && period / n >= fast) return n;
    return 1u;
}

/* The period to use for a requested one: the nearest within 1 % that gives the loop at least 2/3 of the
   rate it wants (a prime period has no n), else the requested one. The capture reports the rate it
   really runs at. */
static inline uint32_t adc_decim_period(uint32_t period, uint32_t loop_div, uint32_t fast) {
    if (!loop_div || period <= loop_div) return period;
    for (uint32_t k = 0; k * 100u <= period; k++) {
        const uint32_t lo = period - k, hi = period + k;
        if (2u * lo <= 3u * loop_div * adc_decim_for(lo, loop_div, fast)) return lo;
        if (hi <= 65535u && 2u * hi <= 3u * loop_div * adc_decim_for(hi, loop_div, fast)) return hi;
    }
    return period;
}

/* What the ADC does, followed from the commands that change it. */
#define ADC_SKIP_UNKNOWN   0xFFFFu
typedef struct {
    uint32_t div;       /* the divider the gateware runs, 0 = not known */
    uint32_t used_ms;   /* the last ADC capture command */
    bool     loop;      /* the control loop is armed... */
    uint8_t  loop_src;  /* ...with this input (kept by the gateware across arms, 0 = the ADC) */
    uint16_t loop_tick; /* ...and this tick_div */
    uint16_t skip;      /* ADC_DECIM: conversions a capture drops after each stored one, or not known */
} adc_idle_t;

/* `cmd` with its `n` argument bytes was sent; ok = the transfer worked. A failed one may or may not
   have reached the gateware: what it sets is then not known, so the next use sends it again, and a
   loop counts as running until a stop got through. */
static inline void adc_idle_note(adc_idle_t *s, uint8_t cmd, const uint8_t *a, size_t n, bool ok, uint32_t now) {
    switch (cmd) {
    case CMD_CAPTURE:
        if (n < 5u || !(a[0] | a[1] | a[2])) return;   /* no ADC in it: the gateware keeps the rate */
        s->div = ok ? (uint32_t)a[3] | ((uint32_t)a[4] << 8) : 0u;
        s->used_ms = now;
        return;
    case CMD_ADC_RATE:
        if (n >= 2u) s->div = ok ? (uint32_t)a[0] | ((uint32_t)a[1] << 8) : 0u;
        return;
    case CMD_ADC_DECIM:
        if (n >= 2u) s->skip = ok ? (uint16_t)(a[0] | (a[1] << 8)) : (uint16_t)ADC_SKIP_UNKNOWN;
        return;
    case CMD_START_DAC_LOOP:
        s->loop = true;
        if (n >= 8u) s->loop_tick = (uint16_t)(a[6] | (a[7] << 8));
        return;
    case CMD_DAC_LOOP_SRC: if (n && ok) s->loop_src = a[0]; return;
    case CMD_START_DAC: case CMD_START_DAC_PSRAM: case CMD_STOP_DAC: if (ok) s->loop = false; return;
    default: return;
    }
}

#endif /* ADC_IDLE_H */
