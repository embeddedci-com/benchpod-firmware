#ifndef ADC_IDLE_H
#define ADC_IDLE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * adc_idle: how fast the free-running ADC converts while no capture runs.
 *
 * The gateware converts all the time, at the rate of the last ADC capture (400 kS/s from
 * configuration), and only a capture or the control loop uses the result. The conversions are the
 * main source of the pod's 24 MHz multiples at 400-1000 MHz, so the rate is ADC_IDLE_DIV unless
 * something reads the ADC:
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

#endif /* ADC_IDLE_H */
