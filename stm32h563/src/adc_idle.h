#ifndef ADC_IDLE_H
#define ADC_IDLE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * adc_idle: how fast the free-running ADC converts while no capture runs.
 *
 * The gateware converts all the time, at the rate of the last ADC capture (400 kS/s from
 * configuration), and only a capture or the control loop uses the result. The conversions are the
 * main source of the pod's 24 MHz multiples at 400-1000 MHz (antenna scans of 2026-12-26), so the
 * rate is ADC_IDLE_DIV unless something reads the ADC:
 *   - a capture sends its own rate, and the gateware restarts the conversion on its t0;
 *   - the control loop indexes its curve with the live sample, so it gets the full rate.
 */
#define ADC_IDLE_DIV       60000u   /* 24 MHz / 60000 = 400 S/s */
#define ADC_IDLE_AFTER_MS  5u       /* after the last capture: a burst of readings is not slowed in between */

/* The divider to set now, or 0 for nothing to do. `cur` is what the gateware runs (0 = not known),
   `fast` the full-rate divider, `now`/`used` in ms (`used` = the last ADC capture command). */
static inline uint32_t adc_idle_want(uint32_t cur, uint32_t fast, bool loop, uint32_t now, uint32_t used) {
    if (loop) return cur == fast ? 0u : fast;
    if (cur == ADC_IDLE_DIV || (uint32_t)(now - used) < ADC_IDLE_AFTER_MS) return 0u;
    return ADC_IDLE_DIV;
}

#endif /* ADC_IDLE_H */
