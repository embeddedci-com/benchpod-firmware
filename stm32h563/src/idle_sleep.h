/*
 * idle_sleep.h: the core sleeps (WFI) in the FreeRTOS idle task while the pod does nothing.
 *
 * Only the core's clock stops. Timers, DMA, Ethernet, USB and the interrupts go on, and any interrupt
 * (the 1 ms tick at the latest) wakes it. The supply current then steps with every wake-up, so the core
 * keeps spinning while something is measured, driven or timed, and for IDLE_SLEEP_HOLD_MS after it.
 */
#ifndef IDLE_SLEEP_H
#define IDLE_SLEEP_H

#include <stdbool.h>
#include <stdint.h>

#define IDLE_SLEEP_HOLD_MS 1000u

/* hw worker: work begins. No sleep from here on, not even inside a handler that waits. */
void idle_sleep_block(void);
/* hw worker, once a pass: is anything measured, driven or timed right now? */
void idle_sleep_update(bool busy, uint32_t now_ms);
bool idle_sleep_allowed(void);

/* Share of the time since the last call that the core slept, in percent. Worker task (`diag`). */
unsigned idle_sleep_percent(void);

#if !defined(BENCHPOD_RELEASE)
/* Bench comparison: -1 never, 0 as in a release, 1 always. */
void idle_sleep_force(int mode);
#endif

#endif /* IDLE_SLEEP_H */
