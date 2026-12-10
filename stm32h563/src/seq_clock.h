/* seq_clock.h — the sequence clock: TIM5, 32 bits, counting at the timer kernel clock (250 MHz), free
   running. TIM5 is also the reference-clock measurement's counter (ethernetif_measure_refclk), so
   the two take turns: each acquires it and the other is refused meanwhile. */
#ifndef SEQ_CLOCK_H
#define SEQ_CLOCK_H
#include <stdbool.h>
#include <stdint.h>

bool     seq_clock_acquire(void);
void     seq_clock_release(void);
uint32_t seq_clock_ticks(void);
/* The refclk measurement's turn: false while a sequence runs. */
bool     seq_clock_refclk_begin(void);
void     seq_clock_refclk_end(void);
/* The wake timer (timed sequences, phase 5b): block the calling task until TIM5 reaches `at` (compare channel 3, its
   interrupt gives a semaphore), at most 3 ms; at once when `at` has passed. CC1 is the strobe's DMA, CC2 the reference
   clock measurement's (never during a run). Only while a sequence holds the clock. */
void     seq_clock_sleep_until(uint32_t at);

#endif
