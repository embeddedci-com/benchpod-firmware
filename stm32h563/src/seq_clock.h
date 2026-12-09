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

#endif
