/* seq_clock.h — the sequence clock: TIM5, 32 bits, counting at the timer kernel clock (250 MHz), free
   running. TIM5 is also the reference-clock measurement's counter (ethernetif_measure_refclk), so
   the two take turns: each acquires it and the other is refused meanwhile. */
#ifndef SEQ_CLOCK_H
#define SEQ_CLOCK_H
#include <stdbool.h>
#include <stdint.h>

bool     seq_clock_acquire(void);
void     seq_clock_release(void);
/* The uptime clock (time_us_64) at the sequence clock's zero, the last acquire (a timeline's epoch_us). */
uint64_t seq_clock_epoch_us(void);
uint32_t seq_clock_ticks(void);
/* The refclk measurement's turn: false while a sequence runs. */
bool     seq_clock_refclk_begin(void);
void     seq_clock_refclk_end(void);
/* The wake timer (timed sequences, phase 5b): block the calling task until TIM5 reaches `at` (compare channel 3, its
   interrupt gives a semaphore), at most 3 ms; at once when `at` has passed. CC1 is the strobe's DMA, CC2 the reference
   clock measurement's (never during a run). Only while a sequence holds the clock. */
void     seq_clock_sleep_until(uint32_t at);
/* A command was queued for the hw worker: a timeline's executor sleeping between items (seq_sleep_kick) wakes to
   answer it where it fits, instead of at the wake time 0.5 ms before the item (bench #357: pushes waited ~2 ms) */
void     seq_clock_kick(void);

/* The hard steps' path, from seq_pump to the strobe's registers, is one block of flash (.text.seq_path, kept together
   by the linker script): the ICACHE (8 KB, 2 ways of 16-byte lines) then holds all of it from one step to the next.
   Spread over the image, three of its lines fell on one cache set in 45 places (two ways: each pass missed all
   three), and the 4 to 11 us of misses between a status read and the next arm broke hard steps 41 us apart. */
#if defined(__arm__) && defined(__ELF__)
#define SEQ_PATH_TEXT __attribute__((section(".text.seq_path")))
#else
#define SEQ_PATH_TEXT
#endif
/* Read the block once (the ICACHE caches data reads of the flash too): a run's first hard steps find it cached. */
void     seq_clock_warm(void);
/* The ICACHE's miss monitor: the misses since the last clear (saturates at 65535); clear restarts it. */
uint32_t seq_clock_misses(bool clear);

#endif
