/* Simulate a queue kick immediately before the worker arms the compare. */
#include <assert.h>
#include <stdio.h>
#include "../src/seq_clock.c"

const uint32_t __seq_path_start[] = {0}, __seq_path_end[] = {0};
volatile uint8_t seq_sleep_kick;
uint64_t time_us_64(void) { return 42; }

int main(void) {
    alloc_fail = true;
    assert(!seq_clock_acquire() && !TIM5->CR1);
    assert(seq_clock_refclk_begin());
    assert(!seq_clock_acquire());
    seq_clock_refclk_end();

    alloc_fail = false;
    assert(seq_clock_acquire());
    assert(seq_clock_epoch_us() == 42 && allocations == 2);
    seq_sleep_kick = 1;
    seq_clock_kick();
    seq_clock_sleep_until(100);
    assert(!blocked && !token && !(TIM5->DIER & TIM_DIER_CC3IE));
    seq_sleep_kick = 0;
    seq_clock_sleep_until(100);
    assert(blocked == 1);
    TIM5->CNT = 100;
    seq_clock_sleep_until(100);
    assert(blocked == 1);
    TIM5->CNT = UINT32_MAX - 10;
    seq_clock_sleep_until(100);
    assert(blocked == 2);
    seq_clock_release();
    assert(seq_clock_acquire() && allocations == 2);
    seq_clock_release();
    puts("test_seq_clock: all passed");
}
