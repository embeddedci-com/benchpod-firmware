/* Hardware holds and settling times. A relative RTOS delay can lose the
   first tick to phase, and converting microseconds also drops a fraction. */
#include "pico_compat.h"
#include "FreeRTOS.h"
#include "task.h"

_Static_assert(configTICK_RATE_HZ == 1000u, "delay loop assumes one tick per ms");

static void delay_min_us(uint64_t us)
{
    if (us < 1000u || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        busy_wait_us(us);
        return;
    }
    const uint64_t start = time_us_64();
    uint64_t left = us;
    while (left >= 1000u) {
        /* Bound the conversion even with a 32-bit pdMS_TO_TICKS product. */
        const uint32_t ms = left > 1000000000u ? 1000000u : (uint32_t)left / 1000u;
        vTaskDelay(pdMS_TO_TICKS(ms));
        const uint64_t elapsed = time_us_64() - start;
        if (elapsed > us) return;
        left = us - elapsed;
    }
    /* TIM2 timestamps are truncated to whole microseconds. */
    busy_wait_us(left + 1u);
}

void sleep_us(uint64_t us)
{
    /* Keep short sub-tick-sensitive transfers (including FPGA clear) on DWT. */
    if (us < 2000u) busy_wait_us(us);
    else delay_min_us(us);
}

void sleep_min_ms(uint32_t ms)
{
    delay_min_us((uint64_t)ms * 1000u);
}
