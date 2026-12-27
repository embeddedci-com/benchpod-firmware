/* idle_sleep.c: see idle_sleep.h. */
#include "idle_sleep.h"
#include "pico_compat.h"   /* time_us_32, time_us_64 */
#include "stm32h5xx_hal.h"

static volatile bool s_allowed;
static bool     s_was_busy = true;   /* the hold runs from the boot too */
static uint32_t s_busy_ms;
static volatile uint32_t s_slept_us;   /* wraps: only differences are used */
static uint32_t s_slept_seen;
static uint64_t s_seen_us;
#if !defined(BENCHPOD_RELEASE)
static volatile int s_force;
void idle_sleep_force(int mode) { s_force = mode; }
#else
enum { s_force = 0 };
#endif

void idle_sleep_block(void)
{
    s_allowed = false;
    s_was_busy = true;
}

void idle_sleep_update(bool busy, uint32_t now_ms)
{
    if (busy || s_was_busy) s_busy_ms = now_ms;
    s_was_busy = busy;
    s_allowed = !busy && now_ms - s_busy_ms >= IDLE_SLEEP_HOLD_MS;
}

bool idle_sleep_allowed(void) { return s_force > 0 || (s_force == 0 && s_allowed); }

unsigned idle_sleep_percent(void)
{
    const uint64_t now = time_us_64();
    const uint32_t slept = s_slept_us, d = slept - s_slept_seen;
    const uint64_t all = now - s_seen_us;
    s_slept_seen = slept;
    s_seen_us = now;
    /* the slept time has 32 bits (71 minutes): longer apart, it says nothing */
    if (!all || all > 0xFFFFFFFFu) return 0u;
    return (unsigned)((uint64_t)d * 100u / all);
}

/* FreeRTOS calls this from the idle task, over and over. Interrupts are off around the sleep: a pending one
   still ends it, and cannot slip in between the check and the WFI (it would then wait for the next one). */
void vApplicationIdleHook(void)
{
    if (!idle_sleep_allowed()) return;
    __disable_irq();
    if (idle_sleep_allowed()) {
        const uint32_t t0 = time_us_32();
        __DSB();
        __WFI();
        __ISB();
        s_slept_us += time_us_32() - t0;
    }
    __enable_irq();
}
