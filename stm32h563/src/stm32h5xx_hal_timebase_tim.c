/*
 * stm32h5xx_hal_timebase_tim.c — HAL timebase from the DWT cycle counter.
 *
 * NOTE: despite the file name (kept so the Makefile is unchanged) this is a
 * TIM-free timebase.  The previous implementation drove HAL_GetTick() from a
 * TIM6 update interrupt, but on this board uwTick stayed stuck at 0 — TIM6 was
 * configured, started and NVIC-enabled, yet its update IRQ never reached
 * HAL_IncTick() at runtime.  That froze every HAL timeout: e.g. the iCE40 probe
 * in signal_engine_init() sat forever in HAL_SPI_Transmit() waiting for EOT with
 * a "100 ms" timeout that could never elapse (HAL_GetTick()-Tickstart == 0),
 * wedging the whole boot before USB init.
 *
 * Coupling the firmware-wide time source to a single IRQ landing correctly is
 * fragile — the wrong tool for a FreeRTOS system, where SysTick already belongs
 * to the kernel.  Instead we read the free-running DWT cycle counter directly.
 * It always counts (already proven on this board via pico_compat busy_wait_us),
 * needs no interrupt, and cannot be defeated by any NVIC/VTOR/priority issue, so
 * HAL_Delay()/HAL timeouts are always monotone and always terminate.
 *
 * Since pico_compat_init the tick follows the 64-bit TIM2 microsecond clock instead (see
 * HAL_GetTick): the cycle counter loses time when nobody reads it for ~17 s.
 */
#include "stm32h5xx_hal.h"
#include "time_math.h"
#include "pico_compat.h"

/* Until TIM2 runs (pico_compat_init) the tick counts DWT cycles; after hal_tick_use_us_clock() it
   is time_us_64() / 1000 plus an offset, so it no longer depends on how often it is called. */
static dwt_tick_t s_dwt;
static volatile uint8_t  s_use_us;
static uint32_t s_us_offset_ms;

/* The DWT is in the debug domain: a system reset (watchdog, `reboot`, OTA, a recovery reset) does
   not stop or clear CYCCNT. Left as it was, the first HAL_GetTick after such a reset added the
   whole count (up to 2^32 cycles, ~67 s at the boot's 64 MHz HSI), so the uptime started 0 to
   about a minute off and every boot-relative delay ran short. Zero it once, at the first
   HAL_InitTick of this boot (HAL_Init, before any HAL_GetTick); later calls (a clock change)
   leave it running. */
static void dwt_cyccnt_enable(void)
{
    static uint8_t zeroed = 0U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if (!zeroed) {
        zeroed = 1U;
        DWT->CYCCNT = 0U;
        s_dwt.last_cyc = 0U;
        s_dwt.rem = 0U;
    }
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    uwTickPrio = TickPriority;
    dwt_cyccnt_enable();
    return HAL_OK;
}

/*
 * HAL_GetTick: milliseconds since boot.
 *
 * Boot, before TIM2: from CYCCNT, accumulated at each call (exact for a call at least every ~17 s
 * at 250 MHz, and boot code calls it far more often). Afterwards: from the 64-bit microsecond
 * clock, which TIM2's update interrupt extends and time_us_64 corrects for a pending wrap, so a
 * long gap between calls loses nothing. The short critical section keeps the boot accumulator
 * consistent if called from both thread and ISR context.
 */
uint32_t HAL_GetTick(void)
{
    if (s_use_us) {
        uwTick = tick_ms_from_us(time_us_64(), s_us_offset_ms);
        return uwTick;
    }

    uint32_t cyc_per_ms = SystemCoreClock / 1000U;
    if (cyc_per_ms == 0U) {
        return uwTick;               /* SystemCoreClock not established yet */
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uwTick = dwt_tick_advance(&s_dwt, DWT->CYCCNT, cyc_per_ms);
    uint32_t tick = uwTick;

    if (primask == 0U) {
        __enable_irq();
    }
    return tick;
}

/* Called once by pico_compat_init after TIM2 started: continue the tick from the microsecond
   clock, from the value the cycle counter had reached. */
void hal_tick_use_us_clock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t tick = HAL_GetTick();            /* the cycle counter's, while s_use_us is 0 */
    s_us_offset_ms = tick_offset_ms(tick, time_us_64());
    s_use_us = 1U;
    if (primask == 0U) {
        __enable_irq();
    }
}

/* No timer to suspend/resume; the cycle counter runs continuously. */
void HAL_SuspendTick(void) { }
void HAL_ResumeTick(void)  { }
