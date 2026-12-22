/*
 * pico_compat.c — Pico SDK time/delay primitives on STM32H5.
 *
 * TIM2 (32-bit, APB1) runs free at 1 MHz as the microsecond counter; its update
 * interrupt extends it to 64 bits.  The DWT cycle counter backs busy_wait_us().
 */
#include "pico_compat.h"
#include "stm32h5xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "time_math.h"

void hal_tick_use_us_clock(void);   /* stm32h5xx_hal_timebase_tim.c */

static TIM_HandleTypeDef htim2;
static volatile uint32_t s_us_hi;          /* high 32 bits of the µs counter */

void pico_compat_init(void)
{
    /* DWT cycle counter for fine busy-waits. HAL_InitTick zeroed it once at boot and HAL_GetTick
       counts on it: never zero it again here (that made the uptime jump ahead). */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* TIM2 @ 1 MHz, free-running 32-bit, update IRQ extends to 64-bit. */
    __HAL_RCC_TIM2_CLK_ENABLE();
    uint32_t timclk = HAL_RCC_GetPCLK1Freq();   /* APB1 prescaler = 1 -> timer clk = PCLK1 */
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = (timclk / 1000000U) - 1U;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFFU;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim2);

    /* The overflow IRQ only bumps a counter (no FreeRTOS API) — high priority. */
    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_TIM_Base_Start_IT(&htim2);

    /* From here HAL_GetTick follows this clock, not the 17 s cycle counter. */
    hal_tick_use_us_clock();
}

uint64_t time_us_64(void)
{
    uint32_t hi, lo;
    bool pending;
    /* Re-read to guard against a wrap landing between the reads. A wrap whose interrupt has not
       run (PRIMASK set, or still pending) leaves the old hi with a small lo: the update flag says
       so, and time_ext_us64 counts it, so the clock never steps back 2^32 us. */
    do {
        hi = s_us_hi;
        lo = TIM2->CNT;
        pending = (TIM2->SR & TIM_SR_UIF) != 0U;
    } while (hi != s_us_hi);
    return time_ext_us64(hi, lo, pending);
}

uint32_t time_us_32(void) { return TIM2->CNT; }

uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000ull); }

void busy_wait_us(uint64_t us)
{
    /* Bound each product and leave ample time to observe completion before
       the unsigned cycle delta wraps (17.18 s at 250 MHz). */
    const uint32_t per_us = SystemCoreClock / 1000000U;
    while (us) {
        const uint32_t part = us > 1000000u ? 1000000u : (uint32_t)us;
        const uint32_t cycles = per_us * part;
        const uint32_t start = DWT->CYCCNT;
        while ((DWT->CYCCNT - start) < cycles) {
            __asm volatile("nop");
        }
        us -= part;
    }
}

void sleep_ms(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    } else {
        HAL_Delay(ms);
    }
}

/* TIM2 overflow: extend the µs counter to 64 bits.  Handled inline (we don't
   route TIM2 through HAL_TIM_IRQHandler) so it stays independent of the TIM6
   HAL timebase callback. */
void TIM2_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_UPDATE) &&
        __HAL_TIM_GET_IT_SOURCE(&htim2, TIM_IT_UPDATE)) {
        __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
        s_us_hi++;
    }
}
