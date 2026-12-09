/* seq_clock.c — see seq_clock.h. */
#include "seq_clock.h"
#include "stm32h5xx_hal.h"

static volatile uint8_t s_owner;   /* 0 free, 1 a sequence, 2 the refclk measurement */

static bool take(uint8_t who) { return __sync_bool_compare_and_swap(&s_owner, 0, who); }

bool seq_clock_acquire(void)
{
    if (!take(1)) return false;
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->CR1 = 0;
    TIM5->PSC = 0;
    TIM5->ARR = 0xFFFFFFFFu;
    TIM5->SMCR = 0;                 /* internal clock */
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CNT = 0;
    TIM5->CR1 = TIM_CR1_CEN;
    return true;
}

void seq_clock_release(void)
{
    if (s_owner != 1) return;
    TIM5->CR1 = 0;
    s_owner = 0;
}

uint32_t seq_clock_ticks(void) { return TIM5->CNT; }

bool seq_clock_refclk_begin(void) { return take(2); }
void seq_clock_refclk_end(void) { if (s_owner == 2) s_owner = 0; }
