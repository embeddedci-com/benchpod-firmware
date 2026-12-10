/* seq_clock.c — see seq_clock.h. */
#include "seq_clock.h"
#include "stm32h5xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"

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

static SemaphoreHandle_t s_wake;   /* created once, at the first wake (the heap's: no static allocation here) */

void seq_clock_sleep_until(uint32_t at)
{
    if (s_owner != 1) return;
    if (!s_wake) {
        s_wake = xSemaphoreCreateBinary();
        if (!s_wake) return;
        NVIC_SetPriority(TIM5_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);   /* may give a semaphore */
        NVIC_EnableIRQ(TIM5_IRQn);
    }
    (void)xSemaphoreTake(s_wake, 0);   /* a give left from an earlier wake */
    TIM5->CCMR2 &= ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE | TIM_CCMR2_CC3S);   /* output compare, frozen, no pin */
    TIM5->CCR3 = at;
    TIM5->SR = ~TIM_SR_CC3IF;
    TIM5->DIER |= TIM_DIER_CC3IE;
    /* passed while it was set up (the flag was cleared after the match): no interrupt will come */
    if ((int32_t)(at - TIM5->CNT) > 0) (void)xSemaphoreTake(s_wake, pdMS_TO_TICKS(3));
    TIM5->DIER &= ~TIM_DIER_CC3IE;
}

void TIM5_IRQHandler(void)
{
    if (!(TIM5->DIER & TIM_DIER_CC3IE) || !(TIM5->SR & TIM_SR_CC3IF)) return;
    TIM5->SR = ~TIM_SR_CC3IF;   /* rc_w0: only CC3IF; DIER stays the task's alone (the strobe sets CC1DE there) */
    BaseType_t woke = pdFALSE;
    if (s_wake) (void)xSemaphoreGiveFromISR(s_wake, &woke);
    portYIELD_FROM_ISR(woke);
}

bool seq_clock_refclk_begin(void) { return take(2); }
void seq_clock_refclk_end(void) { if (s_owner == 2) s_owner = 0; }
