/* seq_clock.c — see seq_clock.h. */
#include "seq_clock.h"
#include "stm32h5xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "pico_compat.h"   /* time_us_64 */
extern volatile uint8_t seq_sleep_kick;   /* seq_run.c */

static SemaphoreHandle_t s_wake;
static volatile uint8_t s_owner;
static uint64_t s_epoch_us;   /* 0 free, 1 a sequence, 2 the refclk measurement */

static bool take(uint8_t who) { return __sync_bool_compare_and_swap(&s_owner, 0, who); }

bool seq_clock_acquire(void)
{
    if (!take(1)) return false;
    /* Complete allocation before starting the epoch or arming any steps. */
    if (!s_wake) {
        s_wake = xSemaphoreCreateBinary();
        if (!s_wake) {
            s_owner = 0;
            return false;
        }
    }
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->CR1 = 0;
    NVIC_SetPriority(TIM5_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->PSC = 0;
    TIM5->ARR = 0xFFFFFFFFu;
    TIM5->SMCR = 0;                 /* internal clock */
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CNT = 0;
    /* started on the uptime clock's tick (TIM2, 1 us, the same timer clock): its zero is the timeline's epoch_us,
       to the tick (seq_tl.h) */
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const uint32_t us = TIM2->CNT;
    while (TIM2->CNT == us) { }
    TIM5->CR1 = TIM_CR1_CEN;
    s_epoch_us = time_us_64();
    __set_PRIMASK(pm);
    return true;
}

uint64_t seq_clock_epoch_us(void) { return s_epoch_us; }

void seq_clock_release(void)
{
    if (s_owner != 1) return;
    TIM5->CR1 = 0;
    TIM5->DIER = 0;
    __HAL_RCC_TIM5_CLK_DISABLE();   /* 250 MHz: only while a sequence runs */
    s_owner = 0;
}

SEQ_PATH_TEXT uint32_t seq_clock_ticks(void) { return TIM5->CNT; }

extern const uint32_t __seq_path_start[], __seq_path_end[];   /* the linker script */

void seq_clock_warm(void)
{
    uint32_t x = 0;
    for (const volatile uint32_t *p = __seq_path_start; p < __seq_path_end; p += 4) x += *p;   /* a word per line */
    (void)x;
}

SEQ_PATH_TEXT uint32_t seq_clock_misses(bool clear)
{
    const bool on = (ICACHE->CR & ICACHE_CR_MISSMEN) != 0;
    const uint32_t n = on ? ICACHE->MMONR & 0xFFFFu : 0u;
    if (clear || !on) {   /* the reset bit is held, then released (as HAL_ICACHE_Monitor_Reset) */
        ICACHE->CR |= ICACHE_CR_MISSMEN | ICACHE_CR_MISSMRST;
        ICACHE->CR &= ~ICACHE_CR_MISSMRST;
    }
    return n;
}

void seq_clock_sleep_until(uint32_t at)
{
    if (s_owner != 1) return;
    /* A command may have arrived since the executor enabled kicks. A
       stale token merely causes one early return and a deadline recheck. */
    if (!seq_sleep_kick) (void)xSemaphoreTake(s_wake, 0);
    TIM5->CCMR2 &= ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE | TIM_CCMR2_CC3S);   /* output compare, frozen, no pin */
    TIM5->CCR3 = at;
    TIM5->SR = ~TIM_SR_CC3IF;
    TIM5->DIER |= TIM_DIER_CC3IE;
    /* passed while it was set up (the flag was cleared after the match): no interrupt will come */
    if ((int32_t)(at - TIM5->CNT) > 0) (void)xSemaphoreTake(s_wake, pdMS_TO_TICKS(3));
    TIM5->DIER &= ~TIM_DIER_CC3IE;
}

void seq_clock_kick(void)
{
    if (s_owner == 1 && seq_sleep_kick && s_wake) (void)xSemaphoreGive(s_wake);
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
