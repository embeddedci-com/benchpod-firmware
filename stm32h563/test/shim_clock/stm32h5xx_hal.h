#pragma once
#include <stdint.h>
typedef struct { uint32_t CR1, PSC, ARR, SMCR, EGR, CNT, CCR3, CCMR2, SR, DIER; } fake_timer_t;
static fake_timer_t timer5, timer2;
static struct { uint32_t CR, MMONR; } cache;
static inline fake_timer_t *tick(void) { ++timer2.CNT; return &timer2; }
#define TIM2 tick()
#define TIM5 (&timer5)
#define ICACHE (&cache)
#define ICACHE_CR_MISSMEN 1u
#define ICACHE_CR_MISSMRST 2u
#define TIM_CR1_CEN 1u
#define TIM_EGR_UG 1u
#define TIM_CCMR2_OC3M 0x70u
#define TIM_CCMR2_OC3PE 8u
#define TIM_CCMR2_CC3S 3u
#define TIM_SR_CC3IF 8u
#define TIM_DIER_CC3IE 8u
#define __HAL_RCC_TIM5_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM5_CLK_DISABLE() ((void)0)
#define NVIC_SetPriority(i,p) ((void)0)
#define NVIC_EnableIRQ(i) ((void)0)
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
