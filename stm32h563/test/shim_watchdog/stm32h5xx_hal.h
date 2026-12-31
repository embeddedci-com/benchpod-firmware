/* Host stand-in for the STM32 HAL header: the independent watchdog, as watchdog.c uses it. */
#ifndef SHIM_WD_HAL_H
#define SHIM_WD_HAL_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t EWCR; } IWDG_TypeDef;
typedef struct {
    IWDG_TypeDef *Instance;
    struct { uint32_t Prescaler, Reload, Window, EWI; } Init;
} IWDG_HandleTypeDef;
extern IWDG_TypeDef shim_iwdg;
#define IWDG (&shim_iwdg)
#define IWDG_PRESCALER_256  0u
#define IWDG_WINDOW_DISABLE 0u
#define IWDG_EWCR_EWIC      1u
#define IWDG_IRQn           0
#define __NOP()             ((void)0)
static inline void NVIC_SetPriority(int n, uint32_t p) { (void)n; (void)p; }
static inline void NVIC_EnableIRQ(int n) { (void)n; }
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *h);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h);
uint32_t HAL_GetTick(void);
#endif
