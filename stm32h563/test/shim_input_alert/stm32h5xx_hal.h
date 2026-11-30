/* Host stand-in for the STM32 HAL header: what input_alert_hw.c uses (test_input_alert.c). */
#ifndef STM32H5XX_HAL_SHIM_INPUT_ALERT_H
#define STM32H5XX_HAL_SHIM_INPUT_ALERT_H
#include <stdint.h>
typedef struct { int dummy; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIO_MODE_INPUT       0u
#define GPIO_NOPULL           0u
#define GPIO_SPEED_FREQ_LOW   0u
#define GPIO_PIN_10           (1u << 10)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
extern GPIO_TypeDef shim_gpioe;
#define GPIOE (&shim_gpioe)
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint32_t pin);
uint32_t HAL_GetTick(void);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
#endif
