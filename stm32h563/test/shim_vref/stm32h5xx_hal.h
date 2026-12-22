/* Host stand-in for the STM32 HAL header: what vref_out.c, pull_exp.c and la_io.c use together
   (test_vref_switch.c). */
#ifndef STM32H5XX_HAL_SHIM_VREF_H
#define STM32H5XX_HAL_SHIM_VREF_H
#include <stdint.h>
typedef struct { int dummy; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIO_MODE_INPUT       0u
#define GPIO_MODE_OUTPUT_PP   1u
#define GPIO_MODE_ANALOG      3u
#define GPIO_NOPULL           0u
#define GPIO_SPEED_FREQ_LOW   0u
#define GPIO_PIN_0            (1u << 0)
#define GPIO_PIN_3            (1u << 3)
#define GPIO_PIN_4            (1u << 4)
#define GPIO_PIN_5            (1u << 5)
#define GPIO_PIN_6            (1u << 6)
#define GPIO_PIN_7            (1u << 7)
#define GPIO_PIN_11           (1u << 11)
#define ADC_CHANNEL_2         2u
#define __HAL_RCC_GPIOF_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOG_CLK_ENABLE() ((void)0)
extern GPIO_TypeDef shim_gpiof, shim_gpiog;
#define GPIOF (&shim_gpiof)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define GPIO_PIN_8 (1u << 8)
#ifndef GPIO_PIN_5
#define GPIO_PIN_5 (1u << 5)
#endif
extern GPIO_TypeDef shim_gpioe;
#define GPIOE (&shim_gpioe)
#define GPIOG (&shim_gpiog)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint32_t pin, GPIO_PinState s);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint32_t pin);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_Delay(uint32_t ms);
uint32_t HAL_GetTick(void);
#endif
