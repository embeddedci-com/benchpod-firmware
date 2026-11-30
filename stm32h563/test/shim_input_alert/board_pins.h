/* Host stand-in for bsp/board_pins.h: INA3_ALERT only (test_input_alert.c). */
#ifndef BOARD_PINS_SHIM_INPUT_ALERT_H
#define BOARD_PINS_SHIM_INPUT_ALERT_H
#include "stm32h5xx_hal.h"
#define INPUT_ALERT_PORT     GPIOE
#define INPUT_ALERT_PIN      GPIO_PIN_10
#define INPUT_ALERT_CLK_EN() __HAL_RCC_GPIOE_CLK_ENABLE()
#endif
