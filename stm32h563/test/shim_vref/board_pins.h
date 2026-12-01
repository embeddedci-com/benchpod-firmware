/* Host stand-in for bsp/board_pins.h: the LA bank mux, pin 21 and the expanders' reset. */
#ifndef BOARD_PINS_SHIM_VREF_H
#define BOARD_PINS_SHIM_VREF_H
#include "stm32h5xx_hal.h"
#define LA_VCCIO_SW_PORT   GPIOG
#define LA_VCCIO_SW_PIN    GPIO_PIN_3
#define LA_VCCIO_ST_PORT   GPIOG
#define LA_VCCIO_ST_PIN    GPIO_PIN_4
#define VREF_SEL_PORT      GPIOG
#define VREF_SEL_PIN       GPIO_PIN_5
#define VREF_5V_EN_PORT    GPIOG
#define VREF_5V_EN_PIN     GPIO_PIN_6
#define VREF_SENSE_PORT    GPIOF
#define VREF_SENSE_PIN     GPIO_PIN_11
#define VREF_SENSE_ADC_CH  ADC_CHANNEL_2
#define VREF_SENSE_MUL     3
#define PULL_RST_PORT      GPIOG
#define PULL_RST_PIN       GPIO_PIN_7
#endif
