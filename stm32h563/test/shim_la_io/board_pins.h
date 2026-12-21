/* Host stand-in for bsp/board_pins.h: the LA bank mux pins only (test_la_io.c). */
#ifndef BOARD_PINS_SHIM_LA_IO_H
#define BOARD_PINS_SHIM_LA_IO_H
#include "stm32h5xx_hal.h"
/* v4r1 only. PE0 = REF_MODE, PE5 = CAN_STB, PE7 = LA_CONNECT. PG5 high pulls PR1 low through Q3. */
#define VREF_MODE_PORT GPIOE
#define VREF_MODE_PIN GPIO_PIN_0
#define CAN_STB_PORT GPIOE
#define CAN_STB_PIN GPIO_PIN_5
#define LA_CONNECT_PORT GPIOE
#define LA_CONNECT_PIN GPIO_PIN_7
#define LA_VCCIO_SW_PORT  GPIOG
#define LA_VCCIO_SW_PIN   GPIO_PIN_3
#define LA_VCCIO_ST_PORT  GPIOG
#define LA_VCCIO_ST_PIN   GPIO_PIN_4
#endif
