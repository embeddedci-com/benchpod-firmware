/* clk_sel.h: peripheral kernel clock selection, for the selections the firmware uses. */
#ifndef CLK_SEL_H
#define CLK_SEL_H

#include "stm32h5xx_hal.h"

/* HAL_RCCEx_PeriphCLKConfig for the selections in use (clk_sel.c): USART1 from PCLK2, OCTOSPI from HCLK, USB from
   HSI48 or PLL3Q, FDCAN from HSE or PLL2Q, I2C1/I2C2 from HSI, RNG from HSI48, SPI1 from PLL1Q, ADC/DAC from HSI.
   Anything else: HAL_ERROR, nothing changed. */
HAL_StatusTypeDef clk_sel(const RCC_PeriphCLKInitTypeDef *p);

/* PLL2 off (only the CAN FD kernel clock uses it): after FDCAN is back on HSE. */
void clk_sel_pll2_off(void);

#endif
