/* pwr_cycle.c — see pwr_cycle.h. */
#include "pwr_cycle.h"
#include "board_caps.h"
#include "stm32h5xx_hal.h"
#include "board_pins.h"
#include "pico_compat.h"   /* sleep_ms */

bool pwr_cycle_supported(void) { return board_caps()->power_cycle; }

bool pwr_cycle_now(uint32_t wait_ms)
{
    if (!pwr_cycle_supported()) return false;
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /* Latch high first so the pin goes straight to high when it becomes an output. */
    HAL_GPIO_WritePin(PWR_CYCLE_PORT, PWR_CYCLE_PIN, GPIO_PIN_SET);
    GPIO_InitTypeDef gp = {0};
    gp.Pin   = PWR_CYCLE_PIN;
    gp.Mode  = GPIO_MODE_OUTPUT_PP;
    gp.Pull  = GPIO_NOPULL;
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PWR_CYCLE_PORT, &gp);
    sleep_ms(wait_ms);   /* a working board loses power in here */
    /* Still running: let go of the eFuse enable (R240 turns Q2 off again). */
    HAL_GPIO_WritePin(PWR_CYCLE_PORT, PWR_CYCLE_PIN, GPIO_PIN_RESET);
    HAL_GPIO_DeInit(PWR_CYCLE_PORT, PWR_CYCLE_PIN);
    return false;
}
