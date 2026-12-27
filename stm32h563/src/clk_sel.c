/* ============================================================================
 * clk_sel.c: peripheral kernel clock selection (clk_sel.h).
 *
 * HAL_RCCEx_PeriphCLKConfig handles every peripheral and source of the family in one 4 KB function, all of it
 * linked for the nine calls the firmware makes. This does the same register writes for the selections in use,
 * in the HAL's order (a PLL source configured first, then the kernel clock mux), and refuses the rest.
 * ========================================================================== */
#include "clk_sel.h"

#include <stdbool.h>

#define CLK_PLL_TIMEOUT_MS 2u   /* as the HAL's PLL2/PLL3 timeout */

static HAL_StatusTypeDef wait_rdy(uint32_t bit, bool set)
{
    const uint32_t t0 = HAL_GetTick();
    while (((RCC->CR & bit) != 0u) != set)
        if (HAL_GetTick() - t0 > CLK_PLL_TIMEOUT_MS) return HAL_TIMEOUT;
    return HAL_OK;
}

/* The HAL's RCCEx_PLL2_Config: off, the factors, the ranges, the outputs, FRACN, on. */
static HAL_StatusTypeDef pll2(const RCC_PLL2InitTypeDef *p)
{
    __HAL_RCC_PLL2_DISABLE();
    if (wait_rdy(RCC_CR_PLL2RDY, false) != HAL_OK) return HAL_TIMEOUT;
    __HAL_RCC_PLL2_CONFIG(p->PLL2Source, p->PLL2M, p->PLL2N, p->PLL2P, p->PLL2Q, p->PLL2R);
    __HAL_RCC_PLL2_VCIRANGE(p->PLL2RGE);
    __HAL_RCC_PLL2_VCORANGE(p->PLL2VCOSEL);
    __HAL_RCC_PLL2_CLKOUT_ENABLE(p->PLL2ClockOut);
    __HAL_RCC_PLL2_FRACN_DISABLE();
    __HAL_RCC_PLL2_FRACN_CONFIG(p->PLL2FRACN);
    __HAL_RCC_PLL2_FRACN_ENABLE();
    __HAL_RCC_PLL2_ENABLE();
    return wait_rdy(RCC_CR_PLL2RDY, true);
}

void clk_sel_pll2_off(void)
{
    __HAL_RCC_PLL2_DISABLE();
    __HAL_RCC_PLL2_CLKOUT_DISABLE(RCC_PLL2_DIVQ);
}

/* The HAL's RCCEx_PLL3_Config, the same for PLL3. */
static HAL_StatusTypeDef pll3(const RCC_PLL3InitTypeDef *p)
{
    __HAL_RCC_PLL3_DISABLE();
    if (wait_rdy(RCC_CR_PLL3RDY, false) != HAL_OK) return HAL_TIMEOUT;
    __HAL_RCC_PLL3_CONFIG(p->PLL3Source, p->PLL3M, p->PLL3N, p->PLL3P, p->PLL3Q, p->PLL3R);
    __HAL_RCC_PLL3_VCIRANGE(p->PLL3RGE);
    __HAL_RCC_PLL3_VCORANGE(p->PLL3VCOSEL);
    __HAL_RCC_PLL3_CLKOUT_ENABLE(p->PLL3ClockOut);
    __HAL_RCC_PLL3_FRACN_DISABLE();
    __HAL_RCC_PLL3_FRACN_CONFIG(p->PLL3FRACN);
    __HAL_RCC_PLL3_FRACN_ENABLE();
    __HAL_RCC_PLL3_ENABLE();
    return wait_rdy(RCC_CR_PLL3RDY, true);
}

HAL_StatusTypeDef clk_sel(const RCC_PeriphCLKInitTypeDef *p)
{
    const uint64_t s = p->PeriphClockSelection;
    const uint64_t known = RCC_PERIPHCLK_USART1 | RCC_PERIPHCLK_OSPI | RCC_PERIPHCLK_USB | RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_I2C1 |
                           RCC_PERIPHCLK_I2C2 | RCC_PERIPHCLK_RNG | RCC_PERIPHCLK_SPI1 | RCC_PERIPHCLK_ADCDAC;
    if (!s || (s & ~known)) return HAL_ERROR;
    /* the sources first: a selection that is not one of the ones in use changes nothing */
    if (((s & RCC_PERIPHCLK_USART1) && p->Usart1ClockSelection != RCC_USART1CLKSOURCE_PCLK2) ||
        ((s & RCC_PERIPHCLK_OSPI) && p->OspiClockSelection != RCC_OSPICLKSOURCE_HCLK) ||
        ((s & RCC_PERIPHCLK_USB) && p->UsbClockSelection != RCC_USBCLKSOURCE_HSI48 && p->UsbClockSelection != RCC_USBCLKSOURCE_PLL3Q) ||
        ((s & RCC_PERIPHCLK_FDCAN) && p->FdcanClockSelection != RCC_FDCANCLKSOURCE_HSE && p->FdcanClockSelection != RCC_FDCANCLKSOURCE_PLL2Q) ||
        ((s & RCC_PERIPHCLK_I2C1) && p->I2c1ClockSelection != RCC_I2C1CLKSOURCE_HSI) ||
        ((s & RCC_PERIPHCLK_I2C2) && p->I2c2ClockSelection != RCC_I2C2CLKSOURCE_HSI) ||
        ((s & RCC_PERIPHCLK_RNG) && p->RngClockSelection != RCC_RNGCLKSOURCE_HSI48) ||
        ((s & RCC_PERIPHCLK_SPI1) && p->Spi1ClockSelection != RCC_SPI1CLKSOURCE_PLL1Q) ||
        ((s & RCC_PERIPHCLK_ADCDAC) && p->AdcDacClockSelection != RCC_ADCDACCLKSOURCE_HSI))
        return HAL_ERROR;
    HAL_StatusTypeDef st = HAL_OK;
    if (s & RCC_PERIPHCLK_USART1) __HAL_RCC_USART1_CONFIG(p->Usart1ClockSelection);
    if (s & RCC_PERIPHCLK_I2C1) __HAL_RCC_I2C1_CONFIG(p->I2c1ClockSelection);
    if (s & RCC_PERIPHCLK_I2C2) __HAL_RCC_I2C2_CONFIG(p->I2c2ClockSelection);
    if (s & RCC_PERIPHCLK_ADCDAC) __HAL_RCC_ADCDAC_CONFIG(p->AdcDacClockSelection);
    if (s & RCC_PERIPHCLK_RNG) __HAL_RCC_RNG_CONFIG(p->RngClockSelection);
    if (s & RCC_PERIPHCLK_SPI1) {
        __HAL_RCC_PLL1_CLKOUT_ENABLE(RCC_PLL1_DIVQ);
        __HAL_RCC_SPI1_CONFIG(p->Spi1ClockSelection);
    }
    if (s & RCC_PERIPHCLK_OSPI) __HAL_RCC_OSPI_CONFIG(p->OspiClockSelection);
    if (s & RCC_PERIPHCLK_FDCAN) {
        const HAL_StatusTypeDef r = p->FdcanClockSelection == RCC_FDCANCLKSOURCE_PLL2Q ? pll2(&p->PLL2) : HAL_OK;
        if (r == HAL_OK) __HAL_RCC_FDCAN_CONFIG(p->FdcanClockSelection);
        else st = r;
    }
    if (s & RCC_PERIPHCLK_USB) {
        const HAL_StatusTypeDef r = p->UsbClockSelection == RCC_USBCLKSOURCE_PLL3Q ? pll3(&p->PLL3) : HAL_OK;
        if (r == HAL_OK) __HAL_RCC_USB_CONFIG(p->UsbClockSelection);
        else st = r;
    }
    return st;
}
