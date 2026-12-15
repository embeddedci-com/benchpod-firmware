/*
 * psram.c — APS6404L QSPI PSRAM driver for the STM32H5 OCTOSPI1.
 *
 * The PSRAM and the iCE40 config flash share the quad bus (PF6..PF10); each has
 * its own GPIO chip-select straight to the chip (qspi_cs.h: PE4 = PSRAM, PE3 = flash;
 * PC11 and PB6 on digital v4).  PE4 is NOT an OCTOSPI hardware-NCS pin, so we cannot
 * use memory-mapped mode (which auto-toggles the controller NCS); PC11 is, but this
 * driver treats every board the same.  The OCTOSPI drives only SCLK + IO0..3 and the
 * STM32 frames every transaction by toggling the PSRAM CS as a GPIO, breaking long
 * reads/writes into chunks under the APS6404 tCEM (~8 us max CS-low time).  The flash
 * CS is held high so the flash stays off the bus.
 *
 * Shared-bus arbitration with the iCE40 (which writes captures into the PSRAM):
 * psram_bus_acquire() drives PG0 high + restores the OCTOSPI/CS pins;
 * psram_bus_release() tristates them + drops PG0 so the iCE40 can drive.
 * The STM32 side has an owner token and a depth (bus_owner.h): nested acquires by the holder
 * only count, so an inner w25q_open/close no longer hands the bus away under an outer holder,
 * and a take by another task is counted and logged (psram_bus_violations).
 *
 * Command set: reset 0x66/0x99, read-ID 0x9F (single SPI); QPI enable 0x35;
 * then quad read 0xEB (6 dummy) / quad write 0x38 (QPI).  ⚠ The exact dummy
 * count, tCEM chunk size and QPI framing need bench validation against the
 * APS6404L datasheet.
 */
#include "psram.h"
#include "adc_pool.h"
#include "clk_sel.h"
#include "board_pins.h"
#include "ice40_flash.h"
#include "pico_compat.h"
#include "stm32h5xx_hal.h"
#include "psram_timing.h"
#include "bus_owner.h"   /* owner token + depth for the shared bus */
#include "xspi_guard.h"  /* indirect commands while the W25Q is memory-mapped */
#include "psram_regions.h"   /* an STM32 write may land on the last capture */
#include "FreeRTOS.h"
#include "task.h"
#include "bp_log.h"
#include <string.h>
#include <stdio.h>

/* Boot (psram_init) and the diagnostics (psram_diag, psram_test): -Os, flash for the request ids (2026-12-10). */
#if defined(__arm__)
#define PSRAM_COLD __attribute__((optimize("Os")))
#else
#define PSRAM_COLD
#endif

#define PSRAM_AF_CLK   GPIO_AF9_OCTOSPI1
#define PSRAM_AF_IO    GPIO_AF10_OCTOSPI1
/* The old second HAL_XSPI_Init skipped setup on a READY handle. Preserve
 * the actual /10 clock shared with the flash and iCE40 slave loader. */
#define PSRAM_BOOT_PRESCALER 9u
static uint32_t s_tcem_chunk = PSRAM_MAX_BURST;
static XSPI_HandleTypeDef hxspi;
void *psram_xspi(void) { return &hxspi; }
#define CS_HIGH() HAL_GPIO_WritePin(PSRAM_CS_PORT, PSRAM_CS_PIN, GPIO_PIN_SET)

static uint32_t burst_limit(void)
{
    return psram_limit(HAL_RCC_GetHCLKFreq(), hxspi.Init.ClockPrescaler);
}

/* ---- pin setup -------------------------------------------------------- */
/* One pin's mode in its registers, as HAL_GPIO_Init sets them for these modes (no EXTI): mode 1 output push-pull, 2 AF
   push-pull, 3 analog; no pull. Register writes instead of HAL_GPIO_Init (its per-pin loop over 16 positions and
   the EXTI checks): every bus hand-over switches 12 pins, and a timed sequence's ADC read-back (an ADC monitor's
   sample) does two (bench: the monitor's reaction 195 us). */
static void pin_mode(GPIO_TypeDef *p, uint16_t pin, uint32_t mode, uint32_t speed, uint32_t af)
{
    const uint32_t n = (uint32_t)__builtin_ctz(pin), s2 = 2u * n;
    if (mode != 3u) {
        p->OSPEEDR = (p->OSPEEDR & ~(3u << s2)) | (speed << s2);
        p->OTYPER &= ~(1u << n);
    }
    if (mode == 2u) {
        const uint32_t i = n >> 3, s4 = (n & 7u) * 4u;
        p->AFR[i] = (p->AFR[i] & ~(0xFu << s4)) | (af << s4);
    }
    p->PUPDR &= ~(3u << s2);
    p->MODER = (p->MODER & ~(3u << s2)) | (mode << s2);
}

static void octospi_pins(int af)   /* SCLK + IO0..3 as AF (drive) or analog (Hi-Z) */
{
    const uint32_t m = af ? 2u : 3u, sp = 3u /* very high */;
    pin_mode(XSPI_SCLK_PORT, XSPI_SCLK_PIN, m, sp, PSRAM_AF_CLK);
    pin_mode(XSPI_IO0_PORT, XSPI_IO0_PIN, m, sp, PSRAM_AF_IO);
    pin_mode(XSPI_IO1_PORT, XSPI_IO1_PIN, m, sp, PSRAM_AF_IO);
    pin_mode(XSPI_IO2_PORT, XSPI_IO2_PIN, m, sp, PSRAM_AF_IO);
    pin_mode(XSPI_IO3_PORT, XSPI_IO3_PIN, m, sp, PSRAM_AF_IO);
}

/* The pins alone: the STM32 drives the bus (PG0 high, OCTOSPI AF, PSRAM CS driven high). */
static void pins_to_stm32(void)
{
    HAL_GPIO_WritePin(ICE_FLASH_OWN_PORT, ICE_FLASH_OWN_PIN, GPIO_PIN_SET);  /* PG0=1 */
    octospi_pins(1);
    /* PSRAM CS as a driven GPIO, idle high (deselected). */
    CS_HIGH();
    pin_mode(PSRAM_CS_PORT, PSRAM_CS_PIN, 1u, 2u /* high */, 0u);
    CS_HIGH();
}

/* The pins alone: tristate the STM32 side and drop PG0 so the iCE40 drives. */
static void pins_to_ice40(void)
{
    octospi_pins(0);                                   /* SCLK/IO -> Hi-Z */
    pin_mode(PSRAM_CS_PORT, PSRAM_CS_PIN, 3u, 0u, 0u); /* PSRAM CS -> Hi-Z */
    HAL_GPIO_WritePin(ICE_FLASH_OWN_PORT, ICE_FLASH_OWN_PIN, GPIO_PIN_RESET); /* PG0=0 */
}

/* ---- owner token + depth (bus_owner.h) ----------------------------------
   Every STM32 user is on the hw worker task, so a take from another task is a bug, not a race
   to arbitrate: it is counted and logged (with the caller's address) rather than asserted, since
   resetting the pod mid-capture would be worse than the transfer it might corrupt. */
static bus_owner_t s_bus;
#define BUS_LOG_MAX 8u          /* log the first few violations, then only count them */

static const void *bus_token(void)
{
    return xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED ? NULL
                                                                  : (const void *)xTaskGetCurrentTaskHandle();
}

static void bus_note(uint32_t before, const char *what, void *caller)
{
    if (s_bus.violations == before || s_bus.violations > BUS_LOG_MAX) return;
    LOG_W("[psram] bus %s broke the ownership rules (depth %u, caller %p, %lu so far)\n",
          what, (unsigned)s_bus.depth, caller, (unsigned long)s_bus.violations);
}

void psram_bus_acquire(void)
{
    uint32_t v = s_bus.violations;
    if (bus_owner_take(&s_bus, bus_token())) pins_to_stm32();
    bus_note(v, "acquire", __builtin_return_address(0));
}

void psram_bus_release(void)
{
    uint32_t v = s_bus.violations;
    if (bus_owner_give(&s_bus, bus_token())) pins_to_ice40();
    bus_note(v, "release", __builtin_return_address(0));
}

void psram_bus_handover(void)
{
    uint32_t v = s_bus.violations;
    int dropped = bus_owner_handover(&s_bus);
    pins_to_ice40();
    if (dropped && s_bus.violations != v && s_bus.violations <= BUS_LOG_MAX)
        LOG_W("[psram] bus handed to the iCE40 with %d hold(s) still open (caller %p)\n",
              dropped, __builtin_return_address(0));
}

void psram_bus_park(void) { pins_to_stm32(); }

uint32_t psram_bus_violations(void) { return s_bus.violations; }
unsigned psram_bus_depth(void)      { return s_bus.depth; }

/* Park the PSRAM chip-select DRIVEN HIGH (deselected) with SCLK/IO left tristated.  Used
 * during an iCE40 WARMBOOT: the config flash and PSRAM share SCLK/SO/SI (see the .pcf),
 * so if the PSRAM /CS floats low the initialised PSRAM also answers the iCE40's 0x03
 * config-read and corrupts the bitstream (no sync word -> warmboot fails).  The iCE40's
 * own psram_cs pad is Hi-Z in config mode, so the STM32 must hold /CS high here. */
void psram_cs_park_high(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = PSRAM_CS_PIN; HAL_GPIO_Init(PSRAM_CS_PORT, &g);
    HAL_GPIO_WritePin(PSRAM_CS_PORT, PSRAM_CS_PIN, GPIO_PIN_SET);   /* PSRAM /CS = high */
}

/* ---- boot /CE-net probe (iCE40-reaches-PSRAM self-test) ------------------
   Release the STM32's drive of the shared bus and hand it to the iCE40 (PG0=0),
   but keep the PSRAM /CS pin (on the shared /CE net) as an INPUT with a pull-up.
   With the iCE40 told to force its /CS low (CMD_PSRAM_CS), the STM32 can then sense
   whether that drive reaches the net: read 0 => the iCE40 pulls /CE low (pad45
   reaches the net); read 1 => the pull-up wins, the iCE40's drive never arrives
   (pad45 -> U7 /CE open) — the "iCE40 can't write PSRAM" root cause. */
void psram_ce_probe_begin(void)
{
    GPIO_InitTypeDef g = {0};
    octospi_pins(0);                                                          /* SCLK/IO -> Hi-Z */
    HAL_GPIO_WritePin(ICE_FLASH_OWN_PORT, ICE_FLASH_OWN_PIN, GPIO_PIN_RESET); /* PG0=0: iCE40 owns bus */
    g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = PSRAM_CS_PIN; HAL_GPIO_Init(PSRAM_CS_PORT, &g);                   /* PSRAM CS -> input + pull-up */
}
int  psram_ce_probe_read(void)   /* 1 = net high (iCE40 does NOT reach it), 0 = net low (reaches it) */
{
    return (HAL_GPIO_ReadPin(PSRAM_CS_PORT, PSRAM_CS_PIN) == GPIO_PIN_SET) ? 1 : 0;
}
/* Read all six shared PSRAM-bus lines as GPIO inputs (call between
   psram_ce_probe_begin/_end, with the iCE40 forcing its known pattern).
   Bit layout: b0=/CS (PSRAM CS pin) b1=SCLK b2=IO0 b3=IO1 b4=IO2 b5=IO3. */
uint8_t psram_bus_read_lines(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = XSPI_SCLK_PIN; HAL_GPIO_Init(XSPI_SCLK_PORT, &g);
    g.Pin = XSPI_IO0_PIN;  HAL_GPIO_Init(XSPI_IO0_PORT,  &g);
    g.Pin = XSPI_IO1_PIN;  HAL_GPIO_Init(XSPI_IO1_PORT,  &g);
    g.Pin = XSPI_IO2_PIN;  HAL_GPIO_Init(XSPI_IO2_PORT,  &g);
    g.Pin = XSPI_IO3_PIN;  HAL_GPIO_Init(XSPI_IO3_PORT,  &g);
    uint8_t v = 0;
    if (HAL_GPIO_ReadPin(PSRAM_CS_PORT, PSRAM_CS_PIN)) v |= 0x01;
    if (HAL_GPIO_ReadPin(XSPI_SCLK_PORT, XSPI_SCLK_PIN)) v |= 0x02;
    if (HAL_GPIO_ReadPin(XSPI_IO0_PORT,  XSPI_IO0_PIN))  v |= 0x04;
    if (HAL_GPIO_ReadPin(XSPI_IO1_PORT,  XSPI_IO1_PIN))  v |= 0x08;
    if (HAL_GPIO_ReadPin(XSPI_IO2_PORT,  XSPI_IO2_PIN))  v |= 0x10;
    if (HAL_GPIO_ReadPin(XSPI_IO3_PORT,  XSPI_IO3_PIN))  v |= 0x20;
    return v;
}

void psram_ce_probe_end(void)
{
    pins_to_stm32();       /* restore: PG0=1, OCTOSPI AF, PSRAM CS driven high */
}

/* GPIO CE cannot be released automatically by OCTOSPI. Keep setup, copies,
 * abort and XIP transitions outside the pulse. Use the 4-byte FIFO threshold
 * instead of HAL byte polling or waiting for DMA completion interrupts.
 * The system timebase enables CYCCNT before PSRAM initialization. */
static int xspi_xfer(uint8_t instr, uint32_t inst_mode, uint32_t addr_mode,
                     uint32_t addr, uint32_t data_mode, uint32_t dummy,
                     uint8_t *buf, uint32_t len, int is_read)
{
    uint32_t words[PSRAM_MAX_BURST / 4u];
    GPIO_TypeDef *port = PSRAM_CS_PORT;
    const uint32_t pin = PSRAM_CS_PIN;
    XSPI_TypeDef *x = hxspi.Instance;
    const uint32_t budget = (SystemCoreClock / 1000000u) * 13u / 2u;
    if (!x || !budget || !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ||
        !(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) ||
        len > sizeof(words) || (len && !buf)) return -1;
    if (len && !is_read) memcpy(words, buf, len);

    const xspi_guard_tok_t g = xspi_guard_enter();
    int result = -1;
    if (!g.ok) goto out;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (hxspi.State != HAL_XSPI_STATE_READY || (x->SR & XSPI_SR_BUSY) ||
        (x->DCR2 & XSPI_DCR2_PRESCALER) != hxspi.Init.ClockPrescaler) {
        __set_PRIMASK(irq);
        goto out;
    }
    x->FCR = XSPI_FCR_CTCF | XSPI_FCR_CTEF;
    MODIFY_REG(x->CR, XSPI_CR_FMODE | XSPI_CR_MSEL, is_read ? XSPI_CR_FMODE_0 : 0u);
    if (len) x->DLR = len - 1u;
    x->CCR = inst_mode | addr_mode | data_mode |
             (addr_mode ? HAL_XSPI_ADDRESS_24_BITS : 0u);
    MODIFY_REG(x->TCR, XSPI_TCR_DCYC, dummy);

    uint32_t off = 0;
    uint32_t start = DWT->CYCCNT;
    port->BSRR = pin << 16;
    __DSB();
    x->IR = instr;
    if (addr_mode) x->AR = addr;
    for (;;) {
        uint32_t sr = x->SR;
        if ((sr & XSPI_SR_TEF) || DWT->CYCCNT - start >= budget) break;
        if (off == len) {
            if (!(sr & XSPI_SR_TCF)) continue;
            result = 0;
            break;
        }
        /* At end-of-read TCF can leave fewer than four bytes in FIFO. */
        if (!(sr & XSPI_SR_FTF) && !(is_read && (sr & XSPI_SR_TCF))) continue;
        if (is_read && !(sr & XSPI_SR_FLEVEL)) continue;
        if (len - off >= 4u) {
            if (is_read) words[off / 4u] = x->DR;
            else x->DR = words[off / 4u];
            off += 4u;
        } else {
            volatile uint8_t *dr = (volatile uint8_t *)&x->DR;
            if (is_read) ((uint8_t *)words)[off] = *dr;
            else *dr = ((uint8_t *)words)[off];
            ++off;
        }
    }
    port->BSRR = pin;
    __DSB();
    __set_PRIMASK(irq);
    if (result) HAL_XSPI_Abort(&hxspi);
    else x->FCR = XSPI_FCR_CTCF;
out:
    xspi_guard_exit(g);
    if (!result && is_read && len) memcpy(buf, words, len);
    return result;
}

static int cmd_simple(uint8_t instr)   /* single-line, instruction only */
{
    return xspi_xfer(instr, HAL_XSPI_INSTRUCTION_1_LINE, HAL_XSPI_ADDRESS_NONE,
                     0, HAL_XSPI_DATA_NONE, 0, NULL, 0, 0);
}

/* Reset the PSRAM to STANDARD-SPI standby (the fresh-power-up state), WITHOUT re-entering
 * QPI — the QPI-then-single-line 0x66/0x99 sequence.  Used BEFORE an iCE40 warmboot: the
 * config flash and PSRAM share SCK/SO/SI (see the .pcf), and a QPI-mode PSRAM can mis-latch
 * stray clocks during the reconfig and drive IO0 (= SPI_SO, the line the config controller
 * reads the bitstream on) — which is why cold-boot (PSRAM idle in SPI) works but a runtime
 * warmboot fails.  In standard SPI the PSRAM ignores partial/deselected traffic.  Call
 * psram_init() after the warmboot to put it back in QPI for the gateware. */
void psram_reset_to_spi(void)
{
    pins_to_stm32();                                /* STM32 owns the bus; OCTOSPI AF; /CS driven */
    xspi_xfer(0x66, HAL_XSPI_INSTRUCTION_4_LINES, HAL_XSPI_ADDRESS_NONE, 0,
              HAL_XSPI_DATA_NONE, 0, NULL, 0, 0);   /* QPI RSTEN (recovers a QPI-stuck part) */
    xspi_xfer(0x99, HAL_XSPI_INSTRUCTION_4_LINES, HAL_XSPI_ADDRESS_NONE, 0,
              HAL_XSPI_DATA_NONE, 0, NULL, 0, 0);   /* QPI RST  */
    sleep_min_ms(1);
    cmd_simple(0x66);                               /* SPI RSTEN */
    cmd_simple(0x99);                               /* SPI RST  */
    sleep_min_ms(1);
    /* left in standard SPI mode (no 0x35) */
}

int psram_read(uint32_t addr, uint8_t *buf, uint32_t len)   /* QPI 0xEB, chunked */
{
    const uint32_t chunk = psram_chunk(s_tcem_chunk, burst_limit());
    if (!chunk) return -1;
    for (uint32_t off = 0; off < len; off += chunk) {
        uint32_t n = len - off < chunk ? len - off : chunk;
        if (xspi_xfer(0xEB, HAL_XSPI_INSTRUCTION_4_LINES, HAL_XSPI_ADDRESS_4_LINES,
                      addr + off, HAL_XSPI_DATA_4_LINES, QREAD_DUMMY,
                      buf + off, n, 1) != 0)
            return -1;
    }
    return 0;
}

int psram_write(uint32_t addr, const uint8_t *buf, uint32_t len)  /* QPI 0x38; bus must be acquired */
{
    psram_regions_dirty(addr, len, "a PSRAM write by the firmware");   /* callers may name it first */
    const uint32_t chunk = burst_limit();
    if (!chunk) return -1;
    for (uint32_t off = 0; off < len; off += chunk) {
        uint32_t n = len - off < chunk ? len - off : chunk;
        if (xspi_xfer(0x38, HAL_XSPI_INSTRUCTION_4_LINES, HAL_XSPI_ADDRESS_4_LINES,
                      addr + off, HAL_XSPI_DATA_4_LINES, 0,
                      (uint8_t *)(buf + off), n, 0) != 0)
            return -1;
    }
    return 0;
}

PSRAM_COLD int psram_init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /* PG0 (bus-own) + the flash CS as GPIO outputs; take the bus, deselect flash. */
    g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = ICE_FLASH_OWN_PIN; HAL_GPIO_Init(ICE_FLASH_OWN_PORT, &g);
    HAL_GPIO_WritePin(ICE_FLASH_OWN_PORT, ICE_FLASH_OWN_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ICE_FLASH_CS_PORT, ICE_FLASH_CS_PIN, GPIO_PIN_SET);
    g.Pin = ICE_FLASH_CS_PIN; HAL_GPIO_Init(ICE_FLASH_CS_PORT, &g);
    HAL_GPIO_WritePin(ICE_FLASH_CS_PORT, ICE_FLASH_CS_PIN, GPIO_PIN_SET);

    pins_to_stm32();       /* OCTOSPI pins -> AF, PSRAM CS -> driven high */

    /* OCTOSPI1 kernel clock = HCLK (250 MHz). */
    pclk.PeriphClockSelection = RCC_PERIPHCLK_OSPI;
    pclk.OspiClockSelection = RCC_OSPICLKSOURCE_HCLK;
    clk_sel(&pclk);
    __HAL_RCC_OSPI1_CLK_ENABLE();

    hxspi.Instance = OCTOSPI1;
    hxspi.Init.FifoThresholdByte = 4;
    hxspi.Init.MemoryMode = HAL_XSPI_SINGLE_MEM;
    hxspi.Init.MemoryType = HAL_XSPI_MEMTYPE_APMEM;
    /* APS6404L is 64 Mbit = 8 MBYTES.  The HAL_XSPI_SIZE_* macros are in mega-BITS
       (HAL_XSPI_SIZE_8MB == 8 Mbit == 1 MByte!), so the old HAL_XSPI_SIZE_8MB set
       DEVSIZE for a 1 MByte device — any STM32 XSPI access at/above 0x100000 then
       HAL-errored (and poisoned the peripheral so later reads failed too).  This was
       the real "iCE40 high-address write bug": the iCE40 masters its own QPI writes so
       it always reached the full 8 MB, but the STM32 read-back (and the no-write
       sentinel write) were capped at 1 MB.  64 Mbit = 8 MByte = the true device size. */
    hxspi.Init.MemorySize = HAL_XSPI_SIZE_64MB;   /* 64 Mbit = 8 MByte (APS6404L) */
    hxspi.Init.ChipSelectHighTimeCycle = 1;
    hxspi.Init.FreeRunningClock = HAL_XSPI_FREERUNCLK_DISABLE;
    hxspi.Init.ClockMode = HAL_XSPI_CLOCK_MODE_0;
    /* SCLK = 250 MHz / (prescaler+1).  The APS6404L caps Read (0x03) and Read ID
       (0x9F) at 33 MHz (tCLK >= 30.3 ns, datasheet Table 10) — and 0x9F has ZERO
       wait cycles, so an over-fast clock samples SO before the PSRAM drives it
       and reads 0xFF.  /10 = 25 MHz stays in spec for every command we issue
       (0xEB/0x38 allow 84-133 MHz) with margin for the shared, series-R bus. */
    hxspi.Init.ClockPrescaler = PSRAM_BOOT_PRESCALER;
    hxspi.Init.SampleShifting = HAL_XSPI_SAMPLE_SHIFT_NONE;
    hxspi.Init.DelayHoldQuarterCycle = HAL_XSPI_DHQC_DISABLE;
    hxspi.Init.ChipSelectBoundary = HAL_XSPI_BONDARYOF_NONE;
    const xspi_guard_tok_t guard = xspi_guard_enter();
    int ready = guard.ok && HAL_XSPI_Init(&hxspi) == HAL_OK &&
                HAL_XSPI_SetClockPrescaler(&hxspi, PSRAM_BOOT_PRESCALER) == HAL_OK;
    xspi_guard_exit(guard);
    if (!ready) {
        LOG_E("[psram] OCTOSPI init failed\n");
        return -1;
    }
    LOG_BOOT("[psram] SCLK %lu kHz (HCLK %lu kHz / %lu) [0x9F/0x03 max 33 MHz]\n",
             (unsigned long)(HAL_RCC_GetHCLKFreq() / (hxspi.Init.ClockPrescaler + 1) / 1000),
             (unsigned long)(HAL_RCC_GetHCLKFreq() / 1000),
             (unsigned long)(hxspi.Init.ClockPrescaler + 1));

    /* Reset the device to SPI standby REGARDLESS of its current mode.  A DFU
       reflash resets the STM32 but NOT the PSRAM (it stays on +3V3), so if any
       prior firmware ever entered QPI (0x35) the device is still latched in QPI
       across every reboot — and single-line 0x66/0x99 are not understood in QPI,
       so the ID read would stay 0xFF forever.  Issue RSTEN/RST in QUAD framing
       first (recovers a QPI-stuck device, datasheet Fig.18), then in single-line
       framing (the normal power-up SPI case).  A quad command sent to an SPI-mode
       device is just an aborted partial command on CS-high — harmless. */
    if (xspi_xfer(0x66, HAL_XSPI_INSTRUCTION_4_LINES, HAL_XSPI_ADDRESS_NONE, 0,
                  HAL_XSPI_DATA_NONE, 0, NULL, 0, 0) ||
        xspi_xfer(0x99, HAL_XSPI_INSTRUCTION_4_LINES, HAL_XSPI_ADDRESS_NONE, 0,
                  HAL_XSPI_DATA_NONE, 0, NULL, 0, 0)) return -1;
    sleep_min_ms(1);
    if (cmd_simple(0x66) || cmd_simple(0x99)) return -1;
    sleep_min_ms(1);

    uint8_t id[8] = {0};
    if (xspi_xfer(0x9F, HAL_XSPI_INSTRUCTION_1_LINE, HAL_XSPI_ADDRESS_1_LINE,
                  0, HAL_XSPI_DATA_1_LINE, 0, id, sizeof(id), 1) != 0) {
        LOG_E("[psram] ID read failed\n");
        return -1;
    }
    LOG_BOOT("[psram] ID: %02x %02x %02x %02x %02x %02x %02x %02x\n",
             id[0], id[1], id[2], id[3], id[4], id[5], id[6], id[7]);
    if (id[0] != 0x0D || id[1] != 0x5D) {
        LOG_E("[psram] unexpected ID (want MFID 0x0D / KGD 0x5D) — check CS/bus/power\n");
        return -1;
    }
    if (cmd_simple(0x35) != 0) return -1;   /* enter QPI */

    LOG_BOOT("[psram] APS6404L up (QPI, GPIO-CS indirect, %lu MB, SCLK %lu MHz, "
             "read %luB FIFO)\n",
             (unsigned long)(PSRAM_SIZE >> 20),
             (unsigned long)(HAL_RCC_GetHCLKFreq() / (hxspi.Init.ClockPrescaler + 1) / 1000000u),
             (unsigned long)psram_chunk(s_tcem_chunk, burst_limit()));
    return 0;
}

/* ---- bus/CS diagnostics ---------------------------------------------- */

static int rd(GPIO_TypeDef *port, uint16_t pin)
{
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1 : 0;
}

/* Sample the shared quad bus + PSRAM CS as plain GPIO inputs with the given
   pull, then report the levels.  With a pull-down, any line that still reads 1
   is being ACTIVELY DRIVEN high (by the iCE40, or the PSRAM if selected). */
PSRAM_COLD static void diag_sample_bus(const char *when, uint32_t pull)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_INPUT; g.Pull = pull; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = XSPI_SCLK_PIN; HAL_GPIO_Init(XSPI_SCLK_PORT, &g);
    g.Pin = XSPI_IO0_PIN;  HAL_GPIO_Init(XSPI_IO0_PORT, &g);
    g.Pin = XSPI_IO1_PIN;  HAL_GPIO_Init(XSPI_IO1_PORT, &g);
    g.Pin = XSPI_IO2_PIN;  HAL_GPIO_Init(XSPI_IO2_PORT, &g);
    g.Pin = XSPI_IO3_PIN;  HAL_GPIO_Init(XSPI_IO3_PORT, &g);
    for (volatile int i = 0; i < 1000; i++) { __NOP(); }   /* let pulls settle */
    printf("[psram-diag] bus (%s): SCLK=%d IO0=%d IO1=%d IO2=%d IO3=%d\n", when,
           rd(XSPI_SCLK_PORT, XSPI_SCLK_PIN), rd(XSPI_IO0_PORT, XSPI_IO0_PIN),
           rd(XSPI_IO1_PORT, XSPI_IO1_PIN),   rd(XSPI_IO2_PORT, XSPI_IO2_PIN),
           rd(XSPI_IO3_PORT, XSPI_IO3_PIN));
}

/* Force the iCE40 into reset (CRESET=PF13 low) so every iCE40 pin — including
   psram_cs (pad 45) on the CE net — is guaranteed Hi-Z. */
static void hold_ice40_reset(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(ICE_CRESET_PORT, ICE_CRESET_PIN, GPIO_PIN_RESET);
    g.Pin = ICE_CRESET_PIN; HAL_GPIO_Init(ICE_CRESET_PORT, &g);
    HAL_GPIO_WritePin(ICE_CRESET_PORT, ICE_CRESET_PIN, GPIO_PIN_RESET);
    sleep_min_ms(2);
}

/* One-shot, all-in-one diagnostic for the '0xFF ID' failure.  In one run it
   reports: (0) arbitration pins, (1) shared-bus health via the config-flash ID
   (same OCTOSPI + SCLK/IO0/IO1 as the PSRAM — only the CS pin differs), (2) who
   drives the data bus iCE40-running vs -in-reset, (3) CS pin->CE net continuity,
   and (4) the PSRAM ID with the iCE40 held off the bus.

   How to read the result:
   - flash-id != EF..  => shared bus/OCTOSPI broken (not PSRAM-specific).
   - flash-id OK, CE pin reads 0 => the CS pin/trace to the CE net is open.
   - flash-id OK, CE pin reads 1, ID still 0xFF => CE reaches the CS pin but the PSRAM
     never answers: R16/CE-to-U7 open, U7 power, or a dead/cold-joint U7. */
PSRAM_COLD int psram_diag(void)
{
    GPIO_InitTypeDef g = {0};
    uint8_t fid[3] = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    printf("[psram-diag] PG0(bus_own)=%d CRESET(PF13)=%d CDONE(PF14)=%d\n",
           rd(ICE_FLASH_OWN_PORT, ICE_FLASH_OWN_PIN),
           rd(ICE_CRESET_PORT, ICE_CRESET_PIN),
           rd(ICE_CDONE_PORT, ICE_CDONE_PIN));

    /* (0) Who drives the bus with the iCE40 still running from boot. */
    diag_sample_bus("iCE40 running, pull-down", GPIO_PULLDOWN);

    /* (1) Shared-bus health: read the config-flash JEDEC ID (EF 40 17) over the
       SAME OCTOSPI + SCLK/IO0/IO1 the PSRAM uses.  Self-contained (acquires and
       releases the bus, holds/releases the iCE40 internally). */
    if (ice40_flash_read_id(fid) == 0 && fid[0] == 0xEF)
        printf("[psram-diag] bus health: flash-id = %02x %02x %02x  => OCTOSPI + shared SCLK/IO0/IO1 OK\n",
               fid[0], fid[1], fid[2]);
    else
        printf("[psram-diag] bus health: flash-id = %02x %02x %02x  => SHARED BUS/OCTOSPI PROBLEM (not PSRAM-specific)\n",
               fid[0], fid[1], fid[2]);

    hold_ice40_reset();

    /* (2) Data-bus drivers with the iCE40 now off the bus. */
    diag_sample_bus("iCE40 in reset, pull-down", GPIO_PULLDOWN);

    /* (3) PSRAM CS pin -> CE net continuity.  CE (U7.1) has R17 (10k) pull-up to 3V3 via
       R16.  Read the CS pin as input+pull-down: 1 => it reaches the pulled-up CE net
       (trace to the net is intact — meter R16->U7.1 to confirm CE reaches the
       chip); 0 => the pin/trace to the CE net is OPEN. */
    g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLDOWN; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = PSRAM_CS_PIN; HAL_GPIO_Init(PSRAM_CS_PORT, &g);
    for (volatile int i = 0; i < 4000; i++) { __NOP(); }
    int ce_pd = rd(PSRAM_CS_PORT, PSRAM_CS_PIN);
    printf("[psram-diag] CE pin input+pull-down = %d  => %s\n", ce_pd,
           ce_pd ? "reaches the CE pull-up net (CS pin OK; meter R16->U7.1)"
                 : "OPEN — CS pin/trace not tied to the CE net");

    /* (4) Probe the PSRAM ID with the iCE40 guaranteed off the bus. */
    printf("[psram-diag] probing PSRAM ID (iCE40 held in reset)...\n");
    int rc = psram_init();          /* prints SCLK + the 8 ID bytes */

    /* (5) If the ID is good, run the quad write/read pattern test WHILE the iCE40
       is still held in reset.  psram-test runs it with the iCE40 running; doing
       it here isolates whether a data-path corruption (e.g. one IO lane) is the
       iCE40 driving the bus or a genuine OCTOSPI/wiring issue. */
    if (rc == 0) {
        printf("[psram-diag] ID ok — quad pattern test (iCE40 still in reset)...\n");
        rc = psram_test();
    }

    /* Hand the bus back and release the iCE40 (PG0 low BEFORE CRESET high, else
       the iCE40 wakes into a bus it can't read its own config flash on). */
    psram_bus_handover();
    HAL_GPIO_WritePin(ICE_CRESET_PORT, ICE_CRESET_PIN, GPIO_PIN_SET);
    printf("[psram-diag] iCE40 released (reconfigures from flash)\n");
    return rc;
}

PSRAM_COLD int psram_test(void)
{
    uint8_t wbuf[256], rbuf[256];
    for (int i = 0; i < 256; i++) wbuf[i] = (uint8_t)(i ^ 0xA5);
    if (psram_write(0, wbuf, sizeof(wbuf)) != 0) { printf("[psram] write failed\n"); return -1; }
    memset(rbuf, 0, sizeof(rbuf));
    if (psram_read(0, rbuf, sizeof(rbuf)) != 0) { printf("[psram] read failed\n"); return -1; }
    if (memcmp(wbuf, rbuf, sizeof(wbuf)) != 0) {
        int first = -1, nbad = 0;
        for (int i = 0; i < 256; i++)
            if (wbuf[i] != rbuf[i]) { if (first < 0) first = i; nbad++; }
        printf("[psram] pattern mismatch: %d/256 differ, first@%d\n", nbad, first);
        printf("[psram]  wrote:");
        for (int i = 0; i < 16; i++) printf(" %02x", wbuf[i]);
        printf("\n[psram]  read :");
        for (int i = 0; i < 16; i++) printf(" %02x", rbuf[i]);
        printf("\n[psram]  xor  :");   /* set bits => which lanes flipped */
        for (int i = 0; i < 16; i++) printf(" %02x", (uint8_t)(wbuf[i] ^ rbuf[i]));
        printf("\n");
        return -1;
    }
    printf("[psram] pattern test ok\n");
    return 0;
}

/* ---- read-throughput benchmark + runtime clock (console psram-bench/psram-clk)
   PSRAM is the real capture data path (iCE40 streams samples in, the STM32 reads
   them back over OCTOSPI), so this measures the actual read-back rate and checks
   the data is still correct at the current clock. */
int psram_bench(uint32_t total_kb)
{
    /* The console owns the heavy gate here, as for psram-addrtest. */
    enum { BENCH_BYTES = 4096 };
    _Static_assert(ADC_POOL_SCRATCH_BYTES >= BENCH_BYTES, "benchmark scratch");
    uint8_t *buf = adc_pool_scratch();
    if (total_kb == 0) total_kb = 256;
    uint32_t total = total_kb * 1024u;
    uint32_t sclk  = HAL_RCC_GetHCLKFreq() / (hxspi.Init.ClockPrescaler + 1);

    psram_bus_acquire();

    /* Integrity: write a known 4 KB pattern, read it back, verify — so a fast but
       corrupt read (e.g. an over-clocked bus) shows up as integrity=FAIL. */
    for (int i = 0; i < 4096; i++) buf[i] = (uint8_t)(i * 31 + 7);
    bool ok = (psram_write(0, buf, 4096) == 0);
    memset(buf, 0, 4096);
    ok = ok && (psram_read(0, buf, 4096) == 0);
    for (int i = 0; ok && i < 4096; i++) if (buf[i] != (uint8_t)(i * 31 + 7)) ok = false;

    /* Speed: read `total` bytes sequentially (the normal 64-byte tCEM path). */
    uint64_t t0 = time_us_64();
    uint32_t done = 0;
    int rc = 0;
    while (done < total) {
        uint32_t n = (total - done < BENCH_BYTES) ? (total - done) : BENCH_BYTES;
        if (psram_read(done % PSRAM_SIZE, buf, n) != 0) { rc = -1; break; }
        done += n;
    }
    uint64_t t1 = time_us_64();
    psram_bus_release();

    if (rc != 0) { printf("[psram-bench] read failed\n"); return -1; }
    uint32_t us   = (uint32_t)(t1 - t0); if (!us) us = 1;
    uint32_t kbps = (uint32_t)(((uint64_t)total * 1000u) / us);
    printf("[psram-bench] SCLK %lu MHz quad, %u-B chunks: integrity=%s, "
           "read %lu KB in %lu us => %lu.%02lu MB/s\n",
           (unsigned long)(sclk / 1000000u), (unsigned)psram_chunk(s_tcem_chunk, burst_limit()), ok ? "OK" : "FAIL",
           (unsigned long)total_kb, (unsigned long)us,
           (unsigned long)(kbps / 1000), (unsigned long)((kbps % 1000) / 10));
    return ok ? 0 : -1;
}

/* Re-init OCTOSPI at a new clock prescaler (SCLK = HCLK/(presc+1)); returns SCLK
   Hz or 0.  For sweeping the PSRAM read clock from the console (psram-clk). */
uint32_t psram_set_prescaler(uint32_t presc)
{
    uint32_t hclk = HAL_RCC_GetHCLKFreq();
    if (!hxspi.Instance || !psram_limit(hclk, presc)) return 0;
    psram_bus_acquire();
    const xspi_guard_tok_t g = xspi_guard_enter();
    int ok = g.ok && HAL_XSPI_SetClockPrescaler(&hxspi, presc) == HAL_OK;
    xspi_guard_exit(g);
    psram_bus_release();
    return ok ? hclk / (presc + 1u) : 0;
}

uint32_t psram_set_chunk(uint32_t n)
{
    s_tcem_chunk = psram_chunk(n, burst_limit());
    return s_tcem_chunk;
}
