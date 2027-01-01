/*
 * i2c_bus.c — STM32 I2C1 master for the power/IO bus (PB8 SCL / PB9 SDA), and I2C2 for the
 * analog module bus of digital v3r3 (PF1 SCL / PF0 SDA).
 *
 * The I2C1 kernel clock is sourced from HSI (64 MHz) so the TIMINGR value below
 * is independent of the PLL/SYSCLK configuration.  TIMINGR = 0xF0420F17 gives a
 * ~100 kHz SCL (PRESC=15 -> 250 ns tick; SCLL=24, SCLH=16 ticks; SDADEL=2,
 * SCLDEL=5) — conservative for bring-up; can be raised to 400 kHz once proven.
 */
#include "link_stats.h"
#include "i2c_bus.h"
#include "fault_inject.h"
#include "clk_sel.h"
#include "tca9554.h"
#include "stm32h5xx_hal.h"
#include "board_pins.h"
#include "pico_compat.h"
#include "signal_engine.h"   /* dac_quad_c_level, dac_quad_route */
#include "dac_quad.h"        /* analog v3r2: no U55, a DAC8554 channel per output */
#include "board_caps.h"     /* board_caps()->analog: K5, the R81 shunt (module EEPROM) */
#include "module_link.h"     /* module_power_on: U58 is unpowered with the module off */
#include "cloud_client.h"    /* cloud_client_request_caps_resend: the ADC fit follows the range */

#include "FreeRTOS.h"
#include "task.h"
#include "bp_log.h"

#include <stdio.h>
#include <string.h>

#define I2C_TIMING_100K   0xF0420F17u
#define I2C_TIMEOUT_MS    20u

/* One I2C master: the main power/IO bus (I2C1) or the module bus (I2C2, digital v3r3). */
typedef struct {
    I2C_HandleTypeDef h;
    I2C_TypeDef      *inst;
    TaskHandle_t volatile owner;
    volatile HAL_StatusTypeDef result;
    GPIO_TypeDef     *scl_port;
    uint16_t          scl_pin;
    GPIO_TypeDef     *sda_port;
    uint16_t          sda_pin;
    uint8_t           af;
    const char       *name;           /* "I2C1", "I2C2" for the log */
    bool              ready;
    bool              held_low;       /* both lines driven low, no transfers (i2c_bus_hold_low) */
    volatile uint32_t clear_count;
    int               clear_last_rc;
    bool              clear_log_pending;
} i2c_ctx_t;

static i2c_ctx_t s_bus[I2C_BUS__COUNT] = {
    [I2C_BUS_MAIN]   = { .inst = PWR_I2C, .scl_port = PWR_I2C_SCL_PORT, .scl_pin = PWR_I2C_SCL_PIN,
                         .sda_port = PWR_I2C_SDA_PORT, .sda_pin = PWR_I2C_SDA_PIN,
                         .af = PWR_I2C_AF, .name = "I2C1" },
    [I2C_BUS_MODULE] = { .inst = MOD_I2C, .scl_port = MOD_I2C_SCL_PORT, .scl_pin = MOD_I2C_SCL_PIN,
                         .sda_port = MOD_I2C_SDA_PORT, .sda_pin = MOD_I2C_SDA_PIN,
                         .af = MOD_I2C_AF, .name = "I2C2" },
};

static i2c_ctx_t *bus_ctx(i2c_bus_id_t bus)
{
    return &s_bus[(unsigned)bus < I2C_BUS__COUNT ? bus : I2C_BUS_MAIN];
}

/* The hardware worker owns both buses. Balance nested suspensions for the
   pin mode changes and the polling fallback, even inside a suspended caller. */
static inline void i2c_enter(void) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) vTaskSuspendAll();
}
static inline void i2c_leave(void) {
    if (xTaskGetSchedulerState() == taskSCHEDULER_SUSPENDED) xTaskResumeAll();
}

/* ---- bus clear (see i2c_bus.h) -------------------------------------------- */

/* An injected fault holds this line of the power bus low: nothing the master does moves it. */
static bool fault_holds(const void *bus, fi_id_t line)
{
    return ((const i2c_ctx_t *)bus)->inst == PWR_I2C && fi_on(line);
}
static void bc_set_scl(void *ctx, bool high)
{
    if (fault_holds(ctx, FI_I2C_SCL)) high = false;
    i2c_ctx_t *b = ctx;
    b->scl_port->BSRR = high ? (uint32_t)b->scl_pin : ((uint32_t)b->scl_pin << 16);
}
static void bc_set_sda(void *ctx, bool high)
{
    if (fault_holds(ctx, FI_I2C_STUCK)) high = false;
    i2c_ctx_t *b = ctx;
    b->sda_port->BSRR = high ? (uint32_t)b->sda_pin : ((uint32_t)b->sda_pin << 16);
}
static bool bc_get_scl(void *ctx) { i2c_ctx_t *b = ctx; return (b->scl_port->IDR & b->scl_pin) != 0u; }
static bool bc_get_sda(void *ctx)
{
    i2c_ctx_t *b = ctx;
    if (b->inst == PWR_I2C && fi_on(FI_I2C_STUCK)) return false;   /* a chip that never lets go */
    return (b->sda_port->IDR & b->sda_pin) != 0u;
}
static void bc_delay(void *ctx)   { (void)ctx; busy_wait_us(5); }   /* ~100 kHz */

static void i2c_pins_mode(i2c_ctx_t *b, uint32_t mode)
{
    GPIO_InitTypeDef gp = {0};
    gp.Mode = mode;
    gp.Pull = GPIO_NOPULL;                 /* the board has external pull-ups */
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    gp.Alternate = b->af;
    gp.Pin = b->scl_pin;
    HAL_GPIO_Init(b->scl_port, &gp);
    gp.Pin = b->sda_pin;
    HAL_GPIO_Init(b->sda_port, &gp);
}

static void bus_gpio_clk_enable(i2c_ctx_t *b)
{
    if (b->inst == I2C2) __HAL_RCC_GPIOF_CLK_ENABLE();
    else                 __HAL_RCC_GPIOB_CLK_ENABLE();
}

static bool bus_clk_enabled(i2c_ctx_t *b)
{
    return b->inst == I2C2 ? __HAL_RCC_I2C2_IS_CLK_ENABLED() : __HAL_RCC_I2C1_IS_CLK_ENABLED();
}

#if defined(BENCHPOD_FAULT_INJECTION)
static void fault_hold(void (*set)(void *, bool), uint16_t pin, GPIO_TypeDef *port, bool low)
{
    i2c_ctx_t *b = &s_bus[I2C_BUS_MAIN];
    GPIO_InitTypeDef gp = {0};
    bus_gpio_clk_enable(b);
    set(b, !low);
    gp.Mode = low ? GPIO_MODE_OUTPUT_OD : GPIO_MODE_AF_OD;
    gp.Pull = GPIO_NOPULL;
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    gp.Alternate = b->af;
    gp.Pin = pin;
    HAL_GPIO_Init(port, &gp);
}
/* As a chip that an ESD hit left in the middle of a byte: SDA low, whatever the master does. */
void i2c_bus_fault_hold_sda(bool low)
{
    fault_hold(bc_set_sda, s_bus[I2C_BUS_MAIN].sda_pin, s_bus[I2C_BUS_MAIN].sda_port, low);
}
/* As a chip that hangs while it stretches the clock. */
void i2c_bus_fault_hold_scl(bool low)
{
    fault_hold(bc_set_scl, s_bus[I2C_BUS_MAIN].scl_pin, s_bus[I2C_BUS_MAIN].scl_port, low);
}
#else
static inline void i2c_bus_fault_hold_sda(bool low) { (void)low; }
static inline void i2c_bus_fault_hold_scl(bool low) { (void)low; }
#endif

/* Take the pins from the peripheral, run the bus clear on them as open-drain
   GPIO, hand them back as AF4.  The caller re-inits the peripheral.
   Pins are released (ODR high) BEFORE the mode switch so there is no glitch. */
static int i2c_bus_clear_pins(i2c_ctx_t *b)
{
    const i2c_busclear_io_t io = { bc_set_scl, bc_set_sda, bc_get_scl, bc_get_sda, bc_delay, b };
    bus_gpio_clk_enable(b);
    if (bus_clk_enabled(b)) b->inst->CR1 &= ~I2C_CR1_PE;
    bc_set_scl(b, true);
    bc_set_sda(b, true);
    i2c_pins_mode(b, GPIO_MODE_OUTPUT_OD);
    int rc = i2c_busclear_run(&io);
    i2c_pins_mode(b, GPIO_MODE_AF_OD);
    if (b->inst == PWR_I2C && fi_on(FI_I2C_STUCK)) i2c_bus_fault_hold_sda(true);
    if (b->inst == PWR_I2C && fi_on(FI_I2C_SCL)) i2c_bus_fault_hold_scl(true);
    b->clear_count++;
    b->clear_last_rc = rc;
    b->clear_log_pending = true;
    return rc;
}

/* No printf here: it runs with the scheduler suspended (i2c_enter). */
static int i2c_hw_init(i2c_ctx_t *b)
{
    b->h.Instance = b->inst;
    b->h.Init.Timing = I2C_TIMING_100K;
    b->h.Init.OwnAddress1 = 0;
    b->h.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    b->h.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    b->h.Init.OwnAddress2 = 0;
    b->h.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    b->h.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    b->h.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&b->h) != HAL_OK) return -1;
    HAL_I2CEx_ConfigAnalogFilter(&b->h, I2C_ANALOGFILTER_ENABLE);
    return 0;
}

/* Print the result of the last bus clear, once, from task context. */
static void i2c_clear_log(i2c_ctx_t *b)
{
    if (!b->clear_log_pending) return;
    b->clear_log_pending = false;
    int rc = b->clear_last_rc;
    if (rc >= 0) {
        LOG_D("[i2c] %s bus clear #%lu: SDA free, %d SCL pulse(s) + STOP\n",
               b->name, (unsigned long)b->clear_count, rc);
    } else {
        LOG_W("[i2c] %s bus clear #%lu FAILED: %s still held low\n",
               b->name, (unsigned long)b->clear_count,
               rc == I2C_BUSCLEAR_SCL_STUCK ? "SCL" : "SDA");
    }
}

/* Only a stuck bus needs the full clear.  A plain NACK (probe of an empty
   address, HAL_ERROR + AF) is normal and only gets the PE toggle.
   HAL_I2C_IsDeviceReady reports "nobody answered" as HAL_ERROR + the TIMEOUT
   error bit, so a probe must not count that bit (`timeout_bit_counts`),
   or every scan of an empty address would clear the bus. */
static bool i2c_needs_bus_clear(i2c_ctx_t *b, HAL_StatusTypeDef st, bool timeout_bit_counts)
{
    if (st == HAL_BUSY || st == HAL_TIMEOUT) return true;
    uint32_t mask = HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO;
    if (timeout_bit_counts) mask |= HAL_I2C_ERROR_TIMEOUT;
    if (HAL_I2C_GetError(&b->h) & mask) return true;
    /* Between transfers both lines must be high.  SDA low = a slave stuck
       mid-byte. */
    return !bc_get_sda(b) || !bc_get_scl(b);
}

/* After a failed transaction with the IRQs disarmed.
   NACK: PE disable→enable toggle, keeps pin/timing config and resets the state
   machine.  Stuck bus: full bus clear + HAL re-init. */
static void i2c_recover(i2c_ctx_t *b, HAL_StatusTypeDef st, bool timeout_bit_counts)
{
    if (!i2c_needs_bus_clear(b, st, timeout_bit_counts)) {
        __HAL_I2C_DISABLE(&b->h);
        for (volatile int i = 0; i < 1000; i++) { __NOP(); }
        __HAL_I2C_ENABLE(&b->h);
        return;
    }
    (void)HAL_I2C_DeInit(&b->h);          /* PE off, State = RESET */
    (void)i2c_bus_clear_pins(b);
    b->ready = (i2c_hw_init(b) == 0);
}

int i2c_bus_init_on(i2c_bus_id_t bus)
{
    i2c_ctx_t *b = bus_ctx(bus);
    RCC_PeriphCLKInitTypeDef pclk = {0};

    if (b->held_low) return -1;            /* i2c_bus_release_low sets it up again */
    b->ready = false;

    /* Kernel clock = HSI (64 MHz), so the TIMINGR value does not depend on the PLL. */
    if (b->inst == I2C2) {
        pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C2;
        pclk.I2c2ClockSelection = RCC_I2C2CLKSOURCE_HSI;
    } else {
        pclk.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
        pclk.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
    }
    if (clk_sel(&pclk) != HAL_OK) {
        LOG_E("[i2c] ERROR: %s kernel clock config failed\n", b->name);
        return -1;
    }

    bus_gpio_clk_enable(b);
    if (b->inst == I2C2) __HAL_RCC_I2C2_CLK_ENABLE();
    else                 __HAL_RCC_I2C1_CLK_ENABLE();

    /* A reset mid-read can leave a slave holding SDA low (see i2c_bus.h).
       Clear the bus first; this also leaves the pins as AF4 open drain. */
    if (b->h.Instance != NULL) (void)HAL_I2C_DeInit(&b->h);
    (void)i2c_bus_clear_pins(b);
    i2c_clear_log(b);

    if (i2c_hw_init(b) != 0) {
        LOG_E("[i2c] ERROR: %s init failed\n", b->name);
        return -1;
    }

    b->ready = true;
    if (bus == I2C_BUS_MODULE) log_printf("[i2c] I2C2 ~100 kHz  SCL=PF1 SDA=PF0 (module bus)\n");
    else                       log_printf("[i2c] I2C1 ~100 kHz  SCL=PB8 SDA=PB9\n");
    return 0;
}

void i2c_bus_hold_low(i2c_bus_id_t bus)
{
    i2c_ctx_t *b = bus_ctx(bus);
    if (b->h.Instance == NULL || b->held_low) return;
    i2c_enter();
    (void)HAL_I2C_DeInit(&b->h);
    b->ready = false;
    b->held_low = true;
    /* Released levels first, so the switch to GPIO changes nothing. */
    const i2c_busclear_io_t io = { bc_set_scl, bc_set_sda, bc_get_scl, bc_get_sda, bc_delay, b };
    bc_set_scl(b, true);
    bc_set_sda(b, true);
    i2c_pins_mode(b, GPIO_MODE_OUTPUT_OD);
    i2c_buslow_hold(&io);
    i2c_leave();
}

int i2c_bus_release_low(i2c_bus_id_t bus)
{
    i2c_ctx_t *b = bus_ctx(bus);
    if (!b->held_low) return 0;
    const i2c_busclear_io_t io = { bc_set_scl, bc_set_sda, bc_get_scl, bc_get_sda, bc_delay, b };
    i2c_enter();
    i2c_buslow_release(&io);
    b->held_low = false;
    i2c_leave();
    return i2c_bus_init_on(bus);
}

int i2c_bus_init(void) { return i2c_bus_init_on(I2C_BUS_MAIN); }

bool i2c_bus_ready_on(i2c_bus_id_t bus) { return bus_ctx(bus)->ready; }
bool i2c_bus_ready(void) { return i2c_bus_ready_on(I2C_BUS_MAIN); }

uint32_t i2c_bus_clear_count(void) { return s_bus[I2C_BUS_MAIN].clear_count; }

int i2c_bus_clear_and_reinit(void)
{
    i2c_ctx_t *b = &s_bus[I2C_BUS_MAIN];
    i2c_enter();
    (void)HAL_I2C_DeInit(&b->h);
    int rc = i2c_bus_clear_pins(b);
    b->ready = (i2c_hw_init(b) == 0);
    i2c_leave();
    i2c_clear_log(b);
    if (!b->ready) LOG_E("[i2c] ERROR: I2C1 re-init failed\n");
    return rc;
}

uint32_t g_i2c_bus_failed, g_i2c_no_answer;

static int i2c_finish(i2c_ctx_t *b, HAL_StatusTypeDef st)
{
    if (st != HAL_OK) {   /* before the recovery clears the error */
        if (st == HAL_ERROR && HAL_I2C_GetError(&b->h) == HAL_I2C_ERROR_AF) g_i2c_no_answer++;
        else g_i2c_bus_failed++;
    }
    if (st != HAL_OK) i2c_recover(b, st, true);
    i2c_clear_log(b);
    return (st == HAL_OK) ? 0 : -1;
}

/* Do not suspend every task for a wire transfer. Byte service must continue
   even when the net task is busy with TLS. Keep the HAL's repeated START,
   reload and STOP state machines, and reserve notification 2 for completion. */
#define I2C_NOTIFY 2u
void I2C1_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&s_bus[I2C_BUS_MAIN].h); }
void I2C1_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&s_bus[I2C_BUS_MAIN].h); }
void I2C2_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&s_bus[I2C_BUS_MODULE].h); }
void I2C2_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&s_bus[I2C_BUS_MODULE].h); }

static void i2c_complete(I2C_HandleTypeDef *h, HAL_StatusTypeDef result)
{
    i2c_ctx_t *b = &s_bus[h->Instance == I2C1 ? I2C_BUS_MAIN : I2C_BUS_MODULE];
    TaskHandle_t task = b->owner;
    if (!task || &b->h != h) return;
    b->result = result;
    b->owner = NULL;
    BaseType_t woke = pdFALSE;
    vTaskNotifyGiveIndexedFromISR(task, I2C_NOTIFY, &woke);
    portYIELD_FROM_ISR(woke);
}
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *h) { i2c_complete(h, HAL_OK); }
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *h) { i2c_complete(h, HAL_OK); }
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h) { i2c_complete(h, HAL_OK); }
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h) { i2c_complete(h, HAL_ERROR); }

static bool i2c_can_wait(void)
{
    return xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && !__get_BASEPRI() && !__get_PRIMASK();
}

static int i2c_transfer(i2c_ctx_t *b, uint16_t addr, uint8_t *buf, uint16_t len,
                        bool read, uint16_t mem, uint16_t width)
{
    const IRQn_Type ev = b->inst == I2C1 ? I2C1_EV_IRQn : I2C2_EV_IRQn;
    const IRQn_Type er = b->inst == I2C1 ? I2C1_ER_IRQn : I2C2_ER_IRQn;
    (void)ulTaskNotifyTakeIndexed(I2C_NOTIFY, pdTRUE, 0);
    NVIC_SetPriority(ev, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_SetPriority(er, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_ClearPendingIRQ(ev);
    NVIC_ClearPendingIRQ(er);
    b->owner = xTaskGetCurrentTaskHandle();
    b->result = HAL_TIMEOUT;
    HAL_StatusTypeDef st;
    /* Do not let TLS preempt us between START and enabling byte service. */
    taskENTER_CRITICAL();
    if (width) st = HAL_I2C_Mem_Read_IT(&b->h, addr, mem, width, buf, len);
    else if (read) st = HAL_I2C_Master_Receive_IT(&b->h, addr, buf, len);
    else st = HAL_I2C_Master_Transmit_IT(&b->h, addr, buf, len);
    if (st == HAL_OK) {
        NVIC_EnableIRQ(er);
        NVIC_EnableIRQ(ev);
    }
    const TickType_t start = xTaskGetTickCount();
    taskEXIT_CRITICAL();
    if (st == HAL_OK) {
        const TickType_t limit = pdMS_TO_TICKS(I2C_TIMEOUT_MS) + 1u;
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed < limit) (void)ulTaskNotifyTakeIndexed(I2C_NOTIFY, pdTRUE, limit - elapsed);
    }
    /* A completion racing the timeout wins until both vectors are masked.
       No ISR may touch the caller's buffer after this point. PE alone does
       not reset the interrupt enables on a failed transfer. */
    NVIC_DisableIRQ(ev);
    NVIC_DisableIRQ(er);
    b->owner = NULL;
    if (st == HAL_OK) st = b->result;
    b->inst->CR1 &= ~(I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_STOPIE | I2C_CR1_TCIE |
                      I2C_CR1_NACKIE | I2C_CR1_ERRIE);
    if (st == HAL_TIMEOUT) __HAL_I2C_DISABLE(&b->h);
    NVIC_ClearPendingIRQ(ev);
    NVIC_ClearPendingIRQ(er);
    return i2c_finish(b, st);
}

/* i2c_bus_seq_start / _poll (i2c_bus.h). The HAL handle stays READY: every HAL transfer writes CR2 again. */
static struct { const uint8_t *p; uint8_t left; } s_seq;

/* One monitor register during a worker yield. At 100 kHz this needs about
   500 us. Use one absolute budget across both legs, including clock stretch.
   No interrupt masking, RTOS wait, logging or bus recovery inside a run. */
int i2c_bus_seq_read16(uint8_t addr, uint8_t reg, uint16_t *out)
{
    i2c_ctx_t *c = &s_bus[I2C_BUS_MAIN];
    I2C_TypeDef *i = c->inst;
    if (!c->ready || c->held_low || !(i->CR1 & I2C_CR1_PE)) return -1;
    if (c->owner || (i->ISR & I2C_ISR_BUSY)) return 1;   /* another transfer has the bus: nothing sent */
    const uint32_t t = TIM2->CNT, a = (uint32_t)addr << 1;
    const uint32_t clear = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    i->ICR = clear;
    i->ISR = I2C_ISR_TXE;
    i->TXDR = reg;
    i->CR2 = a | (1u << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
    unsigned n = 0;
    uint16_t v = 0;
    bool reading = false;
    while ((uint32_t)(TIM2->CNT - t) < 750u) {
        uint32_t flags = i->ISR;
        if (flags & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) break;
        if (!reading && (flags & I2C_ISR_TC)) {
            i->CR2 = a | (2u << I2C_CR2_NBYTES_Pos) | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND | I2C_CR2_START;
            reading = true;
        } else if (flags & I2C_ISR_RXNE) {
            v = (uint16_t)((v << 8) | i->RXDR);
            n++;
        } else if (flags & I2C_ISR_STOPF) {
            i->ICR = clear;
            *out = v;
            return n == 2 ? 0 : -1;
        }
    }
    /* Release the peripheral even on a stuck line. Leave full recovery to
       the normal driver after the sequence. */
    i->CR1 &= ~I2C_CR1_PE;
    i->CR2 = 0;
    i->ICR = clear;
    i->CR1 |= I2C_CR1_PE;
    return -1;
}

int i2c_bus_seq_start(uint8_t addr, const uint8_t *b, unsigned n)
{
    i2c_ctx_t *c = &s_bus[I2C_BUS_MAIN];
    I2C_TypeDef *i = c->inst;
    if (!c->ready || c->held_low || n == 0u || n > 255u || !(i->CR1 & I2C_CR1_PE) || (i->ISR & I2C_ISR_BUSY)) return -1;
    i->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    i->ISR = I2C_ISR_TXE;                     /* flush TXDR, then preload the first byte (sent after the address) */
    i->TXDR = b[0];
    s_seq.p = b + 1;
    s_seq.left = (uint8_t)(n - 1u);
    i->CR2 = ((uint32_t)addr << 1) | ((uint32_t)n << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    return 0;
}

int i2c_bus_seq_poll(bool stop)
{
    i2c_ctx_t *c = &s_bus[I2C_BUS_MAIN];
    I2C_TypeDef *i = c->inst;
    const uint32_t isr = i->ISR;
    if (!stop && !(isr & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO))) {
        if (s_seq.left && (isr & I2C_ISR_TXIS)) { i->TXDR = *s_seq.p++; s_seq.left--; }
        if (!(isr & I2C_ISR_STOPF)) return 1;
        i->ICR = I2C_ICR_STOPCF;
        if (!s_seq.left) return 0;
    }
    /* a NACK, a bus error, lost arbitration, an early STOP or out of time: as after a failed HAL transfer */
    i->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    s_seq.left = 0;
    i2c_recover(c, HAL_ERROR, false);
    return -1;
}

int i2c_bus_write_on(i2c_bus_id_t bus, uint8_t addr, const uint8_t *buf, size_t len)
{
    i2c_ctx_t *b = bus_ctx(bus);
    if (b->h.Instance == NULL || b->held_low) return -1;   /* never brought up (the module bus, off digital v3r3) */
    if (len > UINT16_MAX || (len && !buf)) return -1;
    if (len && i2c_can_wait())
        return i2c_transfer(b, (uint16_t)(addr << 1), (uint8_t *)buf, (uint16_t)len, false, 0, 0);
    i2c_enter();
    HAL_StatusTypeDef st = HAL_I2C_Master_Transmit(&b->h, (uint16_t)(addr << 1),
                                                   (uint8_t *)buf, (uint16_t)len,
                                                   I2C_TIMEOUT_MS);
    i2c_leave();
    return i2c_finish(b, st);
}

int i2c_bus_read_on(i2c_bus_id_t bus, uint8_t addr, uint8_t *buf, size_t len)
{
    i2c_ctx_t *b = bus_ctx(bus);
    if (b->h.Instance == NULL || b->held_low) return -1;
    if (len > UINT16_MAX || (len && !buf)) return -1;
    if (len && i2c_can_wait())
        return i2c_transfer(b, (uint16_t)(addr << 1), buf, (uint16_t)len, true, 0, 0);
    i2c_enter();
    HAL_StatusTypeDef st = HAL_I2C_Master_Receive(&b->h, (uint16_t)(addr << 1),
                                                  buf, (uint16_t)len, I2C_TIMEOUT_MS);
    i2c_leave();
    return i2c_finish(b, st);
}

int i2c_bus_write_read_on(i2c_bus_id_t bus, uint8_t addr, const uint8_t *wbuf, size_t wlen,
                          uint8_t *rbuf, size_t rlen)
{
    /* A one-byte register pointer (TCA9554, INA) or a two-byte memory address (the module's
       24C32) is a repeated-start Mem_Read; anything else is two discrete transfers. */
    i2c_ctx_t *b = bus_ctx(bus);
    if (b->h.Instance == NULL || b->held_low) return -1;
    if (wlen && !wbuf) return -1;
    if (wlen == 1 || wlen == 2) {
        uint16_t mem = (wlen == 1) ? wbuf[0] : (uint16_t)((wbuf[0] << 8) | wbuf[1]);
        if (rlen > UINT16_MAX || (rlen && !rbuf)) return -1;
        if (rlen && i2c_can_wait())
            return i2c_transfer(b, (uint16_t)(addr << 1), rbuf, (uint16_t)rlen, true, mem, wlen == 1 ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT);
        i2c_enter();
        HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&b->h, (uint16_t)(addr << 1), mem,
                                                wlen == 1 ? I2C_MEMADD_SIZE_8BIT
                                                          : I2C_MEMADD_SIZE_16BIT,
                                                rbuf, (uint16_t)rlen, I2C_TIMEOUT_MS);
        i2c_leave();
        return i2c_finish(b, st);
    }
    if (i2c_bus_write_on(bus, addr, wbuf, wlen) != 0) return -1;
    return i2c_bus_read_on(bus, addr, rbuf, rlen);
}

bool i2c_bus_probe_on(i2c_bus_id_t bus, uint8_t addr)
{
    i2c_ctx_t *b = bus_ctx(bus);
    if (b->h.Instance == NULL || b->held_low) return false;
    /* Address-only AUTOEND needs no byte service. STOP stays latched across preemption. */
    HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&b->h, (uint16_t)(addr << 1), 2, I2C_TIMEOUT_MS);
    if (st != HAL_OK) i2c_recover(b, st, false);
    i2c_clear_log(b);
    return st == HAL_OK;
}

int i2c_bus_write(uint8_t addr, const uint8_t *buf, size_t len)
{
    return i2c_bus_write_on(I2C_BUS_MAIN, addr, buf, len);
}

int i2c_bus_read(uint8_t addr, uint8_t *buf, size_t len)
{
    return i2c_bus_read_on(I2C_BUS_MAIN, addr, buf, len);
}

int i2c_bus_write_read(uint8_t addr, const uint8_t *wbuf, size_t wlen,
                       uint8_t *rbuf, size_t rlen)
{
    return i2c_bus_write_read_on(I2C_BUS_MAIN, addr, wbuf, wlen, rbuf, rlen);
}

bool i2c_bus_probe(uint8_t addr) { return i2c_bus_probe_on(I2C_BUS_MAIN, addr); }

/* The LA pull resistors (TCA9554 at 0x20 and the digital v4 expanders): la_pull.c and its
   backends, pull_tca9554.c and pull_exp.c. */

/* ---- Analog path switching: U55 @ 0x24 (DAC mux) + U58 @ 0x26 (cal) -------
   Register map (TCA9554): 0x01 output, 0x03 config (1=input, 0=output).
   Shadows track the output registers so a single-bit change is a read-modify-
   write in RAM + one bus write. */
#define TCA_REG_INPUT   0x00u
#define TCA_REG_OUTPUT  0x01u
#define TCA_REG_CONFIG  0x03u
#define U55_OUTPUT_MASK 0x3Fu   /* P0..P5 used */

static uint8_t s_u55_out;       /* DACMUX shadow */
static uint8_t s_u58_out;       /* ANASW  shadow */
static bool    s_ana14;         /* analog v3r2: the +-14 V supply is on (U58 P4) */
static bool    s_low_hw;        /* analog module v3r4: K5 on U58 P5 (board_caps, latched in analog_switch_init) */
static bool    s_low;           /* K5 energised: the ADC low range */
static bool    s_shunt_100r;    /* analog module v4: R81 is 100 ohm (board_caps, latched in analog_switch_init) */
static bool    s_low_auto;      /* the low range was picked by a current_in route (analog_path_auto_range) */
static analog_path_t s_path = ANALOG_PATH_OFF;   /* the last path that moved the relays */
/* The last path set (any switch) and when it changed or K5 moved: an adc_read settles only what is left of
   ADC_ROUTE_SETTLE_MS since (a read on an unchanged route, or after a DAC level change, does not wait). */
static int8_t   s_set_path = -1;
static uint64_t s_route_us;
/* Where U55/U58 sit: the main bus on the one-piece analog boards, the module bus (I2C2) when the
   analog section is a plug-in module (module_link.h).  Set once at boot, before
   analog_switch_init(). */
static i2c_bus_id_t s_ana_bus = I2C_BUS_MAIN;

void analog_switch_set_bus(i2c_bus_id_t bus) { s_ana_bus = bus; }

static int ana_write(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (s_ana_bus == I2C_BUS_MAIN) return tca9554_write_reg(addr, reg, val);
    uint8_t tx[2] = { reg, val };
    return i2c_bus_write_on(s_ana_bus, addr, tx, 2);
}

static int ana_read(uint8_t addr, uint8_t reg, uint8_t *val)
{
    if (s_ana_bus == I2C_BUS_MAIN) return tca9554_read_reg(addr, reg, val);
    return i2c_bus_write_read_on(s_ana_bus, addr, &reg, 1, val, 1);
}
i2c_bus_id_t analog_switch_bus(void) { return s_ana_bus; }

/* U58's output pins: P4 only exists as ANA14_EN on v3r2, P5 as LOW_RANGE_EN on module v3r4; each
   is left an input elsewhere. */
static uint8_t u58_mask(void) { return analog_u58_mask(dac_quad_present(), s_low_hw); }

/* The U58 byte for a relay state, with P4 and P5 as they are. */
static uint8_t u58_reg(bool cal1, bool cal2, bool current_in, bool cal_path)
{
    return analog_calsw_reg(cal1, cal2, current_in, cal_path, s_ana14, s_low);
}

static uint8_t u58_bit(uint8_t m) { return (s_u58_out & m) != 0; }

/* Write the latch first. After a module reset the power-on latch is 0xff,
   so enabling outputs first could energise both calibration relays. */
static int u58_write(uint8_t out)
{
    int rc = ana_write(I2C_ADDR_TCA9554_ANASW, TCA_REG_OUTPUT, out);
    if (rc) return rc;
    return ana_write(I2C_ADDR_TCA9554_ANASW, TCA_REG_CONFIG, (uint8_t)~u58_mask());
}

static int u58_apply(uint8_t next)
{
    static uint8_t last = U58_UNKNOWN;
    static bool busy;
    /* sleep_ms yields. A second writer must not make a contact during release. */
    if (__atomic_test_and_set(&busy, __ATOMIC_ACQUIRE)) return -1;
    uint8_t previous = last;
    int rc = analog_u58_apply(&last, next, u58_write, sleep_ms);
    /* A raw cal_switch can move K1/K2 behind the cached ADC route. Start
       the normal settling interval again when that path is next selected. */
    if (rc || ((previous ^ next) & U58_CAL_MASK)) s_set_path = -1;
    __atomic_clear(&busy, __ATOMIC_RELEASE);
    return rc;
}

void analog_switch_init(void)
{
    /* Drive the output register LOW *before* switching pins to outputs, so the
       TCA9554's 0xFF power-on output default never briefly energises a relay or
       routes the DAC to an unknown SMA. */
    s_u55_out = 0x00; s_u58_out = 0x00; s_path = ANALOG_PATH_OFF; s_set_path = -1;
    if (!dac_quad_present()) {   /* v3r2 has no U55 */
        ana_write(I2C_ADDR_TCA9554_DACMUX, TCA_REG_OUTPUT, 0x00);
        ana_write(I2C_ADDR_TCA9554_DACMUX, TCA_REG_CONFIG, (uint8_t)~U55_OUTPUT_MASK);
    }
    s_ana14 = false;   /* v3r2: +-14 V stays off (P4 low) until dac_quad_boot parked the DAC */
    /* K5 off (normal range).  P5 only becomes an output on a module that says it has K5: on any
       other board it may be unconnected or something else, so it stays an input. */
    if (s_low) cloud_client_request_caps_resend();   /* module power cycled in the low range */
    s_low = false;
    s_low_auto = false;
    s_low_hw = board_caps()->analog.adc_low_range;
    s_shunt_100r = board_caps()->analog.current_in_100r;
    (void)u58_apply(0);
}

int ana14_set(bool on)
{
    if (!dac_quad_present()) return -1;   /* P4 is not connected on v2/v3: never touch it */
    /* The state follows U58: a write that failed leaves it as it was. */
    const bool was = s_ana14;
    const uint8_t was_out = s_u58_out;
    s_ana14 = on;
    s_u58_out = u58_reg(u58_bit(0x01u), u58_bit(0x02u), u58_bit(0x04u), u58_bit(0x08u));
    const int rc = u58_apply(s_u58_out);
    if (rc != 0) { s_ana14 = was; s_u58_out = was_out; }
    return rc;
}

bool ana14_is_on(void) { return s_ana14; }

/* P0=EN, P1=A0, P2=A1 */
static uint8_t u55_ctrl1(uint8_t out, bool en, uint8_t sel)
{
    return (uint8_t)((out & ~0x07u) | (en ? 0x01u : 0u) | ((sel & 3u) << 1));
}

/* P3=EN, P4=A0, P5=A1 */
static uint8_t u55_ctrl2(uint8_t out, bool en, uint8_t sel)
{
    return (uint8_t)((out & ~0x38u) | (en ? 0x08u : 0u) | ((sel & 3u) << 4));
}

int dacmux_set_ctrl1(bool en, uint8_t sel)
{
    if (sel > 3u || dac_quad_present()) return -1;
    s_u55_out = u55_ctrl1(s_u55_out, en, sel);
    return ana_write(I2C_ADDR_TCA9554_DACMUX, TCA_REG_OUTPUT, s_u55_out);
}

int dacmux_set_ctrl2(bool en, uint8_t sel)
{
    if (sel > 3u || dac_quad_present()) return -1;
    s_u55_out = u55_ctrl2(s_u55_out, en, sel);
    return ana_write(I2C_ADDR_TCA9554_DACMUX, TCA_REG_OUTPUT, s_u55_out);
}

int dacmux_read(uint8_t *out_reg)
{
    if (dac_quad_present()) return -1;
    return ana_read(I2C_ADDR_TCA9554_DACMUX, TCA_REG_OUTPUT, out_reg);
}

int calsw_set(bool cal1, bool cal2, bool current_in, bool cal_path)
{
    if (cal1 && cal2) return -2;   /* mutually exclusive: never both DAC rails */
    if (cal2 && s_low) {          /* +-12 V has no low range (adc_range_t) */
        s_low = false;
        cloud_client_request_caps_resend();
    }
    /* v3r2 keeps P4 (ANA14_EN) as it is, module v3r4 P5 (K5); s_ana14 and s_low are only ever
       set there. */
    uint8_t next = u58_reg(cal1, cal2, current_in, cal_path);
    int rc = u58_apply(next);
    /* Never replay a failed selection on a later supply or range update. */
    s_u58_out = rc ? (next & ~U58_CAL_MASK) : next;
    return rc;
}

ana_5v5_t ana_5v5_read(void)
{
    const bool has_pg = board_caps()->analog.ana_5v5_pg;
    if (!has_pg) return ANA_5V5_UNKNOWN;
    if (!module_power_on()) return ANA_5V5_OFF;   /* U58 is on the module's switched rail */
    uint8_t in = 0;
    int rc = ana_read(I2C_ADDR_TCA9554_ANASW, TCA_REG_INPUT, &in);
    return analog_5v5_state_for(has_pg, true, rc, in);
}

void ana_5v5_report(const char *when)
{
    if (!board_caps()->analog.ana_5v5_pg) return;
    ana_5v5_t s = ana_5v5_read();
    if (s == ANA_5V5_LOW)
        LOG_W("[module] WARNING: +5V5_ANA power-good is low at %s (U50 out of regulation)\n", when);
    else if (s == ANA_5V5_UNKNOWN)
        LOG_W("[module] WARNING: +5V5_ANA power-good unreadable at %s (U58)\n", when);
    else
        log_printf("[module] +5V5_ANA %s at %s\n", analog_5v5_str(s), when);
}

int calsw_read(uint8_t *out_reg)
{
    return ana_read(I2C_ADDR_TCA9554_ANASW, TCA_REG_OUTPUT, out_reg);
}

/* Diagnostic: dump both expanders' input/output/config registers. */
void analog_switch_dump(void)
{
    static const struct { const char *n; uint8_t a; uint8_t mask; } chips[] = {
        { "U55 dacmux@0x24", I2C_ADDR_TCA9554_DACMUX, U55_OUTPUT_MASK },
        { "U58 calsw @0x26", I2C_ADDR_TCA9554_ANASW,  0x0Fu },
    };
    for (unsigned i = dac_quad_present() ? 1u : 0u; i < 2; i++) {   /* v3r2: no U55 */
        uint8_t in = 0xEE, out = 0xEE, cfg = 0xEE;
        int err = ana_read(chips[i].a, 0x00u, &in)
                | ana_read(chips[i].a, TCA_REG_OUTPUT, &out)
                | ana_read(chips[i].a, TCA_REG_CONFIG, &cfg);
        uint8_t mask = (i == 1u) ? u58_mask() : chips[i].mask;   /* v3r2: P4 is ANA14_EN, v3r4: P5 K5 */
        log_printf("[exp] %s%s: in=0x%02x out=0x%02x cfg=0x%02x %s\n",
               chips[i].n, s_ana_bus == I2C_BUS_MODULE ? " (module bus)" : "", in, out, cfg,
               err ? "(I2C ERR)"
                   : (cfg == (uint8_t)~mask ? "dir OK" : "*** dir WRONG ***"));
    }
}

/* ---- High-level analog paths — the ONE place switch states are defined ----
   Every layer (console dac/adc/measure, JSON analog_path, SDK) routes through
   here, so a path can never be wired two different ways in two places. */
/* The switch states come from analog_path_switches() (analog_path.c, host-tested): U55 mux,
   then U58 relays, in that order, as always.  Analog v3r2 has no U55: there dac_quad_route points
   the DAC8554 at the path's channel (parking the voltage output it leaves) before the relays move,
   like v3 moved the mux first. */
/* K5 to `low` in the shadow (written with the next U58 write).  True when it moved: the ADC fit
   in the capabilities follows the range. */
static bool low_range_shadow(bool low)
{
    if (s_low == low) return false;
    s_low = low;
    s_u58_out = u58_reg(u58_bit(0x01u), u58_bit(0x02u), u58_bit(0x04u), u58_bit(0x08u));
    cloud_client_request_caps_resend();
    return true;
}

static int path_set(analog_path_t path, bool ranged)
{
    analog_switches_t sw;
    bool quad = dac_quad_present();
    if (analog_path_switches(path, quad, &sw) != 0) return -1;
    int r = 0;
    /* off and cal2 put the range back to normal; calsw_set below writes K5 with the relays.
       current_out does not move the relays: K5 has nothing to change there.  On module v4
       current_in takes the low range by itself and the next relay path gives it back
       (analog_path_auto_range); with `ranged` the caller sets the range next, so only off and
       cal2 act here. */
    bool now_auto = false;
    adc_range_t want = ranged ? (analog_path_keeps_low_range(path) ? adc_range_get() : ADC_RANGE_NORMAL)
                     : analog_path_auto_range(path, sw.relays, s_shunt_100r, s_low_hw, adc_range_get(),
                                              s_low_auto, &now_auto);
    if (want == ADC_RANGE_LOW && !s_low) {
        /* As adc_range_set: not while the +-12 V output holds more than +-5 V (dac_quad.h).  A
           refused default stays in the normal range: the reading is only coarser. */
        uint16_t c = 0;
        bool known = dac_quad_c_level(&c);
        if (dac_quad_low_check_enter(known, c)) { want = ADC_RANGE_NORMAL; now_auto = false; }
    }
    if (ranged) now_auto = false;
    bool k5_moved = low_range_shadow(want == ADC_RANGE_LOW);
    s_low_auto = now_auto;
    if (quad) r |= dac_quad_route(path);
    if (sw.mux) {
        /* both halves in one write: no state in between with one of them on the old path */
        if (sw.ctrl1_sel > 3u || sw.ctrl2_sel > 3u || quad) r = -1;
        else {
            s_u55_out = u55_ctrl2(u55_ctrl1(s_u55_out, sw.ctrl1_en, sw.ctrl1_sel), sw.ctrl2_en, sw.ctrl2_sel);
            r |= ana_write(I2C_ADDR_TCA9554_DACMUX, TCA_REG_OUTPUT, s_u55_out);
        }
    }
    if (sw.relays) r |= calsw_set(sw.cal1, sw.cal2, sw.current_in, sw.cal_path);
    else if (k5_moved) r |= u58_apply(s_u58_out);
    if (sw.relays) s_path = path;
    /* A failed write can leave the latch in either state. Even a retry of
       the same route must settle from the successful write. */
    if (r) s_set_path = -1;
    else if (k5_moved || s_set_path != (int8_t)path) {
        s_set_path = (int8_t)path;
        s_route_us = time_us_64();
    }
    if (k5_moved) sleep_min_ms(ADC_RANGE_SETTLE_MS);
    return r;
}

uint32_t analog_path_settle_ms(void)
{
    if (s_set_path < 0) return ADC_ROUTE_SETTLE_MS;
    /* Subtract before rounding so crossing a tick never credits a full ms. */
    const uint64_t elapsed = time_us_64() - s_route_us;
    if (elapsed > ADC_ROUTE_SETTLE_MS * 1000u) return 0u;
    return ADC_ROUTE_SETTLE_MS - (uint32_t)(elapsed ? elapsed - 1u : 0u) / 1000u;
}

int analog_path_set(analog_path_t path) { return path_set(path, false); }
analog_path_t analog_path_get(void) { return s_path; }
int analog_path_set_ranged(analog_path_t path) { return path_set(path, true); }

bool adc_range_supported(void) { return s_low_hw; }

bool current_in_shunt_100r(void) { return s_shunt_100r; }

adc_range_t adc_range_get(void) { return s_low ? ADC_RANGE_LOW : ADC_RANGE_NORMAL; }

int adc_range_set(adc_range_t r)
{
    bool low = r == ADC_RANGE_LOW;
    if (low && !s_low_hw) return -1;
    if (low && s_path == ANALOG_PATH_CAL2) return -2;   /* after `off` the ADC sees ext: fine */
    if (low && !s_low) {
        /* Not while the +-12 V output holds more than +-5 V (dac_quad.h): the text is in
           dac_quad_low_last().  Only boards with the DAC8554 have the low range. */
        uint16_t c = 0;
        bool known = dac_quad_c_level(&c);
        if (dac_quad_low_check_enter(known, c)) return -4;
    }
    s_low_auto = false;                                 /* the caller's choice from now on */
    if (!low_range_shadow(low)) return 0;
    int rc = u58_apply(s_u58_out);
    sleep_min_ms(ADC_RANGE_SETTLE_MS);   /* K5: 1.4 ms operate / 1.3 ms release, then the divider RC */
    return rc == 0 ? 0 : -3;
}

static void i2c_scan(i2c_bus_id_t bus)
{
    log_printf("[i2c] %s scan:", bus_ctx(bus)->name);
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (i2c_bus_probe_on(bus, a)) {
            const char *name = "";
            if (bus == I2C_BUS_MODULE) {
                switch (a) {
                case I2C_ADDR_TCA9554_ANASW:   name = "TCA9554(anasw)"; break;
                case I2C_ADDR_MOD_EEPROM:      name = "24C32(module id)"; break;
                default: break;
                }
            } else {
                switch (a) {
                case I2C_ADDR_INA238_INTERNAL: name = "INA238/226(int)"; break;
                case I2C_ADDR_INA238_EXTERNAL: name = "INA238/226(ext)"; break;
                case I2C_ADDR_INA_POD:         name = "INA226(pod)"; break;
                case I2C_ADDR_TCA9554_LA:      name = "TCA9554(LA)"; break;
                case I2C_ADDR_TCA9554_PWR:     name = "TCA9554(pwr)"; break;
                case I2C_ADDR_TCA9554_DACMUX:  name = "TCA9554(dacmux)"; break;
                case I2C_ADDR_TCA9554_ANASW:   name = "TCA9554(anasw)"; break;
                default: break;
                }
            }
            log_printf(" 0x%02x%s%s", a, name[0] ? "=" : "", name);
        }
    }
    log_printf("\n");
}

void i2c_bus_status(void)
{
    if (!s_bus[I2C_BUS_MAIN].ready) { log_printf("[i2c] bus not initialised\n"); return; }
    log_printf("[i2c] bus clears since boot: %lu\n", (unsigned long)s_bus[I2C_BUS_MAIN].clear_count);
    i2c_scan(I2C_BUS_MAIN);
    if (s_bus[I2C_BUS_MODULE].ready) i2c_scan(I2C_BUS_MODULE);
}
