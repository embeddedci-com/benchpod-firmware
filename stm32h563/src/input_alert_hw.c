/* input_alert_hw.c — PE10 and U35's alert registers (digital v4).  See input_alert.h. */
#include "input_alert.h"
#include "board_caps.h"
#include "board_pins.h"
#include "i2c_bus.h"
#include "ina238.h"
#include "bp_log.h"
#include "stm32h5xx_hal.h"

static input_alert_t s_alert = { .min_mv = -1, .ep_min_mv = -1 };
static uint32_t s_last_read, s_last_check;

static bool pin_low(void)
{
    return HAL_GPIO_ReadPin(INPUT_ALERT_PORT, INPUT_ALERT_PIN) == GPIO_PIN_RESET;
}

static int configure(void)
{
    /* The limit first: with BUL enabled and the limit still 0 nothing could trip, but the other
       order is the safe one if the limit write fails. */
    if (ina238_write_reg(I2C_ADDR_INA_POD, INA226_REG_ALERT_LIMIT,
                         input_alert_limit_reg(INPUT_ALERT_LIMIT_MV)) != 0) return -1;
    return ina238_write_reg(I2C_ADDR_INA_POD, INA226_REG_MASK_ENABLE, INPUT_ALERT_MASK_ENABLE);
}

void input_alert_init(void)
{
    if (!board_caps()->input_alert) return;   /* PE10 is not INA3_ALERT on this board */
    INPUT_ALERT_CLK_EN();
    GPIO_InitTypeDef gp = {0};
    gp.Pin   = INPUT_ALERT_PIN;
    gp.Mode  = GPIO_MODE_INPUT;
    gp.Pull  = GPIO_NOPULL;   /* R245 */
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(INPUT_ALERT_PORT, &gp);

    if (!ina_pod_present() || ina238_chip(I2C_ADDR_INA_POD) != INA_CHIP_INA226) {
        LOG_W("[power] input monitor U35 (INA226 at 0x41) not found: no input undervoltage alert\n");
        return;
    }
    /* What a previous boot left latched: read before configuring (the read clears it). */
    uint16_t me = 0;
    if (ina238_read_reg(I2C_ADDR_INA_POD, INA226_REG_MASK_ENABLE, &me) == 0 && input_alert_boot_latched(me)) {
        s_alert.before_boot = true;
        LOG_W("[power] the input (+5V_IN) was below %u mV before this boot (U35 alert latched)\n",
              (unsigned)INPUT_ALERT_LIMIT_MV);
    }
    if (configure() != 0) {
        LOG_W("[power] could not configure the input undervoltage alert (U35)\n");
        return;
    }
    s_alert.enabled = true;
    s_last_check = HAL_GetTick();
    log_printf("[power] input undervoltage alert at %u mV (U35 -> PE10)\n", (unsigned)INPUT_ALERT_LIMIT_MV);
}

void input_alert_poll(void)
{
    if (!s_alert.enabled) return;
    const uint32_t now = HAL_GetTick();
    bool low = pin_low();
    int bus_mv = -1;
    if (low) {
        /* Read (and so release) the latch and the voltage, but not on every loop of a long dip. */
        if (!s_alert.active || (uint32_t)(now - s_last_read) >= INPUT_ALERT_READ_MS) {
            uint16_t me = 0, mv = 0;
            s_last_read = now;
            (void)ina238_read_reg(I2C_ADDR_INA_POD, INA226_REG_MASK_ENABLE, &me);
            if (ina238_read_bus_mv(I2C_ADDR_INA_POD, &mv) == 0) bus_mv = mv;
        }
    } else if ((uint32_t)(now - s_last_check) >= INPUT_ALERT_CHECK_MS) {
        /* The configuration is still there (an INA226 reset clears it).  The read also clears a
           latch that set since the pin read above: count it rather than lose it. */
        uint16_t me = 0;
        s_last_check = now;
        if (ina238_read_reg(I2C_ADDR_INA_POD, INA226_REG_MASK_ENABLE, &me) == 0) {
            if (me & INA226_ME_AFF) low = true;
            if (!input_alert_config_ok(me)) {
                LOG_W("[power] U35 lost its alert configuration (Mask/Enable 0x%04x): set again\n", me);
                (void)configure();
            }
        }
    }
    switch (input_alert_step(&s_alert, low, bus_mv, now)) {
        case INPUT_ALERT_STARTED:
            LOG_W("[power] input undervoltage: +5V_IN below %u mV%s (event %lu)\n",
                  (unsigned)INPUT_ALERT_LIMIT_MV, bus_mv >= 0 ? "" : " (voltage not read)",
                  (unsigned long)s_alert.events);
            break;
        case INPUT_ALERT_ENDED:
            LOG_W("[power] input back above %u mV after %lu ms (lowest %d mV)\n",
                  (unsigned)INPUT_ALERT_LIMIT_MV, (unsigned long)(s_alert.high_since - s_alert.start_ms),
                  s_alert.ep_min_mv);
            break;
        default:
            break;
    }
}

const input_alert_t *input_alert_get(void) { return s_alert.enabled ? &s_alert : NULL; }
