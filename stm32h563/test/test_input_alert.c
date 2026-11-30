/* test_input_alert.c — host test for the input power alert (input_alert.c, input_alert_hw.c):
   the register values, the episode logic, the boot latch, and that only digital v4 touches PE10
   or U35's alert registers. */
#include "input_alert.h"
#include "board_caps.h"
#include "board_rev.h"
#include "ina238.h"
#include "i2c_bus.h"
#include "stm32h5xx_hal.h"

#include <stdio.h>
#include <string.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

/* ---- fakes: PE10, the tick, U35 ---- */
GPIO_TypeDef shim_gpioe;
static bool     s_pin_low;
static uint32_t s_tick;
static int      s_gpio_inits, s_pin_reads;
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint32_t pin)
{
    (void)port; (void)pin;
    s_pin_reads++;
    return s_pin_low ? GPIO_PIN_RESET : GPIO_PIN_SET;
}
uint32_t HAL_GetTick(void) { return s_tick; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init)
{
    s_gpio_inits++;
    CHECK(port == GPIOE && init->Pin == GPIO_PIN_10 && init->Mode == GPIO_MODE_INPUT);
}

static bool       s_pod = true;
static ina_chip_t s_chip = INA_CHIP_INA226;
static uint16_t   s_me, s_limit;   /* U35 Mask/Enable and Alert Limit */
static uint16_t   s_bus_mv = 5100;
static int        s_reg_reads, s_reg_writes;
bool ina_pod_present(void) { return s_pod; }
ina_chip_t ina238_chip(uint8_t addr) { CHECK(addr == I2C_ADDR_INA_POD); return s_chip; }
int ina238_read_reg(uint8_t addr, uint8_t reg, uint16_t *out)
{
    CHECK(addr == I2C_ADDR_INA_POD);
    s_reg_reads++;
    if (reg == INA226_REG_MASK_ENABLE) {
        *out = s_me;
        if (s_me & INA226_ME_LEN) s_me &= (uint16_t)~INA226_ME_AFF;   /* the read releases the latch */
        return 0;
    }
    if (reg == INA226_REG_ALERT_LIMIT) { *out = s_limit; return 0; }
    return -1;
}
int ina238_write_reg(uint8_t addr, uint8_t reg, uint16_t val)
{
    CHECK(addr == I2C_ADDR_INA_POD);
    s_reg_writes++;
    if (reg == INA226_REG_MASK_ENABLE) { s_me = (uint16_t)((s_me & INA226_ME_AFF) | (val & INA226_ME_CONFIG_BITS)); return 0; }
    if (reg == INA226_REG_ALERT_LIMIT) { s_limit = val; return 0; }
    return -1;
}
int ina238_read_bus_mv(uint8_t addr, uint16_t *bus_mv) { CHECK(addr == I2C_ADDR_INA_POD); *bus_mv = s_bus_mv; return 0; }

/* ---- the pure parts ---- */
static void test_pure(void)
{
    CHECK(input_alert_limit_reg(4500) == 3600);   /* 4.5 V / 1.25 mV */
    CHECK(input_alert_limit_reg(0) == 0);
    CHECK(input_alert_limit_reg(100000) == 0x7FFF);
    CHECK(INPUT_ALERT_MASK_ENABLE == 0x1001);       /* BUL + LEN, active low */
    CHECK(input_alert_config_ok(INPUT_ALERT_MASK_ENABLE));
    CHECK(input_alert_config_ok(INPUT_ALERT_MASK_ENABLE | INA226_ME_AFF | 0x0008u /* CVRF */));
    CHECK(!input_alert_config_ok(0));                /* after an INA226 power-on reset */
    CHECK(!input_alert_config_ok(INA226_ME_BUL));    /* not latched */
    CHECK(input_alert_boot_latched(INPUT_ALERT_MASK_ENABLE | INA226_ME_AFF));
    CHECK(!input_alert_boot_latched(INPUT_ALERT_MASK_ENABLE));
    CHECK(!input_alert_boot_latched(0));             /* power-on: nothing to say */
    CHECK(!input_alert_boot_latched(INA226_ME_AFF)); /* some other configuration fired */
}

static void test_episodes(void)
{
    input_alert_t s = { .min_mv = -1, .ep_min_mv = -1 };
    CHECK(input_alert_step(&s, false, -1, 0) == INPUT_ALERT_NONE && s.events == 0);
    /* A dip: one event, however many polls see it. */
    CHECK(input_alert_step(&s, true, 4400, 100) == INPUT_ALERT_STARTED);
    CHECK(s.active && s.events == 1 && s.last_ms == 100 && s.min_mv == 4400 && s.ep_min_mv == 4400);
    CHECK(input_alert_step(&s, true, 4300, 110) == INPUT_ALERT_NONE && s.min_mv == 4300);
    CHECK(input_alert_step(&s, true, -1, 111) == INPUT_ALERT_NONE && s.min_mv == 4300);   /* not read */
    /* Short high gaps (the latch released, the next conversion sets it again) stay one episode. */
    CHECK(input_alert_step(&s, false, -1, 112) == INPUT_ALERT_NONE && s.active);
    CHECK(input_alert_step(&s, false, -1, 114) == INPUT_ALERT_NONE && s.active);
    CHECK(input_alert_step(&s, true, 4350, 115) == INPUT_ALERT_NONE && s.events == 1);
    /* Quiet for INPUT_ALERT_QUIET_MS: over. */
    CHECK(input_alert_step(&s, false, -1, 200) == INPUT_ALERT_NONE && s.active);
    CHECK(input_alert_step(&s, false, -1, 200 + INPUT_ALERT_QUIET_MS - 1) == INPUT_ALERT_NONE && s.active);
    CHECK(input_alert_step(&s, false, -1, 200 + INPUT_ALERT_QUIET_MS) == INPUT_ALERT_ENDED && !s.active);
    CHECK(input_alert_step(&s, false, -1, 2000) == INPUT_ALERT_NONE);
    /* A second dip: a second event, its own minimum, the overall one kept. */
    CHECK(input_alert_step(&s, true, 4450, 5000) == INPUT_ALERT_STARTED && s.events == 2);
    CHECK(s.ep_min_mv == 4450 && s.min_mv == 4300 && s.last_ms == 5000);
    /* The tick wraps inside an episode. */
    input_alert_t w = { .min_mv = -1, .ep_min_mv = -1 };
    CHECK(input_alert_step(&w, true, -1, 0xFFFFFF00u) == INPUT_ALERT_STARTED && w.min_mv == -1);
    CHECK(input_alert_step(&w, false, -1, 0xFFFFFFF0u) == INPUT_ALERT_NONE);
    CHECK(input_alert_step(&w, false, -1, 0x10u) == INPUT_ALERT_NONE && w.active);
    CHECK(input_alert_step(&w, false, -1, 0xFFFFFFF0u + INPUT_ALERT_QUIET_MS) == INPUT_ALERT_ENDED);
}

/* Every revision but digital v4: PE10 and U35's alert registers are never touched. */
static void test_old_boards(void)
{
    static const int old[] = { BOARD_REV_UNKNOWN, BOARD_REV_V2, BOARD_REV_V3, BOARD_REV_V3R2, 1, 6, 99, -1 };
    for (unsigned i = 0; i < sizeof old / sizeof old[0]; i++) {
        board_caps_init(old[i]);
        input_alert_init();
        s_pin_low = true;
        input_alert_poll();
        CHECK(s_gpio_inits == 0 && s_pin_reads == 0 && s_reg_reads == 0 && s_reg_writes == 0);
        CHECK(input_alert_get() == NULL);
    }
    s_pin_low = false;
}

int main(void)
{
    test_pure();
    test_episodes();
    test_old_boards();

    /* Digital v4 after an MCU-only reset that followed a dip: the latch says so, then the alert is
       configured (limit first). */
    board_caps_init(BOARD_REV_V4);
    s_me = INPUT_ALERT_MASK_ENABLE | INA226_ME_AFF;
    s_pin_low = true;
    s_tick = 1000;
    input_alert_init();
    const input_alert_t *a = input_alert_get();
    CHECK(s_gpio_inits == 1);
    CHECK(a && a->enabled && a->before_boot && a->events == 0);
    CHECK(s_limit == 3600 && input_alert_config_ok(s_me) && !(s_me & INA226_ME_AFF));

    /* A dip while running: one event, its voltage read once per INPUT_ALERT_READ_MS at most. */
    s_bus_mv = 4380;
    int reads = s_reg_reads;
    s_tick = 2000; input_alert_poll();
    CHECK(a->active && a->events == 1 && a->min_mv == 4380);
    CHECK(s_reg_reads == reads + 1);
    s_tick = 2001; input_alert_poll();
    CHECK(s_reg_reads == reads + 1);                        /* throttled */
    s_bus_mv = 4200;
    s_tick = 2000 + INPUT_ALERT_READ_MS; input_alert_poll();
    CHECK(s_reg_reads == reads + 2 && a->min_mv == 4200 && a->events == 1);
    s_pin_low = false;
    s_tick = 3000; input_alert_poll();
    s_tick = 3000 + INPUT_ALERT_QUIET_MS; input_alert_poll();
    CHECK(!a->active && a->events == 1);

    /* The periodic check: a latch set between the pin read and the check counts; a lost
       configuration is written again. */
    s_me = INPUT_ALERT_MASK_ENABLE | INA226_ME_AFF;
    s_tick = 1000 + INPUT_ALERT_CHECK_MS; input_alert_poll();
    CHECK(a->events == 2 && a->active);
    s_me = 0;   /* the INA226 reset */
    s_tick = 1000 + 2 * INPUT_ALERT_CHECK_MS; input_alert_poll();
    CHECK(input_alert_config_ok(s_me));

    printf("test_input_alert: %d checks, %s\n", checks, failures ? "FAILED" : "all passed");
    return failures ? 1 : 0;
}
