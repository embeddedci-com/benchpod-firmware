/* vref_out.c — see vref_out.h.  Digital v4 only (board_caps()->vref_out). */
#include "vref_out.h"
#include "board_caps.h"
#include "board_pins.h"
#include "mcu_adc.h"
#include "la_io.h"   /* la_vccio_get_mv */
#include "stm32h5xx_hal.h"
#include "pico_compat.h"   /* sleep_ms */
#include "bp_log.h"

static bool         s_present;
static vref_src_t   s_src = VREF_SRC_BANK;
static int          s_mv = -1;
static vref_state_t s_state = VREF_UNKNOWN;
static bool         s_up;
static bool         s_hold;         /* leaving 5 V: pin 21 counts as down (vref_hold_over ends it) */
static bool         s_late_said;    /* this hold outlasted vref_out_wait_hold, logged */
static uint32_t     s_switched_ms;  /* the last source change */
static uint32_t     s_next_ms;
static void       (*s_hook)(bool up);

static void pin_mode(GPIO_TypeDef *port, uint32_t pin, uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef gp = {0};
    gp.Pin   = pin;
    gp.Mode  = mode;
    gp.Pull  = pull;
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &gp);
}

/* PR1 released: R208 holds it high, U67 passes VIN1 (the bank). */
static void sel_bank(void) { pin_mode(VREF_SEL_PORT, VREF_SEL_PIN, GPIO_MODE_INPUT, GPIO_NOPULL); }

/* PR1 driven low: U67 passes VIN2 (the 5 V switch).  Level first, then the mode. */
static void sel_5v(void)
{
    HAL_GPIO_WritePin(VREF_SEL_PORT, VREF_SEL_PIN, GPIO_PIN_RESET);
    pin_mode(VREF_SEL_PORT, VREF_SEL_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
}

static void sw_5v(bool on)
{
    HAL_GPIO_WritePin(VREF_5V_EN_PORT, VREF_5V_EN_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Pin 21 from the sense, or -1.  Changes no state. */
static int read_mv(void)
{
    int pin = -1;
    return mcu_adc_read_mv_avg(VREF_SENSE_ADC_CH, 8, &pin) == 0 ? pin * VREF_SENSE_MUL : -1;
}

static int setpoint(void) { return vref_setpoint_mv(s_src, la_vccio_get_mv()); }

static void set_up(bool up)
{
    if (up == s_up) return;
    s_up = up;
    if (s_hook) s_hook(up);
}

/* A new reading: the rail-up decision, or nothing while the hold is on. */
static void update_up(int mv)
{
    if (s_src == VREF_SRC_OFF) { set_up(false); return; }
    if (s_hold) {
        if (!vref_hold_over(s_src, setpoint(), mv, HAL_GetTick() - s_switched_ms)) return;
        s_hold = false;
    }
    set_up(vref_rail_up(s_up, mv));
}

/* Back to the bank (vref_out.h has the why). */
static void leave_5v(void)
{
    s_hold = true;
    set_up(false);               /* the expanders go in reset before pin 21 moves */
    sel_bank();                  /* U67 connects the bank once the bleeder has pin 21 down to it */
    HAL_Delay(1);                /* U67 off VIN2 before VREF_5V goes away */
    sw_5v(false);
}

void vref_out_init(void)
{
    if (!board_caps()->vref_out) return;
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    GPIO_InitTypeDef gp = {0};
    if (board_caps()->j1_isolation) {
        /* PG5 controls an inverting FET. MODE (PE0) low and PG5 low give
           MODE low, PR1 high: off, as R257 and R256 already hold it. Each
           output level is set before its MODER, MODE first. */
        __HAL_RCC_GPIOE_CLK_ENABLE();
        gp.Mode = GPIO_MODE_OUTPUT_PP;
        gp.Pull = GPIO_NOPULL;
        gp.Speed = GPIO_SPEED_FREQ_LOW;
        gp.Pin = VREF_MODE_PIN;
        HAL_GPIO_WritePin(VREF_MODE_PORT, VREF_MODE_PIN, GPIO_PIN_RESET);
        HAL_GPIO_Init(VREF_MODE_PORT, &gp);
        gp.Pin = VREF_SEL_PIN | VREF_5V_EN_PIN;
        HAL_GPIO_WritePin(GPIOG, gp.Pin, GPIO_PIN_RESET);
        HAL_GPIO_Init(GPIOG, &gp);
        pin_mode(VREF_SENSE_PORT, VREF_SENSE_PIN, GPIO_MODE_ANALOG, GPIO_NOPULL);
        s_src = VREF_SRC_OFF;
        s_hold = false;
        s_present = true;
        (void)vref_out_measure_mv();
        return;
    }

    /* The 5 V switch off first (R209 already holds it off), then pin 21 on the bank. */
    sw_5v(false);
    pin_mode(VREF_5V_EN_PORT, VREF_5V_EN_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    sel_bank();
    pin_mode(VREF_SENSE_PORT, VREF_SENSE_PIN, GPIO_MODE_ANALOG, GPIO_NOPULL);
    s_present = true;
    s_src = VREF_SRC_BANK;
    (void)vref_out_measure_mv();
    log_printf("[vref] pin 21 on the bank, %d mV (%s)\n", s_mv, vref_state_name(s_state));
}

bool vref_out_present(void) { return s_present; }

int vref_out_set_source(vref_src_t src)
{
    if (!s_present) return -1;
    if (board_caps()->j1_isolation) {
        if (src != VREF_SRC_BANK && src != VREF_SRC_5V && src != VREF_SRC_OFF) return -1;
        if (src == s_src) return 0;
        set_up(false);
        /* MODE low first: from 5 V that passes the higher input (still
           VREF_5V), then PR1 high shuts U67 down, then U68 off. */
        HAL_GPIO_WritePin(VREF_MODE_PORT, VREF_MODE_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOG, VREF_SEL_PIN, GPIO_PIN_RESET);
        sw_5v(false);
        s_src = VREF_SRC_OFF;
        s_hold = false;
        s_state = VREF_OFF;
        if (src == VREF_SRC_OFF) return 0;
        /* R224/R225 and C289 take about 6.7 ms per time constant. Allow
           decay and refuse missing ADC data or a pre-powered connector. */
        sleep_ms(42);
        /* A slow decay (a load, a bigger cap) gets more time: poll until the pin is low, bounded. */
        int mv = vref_out_measure_mv();
        for (unsigned waited = 42; mv > 200 && waited < 250; waited += 5) {
            sleep_ms(5);
            mv = vref_out_measure_mv();
        }
        if (mv < 0 || mv > 200) return -1;
        if (src == VREF_SRC_5V) {
            /* PR1 low before MODE high. Q3 lags PG5, so setting both at once
               can pass MODE high with PR1 still high: the bank on pin 21
               before 5 V. MODE low and PR1 low passes the higher input,
               which is VREF_5V once U68 is up. */
            sw_5v(true);
            HAL_Delay(3);
            HAL_GPIO_WritePin(GPIOG, VREF_SEL_PIN, GPIO_PIN_SET);
            HAL_Delay(1);
        }
        HAL_GPIO_WritePin(VREF_MODE_PORT, VREF_MODE_PIN, GPIO_PIN_SET);
        s_src = src;
        s_switched_ms = HAL_GetTick();
        s_hold = true;
        s_late_said = false;
        return 0;
    }
    if (src == s_src) return 0;
    if (src != VREF_SRC_BANK && src != VREF_SRC_5V) return -1;
    if (src == VREF_SRC_5V) {
        sw_5v(true);
        HAL_Delay(3);        /* the switch's soft start (datasheet, not measured), before U67 is pointed at it */
        sel_5v();
    } else {
        leave_5v();
    }
    s_src = src;
    s_switched_ms = HAL_GetTick();
    s_late_said = false;
    return 0;
}

void vref_out_wait_hold(void)
{
    if (!s_present) return;
    while (s_hold) {
        /* The read (up to 10 ms when it fails) before the clock, each in its own statement: in one
           call's arguments the order is up to the compiler, and the limit could be passed. */
        const int mv = read_mv();
        const uint32_t elapsed = HAL_GetTick() - s_switched_ms;
        update_up(mv);
        if (!s_hold) return;
        if (elapsed >= VREF_HOLD_WAIT_MS) {
            if (s_late_said) return;
            s_late_said = true;
            if (mv < 0)
                LOG_W("[vref] no pin 21 reading after leaving 5 V: the pull resistors stay off "
                      "until there is one\n");
            else
                LOG_W("[vref] pin 21 still at %d mV after leaving 5 V (setting %d mV): the pull "
                      "resistors stay off until it is down (a DUT feeds it, or a lot of "
                      "capacitance)\n", mv, setpoint());
            return;
        }
        sleep_ms(1);
    }
}

vref_src_t vref_out_source(void) { return s_src; }

int vref_out_measure_mv(void)
{
    if (!s_present) return -1;
    s_mv = read_mv();
    s_state = vref_classify(s_src, setpoint(), s_mv);   /* VREF_UNKNOWN without a reading */
    update_up(s_mv);
    return s_mv;
}

void vref_out_poll(uint32_t now_ms)
{
    if (!s_present || (int32_t)(now_ms - s_next_ms) < 0) return;
    s_next_ms = now_ms + VREF_POLL_MS;
    vref_state_t was = s_state;
    (void)vref_out_measure_mv();
    if (s_state != was && s_src != VREF_SRC_OFF) {
        int set = setpoint();
        if (s_src == VREF_SRC_DUT && s_state == VREF_DUT_MISSING)
            LOG_W("[vref] pin 21 at %d mV: the DUT does not supply it (the pull resistors are off "
                  "until it does)\n", s_mv);
        else if (s_state == VREF_HIGH && s_src == VREF_SRC_DUT)
            LOG_W("[vref] pin 21 at %d mV, above the %d mV the pod takes from the DUT\n",
                  s_mv, VREF_DUT_MAX_MV);
        else if (s_state == VREF_HIGH)
            LOG_W("[vref] pin 21 at %d mV, above its %d mV setting: a DUT signal above "
                  "the I/O voltage lifts it through the pulls; select 5 V or remove the signal\n",
                  s_mv, set);
        else
            log_printf("[vref] pin 21 %s: %d mV (setting %d mV, %s)\n",
                       vref_state_name(s_state), s_mv, set, vref_src_name(s_src));
    }
}

int          vref_out_last_mv(void) { return s_mv; }
vref_state_t vref_out_state(void)   { return s_present ? s_state : VREF_UNKNOWN; }
bool         vref_out_rail_up(void) { return s_present && s_up; }
void         vref_out_set_rail_hook(void (*hook)(bool up)) { s_hook = hook; }

void vref_out_emit(bp_emit_t *e)
{
    vref_emit_fields(e, s_src, setpoint(), s_mv,
                     vref_out_state(), vref_out_rail_up());
}
