/* test_vref_switch.c: J1 pin 21 going back from 5 V to the bank on digital v4, with the real
 * vref_out.c, pull_exp.c and la_io.c on a simulated circuit.
 *
 * The model follows the v4 schematic and the datasheets, not a board (none exists yet):
 *   U67 (TPS2116)  the selected input only; the bank channel stays off while pin 21 is above the
 *                  bank + 42 mV.  Below 1.6 V on VIN2 the datasheet says nothing, so every test
 *                  runs with the VIN2 channel off below 1.6 V and with it on down to 0 V.
 *   U68 (SY6280)   5 V, or 150 ohm to GND when off; C287 1 uF on its output.
 *   pin 21         1.2 uF and the DUT's capacitance, the 300k divider, an optional DUT feed.
 *   the sense      one third through a 6.7 ms filter.
 *   LA_VCCIO       11.1 uF or so with a 1k bleeder: 3.3 to 1.8 V takes a few milliseconds.
 *   the expanders  lose their registers in reset and below 1.4 V on pin 21, where U54 also
 *                  answers at U18's address.
 * Every simulated step checks that no pull-up is on while pin 21 is above the voltage the host
 * asked for, and that the chips are in reset whenever pin 21 is down.
 */
#include <stdio.h>
#include <string.h>

#include "vref_out.h"
#include "pull_exp.h"
#include "la_io.h"
#include "la_pull.h"
#include "board_caps.h"
#include "board_rev.h"
#include "mcu_adc.h"
#include "target_power.h"
#include "pico_compat.h"
#include "i2c_bus.h"
#include "board_pins.h"      /* shim_vref */

static int checks, fails;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                                                   printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- the circuit (volts, farads, seconds) ---- */
GPIO_TypeDef shim_gpiof, shim_gpiog;

#define DT        10e-6
#define BLOCK_V   0.042       /* VRCB */
#define POR_V     1.4

static double   t_s, v_pin, v_5v, v_sense, v_bank;
static double   c_dut, v_feed;        /* DUT capacitance on pin 21; > 0: the DUT holds pin 21 there */
static bool     vin2_floor;           /* the VIN2 channel is off below 1.6 V */
static bool     sel_bank_, en_5v, bank_1v8, bank_short, no_5v, adc_dead;
static bool     rst_low = true;
static uint16_t r_out[2], r_cfg[2];   /* [0] U18, [1] U54 */
static int      limit_mv;             /* > 0: no pull-up may be on above this */
static double   pin_min;
static unsigned bad_pull, bad_dip, bad_write, i2c_writes;
static double   t_off, t_sel, t_hold;     /* when U68 went off, the bank was selected, reset low */

static void chips_reset(void) { for (int i = 0; i < 2; i++) { r_out[i] = 0xFFFF; r_cfg[i] = 0xFFFF; } }

static bool pull_up_on(void)
{
    return !rst_low && ((r_out[0] & ~r_cfg[0] & 0xFFFF) || (r_out[1] & ~r_cfg[1] & 0xFFFF));
}

static void step(void)
{
    t_s += DT;
    const double want = bank_short ? 0.0 : bank_1v8 ? 1.8 : 3.3;
    if (v_bank < want || bank_short) v_bank = want;
    else { v_bank -= v_bank / 1000.0 / 11.1e-6 * DT; if (v_bank < want) v_bank = want; }

    const double cp = 1.2e-6 + c_dut, c5 = 1.0e-6;
    const bool ch2 = !sel_bank_ && (en_5v || !vin2_floor || v_5v > 1.6);
    if (en_5v && !no_5v) v_5v = 5.0;
    if (ch2) {                                         /* pin 21 and VREF_5V are one node */
        double v = (en_5v && !no_5v) ? 5.0 : (v_pin * cp + v_5v * c5) / (cp + c5);
        if (!en_5v) v -= v / 150.0 / (cp + c5) * DT;
        v_pin = v_5v = v;
    } else if (!en_5v) {
        v_5v -= v_5v / 150.0 / c5 * DT;
    }
    if (sel_bank_ && v_pin <= v_bank + BLOCK_V) v_pin = v_bank;
    v_pin -= v_pin / 300e3 / cp * DT;
    if (v_feed > 0) v_pin = v_feed;
    v_sense += (v_pin / 3.0 - v_sense) / 6.67e-3 * DT;

    if (v_pin < pin_min) pin_min = v_pin;
    if (v_pin < POR_V) {
        if (!rst_low && limit_mv > 0) bad_dip++;
        chips_reset();
    }
    if (limit_mv > 0 && pull_up_on() && v_pin * 1000.0 > limit_mv) bad_pull++;
}

static void run_ms(double ms) { for (double e = t_s + ms / 1e3; t_s < e; ) step(); }

/* ---- the firmware's side ---- */
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint32_t pin, GPIO_PinState s)
{
    if (port != GPIOG) return;
    if (pin == VREF_5V_EN_PIN) { if (en_5v && !s) t_off = t_s; en_5v = s; }
    if (pin == LA_VCCIO_SW_PIN) bank_1v8 = !s;
    if (pin == PULL_RST_PIN) {
        if (!rst_low && !s) t_hold = t_s;
        rst_low = !s;
        if (rst_low) chips_reset();
    }
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint32_t pin)
{
    (void)port; (void)pin;
    return bank_1v8 ? GPIO_PIN_RESET : GPIO_PIN_SET;
}
static unsigned s_gpio_inits;
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init)
{
    s_gpio_inits++;
    if (port == VREF_SEL_PORT && init->Pin == VREF_SEL_PIN) {
        bool bank = init->Mode == GPIO_MODE_INPUT;   /* released: R208 pulls it high */
        if (bank && !sel_bank_) t_sel = t_s;
        sel_bank_ = bank;
    }
    if (port == LA_VCCIO_SW_PORT && init->Pin == LA_VCCIO_SW_PIN && init->Mode == GPIO_MODE_INPUT)
        bank_1v8 = false;                             /* R151 */
}
void     HAL_Delay(uint32_t ms)   { run_ms(ms); }
void     sleep_ms(uint32_t ms)    { run_ms(ms); }
uint32_t HAL_GetTick(void)        { return (uint32_t)(t_s * 1e3); }

static unsigned s_adc_reads;
int mcu_adc_read_mv_avg(uint32_t channel, unsigned n, int *out_mv)
{
    (void)channel; (void)n;
    s_adc_reads++;
    if (adc_dead) { run_ms(10); return -1; }          /* the conversion timeout */
    run_ms(0.13);
    *out_mv = (int)(v_sense * 1e3 + 0.5);
    return 0;
}

int i2c_bus_write(uint8_t addr, const uint8_t *b, size_t len)
{
    i2c_writes++;
    if (rst_low || v_pin < POR_V || len != 3 || (addr != 0x20 && addr != 0x21)) { bad_write++; return -1; }
    uint16_t v = (uint16_t)(b[1] | (b[2] << 8));
    if (b[0] == TCA6416_REG_OUTPUT0) r_out[addr - 0x20] = v;
    else                             r_cfg[addr - 0x20] = v;
    return 0;
}

int target_power_get_cached(int efuse, bool *enabled, bool *fault)
{
    (void)efuse;
    if (enabled) *enabled = false;
    if (fault) *fault = false;
    return 0;
}
pull_str_t la_pull_strength_for(unsigned la, int io_mv) { (void)la; (void)io_mv; return PULL_STR_10K; }
void la_pull_all_off(void) { pull_exp_all_off(); }

/* ---- helpers ---- */

/* What the chips really hold (not what pull_exp.c thinks) is what was asked for. */
static bool chips_have(pull_exp_dir_t la2, pull_exp_dir_t la8)
{
    tca6416_regs_t a = { r_out[0], r_cfg[0] }, b = { r_out[1], r_cfg[1] };
    return !rst_low && pull_exp_channel(a, b, 2, NULL) == la2 && pull_exp_channel(a, b, 8, NULL) == la8;
}

/* The hw worker's loop for this long. */
static void worker_ms(unsigned ms)
{
    for (unsigned i = 0; i < ms; i++) { run_ms(1); vref_out_poll(HAL_GetTick()); pull_exp_poll(); }
}

static void clear_flags(void)
{
    bad_pull = bad_dip = bad_write = 0;
    pin_min = v_pin;
    t_off = t_sel = t_hold = -1;
}

/* On 5 V, LA2 (U54) pulled up and LA8 (U18) pulled down. */
static void on_5v(bool floor)
{
    limit_mv = 0;
    c_dut = 0; v_feed = 0; vin2_floor = floor;
    bank_short = no_5v = adc_dead = false;
    worker_ms(200);
    CHECK(la_vccio_set_mv(LA_VCCIO_5V0) == 0 && vref_out_source() == VREF_SRC_5V, "on 5 V");
    CHECK(la_pull_backend_exp.set(2, LA_PULL_UP, PULL_STR_10K) == 0 &&
          la_pull_backend_exp.set(8, LA_PULL_DOWN, PULL_STR_2K2) == 0, "pulls on");
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && v_pin > 4.9, "pulls on the wire at 5 V");
    clear_flags();
}

static void check_order(const char *what)
{
    CHECK(t_hold >= 0 && t_hold <= t_off && t_off < t_sel, "%s: hold (%.4f), U68 off (%.4f), bank (%.4f)",
          what, t_hold, t_off, t_sel);
    CHECK(bad_pull == 0, "%s: a pull-up on above the asked-for voltage (%u steps)", what, bad_pull);
    CHECK(bad_dip == 0, "%s: out of reset with pin 21 down (%u steps)", what, bad_dip);
    CHECK(bad_write == 0, "%s: %u expander writes in reset or with pin 21 down", what, bad_write);
}

/* ---- tests ---- */

/* 5 V to 3.3 V and to 1.8 V: pin 21 drops, and the pulls are back when the call returns. */
static void test_normal(int mv, bool floor)
{
    char what[48];
    snprintf(what, sizeof(what), "5 V to %d mV%s", mv, floor ? "" : ", no VIN2 floor");
    on_5v(floor);
    limit_mv = mv + VREF_HIGH_MARGIN_MV;
    const double t0 = t_s;
    CHECK(la_vccio_set_mv(mv) == 0, "%s", what);
    check_order(what);
    CHECK((t_sel - t_off) < 0.008, "%s: drained in %.1f ms", what, (t_sel - t_off) * 1e3);
    CHECK(t_s - t0 < 0.045, "%s: took %.1f ms", what, (t_s - t0) * 1e3);
    CHECK(v_pin * 1000.0 > mv - 50 && v_pin * 1000.0 < mv + 50, "%s: pin 21 at %.2f V", what, v_pin);
    /* The sense never shows how far pin 21 dips: without the hold the rail-up reading misses it. */
    if (!floor) CHECK(pin_min < 0.1, "%s: pin 21 went down to %.2f V", what, pin_min);
    CHECK(vref_out_rail_up() && pull_exp_held() == NULL, "%s: nothing held", what);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "%s: the pulls are back on the chips", what);
    worker_ms(200);
    check_order(what);
    CHECK(vref_out_state() == VREF_OK && chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "%s: steady", what);
}

/* The hold itself: no early end on an old reading, and a pull asked for meanwhile is refused. */
static void test_hold(void)
{
    on_5v(true);
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    const int last = vref_out_last_mv();
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0, "switch");
    CHECK(vref_out_last_mv() == last, "the last reading is the one from before (BP0028)");
    CHECK(!vref_out_rail_up() && rst_low, "returns with the hold on");
    CHECK(pull_exp_held() && !strcmp(pull_exp_held(), "pin21_down"), "reported as pin21_down");
    CHECK(la_pull_backend_exp.set(3, LA_PULL_UP, PULL_STR_10K) == LA_PULL_ERR_RAIL, "a pull up refused");
    CHECK(la_pull_backend_exp.set(8, LA_PULL_NONE, PULL_STR_NONE) == 0, "off is allowed");
    const unsigned w = i2c_writes;
    (void)vref_out_measure_mv();
    vref_out_end_hold();
    CHECK(rst_low && i2c_writes == w, "a reading before the sense settled does not end it");
    run_ms(VREF_SENSE_SETTLE_MS + 1);
    vref_out_end_hold();
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_OFF), "back as asked, with LA8 off");
    CHECK(vref_out_last_mv() != -1, "a last reading");
    const unsigned r = s_adc_reads;
    vref_out_end_hold();
    CHECK(s_adc_reads == r, "nothing to end: no reading");
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0 && s_adc_reads == r, "the same source again: nothing");
    check_order("hold");
}

/* A DUT that feeds pin 21: the bank is selected at the timeout, and the pulls wait. */
static void test_timeout_fed(void)
{
    on_5v(true);
    v_feed = 4.8;
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    CHECK(la_vccio_set_mv(LA_VCCIO_3V3) == 0, "the voltage change still succeeds");
    check_order("fed");
    const double drain = (t_sel - t_off) * 1e3;
    CHECK(sel_bank_ && !en_5v && drain >= VREF_DRAIN_TIMEOUT_MS - 1.0 && drain <= VREF_DRAIN_TIMEOUT_MS + 2.5,
          "bank selected after %.1f ms", drain);
    CHECK(rst_low && !vref_out_rail_up(), "the pulls stay off");
    worker_ms(500);
    CHECK(rst_low && vref_out_state() == VREF_HIGH, "still off while fed, state %s",
          vref_state_name(vref_out_state()));
    v_feed = 0;                                        /* the DUT stops: the divider drains it */
    worker_ms(1000);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && vref_out_state() == VREF_OK, "back when it drops");
    check_order("fed, then released");
}

/* No ADC reading: bounded, the bank selected, and the pulls off until there is one. */
static void test_timeout_no_reading(void)
{
    on_5v(true);
    adc_dead = true;
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0, "switch");
    const double drain = (t_sel - t_off) * 1e3;
    CHECK(sel_bank_ && drain <= VREF_DRAIN_TIMEOUT_MS + 12.0, "no reading: bank selected after %.1f ms", drain);
    worker_ms(300);
    CHECK(rst_low, "no reading: the pulls stay off");
    adc_dead = false;
    worker_ms(200);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "the first reading brings them back");
    check_order("no reading");
}

/* DUT capacitance on pin 21: drained before the timeout up to a few hundred uF. */
static void test_dut_capacitance(double uf, bool in_time)
{
    char what[32];
    snprintf(what, sizeof(what), "%.0f uF", uf);
    on_5v(true);
    c_dut = uf * 1e-6;
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    CHECK(la_vccio_set_mv(LA_VCCIO_3V3) == 0, "%s", what);
    check_order(what);
    const double drain = (t_sel - t_off) * 1e3;
    if (in_time) {
        CHECK(drain < VREF_DRAIN_TIMEOUT_MS, "%s: drained in %.1f ms", what, drain);
        CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "%s: the pulls are back", what);
    } else {
        CHECK(drain >= VREF_DRAIN_TIMEOUT_MS - 1.0 && rst_low, "%s: timeout (%.1f ms), pulls off", what, drain);
        CHECK(sel_bank_, "%s: on the bank anyway", what);
    }
}

/* Pin 21 shorted after the switch: an old high reading does not bring the pulls back. */
static void test_bank_dead(void)
{
    on_5v(false);
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    bank_short = true;
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0, "switch");
    worker_ms(300);
    CHECK(rst_low && !vref_out_rail_up() && vref_out_state() == VREF_SHORT, "stays held");
    bank_short = false;
    worker_ms(200);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "back with the rail");
    check_order("dead bank");
}

/* Back to 5 V during the hold ends it at 5 V, and 5 V that fails goes back to the bank. */
static void test_5v_again(void)
{
    on_5v(true);
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0, "switch");
    CHECK(la_vccio_set_mv(LA_VCCIO_5V0) == 0 && chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "5 V again, pulls back");
    CHECK(la_vccio_set_mv(LA_VCCIO_1V8) == 0, "1.8 V");
    worker_ms(100);
    clear_flags();
    no_5v = true;
    CHECK(la_vccio_set_mv(LA_VCCIO_5V0) == -3, "5 V missing");
    CHECK(vref_out_last_mv() >= 0 && vref_out_last_mv() < 1800, "BP0028 reports the failed 5 V reading, %d mV",
          vref_out_last_mv());
    CHECK(sel_bank_ && !en_5v && bank_1v8, "back on the 1.8 V bank");
    CHECK(bad_write == 0, "no write with pin 21 down");
    no_5v = false;
    worker_ms(100);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "pulls back");
}

static void test_old_board(void)
{
    board_caps_init(BOARD_REV_V3);
    const unsigned g = s_gpio_inits, r = s_adc_reads;
    const double t0 = t_s;
    vref_out_init();
    CHECK(vref_out_set_source(VREF_SRC_5V) == -1 && vref_out_set_source(VREF_SRC_BANK) == -1, "v3: not present");
    vref_out_end_hold();
    vref_out_poll(1000);
    CHECK(vref_out_measure_mv() == -1 && !vref_out_rail_up(), "v3: no reading");
    CHECK(s_gpio_inits == g && s_adc_reads == r && t_s == t0, "v3: no pin, ADC or delay");
}

int main(void)
{
    test_old_board();   /* first: vref_out.c is still as at boot */

    board_caps_init(BOARD_REV_V4);
    chips_reset();
    sel_bank_ = true;
    run_ms(100);
    la_vccio_init();
    vref_out_init();
    pull_exp_init();
    CHECK(vref_out_rail_up() && pull_exp_live(), "boot: pin 21 on the bank");

    for (int floor = 0; floor < 2; floor++) {
        test_normal(LA_VCCIO_3V3, floor);
        test_normal(LA_VCCIO_1V8, floor);
    }
    test_hold();
    test_timeout_fed();
    test_timeout_no_reading();
    test_dut_capacitance(10, true);
    test_dut_capacitance(100, true);
    test_dut_capacitance(470, true);
    test_dut_capacitance(2200, false);
    test_bank_dead();
    test_5v_again();
    printf("test_vref_switch: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
