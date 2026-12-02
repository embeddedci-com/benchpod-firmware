/* test_vref_switch.c: J1 pin 21 going back from 5 V to the bank on digital v4, with the real
 * vref_out.c, pull_exp.c and la_io.c on a simulated circuit.
 *
 * The model follows the v4 schematic with the 1k bleeder on pin 21, the +3V3_LA switch and the
 * datasheets, at nominal values, not a board (none exists yet):
 *   U67 (TPS2116)  the selected input only, off while pin 21 is more than 42 mV above it.  When it
 *                  turns on, the two sides share their charge at once (no soft start: worst case).
 *   U68 (SY6280)   5 V, or 150 ohm to GND when off; C287 1 uF on its output.
 *   pin 21         1.2 uF and the DUT's capacitance, the bleeder, the 300k divider, an optional DUT
 *                  feed or short.
 *   the sense      one third through a 6.7 ms filter.
 *   LA_VCCIO       12.1 uF with a 1k bleeder (R175), charged by U8 with at most 0.68 A.  To go
 *                  from 3.3 to 1.8 V it has to discharge.
 *   the expanders  lose their registers in reset and below 1.4 V on pin 21, where U54 also
 *                  answers at U18's address.
 * Not modeled: U67's switchover time, soft start and possible reset, resistance and inductance in
 * the path, the +3V3 supply's own drop, and capacitors losing value under voltage.
 * Every simulated step checks that no pull-up is on while pin 21 is above the voltage the host
 * asked for (+200 mV), that the chips are in reset whenever pin 21 is down, and how low LA_VCCIO
 * goes.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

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
#define C_BANK    12.1e-6     /* C66, C53, C67, C8 */
#define R_BLEED   1000.0
#define I_LA      0.68        /* the +3V3_LA switch's limit (nominal) */

static double   t_s, v_pin, v_5v, v_sense, v_bank;
static double   c_dut, v_feed;        /* DUT capacitance on pin 21; > 0: the DUT holds pin 21 there */
static bool     sel_bank_, en_5v, bank_1v8, pin_short, no_5v, adc_dead;
static bool     rst_low = true;
static uint16_t r_out[2], r_cfg[2];   /* [0] U18, [1] U54 */
static int      limit_mv;             /* > 0: no pull-up may be on above this */
static double   bank_min;             /* the lowest LA_VCCIO since clear_flags */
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
    const double cp = 1.2e-6 + c_dut, c5 = 1.0e-6;
    const double want = bank_1v8 ? 1.8 : 3.3;

    /* each node by itself */
    v_bank -= v_bank / 1000.0 / C_BANK * DT;
    v_pin  -= (v_pin / R_BLEED + v_pin / 300e3) / cp * DT;
    if (!en_5v) v_5v -= v_5v / 150.0 / c5 * DT;
    if (v_feed > 0) v_pin = v_feed;
    if (pin_short)  v_pin = 0;

    /* U67: the selected channel, unless it blocks */
    if (sel_bank_ && v_pin <= v_bank + BLOCK_V) {
        v_bank = v_pin = pin_short ? 0.0 : (v_pin * cp + v_bank * C_BANK) / (cp + C_BANK);
    } else if (!sel_bank_ && v_pin <= v_5v + BLOCK_V) {
        v_5v = v_pin = pin_short ? 0.0 : (v_pin * cp + v_5v * c5) / (cp + c5);
    }

    if (v_bank < bank_min) bank_min = v_bank;   /* before U8 refills it: one step is up to 0.56 V */

    /* the supplies: U8 into LA_VCCIO (and pin 21 when connected), U68 into VREF_5V */
    if (v_bank < want && !(sel_bank_ && pin_short)) {
        const double dv = I_LA / C_BANK * DT;
        v_bank = v_bank + dv < want ? v_bank + dv : want;
    }
    if (en_5v && !no_5v && !(!sel_bank_ && pin_short)) v_5v = 5.0;
    if (!sel_bank_ && en_5v && !no_5v && !pin_short) v_pin = 5.0;

    v_sense += (v_pin / 3.0 - v_sense) / 6.67e-3 * DT;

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
    if (pin == VREF_5V_EN_PIN) { if (en_5v && !s) t_off = t_s; en_5v = (s == GPIO_PIN_SET); }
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
    bank_min = v_bank;
    t_off = t_sel = t_hold = -1;
}

/* On 5 V, LA2 (U54) pulled up and LA8 (U18) pulled down. */
static void on_5v(void)
{
    limit_mv = 0;
    c_dut = 0; v_feed = 0;
    pin_short = no_5v = adc_dead = false;
    worker_ms(1000);
    CHECK(la_vccio_set_mv(LA_VCCIO_5V0) == 0 && vref_out_source() == VREF_SRC_5V, "on 5 V");
    CHECK(la_pull_backend_exp.set(2, LA_PULL_UP, PULL_STR_10K) == 0 &&
          la_pull_backend_exp.set(8, LA_PULL_DOWN, PULL_STR_2K2) == 0, "pulls on");
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && v_pin > 4.9, "pulls on the wire at 5 V");
    clear_flags();
}

static void check_safe(const char *what)
{
    CHECK(bad_pull == 0, "%s: a pull-up on above the asked-for voltage (%u steps)", what, bad_pull);
    CHECK(bad_dip == 0, "%s: out of reset with pin 21 down (%u steps)", what, bad_dip);
    CHECK(bad_write == 0, "%s: %u expander writes in reset or with pin 21 down", what, bad_write);
}

/* Hold first, then the bank, then U68 off (at least about 1 ms later). */
static void check_order(const char *what)
{
    CHECK(t_hold >= 0 && t_hold <= t_sel && t_off - t_sel > 0.9e-3, "%s: hold (%.4f), bank (%.4f), U68 off (%.4f)",
          what, t_hold, t_sel, t_off);
    check_safe(what);
}

/* The time the wait may take: its limit, a failing read, a sleep, the clock's resolution, and the
   1 ms in set_source. */
#define WAIT_MAX_S  ((VREF_HOLD_WAIT_MS + 10.0 + 1.0 + 1.0 + 1.0) / 1e3)

static bool held_is_pin21(void)
{
    return pull_exp_held() && !strcmp(pull_exp_held(), "pin21_down");
}

/* ---- tests ---- */

/* 5 V to the bank: pin 21 is there and the pulls are back when the call returns, and LA_VCCIO
   never goes below its setting.  DUT capacitance up to what the wait covers. */
static void test_in_time(int mv, double uf, double max_s)
{
    char what[48];
    snprintf(what, sizeof(what), "5 V to %d mV, %.0f uF", mv, uf);
    on_5v();
    c_dut = uf * 1e-6;
    limit_mv = mv + VREF_HIGH_MARGIN_MV;
    const double t0 = t_s;
    CHECK(la_vccio_set_mv(mv) == 0, "%s", what);
    check_order(what);
    CHECK(t_s - t0 < max_s, "%s: took %.1f ms", what, (t_s - t0) * 1e3);
    CHECK(v_pin * 1000.0 > mv - 20 && v_pin * 1000.0 < mv + VREF_HIGH_MARGIN_MV, "%s: pin 21 at %.2f V", what, v_pin);
    CHECK(vref_out_rail_up() && pull_exp_held() == NULL, "%s: nothing held", what);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "%s: the pulls are back on the chips", what);
    worker_ms(1000);
    check_order(what);
    CHECK(bank_min * 1000.0 > mv - 20, "%s: LA_VCCIO went down to %.2f V", what, bank_min);
    CHECK(vref_out_state() == VREF_OK && chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "%s: steady", what);
}

/* More capacitance than the wait covers: the call returns at its limit with the pulls off, and
   the worker's polling brings them back. */
static void test_late(int mv, double uf)
{
    char what[48];
    snprintf(what, sizeof(what), "late, 5 V to %d mV, %.0f uF", mv, uf);
    on_5v();
    c_dut = uf * 1e-6;
    limit_mv = mv + VREF_HIGH_MARGIN_MV;
    const double t0 = t_s;
    CHECK(la_vccio_set_mv(mv) == 0, "%s", what);
    CHECK(t_s - t0 >= VREF_HOLD_WAIT_MS / 1e3 && t_s - t0 < WAIT_MAX_S, "%s: took %.1f ms", what, (t_s - t0) * 1e3);
    CHECK(rst_low && !vref_out_rail_up() && held_is_pin21(), "%s: the pulls stay off", what);
    worker_ms(3000);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && vref_out_state() == VREF_OK, "%s: back by itself", what);
    CHECK(bank_min * 1000.0 > mv - 20, "%s: LA_VCCIO went down to %.2f V", what, bank_min);
    check_order(what);
}

/* The hold itself: no early end, and a pull asked for meanwhile is refused. */
static void test_hold(void)
{
    on_5v();
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    const int last = vref_out_last_mv();
    const double t0 = t_s;
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0 && t_s - t0 < 0.002, "the switch takes about 1 ms");
    CHECK(vref_out_last_mv() == last, "the last reading is the one from before (BP0028)");
    CHECK(!vref_out_rail_up() && rst_low, "returns with the hold on");
    CHECK(held_is_pin21(), "reported as pin21_down");
    CHECK(la_pull_backend_exp.set(3, LA_PULL_UP, PULL_STR_10K) == LA_PULL_ERR_RAIL, "a pull up refused");
    CHECK(la_pull_backend_exp.set(8, LA_PULL_NONE, PULL_STR_NONE) == 0, "off is allowed");
    const unsigned w = i2c_writes;
    run_ms(16);  /* the sense is inside the band by now, but not settled */
    CHECK(vref_out_measure_mv() < 3300 + VREF_HIGH_MARGIN_MV, "%d mV", vref_out_last_mv());
    CHECK(rst_low && i2c_writes == w, "a reading before the sense settled does not end it");
    const int m = vref_out_last_mv();
    vref_out_wait_hold();
    CHECK(t_s - t_off >= (VREF_SENSE_SETTLE_MS - 1) / 1e3 && t_s - t_off < 0.025, "ended %.1f ms after the switch",
          (t_s - t_off) * 1e3);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_OFF), "back as asked, with LA8 off");
    CHECK(vref_out_last_mv() == m, "waiting does not change the last reading");
    const unsigned r = s_adc_reads;
    vref_out_wait_hold();
    CHECK(s_adc_reads == r, "not held: no reading");
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0 && s_adc_reads == r, "the same source again: nothing");
    check_order("hold");
}

/* A DUT that feeds pin 21: bounded, the pulls off and the state reported for as long as it does. */
static void test_fed(int mv)
{
    char what[32];
    snprintf(what, sizeof(what), "fed at %d mV", mv);
    on_5v();
    v_feed = 4.8;
    limit_mv = mv + VREF_HIGH_MARGIN_MV;
    double t0 = t_s;
    CHECK(la_vccio_set_mv(mv) == 0, "%s: the voltage change still succeeds", what);
    CHECK(t_s - t0 >= VREF_HOLD_WAIT_MS / 1e3 && t_s - t0 < WAIT_MAX_S, "%s: took %.1f ms", what, (t_s - t0) * 1e3);
    CHECK(sel_bank_ && !en_5v && rst_low && !vref_out_rail_up(), "%s: on the bank, the pulls off", what);
    worker_ms(2000);
    CHECK(rst_low && held_is_pin21() && vref_out_state() == VREF_HIGH, "%s: still off, state %s", what,
          vref_state_name(vref_out_state()));
    char buf[160];
    bp_emit_t e;
    bp_emit_init(&e, buf, sizeof(buf));
    vref_out_emit(&e);
    CHECK(strstr(buf, "\"state\":\"high\",\"up\":false"), "%s: reported: %s", what, buf);
    CHECK(la_pull_backend_exp.set(3, LA_PULL_UP, PULL_STR_10K) == LA_PULL_ERR_RAIL, "%s: a pull is refused", what);
    /* Set again while fed: the wait is over, so only the settle. */
    t0 = t_s;
    CHECK(la_vccio_set_mv(mv) == 0 && t_s - t0 < 0.040 && rst_low, "%s: again took %.1f ms", what, (t_s - t0) * 1e3);
    v_feed = 0;
    worker_ms(200);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && vref_out_state() == VREF_OK, "%s: back when it stops", what);
    CHECK(bank_min * 1000.0 > mv - 20, "%s: LA_VCCIO went down to %.2f V", what, bank_min);
    check_order(what);
}

/* No ADC reading (each try takes 10 ms): still bounded, whatever order the compiler evaluates
   arguments in, and the pulls off until there is a reading. */
static void test_no_reading(void)
{
    on_5v();
    adc_dead = true;
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    const double t0 = t_s;
    CHECK(la_vccio_set_mv(LA_VCCIO_3V3) == 0, "no reading: the voltage change still succeeds");
    CHECK(t_s - t0 >= VREF_HOLD_WAIT_MS / 1e3 && t_s - t0 < WAIT_MAX_S, "no reading: took %.1f ms", (t_s - t0) * 1e3);
    worker_ms(300);
    CHECK(rst_low && vref_out_state() == VREF_UNKNOWN, "no reading: the pulls stay off");
    adc_dead = false;
    worker_ms(200);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "the first reading brings them back");
    check_order("no reading");
}

/* Pin 21 shorted during the switch: the old 5 V in the sense does not bring the pulls back while
   it falls through the "up" range. */
static void test_short(void)
{
    on_5v();
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    CHECK(vref_out_set_source(VREF_SRC_BANK) == 0, "switch");
    pin_short = true;
    vref_out_wait_hold();
    worker_ms(300);
    CHECK(rst_low && !vref_out_rail_up() && vref_out_state() == VREF_SHORT, "short: off, state %s",
          vref_state_name(vref_out_state()));
    CHECK(v_bank < 0.1, "short: the LA bank goes down with pin 21");
    pin_short = false;
    worker_ms(200);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && vref_out_state() == VREF_OK, "back when the short is gone");
    check_order("short");
}

/* Back to 5 V during the hold ends it at 5 V, and 5 V that fails goes back to the bank. */
static void test_5v_again(void)
{
    on_5v();
    v_feed = 4.8;                    /* keeps the hold on */
    CHECK(la_vccio_set_mv(LA_VCCIO_3V3) == 0 && rst_low, "held");
    CHECK(la_vccio_set_mv(LA_VCCIO_5V0) == 0 && chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "5 V again, pulls back");
    v_feed = 0;
    CHECK(la_vccio_set_mv(LA_VCCIO_1V8) == 0, "1.8 V");
    worker_ms(100);
    clear_flags();
    no_5v = true;
    CHECK(la_vccio_set_mv(LA_VCCIO_5V0) == -3, "5 V missing");
    CHECK(vref_out_last_mv() >= 0 && vref_out_last_mv() < 500, "BP0028 reports the failed 5 V reading, %d mV",
          vref_out_last_mv());
    CHECK(sel_bank_ && !en_5v && bank_1v8, "back on the 1.8 V bank");
    CHECK(bad_write == 0, "no write with pin 21 down");
    no_5v = false;
    worker_ms(100);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "pulls back");
}

/* ---- pin 21 from the DUT (source dut): both pod sources off, the DUT's rail on the pin ----
   The DUT is v_feed (it holds pin 21 at its rail; the model lets the pod's bank share the node
   when it is selected, which is the real contention the order of the switch avoids). */

/* The bank at `mv`, no DUT, LA2 pulled up and LA8 down, nothing held. */
static void on_bank(int mv)
{
    limit_mv = 0;
    c_dut = 0; v_feed = 0;
    pin_short = no_5v = adc_dead = false;
    CHECK(la_io_set_vref_pod() == 0, "pod supplies pin 21");
    worker_ms(300);
    CHECK(la_vccio_set_mv(mv) == 0, "bank %d", mv);
    worker_ms(300);
    CHECK(la_pull_backend_exp.set(2, LA_PULL_UP, PULL_STR_10K) == 0 &&
          la_pull_backend_exp.set(8, LA_PULL_DOWN, PULL_STR_2K2) == 0, "pulls on");
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && vref_out_source() == VREF_SRC_BANK, "on the bank");
    clear_flags();
}

static void check_dut_safe(const char *what)
{
    CHECK(bad_dip == 0, "%s: out of reset with pin 21 down (%u steps)", what, bad_dip);
    CHECK(bad_write == 0, "%s: %u expander writes in reset or with pin 21 down", what, bad_write);
    CHECK(bad_pull == 0, "%s: a pull-up on above the DUT maximum (%u steps)", what, bad_pull);
}

/* A DUT at `v` is accepted: the pod's sources are off, pin 21 is the DUT's, the pulls come back as they were. */
static void test_dut_ok(double v, int bank_mv)
{
    char what[40];
    snprintf(what, sizeof(what), "dut at %.2f V, bank %d", v, bank_mv);
    on_bank(bank_mv);
    v_feed = v;
    limit_mv = VREF_DUT_MAX_MV;
    const double t0 = t_s;
    CHECK(la_io_set_vref_dut() == 0 && vref_out_source() == VREF_SRC_DUT, "%s: accepted", what);
    CHECK(!en_5v && !sel_bank_, "%s: U68 off, PR1 low", what);
    CHECK(t_s - t0 < 0.040, "%s: took %.1f ms", what, (t_s - t0) * 1e3);
    worker_ms(100);
    CHECK(vref_out_state() == VREF_OK && vref_out_rail_up() && fabs(vref_out_last_mv() - v * 1000.0) < 60,
          "%s: ok at %d mV", what, vref_out_last_mv());
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "%s: the pulls are back as asked", what);
    CHECK(la_io_get_mv() == bank_mv, "%s: the pod's I/O voltage stays", what);
    char buf[160];
    bp_emit_t e;
    bp_emit_init(&e, buf, sizeof(buf));
    vref_out_emit(&e);
    CHECK(strstr(buf, "\"source\":\"dut\",\"set_mv\":0,") && strstr(buf, "\"state\":\"ok\",\"up\":true"),
          "%s: reported: %s", what, buf);
    check_dut_safe(what);
}

/* The DUT's rail goes away and comes back (power_off of the DUT rail, then power_on). */
static void test_dut_rail_cycle(void)
{
    on_bank(LA_VCCIO_3V3);
    v_feed = 3.3;
    limit_mv = VREF_DUT_MAX_MV;
    CHECK(la_io_set_vref_dut() == 0, "cycle: accepted");
    worker_ms(100);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "cycle: pulls on");
    /* The DUT rail off: pin 21 collapses.  The expanders reset themselves below 1.4 V before the
       worker's next 50 ms sample sees it, so what counts is how soon the hook holds them. */
    limit_mv = 0;
    v_feed = 0;
    const double t_off_dut = t_s;
    while (!rst_low && t_s - t_off_dut < 0.2) worker_ms(1);
    CHECK(rst_low && t_s - t_off_dut < 0.08, "cycle: held in reset %.0f ms after the rail went", (t_s - t_off_dut) * 1e3);
    worker_ms(300);
    CHECK(vref_out_source() == VREF_SRC_DUT && vref_out_state() == VREF_DUT_MISSING, "cycle: state %s",
          vref_state_name(vref_out_state()));
    CHECK(rst_low && !vref_out_rail_up() && held_is_pin21(), "cycle: the expanders are in reset, held pin21_down");
    CHECK(la_pull_backend_exp.set(3, LA_PULL_UP, PULL_STR_10K) == LA_PULL_ERR_RAIL, "cycle: a pull is refused");
    CHECK(v_pin < 0.05, "cycle: the pod does not drive pin 21 (%.2f V)", v_pin);
    char buf[160];
    bp_emit_t e;
    bp_emit_init(&e, buf, sizeof(buf));
    vref_out_emit(&e);
    CHECK(strstr(buf, "\"source\":\"dut\"") && strstr(buf, "\"state\":\"dut_missing\",\"up\":false"),
          "cycle: reported: %s", buf);
    v_feed = 3.3;                      /* the DUT rail on again */
    worker_ms(300);
    CHECK(vref_out_state() == VREF_OK && chips_have(PULL_EXP_UP, PULL_EXP_DOWN), "cycle: back as it was");
    CHECK(bad_write == 0, "cycle: %u expander writes in reset or with pin 21 down", bad_write);
}

/* No DUT rail, or one outside 1.65 to 5.5 V: refused, the pod supplies pin 21 again, the pulls as asked. */
static void test_dut_refused(double v, const char *what)
{
    on_bank(LA_VCCIO_3V3);
    v_feed = v;
    limit_mv = 3300 + VREF_HIGH_MARGIN_MV;
    if (v > 3.5) limit_mv = 0;          /* a DUT above the bank feeds pin 21: the hold keeps the pulls off */
    CHECK(la_io_set_vref_dut() == -3, "%s: refused", what);
    CHECK(vref_out_source() == VREF_SRC_BANK && sel_bank_ && !en_5v, "%s: back on the bank", what);
    CHECK(vref_out_last_mv() >= 0 && fabs(vref_out_last_mv() - v * 1000.0) < 120, "%s: BP0096 reports %d mV", what,
          vref_out_last_mv());
    v_feed = 0;
    worker_ms(300);
    CHECK(vref_out_state() == VREF_OK && v_pin > 3.2 && chips_have(PULL_EXP_UP, PULL_EXP_DOWN),
          "%s: the pod's 3.3 V and the pulls are back (%.2f V)", what, v_pin);
    CHECK(bad_dip == 0 && bad_write == 0, "%s: no write with pin 21 down (%u, %u)", what, bad_dip, bad_write);
    /* A DUT between 0 and the bank holding pin 21 low drags the shared node while U67 connects the
       bank: the same contention as a DUT that is wired wrong, not modeled further. */
    /* Pin 21 was down while U67 reconnected the bank, which shares its charge with pin 21's 1.2 uF:
       LA_VCCIO dips to about 3.0 V for a moment (no pin in use: the change is refused otherwise). */
    CHECK((v > 0.01 && v < 3.3) || bank_min * 1000.0 > 2950, "%s: LA_VCCIO went down to %.2f V", what, bank_min);
}

/* Back from the DUT to the pod, also while the DUT still feeds the pin. */
static void test_dut_to_pod(void)
{
    on_bank(LA_VCCIO_1V8);
    v_feed = 3.3;
    CHECK(la_io_set_vref_dut() == 0, "to pod: dut");
    worker_ms(100);
    limit_mv = 1800 + VREF_HIGH_MARGIN_MV;
    CHECK(la_io_set_vref_pod() == 0 && vref_out_source() == VREF_SRC_BANK, "to pod: back");
    CHECK(rst_low && !vref_out_rail_up(), "to pod: the DUT's 3.3 V is above 1.8 V: the pulls stay off");
    v_feed = 0;
    worker_ms(300);
    CHECK(chips_have(PULL_EXP_UP, PULL_EXP_DOWN) && vref_out_state() == VREF_OK && v_pin > 1.7 && v_pin < 2.0,
          "to pod: pulls back at 1.8 V (%.2f V)", v_pin);
    CHECK(bad_pull == 0 && bad_write == 0 && bad_dip == 0, "to pod: safe");
}

static void test_old_board(void)
{
    board_caps_init(BOARD_REV_V3);
    const unsigned g = s_gpio_inits, r = s_adc_reads;
    const double t0 = t_s;
    vref_out_init();
    CHECK(vref_out_set_source(VREF_SRC_5V) == -1 && vref_out_set_source(VREF_SRC_BANK) == -1, "v3: not present");
    vref_out_wait_hold();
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

    test_in_time(LA_VCCIO_3V3, 0, 0.040);      /* no longer than the settle */
    test_in_time(LA_VCCIO_1V8, 0, 0.040);
    test_in_time(LA_VCCIO_3V3, 10, 0.040);
    test_in_time(LA_VCCIO_1V8, 10, 0.040);
    test_in_time(LA_VCCIO_3V3, 100, WAIT_MAX_S);
    test_in_time(LA_VCCIO_1V8, 100, WAIT_MAX_S);   /* what the docs promise */
    test_in_time(LA_VCCIO_3V3, 250, WAIT_MAX_S);
    test_late(LA_VCCIO_1V8, 220);
    test_late(LA_VCCIO_3V3, 470);
    test_hold();
    test_fed(LA_VCCIO_3V3);
    test_fed(LA_VCCIO_1V8);
    test_no_reading();
    test_short();
    test_5v_again();
    test_dut_ok(3.3, LA_VCCIO_3V3);
    test_dut_ok(1.8, LA_VCCIO_1V8);
    test_dut_ok(1.7, LA_VCCIO_3V3);
    test_dut_ok(5.0, LA_VCCIO_3V3);
    test_dut_ok(5.4, LA_VCCIO_1V8);
    test_dut_rail_cycle();
    test_dut_refused(0.0, "no DUT");
    test_dut_refused(1.0, "DUT at 1.0 V");
    test_dut_refused(5.8, "DUT at 5.8 V");
    test_dut_to_pod();
    printf("test_vref_switch: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
