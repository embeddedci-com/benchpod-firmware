/* test_ext_heat.c — the 5v + external heat limit of the first v3 boards (ext_heat.c, ext_heat_hw.c)
   on the real target_power.c: the limit's arithmetic, peaks and repeated peaks, the switch-off, every
   way back on while it cools, and that other boards are never touched. */
#include "ext_heat.h"
#include "board_caps.h"
#include "board_rev.h"
#include "i2c_bus.h"
#include "ina238.h"
#include "target_power.h"
#include "stm32h5xx_hal.h"

#include <stdio.h>
#include <string.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

GPIO_TypeDef shim_gpioe;
static uint32_t s_ms;
uint32_t HAL_GetTick(void) { return s_ms; }
uint64_t time_us_64(void) { return (uint64_t)s_ms * 1000u; }
void fpga_set_led(uint8_t m) { (void)m; }

static bool s_pod;
bool ina_pod_present(void) { return s_pod; }

static uint8_t regs[4];
static bool    s_fail_write, s_fail_read;
int i2c_bus_write(uint8_t a, const uint8_t *b, size_t n) { (void)a; if (s_fail_write) return -1; if (n == 2) regs[b[0] & 3u] = b[1]; return 0; }
int i2c_bus_write_read(uint8_t a, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{ (void)a; (void)wn; (void)rn; if (s_fail_read) return -1; r[0] = (w[0] & 3u) ? regs[w[0] & 3u] : 0xFF; return 0; }

static int s_i5, s_ix, s_reads, s_ina_rc;
int ina238_read_shunt_ua(uint8_t addr, int32_t *ua)
{
    s_reads++;
    *ua = 1000 * (addr == I2C_ADDR_INA238_INTERNAL ? s_i5 : s_ix);
    return s_ina_rc;
}

static int s_events;
static void on_event(int efuse, bool en, bool flt) { (void)en; (void)flt; if (efuse == 2) s_events++; }

static bool ext_on(void) { return regs[1] & 1u; }
static void run(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) { s_ms++; target_power_poll(); (void)ext_heat_poll(); } }
/* ms until the external supply is off, 0 = it stayed on */
static uint32_t until_off(uint32_t max) { for (uint32_t i = 1; i <= max; i++) { run(1); if (!ext_on()) return i; } return 0; }
static void start(int i5, int ix)
{
    s_fail_write = false; s_ina_rc = 0; s_i5 = i5; s_ix = ix;
    target_power_init(); target_power_set_event_cb(on_event); ext_heat_init();
    CHECK(target_power_enable(1, true) == 0 && target_power_enable(2, true) == 0);
}

static void test_load(void)
{
    CHECK(ext_heat_load(0, 3300) == 0 && ext_heat_load(499, 3300) == 0);   /* external alone: never */
    CHECK(ext_heat_load(2200, 0) == 0 && ext_heat_load(2200, -3000) == ext_heat_load(2200, 3000) &&
          ext_heat_load(-2200, 3000) == ext_heat_load(2200, 3000));   /* either direction heats */
    CHECK(ext_heat_load(500, 3000) == 1000);    /* at the limit, not over it */
    CHECK(ext_heat_load(1500, 2700) <= 1000 && ext_heat_load(2000, 2400) <= 1000);
    CHECK(ext_heat_load(2000, 3000) > 1000 && ext_heat_load(2200, 2400) > 1000);
}

static void test_ratings_stay(void)
{
    static const int ok[][2] = { { 0, 3300 }, { 400, 3300 }, { 2200, 0 }, { 500, 3000 }, { 1500, 2700 }, { 2000, 2400 } };
    for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++) {
        start(ok[i][0], ok[i][1]);
        CHECK(until_off(120000) == 0 && ext_heat_get()->trips == 0 && ext_heat_get()->state == EXT_HEAT_OK);
    }
}

static void test_trip_and_back(void)
{
    start(2000, 3000);
    run(900);
    CHECK(ext_heat_get()->state == EXT_HEAT_OK && ext_on());
    const uint32_t t = 900 + until_off(20000);
    CHECK(t >= 950 && t <= 1400);
    CHECK((regs[1] & 0x80u) && ext_heat_get()->state == EXT_HEAT_OFF && ext_heat_get()->trips == 1);   /* 5v stays on */
    run(20);
    /* every way back on is refused while it cools */
    CHECK(target_power_enable(2, true) == TARGET_POWER_BLOCKED);
    CHECK(target_power_schedule(2, true, 0) == TARGET_POWER_BLOCKED);
    CHECK(target_power_schedule(2, true, 5000) == TARGET_POWER_BLOCKED);
    CHECK(target_power_enable(1, true) == 0 && target_power_enable(2, false) == 0);
    CHECK(ext_heat_retry_s(ext_heat_get()) >= 9 && ext_heat_retry_s(ext_heat_get()) <= 10);
    /* a sequence's prepared write: noticed by its record, or on the expander alone */
    regs[1] |= 1u; target_power_split_done(2, true); run(2);
    CHECK(!ext_on());
    regs[1] |= 1u; run(50);
    CHECK(!ext_on());
    run(8000);
    CHECK(target_power_enable(2, true) == TARGET_POWER_BLOCKED);
    run(2500);
    CHECK(ext_heat_get()->state == EXT_HEAT_OFF && ext_heat_retry_s(ext_heat_get()) == 0);   /* the reason stays */
    CHECK(target_power_enable(2, true) == 0);
    run(200);
    CHECK(ext_heat_get()->state == EXT_HEAT_OK && ext_on());
    CHECK(until_off(20000) > 900 && ext_heat_get()->trips == 2);   /* the second run protects too */
}

static void test_delayed_on(void)
{
    start(2000, 3000);
    CHECK(until_off(20000) > 0);
    target_power_init();                 /* an ON armed before the block fires during it */
    start(2000, 3000);
    run(700);
    CHECK(target_power_schedule(2, true, 3000) == 0);
    CHECK(until_off(20000) > 0);
    run(4000);
    CHECK(!ext_on());
}

static void test_peaks(void)
{
    start(500, 500);
    for (int i = 0; i < 20; i++) { s_ix = 3300; s_i5 = 2200; run(300); s_ix = s_i5 = 600; run(5700); }
    CHECK(ext_heat_get()->trips == 0);                   /* 0.3 s every 6 s: fine */
    start(500, 500);
    int n = 0;
    for (; n < 20 && ext_on(); n++) { s_ix = 3300; s_i5 = 2200; run(850); if (!ext_on()) break; s_ix = s_i5 = 600; run(150); }
    CHECK(n == 1);                                       /* 0.85 s on, 0.15 s off does not get around it */
    start(1000, 1000);
    for (int i = 0; i < 1200; i++) { s_ix = 3300; s_i5 = 2200; run(6); s_ix = s_i5 = 600; run(14); }
    CHECK(ext_heat_get()->trips == 0);                   /* a load switching at the sample rate: its average counts */
    start(1000, 1000);
    run(37);
    uint32_t on_ms = 0;
    for (; on_ms < 60000 && ext_on(); on_ms += 20) { s_ix = s_i5 = 600; run(3); s_ix = 3300; s_i5 = 2200; run(17); }
    CHECK(on_ms >= 950 && on_ms <= 2000);              /* and short lows do not hide it */
}

/* An inrush, and single wild reads, do nothing. */
static void test_short_spikes(void)
{
    start(2200, 3300);
    run(600); s_i5 = s_ix = 800; run(20000);
    CHECK(ext_heat_get()->trips == 0 && ext_on());
    for (int i = 0; i < 200; i++) { s_ix = 5400; run(20); s_ix = 800; run(480); }
    CHECK(ext_heat_get()->trips == 0 && ext_on());
}

static void test_faults(void)
{
    start(2000, 3000);
    run(500); s_ina_rc = -1; run(300); s_ina_rc = 0;     /* unreadable for 0.3 s: still counted */
    const uint32_t t = 800 + until_off(20000);
    CHECK(t >= 950 && t <= 1400);
    start(2000, 3000);
    run(500); s_ina_rc = -1;                             /* unreadable from here on, over the limit: goes off */
    const uint32_t u = 500 + until_off(20000);
    CHECK(u >= 950 && u <= 1400);
    start(2000, 3000);
    run(700); s_i5 = s_ix = 600; run(300);               /* under the limit, then unreadable: no cooling */
    const uint32_t used = ext_heat_get()->used;
    s_ina_rc = -1; run(5000); s_ina_rc = 0; run(60);
    CHECK(ext_on() && ext_heat_get()->used + 100u >= used);
    start(2000, 3000);
    run(800); s_fail_write = true; run(1000);            /* the switch-off fails: again until it works */
    CHECK(ext_on() && ext_heat_get()->blocked);
    run(15000);                                          /* still on: that is not cooling */
    CHECK(ext_on() && ext_heat_get()->blocked && ext_heat_retry_s(ext_heat_get()) == 10);
    s_fail_write = false; run(50);
    CHECK(!ext_on());
    start(2000, 3000);
    CHECK(until_off(20000) > 0);
    s_fail_read = true; run(15000);                      /* off as far as we know, but the expander is silent: no cooling */
    CHECK(ext_heat_get()->blocked && ext_heat_retry_s(ext_heat_get()) == 10);
    s_fail_read = false; run(10500);
    CHECK(!ext_heat_get()->blocked);
    /* The worker is held between the two halves of a pair while the load moves from 5v to external:
       neither moment is over the limit, so nothing may count as over it. */
    start(2200, 0);
    for (int i = 0; i < 100; i++) {
        s_i5 = 2200; s_ix = 0;
        s_reads = 0; while (!s_reads) run(1);
        if (s_reads == 1) { s_ms += 200; s_i5 = 0; s_ix = 3300; (void)ext_heat_poll(); }
        CHECK(!ext_heat_get()->over);
        run(100);
    }
    CHECK(ext_heat_get()->trips == 0 && ext_on());
    s_ms = 0xFFFFFE00u;                                  /* the tick wraps */
    start(2000, 3000);
    const uint32_t w = until_off(20000);
    CHECK(w >= 950 && w <= 1400);
}

static void test_other_boards(void)
{
    static const struct { int rev; bool pod; } b[] = { { BOARD_REV_V3, true }, { BOARD_REV_V2, false },
        { BOARD_REV_V3R2, true }, { BOARD_REV_V4, true }, { BOARD_REV_V4R1, false } };
    for (size_t i = 0; i < sizeof(b) / sizeof(b[0]); i++) {
        board_caps_init(b[i].rev); s_pod = b[i].pod; s_reads = 0;
        start(2200, 3300);
        CHECK(until_off(30000) == 0 && s_reads == 0 && ext_heat_get() == NULL && !target_power_blocked(2));
    }
    board_caps_init(BOARD_REV_V3); s_pod = false;
}

int main(void)
{
    board_caps_init(BOARD_REV_V3);
    test_load();
    test_ratings_stay();
    test_trip_and_back();
    test_delayed_on();
    test_peaks();
    test_short_spikes();
    s_events = 0;
    start(2000, 3000);
    (void)until_off(20000); run(20);
    CHECK(s_events >= 2 && s_events <= 4);   /* on, off: no flood */
    test_faults();
    test_other_boards();
    printf("test_ext_heat: %d checks, %s\n", checks, failures ? "FAILED" : "all passed");
    return failures ? 1 : 0;
}
