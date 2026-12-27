/* test_idle_sleep.c: when the core may sleep, and the share of time it did (src/idle_sleep.c). */
#include "idle_sleep.h"
#include <stdio.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static uint64_t s_us;
static unsigned s_sleeps, s_wake_us;
static int s_irq = 1;
uint64_t time_us_64(void) { return s_us; }
uint32_t time_us_32(void) { return (uint32_t)s_us; }
void fake_irq(int on) { s_irq = on; }
void fake_wfi(void) { CHECK(!s_irq); s_sleeps++; s_us += s_wake_us; }
void vApplicationIdleHook(void);

static bool sleeps(void) { const unsigned n = s_sleeps; vApplicationIdleHook(); CHECK(s_irq); return s_sleeps != n; }

static void test_hold(void) {
    CHECK(!sleeps());                                   /* from the start */
    idle_sleep_update(false, 5000);
    CHECK(!sleeps());                                   /* the hold runs from the first pass */
    idle_sleep_update(false, 5000 + IDLE_SLEEP_HOLD_MS - 1);
    CHECK(!sleeps());
    idle_sleep_update(false, 5000 + IDLE_SLEEP_HOLD_MS);
    CHECK(sleeps());
    idle_sleep_block();                                 /* a command: at once, and the hold again after it */
    CHECK(!sleeps());
    idle_sleep_update(false, 9000);
    idle_sleep_update(false, 9000 + IDLE_SLEEP_HOLD_MS - 1);
    CHECK(!sleeps());
    idle_sleep_update(false, 9000 + IDLE_SLEEP_HOLD_MS);
    CHECK(sleeps());
}

static void test_busy(void) {
    for (uint32_t t = 20000; t < 30000; t += 100) { idle_sleep_update(true, t); CHECK(!sleeps()); }   /* a long capture */
    idle_sleep_update(false, 30000);                    /* the hold is from its end */
    CHECK(!sleeps());
    idle_sleep_update(false, 30000 + IDLE_SLEEP_HOLD_MS);
    CHECK(sleeps());
}

static void test_wrap(void) {                           /* the ms clock wraps after 49.7 days */
    idle_sleep_update(true, UINT32_MAX - 200u);
    idle_sleep_update(false, UINT32_MAX - 100u);
    idle_sleep_update(false, 500u);
    CHECK(!sleeps());
    idle_sleep_update(false, 1000u);
    CHECK(sleeps());
}

static void test_percent(void) {
    s_us = 0x1FFFFFF00ull;                              /* the 32-bit microseconds wrap inside a sleep */
    (void)idle_sleep_percent();
    s_wake_us = 900;
    for (int i = 0; i < 100; i++) { CHECK(sleeps()); s_us += 100; }
    CHECK(idle_sleep_percent() == 90);
    s_us += 1000;
    CHECK(idle_sleep_percent() == 0);
    CHECK(idle_sleep_percent() == 0);                   /* no time passed */
    s_us += 0x100000000ull;
    CHECK(idle_sleep_percent() == 0);
}

static void test_force(void) {
    idle_sleep_force(-1); CHECK(!sleeps());
    idle_sleep_block();
    idle_sleep_force(1);  CHECK(sleeps());
    idle_sleep_force(0);  CHECK(!sleeps());
}

int main(void) {
    test_hold(); test_busy(); test_wrap(); test_percent(); test_force();
    printf(fails ? "test_idle_sleep: %d FAILURES\n" : "test_idle_sleep: all passed\n", fails);
    return fails != 0;
}
