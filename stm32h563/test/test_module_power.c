/* test_module_power.c: the analog module's power sequence (module_power.c): the order of every
 * step, what each refusal leaves behind, FPGA reloads while off, and the once-a-second readback.
 *
 * A model of the pod stands behind the operations and checks the rule after every one of them:
 * with the module's 5 V off, the FPGA's lines (when it can hold them) and the I2C lines are low.
 * Only a reload breaks that, and only until module_power_reloaded. */
#include "module_power.h"

#include <stdio.h>
#include <string.h>

static int checks, fails;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                                                   printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- the pod ---- */
enum { GW_OLD = 68, GW_NEW = 69 };
static module_power_t m;
static char  g_log[512];
static bool  rail_on, fpga_low, i2c_held, fpga_alive;
static int   gw, low_fails, up_fails;      /* the next N confirmations that fail */
static bool  u58_ok, fpga_keeps_failed_write;
static int   bad, lost_calls;
static bool  lost_last, rule_on, retry;   /* retry: switching on again after ERR_NOT_UP */

static void step(const char *s)
{
    if (g_log[0]) strncat(g_log, " ", sizeof(g_log) - strlen(g_log) - 1);
    strncat(g_log, s, sizeof(g_log) - strlen(g_log) - 1);
    if (rule_on && !rail_on && !(fpga_low && i2c_held && m.blocked)) bad++;
}
static bool op_rail_is_on(void) { return rail_on; }
static void op_rail(bool on) { rail_on = on; step(on ? "rail+" : "rail-"); }
static module_power_rc_t op_supported(void)
{
    if (!fpga_alive) return MODULE_POWER_ERR_FPGA;
    return gw >= GW_NEW ? MODULE_POWER_OK : MODULE_POWER_ERR_GATEWARE;
}
static int op_lines(bool low)
{
    int *f = low ? &low_fails : &up_fails;
    int rc = 0;
    if (!fpga_alive) rc = -1;
    else if (gw < GW_NEW) rc = low ? -2 : 0;
    else if (*f > 0) { (*f)--; rc = -1; if (fpga_keeps_failed_write) fpga_low = low; }
    else fpga_low = low;
    step(low ? (rc ? "low?" : "low") : (rc ? "up?" : "up"));
    return rc;
}
static void op_i2c(bool low) { i2c_held = low; step(low ? "i2c-" : "i2c+"); }
static void op_analog_off(void)
{
    CHECK(rail_on && !fpga_low && !i2c_held && !m.blocked, "the analog part goes off while its I2C and lines work");
    step("ana-");
}
static void op_parked(void)
{
    CHECK(rail_on && !fpga_low && !i2c_held && !m.blocked, "parked on a working module");
    step("park");
}
static module_power_rc_t op_analog_on(void)
{
    CHECK(rail_on && !fpga_low && !i2c_held && !m.blocked, "set up on a working module");
    step("ana+");
    return u58_ok ? MODULE_POWER_OK : MODULE_POWER_ERR_U58;
}
static void op_settle(void)
{
    CHECK(rail_on && m.blocked, "nothing uses the module while its rails settle");
    if (!retry) CHECK(fpga_low && i2c_held, "the rails settle with every line still low");
    step("settle");
}
static void op_ready(void)
{
    CHECK(rail_on && !fpga_low && !i2c_held && !m.blocked, "the ADC calibrates on a working module");
    step("ready");
}
static void op_lost(bool lost) { lost_calls++; lost_last = lost; }

static uint64_t now_us;
static uint32_t waited_ms;
static uint64_t op_now(void) { return now_us; }
static void op_sleep(uint32_t ms)
{
    CHECK(!rail_on && m.blocked && i2c_held, "wait with module off and bus parked");
    now_us += (uint64_t)ms * 1000;
    waited_ms += ms;
}

static bool interface_ok;
static bool op_interface_ready(void)
{
    CHECK(rail_on && !i2c_held && m.blocked, "check PG before unblocking");
    return interface_ok;
}

static const module_power_ops_t ops = {
    op_rail_is_on, op_rail, op_supported, op_lines, op_i2c, op_analog_off, op_parked, op_analog_on,
    op_settle, op_ready, op_lost, op_now, op_sleep, op_interface_ready,
};

static void fresh(void)
{
    memset(&m, 0, sizeof(m));
    interface_ok = true;
    rail_on = fpga_alive = u58_ok = rule_on = true;
    fpga_low = i2c_held = fpga_keeps_failed_write = retry = false;
    gw = GW_NEW;
    low_fails = up_fails = bad = lost_calls = 0;
    g_log[0] = 0;
}
static bool log_is(const char *want)
{
    bool ok = strcmp(g_log, want) == 0;
    if (!ok) printf("  steps: \"%s\"\n  want:  \"%s\"\n", g_log, want);
    g_log[0] = 0;
    return ok;
}
/* The iCE40 was configured again: its lines are active until something sets them low. */
static void reload(int version)
{
    gw = version;
    fpga_low = false;
    rule_on = false;
    module_power_reloaded(&m, &ops);
    rule_on = version >= GW_NEW && fpga_alive;
}

/* ---- tests ---- */

static void test_order(void)
{
    fresh();
    for (int i = 0; i < 3; i++) {   /* off and on again, more than once */
        CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_OK, "off %d", i);
        CHECK(log_is("ana- low i2c- rail-"), "the off order %d", i);
        CHECK(m.blocked && m.lines_ok && !rail_on, "off and blocked %d", i);
        CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_OK && log_is(""), "off again: nothing %d", i);
        CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_OK, "on %d", i);
        CHECK(log_is("rail+ settle i2c+ up ana+ ready"), "the on order %d", i);
        CHECK(!m.blocked && rail_on, "on and free %d", i);
        CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_OK && log_is(""), "on again: nothing %d", i);
    }
    CHECK(bad == 0, "%d step(s) with the module off and a line not low", bad);
}

/* A refused off changes nothing, or puts everything back. */
static void test_refusals(void)
{
    fresh();
    gw = GW_OLD;
    CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_ERR_GATEWARE, "old gateware");
    CHECK(log_is("") && rail_on && !m.blocked, "nothing was touched");

    fresh();
    fpga_alive = false;
    CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_ERR_FPGA, "a hung FPGA");
    CHECK(log_is("") && rail_on && !m.blocked, "nothing was touched");

    for (int keeps = 0; keeps < 2; keeps++) {   /* the write got there, or not */
        fresh();
        low_fails = 1;
        fpga_keeps_failed_write = keeps != 0;
        CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_ERR_NOT_LOW, "not confirmed");
        CHECK(log_is("ana- low? up park"), "put back");
        CHECK(rail_on && !m.blocked && !fpga_low && !i2c_held, "on, as before");
        CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_OK && log_is("ana- low i2c- rail-"), "the next try works");
        CHECK(bad == 0, "%d bad step(s)", bad);
    }
}

static void test_on_problems(void)
{
    fresh();
    (void)module_power_seq_off(&m, &ops);
    g_log[0] = 0;
    up_fails = 1;
    CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_ERR_NOT_UP, "the lines did not come back");
    CHECK(log_is("rail+ settle i2c+ up?"), "no setup");
    CHECK(rail_on && m.blocked, "powered, still blocked");
    module_power_poll(&m, &ops, 5000, true);
    module_power_reloaded(&m, &ops);
    CHECK(log_is(""), "with the power on, nothing sets the lines low");
    retry = true;
    CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_OK && log_is("rail+ settle i2c+ up ana+ ready"), "the retry");
    CHECK(!m.blocked, "free again");

    /* off again while it is still blocked: the same checks and order as any other off */
    fresh();
    (void)module_power_seq_off(&m, &ops);
    up_fails = 1;
    CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_ERR_NOT_UP, "not up");
    fpga_low = false;                /* it did go active, only the readback failed */
    m.blocked = false; g_log[0] = 0;
    CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_OK && log_is("ana- low i2c- rail-"), "off");

    fresh();
    (void)module_power_seq_off(&m, &ops);
    u58_ok = false;
    g_log[0] = 0;
    interface_ok = false;
    CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_ERR_NOT_UP && m.blocked && fpga_low,
          "bad PG keeps pins parked");
    CHECK(log_is("rail+ settle i2c+"), "no FPGA release or analog init");
    low_fails = 1;
    CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_ERR_NOT_LOW &&
          m.blocked && rail_on && log_is("low?"), "failed off cannot undo a PG block");
    retry = true;  /* I2C is already released on retry */
    interface_ok = true;
    CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_ERR_U58 && !m.blocked, "no U58: on, reported");
    CHECK(log_is("rail+ settle i2c+ up ana+"), "the same order");

    /* on with a gateware that cannot hold them low: its lines are active anyway */
    fresh();
    (void)module_power_seq_off(&m, &ops);
    reload(GW_OLD);
    retry = true;                    /* its lines are active already: no strict settle check */
    g_log[0] = 0;
    CHECK(!m.lines_ok && m.blocked, "off, reported, still blocked");
    CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_OK, "on with older gateware");
    CHECK(log_is("rail+ settle i2c+ up ana+ ready") && !m.blocked, "the same order, free");
}

static void test_reload(void)
{
    fresh();
    reload(GW_NEW);
    CHECK(log_is("") && !fpga_low, "a reload with the module on: nothing");

    (void)module_power_seq_off(&m, &ops);
    g_log[0] = 0;
    for (int i = 0; i < 3; i++) {
        reload(GW_NEW);
        CHECK(log_is("low") && fpga_low && m.lines_ok, "reload %d: low again at once", i);
    }
    CHECK(lost_calls == 0, "nothing to report");

    /* loaded, but the first write is not confirmed: reported once, the poll sets it */
    low_fails = 2;
    reload(GW_NEW);
    rule_on = false;
    CHECK(!m.lines_ok && lost_calls == 1 && lost_last, "reported");
    module_power_poll(&m, &ops, 1000, true);
    CHECK(!m.lines_ok && lost_calls == 1, "still not: not reported again");
    module_power_poll(&m, &ops, 2000, true);
    CHECK(m.lines_ok && fpga_low && lost_calls == 2 && !lost_last, "low again, reported");

    /* an older image, then a failed load, then a good one */
    reload(GW_OLD);
    CHECK(!m.lines_ok && lost_last, "older gateware: reported");
    fpga_alive = false;
    reload(GW_NEW);
    CHECK(!m.lines_ok && lost_calls == 3, "a failed load: still reported, once");
    fpga_alive = true;
    reload(GW_NEW);
    CHECK(m.lines_ok && fpga_low && lost_calls == 4 && !lost_last, "a good load");
    CHECK(bad == 0, "%d bad step(s)", bad);
}

static void test_poll(void)
{
    fresh();
    module_power_poll(&m, &ops, 0, true);
    CHECK(log_is(""), "on: no poll");
    (void)module_power_seq_off(&m, &ops);
    g_log[0] = 0;
    module_power_poll(&m, &ops, 100, false);
    CHECK(log_is(""), "not while something uses the FPGA");
    module_power_poll(&m, &ops, 100, true);
    CHECK(log_is("low"), "the first poll");
    module_power_poll(&m, &ops, 100 + MODULE_POWER_POLL_MS - 1, true);
    CHECK(log_is(""), "not before a second");
    /* the FPGA restarted by itself: the next poll puts the lines low */
    fpga_low = false;
    rule_on = false;
    module_power_poll(&m, &ops, 100 + MODULE_POWER_POLL_MS, true);
    CHECK(log_is("low") && fpga_low, "caught by the poll");
    /* the tick wraps */
    m.next_ms = 5u;
    module_power_poll(&m, &ops, 0xFFFFFF00u, true);
    CHECK(log_is(""), "not before the wrap");
    module_power_poll(&m, &ops, 10u, true);
    CHECK(log_is("low"), "after it");
}

static void test_min_off(void)
{
    const uint32_t elapsed[] = {0, 42500, 99999, 100000, 500000};
    const uint32_t expected[] = {100, 58, 1, 0, 0};
    fresh();
    now_us = UINT32_MAX - 500;
    for (size_t i = 0; i < sizeof(elapsed) / sizeof(elapsed[0]); i++) {
        waited_ms = 0;
        CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_OK, "off");
        CHECK(waited_ms == 0, "off does not wait");
        now_us += elapsed[i];
        CHECK(module_power_seq_off(&m, &ops) == MODULE_POWER_OK, "repeat off");
        CHECK(module_power_seq_on(&m, &ops) == MODULE_POWER_OK, "on");
        CHECK(waited_ms == expected[i], "only round up the remaining off interval");
        g_log[0] = 0;
    }
}

int main(void)
{
    test_min_off();
    test_order();
    test_refusals();
    test_on_problems();
    test_reload();
    test_poll();
    printf("test_module_power: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
