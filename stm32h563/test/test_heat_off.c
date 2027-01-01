/* test_heat_off.c — the heat shutdown (heat_off.c, heat_off_hw.c) on the real target_power.c: when it
   trips and ends, that supplies go off and stay off on every path, that nothing comes back by itself,
   and what a reset keeps. */
#include <stdio.h>
#include <string.h>

#define section(name) unused   /* Mach-O has no .noinit */
#include "../src/heat_off_hw.c"
#undef section

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

GPIO_TypeDef shim_gpioe;
static uint32_t s_ms;
uint32_t HAL_GetTick(void) { return s_ms; }
uint64_t time_us_64(void) { return (uint64_t)s_ms * 1000u; }
void fpga_set_led(uint8_t m) { (void)m; }

static uint8_t regs[4];
static bool    s_fail_write;
int i2c_bus_write(uint8_t a, const uint8_t *b, size_t n) { (void)a; if (s_fail_write) return -1; if (n == 2) regs[b[0] & 3u] = b[1]; return 0; }
int i2c_bus_write_read(uint8_t a, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{ (void)a; (void)wn; (void)rn; r[0] = (w[0] & 3u) ? regs[w[0] & 3u] : 0xFF; return 0; }

/* the sensor: a reading every 2 s */
static int s_temp; static uint32_t s_n, s_last;
void die_health_poll(uint32_t now) { if (now - s_last >= 2000u) { s_last = now; s_n++; } }
int die_health_temp_c(void) { return s_temp; }
uint32_t die_health_temp_reads(void) { return s_n; }

static bool s_dut[2], s_dut_hold;
int dut_supply_set(dut_supply_t r, bool on) { if (on && s_dut_hold) return DUT_SUPPLY_BLOCKED; s_dut[r] = on; return 0; }
void dut_supply_hold_off(bool h) { s_dut_hold = h; }

static board_caps_t s_caps;
const board_caps_t *board_caps(void) { return &s_caps; }
static bool s_hw_ready, s_seq, s_step, s_mod_off;
static int  s_seq_aborts, s_outputs, s_reloads, s_mod_tries;
static module_power_rc_t s_mod_rc;
bool boot_hw_ready(void) { return s_hw_ready; }
bool seq_cmd_running(void) { return s_seq; }
void seq_cmd_abort_live(void) { s_seq_aborts++; }
void command_handler_outputs_off(void) { s_outputs++; }
bool fpga_la_step_busy(void) { return s_step; }
int  ice40_reload(void) { s_reloads++; s_step = false; return 0; }
bool signal_engine_refresh_version(void) { return true; }
void signal_engine_restore_wanted_image(void) { }
void dac_quad_boot(void) { }
bool module_is_off(void) { return s_mod_off; }
module_power_rc_t module_power_set(bool on) { s_mod_tries++; if (s_mod_rc == MODULE_POWER_OK) s_mod_off = !on; return s_mod_rc; }

static bool on(int e) { return regs[1] & (e == 1 ? 0x80u : 0x01u); }
static void run_free(uint32_t ms, bool free_) { while (ms--) { s_ms++; target_power_poll(); (void)heat_off_poll(); heat_off_service(free_); } }
static void run(uint32_t ms) { run_free(ms, true); }
static void boot(bool power_lost)
{
    target_power_init();
    heat_off_boot(power_lost);
    s_dut[0] = s_dut[1] = s_seq = s_step = s_mod_off = s_fail_write = false;
    s_mod_rc = MODULE_POWER_OK;
    s_seq_aborts = s_outputs = s_reloads = s_mod_tries = 0;
    s_hw_ready = true;
}
static void start(void)
{
    s_keep = 0x5A5A5A5Au; s_temp = 40; s_caps.analog.module = false;
    boot(true);
    CHECK(target_power_enable(1, true) == 0 && target_power_enable(2, true) == 0 && dut_supply_set(DUT_SUPPLY_3V3, true) == 0);
    run(2000);
    CHECK(on(1) && on(2) && s_dut[0] && !heat_off_active());
}

static void test_decide(void)
{
    heat_off_t s = { 0 };
    CHECK(!heat_off_step(&s, 94) && !heat_off_step(&s, 94) && !heat_off_step(&s, 95));
    CHECK(!heat_off_step(&s, 94) && !heat_off_step(&s, 95) && !s.off);     /* in a row */
    CHECK(heat_off_step(&s, 120) && s.off && s.trips == 1);
    CHECK(!heat_off_step(&s, 80) && !heat_off_step(&s, 71) && !heat_off_step(&s, 71));
    CHECK(!heat_off_step(&s, 70) && !heat_off_step(&s, 71) && !heat_off_step(&s, 70) && s.off);
    CHECK(heat_off_step(&s, 69) && !s.off && s.trips == 1);
    CHECK(!heat_off_step(&s, 95) && heat_off_step(&s, 95) && s.trips == 2); /* the second time too */
}

static void test_one_reading(void)
{
    start();
    s_temp = 100; run(2000);
    s_temp = 40;  run(10000);
    CHECK(!heat_off_active() && on(1) && on(2) && s_outputs == 0);
}

static void test_off_and_back(void)
{
    start();
    s_temp = 95; run(4001);
    CHECK(heat_off_active() && !on(1) && !on(2) && !s_dut[0]);
    CHECK(s_seq_aborts == 1 && s_outputs == 1);
    /* every way on */
    CHECK(target_power_enable(1, true) == TARGET_POWER_BLOCKED && target_power_schedule(2, true, 0) == TARGET_POWER_BLOCKED);
    CHECK(target_power_schedule(2, true, 50) == TARGET_POWER_BLOCKED && dut_supply_set(DUT_SUPPLY_1V8, true) == DUT_SUPPLY_BLOCKED);
    CHECK(target_power_schedule(1, false, 0) == 0);   /* off is never refused */
    run(60000);
    CHECK(s_outputs == 1 && !on(1) && !on(2));
    s_temp = 71; run(20000);
    CHECK(heat_off_active());
    s_temp = 70; run(4001);
    CHECK(!heat_off_active());
    run(60000);
    CHECK(!on(1) && !on(2) && !s_dut[0] && !s_dut[1]);   /* nothing by itself */
    CHECK(target_power_enable(1, true) == 0 && on(1) && dut_supply_set(DUT_SUPPLY_3V3, true) == 0);
    s_temp = 95; run(4001);
    CHECK(!on(1) && s_outputs == 2 && heat_off_get()->trips == 2);
}

static void test_pending_on(void)
{
    start();
    CHECK(target_power_enable(2, false) == 0 && target_power_schedule(2, true, 4500) == 0);
    s_temp = 95; run(4001);
    CHECK(heat_off_active());
    s_temp = 40; run(10000);
    CHECK(!heat_off_active() && !on(2));   /* the delayed switch-on is gone, not postponed */
}

static void test_failed_write(void)
{
    start();
    s_temp = 95; run(1999);
    s_fail_write = true; run(3000);
    CHECK(heat_off_active() && on(1));
    s_fail_write = false; run(200);
    CHECK(!on(1) && !on(2));
    regs[1] |= 0x81u;             /* a sequence's prepared write put them back on */
    run(200);
    CHECK(!on(1) && !on(2));
}

static void test_sequence_first(void)
{
    start();
    s_seq = true; s_temp = 95; run(5000);
    CHECK(!on(1) && s_seq_aborts == 1 && s_outputs == 0);   /* supplies at once, the pins after its finally */
    s_seq = false; run(200);
    CHECK(s_outputs == 1);
}

static void test_module_and_steps(void)
{
    start();
    s_caps.analog.module = true; s_step = true; s_temp = 95;
    run_free(5000, false);
    CHECK(heat_off_active() && s_outputs == 1 && !s_mod_off && s_reloads == 0);   /* a capture still runs */
    run(200);
    CHECK(s_reloads == 1 && s_mod_off && s_mod_tries == 1);
    s_temp = 40; run(10000);
    CHECK(!heat_off_active() && s_mod_off);                 /* module_power on is the user's */
    s_mod_off = false; s_mod_rc = MODULE_POWER_ERR_FPGA; s_mod_tries = 0;
    s_temp = 95; run(4001 + 25000);
    CHECK(s_mod_tries >= 2 && s_mod_tries <= 4);            /* again, not all the time */
}

static void test_reset(void)
{
    start();
    s_temp = 95; run(4001);
    boot(false);
    CHECK(heat_off_active() && target_power_enable(1, true) == TARGET_POWER_BLOCKED && s_dut_hold);
    run(200);
    CHECK(s_outputs == 1);
    s_temp = 60; run(4001);
    CHECK(!heat_off_active() && !on(1));
    boot(false);
    CHECK(!heat_off_active() && target_power_enable(1, true) == 0);
    s_temp = 95; run(4001);
    boot(true);                   /* the power was off: two readings bring it back */
    CHECK(!heat_off_active());
    s_hw_ready = false;           /* safe mode: the supplies, and nothing of the FPGA */
    CHECK(target_power_enable(1, true) == 0);
    run(4001);
    CHECK(heat_off_active() && !on(1) && s_outputs == 0 && s_reloads == 0);
}

int main(void)
{
    test_decide();
    test_one_reading();
    test_off_and_back();
    test_pending_on();
    test_failed_write();
    test_sequence_first();
    test_module_and_steps();
    test_reset();
    printf("test_heat_off: %d checks, %s\n", checks, failures ? "FAILED" : "all passed");
    return failures != 0;
}
