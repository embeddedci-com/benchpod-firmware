/* heat_off_hw.c — reads the die temperature and switches everything off (heat_off.h). Hw worker. */
#include "heat_off.h"

#include "board_caps.h"
#include "boot_guard.h"
#include "bp_errors.h"
#include "bp_log.h"
#include "command_handler.h"
#include "die_health.h"
#include "dut_supply.h"
#include "dac_quad.h"
#include "ice40_flash.h"
#include "module_link.h"
#include "seq_cmd.h"
#include "signal_engine.h"
#include "target_power.h"
#include "stm32h5xx_hal.h"   /* HAL_GetTick */
#if defined(BENCHPOD_EMI_TEST)
#include "emi_test.h"
#endif

#define HOLD_MS    100u     /* look whether the supplies are really off this often */
#define MODULE_MS  10000u   /* a module that could not be switched off: try again */

/* Random after power-on: only this value means "was shut down when the pod restarted". */
#define HEAT_MAGIC 0x48454154u
static uint32_t s_keep __attribute__((section(".noinit")));

static heat_off_t s_heat;
static uint32_t   s_reads;
static bool       s_outputs_off;   /* this shutdown's outputs are stopped */
static uint32_t   s_hold_ms, s_module_ms;
static bool       s_module_tried;

bool heat_off_active(void) { return s_heat.off; }
const heat_off_t *heat_off_get(void) { return &s_heat; }

/* The supplies refuse to go on while this is set, on every path (commands, delayed, sequences). */
static void hold(bool on)
{
    s_keep = on ? HEAT_MAGIC : 0u;
    target_power_hold_off(on);
    dut_supply_hold_off(on);
}

void heat_off_boot(bool power_lost)
{
    s_heat = (heat_off_t){ .off = !power_lost && s_keep == HEAT_MAGIC };
    s_outputs_off = s_module_tried = false;
    hold(s_heat.off);
}

static void supplies_off(void)
{
    /* Off now, and a delayed switch-on is dropped. A write that fails is tried again in
       heat_off_service. */
    for (int e = 1; e <= 2; e++) (void)target_power_schedule(e, false, 0);
    (void)dut_supply_set(DUT_SUPPLY_3V3, false);
    (void)dut_supply_set(DUT_SUPPLY_1V8, false);
}

bool heat_off_poll(void)
{
    die_health_poll(HAL_GetTick());
    const uint32_t reads = die_health_temp_reads();
    if (reads == s_reads) return false;
    s_reads = reads;
    const int t = die_health_temp_c();
    if (!heat_off_step(&s_heat, t)) return true;
    hold(s_heat.off);
    if (!s_heat.off) {
        LOG_W("[power] die temperature %d C\n", t);
        return true;
    }
    LOG_E("BP%04u temp=%d resume=%d\n", (unsigned)BP_E_POD_TOO_HOT, t, HEAT_ON_C);
    supplies_off();
    seq_cmd_abort_live();
    s_outputs_off = s_module_tried = false;
    s_hold_ms = HAL_GetTick() - HOLD_MS;
    return true;
}

void heat_off_service(bool fpga_free)
{
    const uint32_t now = HAL_GetTick();
    if (!s_heat.off || now - s_hold_ms < HOLD_MS) return;
    s_hold_ms = now;
    /* A sequence's prepared write carries both supplies' enables, and a write can fail: look at the
       expander itself. */
    for (int e = 1; e <= 2; e++)
        if (target_power_en_driven(e) != 0) (void)target_power_enable(e, false);
    if (!boot_hw_ready()) return;    /* safe mode: nothing else is on */
    if (seq_cmd_running()) return;   /* stopping: its safe_state and finally steps first */
    if (!s_outputs_off) {
        s_outputs_off = true;
#if defined(BENCHPOD_EMI_TEST)
        emi_test_stop();             /* and its recovery with it: no restart or power cycle for heat */
#endif
        command_handler_outputs_off();
    }
    if (!fpga_free) return;
    if (fpga_la_step_busy()) {       /* up to hours; only a reload ends a step train */
        (void)ice40_reload();
        if (signal_engine_refresh_version()) signal_engine_restore_wanted_image();
        dac_quad_boot();
    }
    if (board_caps()->analog.module && !module_is_off() && (!s_module_tried || now - s_module_ms >= MODULE_MS)) {
        s_module_tried = true;
        s_module_ms = now;
        (void)module_power_set(false);
    }
}
