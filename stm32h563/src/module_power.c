/* module_power.c: see module_power.h.  Pure: everything it does goes through the ops. */
#include "module_power.h"

static bool is_off(const module_power_t *m, const module_power_ops_t *ops)
{
    return m->blocked && !ops->rail_is_on();
}

static void set_low_again(module_power_t *m, const module_power_ops_t *ops)
{
    const bool was = m->lines_ok;
    m->lines_ok = ops->lines_low(true) == 0;
    if (m->lines_ok != was) ops->lines_lost(!m->lines_ok);
}

module_power_rc_t module_power_seq_off(module_power_t *m, const module_power_ops_t *ops)
{
    if (is_off(m, ops)) return MODULE_POWER_OK;
    const module_power_rc_t can = ops->lines_supported();
    if (can != MODULE_POWER_OK) return can;

    const bool already_blocked = m->blocked;
    if (!already_blocked) ops->analog_off();
    m->blocked = true;                  /* nothing uses the module from here on */
    if (ops->lines_low(true) != 0) {
        /* Stay parked after a failed power-up, even if power-off also fails. */
        if (already_blocked) return MODULE_POWER_ERR_NOT_LOW;
        (void)ops->lines_low(false);
        m->blocked = false;
        ops->analog_parked();
        return MODULE_POWER_ERR_NOT_LOW;
    }
    ops->i2c_low(true);
    ops->rail(false);
    m->off_us = ops->now_us();
    m->lines_ok = true;
    return MODULE_POWER_OK;
}

module_power_rc_t module_power_seq_on(module_power_t *m, const module_power_ops_t *ops)
{
    if (!m->blocked && ops->rail_is_on()) return MODULE_POWER_OK;
    /* Let the module rails discharge while the lines are still parked. A retry
       with power already on must not start another discharge interval. */
    if (is_off(m, ops)) {
        const uint32_t min_off_us = 100000u;
        const uint64_t elapsed = ops->now_us() - m->off_us;
        if (elapsed < min_off_us)
            ops->sleep_min_ms((min_off_us - (uint32_t)elapsed + 999u) / 1000u);
    }
    ops->rail(true);
    ops->settle();
    ops->i2c_low(false);
    if (!ops->interface_ready()) return MODULE_POWER_ERR_NOT_UP;
    m->lines_ok = false;
    if (ops->lines_low(false) != 0) return MODULE_POWER_ERR_NOT_UP;
    m->blocked = false;
    const module_power_rc_t rc = ops->analog_on();
    if (rc == MODULE_POWER_OK) ops->adc_ready();
    return rc;
}

void module_power_reloaded(module_power_t *m, const module_power_ops_t *ops)
{
    if (is_off(m, ops)) set_low_again(m, ops);
}

void module_power_poll(module_power_t *m, const module_power_ops_t *ops, uint32_t now_ms, bool fpga_free)
{
    if (!is_off(m, ops) || !fpga_free || (int32_t)(now_ms - m->next_ms) < 0) return;
    m->next_ms = now_ms + MODULE_POWER_POLL_MS;
    set_low_again(m, ops);
}
