/*
 * dac_limits_hw.c — the hardware half of dac_limits.h: hold the DAC at the park level.
 * Kept out of dac_limits.c so the checks and the store stay host-testable.
 */
#include "dac_limits.h"
#include "i2c_bus.h"         /* analog_path_set, analog_path_from_name */
#include "signal_engine.h"   /* dac_set_constant16 */
#include "dac_quad.h"
#include "module_link.h"     /* module_is_off */
#include "bp_log.h"

#include <stdio.h>

int dac_limits_park_now(void) {
    const dac_limits_t *l = dac_limits_get();
    if (!l->enabled) return 1;
    if (module_is_off()) return 0;   /* no output to park; a park follows when it comes back on */
    analog_path_t p;
    if (analog_path_from_name(dac_limits_path_name(l->path), &p) != 0) return -1;
    uint16_t code = dac_limits_park_code16();
    /* Level first, then route: the path then connects straight onto the safe level instead of
       whatever the DAC held (0 at boot, i.e. full output on an inverted stage).  Analog v3r2 has
       no mux to connect: the route points the DAC at the path's channel, which is then set (the
       boot park, dac_quad_boot, already put it at this level). */
    if (dac_quad_present()) {
        if (analog_path_set(p) != 0) { LOG_E("[dac-limits] park: route failed\n"); return -1; }
        if (dac_set_constant16(code, 240) != 0) { LOG_E("[dac-limits] park: DAC set failed\n"); return -1; }
    } else {
        if (dac_set_constant16(code, 240) != 0) { LOG_E("[dac-limits] park: DAC set failed\n"); return -1; }
        if (analog_path_set(p) != 0) { LOG_E("[dac-limits] park: route failed\n"); return -1; }
    }
    log_printf("[dac-limits] parked %s at code %u (%ld mV)\n", dac_limits_path_name(l->path), code,
           (long)(l->inverted ? l->max_mv : l->min_mv));
    return 0;
}
