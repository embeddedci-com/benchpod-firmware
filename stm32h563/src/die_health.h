#ifndef DIE_HEALTH_H
#define DIE_HEALTH_H
/*
 * die_health — the MCU's own temperature and supply, for `diag` and the console `status`.
 *
 * A "wedge" from heat or a supply dip looks like a firmware fault unless these are on record.
 * The hw worker calls die_health_poll() each loop: it checks the VDD voltage detector (PVD, 2.85 V)
 * every call, and every DIE_HEALTH_PERIOD_MS reads the internal temperature sensor and VREFINT
 * (which gives the real VDDA) on ADC1, the same ADC and task as mcu_adc.h. Readers may run in
 * any task: they return the last values.
 */
#include <stdbool.h>
#include <stdint.h>

#define DIE_HEALTH_PERIOD_MS   2000u
#define DIE_HEALTH_UNKNOWN     (-1000)     /* no reading yet */

/* Call from the hw worker. */
void die_health_poll(uint32_t now_ms);

/* Die temperature in degrees C, or DIE_HEALTH_UNKNOWN. */
int  die_health_temp_c(void);
/* VDDA in millivolts from VREFINT, or 0 if never read. */
int  die_health_vdda_mv(void);
/* The PVD sees VDD under its threshold right now / how many times it has since boot. */
bool     die_health_pvd_low(void);
uint32_t die_health_pvd_trips(void);

#endif /* DIE_HEALTH_H */
