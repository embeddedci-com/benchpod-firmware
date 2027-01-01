#ifndef DIE_HEALTH_H
#define DIE_HEALTH_H
/*
 * die_health — the MCU's own temperature and supply, for `diag` and the console `status`.
 *
 * A "wedge" from heat or a supply dip looks like a firmware fault unless these are on record.
 * The VDD voltage detector (PVD level 6: trips at 2.76 V typical) raises an interrupt, so a dip
 * between polls counts too. The hw worker calls die_health_poll() each loop: every
 * DIE_HEALTH_PERIOD_MS it reads the internal temperature sensor and VREFINT (which gives the real
 * VDDA) on ADC1, the same ADC and task as mcu_adc.h; during a sag it reads VREFINT every
 * DIE_HEALTH_SAG_MS. The sag record (vdd_sag.h has the rules and the thresholds) is in .noinit RAM,
 * so the next boot can report it. Readers may run in any task: they return the last values.
 */
#include <stdbool.h>
#include <stdint.h>

#include "vdd_sag.h"

#define DIE_HEALTH_PERIOD_MS   2000u
#define DIE_HEALTH_SAG_MS      10u         /* VREFINT reads during a sag, at most this often */
#define DIE_HEALTH_UNKNOWN     (-1000)     /* no reading yet */

/* From fault_boot_init, once per boot: take over the previous boot's sag record and start this
   one's. power_lost: the BOR flag was set. Returns whether this reset was a brown-out. */
bool die_health_boot(bool power_lost);
/* Turn the PVD and its interrupt on (early in main: the MCU ADC is not needed). */
void die_health_start(void);

/* Call from the hw worker. */
void die_health_poll(uint32_t now_ms);

/* Die temperature in degrees C, or DIE_HEALTH_UNKNOWN. */
int  die_health_temp_c(void);
/* How many temperature readings there were since boot: a change means a new one. */
uint32_t die_health_temp_reads(void);
/* VDDA in millivolts from VREFINT, or 0 if never read. */
int  die_health_vdda_mv(void);
/* The PVD sees VDD under its threshold right now / how many times it has since boot. */
bool     die_health_pvd_low(void);
uint32_t die_health_pvd_trips(void);

/* A consistent copy of this boot's sag record. */
void die_health_sag(vdd_sag_t *out);
/* The previous boot's record (magic 0: it did not survive), and whether the last reset was a
   brown-out. Fixed after die_health_boot. */
const vdd_sag_t *die_health_sag_prev(void);
bool die_health_brownout(void);

#endif /* DIE_HEALTH_H */
