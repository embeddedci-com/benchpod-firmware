/*
 * vdd_sag.h: what the MCU knows about sags of its own 3.3 V supply (VDD), kept across a reset.
 *
 * Pure logic over a caller-owned record, so it runs in the host tests. die_health.c has the
 * hardware: the PVD interrupt, the VREFINT reading, and the record itself, in .noinit RAM like the
 * C3 restart counts (c3_restarts.h).
 *
 * A sag starts when the PVD trips (an interrupt, so a dip of microseconds counts) or a VREFINT
 * reading is under VDD_SAG_LOW_MV. It ends once the PVD is clear and a reading is back at
 * VDD_SAG_OK_MV or more. One sag is one count, however often the PVD trips during it.
 *
 * Thresholds (STM32H562xx/H563xx datasheet DS14258 Rev 6):
 *   PVD level 6, the highest internal one: VDD falling 2.69 / 2.76 / 2.83 V (min / typ / max),
 *   rising 2.78 / 2.86 / 2.94 V (5.3.5, table 25). The HAL header's "around 2.85 V" is the rising one.
 *   VDD_SAG_LOW_MV 3000: a choice, 9 % under 3.3 V, above every PVD trip point and at the bottom of
 *   the 3.0 to 3.6 V range table 26 (5.3.6) gives VREFINT's supply coefficient for.
 *   VDD_SAG_OK_MV 3050: a choice, 50 mV of hysteresis.
 *
 * The brown-out verdict. RCC_RSR sets BORRSTF for a power-on and for a brown-out alike (RM0481,
 * 11.3.4, table 112), so the flag alone cannot tell them apart. This record does: it checks out
 * after a BORRSTF reset only if VDD fell under the reset threshold and came back before the SRAM
 * lost its contents. No document promises that the SRAM survives, so a brown-out can read as a
 * power-on (never counted, no voltage), and a quick unplug and replug can read as a brown-out.
 */
#ifndef VDD_SAG_H
#define VDD_SAG_H

#include <stdbool.h>
#include <stdint.h>

#include "bp_json.h"

#define VDD_SAG_LOW_MV   3000u   /* a reading under this is a sag */
#define VDD_SAG_OK_MV    3050u   /* a sag is over at this reading */
#define VDD_SAG_NO_ADC_MS 2000u  /* no readings at all: a sag is over this long after it started */
#define VDD_SAG_MIN_VALID_MV 1500u   /* readings outside this are not VDD (a failed conversion) */
#define VDD_SAG_MAX_VALID_MV 4000u

typedef enum {
    VDD_LEVEL_UNKNOWN = 0,   /* no reading */
    VDD_LEVEL_LOW,           /* under VDD_SAG_LOW_MV */
    VDD_LEVEL_MARGINAL,      /* in the hysteresis band: starts no sag and ends none */
    VDD_LEVEL_OK,
} vdd_level_t;

typedef struct {
    uint32_t magic;
    uint32_t sags;        /* since boot */
    uint32_t pvd_trips;   /* since boot: PVD interrupts, several in one sag when VDD chatters */
    uint32_t last_ms;     /* uptime when the last sag started (sags > 0) */
    uint32_t brownouts;   /* resets judged a brown-out since the last power-on */
    uint16_t min_mv;      /* lowest reading since boot, 0 none */
    uint16_t sag_mv;      /* lowest reading during the last sag, 0: over before one was taken */
    uint16_t vin_mv;      /* the 5 V input when the last sag was noticed, 0 not read */
    uint8_t  low;         /* a sag is going on */
    uint8_t  pvd;         /* the PVD tripped during the last sag: VDD was under 2.83 V */
    uint32_t check;       /* over everything above */
} vdd_sag_t;

/* VDD in mV from a 12-bit VREFINT reading and the factory VREFINT_CAL (taken at VREF+ = 3.3 V):
   3300 * cal / raw. 0 when either is not plausible. */
uint16_t vdd_sag_mv(uint16_t cal, uint32_t raw);

vdd_level_t vdd_sag_level(uint32_t mv);

/* At boot. power_lost: BORRSTF was set. Copies a record that checks out to *prev (else zeroes it),
   starts a new one and returns whether this reset was a brown-out. prev->magic is 0 without one. */
bool vdd_sag_boot(vdd_sag_t *r, bool power_lost, vdd_sag_t *prev);

/* The PVD interrupt: VDD just fell under the threshold. Short: no division, no call out. */
void vdd_sag_note_pvd(vdd_sag_t *r, uint32_t now_ms);

/* The worker's poll. pvd_low: the PVD's output now; mv: a fresh reading, 0 when none was taken.
   The caller keeps the PVD interrupt out (both write the record). */
void vdd_sag_step(vdd_sag_t *r, bool pvd_low, uint32_t mv, uint32_t now_ms);

/* The 5 V input voltage for sag number `sag`, unless a newer sag has started since. Same rule. */
void vdd_sag_note_vin(vdd_sag_t *r, uint32_t sag, uint32_t vin_mv);

/* The "vdd" object of `diag` (docs/API.md). prev: the previous boot's record from vdd_sag_boot. */
void vdd_sag_emit(bp_emit_t *e, const vdd_sag_t *r, const vdd_sag_t *prev, bool brownout,
                  uint32_t now_ms);

#endif /* VDD_SAG_H */
