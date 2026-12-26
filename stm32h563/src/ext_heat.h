/*
 * ext_heat.h — keeps the first v3 boards cool when the DUT's 5v and external supplies are both
 * loaded near their limits.
 *
 * The first v3 layouts (digital-v3, analog-v3) have less copper at the supply eFuses than every
 * later board.  Either supply alone may run at its rated current there; both together may not for
 * long (calculated with a thermal model of the board, not measured: about 110 degC at the external
 * eFuse with 2 A + 3 A in a 25 degC room, over 125 degC at the eFuse limits).  Those boards are the
 * v3 boards without the pod's own current monitor (ina_pod_present), which every later layout has.
 * On any other board this module does nothing and reads nothing.
 *
 * The limit is on the heat of both currents together: 4 * I5v^2 + 5 * Iext^2 > 46 (amps), which
 * keeps the hottest part near 70 degC above the air.  With the 5v supply under 0.5 A it never
 * applies, so the external supply alone keeps its full rating.
 *
 * Only peaks may go over it: 10 s in total.  Time under the limit gives the allowance back ten
 * times slower than time over it uses it, so repeated peaks add up.  When it is used up, the
 * external supply is switched off and stays refused until the allowance is back (100 s).
 */
#ifndef EXT_HEAT_H
#define EXT_HEAT_H

#include <stdbool.h>
#include <stdint.h>

#define EXT_HEAT_PEAK_MS       10000u   /* time over the limit before the external supply goes off */
#define EXT_HEAT_RECOVER_DIV   10u      /* the allowance comes back this many times slower */
#define EXT_HEAT_LIMIT_A2      46u      /* 4 * I5v^2 + 5 * Iext^2, in A^2 */
#define EXT_HEAT_MIN_5V_MA     500      /* below this on 5v the limit does not apply */
#define EXT_HEAT_SAMPLE_MS     100u     /* on average */
#define EXT_HEAT_WARN_MS       1000u    /* over the limit this long in total: warn */
#define EXT_HEAT_WARN_HOLD_MS  5000u    /* the warning stays this long after the last time over */
#define EXT_HEAT_GAP_MS        1000u    /* a longer gap between samples counts only when both were over */

typedef enum {
    EXT_HEAT_OK = 0,
    EXT_HEAT_WARNING,   /* over the limit now or just now: the external supply goes off if it goes on */
    EXT_HEAT_OFF,       /* switched the external supply off; stays until it is switched on again */
} ext_heat_state_t;

typedef struct {
    ext_heat_state_t state;
    bool     blocked;      /* the external supply may not be switched on yet */
    bool     over;         /* the last sample was over the limit */
    bool     started;
    uint32_t avg;          /* smoothed load, 1000 = the limit */
    uint32_t used;         /* allowance used, in ms * EXT_HEAT_RECOVER_DIV */
    uint32_t last_ms;
    uint32_t over_ms;      /* tick of the last sample over the limit */
    uint32_t trips;        /* since boot */
} ext_heat_t;

/* The load of two currents (mA) against the limit: 1000 = at the limit.  Pure. */
uint32_t ext_heat_load(int32_t i5v_ma, int32_t iext_ma);

/* One sample (pure, host-tested).  Pass 0 mA for a supply that is off.  Returns true when the
   external supply must go off now. */
bool ext_heat_step(ext_heat_t *s, int32_t i5v_ma, int32_t iext_ma, uint32_t now_ms);
/* The external supply was switched on: the "off" reason is over. */
void ext_heat_note_on(ext_heat_t *s);
/* Seconds until the external supply may be switched on again, 0 = now. */
uint32_t ext_heat_retry_s(const ext_heat_t *s);

const char *ext_heat_state_name(ext_heat_state_t st);   /* "ok", "warning", "off" */

/* After target_power_init() and ina_pod_present(). */
void ext_heat_init(void);
/* The hw worker's poll: at most one current read a call, a pair every EXT_HEAT_SAMPLE_MS while both
   supplies are on.  Also called from a sync sequence's idle ticks, which hold the worker loop: true
   means it used the I2C bus, in place of that tick's delay. */
bool ext_heat_poll(void);
/* NULL on boards without the limit.  RAM only, any task. */
const ext_heat_t *ext_heat_get(void);

#endif /* EXT_HEAT_H */
