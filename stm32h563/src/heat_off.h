/*
 * heat_off.h — the pod's heat shutdown.
 *
 * At HEAT_OFF_C on HEAT_READINGS die temperature readings in a row (die_health.h, one every 2 s)
 * the pod switches off the supplies to the board under test and everything it drives itself, and
 * refuses commands that drive or heat anything (BP0128, cmd_gate.h). It stays reachable: reads, every
 * way to stop something, `reboot` and pod administration keep working.
 *
 * At HEAT_ON_C on as many readings it takes those commands again. It never switches anything back
 * on by itself. The state survives a reset (.noinit), so restarting a hot pod does not switch its
 * stored wiring profile's supplies on; a loss of power ends it, and two readings bring it back.
 *
 * heat_off.c decides (pure, host-tested); heat_off_hw.c does it. Hw worker only, except
 * heat_off_active and heat_off_get (RAM reads, any task).
 */
#ifndef HEAT_OFF_H
#define HEAT_OFF_H

#include <stdbool.h>
#include <stdint.h>

#define HEAT_OFF_C     95
#define HEAT_ON_C      70     /* an idle or busy pod on a desk reads about 40 */
#define HEAT_READINGS  2u

typedef struct {
    bool     off;      /* shut down */
    uint8_t  run;      /* readings in a row that ask for the other state */
    uint32_t trips;    /* since boot */
} heat_off_t;

/* One new reading. True when `off` changed. */
bool heat_off_step(heat_off_t *s, int temp_c);

/* Early in boot, before any supply can go on. power_lost: the last reset was a loss of power. */
void heat_off_boot(bool power_lost);
/* Read the temperature when it is due and act on it: the supplies go off here and a running
   sequence is stopped. True when it took a reading. Also called while a sequence holds the worker. */
bool heat_off_poll(void);
/* The worker loop: the rest of the shutdown (outputs, pins, the analog module), and holding it.
   fpga_free: no capture or upload runs. */
void heat_off_service(bool fpga_free);

bool heat_off_active(void);
const heat_off_t *heat_off_get(void);

#endif /* HEAT_OFF_H */
