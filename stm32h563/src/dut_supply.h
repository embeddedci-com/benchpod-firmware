#ifndef DUT_SUPPLY_H
#define DUT_SUPPLY_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * dut_supply — the two switched DUT supplies on J1 of digital v4: pin 17 (+3V3_DUT) and pin 18
 * (+1V8_DUT).  board_pins.h has the wiring.  Both start off before profile application.
 * The host can switch each (`target_power` supply "3v3" or "1v8", supply.h).
 * Independent of the target-power eFuses and of resets: nothing else moves them.
 *
 * Interlock: the pins sit side by side, so by default only one of them may be on.  Switching the
 * second one on is refused (DUT_SUPPLY_BLOCKED) unless the applied wiring profile enables both
 * (j1_apply.c).  This keeps a leftover or mistaken 3.3 V output off a 1.8 V target.  It is not
 * short-circuit protection: with one output on and the two pins bridged, its voltage is on both.
 *
 * Does nothing (and reports "not present") unless board_caps()->supply_3v3_1v8: on every older board
 * PE3 and PE4 (the quad bus chip-selects there) are never touched here.  Hw worker and boot only.
 * ==========================================================================*/

typedef enum { DUT_SUPPLY_3V3 = 0, DUT_SUPPLY_1V8 = 1 } dut_supply_t;

/* Preload both enables low before configuring the GPIOs as outputs. */
void dut_supply_init(void);
bool dut_supply_present(void);
/* What dut_supply_set / dut_supply_schedule return when the other output is on (or has a delayed
   switch-on pending) and the profile does not allow both.  Nothing changed. */
#define DUT_SUPPLY_BLOCKED (-2)
/* Whether both may be on.  Off after a boot; j1_apply.c sets it with every profile it applies.  It
   does not switch anything itself. */
void dut_supply_allow_both(bool allow);
/* Refuse switching either output on (DUT_SUPPLY_BLOCKED; heat_off.h). Switches nothing itself. */
void dut_supply_hold_off(bool hold);
/* 0, DUT_SUPPLY_BLOCKED, or -1 without the hardware or for a bad rail.  Off is never blocked. */
int  dut_supply_set(dut_supply_t r, bool on);
bool dut_supply_get(dut_supply_t r);
/* Switch after delay_ms (0 = now); a new schedule for the same rail replaces a pending one.  Same
   returns as dut_supply_set. */
int  dut_supply_schedule(dut_supply_t r, bool on, uint32_t delay_ms);
/* Apply the schedules whose delay elapsed; the hw worker calls it with target_power_poll(). */
void dut_supply_poll(void);

#endif /* DUT_SUPPLY_H */
