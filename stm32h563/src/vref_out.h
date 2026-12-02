#ifndef VREF_OUT_H
#define VREF_OUT_H

#include <stdbool.h>
#include <stdint.h>

#include "bp_json.h"

/* ============================================================================
 * vref_out — J1 pin 21 (VREF_OUT) on digital v4: the rail the pull resistors pull up to, and
 * the reference a DUT can use.  board_pins.h has the wiring.
 *
 * Three sources: the LA bank (1.8 / 3.3 V, the default, also with no firmware running), the
 * 5 V switch (the USB supply, about 4.4 to 5.1 V) for 5 V I/O, or the DUT: both pod sources off
 * (PG6 low, PG5 low on U67's unpowered VIN2) and the DUT's own rail on pin 21, which the user
 * states (la_voltage "vref":"dut") and the pod only checks (1.65 to 5.5 V).  A sense divider reads
 * one third of the pin, so the pod knows what pin 21 really is:
 *   ok     within the band of its setting
 *   high   more than 200 mV above it: a DUT signal above the I/O voltage lifts pin 21 through
 *          the pull resistors and the expanders' clamps (5 V signals with the pod at 1.8 or
 *          3.3 V).  Select 5 V or remove the signal.
 *   low    below the band: overloaded, or 5 V that did not come up
 *   short  under half the setting: shorted or held down.  At 3.3 V the LA bank goes down with
 *          pin 21, but not +3V3: a current-limited switch (about 0.68 A) feeds the bank's 3.3 V,
 *          so the pod keeps running and reports it
 *   dut_missing  (source dut only, which has no setting) below 1.65 V: the DUT's rail is off or
 *          not wired to pin 21.  The pull expanders are in reset while it is down (rail-up hook).
 * Pin 21 is on whenever the pod is on.
 *
 * Everything here does nothing (and reports "not present") unless board_caps()->vref_out: on
 * every older board PG5, PG6 and PF11 are never touched.
 *
 * Not thread-safe: hw worker and boot only (the MCU ADC is shared, mcu_adc.h).
 * ==========================================================================*/

typedef enum { VREF_SRC_BANK = 0, VREF_SRC_5V, VREF_SRC_DUT } vref_src_t;
typedef enum { VREF_OK = 0, VREF_HIGH, VREF_LOW, VREF_SHORT, VREF_UNKNOWN, VREF_DUT_MISSING } vref_state_t;

/* Bands (mV).  5 V comes from the USB supply through a switch: 4.4 to 5.1 V is normal. */
#define VREF_HIGH_MARGIN_MV   200
#define VREF_LOW_MARGIN_MV    300
#define VREF_5V_MIN_MV       4300
#define VREF_5V_MAX_MV       5300
#define VREF_5V_NOMINAL_MV   5000
/* The DUT's rail on pin 21 (source dut) is accepted from 1.65 V (the lowest I/O voltage the level
   shifters and the expanders take, with margin over the up level) to 5.5 V (their maximum). */
#define VREF_DUT_MIN_MV      1650
#define VREF_DUT_MAX_MV      5500
/* Pin 21 counts as up (the pull expanders may be used) from this level, and as down below the
   lower one.  The expanders' own power-on reset is at 1.0 to 1.4 V of VCCP, and U54's address
   pin follows pin 21, so with pin 21 down it answers at 0x20 with U18. */
#define VREF_UP_MV           1500
#define VREF_DOWN_MV         1200

/* Going back from 5 V to the bank (calculated from the datasheets and the schematic values, not
   measured: no v4 board exists yet).
     - U67 (TPS2116) breaks before it makes, and does not turn the bank channel on until pin 21 is
       down to the bank + VRCB.  Pin 21 has a 1k bleeder to GND, which brings it there: with the
       300k sense divider and 1.2 uF, a 1.2 ms time constant (5 V to 3.3 V in about 0.5 ms), plus
       1 ms per uF of DUT capacitance.  Pin 21 meets the bank from above, so the bank does not have
       to charge it.
     - Meanwhile pin 21 is above its new setting.  The pulls are off (the hold below) from before
       the switch until pin 21 is read, settled, at most VREF_HIGH_MARGIN_MV above it.
     - The PF11 sense is slower than pin 21 (a 6.7 ms filter), so it can also show an old 5 V
       reading while pin 21 is down.  A reading counts only after VREF_SENSE_SETTLE_MS. */
/* Three time constants of the sense filter: a 5 V reading left from before is 0.25 V by then. */
#define VREF_SENSE_SETTLE_MS   20u
/* How long vref_out_wait_hold waits, counted from the source change.  From 5.1 V to 200 mV above
   the setting takes 0.94 time constants at 1.8 V and 0.38 at 3.3 V, plus about 7 ms of filter:
   enough for about 120 uF (1.8 V) or 300 uF (3.3 V) of DUT capacitance on pin 21 at nominal
   values.  Say 100 and 250 uF.  With more, or with a DUT that feeds pin 21, the pulls stay off and
   vref_out_poll brings them back when pin 21 is low enough, with no time limit. */
#define VREF_HOLD_WAIT_MS     120u

/* ---- pure (host tests) ---- */

/* The voltage pin 21 should be at: the bank (3300 while it is unset, the board's power-on
   default), or 5000 on the 5 V source.  0 on the dut source: the DUT decides, there is no setting. */
int          vref_setpoint_mv(vref_src_t src, int bank_mv);
/* Classify a measured pin 21 voltage against its source and setpoint; mv < 0 = no reading. */
vref_state_t vref_classify(vref_src_t src, int set_mv, int mv);
/* Does pin 21 read like a DUT rail (VREF_DUT_MIN_MV to VREF_DUT_MAX_MV)?  False without a reading. */
bool         vref_dut_ok(int mv);
/* The hold (pin 21 counts as down) after leaving 5 V may end: the sense has settled since the last
   source change, and pin 21 is not above its setting.  No reading keeps the hold.  Whether pin 21
   is then up is still vref_rail_up's decision. */
bool         vref_hold_over(vref_src_t src, int set_mv, int mv, uint32_t elapsed_ms);
/* The rail-up decision with hysteresis: was_up is the last decision. */
bool         vref_rail_up(bool was_up, int mv);
const char  *vref_state_name(vref_state_t s);
const char  *vref_src_name(vref_src_t s);

/* "vref_out":{"source":"bank|5v|dut","set_mv":N,"mv":N,"state":"ok|high|low|short|dut_missing|unknown","up":bool}
   (mv -1 without a reading; set_mv 0 on the dut source).  Pure over its arguments. */
void vref_emit_fields(bp_emit_t *e, vref_src_t src, int set_mv, int mv, vref_state_t st, bool up);

/* ---- hardware (no-ops unless board_caps()->vref_out) ---- */

/* Pins to their safe state: 5 V switch off (PG6 low), PR1 released (PG5 input, R208 pulls it
   high, pin 21 follows the bank), PF11 analog.  Call once at boot after board_caps_init(). */
void vref_out_init(void);
bool vref_out_present(void);

/* Switch the source.  0, or -1 when not present.
   To 5 V: U68 on, wait 3 ms, then select it.  Blocks about 3 ms.
   Back to the bank, blocks about 1 ms:
     1. hold: pin 21 counts as down, so the rail hook puts the pull expanders in reset;
     2. select the bank.  U67 connects it once the bleeder has brought pin 21 down to it;
     3. wait 1 ms, then U68 off: VREF_5V goes away only after U67 has let go of it.
   To the DUT: the pull expanders go in reset first (pin 21 counts as down), then PG5 low with U68
   off, so pin 21 is whatever the DUT puts on it.  The caller (la_io_set_vref_dut) reads pin 21
   once the sense has settled and goes back to the bank when it is not a DUT rail.  Between the
   DUT and 5 V the caller goes through the bank: the pod must not switch on a rail the DUT drives.
   Returns with the hold still on, so a caller can move the bank before the pulls come back.
   The first reading from VREF_SENSE_SETTLE_MS on that is not above the setting ends it
   (vref_out_wait_hold, vref_out_measure_mv, vref_out_poll).  The last reading and state
   (vref_out_last_mv) do not change here: BP0028 reports the one from before. */
int  vref_out_set_source(vref_src_t src);
/* Wait for the hold after a source change to end (nothing when not held).  Call after the bank has
   moved.  Reads at least once, then every 1 ms until VREF_HOLD_WAIT_MS after the source change:
   at most 10 ms (an ADC that does not answer) and one sleep later than that, and one read once
   that time has passed.  It sleeps between reads (hw worker: other tasks run).  When the time is
   up it logs once and leaves the hold on.  Does not change the last reading or state. */
void vref_out_wait_hold(void);
vref_src_t vref_out_source(void);

/* Read pin 21 now (blocking, a few hundred microseconds): mV, or -1 (not present / ADC error).
   Updates the state and the rail-up decision. */
int  vref_out_measure_mv(void);

/* Sample on a schedule (hw worker loop): every VREF_POLL_MS. Logs state changes. */
#define VREF_POLL_MS 50u
void vref_out_poll(uint32_t now_ms);

/* The last reading and state (VREF_UNKNOWN before the first). */
int          vref_out_last_mv(void);
vref_state_t vref_out_state(void);
/* Pin 21 is up (vref_rail_up over the readings).  False when not present, and during the hold
   after leaving 5 V. */
bool         vref_out_rail_up(void);
/* vref_emit_fields with the live values (status, la_voltage).  Only call when present. */
void vref_out_emit(bp_emit_t *e);
/* Called when the rail-up decision changes (pull expanders: hold reset while down). */
void vref_out_set_rail_hook(void (*hook)(bool up));

#endif /* VREF_OUT_H */
