#ifndef VREF_OUT_H
#define VREF_OUT_H

#include <stdbool.h>
#include <stdint.h>

#include "bp_json.h"

/* ============================================================================
 * vref_out — J1 pin 21 (VREF_OUT) on digital v4: the rail the pull resistors pull up to, and
 * the reference a DUT can use.  board_pins.h has the wiring.
 *
 * Two sources: the LA bank (1.8 / 3.3 V, the default, also with no firmware running) or the
 * 5 V switch (the USB supply, about 4.4 to 5.1 V) for 5 V I/O.  A sense divider reads one third
 * of the pin, so the pod knows what pin 21 really is:
 *   ok     within the band of its setting
 *   high   more than 200 mV above it: a DUT signal above the I/O voltage lifts pin 21 through
 *          the pull resistors and the expanders' clamps (5 V signals with the pod at 1.8 or
 *          3.3 V).  Select 5 V or remove the signal.
 *   low    below the band: overloaded, or 5 V that did not come up
 *   short  under half the setting: shorted or held down
 * Pin 21 is on whenever the pod is on.
 *
 * Everything here does nothing (and reports "not present") unless board_caps()->vref_out: on
 * every older board PG5, PG6 and PF11 are never touched.
 *
 * Not thread-safe: hw worker and boot only (the MCU ADC is shared, mcu_adc.h).
 * ==========================================================================*/

typedef enum { VREF_SRC_BANK = 0, VREF_SRC_5V } vref_src_t;
typedef enum { VREF_OK = 0, VREF_HIGH, VREF_LOW, VREF_SHORT, VREF_UNKNOWN } vref_state_t;

/* Bands (mV).  5 V comes from the USB supply through a switch: 4.4 to 5.1 V is normal. */
#define VREF_HIGH_MARGIN_MV   200
#define VREF_LOW_MARGIN_MV    300
#define VREF_5V_MIN_MV       4300
#define VREF_5V_MAX_MV       5300
#define VREF_5V_NOMINAL_MV   5000
/* Pin 21 counts as up (the pull expanders may be used) from this level, and as down below the
   lower one.  The expanders' own power-on reset is at 1.0 to 1.4 V of VCCP, and U54's address
   pin follows pin 21, so with pin 21 down it answers at 0x20 with U18. */
#define VREF_UP_MV           1500
#define VREF_DOWN_MV         1200

/* Going back from 5 V to the bank (calculated from the datasheets and the v4 schematic, not
   measured: no v4 board exists yet).
     - U67 (TPS2116) breaks before it makes, and does not turn the new channel on until its output
       is down to that input + VRCB.  So pin 21 has to be drained before U67 selects the bank:
       afterwards only the 300k sense divider would drain it (0.36 s time constant on 1.2 uF).
     - U68 (SY6280) pulls its output down through about 150 ohm when off, and U67's VIN2 channel
       still connects pin 21 to it.  33 mA over its 40 mohm is about 1 mV, far below the 42 mV
       (typical) that trips its reverse blocking.  2.2 uF (pin 21's 1.2 uF plus C287, 1 uF, on
       VREF_5V): 0.33 ms time constant.
     - The PF11 sense is slower than that (a 6.7 ms filter): from 5 V it reads the 3.3 V threshold
       after 3 to 6 ms, when pin 21 itself is well below it, possibly below the expanders'
       power-on reset, which the sense may never show.  So the pulls are not left to the rail-up
       reading: the hold below starts before U68 turns off. */
/* Drained when the sense reads this far below the bank: more than the sense's error (about 2%),
   so U67's reverse blocking cannot keep the bank channel off.  At 1.8 V this is 1.7 V, above the
   1.6 V minimum input of U67: what its VIN2 channel does below that is not relied on. */
#define VREF_DRAIN_MARGIN_MV  100
/* Then the bank is selected anyway.  5 V to 3.2 V takes 0.47 time constants plus the filter: 50 ms
   is enough for about 600 uF of DUT capacitance on pin 21 (about 300 uF at 300 ohm). */
#define VREF_DRAIN_TIMEOUT_MS  50u
/* After a source change, three time constants of the sense filter before a reading counts for
   ending the hold (a 5 V reading left from before is 0.25 V by then). */
#define VREF_SENSE_SETTLE_MS   20u

/* ---- pure (host tests) ---- */

/* The voltage pin 21 should be at: the bank (3300 while it is unset, the board's power-on
   default), or 5000 on the 5 V source. */
int          vref_setpoint_mv(vref_src_t src, int bank_mv);
/* Classify a measured pin 21 voltage against its source and setpoint; mv < 0 = no reading. */
vref_state_t vref_classify(vref_src_t src, int set_mv, int mv);
/* One step of the drain before the bank is selected: set_mv the bank, mv the sense (< 0 = no
   reading, which is never "drained"), elapsed_ms since U68 went off. */
typedef enum { VREF_DRAIN_WAIT = 0, VREF_DRAIN_DONE, VREF_DRAIN_TIMEOUT } vref_drain_t;
vref_drain_t vref_drain_step(int set_mv, int mv, uint32_t elapsed_ms);
/* The hold (pin 21 counts as down) after leaving 5 V may end: the sense has settled since the last
   source change, and pin 21 is not above its setting.  No reading keeps the hold.  Whether pin 21
   is then up is still vref_rail_up's decision. */
bool         vref_hold_over(vref_src_t src, int set_mv, int mv, uint32_t elapsed_ms);
/* The rail-up decision with hysteresis: was_up is the last decision. */
bool         vref_rail_up(bool was_up, int mv);
const char  *vref_state_name(vref_state_t s);
const char  *vref_src_name(vref_src_t s);

/* "vref_out":{"source":"bank|5v","set_mv":N,"mv":N,"state":"ok|high|low|short|unknown","up":bool}
   (mv -1 without a reading).  Pure over its arguments. */
void vref_emit_fields(bp_emit_t *e, vref_src_t src, int set_mv, int mv, vref_state_t st, bool up);

/* ---- hardware (no-ops unless board_caps()->vref_out) ---- */

/* Pins to their safe state: 5 V switch off (PG6 low), PR1 released (PG5 input, R208 pulls it
   high, pin 21 follows the bank), PF11 analog.  Call once at boot after board_caps_init(). */
void vref_out_init(void);
bool vref_out_present(void);

/* Switch the source.  0, or -1 when not present.
   To 5 V: U68 on, wait 3 ms, then select it.  Blocks about 3 ms.
   Back to the bank:
     1. hold: pin 21 counts as down, so the rail hook puts the pull expanders in reset;
     2. U68 off while U67 still selects it, so U68's discharge drains pin 21;
     3. wait until the sense is below the bank (vref_drain_step);
     4. select the bank, also after a timeout (logged): pin 21 is never left on the switched-off
        input.
   Blocks 3 to 6 ms with nothing on pin 21, at most VREF_DRAIN_TIMEOUT_MS plus one read (10 ms when
   the ADC does not answer) and one tick.  It sleeps between reads (hw worker: other tasks run).
   Returns with the hold still on, so a caller can move the bank before the pulls come back.
   A reading VREF_SENSE_SETTLE_MS or more later ends it (vref_out_end_hold, vref_out_measure_mv,
   vref_out_poll) once pin 21 is not above its setting.  The last reading and state
   (vref_out_last_mv) do not change here: BP0028 reports the one from before. */
int  vref_out_set_source(vref_src_t src);
/* End the hold after a source change if pin 21 allows it (one read; nothing when not held).  Does
   not change the last reading or state.  Call after the settle. */
void vref_out_end_hold(void);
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
