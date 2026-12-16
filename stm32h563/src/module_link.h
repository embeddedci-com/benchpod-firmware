/*
 * module_link.h — digital v3r3's link to the plug-in analog module, and its two power switches.
 *
 * Digital v3r3 is the digital core board of a two-board BenchPod: the analog section is a module
 * on a 24-pin 1.0 mm FFC (CN1). The link (bsp/board_pins.h): the module bus on I2C2 (PF0/PF1),
 * MOD_PRESENT# (PD9, pulled up, the module grounds it), MOD_PWR_EN (PD10, U59 for +5V_MOD) and
 * BRIDGE_PWR_EN (PD14, U60 for the always-on USB-A bridge port). Both enables have 10k pull-ups,
 * so both rails are on from power-up, before any firmware runs.
 *
 * Recognising the board: the revision strap is the v3 one, so the pins tell. PD10 and PD14 are
 * read with the MCU's internal pull-down (~40k) on: the 10k pull-ups win (about 2.6 V) on digital
 * v3r3, while on every earlier board those pins go to the H3 user header and read low. The rails
 * stay on during the test. Nothing on PD8..PD15 or PF0/PF1 is ever driven on another board.
 *
 * The enables are left as inputs at boot (their pull-ups keep the rails on); module_power_set()
 * and bridge_power_set() drive them from then on. Turning the module off stops the DAC, drops the
 * +-14 V supply and puts every line into the module low first, and nothing uses the module while
 * it is off; turning it back on re-initialises U58 and parks the DAC again (dac_quad_boot), as at
 * boot. The order and its refusals: module_power.h.
 *
 * The module's 24C32 (module_eeprom.h) is read at boot when a module is present.
 */
#ifndef MODULE_LINK_H
#define MODULE_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "module_eeprom.h"
#include "module_power.h"

/* Recognise digital v3r3, latch MOD_PRESENT#, and bring up I2C2 there. Call once after
   i2c_bus_init(), before board_variant_init(). */
void module_link_init(void);

/* The board is digital v3r3 (the module-link pins were seen at boot). */
bool module_link_board(void);

/* MOD_PRESENT# read low at boot (false off digital v3r3). */
bool module_present(void);
/* Fixed until reset, including while the module is off or being provisioned. */
#ifdef ADC_SDO_TRIAL
bool module_external_sdo_bias(void);
#endif
/* The live level of MOD_PRESENT#: a module is plugged in now. */
bool module_present_now(void);

/* The rails: true when enabled (read back from the pin). False off digital v3r3. */
bool module_power_on(void);
bool bridge_power_on(void);

/* Switch a rail.  bridge_power_set: 0, or -1 off digital v3r3.  module_power_set: module_power.h. */
module_power_rc_t module_power_set(bool on);
int  bridge_power_set(bool on);

/* The module was switched off (from just before its lines go low until they are active again):
   nothing may use its DAC, ADC or I2C.  False on every board without the link. */
bool module_is_off(void);
/* False only while the module is off and the FPGA did not confirm that its lines are low. */
bool module_lines_ok(void);
/* After every iCE40 configuration (signal_engine_on_gateware_reconfigured). */
void module_on_gateware_reconfigured(void);
/* hw worker loop.  fpga_free: nothing else uses the FPGA now. */
void module_link_poll(uint32_t now_ms, bool fpga_free);

/* Raw EEPROM access on the module bus. 0 / -1 (no module bus, NACK, or out of range).
   module_eeprom_write splits at page boundaries and waits for each write cycle (<= 5 ms). */
int  module_eeprom_read(uint16_t addr, uint8_t *buf, size_t len);
int  module_eeprom_write(uint16_t addr, const uint8_t *buf, size_t len);

/* The header read at boot (or after the last write): a MOD_EE_* result, *id filled on
   MOD_EE_OK. MOD_EE_NO_CHIP when the EEPROM did not answer. */
#define MOD_EE_NO_CHIP (-10)
int  module_id(module_id_t *id);
/* Read the header again. Returns the new result. */
int  module_id_reload(void);
/* The calibration blob's CRC matched at the last read (false with no blob). */
bool module_cal_valid(void);

/* The module has the ADC low range (module_ee_has_low_range on the header read at boot).  False
   off digital v3r3 and without a module.  Read only by board_variant.c, which latches it in
   board_caps()->analog at boot and when the module power comes back on: a module programmed as
   3.4 at runtime gets the low range after the next restart. */
bool module_adc_low_range(void);

/* The module's 4-20 mA input has the 100 ohm sense resistor (module_ee_has_100r_shunt on the
   header read at boot).  False (249 ohm) off digital v3r3 and without a module.  Read only by
   board_variant.c (board_caps()->analog.current_in_100r). */
bool module_current_in_100r(void);
/* The module has the +5V5_ANA power-good on U58 P6 (module_ee_has_5v5_pg on the header read at
   boot).  False off the module boards and without a module.  Read only by board_variant.c
   (board_caps()->analog.ana_5v5_pg). */
bool module_ana_5v5_pg(void);
/* The module's DAC logic runs on its 5 V AVDD behind a 3.3 -> 5 V buffer, so the DAC8554 takes
   SCLK high/low of 10 ns and the firmware always uses the 24 MHz DAC SCLK (la_rate.h
   dac_sclk24_for_rate fast_io).  No module revision does this yet: false until one does. */
bool module_dac_io_5v(void);

/* The digital board and the module put the DAC clock on different flat-cable pins (dac_link.h):
   the DAC must not be driven.  Live: a `module id` write takes effect at once.  False off a
   two-board pod and without a module. */
bool module_dac_pinout_mismatch(void);
/* For the BP0080 refusal: the digital board's side ("v4+" or "v3r3") and the module's
   revision as its EEPROM gives it ("3.4", or "blank", "unreadable", ...). */
const char *module_dac_pinout_digital(void);
const char *module_dac_pinout_module(char *buf, size_t cap);

/* Write the ID fields (type, revision, serial), keeping the calibration fields. 0 / -1. */
int  module_id_write(uint8_t type, uint8_t rev_major, uint8_t rev_minor, const char *serial);
/* Record `len` bytes at MOD_EE_CAL_ADDR as the calibration blob: reads them back, stores their
   length and CRC in the header. 0 / -1. A blank or invalid header gets an empty ID. */
int  module_cal_commit(uint16_t len);

/* The calibration blob (module_ee_cal_encode) on the module.
   module_cal_save: first drops the header's calibration fields (so a write cut short never leaves the
   old blob valid), writes `len` bytes at MOD_EE_CAL_ADDR, records them (module_cal_commit) and checks
   the CRC read back. 0 / -1. len 0 only drops the fields.
   module_cal_load: the blob into buf (cap bytes), its length in *len. 0 = a valid blob, -1 = none
   (blank EEPROM or no calibration recorded), -2 = the EEPROM is unreadable or its blob CRC fails. */
int  module_cal_save(const uint8_t *blob, uint16_t len);
int  module_cal_load(uint8_t *buf, size_t cap, uint16_t *len);

#endif /* MODULE_LINK_H */
