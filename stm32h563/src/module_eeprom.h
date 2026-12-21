/*
 * module_eeprom.h — the layout of the analog module's ID + calibration EEPROM (pure, host-tested).
 *
 * The analog module of digital v3r3 carries a 24C32 (U61, 4 KB, 32-byte pages, two-byte memory
 * address) at 0x50 on the module bus, write protect tied low.  Layout version 1:
 *
 *   0x000  header, 32 bytes, little endian
 *            0  magic "BPMD"
 *            4  layout version (1)
 *            5  header length (32); a later version may grow it, and the header CRC is always
 *               its last two bytes, so this firmware still reads the fields it knows
 *            6  module type (1 = analog)
 *            7  hardware revision, major
 *            8  hardware revision, minor
 *            9  reserved (0)
 *           10  serial number, 16 bytes, NUL padded (no NUL needed when all 16 are used)
 *           26  calibration length in bytes (0 = none)
 *           28  calibration CRC-16/CCITT-FALSE
 *           30  header CRC-16/CCITT-FALSE over bytes 0..29
 *   0x020  reserved up to 0x0FF (raw writes are refused here)
 *   0x100  calibration blob, up to 3840 bytes (its length and CRC in the header). The pod's
 *          ADC/DAC calibration lives here (module_ee_cal_encode), so it travels with the module:
 *            0  magic "ACAL"
 *            4  record version (the adc_cal.h record version, 2 or 3)
 *            6  record length in bytes (116 for version 2, 148 with the v3 bipolar curve)
 *            8  the record, as adc_cal.h stores it in the pod's flash
 *
 * A blank chip reads all 0xFF.
 */
#ifndef MODULE_EEPROM_H
#define MODULE_EEPROM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOD_EE_SIZE        4096u
#define MOD_EE_PAGE        32u
#define MOD_EE_HDR_LEN     32u
#define MOD_EE_CAL_ADDR    0x0100u
#define MOD_EE_CAL_MAX     (MOD_EE_SIZE - MOD_EE_CAL_ADDR)
#define MOD_EE_VERSION     1u
#define MOD_EE_SERIAL_LEN  16u

#define MOD_TYPE_ANALOG    1u

typedef struct {
    uint8_t  version;                      /* layout version found */
    uint8_t  type;                         /* MOD_TYPE_* */
    uint8_t  rev_major, rev_minor;
    char     serial[MOD_EE_SERIAL_LEN + 1];
    uint16_t cal_len;
    uint16_t cal_crc;
} module_id_t;

/* Results of module_ee_decode. */
#define MOD_EE_OK         0
#define MOD_EE_BLANK    (-1)   /* all 0xFF: never written */
#define MOD_EE_BAD_MAGIC (-2)
#define MOD_EE_BAD_CRC  (-3)
#define MOD_EE_BAD_LEN  (-4)   /* header length below 32 or past what was read */

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): pass 0xFFFF to start, the last result to go on. */
uint16_t module_ee_crc16(const uint8_t *p, size_t n, uint16_t crc);

/* Decode the header from the first `n` bytes of the chip (n >= MOD_EE_HDR_LEN). */
int  module_ee_decode(const uint8_t *buf, size_t n, module_id_t *out);
/* Encode a version-1 header (32 bytes) for `id`; id->version is ignored. */
void module_ee_encode(const module_id_t *id, uint8_t out[MOD_EE_HDR_LEN]);

/* "ok", "blank", "bad magic", "bad crc", "bad length". */
const char *module_ee_result_str(int rc);
/* "analog" for MOD_TYPE_ANALOG, else "unknown". */
const char *module_ee_type_str(uint8_t type);

/* Only the verified R194 BOM. Unknown layouts and later revisions need review. */
static inline bool module_ee_has_sdo_bias(int rc, const module_id_t *id)
{
    return rc == MOD_EE_OK && id && id->version == MOD_EE_VERSION &&
           id->type == MOD_TYPE_ANALOG && id->rev_major == 4 && id->rev_minor == 1;
}

/* The first analog module revision with the ADC low range (relay K5 on U58 P5, i2c_bus.h). */
#define MOD_LOW_RANGE_REV_MAJOR 3u
#define MOD_LOW_RANGE_REV_MINOR 4u

/* The module has the ADC low range: an analog module of revision 3.4 or later.  Only a decoded
   header (MOD_EE_OK) says so: a blank or unreadable EEPROM never drives P5. */
bool module_ee_has_low_range(int rc, const module_id_t *id);

/* The first analog module revision with the 100 ohm sense resistor on the 4-20 mA input (R81, J8,
   behind a 30 mA limiter).  Revisions before it have 249 ohm. */
#define MOD_SHUNT100_REV_MAJOR 4u
#define MOD_SHUNT100_REV_MINOR 0u

/* The module's `current_in` sense resistor is 100 ohm: an analog module of revision 4.0 or later.
   A blank, unreadable or missing header is the older 249 ohm (what every board before it has). */
bool module_ee_has_100r_shunt(int rc, const module_id_t *id);

/* The module has the DAC clock on the flat cable's pin 7 (dac_link.h): an analog module of
   revision 4.0 or later (DAC_LINK_SWAP_REV_*).  A blank, unreadable or missing header is an
   older module, with the clock on pin 8. */
bool module_ee_has_cn1_dac_swap(int rc, const module_id_t *id);

/* The first analog module revision with the +5V5_ANA power-good on U58 P6 (U50 PG). */
#define MOD_5V5_PG_REV_MAJOR 4u
#define MOD_5V5_PG_REV_MINOR 0u

/* The module reports its +5V5_ANA rail on U58 P6: an analog module of revision 4.0 or later.  A
   blank, unreadable or missing header is an older module, where P6 is not connected. */
bool module_ee_has_5v5_pg(int rc, const module_id_t *id);

/* Bytes of a write at `addr` that fit before the next page boundary (a 24C32 page write wraps
   inside its page), capped at `len`. */
size_t module_ee_chunk(uint16_t addr, size_t len);

/* A raw write may only land in the calibration area: [MOD_EE_CAL_ADDR, MOD_EE_SIZE). */
bool module_ee_raw_write_ok(uint32_t addr, size_t len);

/* The calibration blob (layout above): an 8-byte header and the record. */
#define MOD_EE_CAL_MAGIC   0x4C414341u   /* "ACAL", the adc_cal.h record magic */
#define MOD_EE_CAL_HDR     8u

/* Encode a calibration record into `out` (cap bytes). The blob length, or 0 when it does not fit. */
size_t module_ee_cal_encode(const void *rec, uint16_t rec_len, uint16_t rec_ver, uint8_t *out, size_t cap);
/* Decode a blob of `n` bytes: 0 and the record in `rec` when its magic, version `want_ver` and length
   `rec_len` match; -1 otherwise. */
int    module_ee_cal_decode(const uint8_t *blob, size_t n, uint16_t want_ver, void *rec, uint16_t rec_len);

#endif /* MODULE_EEPROM_H */
