#ifndef ICE40_FLASH_H
#define ICE40_FLASH_H

#include <stdint.h>
#include <stddef.h>
#include "boot_policy.h"   /* gw_ident_t */

/* Reprogram the iCE40 config flash (Winbond W25Q64) over the shared OCTOSPI bus.
 * The flash shares the quad data/clock lines with the PSRAM; its chip-select is
 * PE3 (a GPIO).  Requires psram_init() to have configured OCTOSPI1.  The iCE40
 * is held in reset (CRESET=PF13) while the STM32 owns the bus (PG0), then
 * released to reconfigure (CDONE=PF14). */

/* Read the JEDEC ID (3 bytes; W25Q64 = EF 40 17).  Returns 0 on success. */
int ice40_flash_read_id(uint8_t id[3]);

/* Erase + program the whole bitstream from offset 0, verify, release the iCE40,
   and wait for CDONE.  Returns 0 on success, <0 on error. */
int ice40_flash_program(const uint8_t *data, size_t len);

/* The same, reading the bitstream through `rd` (n <= 256 bytes at offset `off`), so the source
   can be a blob slot in this same flash: it is read page by page with the bus already held. */
typedef int (*ice40_src_read_fn)(void *ctx, uint32_t off, uint8_t *buf, uint32_t n);
int ice40_flash_program_src(ice40_src_read_fn rd, void *ctx, size_t len);

/* The same, and when `ident` is not NULL, record it (gw_ident_t, boot_policy.h) at GW_IDENT_OFF
   once the image verified. Every write of the config flash erases the old record first, so a
   record never outlives the image it names. */
int ice40_flash_program_src_ident(ice40_src_read_fn rd, void *ctx, size_t len, const gw_ident_t *ident);

/* Where the identity record of the image at offset 0 lives: the last 4 KB sector before slot GW0
   (blob_store.h). Images are at most one slot (256 KB), far below it. */
#ifdef ADC_SDO_TRIAL
#define GW_BOOT_LIMIT 0x080000u
#else
#define GW_BOOT_LIMIT GW_IDENT_OFF
#endif
#define GW_IDENT_OFF 0x0FF000u
/* Read the record into the cache (boot, bus free: blob_store_init time). */
void ice40_ident_load(void);
/* The cached record of the image the iCE40 boots from, NULL when there is none (blank, torn, not
   read). Never touches the bus. */
const gw_ident_t *ice40_ident(void);

/* Reload the iCE40 from its config flash as it is (reset + configure, no erase, no write).
   0 ok (CDONE high), <0 fail. The caller re-inits the PSRAM bus and the register mirrors
   (ice40_reload does both). */
int ice40_flash_boot(void);
/* 1 when the config flash from offset 0 equals `len` bytes of the source, 0 when not, <0 when
   it could not be read. The iCE40 reconfigures from the flash afterwards. */
int ice40_flash_matches_src(ice40_src_read_fn rd, void *ctx, size_t len);
/* The same, and when they are equal and `ident` is not NULL, record it (no image write). */
int ice40_flash_matches_src_ident(ice40_src_read_fn rd, void *ctx, size_t len, const gw_ident_t *ident);
/* Where the last compare found a difference (0xFFFFFFFF: none yet). */
uint32_t ice40_flash_last_mismatch(void);
/* ice40_flash_boot plus what every reconfiguration needs around it (PSRAM to SPI and back to
   QPI, the bus back to the iCE40, the firmware's register mirrors). Never writes the flash.
   Defined in console.c. 0 ok, -1 fail. */
int  ice40_reload(void);
/* The image the iCE40 boots from (offset 0) equals one of the gateware slots: 1 yes, 0 no,
   <0 unknown (no slot, or a read failed). Defined in console.c. */
int  ice40_boot_image_intact(void);

/* CDONE right now: 1 = the iCE40 loaded a bitstream, 0 = it never configured (e.g. a new
   board whose config flash is blank).  Configures PF14 as an input first. */
int  ice40_is_configured(void);
/* Hold the iCE40 in reset (all its pins Hi-Z) with the config flash deselected: for an iCE40 that
   did not configure, which otherwise keeps driving the shared bus hunting for a bitstream.  The
   next ice40_flash_program releases it. */
void ice40_hold_off_bus(void);

/* Write image n (0=closed-loop, 1=deep-DAC-replay, 2=sensor emulation) from W25Q blob slot
   gw0/gw1/gw2 to the config flash's offset 0 and reconfigure (~2.4 s, 27 sector erases): gateware
   updates of offset 0 and the image switch's fallback (ice40_load_image is the switch).
   Defined in console.c.  Returns 0 ok, -1 fail. */
int  ice40_reflash_image(int n);
/* Read-compare the image the iCE40 boots from with gateware slot n, and record its identity when
   they are equal (no write). 1 equal (recorded), 0 differs, <0 unknown (empty slot, read failed).
   The iCE40 reconfigures from its flash afterwards. Defined in console.c. */
int  ice40_image_matches_slot(int n);
/* The W25Q blob slot (blob_id_t) that holds gateware image n: gw0, gw1 or gw2. */
int  ice40_image_slot(int n);
/* The number of runtime gateware images (loop, deep, emulation). */
#define ICE40_IMAGE_COUNT 3
/* The GATEWARE_VERSION of the images this firmware embeds (0 = unknown at build time). */
uint8_t ice40_embedded_gw_version(void);

/* Configure the iCE40 in SPI SLAVE mode straight from `len` bytes of the W25Q at `addr` (a
   gateware slot's data): no erase, no write, about 50 ms at 25 MHz. The STM32 hashes the bits it
   clocks out and compares them with sha256 (NULL: no check). 0 ok (CDONE high), -1 the flash
   did not answer, -2 CDONE stayed low, -3 checksum. On failure the iCE40 is held in reset (off
   the bus). The caller puts the PSRAM in SPI before and back in QPI after, as for
   ice40_flash_boot (ice40_load_image does both). */
int  ice40_slave_load(uint32_t addr, uint32_t len, const uint8_t sha256[32]);
/* Development: make the next n slave loads start 64 bytes early, so they fail (CDONE low) and
   the switch falls back to writing the flash. */
void ice40_slave_test_fail(uint32_t n);
/* Load gateware image n (0 loop, 1 deep, 2 emulation) from its slot in slave mode, with the PSRAM
   and register-mirror handling every reconfiguration needs. Never writes the flash. Defined in
   console.c. 0 ok, <0 as ice40_slave_load (-4: the slot is empty). */
int  ice40_load_image(int n);

#endif /* ICE40_FLASH_H */
