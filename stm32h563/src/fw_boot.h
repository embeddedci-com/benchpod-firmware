/*
 * fw_boot.h: the app's side of the loader's boot log (boot_log.h, docs/design/ota-fallback.md).
 *
 * The app never rewrites its own flash: a firmware update goes into a W25Q slot (ota.c), then
 * fw_boot_mark_pending() and a reset hand it to the loader. On the first boots of the new image
 * fw_boot_healthy() confirms it; a trial image that falls into safe mode asks the loader to roll
 * back (fw_boot_init()).
 */
#ifndef FW_BOOT_H
#define FW_BOOT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* After boot_guard_begin() and qspi_cs_init(): record the chip-select pins for the loader, and
   on a trial image in safe mode, ask for the rollback and reset (does not return then). */
void fw_boot_init(void);
/* boot_guard_healthy() just ran: confirm a trial image. */
void fw_boot_healthy(void);
/* The W25Q slot (blob_id_t BLOB_FW or BLOB_FW_B) an update may go into. -1 while the running
   image is on trial (it must be confirmed or rolled back first), or when the loader is missing. */
int  fw_boot_target_blob(void);
/* The update is committed in `blob` (with its sha256): tell the loader. 0 = ok. */
int  fw_boot_mark_pending(int blob, const uint8_t sha256[32]);
/* ota_selftest: the loader is there, the boot log reads, the W25Q can hold both firmware slots.
   Touches the W25Q (hw worker). 0 = all fine; `why` says what was found either way. */
int  fw_boot_selftest(char *why, size_t cap);
/* "confirmed", "trial", "pending", "rolled-back", "none", or "no-loader". */
const char *fw_boot_state(void);

#endif /* FW_BOOT_H */
