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
/* Before fw_boot_init (internal flash only): the loader installed this firmware just now and this
   is its first boot, so earlier failed boots are not its own (boot_guard.h). */
bool fw_boot_first_trial_boot(void);
/* Tells firmware builds apart: the CRC of the running app from its trailer, 0 without one (an
   SWD-flashed app). */
uint32_t fw_boot_build_id(void);
/* The W25Q slot (blob_id_t BLOB_FW or BLOB_FW_B) an update may go into. -1 while the running
   image is on trial (it must be confirmed or rolled back first), or when the loader is missing. */
int  fw_boot_target_blob(void);
/* Before an update is staged: make sure a slot holds the running firmware to roll back to. When
   none does (installed by DFU or by an older firmware), copy it from internal flash into the
   rollback slot, with its W25Q code images, and pin its sha256 in the boot log. Touches the W25Q
   (hw worker). 0 = a rollback source is there; -1 = none (`why` says why: refuse the update). */
int  fw_boot_prepare_rollback(char *why, size_t cap);
/* The update is committed in `blob` (with its sha256): tell the loader. 0 = ok. */
int  fw_boot_mark_pending(int blob, const uint8_t sha256[32]);
/* ota_selftest: the loader is there, the boot log reads, the W25Q can hold both firmware slots.
   Touches the W25Q (hw worker). 0 = all fine; `why` says what was found either way. */
int  fw_boot_selftest(char *why, size_t cap);
/* The firmware slot the running firmware was installed from (0 fw, 1 fw-b), -1 when unknown (DFU). */
int  fw_boot_running_slot(void);
/* Keep the xip/xip_prog W25Q images with the running firmware's slot (xip_keep.h): save them when
   they match, copy them back after a rollback. Boot (session false: the bus is free) and after an
   xip blob is installed (session true). At boot it first checks that the running firmware is the
   image of the slot the boot log names, and records it when not (fw_boot_state() "none"). */
void fw_boot_xip_sync(bool session);
/* Live W25Q code images that do not match this firmware and could not be restored. */
bool fw_boot_blobs_stale(void);
/* sig_lock: latch "format 2 required" in the boot log (the loader and the app enforce it from now
   on; only the USB console clears it). Refused without a loader that reads the policy, and unless the running
   firmware came from a format 2 manifest, so a pod cannot lock itself out of updates before
   .sig2 releases exist (`force` overrides that one). Touches the W25Q (hw worker).
   0 = latched (or already), 1 = latched with `force` (why: the warning), -1 = refused (why). */
int  fw_boot_require_pq(bool force, char *why, size_t cap);
/* The USB console's `sig-lock clear confirm` only (physical access, which can install an unsigned
   app by DFU anyway): drop the latch and every revocation, keep the install state. 0 = cleared. */
int  fw_boot_clear_policy(char *why, size_t cap);
/* sig_lock: revoke a built-in signing key (kind FW_SIGN_KEY_*; never the last of its kind), or an
   LMS release (level-1) key by its id.
   0 = revoked (or already), -1 = refused (why). */
int  fw_boot_revoke(uint8_t kind, const uint8_t id[8], char *why, size_t cap);
/* loader_update (loader_update.h, docs/design/ota-fallback.md "Loader update"): replace the
   loader with the loader part of the running firmware's own release file, from its W25Q slot
   (hashed and its manifest checked again now). Only on a confirmed firmware; never a lower
   loader version, one without the signature-policy flag, or one missing a key this firmware
   trusts; format 2 only under the PQ latch. `commit` false only checks. `busy`: what holds the
   W25Q/PSRAM bus (bus_busy_reason), or NULL. Touches the W25Q (hw worker).
   0 = written (commit) or would write, 1 = the same loader runs already, -1 = refused or failed
   (why; rep->verdict says which). */
typedef struct {
    const char *verdict;          /* lu_verdict_name, or "done" / "failed" after a write */
    uint32_t    running_version;  /* after a write: the new one */
    uint32_t    cand_version;     /* the release file's loader */
    bool        wrote;
    unsigned    sectors;          /* sectors rewritten */
    uint32_t    us;               /* the rewrite, interrupts off */
} fw_boot_lu_t;
int  fw_boot_loader_update(bool commit, const char *busy, fw_boot_lu_t *rep, char *why, size_t cap);
/* "idle", "done" or "failed": the last loader_update since boot. */
const char *fw_boot_loader_update_state(void);
uint32_t fw_boot_loader_update_us(void);
/* The running loader's version (0: before 4.0.9, or no loader). */
uint32_t fw_boot_loader_version(void);
/* Is built-in key `i` of `kind` (FW_SIGN_KEY_ED25519 / _LMS) in the running loader? 1 yes, 0 no,
   -1 unknown (no loader, unreadable). */
int  fw_boot_loader_has_key(uint8_t kind, size_t i);
/* "confirmed", "trial", "pending", "rolled-back", "none", or "no-loader". */
const char *fw_boot_state(void);
const char *fw_boot_log_status(unsigned *remaining);

#endif /* FW_BOOT_H */
