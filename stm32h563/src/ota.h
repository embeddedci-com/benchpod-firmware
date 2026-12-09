#ifndef OTA_H
#define OTA_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * ota — hostless firmware update, staged in external PSRAM.
 *
 * The firmware image (~0.5 MB; it must fit the 1 MB H563's 896 KB code area) is
 * streamed into the 8 MB PSRAM, its SHA-256 verified, then a RAM-resident routine
 * erases + rewrites the internal flash from PSRAM and resets.  The same staging
 * carries the blobs (ESP32-C3 image, iCE40 gateware) to their W25Q slots.
 *
 * Transport-agnostic: the same calls are driven by the cloud WebSocket ota.*
 * frames AND by the LAN ota_* JSON commands (so OTA is testable without the
 * cloud).  All calls run on the hw worker task, which owns the PSRAM bus.
 *
 * Trust model: authenticity comes from the device-authenticated, TLS-encrypted
 * server link and the SHA-256. An image may also come with a signed manifest
 * (fw_sign.h), checked at begin; in this release that result is only reported
 * (policy "audit"), nothing is refused because of it.
 *
 * A firmware update is not written over the running firmware: ota_commit() stores it in a W25Q
 * slot and the loader installs it, with a rollback if it does not come up (fw_boot.h,
 * docs/design/ota-fallback.md). A power loss at any point is recovered on the next boot.
 */

/* Max image we will accept: everything below the persistence sectors at the top of flash
   (flash_layout.h): 0x1E0000 on a 2 MB part, 0x0E0000 on a 1 MB part.  There sit the LAN TLS certificate, the pod policy, the per-pod
   ADC calibration (adc_cal.h), the DAC output limits (dac_limits.h), the OTA self-test scratch
   sector, the Wi-Fi and cloud config slots and the DEVICE IDENTITY KEY; ota_commit erases and
   rewrites up to the image size, so a larger image would wipe them, and a pod without its key
   cannot authenticate to the cloud again.  OTA_MAX_SIZE is the 2 MB part's limit. */
#define OTA_MAX_SIZE   0x1E0000u   /* 1920 KB */
uint32_t ota_max_size(void);

typedef enum {
    OTA_IDLE = 0,
    OTA_RECEIVING,
    OTA_VERIFIED,     /* staged image hash matched; ready to commit */
    OTA_ERROR,
    OTA_INSTALLED,    /* a blob was written to its W25Q slot (firmware never gets here: it resets) */
    OTA_APPLYING,     /* esp: the staged image is being written into the ESP32-C3 (about 2 minutes);
                         nothing starts, aborts or overwrites the session until it ends */
} ota_state_t;

/* What an update writes. The firmware goes to internal flash and resets; a blob goes to its
   W25Q slot (blob_store.h) and the pod carries on. */
typedef enum {
    OTA_TARGET_FIRMWARE = 0,
    OTA_TARGET_GW0,
    OTA_TARGET_GW1,
    OTA_TARGET_ESP,
    OTA_TARGET_CA,      /* the company CA for the cloud link: configuration, not code (no signature) */
    OTA_TARGET_TLS,     /* the LAN TLS certificate + key (lan_tls.h): configuration, internal flash */
    OTA_TARGET_BRIDGE,  /* the Wi-Fi bridge's firmware -> W25Q slot "bridge" with its signed manifest,
                           relayed to the bridge by wifi_bridge_ota.c. BENCHPOD_WIFI_BRIDGE builds only;
                           always needs a good signature (the bridge checks it again). */
    OTA_TARGET_GW2,     /* gateware image 2 (sensor emulation, v54+) -> W25Q slot "gw2" */
    OTA_TARGET_BRIDGE_ID_UNUSED, /* signing target 8 is the bridge's identity: never an update */
    OTA_TARGET_XIP,     /* the code that runs from the W25Q (xip_image.h) -> W25Q slot "xip", only the
                           image this firmware was linked with, only where the slot is listed */
    OTA_TARGET_XIP_PROG,/* the second W25Q image (the pin programmers) -> W25Q slot "xip_prog", under the
                           same rules as OTA_TARGET_XIP. Signing target 10. */
    OTA_TARGET_XIP_SEQ, /* the third W25Q image (the timed-sequence compiler) -> W25Q slot "xip_seq", same
                           rules as OTA_TARGET_XIP. Signing target 11. */
} ota_target_t;

/* "firmware", "gw0", "gw1", "esp", "ca", "tls", "bridge", "gw2", "xip", "xip_prog", "xip_seq" (NULL or "" = firmware; "bridge"
   only with BENCHPOD_WIFI_BRIDGE, "xip" and "xip_prog" only where their slots are listed). -1 if unknown. */
int         ota_target_from_name(const char *name);
const char *ota_target_name(ota_target_t t);
ota_target_t ota_target(void);

/* Begin an update: `size` bytes total, `sha256_hex` the expected 64-char hex
   digest of the whole image.  Prepares PSRAM staging.  Returns 0, or <0 on bad
   params / busy (a heavy capture in flight). */
int ota_begin(uint32_t size, const char *sha256_hex);
/* The same for any target. `version` is stored with a gateware blob (0 = not known). */
int ota_begin_target(uint32_t size, const char *sha256_hex, ota_target_t target, uint32_t version);
/* The same with the signed manifest that came with the image (`sig` NULL or `sig_len` 0 = none).
   It is checked before staging; the policy (fw_sign_policy) decides whether a failed check
   refuses the update. The result is kept for ota_sig_result until the next begin. */
int ota_begin_signed(uint32_t size, const char *sha256_hex, ota_target_t target, uint32_t version,
                     const uint8_t *sig, size_t sig_len);
/* The last begin's signature check: fw_sign_result_name() words ("none", "ok", ...). */
const char *ota_sig_result(void);
/* key_id (16 hex) of the last begin's manifest, "" when it had none or an unreadable one. */
const char *ota_sig_key_id(void);
/* Decode a base64url manifest as the transports carry it. Returns its length (128 when valid
   base64url of the right size), 0 for an empty string, -1 when it cannot be decoded. */
int ota_sig_decode(const char *b64, uint8_t out[128]);
/* ---- session owner ----------------------------------------------------------------------
   One staging area, three transports: the cloud (ota.* frames and cloud JSON commands), the USB
   console (upload-*) and the LAN (ota_* JSON). The session belongs to the transport that began
   it. Another owner's begin is refused with the holder in the message, its data/end/commit are
   refused without touching the session, and only its own refusals put the session in ERROR.
   Within the LAN the session belongs to one connection while it is open; once it closes, the
   next LAN connection adopts the session and carries on (clients that open a connection per
   command). A session that made no progress for OTA_TAKEOVER_IDLE_MS counts as abandoned: any
   transport may begin over it or abort it (the server's "abort" button clears a forgotten
   LAN-staged image that way). A closed LAN connection alone does not let another transport in. The calls without an owner (ota_begin_signed, ota_data,
   ...) skip these checks; the transports use the owned ones. */
typedef int ota_owner_t;
#define OTA_OWNER_NONE        0
#define OTA_OWNER_CLOUD       1
#define OTA_OWNER_USB         2
#define OTA_OWNER_LAN(conn)   (16 + (conn))
#define OTA_TAKEOVER_IDLE_MS  30000u

ota_owner_t ota_owner(void);
/* "cloud", "usb", "lan:<conn>" ("" when none), for the JSON replies. */
const char *ota_owner_tag(ota_owner_t who, char *buf, size_t cap);
/* NULL if `who` may send data/end/commit for the session (none active, its own, or a LAN
   connection adopting the session of a closed one, which then becomes the owner), else a
   refusal naming the holder ("busy: firmware update from LAN connection 2 is in progress"). */
const char *ota_busy_for(ota_owner_t who);
/* The same for begin and abort, which may also replace an abandoned session. */
const char *ota_busy_replace_for(ota_owner_t who);
int ota_begin_owned(ota_owner_t who, uint32_t size, const char *sha256_hex, ota_target_t target,
                    uint32_t version, const uint8_t *sig, size_t sig_len);
/* ota_begin_owned with the manifest as the transports carry it: base64url, NULL or "" = none. An
   undecodable manifest counts as a malformed one (fw_sign: "format"), not as none. Every
   transport's begin (LAN ota_begin, the cloud ota.begin frame, the console upload-begin) goes
   through here. */
int ota_begin_owned_b64(ota_owner_t who, uint32_t size, const char *sha256_hex, ota_target_t target,
                        uint32_t version, const char *sig_b64);
/* The same with where the begin came from: external_lan = Ethernet or Wi-Fi (not the USB network
   adapter, the console or the cloud). From there a code image needs a good signature whatever the
   signature policy (fw_sign.h, pod_policy.h; firmware 3.10.7+, and 4.0.0 always requires one). */
int ota_begin_owned_from(ota_owner_t who, bool external_lan, uint32_t size, const char *sha256_hex,
                         ota_target_t target, uint32_t version, const uint8_t *sig, size_t sig_len);
int ota_begin_owned_b64_from(ota_owner_t who, bool external_lan, uint32_t size, const char *sha256_hex,
                             ota_target_t target, uint32_t version, const char *sig_b64);
/* Called by ota_commit for firmware before it flashes: a signed image with FW_SIG_FLAG_FLOOR
   raises the rollback floor to its release. */
void ota_floor_on_commit(void);
int ota_data_by(ota_owner_t who, uint32_t offset, const uint8_t *buf, uint32_t len);
int ota_end_by(ota_owner_t who);
/* 0 = aborted; -1 = refused (another owner's live session; ota_busy_replace_for says why). */
int ota_abort_by(ota_owner_t who);
/* Refuse something `who` asked for without disturbing another owner's session: when the session
   is `who`'s own (or none/abandoned) it goes to ERROR with `why` as before; otherwise the refusal
   is only shown to `who` (ota_view_for), which is how the cloud learns a begin was refused. */
void ota_refuse_for(ota_owner_t who, const char *why);
/* `who` went away (a LAN connection closed): the next LAN connection may adopt its session. */
void ota_owner_gone(ota_owner_t who);

/* What `who` should see in a status report: the session, or the refusal it was last given. */
typedef struct {
    ota_state_t state;
    uint32_t    received, size;
    const char *error;
    uint32_t    refusals;   /* changes with every explicit refusal (a begin, abort or commit): a
                               status report is due even when state and error read as before */
} ota_view_t;
void ota_view_for(ota_owner_t who, ota_view_t *out);
const char *ota_state_name(ota_state_t st);
/* Store the verified, signed firmware image with its manifest in W25Q slot `blob` (BLOB_FW or
   BLOB_FW_B) for the loader. 0 = stored; otherwise the error is set. */
int ota_store_fw_slot(int blob);
/* True when the firmware runs above the loader (fw_boot.c; a weak false otherwise): ota_end then
   refuses a firmware image whose app part is not layout 3 (fw_image.h). */
bool ota_loader_present(void);
/* The sha256 the staged image was verified against. */
const uint8_t *ota_expected_sha256(void);

/* Stage `len` bytes at image `offset` into PSRAM.  Offsets may arrive in order or
   with gaps re-sent; the received-byte high-water is tracked.  Returns 0, <0 on
   error / out of range / not begun. */
int ota_data(uint32_t offset, const uint8_t *buf, uint32_t len);

/* Finish: require the full size received, read the staged image back from PSRAM,
   compute its SHA-256 and compare to the expected digest.  On match -> state
   becomes OTA_VERIFIED and returns 0; on mismatch -> OTA_ERROR, returns <0. */
int ota_end(void);

/* Commit a VERIFIED image.  Firmware: store it in the free W25Q firmware slot, mark it pending
   for the loader and reset; does NOT return on success (refused while the running firmware is
   still on trial, or without a loader).  A blob: write it to its W25Q slot (ota_install_blob), return 0.
   Returns <0 if no verified image is staged or the write failed. */
int ota_commit(void);
/* The blob half of ota_commit: copy the verified staged blob into its slot, state -> installed.
   Calls blob_store_on_installed() so the pod can put the new blob to use. Target "tls" goes to
   ota_install_staged_config instead (internal flash, not a W25Q slot). */
int ota_install_blob(void);

/* The esp target is not kept on the pod: ota_install_blob hands the verified, staged image to
 * ota_apply_esp_staged (the ESP32-C3 updater, c3_update.c), which writes it into the C3 from the
 * PSRAM staging area in the background, and the session stays OTA_APPLYING until the updater
 * calls ota_apply_finished. A weak default refuses (host builds without the updater).
 * 0 = started; otherwise `why` says what refused it. */
int  ota_apply_esp_staged(uint32_t size, uint32_t version, const uint8_t sha256[32],
                          char *why, size_t cap);
/* The updater is done: ok -> OTA_INSTALLED; else OTA_ERROR with `why`. No-op unless applying. */
void ota_apply_finished(bool ok, const char *why);
/* What a call made while applying is told. */
#define OTA_BUSY_APPLYING "busy: the ESP32-C3 is being flashed (about 2 minutes); try again when it ends"
/* Install a verified configuration upload that does not live in a W25Q slot (target "tls":
   lan_tls.c reads it with ota_read_staged). 0 = installed, else -1 with why filled. Weak default
   refuses, so the host tests link without lan_tls. */
int ota_install_staged_config(ota_target_t t, uint32_t size, char *why, size_t cap);
/* Re-hash the staged image with the PSRAM bus ALREADY held by the caller (ota_commit, right
   before it goes RAM-resident): 0 = still the verified image, -1 = changed or unreadable. */
int ota_reverify_held(void);

/* Abandon a staging session that has received nothing for too long, so an interrupted push
   cannot pin the device in OTA_RECEIVING (holding the PSRAM claim and the cloud client's long
   OTA idle budget) until someone sends an explicit ota_abort. Call periodically from the task
   that owns OTA; cheap and a no-op unless a stalled session is actually present. */
void ota_watchdog(uint32_t now_ms);

/* {"cmd":"ota_selftest"}: check the loader's install path without installing anything: the loader
   is below the app, the boot log reads, the W25Q can hold both firmware slots (fw_boot_selftest).
   0 = pass. */
int ota_commit_selftest(void);

/* Read staged bytes (takes the PSRAM bus). 0 = ok. For checks of a configuration blob. */
int ota_read_staged(uint32_t off, uint8_t *buf, uint32_t n);
/* Check a staged configuration blob before it is accepted (weak default: fine). 0 = fine, else
   `why` says what is wrong. */
int ota_validate_staged(ota_target_t t, uint32_t size, char *why, size_t cap);

/* Abort and free the staging state. */
void ota_abort(void);

/* Current state + progress (received bytes / expected size) for status frames. */
ota_state_t ota_get_state(void);
uint32_t    ota_received(void);
uint32_t    ota_size(void);
const char *ota_state_str(void);
/* Last error string (empty if none). */
const char *ota_error(void);
/* Set the session's error text (ota_commit.c: a refused firmware install). */
void ota_set_error(const char *e);

#endif /* OTA_H */
