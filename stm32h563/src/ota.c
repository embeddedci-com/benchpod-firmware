#include "ota.h"
#include "bp_errors.h"
#include "psram.h"
#include "signal_engine.h"   /* quiesce the gateware PSRAM masters for the whole OTA session */
#include "flash_layout.h"
#include "fw_info.h"
#include "fw_image.h"          /* the loader-era layout an update must have */
#include "bp_json.h"          /* bp_hex_nibble */
#include "blob_store.h"
#include "w25q.h"
#include "fw_sign.h"
#include "b64url.h"
#include "psram_regions.h"   /* staging lands on the LA capture region */
#include "lan_tls.h"         /* LAN_TLS_UPLOAD_MAX: the "tls" target's size limit */

#include "mbedtls/sha256.h"
#include <stdbool.h>
#include "FreeRTOS.h"

#include <string.h>
#include <stdio.h>
#include "bp_log.h"

/* Staging base in PSRAM.  The 8 MB PSRAM dwarfs a <=2 MB image; OTA is exclusive
   with captures (the command handler refuses ota_begin while a heavy op is in
   flight), so reusing offset 0 is safe. */
#define OTA_PSRAM_BASE   0u
/* Read-back / hashing chunk (also the commit copy granularity by sector). */
#define OTA_CHUNK        4096u

static ota_state_t s_state = OTA_IDLE;
static uint32_t    s_size;                 /* expected image size          */
static uint32_t    s_received;             /* high-water extent staged     */
static uint8_t     s_expect[32];           /* expected SHA-256             */
static ota_target_t s_target = OTA_TARGET_FIRMWARE;
static uint32_t    s_version;              /* gateware version of a blob   */
static char        s_err[64];
static fw_sig_result_t s_sig = FW_SIG_NONE;  /* last begin's signature check */
static uint32_t    s_sig_release;          /* its manifest's release and flags (rollback floor) */
static uint8_t     s_sig_flags;
static char        s_sig_key[2 * FW_SIGN_KEY_ID_LEN + 1];
static uint32_t    s_wd_seen;              /* s_received at the last watchdog mark */
static uint32_t    s_wd_mark_ms;           /* caller clock at that mark            */

/* How long a RECEIVING session may go with no new bytes before we abandon it.
   Longer than the server's own 60 s stall timeout, so the server reports the failure first and
   this is purely the device cleaning up after it. */
#define OTA_STAGE_IDLE_MS  120000u
/* A verified image waits this long for its commit. The pod counts as busy meanwhile (captures
   refuse), so a dry run or a lost ota.commit used to keep it busy until a reboot. */
#define OTA_VERIFIED_HOLD_MS  600000u
static uint32_t    s_verified_mark_ms;     /* caller clock when VERIFIED was first seen, 0 = not */

/* Session owner (ota.h). The clock is the one ota_watchdog is fed, so this file stays HAL-free. */
static ota_owner_t s_owner = OTA_OWNER_NONE;
static bool        s_orphan;               /* the owning LAN connection closed: the next one adopts */
static uint32_t    s_clock_ms;             /* last ota_watchdog clock                          */
static uint32_t    s_activity_ms;          /* s_clock_ms at the session's last begin/data/end  */
static ota_owner_t s_ref_owner = OTA_OWNER_NONE;   /* last refusal shown only to this owner   */
static char        s_ref_err[96];
static uint32_t    s_ref_seq;              /* bumped per explicit refusal (ota_view_t.refusals) */
static const char *s_apply_refusal;        /* set when a call came in while APPLYING            */

static int parse_sha256_hex(const char *hex, uint8_t out[32]) {
    if (!hex) return -1;
    for (int i = 0; i < 32; i++) {
        int hi = bp_hex_nibble(hex[i * 2]);
        int lo = bp_hex_nibble(hex[i * 2 + 1]);
        if (hi < 0 || lo < 0) return -1;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return hex[64] == '\0' ? 0 : -1;   /* exactly 64 hex chars */
}

uint32_t ota_max_size(void) {
    return flash_layout_store_off(FLASH_LAYOUT_STORE_BASE);
}

static const char *const k_target_names[] = { "firmware", "gw0", "gw1", "esp", "ca", "tls", "bridge", "gw2",
                                               "-", "xip", "xip_prog", "xip_seq" };

/* Targets this build takes: the Wi-Fi bridge's image only with BENCHPOD_WIFI_BRIDGE. */
static bool target_known(ota_target_t t) {
    if (t == OTA_TARGET_GW2) return true;
    if (t == OTA_TARGET_XIP) return blob_listed(BLOB_XIP);
    if (t == OTA_TARGET_XIP_PROG) return blob_listed(BLOB_XIP_PROG);
    if (t == OTA_TARGET_XIP_SEQ) return blob_listed(BLOB_XIP_SEQ);
#if defined(BENCHPOD_WIFI_BRIDGE)
    return (unsigned)t <= OTA_TARGET_BRIDGE;
#else
    return (unsigned)t <= OTA_TARGET_TLS;
#endif
}

int ota_target_from_name(const char *name) {
    if (!name || !name[0]) return OTA_TARGET_FIRMWARE;
    for (int i = 0; i < (int)(sizeof(k_target_names) / sizeof(k_target_names[0])); i++)
        if (strcmp(name, k_target_names[i]) == 0) return target_known((ota_target_t)i) ? i : -1;
    return -1;
}

const char *ota_target_name(ota_target_t t) {
    return (unsigned)t < sizeof(k_target_names) / sizeof(k_target_names[0]) ? k_target_names[t] : "?";
}

ota_target_t ota_target(void) { return s_target; }

/* The blob slot a target writes (only for a blob target). */
static blob_id_t target_blob(ota_target_t t) {
    if (t == OTA_TARGET_BRIDGE) return BLOB_BRIDGE;
    if (t == OTA_TARGET_GW2) return BLOB_GW2;
    if (t == OTA_TARGET_XIP) return BLOB_XIP;
    if (t == OTA_TARGET_XIP_PROG) return BLOB_XIP_PROG;
    if (t == OTA_TARGET_XIP_SEQ) return BLOB_XIP_SEQ;
    return t == OTA_TARGET_CA ? BLOB_CA : (blob_id_t)(t - OTA_TARGET_GW0);
}

/* The manifest of the bridge or firmware image being received: kept with it in its W25Q slot,
   where the bridge, or the loader (docs/design/ota-fallback.md), checks it again. */
static uint8_t s_sig_copy[FW_SIGN_MANIFEST_LEN];
/* A format 2 head came with the begin: the client sends the LMS part (FW_SIGN_PQ_TAIL_LEN bytes)
   right after the image, staged at OTA_PSRAM_BASE + s_size, and ota_end checks it. */
static bool s_pq;

static uint32_t staged_len(void) { return s_size + (s_pq ? FW_SIGN_PQ_TAIL_LEN : 0u); }

/* A configuration blob must make sense before it is installed (the company CA must parse);
   cloud_extras.c provides the check on the pod, the host tests take this default. 0 = fine. */
__attribute__((weak)) int ota_validate_staged(ota_target_t t, uint32_t size, char *why, size_t cap) {
    (void)t; (void)size; (void)why; (void)cap;
    return 0;
}

static uint32_t target_max_size(ota_target_t t) {
    if (t == OTA_TARGET_TLS) return LAN_TLS_UPLOAD_MAX;
    return t == OTA_TARGET_FIRMWARE ? ota_max_size() : blob_slot_capacity(target_blob(t));
}

/* Configuration an admin installs (company CA, LAN TLS certificate): not code, so no signature,
   and it must make sense before it is accepted (ota_validate_staged). */
static bool target_is_config(ota_target_t t) { return t == OTA_TARGET_CA || t == OTA_TARGET_TLS; }

__attribute__((weak)) int ota_install_staged_config(ota_target_t t, uint32_t size, char *why, size_t cap) {
    (void)t; (void)size;
    snprintf(why, cap, "not supported");
    return -1;
}

static void set_err(const char *e) {
    if (s_state == OTA_APPLYING) {   /* the C3 is being written: no call changes the session */
        s_apply_refusal = OTA_BUSY_APPLYING;
        LOG_W("[ota] refused while the ESP32-C3 is flashed (%s)\n", e ? e : "");
        return;
    }
    strncpy(s_err, e ? e : "", sizeof(s_err) - 1);
    s_err[sizeof(s_err) - 1] = '\0';
    s_state = OTA_ERROR;
    LOG_E("[ota] error: %s\n", s_err);
}

int ota_begin(uint32_t size, const char *sha256_hex) {
    return ota_begin_target(size, sha256_hex, OTA_TARGET_FIRMWARE, 0);
}


int ota_begin_target(uint32_t size, const char *sha256_hex, ota_target_t target, uint32_t version) {
    return ota_begin_signed(size, sha256_hex, target, version, NULL, 0);
}

int ota_begin_signed(uint32_t size, const char *sha256_hex, ota_target_t target, uint32_t version,
                     const uint8_t *sig, size_t sig_len) {
    return ota_begin_owned(OTA_OWNER_NONE, size, sha256_hex, target, version, sig, sig_len);
}

const char *ota_sig_result(void) { return fw_sign_result_name(s_sig); }
const char *ota_sig_key_id(void) { return s_sig_key; }

int ota_sig_decode(const char *b64, uint8_t out[FW_SIGN_MANIFEST_LEN]) {
    if (!b64 || !b64[0]) return 0;
    size_t n = strlen(b64);
    /* 128 bytes are 171 base64url characters without padding (172 with one '='). */
    if (n > 172) return -1;
    uint8_t buf[132];
    size_t got = 0;
    if (b64url_decode(b64, buf, sizeof(buf), &got) != 0 || got != FW_SIGN_MANIFEST_LEN) return -1;
    memcpy(out, buf, FW_SIGN_MANIFEST_LEN);
    return (int)got;
}

/* The rollback floor only goes up when a signed image with FW_SIG_FLAG_FLOOR is committed.
   pod_policy.c persists it; this default (host tests without pod_policy) keeps it in RAM. */
__attribute__((weak)) const char *pod_policy_raise_floor(uint32_t release) {
    if (release > fw_sign_floor()) fw_sign_set_floor(release);
    return NULL;
}

/* Does the signature check let this image in? NULL = yes, else the refusal (63 chars at most:
   it becomes the session's error). external_lan: the begin came over Ethernet or Wi-Fi, not
   the USB network adapter, the console or the cloud. */
static const char *signature_refusal(bool external_lan, char *e, size_t cap) {
    const char *res = fw_sign_result_name(s_sig);
    if (s_target == OTA_TARGET_BRIDGE || s_target == OTA_TARGET_ESP) {
        /* The bridge refuses an update without a good manifest whatever our policy, so do not
           store one. The C3 image sees the Wi-Fi password and every Wi-Fi frame: same rule
           (security review 2026-11, M6). */
        if (s_sig == FW_SIG_OK) return NULL;
        snprintf(e, cap, "signature: %s (%s images must be signed)", res, ota_target_name(s_target));
        return e;
    }
    if (!fw_sign_accept(s_sig, fw_sign_policy())) {
        snprintf(e, cap, "signature: %s", res);
        return e;
    }
    /* The LAN API has no client authentication: from Ethernet or Wi-Fi only a good signature,
       whatever the policy (H3; firmware 4.0.0 runs "required" anyway, and the 3.10.x lan_unsigned
       way around this is gone). */
    if (external_lan && s_sig != FW_SIG_OK) {
        snprintf(e, cap, "signature: %s (LAN needs a signed image; use USB)", res);
        return e;
    }
    /* Rollback floor (M7): a signed firmware image older than the floor. Unsigned images carry
       no trustworthy version; the policy above decides about them. */
    if (s_sig == FW_SIG_OK && s_target == OTA_TARGET_FIRMWARE && s_sig_release < fw_sign_floor()) {
        char a[16], b[16];
        snprintf(e, cap, "rollback: %s is below this pod's floor %s",
                 fw_sign_release_str(s_sig_release, a, sizeof(a)), fw_sign_release_str(fw_sign_floor(), b, sizeof(b)));
        return e;
    }
    return NULL;
}

/* Check the manifest that came with the image and keep the result for the status replies.
   0 = the policy lets it in, -1 = refused (error set). */
static int check_signature(const uint8_t *sig, size_t sig_len, const uint8_t expect[32], bool external_lan) {
    fw_sig_manifest_t m;
    memset(&m, 0, sizeof(m));
    s_sig = fw_sign_check_head(sig, sig_len, (uint8_t)s_target, s_size, expect, &m);
    s_pq = s_sig == FW_SIG_OK && m.format == 2u;
    s_sig_release = m.release;
    s_sig_flags = m.flags;
    s_sig_key[0] = '\0';
    if (s_sig != FW_SIG_NONE && s_sig != FW_SIG_FORMAT)
        for (unsigned i = 0; i < FW_SIGN_KEY_ID_LEN; i++)
            snprintf(s_sig_key + 2 * i, 3, "%02x", m.key_id[i]);
    LOG_I("[ota] signature: %s%s%s%s (policy %s%s)\n", fw_sign_result_name(s_sig),
          s_sig_key[0] ? ", key " : "", s_sig_key, s_pq ? ", format 2: LMS part after the image" : "",
          fw_sign_policy_name(fw_sign_policy()), external_lan ? ", from the LAN" : "");
    char e[64];
    const char *why = signature_refusal(external_lan, e, sizeof(e));
    if (why && s_sig == FW_SIG_FORMAT && fw_sign_require_pq() && sig && sig_len >= 6u && sig[4] == 1u &&
        sig[5] == 0u)   /* sig_lock latched format 2 (fw_boot.h) */
        why = "signature: format (this pod requires format 2: send the .sig2)";
    if (!why && s_pq && s_target == OTA_TARGET_BRIDGE)   /* the bridge checks format 1 itself */
        why = "signature: format (the bridge takes format 1 manifests)";
    if (!why) {
        if (s_sig == FW_SIG_OK) memcpy(s_sig_copy, sig, FW_SIGN_MANIFEST_LEN);
        return 0;
    }
    s_pq = false;
    set_err(why);
    return -1;
}

void ota_floor_on_commit(void) {
    if (s_target != OTA_TARGET_FIRMWARE || s_sig != FW_SIG_OK || !(s_sig_flags & FW_SIG_FLAG_FLOOR)) return;
    const char *why = pod_policy_raise_floor(s_sig_release);
    if (why) LOG_W("[ota] rollback floor not raised: %s\n", why);
}

static int begin_signed(uint32_t size, const char *sha256_hex, ota_target_t target, uint32_t version,
                        const uint8_t *sig, size_t sig_len, bool external_lan) {
    if (s_state == OTA_APPLYING) { set_err("begin"); return -1; }   /* touches nothing */
    s_sig = FW_SIG_NONE;
    s_sig_key[0] = '\0';
    s_pq = false;
    if (!target_known(target)) { set_err("bad target"); return -1; }
    if (target == OTA_TARGET_ESP && !blob_listed(BLOB_ESP)) {
        set_err("this BenchPod has no ESP32-C3: it takes no esp image");
        return -1;
    }
    s_target  = target;
    s_version = version;
    if (size == 0 || size > target_max_size(target)) { set_err("bad size"); return -1; }
    uint8_t expect[32];
    if (parse_sha256_hex(sha256_hex, expect) != 0) { set_err("bad sha256"); return -1; }
    if (target == OTA_TARGET_XIP || target == OTA_TARGET_XIP_PROG || target == OTA_TARGET_XIP_SEQ) {
        /* The code in the slot runs against this firmware's addresses: only its own image fits. */
        const blob_manifest_t *want = blob_manifest(target_blob(target));
        if (!want || want->len == 0 || want->len != size || memcmp(want->sha256, expect, 32) != 0) {
            set_err(target == OTA_TARGET_XIP ? "this xip image was not built with this firmware"
                    : target == OTA_TARGET_XIP_PROG ? "this xip_prog image was not built with this firmware"
                                                    : "this xip_seq image was not built with this firmware");
            return -1;
        }
    }
    s_size = size;
    /* Signatures cover code (firmware, gateware, the C3 image); the company CA is configuration
       an admin installs, so it is neither checked nor refused by the signature policy. */
    if (!target_is_config(target) && check_signature(sig, sig_len, expect, external_lan) != 0) return -1;
    memcpy(s_expect, expect, 32);
    s_size     = size;
    s_received = 0;
    s_err[0]   = '\0';
    s_state    = OTA_RECEIVING;
    s_wd_seen = 0;
    s_wd_mark_ms = 0;
    s_verified_mark_ms = 0;   /* each staged image gets its own commit window */
    /* Stop the gateware PSRAM masters for the whole OTA session: every stage/verify chunk grabs
       the shared bus (psram_bus_acquire), and a live DAC replay/reader mid-burst would contend
       and wedge the PSRAM.  Firmware OTA reboots the device anyway, so stopping a running DAC
       here is the correct behaviour.  ota_commit() re-quiesces as a brick-critical backstop. */
    signal_engine_quiesce_psram_masters();
    LOG_I("[ota] begin: %s, %lu bytes\n", ota_target_name(target), (unsigned long)size);
    return 0;
}

int ota_data(uint32_t offset, const uint8_t *buf, uint32_t len) {
    if (s_state != OTA_RECEIVING) { set_err("not receiving"); return -1; }
    s_activity_ms = s_clock_ms;
    if (len == 0) return 0;
    uint32_t total = staged_len();   /* a format 2 manifest's LMS part follows the image */
    if (offset > total || len > total - offset) { set_err("chunk out of range"); return -1; }

    psram_regions_dirty(OTA_PSRAM_BASE + offset, len, "a firmware update staged into PSRAM");
    psram_bus_acquire();
    int rc = psram_write(OTA_PSRAM_BASE + offset, buf, len);
    psram_bus_release();
    if (rc != 0) { set_err("psram write failed"); return -1; }

    uint32_t end = offset + len;
    if (end > s_received) s_received = end;
    return 0;
}

/* SHA-256 of the staged image == the expected one?  0 = match, 1 = mismatch, -1 = read error.
   held: the caller already owns the PSRAM bus (ota_commit); otherwise it is taken per chunk. */
static int staged_hash_check(bool held) {
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);   /* 0 = SHA-256 (not 224) */

    static uint8_t chunk[OTA_CHUNK];   /* worker task, single-threaded */
    uint32_t off = 0;
    int rc = 0;
    while (off < s_size) {
        uint32_t n = s_size - off;
        if (n > OTA_CHUNK) n = OTA_CHUNK;
        if (!held) psram_bus_acquire();
        rc = psram_read(OTA_PSRAM_BASE + off, chunk, n);
        if (!held) psram_bus_release();
        if (rc != 0) { set_err("psram read failed"); mbedtls_sha256_free(&ctx); return -1; }
        mbedtls_sha256_update(&ctx, chunk, n);
        off += n;
    }
    uint8_t got[32];
    mbedtls_sha256_finish(&ctx, got);
    mbedtls_sha256_free(&ctx);
    return memcmp(got, s_expect, 32) != 0 ? 1 : 0;
}

/* Does the staged image fit this pod's flash?  Its fw_info block (fw_info.h) says the smallest
   flash it was built for; an image without one is from before the 1 MB part and needs 2 MB.
   0 = fits, -1 = refused (error set). */
static int staged_fits_this_flash(void) {
    uint8_t info[sizeof(fw_info_t)];
    size_t n = 0;
    if (s_size >= FW_INFO_OFFSET + sizeof(info)) {
        psram_bus_acquire();
        int rc = psram_read(OTA_PSRAM_BASE + FW_INFO_OFFSET, info, sizeof(info));
        psram_bus_release();
        if (rc != 0) { set_err("psram read failed"); return -1; }
        n = sizeof(info);
    }
    uint32_t need_kb = fw_info_required_kb(n ? info : NULL, n);
    uint32_t have_kb = flash_layout_size() / 1024u;
    if (need_kb > have_kb) {
        char e[64];
        snprintf(e, sizeof(e), "image needs %lu KB flash, this pod has %lu KB",
                 (unsigned long)need_kb, (unsigned long)have_kb);
        set_err(e);
        return -1;
    }
    return 0;
}

/* A "required" pod must not install firmware that cannot refuse unsigned updates (fw_info.h
   FW_INFO_FLAG_ENFORCES_SIG), or one update would turn the check off. 0 = fine, -1 = refused. */
static int staged_keeps_enforcement(void) {
    if (fw_sign_policy() != FW_SIG_POLICY_REQUIRED) return 0;
    uint8_t info[sizeof(fw_info_t)];
    size_t n = 0;
    if (s_size >= FW_INFO_OFFSET + sizeof(info)) {
        psram_bus_acquire();
        int rc = psram_read(OTA_PSRAM_BASE + FW_INFO_OFFSET, info, sizeof(info));
        psram_bus_release();
        if (rc != 0) { set_err("psram read failed"); return -1; }
        n = sizeof(info);
    }
    if (fw_info_flags(n ? info : NULL, n) & FW_INFO_FLAG_ENFORCES_SIG) return 0;
    set_err("image cannot enforce signatures (policy required)");
    return -1;
}

/* Whether this firmware runs above the loader (fw_boot.c). The host tests set it themselves. */
__attribute__((weak)) bool ota_loader_present(void) { return false; }

/* The loader installs only the app part of a release file, at FW_IMAGE_APP_OFF (fw_image.h): an
   image from before the loader (layout 2, linked at 0x08000000) would land there as garbage. Going
   back below the loader is a DFU job. 0 = fine, -1 = refused. */
static int staged_has_loader_app(void) {
    uint8_t info[sizeof(fw_info_t)];
    if (s_size > FW_IMAGE_APP_OFF + FW_IMAGE_APP_MAX) {
        set_err("image is larger than the app area");
        return -1;
    }
    if (s_size < FW_IMAGE_APP_OFF + FW_INFO_OFFSET + sizeof(info)) {
        set_err("image has no boot loader layout (older than this firmware: install it by DFU)");
        return -1;
    }
    psram_bus_acquire();
    int rc = psram_read(OTA_PSRAM_BASE + FW_IMAGE_APP_OFF + FW_INFO_OFFSET, info, sizeof(info));
    psram_bus_release();
    if (rc != 0) { set_err("psram read failed"); return -1; }
    fw_info_t fi;
    memcpy(&fi, info, sizeof(fi));
    if (fi.magic != FW_INFO_MAGIC || fi.layout != FW_IMAGE_LAYOUT) {
        set_err("image has no boot loader layout (older than this firmware: install it by DFU)");
        return -1;
    }
    return 0;
}

int ota_read_staged(uint32_t off, uint8_t *buf, uint32_t n) {
    psram_bus_acquire();
    int rc = psram_read(OTA_PSRAM_BASE + off, buf, n);
    psram_bus_release();
    return rc;
}

/* The whole format 2 manifest: the head from the begin, the LMS part staged after the image. A
   FreeRTOS allocation (the C library heap cannot fit this manifest) the caller releases, or NULL (error set). */
static uint8_t *staged_manifest2(bool held) {
    uint8_t *m = pvPortMalloc(FW_SIGN_MANIFEST2_LEN);
    if (!m) { set_err("out of memory"); return NULL; }
    memcpy(m, s_sig_copy, FW_SIGN_MANIFEST_LEN);
    if (!held) psram_bus_acquire();
    int rc = psram_read(OTA_PSRAM_BASE + s_size, m + FW_SIGN_MANIFEST_LEN, FW_SIGN_PQ_TAIL_LEN);
    if (!held) psram_bus_release();
    if (rc != 0) { vPortFree(m); set_err("psram read failed"); return NULL; }
    return m;
}

/* Format 2: both signatures over the whole manifest (fw_sign_check). 0 = good. */
static int pq_check(uint8_t **verified) {
    uint8_t *m = staged_manifest2(false);
    if (!m) return -1;
    fw_sig_result_t r = fw_sign_check(m, FW_SIGN_MANIFEST2_LEN, (uint8_t)s_target, s_size, s_expect, NULL);
    /* Store the exact bytes we checked, without a second PSRAM read. */
    if (verified && r == FW_SIG_OK) *verified = m;
    else vPortFree(m);
    s_sig = r;
    if (r == FW_SIG_OK) return 0;
    char e[64];
    snprintf(e, sizeof(e), "signature: %s (the post-quantum part)", fw_sign_result_name(r));
    set_err(e);
    return -1;
}

int ota_end(void) {
    if (s_state != OTA_RECEIVING) { set_err("not receiving"); return -1; }
    if (s_received < staged_len()) {
        set_err(s_received >= s_size ? "incomplete image: format 2 LMS part missing"
                                     : "incomplete image");
        return -1;
    }
    int rc = staged_hash_check(false);
    if (rc < 0) return -1;
    if (rc > 0) { set_err("sha256 mismatch"); return -1; }
    if (s_pq && pq_check(NULL) != 0) return -1;
    if (s_target == OTA_TARGET_FIRMWARE && staged_fits_this_flash() != 0) return -1;
    if (s_target == OTA_TARGET_FIRMWARE && staged_keeps_enforcement() != 0) return -1;
    if (s_target == OTA_TARGET_FIRMWARE && ota_loader_present() && staged_has_loader_app() != 0) return -1;
    if (target_is_config(s_target)) {
        char why[80] = "";
        if (ota_validate_staged(s_target, s_size, why, sizeof(why)) != 0) { set_err(why[0] ? why : "invalid"); return -1; }
    }
    s_state = OTA_VERIFIED;
    LOG_I("[ota] verified: sha256 OK, %lu bytes staged\n", (unsigned long)s_size);
    return 0;
}

int ota_reverify_held(void) {
    if (s_state != OTA_VERIFIED) return -1;
    int rc = staged_hash_check(true);
    if (rc > 0) set_err("staged image changed after verify (sha256 mismatch)");
    return rc == 0 ? 0 : -1;
}

void ota_abort(void) {
    if (s_state == OTA_APPLYING) { set_err("abort"); return; }   /* a C3 write cannot be undone */
    s_owner    = OTA_OWNER_NONE;
    s_orphan   = false;
    s_state    = OTA_IDLE;
    s_target   = OTA_TARGET_FIRMWARE;
    s_size     = 0;
    s_received = 0;
    s_pq       = false;
    s_err[0]   = '\0';
    LOG_I("[ota] aborted\n");
}

ota_state_t ota_get_state(void) { return s_state; }
/* Abandon a staging session that has stopped receiving.
 *
 * Without this the pod sits in OTA_RECEIVING FOREVER after an interrupted push — measured: an
 * ota_begin with no data left it "receiving" indefinitely, and only an explicit ota_abort ever
 * cleared it. That is what made a wedged transfer leave the pod DEGRADED rather than merely
 * failing one job: while an OTA is nominally in flight the cloud client uses its own
 * OTA_IDLE_TIMEOUT_MS budget (once longer than the normal one), and the staging claim keeps the
 * PSRAM path occupied. The next command or update then fails against a
 * device that is still "offline", which reads as the pod being broken long after the transfer
 * that broke it.
 *
 * `now_ms` is supplied by the caller (HAL_GetTick on target) rather than read here, so this file
 * stays free of any HAL dependency and builds natively for the host tests — which also lets the
 * watchdog be driven with a synthetic clock instead of waiting out real minutes.
 *
 * Call it from the task that owns OTA + PSRAM, on every pass, so it runs whatever the cloud link
 * is doing — including while it is down, which is exactly when it is needed. */
void ota_watchdog(uint32_t now_ms) {
    s_clock_ms = now_ms;
    if (s_state == OTA_VERIFIED) {
        if (s_verified_mark_ms == 0) { s_verified_mark_ms = now_ms ? now_ms : 1; return; }
        if ((uint32_t)(now_ms - s_verified_mark_ms) < OTA_VERIFIED_HOLD_MS) return;
        LOG_W("[ota] dropping a verified image never committed after %u ms\n",
              (unsigned)OTA_VERIFIED_HOLD_MS);
        ota_abort();
        return;
    }
    s_verified_mark_ms = 0;
    if (s_state != OTA_RECEIVING) {
        s_wd_mark_ms = now_ms;
        return;
    }
    if (s_received != s_wd_seen || s_wd_mark_ms == 0) {   /* progress: re-arm */
        s_wd_seen    = s_received;
        s_wd_mark_ms = now_ms ? now_ms : 1;
        return;
    }
    if ((uint32_t)(now_ms - s_wd_mark_ms) < OTA_STAGE_IDLE_MS) return;
    LOG_W("[ota] abandoning stalled staging after %u ms with no data (%lu/%lu bytes)\n",
          (unsigned)OTA_STAGE_IDLE_MS, (unsigned long)s_received, (unsigned long)s_size);
    ota_abort();
}

uint32_t    ota_received(void)  { return s_received; }
uint32_t    ota_size(void)      { return s_size; }
void ota_set_error(const char *e) { set_err(e); }
const char *ota_error(void)     { return s_state == OTA_APPLYING && s_apply_refusal ? s_apply_refusal : s_err; }

const char *ota_state_str(void) { return ota_state_name(s_state); }

const char *ota_state_name(ota_state_t st) {
    switch (st) {
        case OTA_IDLE:      return "idle";
        case OTA_RECEIVING: return "receiving";
        case OTA_VERIFIED:  return "verified";
        case OTA_ERROR:     return "error";
        case OTA_INSTALLED: return "installed";
        case OTA_APPLYING:  return "applying";
        default:            return "unknown";
    }
}

/* ---- session owner (ota.h) ---------------------------------------------------------------- */

static bool session_active(void) {
    return s_state == OTA_RECEIVING || s_state == OTA_VERIFIED || s_state == OTA_APPLYING;
}

static bool is_lan(ota_owner_t who) { return who >= OTA_OWNER_LAN(0); }

/* The LAN owner's connection closed and `who` is another LAN connection: it carries on with the
   session (clients that open one connection per command, like the hwe2e suite, do exactly this). */
static bool may_adopt(ota_owner_t who) {
    return s_orphan && is_lan(who) && is_lan(s_owner);
}

static bool may_act(ota_owner_t who) {
    return !session_active() || s_owner == OTA_OWNER_NONE || s_owner == who || may_adopt(who);
}

/* No progress for OTA_TAKEOVER_IDLE_MS. A closed LAN connection alone does not count: a cloud
   begin must not steal a LAN upload between two per-command connections. */
static bool abandoned(void) {
    return (uint32_t)(s_clock_ms - s_activity_ms) >= OTA_TAKEOVER_IDLE_MS;
}

/* `who` is allowed to act: a LAN connection adopting its transport's orphaned session becomes
   the owner, so the owner field and later checks name it. */
static void adopt(ota_owner_t who) {
    if (session_active() && s_owner != who && may_adopt(who)) {
        LOG_I("[ota] LAN connection %d takes over the update from closed connection %d\n",
              who - OTA_OWNER_LAN(0), s_owner - OTA_OWNER_LAN(0));
        s_owner = who;
    }
    if (s_owner == who) s_orphan = false;
}

static bool may_replace(ota_owner_t who) {
    return may_act(who) || s_owner == who || abandoned();
}

ota_owner_t ota_owner(void) { return session_active() ? s_owner : OTA_OWNER_NONE; }

const char *ota_owner_tag(ota_owner_t who, char *buf, size_t cap) {
    if (who == OTA_OWNER_CLOUD)    snprintf(buf, cap, "cloud");
    else if (who == OTA_OWNER_USB) snprintf(buf, cap, "usb");
    else if (who >= OTA_OWNER_LAN(0)) snprintf(buf, cap, "lan:%d", who - OTA_OWNER_LAN(0));
    else if (cap) buf[0] = '\0';
    return buf;
}

static const char *holder_name(char *buf, size_t cap) {
    if (s_owner == OTA_OWNER_CLOUD)    snprintf(buf, cap, "the cloud");
    else if (s_owner == OTA_OWNER_USB) snprintf(buf, cap, "the USB console");
    else                               snprintf(buf, cap, "LAN connection %d", s_owner - OTA_OWNER_LAN(0));
    return buf;
}

static const char *busy_msg(void) {
    static char msg[96];
    char who[32];   /* "LAN connection " + an int */
    snprintf(msg, sizeof(msg), "busy: %s update from %s is in progress",
             ota_target_name(s_target), holder_name(who, sizeof(who)));
    /* The console shows the text; JSON sends BP0051 with the target and the holder. */
    return bp_tag_update_in_progress(msg, ota_target_name(s_target), who);
}

const char *ota_busy_for(ota_owner_t who) {
    if (!may_act(who)) return busy_msg();
    adopt(who);
    return NULL;
}

const char *ota_busy_replace_for(ota_owner_t who) {
    return may_replace(who) ? NULL : busy_msg();
}

static void clear_refusal(ota_owner_t who) {
    if (s_ref_owner == who) { s_ref_owner = OTA_OWNER_NONE; s_ref_err[0] = '\0'; }
}

/* fresh: an explicit refusal (a begin, abort or commit) that the owner must hear about even when
   it repeats the last one word for word; data/end refusals of the same session are deduplicated,
   or a refused upload would answer every frame. */
static void refuse(ota_owner_t who, const char *why, bool fresh) {
    if (may_replace(who)) {
        clear_refusal(who);
        if (fresh) s_ref_seq++;   /* the same error twice must still be reported twice */
        set_err(why);
        s_owner  = who;
        s_orphan = false;
        return;
    }
    why = why ? why : "";
    bool same = s_ref_owner == who && strncmp(s_ref_err, why, sizeof(s_ref_err) - 1) == 0;
    if (same && !fresh) return;   /* once per frame burst */
    s_ref_owner = who;
    strncpy(s_ref_err, why, sizeof(s_ref_err) - 1);
    s_ref_err[sizeof(s_ref_err) - 1] = '\0';
    s_ref_seq++;
    LOG_W("[ota] refused: %s\n", s_ref_err);
}

void ota_refuse_for(ota_owner_t who, const char *why) { refuse(who, why, true); }

int ota_begin_owned(ota_owner_t who, uint32_t size, const char *sha256_hex, ota_target_t target,
                    uint32_t version, const uint8_t *sig, size_t sig_len) {
    return ota_begin_owned_from(who, false, size, sha256_hex, target, version, sig, sig_len);
}

int ota_begin_owned_from(ota_owner_t who, bool external_lan, uint32_t size, const char *sha256_hex,
                         ota_target_t target, uint32_t version, const uint8_t *sig, size_t sig_len) {
    if (s_state == OTA_APPLYING) { set_err("begin"); return -1; }   /* not even an abandoned one */
    const char *busy = ota_busy_replace_for(who);
    if (busy) { ota_refuse_for(who, busy); return -1; }
    if (session_active() && s_owner != who && s_owner != OTA_OWNER_NONE)
        LOG_I("[ota] replacing an abandoned session\n");
    clear_refusal(who);
    s_owner  = who;          /* a refused begin below reports its error to this owner */
    s_orphan = false;
    int rc = begin_signed(size, sha256_hex, target, version, sig, sig_len, external_lan);
    s_activity_ms = s_clock_ms;
    return rc;
}

int ota_begin_owned_b64(ota_owner_t who, uint32_t size, const char *sha256_hex, ota_target_t target,
                        uint32_t version, const char *sig_b64) {
    return ota_begin_owned_b64_from(who, false, size, sha256_hex, target, version, sig_b64);
}

int ota_begin_owned_b64_from(ota_owner_t who, bool external_lan, uint32_t size, const char *sha256_hex,
                             ota_target_t target, uint32_t version, const char *sig_b64) {
    uint8_t sig[FW_SIGN_MANIFEST_LEN];
    int sig_len = ota_sig_decode(sig_b64, sig);
    /* 1 byte of an undecodable manifest: fw_sign_check reports it as malformed */
    return ota_begin_owned_from(who, external_lan, size, sha256_hex, target, version, sig,
                                sig_len < 0 ? 1u : (size_t)sig_len);
}

int ota_data_by(ota_owner_t who, uint32_t offset, const uint8_t *buf, uint32_t len) {
    const char *busy = ota_busy_for(who);
    if (busy) { refuse(who, busy, false); return -1; }
    return ota_data(offset, buf, len);
}

int ota_end_by(ota_owner_t who) {
    const char *busy = ota_busy_for(who);
    if (busy) { refuse(who, busy, false); return -1; }
    int rc = ota_end();
    s_activity_ms = s_clock_ms;
    return rc;
}

int ota_abort_by(ota_owner_t who) {
    if (!may_replace(who)) return -1;   /* includes a LAN connection adopting an orphaned session */
    clear_refusal(who);
    ota_abort();
    return 0;
}

void ota_owner_gone(ota_owner_t who) {
    if (session_active() && s_owner == who && is_lan(who)) {
        s_orphan = true;
        LOG_I("[ota] the LAN connection of the %s update closed; the next LAN connection may continue it\n",
              ota_state_str());
    }
}

void ota_view_for(ota_owner_t who, ota_view_t *out) {
    if (who != OTA_OWNER_NONE && s_ref_owner == who) {
        out->state = OTA_ERROR;
        out->received = 0;
        out->size = 0;
        out->error = s_ref_err;
        out->refusals = s_ref_seq;
        return;
    }
    out->refusals = s_ref_seq;
    out->state = s_state;
    out->received = s_received;
    out->size = s_size;
    out->error = ota_error();
}

/* Blob data straight from the staging area; the bus is already held (w25q_open). */
static int staged_src(void *ctx, uint32_t off, uint8_t *buf, uint32_t n) {
    (void)ctx;
    return psram_read(OTA_PSRAM_BASE + off, buf, n);
}

/* No ESP32-C3 updater in this build (host tests that do not provide one). */
__attribute__((weak)) int ota_apply_esp_staged(uint32_t size, uint32_t version, const uint8_t sha256[32],
                                               char *why, size_t cap) {
    (void)size; (void)version; (void)sha256;
    snprintf(why, cap, "no ESP32-C3 updater in this build");
    return -1;
}

void ota_apply_finished(bool ok, const char *why) {
    if (s_state != OTA_APPLYING) return;
    s_apply_refusal = NULL;
    s_activity_ms = s_clock_ms;
    if (ok) {
        s_state = OTA_INSTALLED;
        LOG_I("[ota] installed esp: the ESP32-C3 runs the new image (%lu bytes)\n", (unsigned long)s_size);
        return;
    }
    s_state = OTA_ERROR;   /* so set_err below records the reason */
    set_err(why && why[0] ? why : "ESP32-C3 flash failed");
}

int ota_install_blob(void) {
    if (s_state != OTA_VERIFIED) { set_err("no verified image staged"); return -1; }
    if (s_target == OTA_TARGET_FIRMWARE) { set_err("not a blob"); return -1; }
    if (s_target == OTA_TARGET_ESP) {
        /* Not kept on the pod: written into the C3 straight from the staging area, block by
           block, so the staging must still be what ota_end verified (a capture may have run in
           between: the busy gate only holds them off from here on). */
        int rc = staged_hash_check(false);
        if (rc != 0) {
            set_err(rc > 0 ? "staged image changed after verify (sha256 mismatch)" : "psram read failed");
            return -1;
        }
        char why[64] = "";
        if (ota_apply_esp_staged(s_size, s_version, s_expect, why, sizeof(why)) != 0) {
            set_err(why[0] ? why : "ESP32-C3 flash could not start");
            return -1;
        }
        s_apply_refusal = NULL;
        s_state = OTA_APPLYING;
        LOG_I("[ota] esp: writing the staged image into the ESP32-C3 (%lu bytes)\n", (unsigned long)s_size);
        return 0;
    }
    if (s_target == OTA_TARGET_TLS) {
        char why[80] = "";
        if (ota_install_staged_config(s_target, s_size, why, sizeof(why)) != 0) {
            set_err(why[0] ? why : "install failed");
            return -1;
        }
        s_state = OTA_INSTALLED;
        LOG_I("[ota] installed %s (%lu bytes)\n", ota_target_name(s_target), (unsigned long)s_size);
        return 0;
    }
    blob_id_t id = target_blob(s_target);
    /* The W25Q shares the bus with the PSRAM and the gateware's PSRAM masters: a W25Q session
       quiesces them like every runtime bus grab. blob_store_write hashes what it wrote back against the
       verified digest, so anything that wrote into the staging area since ota_end is caught. */
    w25q_session_open();
    int rc = id == BLOB_BRIDGE   /* the manifest goes with it: the bridge checks it again */
                 ? blob_store_write_ext(id, s_size, s_version, s_expect, staged_src, NULL,
                                        s_sig_copy, sizeof(s_sig_copy))
                 : blob_store_write(id, s_size, s_version, s_expect, staged_src, NULL);
    w25q_session_close();
    if (rc != 0) { set_err("blob write failed"); return -1; }
    s_state = OTA_INSTALLED;
    LOG_I("[ota] installed %s (%lu bytes)\n", blob_name(id), (unsigned long)s_size);
    blob_store_on_installed(id);
    return 0;
}

/* Write the verified firmware image, with its signed manifest, into W25Q slot `blob` (BLOB_FW or
   BLOB_FW_B), where the loader installs it from (docs/design/ota-fallback.md). blob_store_write_ext
   erases the header first and commits last, so a power cut leaves an empty slot, never a
   valid-looking partial one, and it hashes what it wrote back against the verified digest. The
   loader takes signed images only. 0 = stored. */
int ota_store_fw_slot(int blob) {
    if (s_state != OTA_VERIFIED || s_target != OTA_TARGET_FIRMWARE) return -1;
    if (staged_has_loader_app() != 0) return -1;
    if (s_sig != FW_SIG_OK) { set_err("the boot loader installs signed firmware only"); return -1; }
    /* The loader checks the manifest again: format 2 goes whole (head + LMS part), and is checked
       once more here in case the staging area changed since ota_end. */
    uint8_t *m2 = NULL;
    if (s_pq) {
        if (pq_check(&m2) != 0) return -1;
    }
    w25q_session_open();
    int rc = blob_store_write_ext((blob_id_t)blob, s_size, 0u, s_expect, staged_src, NULL,
                                  m2 ? m2 : s_sig_copy, m2 ? FW_SIGN_MANIFEST2_LEN : sizeof(s_sig_copy));
    w25q_session_close();
    if (m2) vPortFree(m2);
    if (rc != 0) set_err("could not write the firmware slot in the W25Q");
    LOG_I("[ota] firmware in the W25Q %s slot: %s\n", blob_name((blob_id_t)blob), rc == 0 ? "stored" : "FAILED");
    return rc;
}

const uint8_t *ota_expected_sha256(void) { return s_expect; }

/* ota_commit() is defined in ota_commit.c. */
