/*
 * fw_boot.c: the app's side of the loader's boot log (see fw_boot.h).
 *
 * The log is a persistence sector (boot_log.h BL_REF_OFF, bank 2, not cached), written and read
 * through flash_compat like every other record. Callers on different tasks (the net task
 * confirms, the hw worker marks an update) are serialised by suspending the scheduler around each
 * read-and-append.
 */
#include "fw_boot.h"
#include "ota.h"
#include "boot_log.h"
#include "boot_guard.h"
#include "blob_store.h"
#include "flash_compat.h"
#include "hardware/flash.h"   /* flash_range_erase / flash_range_program */
#include "fw_image.h"
#include "fw_info.h"
#include "fw_sign.h"
#include "sig_lock_apply.h"
#include "loader_update.h"
#include "loader_update_hw.h"
#include "die_health.h"
#include "qspi_cs.h"
#include "w25q.h"
#include "xip_image.h"
#include "xip_keep.h"
#include "bp_log.h"
#include "mbedtls/sha256.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h5xx_hal.h"

#include <stdio.h>
#include <string.h>

static int rd(void *ctx, uint16_t idx, bl_rec_t *out)
{
    (void)ctx;
    return flash_read_checked(BL_REF_OFF + (uint32_t)idx * BL_REC_SIZE, out, sizeof(*out));
}

static int prog(void *ctx, uint16_t idx, const bl_rec_t *r)
{
    (void)ctx;
    bl_rec_t back;
    flash_range_program(BL_REF_OFF + (uint32_t)idx * BL_REC_SIZE, (const uint8_t *)r, sizeof(*r));
    if (rd(NULL, idx, &back) != 0 || memcmp(&back, r, sizeof(back)) != 0) return -1;
    return 0;
}

static int erase(void *ctx)
{
    (void)ctx;
    flash_range_erase(BL_REF_OFF, BL_SECTOR_BYTES);
    bl_rec_t r;
    if (rd(NULL, 0, &r) != 0 || !bl_rec_erased(&r)) return -1;
    return 0;
}

static const bl_io_t s_io = { NULL, rd, prog, erase, NULL, NULL, NULL };

/* Running above the loader: its fw_info says layout 3 (a pod flashed with an app-only image by
   SWD has none, and then nobody reads the log). */
static bool have_loader(void)
{
#if defined(BENCHPOD_NO_LOADER)
    return false;   /* the EMC test build: the app at 0x08000000, its own fw_info at 0x400 */
#endif
    fw_info_t fi;
    if (flash_read_checked(FW_INFO_OFFSET, &fi, sizeof(fi)) != 0) return false;
    return fi.magic == FW_INFO_MAGIC && fi.layout == FW_IMAGE_LAYOUT;
}

static bl_state_t s_st;
static bool s_loader;
static uint32_t running_len(void);

/* The loader reads the signature policy records (FW_INFO_FLAG_LOADER_POLICY in its block). */
static bool loader_policy(void)
{
    fw_info_t fi;
    if (!s_loader || flash_read_checked(FW_INFO_OFFSET, &fi, sizeof(fi)) != 0) return false;
    return (fi.reserved[0] & FW_INFO_FLAG_LOADER_POLICY) != 0u;
}


static bool s_locked;
static void lock(void)
{
    s_locked = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
    if (s_locked) vTaskSuspendAll();
}
static void unlock(void)
{
    if (s_locked) { s_locked = false; (void)xTaskResumeAll(); }
}

static uint8_t pin_of(GPIO_TypeDef *port, uint16_t pin)
{
    uint8_t idx = (uint8_t)(((uint32_t)port - GPIOA_BASE) / 0x400u);
    uint8_t n = 0;
    while (n < 15u && !(pin & (1u << n))) n++;
    return BL_PIN(idx, n);
}

void fw_boot_init(void)
{
    s_loader = have_loader();
    if (!s_loader) {
        LOG_W("[boot] no loader below the app: updates are refused (install the release file by DFU)\n");
        return;
    }
    bl_replay(rd, NULL, &s_st);
    sig_lock_apply(&s_st);   /* every OTA check from now on */
    if (s_st.policy & BL_POLICY_PQ) LOG_I("[boot] signature policy: format 2 (post-quantum) required\n");
    if (s_st.n_revoked) LOG_I("[boot] %u revoked signing key(s)\n", (unsigned)s_st.n_revoked);
    uint16_t pins = BL_PINS(pin_of(qspi_cs.flash_port, qspi_cs.flash_pin),
                            pin_of(qspi_cs.psram_port, qspi_cs.psram_pin));
    if (bl_app_set_board(&s_io, &s_st, pins) < 0) LOG_W("[boot] could not record the chip-select pins\n");
    LOG_I("[boot] firmware %s (slot %s, attempt %u of %u)\n", bl_state_name(&s_st),
          s_st.trial != BL_NONE ? (s_st.trial ? "fw-b" : "fw") :
          s_st.confirmed != BL_NONE ? (s_st.confirmed ? "fw-b" : "fw") : "-",
          (unsigned)s_st.attempts, (unsigned)BL_MAX_ATTEMPTS);
    if (boot_guard_safe_mode() && s_st.trial != BL_NONE && s_st.confirmed != BL_NONE) {
        if (bl_app_fail(&s_io, &s_st) == 1) {
            LOG_E("[boot] safe mode on a new firmware: rolling back to the previous one\n");
            boot_guard_planned_reset(true);
            HAL_Delay(200);   /* let the log line out */
            NVIC_SystemReset();
        }
    }
}

bool fw_boot_first_trial_boot(void)
{
    if (!have_loader()) return false;
    bl_state_t st;
    bl_replay(rd, NULL, &st);
    return st.trial != BL_NONE && st.attempts <= 1u;   /* the loader counts this boot already */
}

uint32_t fw_boot_build_id(void)
{
    uint32_t len = running_len();
    if (len == 0) return 0;
    const fw_image_trailer_t *t =
        (const fw_image_trailer_t *)(FW_IMAGE_FLASH_BASE + len - sizeof(fw_image_trailer_t));
    return t->crc;
}

void fw_boot_healthy(void)
{
    if (!s_loader || boot_guard_safe_mode()) return;
    lock();
    bl_replay(rd, NULL, &s_st);
    int rc = bl_app_confirm(&s_io, &s_st);
    unlock();
    if (rc == 1) LOG_I("[boot] new firmware confirmed\n");
    else if (rc < 0) LOG_E("[boot] could not confirm the new firmware: the loader will roll it back\n");
}

int fw_boot_target_blob(void)
{
    if (!s_loader) return -1;
    lock();
    bl_replay(rd, NULL, &s_st);
    uint8_t s = bl_app_target_slot(&s_st);
    unlock();
    if (s == BL_NONE) return -1;
    return s == 0u ? (int)BLOB_FW : (int)BLOB_FW_B;
}

int fw_boot_mark_pending(int blob, const uint8_t sha256[32])
{
    if (!s_loader || (blob != BLOB_FW && blob != BLOB_FW_B)) return -1;
    lock();
    bl_replay(rd, NULL, &s_st);
    int rc = bl_app_mark_pending(&s_io, &s_st, blob == BLOB_FW ? 0u : 1u, bl_tag(sha256));
    unlock();
    return rc;
}

int fw_boot_selftest(char *why, size_t cap)
{
    if (!s_loader) { snprintf(why, cap, "no boot loader below this firmware"); return -1; }
    lock();
    bl_replay(rd, NULL, &s_st);
    unlock();
    if (!s_st.formatted) { snprintf(why, cap, "the boot log is not readable"); return -1; }
    uint8_t id[3] = { 0, 0, 0 };
    w25q_session_open();
    int rc = w25q_read_id(id);
    w25q_session_close();
    if (rc != 0 || w25q_capacity(id) < FW_IMAGE_SLOT0_W25Q + 0x100000u) {
        snprintf(why, cap, "the W25Q cannot hold the firmware slots (ID %02x %02x %02x)", id[0], id[1], id[2]);
        return -1;
    }
    snprintf(why, cap, "loader, boot log (%u of %u records, firmware %s) and W25Q firmware slots ok",
             (unsigned)s_st.used, (unsigned)BL_MAX_RECS, bl_state_name(&s_st));
    return 0;
}

bool ota_loader_present(void) { return s_loader; }

/* ---- the running image against the slots ---- */

static blob_id_t slot_blob(uint8_t s) { return s == 0u ? BLOB_FW : BLOB_FW_B; }

/* The running image's release-file length (loader area + app + trailer), 0 when the app has no
   valid trailer (an SWD-flashed app-only build). */
static uint32_t running_len(void)
{
    const fw_info_t *fi = (const fw_info_t *)(FW_IMAGE_APP_BASE + FW_INFO_OFFSET);
    uint32_t app = fw_image_app_len(fi->reserved[1]);
    if (fi->magic != FW_INFO_MAGIC || fi->layout != FW_IMAGE_LAYOUT || app == 0u ||
        app > FW_IMAGE_APP_MAX - sizeof(fw_image_trailer_t))
        return 0;
    const fw_image_trailer_t *t = (const fw_image_trailer_t *)(FW_IMAGE_APP_BASE + app);
    if (t->magic != FW_TRAILER_MAGIC || t->len != app || t->crc != ~t->crc_inv) return 0;
    return FW_IMAGE_APP_OFF + app + (uint32_t)sizeof(*t);
}

/* Slot `s` holds the running app: same length, same fw_info block and same CRC trailer (the CRC
   covers every app byte). Bus held. */
static bool slot_holds_running(uint8_t s)
{
    uint32_t len = running_len();
    const blob_info_t *in = blob_store_info(slot_blob(s));
    if (len == 0 || !in || !in->present || in->len != len) return false;
    uint32_t data = blob_slot_base(slot_blob(s)) + BLOB_HDR_SIZE;
    uint8_t buf[sizeof(fw_info_t) > sizeof(fw_image_trailer_t) ? sizeof(fw_info_t) : sizeof(fw_image_trailer_t)];
    uint32_t fi_off = FW_IMAGE_APP_OFF + FW_INFO_OFFSET;
    if (w25q_read(data + fi_off, buf, sizeof(fw_info_t)) != 0 ||
        memcmp(buf, (const void *)(FW_IMAGE_FLASH_BASE + fi_off), sizeof(fw_info_t)) != 0)
        return false;
    uint32_t t_off = len - (uint32_t)sizeof(fw_image_trailer_t);
    if (w25q_read(data + t_off, buf, sizeof(fw_image_trailer_t)) != 0 ||
        memcmp(buf, (const void *)(FW_IMAGE_FLASH_BASE + t_off), sizeof(fw_image_trailer_t)) != 0)
        return false;
    return true;
}

/* Boot, bus held: a firmware installed by DFU or by an older firmware's in-place updater is not
   the image the log names, so that slot must not be its rollback source. */
static void check_running(void)
{
    if (!s_loader) return;
    uint8_t s = bl_running_slot(&s_st);
    if (s == BL_NONE) return;
    bool same = slot_holds_running(s);
    lock();
    bl_replay(rd, NULL, &s_st);
    int rc = bl_running_slot(&s_st) == s ? bl_app_check_running(&s_io, &s_st, same) : 0;
    unlock();
    if (rc == 1)
        LOG_W("[boot] this firmware was installed outside the loader: the %s slot holds another one, "
              "the next update first saves this one\n", blob_name(slot_blob(s)));
    else if (rc < 0)
        LOG_E("[boot] could not record a firmware installed outside the loader\n");
}

/* blob_store_write source: the running image in internal flash. */
static int flash_src(void *ctx, uint32_t off, uint8_t *buf, uint32_t n)
{
    (void)ctx;
    memcpy(buf, (const void *)(FW_IMAGE_FLASH_BASE + off), n);
    return 0;
}

int fw_boot_prepare_rollback(char *why, size_t cap)
{
    if (!s_loader) { snprintf(why, cap, "no boot loader below this firmware"); return -1; }
    w25q_session_open();
    lock();
    bl_replay(rd, NULL, &s_st);
    unlock();
    check_running();
    lock();
    bl_replay(rd, NULL, &s_st);
    bool room = bl_app_update_room(&s_st);
    bool need = bl_app_needs_backup(&s_st);
    bool trial = s_st.trial != BL_NONE;
    uint8_t b = bl_app_backup_slot(&s_st);
    unlock();
    if (!room) {
        w25q_session_close();
        snprintf(why, cap, "locked boot log needs service before update");
        return -1;
    }
    if (trial || (!need && blob_store_verify(slot_blob(b)) != 0)) {
        w25q_session_close();
        snprintf(why, cap, "could not verify rollback firmware: retry or reinstall by DFU");
        return -1;
    }
    if (xip_supported()) {
        const blob_manifest_t *const want[XIP_KEEP_IMAGES] = {
            &xip_image_expected_of(XIP_IMG_USB)->m, &xip_image_expected_of(XIP_IMG_PROG)->m,
            &xip_image_expected_of(XIP_IMG_SEQ)->m };
        if (!xip_keep_prepare(b, want)) {
            w25q_session_close();
            snprintf(why, cap, "could not verify rollback code: install-blobs for the running firmware and retry");
            return -1;
        }
    }
    if (!need) { w25q_session_close(); return 0; }

    uint32_t len = running_len();
    if (len == 0) {
        w25q_session_close();
        snprintf(why, cap, "the running firmware has no image trailer: install the release file by DFU");
        return -1;
    }
    uint8_t sha[32];
    mbedtls_sha256_context c;
    mbedtls_sha256_init(&c);
    mbedtls_sha256_starts(&c, 0);
    mbedtls_sha256_update(&c, (const uint8_t *)FW_IMAGE_FLASH_BASE, len);
    mbedtls_sha256_finish(&c, sha);
    mbedtls_sha256_free(&c);
    LOG_I("[ota] saving the running firmware (%lu bytes) in the W25Q %s slot as the rollback source\n",
          (unsigned long)len, blob_name(slot_blob(b)));
    int rc = blob_store_write(slot_blob(b), len, 0u, sha, flash_src, NULL);
    w25q_session_close();
    if (rc != 0) {
        snprintf(why, cap, "could not save the running firmware in the W25Q as the rollback source");
        return -1;
    }
    lock();
    bl_replay(rd, NULL, &s_st);
    rc = bl_app_mark_backup(&s_io, &s_st, b, sha);
    unlock();
    if (rc != 0) { snprintf(why, cap, "could not write the boot log"); return -1; }
    return 0;
}

static bool s_blobs_stale;

int fw_boot_running_slot(void)
{
    if (!s_loader) return -1;
    uint8_t s = s_st.trial != BL_NONE ? s_st.trial : s_st.confirmed;
    return s == BL_NONE ? -1 : (int)s;
}

void fw_boot_xip_sync(bool session)
{
    if (!session) {   /* boot: is the running firmware the one the log names? */
        w25q_open();
        check_running();
        w25q_close();
    }
    if (!xip_supported()) return;
    const blob_manifest_t *const want[XIP_KEEP_IMAGES] = {
        &xip_image_expected_of(XIP_IMG_USB)->m, &xip_image_expected_of(XIP_IMG_PROG)->m,
            &xip_image_expected_of(XIP_IMG_SEQ)->m };
    if (session) w25q_session_open(); else w25q_open();
    xip_keep_result_t r = xip_keep_sync(fw_boot_running_slot(), want);
    if (session) w25q_session_close(); else w25q_close();
    s_blobs_stale = r.stale != 0;
    if (r.stale)
        LOG_W("[boot] %u W25Q code image(s) do not match this firmware: run install-blobs\n", (unsigned)r.stale);
}

bool fw_boot_blobs_stale(void) { return s_blobs_stale; }

/* ---- signature policy (sig_lock) ---- */

/* How the running firmware was installed: 2 = from its slot with a format 2 manifest that verifies
   now, 1 = format 1, 0 = unknown (DFU, a backup copy, no loader). Bus held. */
static int running_format(void)
{
    uint8_t s = bl_running_slot(&s_st);
    if (s == BL_NONE || s_st.untracked || !slot_holds_running(s)) return 0;
    const blob_info_t *in = blob_store_info(slot_blob(s));
    uint8_t *m = pvPortMalloc(FW_SIGN_MANIFEST2_LEN);
    if (!in || !m) { if (m) vPortFree(m); return 0; }
    int f = 0;
    if (blob_store_read_extra(slot_blob(s), m, FW_SIGN_MANIFEST2_LEN) == 0) {
        if (m[4] == 2u && m[5] == 0u &&
            fw_sign_check(m, FW_SIGN_MANIFEST2_LEN, 0u, in->len, in->sha256, NULL) == FW_SIG_OK)
            f = 2;
        else if (fw_sign_check(m, FW_SIGN_MANIFEST_LEN, 0u, in->len, in->sha256, NULL) == FW_SIG_OK)
            f = 1;
    }
    vPortFree(m);
    return f;
}

static int policy_gate(char *why, size_t cap)
{
    if (!s_loader) { snprintf(why, cap, "no boot loader below this firmware"); return -1; }
    if (!loader_policy()) {
        snprintf(why, cap, "the boot loader is too old to enforce it: install the release file by DFU first");
        return -1;
    }
    return 0;
}

int fw_boot_require_pq(bool force, char *why, size_t cap)
{
    why[0] = '\0';
    if (policy_gate(why, cap) != 0) return -1;
    if (fw_sign_require_pq()) return 0;
    w25q_session_open();
    lock();
    bl_replay(rd, NULL, &s_st);
    unlock();
    int f = running_format();
    w25q_session_close();
    if (f != 2 && !force) {
        snprintf(why, cap, "the running firmware was not installed from a format 2 (.sig2) manifest, so "
                 "format 2 updates may not exist yet: update with a .sig2 first, or add \"force\":true");
        return -1;
    }
    lock();
    bl_replay(rd, NULL, &s_st);
    int rc = bl_app_require_pq(&s_io, &s_st);
    unlock();
    if (rc != 0) { snprintf(why, cap, "could not write the boot log"); return -1; }
    fw_sign_set_require_pq(true);
    LOG_W("[policy] format 2 (post-quantum) signatures now required (only the USB console clears it)\n");
    if (f != 2) {
        snprintf(why, cap, "forced: the running firmware was not installed from a format 2 manifest; "
                 "only .sig2 updates install from now on");
        return 1;
    }
    return 0;
}

int fw_boot_clear_policy(char *why, size_t cap)
{
    why[0] = '\0';
    if (!s_loader) { snprintf(why, cap, "no boot loader below this firmware"); return -1; }
    lock();
    bl_replay(rd, NULL, &s_st);
    int rc = bl_app_clear_policy(&s_io, &s_st);
    unlock();
    if (rc != 0) { snprintf(why, cap, "could not rewrite the boot log"); return -1; }
    fw_sign_set_require_pq(false);
    fw_sign_revoked_clear();
    LOG_W("[policy] signature locks cleared on the USB console\n");
    return 0;
}

int fw_boot_revoke(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN], char *why, size_t cap)
{
    why[0] = '\0';
    if (policy_gate(why, cap) != 0) return -1;
    switch (fw_sign_revoke_check(kind, id)) {
    case FW_REVOKE_ALREADY: return 0;
    case FW_REVOKE_UNKNOWN:
        snprintf(why, cap, "not a signing key of this firmware");
        return -1;
    case FW_REVOKE_LAST:
        snprintf(why, cap, "the last %s key that is not revoked: nothing could be installed any more",
                 kind == FW_SIGN_KEY_LMS ? "LMS" : "Ed25519");
        return -1;
    case FW_REVOKE_OK:
        break;
    }
    lock();
    bl_replay(rd, NULL, &s_st);
    int rc = bl_app_revoke(&s_io, &s_st, kind, id);
    unlock();
    if (rc == -2) { snprintf(why, cap, "%u keys are revoked already", (unsigned)BL_MAX_REVOKED); return -1; }
    if (rc != 0) { snprintf(why, cap, "could not write the boot log"); return -1; }
    fw_sign_revoke(kind, id);
    LOG_W("[policy] %s key %02x%02x%02x%02x%02x%02x%02x%02x revoked (only the USB console clears it)\n",
          kind == FW_SIGN_KEY_LMS ? "LMS root" : kind == FW_SIGN_KEY_LMS_RELEASE ? "LMS release" : "Ed25519", id[0], id[1], id[2], id[3], id[4], id[5], id[6], id[7]);
    return 0;
}

/* ---- loader_update (loader_update.h) ---- */

static const char *s_lu_state = "idle";
static uint32_t s_lu_us;

const char *fw_boot_loader_update_state(void) { return s_lu_state; }
uint32_t fw_boot_loader_update_us(void) { return s_lu_us; }

uint32_t fw_boot_loader_version(void)
{
    uint8_t b[FW_INFO_OFFSET + sizeof(fw_info_t)];
    if (!s_loader || flash_read_checked(FW_INFO_OFFSET, b + FW_INFO_OFFSET, sizeof(fw_info_t)) != 0) return 0;
    return lu_version(b, sizeof(b));
}

int fw_boot_loader_has_key(uint8_t kind, size_t i)
{
    size_t len = 0;
    const uint8_t *k = fw_sign_key_bytes(kind, i, &len);
    if (!s_loader || !k) return -1;
    return lu_find(lu_hw_read, NULL, LU_SIZE, k, (uint32_t)len);
}

/* The running loader is byte for byte `img`. */
__attribute__((unused)) static bool loader_is(const uint8_t *img)
{
    uint8_t buf[256];
    for (uint32_t off = 0; off < LU_SIZE; off += sizeof(buf))
        if (lu_hw_read(NULL, off, buf, sizeof(buf)) != 0 || memcmp(buf, img + off, sizeof(buf)) != 0)
            return false;
    return true;
}

/* Bus held: hash slot `s` again (its loader part into `img`) and check its manifest now.
   2 / 1 = format of a manifest that verifies, 0 = none (or the data differs from its header). */
__attribute__((unused)) static int read_slot_loader(uint8_t s, uint8_t *img)
{
    const blob_info_t *in = blob_store_info(slot_blob(s));
    if (!in || !in->present || in->len <= LU_SIZE) return 0;
    void *ctx = (void *)(uintptr_t)slot_blob(s);
    uint8_t sha[32], chunk[512];
    mbedtls_sha256_context c;
    mbedtls_sha256_init(&c);
    mbedtls_sha256_starts(&c, 0);
    int ok = blob_store_read(ctx, 0, img, LU_SIZE) == 0;
    if (ok) mbedtls_sha256_update(&c, img, LU_SIZE);
    for (uint32_t off = LU_SIZE; ok && off < in->len; off += sizeof(chunk)) {
        uint32_t n = in->len - off < sizeof(chunk) ? in->len - off : (uint32_t)sizeof(chunk);
        ok = blob_store_read(ctx, off, chunk, n) == 0;
        if (ok) mbedtls_sha256_update(&c, chunk, n);
    }
    mbedtls_sha256_finish(&c, sha);
    mbedtls_sha256_free(&c);
    if (!ok || memcmp(sha, in->sha256, sizeof(sha)) != 0) return 0;
    uint8_t *m = pvPortMalloc(FW_SIGN_MANIFEST2_LEN);
    if (!m) return 0;
    int f = 0;
    if (blob_store_read_extra(slot_blob(s), m, FW_SIGN_MANIFEST2_LEN) == 0) {
        if (m[4] == 2u && m[5] == 0u)
            f = fw_sign_check(m, FW_SIGN_MANIFEST2_LEN, 0u, in->len, sha, NULL) == FW_SIG_OK ? 2 : 0;
        else if (fw_sign_check(m, FW_SIGN_MANIFEST_LEN, 0u, in->len, sha, NULL) == FW_SIG_OK)
            f = 1;
        else if (fw_sign_require_pq() && m[4] == 1u && m[5] == 0u)
            f = 1;   /* refused under the latch anyway: say why (lu_decide: need-format2) */
    }
    vPortFree(m);
    return f;
}

__attribute__((unused)) static void lu_why(lu_verdict_t v, const lu_detail_t *d, const lu_key_t *keys, uint32_t cur,
                   const char *busy, char *why, size_t cap)
{
    switch (v) {
    case LU_OK: why[0] = '\0'; break;
    case LU_SAME: snprintf(why, cap, "the running loader is this release's already"); break;
    case LU_NO_LOADER: snprintf(why, cap, "no boot loader below this firmware"); break;
    case LU_BUSY: snprintf(why, cap, "%s", busy ? busy : "busy"); break;
    case LU_LOW_SUPPLY: snprintf(why, cap, "the supply is low (PVD)"); break;
    case LU_NOT_CONFIRMED:
        snprintf(why, cap, "the firmware is not a confirmed install from its W25Q slot (trial, pending or "
                 "DFU): install a signed release over the air first");
        break;
    case LU_UNSIGNED:
        snprintf(why, cap, "the firmware's W25Q slot has no manifest that verifies");
        break;
    case LU_NEED_FORMAT2:
        snprintf(why, cap, "format 2 is required and the firmware came from a format 1 manifest: "
                 "update with a .sig2 first");
        break;
    case LU_BAD_IMAGE: snprintf(why, cap, "the release's loader is not a valid loader"); break;
    case LU_NO_POLICY: snprintf(why, cap, "the release's loader does not enforce the signature locks"); break;
    case LU_DOWNGRADE:
        snprintf(why, cap, "the release's loader is version %lu, below the running %lu",
                 (unsigned long)d->cand_version, (unsigned long)cur);
        break;
    case LU_MISSING_KEY: {
        const uint8_t *id = keys[d->missing].id;
        snprintf(why, cap, "the release's loader lacks the %s key %02x%02x%02x%02x%02x%02x%02x%02x", keys[d->missing].kind == FW_SIGN_KEY_LMS ? "LMS root" : "Ed25519",
                 id[0], id[1], id[2], id[3], id[4], id[5], id[6], id[7]);
        break;
    }
    }
}

#define LU_MAX_KEYS 12u

int fw_boot_loader_update(bool commit, const char *busy, fw_boot_lu_t *rep, char *why, size_t cap)
{
    memset(rep, 0, sizeof(*rep));
    why[0] = '\0';
#if defined(BENCHPOD_NO_LOADER)
    (void)commit; (void)busy;
    rep->verdict = lu_verdict_name(LU_NO_LOADER);
    snprintf(why, cap, "no boot loader below this firmware");
    return -1;
#else
    rep->running_version = fw_boot_loader_version();
    if (!busy && ota_get_state() != OTA_IDLE && ota_get_state() != OTA_ERROR && ota_get_state() != OTA_INSTALLED)
        busy = "busy: an update is being staged or installed; try again when it ends";
    if (!busy && (FLASH->NSSR & FLASH_SR_BSY)) busy = "busy: the internal flash is being written";

    lu_key_t keys[LU_MAX_KEYS];
    size_t nkeys = 0;
    for (uint8_t kind = FW_SIGN_KEY_ED25519; kind <= FW_SIGN_KEY_LMS; kind++) {
        for (size_t i = 0; nkeys < LU_MAX_KEYS; i++) {
            size_t len = 0;
            const uint8_t *k = fw_sign_key_bytes(kind, i, &len);
            if (!k) break;
            lu_key_t *e = &keys[nkeys];
            if (fw_sign_key_id_at(kind, i, e->id) != 0 || fw_sign_is_revoked(kind, e->id)) continue;
            e->kind = kind; e->bytes = k; e->len = (uint8_t)len;
            nkeys++;
        }
    }

    lu_input_t in = {0};
    in.loader_present = s_loader;
    in.busy = busy;
    in.low_supply = die_health_pvd_low();
    in.require_pq = fw_sign_require_pq();
    in.cur_version = rep->running_version;
    in.keys = keys;
    in.nkeys = nkeys;
    uint8_t s = BL_NONE;
    if (s_loader) {
        lock();
        bl_replay(rd, NULL, &s_st);
        unlock();
        s = s_st.confirmed;
        in.confirmed = s != BL_NONE && s_st.trial == BL_NONE && s_st.pending == BL_NONE &&
                       !s_st.untracked && !boot_guard_safe_mode();
    }
    uint8_t *img = NULL;
    if (s_loader && !busy && !in.low_supply && in.confirmed) {
        img = pvPortMalloc(LU_SIZE);
        if (!img) { snprintf(why, cap, "out of memory (%u bytes)", (unsigned)LU_SIZE); return -1; }
        w25q_session_open();
        in.confirmed = slot_holds_running(s);
        in.format = in.confirmed ? read_slot_loader(s, img) : 0;
        w25q_session_close();
        if (in.format) { in.cand = img; in.cur_same = loader_is(img); }
    }
    lu_detail_t d;
    lu_verdict_t v = lu_decide(&in, &d);
    rep->verdict = lu_verdict_name(v);
    rep->cand_version = d.cand_version;
    lu_why(v, &d, keys, rep->running_version, busy, why, cap);
    if (v != LU_OK || !commit) {
        if (img) vPortFree(img);
        return v == LU_OK ? 0 : v == LU_SAME ? 1 : -1;
    }

    uint32_t crc = lu_crc32(img, LU_SIZE);
    if (die_health_pvd_low()) {
        vPortFree(img);
        lu_why(LU_LOW_SUPPLY, &d, keys, 0, NULL, why, cap);
        rep->verdict = lu_verdict_name(LU_LOW_SUPPLY);
        return -1;
    }
    LOG_W("[loader] writing loader version %lu over version %lu: keep the power on\n",
          (unsigned long)d.cand_version, (unsigned long)rep->running_version);
    vTaskDelay(pdMS_TO_TICKS(20));   /* let the line out before interrupts go off */
    unsigned sectors = 0;
    uint32_t cycles = 0;
    lu_write_t r = lu_hw_write((const uint32_t *)img, crc, &sectors, &cycles);
    vPortFree(img);
    s_lu_us = (uint32_t)((uint64_t)cycles * 1000000u / (SystemCoreClock ? SystemCoreClock : 1u));
    rep->us = s_lu_us;
    rep->sectors = sectors;
    rep->wrote = sectors > 0;
    if (r == LU_W_OK || r == LU_W_SAME) {
        s_lu_state = "done";
        rep->verdict = "done";
        rep->running_version = fw_boot_loader_version();
        LOG_W("[loader] loader version %lu written (%u sectors, %lu us with interrupts off); it runs from the next reset\n",
              (unsigned long)rep->running_version, sectors, (unsigned long)s_lu_us);
        return 0;
    }
    if (r == LU_W_RAM) {
        rep->verdict = "failed";
        snprintf(why, cap, "the RAM copy changed: nothing written; try again");
        LOG_E("[loader] %s\n", why);
        return -1;
    }
    s_lu_state = "failed";
    rep->verdict = "failed";
    snprintf(why, cap, "the loader write failed after %u sector(s): the loader is damaged. Do not reset or "
             "power off: run loader_update again (or install the release file by DFU)", sectors);
    LOG_E("[loader] %s\n", why);
    return -1;
#endif
}

const char *fw_boot_log_status(unsigned *remaining)
{
    /* OTA status can be polled on every frame. Use the same cached replay as
       fw_boot_state, with a consistent snapshot of the counter and warning. */
    lock();
    *remaining = s_loader ? bl_free_records(&s_st) : 0;
    const char *status = s_loader ? bl_service_state(&s_st) : "no-loader";
    unlock();
    return status;
}

const char *fw_boot_state(void)
{
    if (!s_loader) return "no-loader";
    return bl_state_name(&s_st);
}
