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
#include "qspi_cs.h"
#include "w25q.h"
#include "xip_image.h"
#include "xip_keep.h"
#include "bp_log.h"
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

static bool s_blobs_stale;

int fw_boot_running_slot(void)
{
    if (!s_loader) return -1;
    uint8_t s = s_st.trial != BL_NONE ? s_st.trial : s_st.confirmed;
    return s == BL_NONE ? -1 : (int)s;
}

void fw_boot_xip_sync(bool session)
{
    if (!xip_supported()) return;
    const blob_manifest_t *const want[XIP_KEEP_IMAGES] = {
        &xip_image_expected_of(XIP_IMG_USB)->m, &xip_image_expected_of(XIP_IMG_PROG)->m };
    if (session) w25q_session_open(); else w25q_open();
    xip_keep_result_t r = xip_keep_sync(fw_boot_running_slot(), want);
    if (session) w25q_session_close(); else w25q_close();
    s_blobs_stale = r.stale != 0;
    if (r.stale)
        LOG_W("[boot] %u W25Q code image(s) do not match this firmware: run install-blobs\n", (unsigned)r.stale);
}

bool fw_boot_blobs_stale(void) { return s_blobs_stale; }

const char *fw_boot_state(void)
{
    if (!s_loader) return "no-loader";
    return bl_state_name(&s_st);
}
