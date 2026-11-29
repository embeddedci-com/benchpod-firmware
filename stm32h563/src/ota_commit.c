/*
 * ota_commit.c: install a verified update.
 *
 * Firmware: the app never rewrites its own flash. The verified image goes, with its signed
 * manifest, into the W25Q slot that does not hold the confirmed firmware; the boot log gets a
 * PENDING record and the pod resets into the loader, which installs it (fw_boot.h,
 * docs/design/ota-fallback.md). A power cut at any point leaves either the old firmware or a
 * slot the loader installs again on the next boot. Before the loader, this file was the
 * RAM-resident in-place writer; ota_selftest now checks the loader's install path instead.
 */
#include "ota.h"
#include "boot_guard.h"
#include "fw_boot.h"
#include "stm32h5xx_hal.h"

#include <stdio.h>
#include <string.h>
#include "bp_log.h"

int ota_commit(void) {
    if (ota_get_state() != OTA_VERIFIED) return -1;
    if (ota_target() != OTA_TARGET_FIRMWARE) return ota_install_blob();
    int blob = fw_boot_target_blob();
    if (blob < 0) {
        ota_set_error(strcmp(fw_boot_state(), "no-loader") == 0
#if defined(BENCHPOD_NO_LOADER)
                          ? "the EMC test build takes firmware by DFU only"
#else
                          ? "no boot loader below this firmware: install the release file by DFU"
#endif
                          : "the running firmware is not confirmed yet: try again in a minute");
        LOG_W("[ota] commit refused: %s\n", ota_error());
        return -1;
    }
    LOG_I("[ota] storing %lu bytes for the loader\n", (unsigned long)ota_size());
    /* blob_store_write_ext hashes what it wrote back against the verified digest, so a staging
       area that changed since ota_end (a capture into PSRAM 0) fails here, before anything is
       handed to the loader. */
    if (ota_store_fw_slot(blob) != 0) {
        LOG_W("[ota] commit refused: %s\n", ota_error());
        return -1;
    }
    if (fw_boot_mark_pending(blob, ota_expected_sha256()) != 0) {
        ota_set_error("could not write the boot log");
        LOG_E("[ota] commit refused: %s\n", ota_error());
        return -1;
    }
    ota_floor_on_commit();   /* a signed image with the floor flag: no going back below it */
    LOG_I("[ota] update stored: resetting into the loader to install it\n");
    boot_guard_planned_reset(true);
    HAL_Delay(100);          /* let the log line and the reply out */
    NVIC_SystemReset();
    return -1;               /* unreachable */
}

int ota_commit_selftest(void) {
    char why[112];
    int rc = fw_boot_selftest(why, sizeof(why));
    printf("[ota-selftest] %s: %s\n", rc == 0 ? "PASS" : "FAIL", why);
    return rc;
}
