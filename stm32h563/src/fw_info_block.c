/*
 * fw_info_block.c: the app's own fw_info block, placed at FW_INFO_OFFSET by the linker (0x08006400:
 * the app sits above the loader, fw_image.h).
 */
#include "fw_info.h"
#include <stdint.h>

/* The app's length, from the linker script (config/STM32H563ZITX_FLASH.ld): the loader checks
   the CRC trailer that tools/fw_combine.py puts right after it (fw_image.h). */
extern const uint8_t __fw_image_len[];

__attribute__((section(".fw_info"), used))
const fw_info_t g_fw_info = {
    .magic        = FW_INFO_MAGIC,
    .layout       = FW_INFO_LAYOUT,
    .min_flash_kb = FW_INFO_MIN_FLASH_KB,
    /* This firmware can refuse unsigned updates (sig_policy, pod_policy.h). */
    .reserved     = { FW_INFO_FLAG_ENFORCES_SIG, (uint32_t)(uintptr_t)__fw_image_len },
};
