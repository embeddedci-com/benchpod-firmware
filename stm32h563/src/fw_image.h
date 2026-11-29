/*
 * fw_image.h: where the loader and the app sit in internal flash, and how the loader checks the
 * app (docs/design/ota-fallback.md, "Decisions").
 *
 *   0x08000000  loader (sectors 0..2, 24 KB), its fw_info at +0x400
 *   0x08006000  app: vectors, fw_info at +0x400 (layout 3, reserved[1] = image length), code,
 *               then 0xFF up to a 16-byte boundary and the fw_image_trailer_t
 *   0x080E0000  persistence records (flash_layout.h), the boot log among them (boot_log.h)
 *
 * The release file (build/bench_pod_stm32.bin) is this layout from 0x08000000 to the trailer, so
 * DFU writes it as one image and an update in a W25Q slot carries the app at FW_IMAGE_APP_OFF.
 */
#ifndef FW_IMAGE_H
#define FW_IMAGE_H

#include <stdint.h>

#define FW_IMAGE_FLASH_BASE   0x08000000u
#define FW_IMAGE_LOADER_SIZE  0x6000u                   /* 24 KB */
#define FW_IMAGE_APP_OFF      0x6000u                   /* the app inside the release file */
#define FW_IMAGE_APP_BASE     (FW_IMAGE_FLASH_BASE + FW_IMAGE_APP_OFF)
#define FW_IMAGE_APP_END      0x080E0000u               /* the persistence records start here */
#define FW_IMAGE_APP_MAX      (FW_IMAGE_APP_END - FW_IMAGE_APP_BASE)   /* 872 KB, trailer included */
#define FW_IMAGE_LAYOUT       3u                        /* fw_info layout of a loader-era image */

/* The two W25Q slots an update is written into (blob_store.h BLOB_FW and BLOB_FW_B). */
#define FW_IMAGE_SLOT0_W25Q   0x600000u
#define FW_IMAGE_SLOT1_W25Q   0x300000u

#define FW_TRAILER_MAGIC      0x52545042u               /* "BPTR" */

/* After the app's last byte, at FW_IMAGE_APP_BASE + fw_image_app_len(image_len). */
typedef struct {
    uint32_t magic;      /* FW_TRAILER_MAGIC */
    uint32_t len;        /* bytes covered: the app padded with 0xFF to 16 */
    uint32_t crc;        /* STM32 CRC unit (poly 0x04C11DB7, init 0xFFFFFFFF, 32-bit words) */
    uint32_t crc_inv;    /* ~crc */
} fw_image_trailer_t;

/* The app's covered length from its fw_info image length. */
static inline uint32_t fw_image_app_len(uint32_t image_len) { return (image_len + 15u) & ~15u; }

#endif /* FW_IMAGE_H */
