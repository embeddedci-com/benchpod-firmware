/*
 * fw_info.h — a small block every firmware image carries at a fixed offset, so whoever is about
 * to install an image (OTA here, `make flash-dfu`, `benchpod flash-self`, the server) can tell
 * whether it fits this pod before writing a byte.
 *
 * The block sits at FW_INFO_OFFSET from the start of the image, right after the vector table
 * (config/STM32H563ZITX_FLASH.ld). Images from before it existed have no block there; they were
 * all built for the 2 MB part.
 */
#ifndef FW_INFO_H
#define FW_INFO_H

#include <stdint.h>
#include <stddef.h>

#define FW_INFO_OFFSET   0x400u
#define FW_INFO_MAGIC    0x57465042u   /* "BPFW" little-endian */
#define FW_INFO_LAYOUT   3u            /* bumped when the flash layout changes (2: blobs in the W25Q,
                                          3: the loader at 0, the app at 0x8000, src/fw_image.h) */

/* The smallest flash this build fits: the linker keeps the code below the 1 MB part's
   persistence sectors (config/STM32H563ZITX_FLASH.ld). */
#define FW_INFO_MIN_FLASH_KB  1024u

/* reserved[0] bits. FW_INFO_FLAG_ENFORCES_SIG: this image can refuse unsigned updates
   (fw_sign.h). A pod whose policy is "required" refuses firmware without it, so an update can
   never quietly turn the check off. Set by every image that has the sig_policy command. */
#define FW_INFO_FLAG_ENFORCES_SIG  0x1u
/* In the loader's block only: the loader reads the boot log's signature policy (format 2 required,
   revoked keys; boot_log.h BL_K_POLICY / BL_K_REVOKE). The app sets those only above such a
   loader: an older one would install what the policy refuses. */
#define FW_INFO_FLAG_LOADER_POLICY 0x2u

typedef struct {
    uint32_t magic;          /* FW_INFO_MAGIC */
    uint16_t layout;         /* FW_INFO_LAYOUT */
    uint16_t min_flash_kb;   /* smallest internal flash the image fits, in KB */
    uint32_t reserved[2];    /* [0]: FW_INFO_FLAG_* bits. [1]: layout 3 app: its length in bytes
                                (fw_image.h); in the loader's block: the loader's version
                                (loader_update.h; 0 before 4.0.9) */
} fw_info_t;

/* The flash in KB an image needs, from the `n` bytes of the image found at FW_INFO_OFFSET:
   its min_flash_kb, or 2048 for an image without a block (every image from before it). */
uint32_t fw_info_required_kb(const uint8_t *at_offset, size_t n);
/* reserved[0] of that block (the FW_INFO_FLAG_* bits), 0 for an image without one. */
uint32_t fw_info_flags(const uint8_t *at_offset, size_t n);

#endif /* FW_INFO_H */
