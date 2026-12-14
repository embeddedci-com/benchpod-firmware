/*
 * xip_keep.h: each firmware slot keeps its own W25Q code images (docs/design/ota-fallback.md).
 *
 * The xip and xip_prog blobs (xip_image.h) belong to one firmware build: it runs only the images
 * whose length and sha256 were patched into it. After the loader rolls back to the previous
 * firmware, the live xip slots still hold the newer build's images. So a copy of the images that
 * match the running firmware is kept next to the firmware slot it runs from (BLOB_XIP_K0/K1,
 * BLOB_XIP_PROG_K0/K1, BLOB_XIP_SEQ_K0/K1), and copied back into the live slots when they do not match.
 *
 * xip_keep_sync() runs at boot and after an xip blob is installed, with the W25Q bus held.
 */
#ifndef XIP_KEEP_H
#define XIP_KEEP_H

#include <stdbool.h>
#include <stdint.h>
#include "blob_store.h"

#define XIP_KEEP_IMAGES 3u   /* 0: xip, 1: xip_prog, 2: xip_seq */

typedef struct {
    uint8_t saved;      /* images copied from the live slot to the firmware slot's copy */
    uint8_t restored;   /* images copied back into the live slot */
    uint8_t stale;      /* live images that do not match and have no copy: install-blobs needed */
} xip_keep_result_t;

/* fw_slot: the firmware slot the running firmware came from (0, 1), or -1 (installed by DFU: no
   copy is kept). want[i]: the image the running firmware expects (len 0 = none). Bus held. */
xip_keep_result_t xip_keep_sync(int fw_slot, const blob_manifest_t *const want[XIP_KEEP_IMAGES]);

/* Before OTA, verify each required rollback payload or rebuild it from a verified
   live image. Never overwrite a live image in this path. Bus held. */
bool xip_keep_prepare(int fw_slot, const blob_manifest_t *const want[XIP_KEEP_IMAGES]);

#endif /* XIP_KEEP_H */
