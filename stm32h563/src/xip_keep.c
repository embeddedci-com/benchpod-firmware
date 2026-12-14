/*
 * xip_keep.c: see xip_keep.h. Talks to the W25Q only through blob_store and w25q.h, so the host
 * tests run it on the RAM model of the W25Q (test/test_xip_keep.c).
 */
#include "xip_keep.h"
#include "w25q.h"
#include "bp_log.h"

#include <string.h>

static const blob_id_t k_live[XIP_KEEP_IMAGES] = { BLOB_XIP, BLOB_XIP_PROG, BLOB_XIP_SEQ };
static const blob_id_t k_copy[2][XIP_KEEP_IMAGES] = {
    { BLOB_XIP_K0, BLOB_XIP_PROG_K0, BLOB_XIP_SEQ_K0 },
    { BLOB_XIP_K1, BLOB_XIP_PROG_K1, BLOB_XIP_SEQ_K1 },
};

static bool holds(blob_id_t id, const blob_manifest_t *want)
{
    const blob_info_t *in = blob_store_info(id);
    return in && in->present && in->len == want->len && memcmp(in->sha256, want->sha256, 32) == 0;
}

/* blob_store_write source: the data of another slot. */
static int slot_src(void *ctx, uint32_t off, uint8_t *buf, uint32_t n)
{
    blob_id_t from = (blob_id_t)(uintptr_t)ctx;
    return w25q_read(blob_slot_base(from) + BLOB_HDR_SIZE + off, buf, n);
}

/* Copy slot `from` into slot `to`; blob_store_write hashes the copy back against `want`. */
static int copy(blob_id_t from, blob_id_t to, const blob_manifest_t *want)
{
    return blob_store_write(to, want->len, blob_store_info(from)->version, want->sha256, slot_src,
                            (void *)(uintptr_t)from);
}

bool xip_keep_prepare(int fw_slot, const blob_manifest_t *const want[XIP_KEEP_IMAGES])
{
    if (fw_slot != 0 && fw_slot != 1) return false;
    for (unsigned i = 0; i < XIP_KEEP_IMAGES; i++) {
        const blob_manifest_t *w = want[i];
        if (!w || !w->len) continue;
        blob_id_t keep = k_copy[fw_slot][i], live = k_live[i];
        if (holds(keep, w) && blob_store_verify(keep) == 0) continue;
        if (!holds(live, w) || blob_store_verify(live) != 0 || copy(live, keep, w) != 0)
            return false;
    }
    return true;
}

xip_keep_result_t xip_keep_sync(int fw_slot, const blob_manifest_t *const want[XIP_KEEP_IMAGES])
{
    xip_keep_result_t r = { 0, 0, 0 };
    for (unsigned i = 0; i < XIP_KEEP_IMAGES; i++) {
        const blob_manifest_t *w = want[i];
        if (!w || w->len == 0) continue;
        bool live_ok = holds(k_live[i], w);
        if (fw_slot != 0 && fw_slot != 1) {      /* no firmware slot: nothing to keep or restore */
            if (!live_ok) r.stale++;
            continue;
        }
        blob_id_t keep = k_copy[fw_slot][i];
        if (live_ok) {
            if (!holds(keep, w) && copy(k_live[i], keep, w) == 0) r.saved++;
        } else if (holds(keep, w) && blob_store_verify(keep) == 0 && copy(keep, k_live[i], w) == 0) {
            r.restored++;
            LOG_I("[xip] %s: restored the image of this firmware from %s\n", blob_name(k_live[i]),
                  blob_name(keep));
        } else {
            r.stale++;
        }
    }
    return r;
}
