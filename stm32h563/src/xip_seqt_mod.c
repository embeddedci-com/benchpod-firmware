/* xip_seqt_mod.c — runs from the W25Q (xip_image.h): the seqt image's table and dispatch.
 *
 * The seqt image is the fourth part of the timed sequences, in the xip_seq slot at XIP_SEQT_PART_OFF, for a
 * timeline's ops (the seqx image is full with the result and prepare's second half). A session loads one part at a
 * time, so nothing here calls into another part. It keeps no static state. */
#include "xip_image.h"

#include <stdint.h>

static const char k_probe[] = "BenchPod XIP self-test: code and constants from the W25Q";

/* Internal flash (the veneer test): FNV-1a over a byte. */
uint32_t xip_core_fnv_step(uint32_t h, uint8_t b);

static uint32_t selftest(uint32_t seed)
{
    uint32_t h = 2166136261u ^ seed;
    for (unsigned i = 0; i < sizeof(k_probe) - 1u; i++) h = xip_core_fnv_step(h, (uint8_t)k_probe[i]);
    return h;
}

__attribute__((section(".xip_seqt.table"), used))
const xip_table_t xip_seqt_table = {
    XIP_TABLE_MAGIC, XIP_SEQT_ABI, XIP_SEQT_FN_COUNT,
    { [XIP_SEQT_FN_SELFTEST] = (const void *)selftest },
};
