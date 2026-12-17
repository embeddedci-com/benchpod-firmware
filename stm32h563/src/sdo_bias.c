#include "sdo_bias.h"
#include "w25q.h"
#include <string.h>

/* The W25Q drives the FPGA directly during slave loads. Materialize one
   private, committed copy per image, leaving the OTA slots unmodified. */
static const struct { uint8_t legacy[32], external[32]; } hashes[] = {
#ifdef PARKED_QUALIFICATION
#include "sdo_parked.inc"
#else
#include "sdo_images.inc"
#endif
};

bool sdo_boot_ready(const gw_ident_t *ident)
{
    if (!gw_ident_valid(ident) || ident->slot < BLOB_SDO0 || ident->slot > BLOB_SDO2)
        return false;
    return ident->len == 104090 &&
           !memcmp(ident->sha256, hashes[ident->slot - BLOB_SDO0].external, 32);
}

static int external_page(void *ctx, uint32_t off, uint8_t *buf, uint32_t n)
{
    if (blob_store_read(ctx, off, buf, n)) return -1;
    /* Verified by tools/ice40_sdo.py: two pad bits and the packed CRC. */
    static const struct { uint32_t pos; uint8_t mask; } diff[] = {
        {44615, 2}, {45049, 4}, {104085, 0x73}, {104086, 0x52}
    };
    for (unsigned i = 0; i < sizeof(diff)/sizeof(diff[0]); ++i) {
        uint32_t index = diff[i].pos - off;
        if (index < n) buf[index] ^= diff[i].mask;
    }
    return 0;
}

blob_id_t sdo_select(blob_id_t source, bool external)
{
    if (!external) return source;
    unsigned i = source == BLOB_GW0 ? 0 : source == BLOB_GW1 ? 1 : 2;
    if (i == 2 && source != BLOB_GW2) return BLOB_SLOT_COUNT;
    const blob_info_t *src = blob_store_info(source);
    if (!src->present || src->len != 104090 || blob_state(source) != BLOB_STATE_OK ||
        memcmp(src->sha256, hashes[i].legacy, 32)) return BLOB_SLOT_COUNT;

    blob_id_t dst = (blob_id_t)(BLOB_SDO0 + i);
    const blob_info_t *cache = blob_store_info(dst);
    const uint8_t *expected = hashes[i].external;
    w25q_open();
    int ok = cache->present && cache->len == src->len && cache->version == src->version &&
             !memcmp(cache->sha256, expected, 32) && blob_store_verify(dst) == 0;
    if (!ok && blob_store_verify(source) == 0)
        ok = blob_store_write(dst, src->len, src->version, expected, external_page,
                              (void *)(uintptr_t)source) == 0;
    w25q_close();
    return ok ? dst : BLOB_SLOT_COUNT;
}
