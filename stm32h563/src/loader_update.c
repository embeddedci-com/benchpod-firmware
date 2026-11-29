/*
 * loader_update.c: the pure part of replacing the loader (see loader_update.h).
 */
#include "loader_update.h"
#include "fw_info.h"
#include "fw_image.h"

#include <string.h>

#define RAM_LO 0x20000000u
#define RAM_HI 0x200A0000u

static int info_of(const uint8_t *img, size_t n, fw_info_t *fi)
{
    if (!img || n < FW_INFO_OFFSET + sizeof(*fi)) return -1;
    memcpy(fi, img + FW_INFO_OFFSET, sizeof(*fi));
    return fi->magic == FW_INFO_MAGIC && fi->layout == FW_IMAGE_LAYOUT ? 0 : -1;
}

uint32_t lu_version(const uint8_t *img, size_t n)
{
    fw_info_t fi;
    return info_of(img, n, &fi) == 0 ? fi.reserved[1] : 0u;
}

uint32_t lu_flags(const uint8_t *img, size_t n)
{
    fw_info_t fi;
    return info_of(img, n, &fi) == 0 ? fi.reserved[0] : 0u;
}

int lu_mem_read(void *ctx, uint32_t off, uint8_t *dst, uint32_t n)
{
    memcpy(dst, (const uint8_t *)ctx + off, n);
    return 0;
}

/* Chunks of 256 bytes, each overlapping the previous by key_len - 1, so a key across a chunk edge
   is found. 1 = found, 0 = not, -1 = a read failed. */
int lu_find(lu_read_fn read, void *ctx, uint32_t total, const uint8_t *key, uint32_t key_len)
{
    uint8_t buf[256];
    if (key_len == 0 || key_len > 64u || total < key_len) return 0;
    for (uint32_t off = 0;; off += sizeof(buf) - (key_len - 1u)) {
        uint32_t n = total - off < sizeof(buf) ? total - off : (uint32_t)sizeof(buf);
        if (read(ctx, off, buf, n) != 0) return -1;
        for (uint32_t i = 0; i + key_len <= n; i++)
            if (buf[i] == key[0] && memcmp(buf + i, key, key_len) == 0) return 1;
        if (off + n >= total) return 0;
    }
}

uint32_t lu_crc32_more(uint32_t crc, const uint8_t *p, size_t n)
{
    uint32_t c = ~crc;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

uint32_t lu_crc32(const uint8_t *p, size_t n) { return lu_crc32_more(0u, p, n); }

/* A loader: fw_info layout 3 for 1024 KB parts, enforcing signatures, a stack in SRAM and a reset
   handler inside the loader area. */
static bool is_loader(const uint8_t *img)
{
    fw_info_t fi;
    if (info_of(img, LU_SIZE, &fi) != 0 || fi.min_flash_kb != FW_INFO_MIN_FLASH_KB ||
        !(fi.reserved[0] & FW_INFO_FLAG_ENFORCES_SIG))
        return false;
    uint32_t sp, pc;
    memcpy(&sp, img, 4);
    memcpy(&pc, img + 4, 4);
    return sp > RAM_LO && sp <= RAM_HI && (pc & 1u) && pc > FW_IMAGE_FLASH_BASE &&
           pc < FW_IMAGE_FLASH_BASE + FW_IMAGE_LOADER_SIZE;
}

lu_verdict_t lu_decide(const lu_input_t *in, lu_detail_t *out)
{
    out->cand_version = in->cand ? lu_version(in->cand, LU_SIZE) : 0u;
    out->missing = -1;
    if (!in->loader_present) return LU_NO_LOADER;
    if (in->busy) return LU_BUSY;
    if (in->low_supply) return LU_LOW_SUPPLY;
    if (!in->confirmed) return LU_NOT_CONFIRMED;
    if (in->format < 1 || !in->cand) return LU_UNSIGNED;
    if (in->require_pq && in->format != 2) return LU_NEED_FORMAT2;
    if (!is_loader(in->cand)) return LU_BAD_IMAGE;
    if (!(lu_flags(in->cand, LU_SIZE) & FW_INFO_FLAG_LOADER_POLICY)) return LU_NO_POLICY;
    if (in->cur_same) return LU_SAME;
    if (out->cand_version < in->cur_version) return LU_DOWNGRADE;
    for (size_t i = 0; i < in->nkeys; i++) {
        if (lu_find(lu_mem_read, (void *)in->cand, LU_SIZE, in->keys[i].bytes, in->keys[i].len) != 1) {
            out->missing = (int)i;
            return LU_MISSING_KEY;
        }
    }
    return LU_OK;
}

const char *lu_verdict_name(lu_verdict_t v)
{
    switch (v) {
    case LU_OK:            return "ok";
    case LU_SAME:          return "same";
    case LU_NO_LOADER:     return "no-loader";
    case LU_NOT_CONFIRMED: return "not-confirmed";
    case LU_UNSIGNED:      return "unsigned";
    case LU_NEED_FORMAT2:  return "need-format2";
    case LU_BAD_IMAGE:     return "bad-image";
    case LU_NO_POLICY:     return "no-policy";
    case LU_DOWNGRADE:     return "downgrade";
    case LU_MISSING_KEY:   return "missing-key";
    case LU_LOW_SUPPLY:    return "low-supply";
    case LU_BUSY:          return "busy";
    }
    return "?";
}

lu_write_t lu_write(const lu_flash_t *io, const uint32_t *img, uint32_t crc, unsigned *written)
{
    unsigned w = 0;
    if (written) *written = 0;
    if (lu_crc32((const uint8_t *)img, LU_SIZE) != crc) return LU_W_RAM;
    for (unsigned s = 0; s < LU_SECTORS; s++) {
        const uint32_t *src = img + s * (LU_SECTOR / 4u);
        if (io->equal(io->ctx, s, src) == 0) continue;
        bool done = false;
        for (unsigned t = 0; t < LU_TRIES && !done; t++) {
            if (io->erase(io->ctx, s) != 0) continue;
            if (io->program(io->ctx, s, src) != 0) continue;
            done = io->equal(io->ctx, s, src) == 0;
        }
        w++;
        if (written) *written = w;
        if (!done) return LU_W_FAILED;
    }
    if (w == 0) return LU_W_SAME;
    uint32_t got = 0;
    if (io->crc(io->ctx, &got) != 0 || got != crc) return LU_W_FAILED;
    return LU_W_OK;
}
