/*
 * loader_update.h: replace the first-stage loader from the running app (docs/design/ota-fallback.md,
 * "Loader update"; the loader_update command, fw_boot_loader_update).
 *
 * The release file is loader + app, and its signed manifest covers every byte of it. The loader's
 * own install never writes the loader part. loader_update does, deliberately: it takes the loader
 * part of the running firmware's own W25Q slot, hashes the whole slot again and checks its manifest
 * again (so the bytes in RAM are the signed ones), runs the checks below, then rewrites internal
 * flash sectors 0..2 in one pass.
 *
 * Everything here is pure (host-tested in test/test_loader_update.c, with a power cut at every
 * step of the write): the decision (lu_decide) and the write sequence (lu_write) over a flash
 * interface. src/loader_update_hw.c is the register-level flash side; fw_boot.c gathers the inputs.
 */
#ifndef LOADER_UPDATE_H
#define LOADER_UPDATE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LU_SECTOR       0x2000u
#define LU_SECTORS      3u
#define LU_SIZE         (LU_SECTOR * LU_SECTORS)    /* FW_IMAGE_LOADER_SIZE */

/* The loader's version: reserved[1] of its fw_info block (0 in the app's block is its length, so
   only the loader's block at 0x400 means this). Loaders before loader_update existed carry 0. */
uint32_t lu_version(const uint8_t *img, size_t n);
/* reserved[0] of a loader image's fw_info block (FW_INFO_FLAG_*), 0 without a block. */
uint32_t lu_flags(const uint8_t *img, size_t n);
/* Does a loader image carry these key bytes (an Ed25519 public key, 32 B, or an HSS root, 56 B)?
   The keys are built into the loader as raw tables (fw_sign.c), so a loader trusts a key exactly
   when its bytes appear in the image. `read` fetches bytes of the image (memory or flash). */
typedef int (*lu_read_fn)(void *ctx, uint32_t off, uint8_t *dst, uint32_t n);
int  lu_find(lu_read_fn read, void *ctx, uint32_t total, const uint8_t *key, uint32_t key_len);
int  lu_mem_read(void *ctx, uint32_t off, uint8_t *dst, uint32_t n);   /* ctx = the image */
/* CRC-32 (IEEE, reflected) of `n` bytes; _more continues one (start from 0). */
uint32_t lu_crc32(const uint8_t *p, size_t n);
uint32_t lu_crc32_more(uint32_t crc, const uint8_t *p, size_t n);

/* ---- the decision ---- */

typedef enum {
    LU_OK = 0,          /* write it */
    LU_SAME,            /* the running loader is this one already: nothing to do */
    LU_NO_LOADER,       /* no loader below the app (EMC test build, app-only SWD image) */
    LU_NOT_CONFIRMED,   /* the running firmware is on trial, pending, or was installed outside the loader */
    LU_UNSIGNED,        /* its slot has no manifest that verifies now (DFU-installed, a backup copy) */
    LU_NEED_FORMAT2,    /* the PQ latch is on and the slot's manifest is format 1 */
    LU_BAD_IMAGE,       /* the candidate is not a loader (fw_info, vectors) */
    LU_NO_POLICY,       /* the candidate does not read the boot log's signature policy */
    LU_DOWNGRADE,       /* the candidate's version is below the running loader's */
    LU_MISSING_KEY,     /* the candidate lacks a key the app trusts (detail.missing) */
    LU_LOW_SUPPLY,      /* VDD under the PVD threshold */
    LU_BUSY,            /* something holds the flash or the W25Q/PSRAM bus (input.busy) */
} lu_verdict_t;

typedef struct {
    uint8_t        kind;          /* FW_SIGN_KEY_ED25519 or FW_SIGN_KEY_LMS */
    uint8_t        id[8];
    const uint8_t *bytes;         /* the public key */
    uint8_t        len;           /* 32 or 56 */
} lu_key_t;

typedef struct {
    bool            loader_present;
    bool            confirmed;     /* running image confirmed and the one its slot holds */
    int             format;        /* the slot's manifest, verified now: 0 none, 1, 2 */
    bool            require_pq;    /* the boot log's PQ latch */
    bool            low_supply;
    const char     *busy;          /* NULL, or what holds the bus or the flash */
    const uint8_t  *cand;          /* the candidate loader, LU_SIZE bytes (from the slot, verified) */
    uint32_t        cur_version;   /* the running loader's (lu_version; 0 when unreadable) */
    bool            cur_same;      /* the running loader is byte for byte the candidate */
    const lu_key_t *keys;          /* every key the app trusts now (built in, not revoked) */
    size_t          nkeys;
} lu_input_t;

typedef struct {
    uint32_t cand_version;
    int      missing;              /* index into keys of the first one the candidate lacks, or -1 */
} lu_detail_t;

lu_verdict_t lu_decide(const lu_input_t *in, lu_detail_t *out);
/* A short word for status: "ok", "same", "no-loader", "not-confirmed", "unsigned", "need-format2",
   "bad-image", "no-policy", "downgrade", "missing-key", "low-supply", "busy". */
const char *lu_verdict_name(lu_verdict_t v);

/* ---- the write ---- */

typedef struct {
    void *ctx;
    int  (*erase)(void *ctx, unsigned sector);                          /* 0 = ok */
    int  (*program)(void *ctx, unsigned sector, const uint32_t *src);   /* LU_SECTOR bytes; 0 = ok */
    /* 0 = the sector reads back (no ECC error) and equals src. */
    int  (*equal)(void *ctx, unsigned sector, const uint32_t *src);
    /* lu_crc32 of the whole loader area as it reads now; -1 = unreadable. */
    int  (*crc)(void *ctx, uint32_t *out);
} lu_flash_t;

typedef enum {
    LU_W_OK = 0,        /* written and read back, CRC matches */
    LU_W_SAME,          /* every sector held the bytes already: nothing written */
    LU_W_RAM,           /* the buffer's CRC changed before the first erase: nothing written */
    LU_W_FAILED,        /* a sector would not take the bytes, or the final CRC differs: the loader is
                           damaged until a retry succeeds (or DFU) */
} lu_write_t;

#define LU_TRIES 3u

/* Rewrite the loader area with `img` (LU_SIZE bytes, word-aligned), whose lu_crc32 is `crc`:
   checked again before the first erase and over the flash at the end. Each sector already equal
   is skipped; the others are erased, programmed and read back, up to LU_TRIES times. `written`
   (may be NULL) gets the number of sectors rewritten. No logging, no allocation: the caller runs
   it with interrupts off. */
lu_write_t lu_write(const lu_flash_t *io, const uint32_t *img, uint32_t crc, unsigned *written);

#endif /* LOADER_UPDATE_H */
