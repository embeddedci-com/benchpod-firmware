/*
 * boot_log.h: the firmware install state shared by the loader and the app
 * (docs/design/ota-fallback.md, "Decisions").
 *
 * The log is one 8 KB internal flash sector of 16-byte records, in the persistence area (BL_REF_OFF, a
 * 2 MB-reference offset as in flash_layout.h: 0x081F0000 on a 2 MB part, 0x080F0000 on a 1 MB part;
 * bank 2 on both, not cached). appended in order
 * and never rewritten: each record is one flash quad-word, programmed once. A record carries a
 * check word, so a record torn by a power cut (or one that reads back with an ECC error) is skipped.
 * The state is a replay of the log. Erased (all 0xFF) ends the log.
 *
 * Firmware images live in two W25Q slots (BL_SLOTS): the app writes an update into the slot that
 * does not hold the confirmed image and appends PENDING; the loader installs it and appends TRIAL;
 * every boot of a trial image appends ATTEMPT; the app appends CONFIRM once it is healthy. After
 * BL_MAX_ATTEMPTS boots without CONFIRM, or an APP_FAIL from the app, the loader copies the
 * confirmed slot back (REJECT + RESTORED).
 *
 * A firmware installed outside the loader (USB DFU, or the in-place updater of a firmware from
 * before the loader) leaves the log naming an older image. At boot the app compares the running
 * app with the slot the log names and appends UNTRACKED when they differ: no rollback source. Before
 * the next update the app copies the running image into the rollback slot and appends BACKUP,
 * BACKUP_X (its sha256 prefix, BL_HASH_BYTES) and CONFIRM. That copy carries no signature; the
 * loader restores it only while its sha256 matches the prefix pinned in internal flash.
 *
 * Signature policy (docs/design/firmware-signing.md, "Locking the signature policy"): POLICY
 * (arg BL_POLICY_PQ) latches "format 2 required", REVOKE + REVOKE_X name a key nobody may sign
 * with any more. Both only add restrictions. Automatic compaction refuses a locked log.
 * Older versions wrote the
 * policy bits into the new header (its arg; a POLICY record follows as a second copy) and the
 * revocations right after that. Only the USB console's `sig-lock clear confirm`
 * (bl_app_clear_policy) or a chip erase clears them: the ROM DFU maps bank 1 only, so it cannot
 * reach this sector. The loader and app read them at every boot and hand them to fw_sign. Replay also collects them from a
 * sector it cannot otherwise use (a header lost to a power cut during compaction).
 *
 * Everything here is pure: flash, the W25Q and the app check come in through bl_io_t, so the host
 * tests can cut the power at every step (test/test_boot_log.c).
 */
#ifndef BOOT_LOG_H
#define BOOT_LOG_H

#include <stdbool.h>
#include <stdint.h>

#define BL_REF_OFF       0x1F0000u     /* the sector the OTA self-test used before the loader */
#define BL_SECTOR_BYTES  0x2000u
#define BL_REC_SIZE      16u
#define BL_MAX_RECS      (BL_SECTOR_BYTES / BL_REC_SIZE)
#define BL_MAGIC         0x4C424F42u   /* "BOBL" */

#define BL_SLOTS         2u            /* 0: W25Q "fw", 1: W25Q "fw-b" */
#define BL_NONE          0xFFu
#define BL_MAX_ATTEMPTS  3u            /* boots of a trial image before it is rolled back */
#define BL_SPARE_RECS    16u           /* the app compacts the log when fewer are free */

enum {
    BL_K_HEADER   = 1,   /* record 0: tag BL_MAGIC, arg the BL_POLICY_* bits carried over */
    BL_K_PENDING  = 2,   /* app: slot holds an update to install (tag: its sha256 prefix) */
    BL_K_TRIAL    = 3,   /* loader: installed slot, now on trial */
    BL_K_ATTEMPT  = 4,   /* loader: one boot of the trial image */
    BL_K_CONFIRM  = 5,   /* app: the trial image is healthy; slot is the rollback source now */
    BL_K_REJECT   = 6,   /* loader: the pending or trial image in slot is given up */
    BL_K_RESTORED = 7,   /* loader: slot copied back into the app area; it is the confirmed one */
    BL_K_APP_FAIL = 8,   /* app: the trial image cannot run (safe mode): roll back now */
    BL_K_BOARD    = 9,   /* app: the W25Q and PSRAM chip-select pins (bl_pins_*) */
    BL_K_UNTRACKED = 10, /* app: the running app is not the image of the slot the log names */
    BL_K_BACKUP   = 11,  /* app: slot holds a copy of the running image; sha256 bytes 0..5 */
    BL_K_BACKUP_X = 12,  /* app: the same copy, sha256 bytes 6..11 (completes the pin) */
    BL_K_POLICY   = 13,  /* app: arg BL_POLICY_* bits latched on for good */
    BL_K_REVOKE   = 14,  /* app: slot = key kind (BL_KEY_*, 0..2), tag = key id bytes 0..3, arg = 4..5 */
    BL_K_REVOKE_X = 15,  /* app: the same key, tag = bytes 0..3 again, arg = 6..7 (completes it) */
};

#define BL_POLICY_PQ     0x0001u       /* format 1 (Ed25519-only) manifests are refused */
#define BL_KEY_ED25519   0u            /* fw_sign key kinds */
#define BL_KEY_LMS       1u            /* an HSS root key */
#define BL_KEY_LMS_L1    2u            /* an HSS release (level-1) key */
#define BL_KEY_ID_LEN    8u            /* FW_SIGN_KEY_ID_LEN, FW_SIGN_LMS_KEY_ID_LEN */
#define BL_MAX_REVOKED   8u

#define BL_HASH_BYTES    12u           /* sha256 prefix pinned for an unsigned backup (96 bits) */

/* What the loader finds in a slot (bl_io_t.slot_check). */
enum {
    BL_SLOT_BAD      = 0,   /* empty, torn, sha256 mismatch, or not a loader-era app */
    BL_SLOT_SIGNED   = 1,   /* intact and signed (fw_sign) */
    BL_SLOT_UNSIGNED = 2,   /* intact, no valid signature: usable only as the pinned backup */
};

typedef struct {
    uint8_t  kind;
    uint8_t  slot;       /* 0..BL_SLOTS-1, or BL_NONE */
    uint16_t arg;        /* BL_K_BOARD: the pins */
    uint32_t tag;        /* the first 4 bytes of the slot image's sha256, little-endian */
    uint32_t seq;        /* counts up from the header */
    uint32_t check;      /* bl_rec_check() */
} bl_rec_t;

typedef struct {
    bool     formatted;      /* record 0 is a header */
    uint16_t used;           /* records written, torn ones too: the next append goes here */
    uint32_t seq;            /* the last record's seq */
    uint8_t  confirmed;      /* slot holding the image to roll back to, BL_NONE when unknown */
    uint32_t confirmed_tag;
    uint8_t  pending;        /* slot waiting to be installed */
    uint32_t pending_tag;
    uint8_t  trial;          /* slot of the image on trial */
    uint32_t trial_tag;
    uint8_t  attempts;       /* boots of the trial image so far */
    bool     app_failed;     /* the trial image asked to be rolled back */
    uint8_t  rolled_back;    /* slot of the last image given up, BL_NONE: for status */
    bool     untracked;      /* the running app is in no slot (status only) */
    uint8_t  pin_slot;       /* slot of the unsigned backup the loader may restore, or BL_NONE */
    uint8_t  pin[BL_HASH_BYTES];
    uint8_t  pin_lo_slot;    /* BACKUP seen, BACKUP_X not yet */
    bool     board_set;
    uint16_t board_pins;
    uint16_t policy;         /* BL_POLICY_* bits latched on */
    uint8_t  n_revoked;
    struct { uint8_t kind; uint8_t id[BL_KEY_ID_LEN]; } revoked[BL_MAX_REVOKED];
    uint8_t  rv_lo_kind;     /* REVOKE seen, REVOKE_X not yet (BL_NONE: none) */
    uint8_t  rv_lo[6];
} bl_state_t;

/* Chip-select pins of the W25Q and the PSRAM, for the loader (digital v4 moved them). A pin is
   (port index << 4) | pin number, port index 0 = GPIOA. */
#define BL_PIN(port, pin)          ((uint8_t)(((port) << 4) | ((pin) & 0xFu)))
#define BL_PINS(flash_cs, psram_cs) ((uint16_t)((flash_cs) | ((uint16_t)(psram_cs) << 8)))
#define BL_PINS_DEFAULT            BL_PINS(BL_PIN(4, 3), BL_PIN(4, 4))   /* PE3, PE4 */

uint32_t bl_rec_check(const bl_rec_t *r);
void     bl_rec_make(bl_rec_t *r, uint8_t kind, uint8_t slot, uint16_t arg, uint32_t tag, uint32_t seq);
bool     bl_rec_erased(const bl_rec_t *r);
/* Little-endian sha256 prefix used as a slot tag. */
uint32_t bl_tag(const uint8_t sha256[32]);

/* Read record `idx`: 0 = read (may still be invalid), -1 = unreadable (ECC error). */
typedef int (*bl_read_fn)(void *ctx, uint16_t idx, bl_rec_t *out);

void bl_replay(bl_read_fn rd, void *ctx, bl_state_t *st);

typedef struct {
    void *ctx;
    bl_read_fn read;
    int  (*program)(void *ctx, uint16_t idx, const bl_rec_t *r);  /* one record; 0 = ok */
    int  (*erase)(void *ctx);                                     /* the whole sector; 0 = ok */
    /* Loader only (NULL in the app): */
    bool (*app_ok)(void *ctx);                                 /* app CRC and fw_info */
    /* BL_SLOT_*: the slot's sha256, app layout and signed manifest; sha: its first bytes. */
    int  (*slot_check)(void *ctx, uint8_t slot, uint8_t sha[BL_HASH_BYTES]);
    int  (*copy)(void *ctx, uint8_t slot);                     /* slot's app part into the app area */
} bl_io_t;

/* Append one record, compacting the log first when it is full. Updates `st`. 0 = ok. */
int bl_append(const bl_io_t *io, bl_state_t *st, uint8_t kind, uint8_t slot, uint16_t arg, uint32_t tag);
/* Refuse locked logs. Otherwise erase and write the header and records that rebuild `st`. 0 = ok. */
int bl_compact(const bl_io_t *io, bl_state_t *st);

/* ---- loader ---- */
typedef enum {
    BL_BOOT_APP,         /* jump to the app */
    BL_BOOT_DFU,         /* no runnable app and nothing to restore: ROM USB DFU */
} bl_boot_t;

typedef struct {
    bl_boot_t boot;
    bool      wrote_app; /* the app area was rewritten (the loader resets before the jump) */
} bl_result_t;

bl_result_t bl_loader_run(const bl_io_t *io);

/* ---- app ---- */
/* The slot the running image came from (the trial or the confirmed one), or BL_NONE. */
uint8_t bl_running_slot(const bl_state_t *st);
/* Boot: `matches` = the running app is the image in bl_running_slot(). When it is not, append
   UNTRACKED (installed by DFU or by an older firmware: no rollback source). 1 = appended. */
int bl_app_check_running(const bl_io_t *io, bl_state_t *st, bool matches);
/* Before an update: no slot holds the running image, so it must be copied into
   bl_app_backup_slot() first (then bl_app_mark_backup), or the update has nothing to roll back to. */
bool bl_app_needs_backup(const bl_state_t *st);
/* Check before touching either W25Q firmware slot. */
/* Physical records remaining, including the trial/rollback reserve. */
unsigned bl_free_records(const bl_state_t *st);
const char *bl_service_state(const bl_state_t *st);
bool bl_app_update_room(const bl_state_t *st);
uint8_t bl_app_backup_slot(const bl_state_t *st);
/* The copy of the running image (sha256 `sha`) is in `slot`: pin it and make it the rollback
   source (BACKUP, BACKUP_X, CONFIRM). 0 = ok. */
int bl_app_mark_backup(const bl_io_t *io, bl_state_t *st, uint8_t slot, const uint8_t sha[32]);
/* The slot an update may be written into, or BL_NONE while an image is on trial or pending. */
uint8_t bl_app_target_slot(const bl_state_t *st);
/* After the update is in `slot` (committed): append PENDING, compacting first if room is short. */
int bl_app_mark_pending(const bl_io_t *io, bl_state_t *st, uint8_t slot, uint32_t tag);
/* boot_guard_healthy(): confirm the trial image. 1 = confirmed now, 0 = nothing on trial, <0 error. */
int bl_app_confirm(const bl_io_t *io, bl_state_t *st);
/* Safe mode on a trial image: ask the loader to roll back. 1 = asked (reset next), 0 = no trial. */
int bl_app_fail(const bl_io_t *io, bl_state_t *st);
/* Record the chip-select pins when the log does not hold these yet. */
int bl_app_set_board(const bl_io_t *io, bl_state_t *st, uint16_t pins);
/* Latch BL_POLICY_PQ: from now on the loader and the app refuse format 1 manifests. 0 = ok (also
   when it already was). */
int bl_app_require_pq(const bl_io_t *io, bl_state_t *st);
/* Revoke the key `id` of `kind` (BL_KEY_*). 0 = ok (also when it already was), -1 = flash error,
   -2 = BL_MAX_REVOKED keys are revoked already. Whether it may be revoked (a built-in key, not
   the last one of its kind) is fw_sign_revoke_check's call, before this. */
int bl_app_revoke(const bl_io_t *io, bl_state_t *st, uint8_t kind, const uint8_t id[BL_KEY_ID_LEN]);
bool bl_revoked(const bl_state_t *st, uint8_t kind, const uint8_t id[BL_KEY_ID_LEN]);
/* The USB console's `sig-lock clear confirm` (physical access only): rewrite the log like a
   compaction, keeping the install state but no policy records. A power cut leaves the policy
   either all there (the erase had not finished) or gone. 0 = cleared (or nothing to clear). */
int bl_app_clear_policy(const bl_io_t *io, bl_state_t *st);

/* "confirmed", "trial", "pending", "rolled-back" or "none" (also after UNTRACKED), for status. */
const char *bl_state_name(const bl_state_t *st);

#endif /* BOOT_LOG_H */
