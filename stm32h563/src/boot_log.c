/*
 * boot_log.c: install, trial, confirm and rollback state (see boot_log.h).
 *
 * Pure C with no library calls: the loader links it with no C library setup.
 */
#include "boot_log.h"

uint32_t bl_rec_check(const bl_rec_t *r)
{
    uint32_t x = (uint32_t)r->kind | ((uint32_t)r->slot << 8) | ((uint32_t)r->arg << 16);
    x = (x ^ BL_MAGIC) * 0x9E3779B1u;
    x = (x ^ r->tag ^ (x >> 15)) * 0x85EBCA77u;
    x = (x ^ r->seq ^ (x >> 13)) * 0xC2B2AE3Du;
    return x ^ (x >> 16);
}

void bl_rec_make(bl_rec_t *r, uint8_t kind, uint8_t slot, uint16_t arg, uint32_t tag, uint32_t seq)
{
    r->kind = kind;
    r->slot = slot;
    r->arg = arg;
    r->tag = tag;
    r->seq = seq;
    r->check = bl_rec_check(r);
}

bool bl_rec_erased(const bl_rec_t *r)
{
    const uint32_t *w = (const uint32_t *)r;
    return w[0] == 0xFFFFFFFFu && w[1] == 0xFFFFFFFFu && w[2] == 0xFFFFFFFFu && w[3] == 0xFFFFFFFFu;
}

uint32_t bl_tag(const uint8_t sha256[32])
{
    return (uint32_t)sha256[0] | ((uint32_t)sha256[1] << 8) | ((uint32_t)sha256[2] << 16) |
           ((uint32_t)sha256[3] << 24);
}

static void state_empty(bl_state_t *st)
{
    st->formatted = false;
    st->used = 0;
    st->seq = 0;
    st->confirmed = BL_NONE;
    st->confirmed_tag = 0;
    st->pending = BL_NONE;
    st->pending_tag = 0;
    st->trial = BL_NONE;
    st->trial_tag = 0;
    st->attempts = 0;
    st->app_failed = false;
    st->rolled_back = BL_NONE;
    st->untracked = false;
    st->pin_slot = BL_NONE;
    st->pin_lo_slot = BL_NONE;
    for (unsigned i = 0; i < BL_HASH_BYTES; i++) st->pin[i] = 0;
    st->board_set = false;
    st->board_pins = 0;
    st->policy = 0;
    st->n_revoked = 0;
    st->rv_lo_kind = BL_NONE;
}

bool bl_revoked(const bl_state_t *st, uint8_t kind, const uint8_t id[BL_KEY_ID_LEN])
{
    for (unsigned i = 0; i < st->n_revoked; i++) {
        if (st->revoked[i].kind != kind) continue;
        unsigned j = 0;
        while (j < BL_KEY_ID_LEN && st->revoked[i].id[j] == id[j]) j++;
        if (j == BL_KEY_ID_LEN) return true;
    }
    return false;
}

static void add_revoked(bl_state_t *st, uint8_t kind, const uint8_t id[BL_KEY_ID_LEN])
{
    if (bl_revoked(st, kind, id) || st->n_revoked >= BL_MAX_REVOKED) return;
    st->revoked[st->n_revoked].kind = kind;
    for (unsigned j = 0; j < BL_KEY_ID_LEN; j++) st->revoked[st->n_revoked].id[j] = id[j];
    st->n_revoked++;
}

static void end_trial(bl_state_t *st)
{
    st->trial = BL_NONE;
    st->trial_tag = 0;
    st->attempts = 0;
    st->app_failed = false;
}

/* One valid record's effect on the state. */
static void apply(bl_state_t *st, const bl_rec_t *r)
{
    uint8_t s = r->slot;
    if (r->kind == BL_K_REVOKE || r->kind == BL_K_REVOKE_X) {
        if (s > BL_KEY_LMS_L1) return;   /* REVOKE's slot is the key kind */
    } else if (r->kind != BL_K_BOARD && r->kind != BL_K_UNTRACKED && r->kind != BL_K_POLICY &&
               s >= BL_SLOTS) {
        return;
    }
    switch (r->kind) {
    case BL_K_PENDING:
        st->pending = s;
        st->pending_tag = r->tag;
        if (st->pin_slot == s) st->pin_slot = BL_NONE;   /* the backup is being overwritten */
        break;
    case BL_K_TRIAL:
        st->trial = s;
        st->trial_tag = r->tag;
        st->attempts = 0;
        st->app_failed = false;
        st->rolled_back = BL_NONE;
        if (st->pending == s) st->pending = BL_NONE;
        break;
    case BL_K_ATTEMPT:
        if (st->trial == s && st->attempts < 0xFFu) st->attempts++;
        break;
    case BL_K_CONFIRM:
        st->confirmed = s;
        st->confirmed_tag = r->tag;
        if (st->trial == s) end_trial(st);
        st->rolled_back = BL_NONE;
        st->untracked = false;
        break;
    case BL_K_REJECT:
        if (st->trial == s) end_trial(st);
        if (st->pending == s) st->pending = BL_NONE;
        st->rolled_back = s;
        break;
    case BL_K_RESTORED:
        st->confirmed = s;
        st->confirmed_tag = r->tag;
        end_trial(st);
        if (st->pending == s) st->pending = BL_NONE;
        break;
    case BL_K_APP_FAIL:
        if (st->trial == s) st->app_failed = true;
        break;
    case BL_K_BOARD:
        st->board_set = true;
        st->board_pins = r->arg;
        break;
    case BL_K_UNTRACKED:
        st->confirmed = BL_NONE;
        st->confirmed_tag = 0;
        end_trial(st);
        st->rolled_back = BL_NONE;
        st->pin_slot = BL_NONE;
        st->pin_lo_slot = BL_NONE;
        st->untracked = true;
        break;
    case BL_K_BACKUP:
        st->pin_slot = BL_NONE;
        st->pin_lo_slot = s;
        for (unsigned i = 0; i < 4u; i++) st->pin[i] = (uint8_t)(r->tag >> (8u * i));
        st->pin[4] = (uint8_t)r->arg;
        st->pin[5] = (uint8_t)(r->arg >> 8);
        break;
    case BL_K_BACKUP_X:
        if (st->pin_lo_slot != s) break;   /* its BACKUP was torn: no pin */
        for (unsigned i = 0; i < 4u; i++) st->pin[6u + i] = (uint8_t)(r->tag >> (8u * i));
        st->pin[10] = (uint8_t)r->arg;
        st->pin[11] = (uint8_t)(r->arg >> 8);
        st->pin_slot = s;
        st->pin_lo_slot = BL_NONE;
        break;
    case BL_K_POLICY:
        st->policy |= r->arg;
        break;
    case BL_K_REVOKE:
        st->rv_lo_kind = s;
        for (unsigned i = 0; i < 4u; i++) st->rv_lo[i] = (uint8_t)(r->tag >> (8u * i));
        st->rv_lo[4] = (uint8_t)r->arg;
        st->rv_lo[5] = (uint8_t)(r->arg >> 8);
        break;
    case BL_K_REVOKE_X: {
        if (st->rv_lo_kind != s) break;   /* its REVOKE was torn: nothing revoked */
        uint8_t id[BL_KEY_ID_LEN];
        for (unsigned i = 0; i < 6u; i++) id[i] = st->rv_lo[i];
        for (unsigned i = 0; i < 4u; i++)
            if ((uint8_t)(r->tag >> (8u * i)) != id[i]) return;
        id[6] = (uint8_t)r->arg;
        id[7] = (uint8_t)(r->arg >> 8);
        add_revoked(st, s, id);
        st->rv_lo_kind = BL_NONE;
        break;
    }
    default:
        break;
    }
}

static bool policy_kind(uint8_t k)
{
    return k == BL_K_POLICY || k == BL_K_REVOKE || k == BL_K_REVOKE_X;
}

void bl_replay(bl_read_fn rd, void *ctx, bl_state_t *st)
{
    state_empty(st);
    /* foreign: no usable header. The sector is new, or a power cut hit a compaction (its erase,
       or before the header went in): the policy records that are still intact anywhere in it are
       collected, since they only ever add a restriction, and a locked sector needs explicit maintenance. */
    bool foreign = false;
    for (uint16_t i = 0; i < BL_MAX_RECS; i++) {
        bl_rec_t r;
        int rc = rd(ctx, i, &r);
        bool erased = rc == 0 && bl_rec_erased(&r);
        bool ok = rc == 0 && !erased && r.check == bl_rec_check(&r);
        if (foreign) {
            if (ok && policy_kind(r.kind)) apply(st, &r);
            continue;
        }
        if (erased) {
            if (i == 0) { foreign = true; continue; }
            break;
        }
        st->used = (uint16_t)(i + 1u);
        if (i == 0) {
            if (!ok || r.kind != BL_K_HEADER || r.tag != BL_MAGIC) {
                st->used = BL_MAX_RECS;   /* not ours: nothing can be appended before an erase */
                foreign = true;
                continue;
            }
            st->formatted = true;
            st->seq = r.seq;
            st->policy |= r.arg;   /* compaction carries the policy bits in the header */
            continue;
        }
        if (!ok) continue;               /* torn by a power cut, or an ECC error: skipped */
        st->seq = r.seq;
        apply(st, &r);
    }
}

/* Program record `used` and count it whatever happens (a failed program may have left a torn
   quad-word there, which no later write may touch). */
static int put(const bl_io_t *io, bl_state_t *st, uint8_t kind, uint8_t slot, uint16_t arg, uint32_t tag)
{
    if (st->used >= BL_MAX_RECS) return -1;
    bl_rec_t r;
    bl_rec_make(&r, kind, slot, arg, tag, st->seq + 1u);
    int rc = io->program(io->ctx, st->used, &r);
    st->used++;
    st->seq++;
    if (rc == 0) apply(st, &r);
    return rc;
}

static uint32_t le32(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

/* BACKUP + BACKUP_X: the first BL_HASH_BYTES of the backup's sha256. */
static int put_pin(const bl_io_t *io, bl_state_t *st, uint8_t slot, const uint8_t *h)
{
    int rc = put(io, st, BL_K_BACKUP, slot, (uint16_t)(h[4] | (h[5] << 8)), le32(h));
    if (rc == 0) rc = put(io, st, BL_K_BACKUP_X, slot, (uint16_t)(h[10] | (h[11] << 8)), le32(h + 6));
    return rc;
}

/* REVOKE + REVOKE_X: one key id. */
static int put_revoke(const bl_io_t *io, bl_state_t *st, uint8_t kind, const uint8_t *id)
{
    int rc = put(io, st, BL_K_REVOKE, kind, (uint16_t)(id[4] | (id[5] << 8)), le32(id));
    if (rc == 0) rc = put(io, st, BL_K_REVOKE_X, kind, (uint16_t)(id[6] | (id[7] << 8)), le32(id));
    return rc;
}

/* keep_policy false: bl_app_clear_policy, the same rewrite without the policy records. */
static int compact(const bl_io_t *io, bl_state_t *st, bool keep_policy)
{
    /* This is the only policy sector. Never erase it automatically while
       locked, even on a damaged header. Pending installs already reserve
       BL_SPARE_RECS so the loader can finish a trial or roll it back. */
    if (keep_policy && (st->policy || st->n_revoked)) return -1;
    bl_state_t old = *st;
    /* A foreign sector has no trustworthy install state. Restrictions have
       either stopped the operation above or been explicitly cleared. */
    if (!old.formatted) state_empty(&old);
    state_empty(st);
    st->used = BL_MAX_RECS;                  /* unusable until the header is in */
    if (io->erase(io->ctx) != 0) return -1;
    st->used = 0;
    bl_rec_t h;
    bl_rec_make(&h, BL_K_HEADER, BL_NONE, 0, BL_MAGIC, 0);
    int rc = io->program(io->ctx, 0, &h);
    st->used = 1;
    if (rc != 0) { st->used = BL_MAX_RECS; return -1; }
    st->formatted = true;
    if (old.board_set) rc |= put(io, st, BL_K_BOARD, BL_NONE, old.board_pins, 0);
    if (old.untracked) rc |= put(io, st, BL_K_UNTRACKED, BL_NONE, 0, 0);
    if (old.pin_slot != BL_NONE) rc |= put_pin(io, st, old.pin_slot, old.pin);
    if (old.confirmed != BL_NONE) rc |= put(io, st, BL_K_CONFIRM, old.confirmed, 0, old.confirmed_tag);
    if (old.rolled_back != BL_NONE && old.rolled_back != old.confirmed && old.trial == BL_NONE &&
        old.pending == BL_NONE)
        rc |= put(io, st, BL_K_REJECT, old.rolled_back, 0, 0);
    if (old.trial != BL_NONE) {
        rc |= put(io, st, BL_K_TRIAL, old.trial, 0, old.trial_tag);
        for (uint8_t i = 0; i < old.attempts && i < BL_MAX_ATTEMPTS; i++)
            rc |= put(io, st, BL_K_ATTEMPT, old.trial, 0, old.trial_tag);
        if (old.app_failed) rc |= put(io, st, BL_K_APP_FAIL, old.trial, 0, old.trial_tag);
    }
    if (old.pending != BL_NONE) rc |= put(io, st, BL_K_PENDING, old.pending, 0, old.pending_tag);
    return rc ? -1 : 0;
}

int bl_compact(const bl_io_t *io, bl_state_t *st) { return compact(io, st, true); }

int bl_app_clear_policy(const bl_io_t *io, bl_state_t *st)
{
    if (st->formatted && !st->policy && !st->n_revoked) return 0;
    if (compact(io, st, false) != 0) return -1;
    return st->policy == 0 && st->n_revoked == 0 ? 0 : -1;
}

int bl_append(const bl_io_t *io, bl_state_t *st, uint8_t kind, uint8_t slot, uint16_t arg, uint32_t tag)
{
    if (!st->formatted || st->used >= BL_MAX_RECS) {
        if (bl_compact(io, st) != 0) return -1;
    }
    return put(io, st, kind, slot, arg, tag);
}

/* ---- loader ---- */

/* A slot the loader may copy: signed, or (unless signed_only) the backup whose sha256 prefix is
   pinned in the log. */
static bool slot_usable(const bl_io_t *io, const bl_state_t *st, uint8_t slot, bool signed_only,
                        uint32_t *tag)
{
    uint8_t h[BL_HASH_BYTES];
    if (slot >= BL_SLOTS) return false;
    int k = io->slot_check(io->ctx, slot, h);
    if (k == BL_SLOT_UNSIGNED) {
        if (signed_only || st->pin_slot != slot) return false;
        for (unsigned i = 0; i < BL_HASH_BYTES; i++)
            if (h[i] != st->pin[i]) return false;
    } else if (k != BL_SLOT_SIGNED) {
        return false;
    }
    *tag = le32(h);
    return true;
}

/* Copy `slot` back into the app area. need_tag: it must still hold the image with that tag (a
   rollback to the confirmed image). On success the trial, if any, is rejected and the slot is
   the confirmed one. */
static bool restore(const bl_io_t *io, bl_state_t *st, uint8_t slot, bool need_tag, uint32_t want,
                    bl_result_t *res)
{
    uint32_t tag = 0;
    if (!slot_usable(io, st, slot, false, &tag)) return false;
    if (need_tag && tag != want) return false;
    res->wrote_app = true;
    if (io->copy(io->ctx, slot) != 0 || !io->app_ok(io->ctx)) return false;
    if (st->trial != BL_NONE) (void)bl_append(io, st, BL_K_REJECT, st->trial, 0, st->trial_tag);
    (void)bl_append(io, st, BL_K_RESTORED, slot, 0, tag);
    return true;
}

bl_result_t bl_loader_run(const bl_io_t *io)
{
    bl_result_t res = { BL_BOOT_APP, false };
    bl_state_t st;
    bl_replay(io->read, io->ctx, &st);
    /* No log yet (a new pod, or one whose persistence sector was erased): start one. */
    if (!st.formatted) (void)bl_compact(io, &st);

    if (st.pending != BL_NONE) {
        uint8_t p = st.pending;
        uint32_t tag = 0;
        if (slot_usable(io, &st, p, true, &tag) && tag == st.pending_tag) {
            res.wrote_app = true;
            if (io->copy(io->ctx, p) == 0 && io->app_ok(io->ctx)) {
                (void)bl_append(io, &st, BL_K_TRIAL, p, 0, tag);
                (void)bl_append(io, &st, BL_K_ATTEMPT, p, 0, tag);
                return res;
            }
        }
        /* A slot that does not verify, or a copy the flash refused: give the update up. A power
           cut never gets here (it stops the loader), so it copies again on the next boot. */
        (void)bl_append(io, &st, BL_K_REJECT, p, 0, st.pending_tag);
    }

    if (st.trial != BL_NONE) {
        if (st.attempts < BL_MAX_ATTEMPTS && !st.app_failed && io->app_ok(io->ctx)) {
            (void)bl_append(io, &st, BL_K_ATTEMPT, st.trial, 0, st.trial_tag);
            return res;
        }
        if (st.confirmed != st.trial &&
            restore(io, &st, st.confirmed, true, st.confirmed_tag, &res))
            return res;
        /* Nothing to roll back to: stop counting and run what there is. */
        (void)bl_append(io, &st, BL_K_REJECT, st.trial, 0, st.trial_tag);
    }

    if (io->app_ok(io->ctx)) return res;

    /* No runnable app: the confirmed image first, then any other slot that verifies. */
    if (restore(io, &st, st.confirmed, false, 0, &res)) return res;
    for (uint8_t s = 0; s < BL_SLOTS; s++)
        if (s != st.confirmed && restore(io, &st, s, false, 0, &res)) return res;
    res.boot = BL_BOOT_DFU;
    return res;
}

/* ---- app ---- */

uint8_t bl_running_slot(const bl_state_t *st)
{
    return st->trial != BL_NONE ? st->trial : st->confirmed;
}

int bl_app_check_running(const bl_io_t *io, bl_state_t *st, bool matches)
{
    if (matches || bl_running_slot(st) == BL_NONE) return 0;
    return bl_append(io, st, BL_K_UNTRACKED, BL_NONE, 0, 0) == 0 ? 1 : -1;
}

bool bl_app_needs_backup(const bl_state_t *st)
{
    return st->trial == BL_NONE && st->confirmed == BL_NONE;
}

unsigned bl_free_records(const bl_state_t *st)
{
    return st->formatted && st->used < BL_MAX_RECS ? BL_MAX_RECS - st->used : 0;
}

const char *bl_service_state(const bl_state_t *st)
{
    if (!st->formatted) return "unformatted";
    if (!st->policy && !st->n_revoked) return "compactable";
    if (!bl_app_update_room(st)) return "required";
    /* Leave warning time for one more full trial reserve, even after a DFU backup. */
    return bl_free_records(st) < 2u * BL_SPARE_RECS + 3u ? "low" : "ok";
}

bool bl_app_update_room(const bl_state_t *st)
{
    if (!st->policy && !st->n_revoked) return true;  /* can compact */
    /* PENDING needs a full reserve after BACKUP, BACKUP_X and CONFIRM. */
    unsigned need = BL_SPARE_RECS + (bl_app_needs_backup(st) ? 3u : 0u);
    return bl_free_records(st) >= need;
}

uint8_t bl_app_backup_slot(const bl_state_t *st)
{
    return bl_app_target_slot(st) == 0u ? 1u : 0u;
}

int bl_app_mark_backup(const bl_io_t *io, bl_state_t *st, uint8_t slot, const uint8_t sha[32])
{
    if (slot >= BL_SLOTS || st->trial != BL_NONE) return -1;
    /* Keep room for PENDING after both pin records and CONFIRM. A locked log
       cannot compact. Refuse before consuming even the first record. */
    if (bl_free_records(st) < BL_SPARE_RECS + 3u) {
        if (bl_compact(io, st) != 0) return -1;
    }
    if (put_pin(io, st, slot, sha) != 0) return -1;
    if (bl_append(io, st, BL_K_CONFIRM, slot, 0, bl_tag(sha)) != 0) return -1;
    return st->confirmed == slot && st->pin_slot == slot ? 0 : -1;
}

uint8_t bl_app_target_slot(const bl_state_t *st)
{
    if (st->trial != BL_NONE) return BL_NONE;   /* confirm (or roll back) first */
    return st->confirmed == 0u ? 1u : 0u;
}

int bl_app_mark_pending(const bl_io_t *io, bl_state_t *st, uint8_t slot, uint32_t tag)
{
    if (slot >= BL_SLOTS || slot == st->confirmed) return -1;
    if (!st->formatted || BL_MAX_RECS - st->used < BL_SPARE_RECS) {
        if (bl_compact(io, st) != 0) return -1;
    }
    return bl_append(io, st, BL_K_PENDING, slot, 0, tag);
}

int bl_app_confirm(const bl_io_t *io, bl_state_t *st)
{
    if (st->trial == BL_NONE) return 0;
    if (bl_append(io, st, BL_K_CONFIRM, st->trial, 0, st->trial_tag) != 0) return -1;
    if (BL_MAX_RECS - st->used < BL_SPARE_RECS) (void)bl_compact(io, st);   /* idle now: safe */
    return 1;
}

int bl_app_fail(const bl_io_t *io, bl_state_t *st)
{
    if (st->trial == BL_NONE) return 0;
    if (st->app_failed) return 1;
    return bl_append(io, st, BL_K_APP_FAIL, st->trial, 0, st->trial_tag) == 0 ? 1 : -1;
}

int bl_app_set_board(const bl_io_t *io, bl_state_t *st, uint16_t pins)
{
    if (st->board_set ? st->board_pins == pins : pins == BL_PINS_DEFAULT) return 0;
    return bl_append(io, st, BL_K_BOARD, BL_NONE, pins, 0);
}

/* Room for `n` records without compacting in between (a pair must not straddle a compaction). */
static int room_for(const bl_io_t *io, bl_state_t *st)
{
    if (!st->formatted || BL_MAX_RECS - st->used < BL_SPARE_RECS) return bl_compact(io, st);
    return 0;
}

int bl_app_require_pq(const bl_io_t *io, bl_state_t *st)
{
    if (st->policy & BL_POLICY_PQ) return 0;
    if (room_for(io, st) != 0) return -1;
    if (put(io, st, BL_K_POLICY, BL_NONE, BL_POLICY_PQ, 0) != 0) return -1;
    return (st->policy & BL_POLICY_PQ) ? 0 : -1;
}

int bl_app_revoke(const bl_io_t *io, bl_state_t *st, uint8_t kind, const uint8_t id[BL_KEY_ID_LEN])
{
    if (kind > BL_KEY_LMS_L1) return -1;
    if (bl_revoked(st, kind, id)) return 0;
    if (st->n_revoked >= BL_MAX_REVOKED) return -2;
    if (room_for(io, st) != 0) return -1;
    if (put_revoke(io, st, kind, id) != 0) return -1;
    return bl_revoked(st, kind, id) ? 0 : -1;
}

const char *bl_state_name(const bl_state_t *st)
{
    if (st->trial != BL_NONE) return "trial";
    if (st->pending != BL_NONE) return "pending";
    if (st->rolled_back != BL_NONE) return "rolled-back";
    if (st->confirmed != BL_NONE) return "confirmed";
    return "none";
}
