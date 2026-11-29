/*
 * boot_log.c — install, trial, confirm and rollback state (see boot_log.h).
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
    st->board_set = false;
    st->board_pins = 0;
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
    if (r->kind != BL_K_BOARD && s >= BL_SLOTS) return;
    switch (r->kind) {
    case BL_K_PENDING:
        st->pending = s;
        st->pending_tag = r->tag;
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
    default:
        break;
    }
}

void bl_replay(bl_read_fn rd, void *ctx, bl_state_t *st)
{
    state_empty(st);
    for (uint16_t i = 0; i < BL_MAX_RECS; i++) {
        bl_rec_t r;
        int rc = rd(ctx, i, &r);
        if (rc == 0 && bl_rec_erased(&r)) break;
        st->used = (uint16_t)(i + 1u);
        bool ok = rc == 0 && r.check == bl_rec_check(&r);
        if (i == 0) {
            if (!ok || r.kind != BL_K_HEADER || r.tag != BL_MAGIC) {
                st->used = BL_MAX_RECS;   /* not ours: nothing can be appended before an erase */
                return;
            }
            st->formatted = true;
            st->seq = r.seq;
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

int bl_compact(const bl_io_t *io, bl_state_t *st)
{
    bl_state_t old = *st;
    if (!old.formatted) state_empty(&old);   /* nothing readable to keep */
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

int bl_append(const bl_io_t *io, bl_state_t *st, uint8_t kind, uint8_t slot, uint16_t arg, uint32_t tag)
{
    if (!st->formatted || st->used >= BL_MAX_RECS) {
        if (bl_compact(io, st) != 0) return -1;
    }
    return put(io, st, kind, slot, arg, tag);
}

/* ---- loader ---- */

/* Copy `slot` back into the app area. need_tag: it must still hold the image with that tag (a
   rollback to the confirmed image). On success the trial, if any, is rejected and the slot is
   the confirmed one. */
static bool restore(const bl_io_t *io, bl_state_t *st, uint8_t slot, bool need_tag, uint32_t want,
                    bl_result_t *res)
{
    uint32_t tag = 0;
    if (slot >= BL_SLOTS || !io->slot_ok(io->ctx, slot, &tag)) return false;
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
    /* A first boot after DFU or a 4.0.x install: sector 3 holds image bytes (0xFF quad-words that
       cannot be programmed again). Start a log. */
    if (!st.formatted) (void)bl_compact(io, &st);

    if (st.pending != BL_NONE) {
        uint8_t p = st.pending;
        uint32_t tag = 0;
        if (io->slot_ok(io->ctx, p, &tag) && tag == st.pending_tag) {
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

const char *bl_state_name(const bl_state_t *st)
{
    if (st->trial != BL_NONE) return "trial";
    if (st->pending != BL_NONE) return "pending";
    if (st->rolled_back != BL_NONE) return "rolled-back";
    if (st->confirmed != BL_NONE) return "confirmed";
    return "none";
}
