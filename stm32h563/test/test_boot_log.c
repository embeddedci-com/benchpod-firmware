/*
 * test_boot_log.c: the install / trial / confirm / rollback state machine (src/boot_log.c).
 *
 * A model pod: the boot log sector (records that are erased, written, programmed with 0xFF by a
 * DFU write, or torn), two W25Q slots and the app area, each holding a numbered image that is
 * good (reaches boot_guard_healthy) or bad (crashes first). The power is cut at every single
 * step of an update, and the pod is then booted until it settles: it must always end up running
 * a good image, the old or the new one, without USB DFU.
 *
 * A firmware can also arrive outside the loader: USB DFU, or the in-place updater of a firmware
 * from before the loader (which leaves an unsigned copy in the fw slot). Both keep the boot log,
 * which then names an older image; the app must notice, and the next update must roll back to
 * the firmware that ran, not to the older one.
 */
#include "boot_log.h"

#include <setjmp.h>
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

/* ---- model ---- */
enum { R_ERASED, R_WRITTEN, R_FF, R_TORN };

typedef struct {
    int      rstate[BL_MAX_RECS];
    bl_rec_t rec[BL_MAX_RECS];
    int      slot_img[BL_SLOTS];   /* 0 = empty or does not verify */
    bool     slot_unsigned[BL_SLOTS]; /* intact but without a signed manifest (a backup, a copy) */
    bool     backup_fails;         /* the W25Q refuses the backup write */
    bool     slot_forged[BL_SLOTS]; /* other bytes whose sha256 shares the 4-byte tag */
    int      app_img;              /* 0 = no valid app (CRC fails) */
    bool     slot_flaky[BL_SLOTS]; /* a failing W25Q: the slot never verifies */
    bool     bad[512];              /* image n crashes before it is healthy */
    int      steps;                /* side effects so far */
    int      cut_at;               /* cut the power at this step (0 = never) */
    jmp_buf  cut;
    int      copies;
} pod_t;

static pod_t P;

static void sha_of(int img, uint8_t sha[32])
{
    for (int i = 0; i < 32; i++) sha[i] = (uint8_t)(img * 7 + i * 13);
    sha[0] = (uint8_t)img;
    sha[1] = (uint8_t)(img >> 8);
    sha[2] = 0;
    sha[3] = 0xA5;
}
static uint32_t tag_of(int img) { uint8_t h[32]; sha_of(img, h); return bl_tag(h); }

/* Count a side effect; at cut_at, apply `partial` and lose power. */
static void step(void (*partial)(void *), void *arg)
{
    if (P.cut_at && ++P.steps == P.cut_at) {
        if (partial) partial(arg);
        longjmp(P.cut, 1);
    }
}

static int rd(void *ctx, uint16_t i, bl_rec_t *out)
{
    (void)ctx;
    switch (P.rstate[i]) {
    case R_ERASED:
    case R_FF:     memset(out, 0xFF, sizeof(*out)); return 0;
    case R_TORN:   memset(out, 0xA5, sizeof(*out)); return (i & 1) ? -1 : 0;   /* ECC error or junk */
    default:       *out = P.rec[i]; return 0;
    }
}

static void tear(void *arg) { P.rstate[*(uint16_t *)arg] = R_TORN; }
static int prog(void *ctx, uint16_t i, const bl_rec_t *r)
{
    (void)ctx;
    if (P.rstate[i] != R_ERASED) { P.rstate[i] = R_TORN; return -1; }   /* programmed twice */
    step(tear, &i);
    P.rec[i] = *r;
    P.rstate[i] = R_WRITTEN;
    return 0;
}

static void tear_all(void *arg) { (void)arg; for (unsigned i = 0; i < BL_MAX_RECS; i++) P.rstate[i] = R_TORN; }
static int erase(void *ctx)
{
    (void)ctx;
    step(tear_all, NULL);
    for (unsigned i = 0; i < BL_MAX_RECS; i++) P.rstate[i] = R_ERASED;
    return 0;
}

static bool app_ok(void *ctx) { (void)ctx; return P.app_img != 0; }
static int slot_check(void *ctx, uint8_t s, uint8_t h[BL_HASH_BYTES])
{
    (void)ctx;
    if (s >= BL_SLOTS || P.slot_img[s] == 0 || P.slot_flaky[s]) return BL_SLOT_BAD;
    uint8_t sha[32];
    sha_of(P.slot_img[s], sha);
    if (P.slot_forged[s]) sha[BL_HASH_BYTES - 1] ^= 0x5A;
    memcpy(h, sha, BL_HASH_BYTES);
    return P.slot_unsigned[s] ? BL_SLOT_UNSIGNED : BL_SLOT_SIGNED;
}
static void app_gone(void *arg) { (void)arg; P.app_img = 0; }
static int copy(void *ctx, uint8_t s)
{
    (void)ctx;
    P.copies++;
    P.app_img = 0;            /* the first erase breaks the app */
    step(app_gone, NULL);     /* a cut mid copy */
    P.app_img = P.slot_img[s];
    return 0;
}

static const bl_io_t IO = { NULL, rd, prog, erase, app_ok, slot_check, copy };
static const bl_io_t APP_IO = { NULL, rd, prog, erase, NULL, NULL, NULL };

/* A DFU write of image `img`: it reaches neither the boot log (bank 2) nor the W25Q. */
static void dfu(int img)
{
    P.app_img = img;
}

/* A DFU write onto a pod whose log sector was erased (or never written). */
static void dfu_no_log(int img)
{
    for (unsigned i = 0; i < BL_MAX_RECS; i++) P.rstate[i] = R_FF;
    P.app_img = img;
}

/* The in-place updater of a firmware from before the loader installs `img`: it rewrites the app
   (loader included) and leaves an unsigned copy in the fw slot; the boot log stays. */
static void old_in_place(int img)
{
    P.app_img = img;
    P.slot_img[0] = img;
    P.slot_unsigned[0] = true;
}

static void reset_pod(void)
{
    memset(&P, 0, sizeof(P));
}

typedef enum { B_HEALTHY, B_CRASHED, B_DFU, B_CUT } boot_t;

/* fw_boot.c slot_holds_running(): the slot the log names holds the running app. */
static bool running_matches(const bl_state_t *st)
{
    uint8_t s = bl_running_slot(st);
    return s != BL_NONE && P.slot_img[s] == P.app_img && P.app_img != 0;
}

/* One power-on: the loader, then the app until it is healthy (confirm) or crashes. safe_mode:
   the app reports a failed trial instead of crashing again (boot_guard's safe mode). */
static boot_t boot(bool safe_mode)
{
    if (setjmp(P.cut)) return B_CUT;
    bl_result_t r = bl_loader_run(&IO);
    if (r.boot == BL_BOOT_DFU) return B_DFU;
    CHECK(P.app_img != 0);
    bl_state_t st;
    bl_replay(rd, NULL, &st);
    (void)bl_app_check_running(&APP_IO, &st, running_matches(&st));   /* fw_boot_xip_sync(false) */
    if (P.bad[P.app_img]) {
        if (safe_mode) (void)bl_app_fail(&APP_IO, &st);
        return B_CRASHED;
    }
    (void)bl_app_confirm(&APP_IO, &st);
    return B_HEALTHY;
}

/* The app, running, receives image `img`: into the free slot, then PENDING. */
static boot_t update(int img)
{
    if (setjmp(P.cut)) return B_CUT;
    bl_state_t st;
    bl_replay(rd, NULL, &st);
    if (st.trial != BL_NONE) return B_CRASHED;
    /* fw_boot_prepare_rollback(): the running image into the rollback slot when none holds it */
    (void)bl_app_check_running(&APP_IO, &st, running_matches(&st));
    if (!bl_app_update_room(&st)) return B_CRASHED;
    if (bl_app_needs_backup(&st)) {
        uint8_t b = bl_app_backup_slot(&st);
        P.slot_img[b] = 0;
        step(NULL, NULL);
        if (P.backup_fails) return B_CRASHED;   /* commit refused, nothing changed */
        P.slot_img[b] = P.app_img;
        P.slot_unsigned[b] = true;
        step(NULL, NULL);
        uint8_t sha[32];
        sha_of(P.app_img, sha);
        if (bl_app_mark_backup(&APP_IO, &st, b, sha) != 0) return B_CRASHED;
    }
    uint8_t s = bl_app_target_slot(&st);
    if (s == BL_NONE) return B_CRASHED;
    P.slot_img[s] = 0;               /* blob_store: empty from the first erase */
    step(NULL, NULL);
    P.slot_img[s] = img;
    P.slot_unsigned[s] = false;      /* updates are signed */
    step(NULL, NULL);
    return bl_app_mark_pending(&APP_IO, &st, s, tag_of(img)) == 0 ? B_HEALTHY : B_CRASHED;
}

/* Boot until healthy (at most n boots). Returns the last result. */
static boot_t settle(int n, bool safe_mode)
{
    boot_t b = B_CRASHED;
    for (int i = 0; i < n; i++) {
        b = boot(safe_mode);
        if (b == B_HEALTHY || b == B_DFU) break;
    }
    return b;
}

static bl_state_t state(void)
{
    bl_state_t st;
    bl_replay(rd, NULL, &st);
    return st;
}

/* ---- tests ---- */

static void test_record_check(void)
{
    bl_rec_t r;
    bl_rec_make(&r, BL_K_TRIAL, 1, 0, 0x12345678u, 7);
    CHECK(r.check == bl_rec_check(&r));
    bl_rec_t t = r; t.slot = 0;  CHECK(t.check != bl_rec_check(&t));
    t = r; t.seq = 8;            CHECK(t.check != bl_rec_check(&t));
    t = r; t.tag ^= 1;           CHECK(t.check != bl_rec_check(&t));
    memset(&t, 0xFF, sizeof(t)); CHECK(bl_rec_erased(&t));
    memset(&t, 0, sizeof(t));    CHECK(t.check != bl_rec_check(&t) || t.kind == 0);
    uint8_t sha[32] = { 0x11, 0x22, 0x33, 0x44 };
    CHECK(bl_tag(sha) == 0x44332211u);
}

/* After DFU (or the 4.0.x install) the loader starts a log; then a normal update. */
static void test_first_boot_and_update(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    bl_state_t st = state();
    CHECK(st.formatted);
    CHECK(st.confirmed == BL_NONE);   /* the DFU image is in no slot */
    CHECK(strcmp(bl_state_name(&st), "none") == 0);

    CHECK(update(2) == B_HEALTHY);
    st = state();
    CHECK(P.slot_img[1] == 1 && P.slot_unsigned[1]);   /* the DFU image saved as the rollback source */
    CHECK(st.confirmed == 1 && st.pin_slot == 1);
    CHECK(st.pending == 0);
    CHECK(strcmp(bl_state_name(&st), "pending") == 0);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(P.app_img == 2);
    st = state();
    CHECK(st.confirmed == 0 && st.confirmed_tag == tag_of(2));
    CHECK(st.trial == BL_NONE && st.pending == BL_NONE);
    CHECK(strcmp(bl_state_name(&st), "confirmed") == 0);

    /* the next one goes into the other slot and keeps slot 0 as the rollback source */
    CHECK(update(3) == B_HEALTHY);
    CHECK(P.slot_img[0] == 2 && P.slot_img[1] == 3);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(P.app_img == 3);
    CHECK(state().confirmed == 1);
}

/* A bad image is rolled back after BL_MAX_ATTEMPTS boots; with safe mode, right away. */
static void test_rollback(void)
{
    for (int safe = 0; safe < 2; safe++) {
        reset_pod();
        dfu(1);
        CHECK(boot(false) == B_HEALTHY);
        CHECK(update(2) == B_HEALTHY);
        CHECK(boot(false) == B_HEALTHY);
        P.bad[3] = true;
        CHECK(update(3) == B_HEALTHY);
        int boots = 0;
        boot_t b;
        do { b = boot(safe != 0); boots++; } while (b == B_CRASHED && boots < 10);
        CHECK(b == B_HEALTHY);
        CHECK(P.app_img == 2);
        CHECK(boots == (safe ? 2 : (int)BL_MAX_ATTEMPTS + 1));
        bl_state_t st = state();
        CHECK(st.confirmed == 0 && st.trial == BL_NONE);
        CHECK(strcmp(bl_state_name(&st), "rolled-back") == 0);
        /* the next update still goes into slot 1, never over the good image */
        P.bad[4] = false;
        CHECK(update(4) == B_HEALTHY);
        CHECK(P.slot_img[0] == 2 && P.slot_img[1] == 4);
        CHECK(boot(false) == B_HEALTHY && P.app_img == 4);
    }
}

/* A bad first update rolls back to the DFU image, saved before the update; when that save
   fails the update is refused. */
static void test_first_update_rolls_back(void)
{
    for (int log = 0; log < 2; log++) {
        reset_pod();
        if (log) dfu(1); else dfu_no_log(1);
        P.bad[2] = true;
        CHECK(boot(false) == B_HEALTHY);
        CHECK(update(2) == B_HEALTHY);
        CHECK(settle(6, false) == B_HEALTHY);
        CHECK(P.app_img == 1);
        bl_state_t st = state();
        CHECK(st.trial == BL_NONE && st.confirmed == 1);
        CHECK(strcmp(bl_state_name(&st), "rolled-back") == 0);
    }
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    P.backup_fails = true;
    CHECK(update(2) == B_CRASHED);
    bl_state_t st = state();
    CHECK(st.pending == BL_NONE && st.confirmed == BL_NONE);
    CHECK(boot(false) == B_HEALTHY && P.app_img == 1);
}

/* With no rollback source at all (the backup was changed in the W25Q), a bad update keeps
   running (safe mode) instead of ending in DFU; a changed backup is never copied. */
static void test_no_rollback_source(void)
{
    reset_pod();
    dfu(1);
    P.bad[2] = true;
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY);
    P.slot_img[1] = 66;                /* someone rewrote the unsigned backup */
    for (int i = 0; i < 6; i++) CHECK(boot(false) != B_DFU);
    CHECK(P.app_img == 2);
    CHECK(state().trial == BL_NONE);   /* stopped counting */

    /* a rewrite that keeps the 4-byte tag still fails the 12-byte pin */
    reset_pod();
    dfu(1);
    P.bad[2] = true;
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY);
    P.slot_forged[1] = true;
    for (int i = 0; i < 6; i++) CHECK(boot(false) != B_DFU);
    CHECK(P.app_img == 2);
}

/* The normal chain, then a firmware installed by DFU while the log names slot images: the app
   records it, and the next bad update rolls back to the DFU image, not the older slot image. */
static void test_dfu_then_update(void)
{
    for (int bad = 0; bad < 2; bad++) {
        reset_pod();
        dfu(1);
        CHECK(boot(false) == B_HEALTHY);
        CHECK(update(2) == B_HEALTHY && boot(false) == B_HEALTHY);
        CHECK(update(3) == B_HEALTHY && boot(false) == B_HEALTHY);
        CHECK(state().confirmed == 1 && P.app_img == 3);
        dfu(9);
        CHECK(boot(false) == B_HEALTHY);
        bl_state_t st = state();
        CHECK(st.confirmed == BL_NONE && st.untracked);
        CHECK(strcmp(bl_state_name(&st), "none") == 0);
        P.bad[10] = bad != 0;
        CHECK(update(10) == B_HEALTHY);
        CHECK(settle(6, false) == B_HEALTHY);
        CHECK(P.app_img == (bad ? 9 : 10));
        /* and the chain goes on from there */
        P.bad[11] = true;
        CHECK(update(11) == B_HEALTHY);
        CHECK(settle(6, true) == B_HEALTHY);
        CHECK(P.app_img == (bad ? 9 : 10));
    }
}

/* A firmware from before the loader installs a loader-era image in place: its unsigned copy in
   the fw slot is no rollback source, the image that ran is saved and pinned instead. */
static void test_old_in_place_then_update(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY && boot(false) == B_HEALTHY);    /* slot 0 */
    CHECK(update(3) == B_HEALTHY && boot(false) == B_HEALTHY);    /* slot 1 */
    old_in_place(9);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(state().untracked);
    P.bad[10] = true;
    CHECK(update(10) == B_HEALTHY);
    CHECK(settle(6, false) == B_HEALTHY);
    CHECK(P.app_img == 9);

    /* an unsigned copy that is not the pinned backup is never copied: a broken app with only
       that copy left ends in DFU */
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    old_in_place(9);
    CHECK(boot(false) == B_HEALTHY);
    P.app_img = 0;
    CHECK(boot(false) == B_DFU);
}

/* The bench run that found it: A and B through the loader, C crashes and rolls back to B; then
   USB DFU of a firmware without the loader, whose in-place updater installs A2; then a crashing
   C2 must roll back to A2. */
static void test_bench_sequence(void)
{
    for (int cut = 0; cut < 40; cut++) {
        reset_pod();
        dfu(1);
        CHECK(boot(false) == B_HEALTHY);
        CHECK(update(2) == B_HEALTHY && boot(false) == B_HEALTHY);    /* A */
        CHECK(update(3) == B_HEALTHY && boot(false) == B_HEALTHY);    /* B */
        P.bad[4] = true;
        CHECK(update(4) == B_HEALTHY);                                /* C */
        CHECK(settle(6, false) == B_HEALTHY && P.app_img == 3);
        dfu(20);                                                      /* main, no loader */
        old_in_place(21);                                             /* A2 by its updater */
        CHECK(boot(false) == B_HEALTHY);
        P.bad[22] = true;
        P.steps = 0;
        P.cut_at = cut;                                               /* 0: no cut */
        boot_t u = update(22);                                        /* C2 */
        if (u != B_CUT) (void)settle(1, false);
        P.cut_at = 0;
        CHECK(settle(8, false) == B_HEALTHY);
        CHECK(P.app_img == 21);
    }
}

/* Compaction keeps the pinned backup and the untracked mark. */
static void test_compaction_keeps_pin(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY && boot(false) == B_HEALTHY);
    dfu(5);
    CHECK(boot(false) == B_HEALTHY);
    bl_state_t st = state();
    CHECK(st.untracked);
    CHECK(bl_compact(&APP_IO, &st) == 0);
    CHECK(state().untracked && state().confirmed == BL_NONE);
    P.bad[6] = true;
    CHECK(update(6) == B_HEALTHY);
    st = state();
    bl_state_t before = st;
    CHECK(bl_compact(&APP_IO, &st) == 0);
    st = state();
    CHECK(st.pin_slot == before.pin_slot && memcmp(st.pin, before.pin, BL_HASH_BYTES) == 0);
    CHECK(st.confirmed == before.confirmed && st.pending == before.pending);
    CHECK(settle(6, false) == B_HEALTHY && P.app_img == 5);
}

/* A broken app (CRC) with a good slot is restored; with nothing to restore: DFU. */
static void test_restore_and_dfu(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY);
    CHECK(boot(false) == B_HEALTHY);
    P.app_img = 0;
    CHECK(boot(false) == B_HEALTHY);
    CHECK(P.app_img == 2);

    /* the confirmed slot fails (W25Q): the other slot is used when it verifies */
    P.app_img = 0;
    P.slot_flaky[0] = true;
    P.slot_img[1] = 5;                 /* a signed image (the backup of 1 was there) */
    P.slot_unsigned[1] = false;
    CHECK(boot(false) == B_HEALTHY);
    CHECK(P.app_img == 5);

    P.app_img = 0;
    P.slot_flaky[1] = true;
    CHECK(boot(false) == B_DFU);
}

/* A pending slot that does not verify (a failing W25Q) is rejected; the old app keeps running. */
static void test_bad_pending_slot(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY);
    P.slot_flaky[0] = true;
    CHECK(boot(false) == B_HEALTHY);
    CHECK(P.app_img == 1);
    CHECK(P.copies == 0);
    bl_state_t st = state();
    CHECK(st.pending == BL_NONE && st.trial == BL_NONE);
}

/* While an image is on trial, the app takes no update. */
static void test_no_update_during_trial(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY);
    P.bad[2] = true;
    CHECK(boot(false) == B_CRASHED);
    bl_state_t st = state();
    CHECK(st.trial == 0);
    CHECK(bl_app_target_slot(&st) == BL_NONE);
}

/* The full log is compacted without losing the state; a cut during that is survivable. */
static void test_compaction(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    for (int i = 2; i < 260; i++) {
        CHECK(update(i) == B_HEALTHY);
        CHECK(boot(false) == B_HEALTHY);
        CHECK(P.app_img == i);
        bl_state_t st = state();
        CHECK(st.confirmed != BL_NONE && st.confirmed_tag == tag_of(i));
        CHECK(st.used <= BL_MAX_RECS);
    }
    /* the board record survives compaction */
    bl_state_t st = state();
    CHECK(bl_app_set_board(&APP_IO, &st, BL_PINS(BL_PIN(1, 6), BL_PIN(2, 11))) == 0);
    for (int i = 300; i < 400; i++) { CHECK(update(i) == B_HEALTHY); CHECK(boot(false) == B_HEALTHY); }
    st = state();
    CHECK(st.board_set && st.board_pins == BL_PINS(BL_PIN(1, 6), BL_PIN(2, 11)));
    CHECK(bl_app_set_board(&APP_IO, &st, BL_PINS(BL_PIN(1, 6), BL_PIN(2, 11))) == 0);
    CHECK(state().used == st.used);   /* nothing appended for the same pins */
    st = state();
    CHECK(bl_app_set_board(&APP_IO, &st, BL_PINS_DEFAULT) == 0);
    CHECK(state().board_pins == BL_PINS_DEFAULT);
}

/* The heart of it: cut the power at every step of an update, of a good image and of a bad one,
   from a pod with and without a rollback source, then boot until it settles. */
static void set_policy(void);
static bool policy_full(const bl_state_t *st);

static void test_power_cut_everywhere(bool locked)
{
    int runs = 0, dfus = 0, wrong = 0;
    for (int bad = 0; bad < 2; bad++) {
        for (int have_source = 0; have_source < 2; have_source++) {
            for (int cut = 1; cut < 80; cut++) {
                for (int safe = 0; safe < 2; safe++) {
                    reset_pod();
                    dfu(1);
                    if (boot(false) != B_HEALTHY) wrong++;
                    int old = 1;
                    if (have_source) {
                        if (update(2) != B_HEALTHY || boot(false) != B_HEALTHY) wrong++;
                        old = 2;
                    }
                    if (locked) set_policy();
                    P.bad[7] = bad != 0;
                    P.steps = 0;
                    P.cut_at = cut;
                    boot_t u = update(7);
                    boot_t b = B_CUT;
                    if (u != B_CUT) b = settle(1, safe != 0);   /* the reset after the update */
                    bool cut_hit = P.steps >= cut;
                    P.cut_at = 0;
                    if (!cut_hit) continue;                     /* past the end of the sequence */
                    runs++;
                    b = settle(10, safe != 0);
                    if (b == B_DFU) { dfus++; continue; }
                    /* the DFU image is saved first, so even the first update rolls back */
                    if (b != B_HEALTHY) wrong++;
                    if (bad && P.app_img != old) wrong++;
                    if (!bad && P.app_img != old && P.app_img != 7) wrong++;
                    bl_state_t st = state();
                    if (st.trial != BL_NONE) wrong++;
                    if (st.formatted == false) wrong++;
                    if (locked && !policy_full(&st)) wrong++;
                    /* and the pod can still be updated afterwards */
                    P.bad[8] = false;
                    if (update(8) != B_HEALTHY || settle(4, false) != B_HEALTHY || P.app_img != 8) wrong++;
                }
            }
        }
    }
    printf("  power cuts: %d runs, %d ended in DFU, %d wrong\n", runs, dfus, wrong);
    CHECK(runs > 40);
    CHECK(dfus == 0);
    CHECK(wrong == 0);
}

/* A cut while the loader rolls back or restores: the next boot finishes the job. */
static void test_cut_during_rollback(void)
{
    for (int cut = 1; cut < 40; cut++) {
        reset_pod();
        dfu(1);
        boot(false);
        update(2);
        boot(false);
        P.bad[3] = true;
        update(3);
        P.steps = 0;
        P.cut_at = cut;
        boot_t b = settle(8, false);
        P.cut_at = 0;
        if (b != B_HEALTHY) b = settle(8, false);
        CHECK(b == B_HEALTHY);
        CHECK(P.app_img == 2);
    }
}

/* ---- signature policy records (BL_K_POLICY, BL_K_REVOKE) ---- */

static const uint8_t KEY_A[BL_KEY_ID_LEN] = { 0xed, 0x42, 0x42, 0xea, 0xd4, 0xac, 0x69, 0x48 };
static const uint8_t KEY_B[BL_KEY_ID_LEN] = { 0xb8, 0x94, 0x1b, 0x33, 0x6e, 0xf3, 0x46, 0xa2 };

static bool policy_full(const bl_state_t *st)
{
    return (st->policy & BL_POLICY_PQ) && st->n_revoked == 2 && bl_revoked(st, BL_KEY_ED25519, KEY_A) &&
           bl_revoked(st, BL_KEY_LMS, KEY_B);
}

/* Set the latch and two revocations on a running pod (no cuts). */
static void set_policy(void)
{
    bl_state_t st = state();
    CHECK(bl_app_require_pq(&APP_IO, &st) == 0);
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_ED25519, KEY_A) == 0);
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_LMS, KEY_B) == 0);
}

static void test_policy_records(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    bl_state_t st = state();
    CHECK(st.policy == 0 && st.n_revoked == 0);
    set_policy();
    st = state();
    CHECK(policy_full(&st));
    CHECK(!bl_revoked(&st, BL_KEY_LMS, KEY_A));   /* the kind is part of the key */
    /* again: nothing new is written */
    uint16_t used = st.used;
    CHECK(bl_app_require_pq(&APP_IO, &st) == 0);
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_ED25519, KEY_A) == 0);
    CHECK(state().used == used);
    /* a table of BL_MAX_REVOKED keys refuses the next one */
    for (unsigned i = 2; i < BL_MAX_REVOKED; i++) {
        uint8_t k[BL_KEY_ID_LEN] = { 1, 2, 3, 4, 5, 6, 7, (uint8_t)i };
        CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_ED25519, k) == 0);
    }
    uint8_t k9[BL_KEY_ID_LEN] = { 9, 9, 9, 9, 9, 9, 9, 9 };
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_ED25519, k9) == -2);
    CHECK(state().n_revoked == BL_MAX_REVOKED);
    /* nothing the loader or an update writes undoes them */
    CHECK(update(2) == B_HEALTHY);
    CHECK(settle(3, false) == B_HEALTHY && P.app_img == 2);
    st = state();
    CHECK((st.policy & BL_POLICY_PQ) && st.n_revoked == BL_MAX_REVOKED);
    /* UNTRACKED (a DFU of the app alone) keeps them too */
    dfu(3);
    CHECK(boot(false) == B_HEALTHY);
    st = state();
    CHECK(st.untracked && (st.policy & BL_POLICY_PQ) && st.n_revoked == BL_MAX_REVOKED);
    /* an erased sector (a chip erase; the ROM DFU cannot reach bank 2) has none */
    dfu_no_log(3);
    CHECK(boot(false) == B_HEALTHY);
    st = state();
    CHECK(st.policy == 0 && st.n_revoked == 0);
}

/* A REVOKE without its REVOKE_X (torn) revokes nothing; a REVOKE_X for another key neither. */
static void test_revoke_pairs(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    bl_state_t st = state();
    uint16_t at = st.used;
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_LMS, KEY_B) == 0);
    P.rstate[at + 1u] = R_TORN;   /* the X record */
    st = state();
    CHECK(st.n_revoked == 0);
    /* a retry appends both again */
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_LMS, KEY_B) == 0);
    CHECK(state().n_revoked == 1);
    /* an X whose first four bytes differ from its REVOKE */
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    st = state();
    at = st.used;
    CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_LMS, KEY_B) == 0);
    P.rec[at + 1u].tag ^= 1u;
    P.rec[at + 1u].check = bl_rec_check(&P.rec[at + 1u]);
    CHECK(state().n_revoked == 0);
}

/* A locked log must stop accepting updates before it needs an erase. */
static void test_locked_update_room(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    set_policy();
    bl_state_t st = state();
    CHECK(bl_app_needs_backup(&st));
    CHECK(strcmp(bl_service_state(&st), "ok") == 0);
    for (unsigned left = 0; left <= 35; left++) {
        st.used = BL_MAX_RECS - left;
        CHECK(bl_free_records(&st) == left);
        CHECK(strcmp(bl_service_state(&st), left < 19 ? "required" : left < 35 ? "low" : "ok") == 0);
        if (left < 19) {
            uint8_t sha[32] = {1};
            CHECK(bl_app_mark_backup(&APP_IO, &st, 0, sha) < 0);
            CHECK(bl_free_records(&st) == left && policy_full(&st));
        }
    }
    st.used = BL_MAX_RECS - BL_SPARE_RECS - 3;
    CHECK(bl_app_update_room(&st));
    st.used++;
    CHECK(!bl_app_update_room(&st));
    st.confirmed = 0;
    st.used = BL_MAX_RECS - BL_SPARE_RECS;
    CHECK(bl_app_update_room(&st));
    st.used++;
    CHECK(!bl_app_update_room(&st));
    st.formatted = false;
    st.used = 0;
    CHECK(!bl_app_update_room(&st));
    CHECK(!bl_free_records(&st) && strcmp(bl_service_state(&st), "unformatted") == 0);
    st.formatted = true;
    st.policy = st.n_revoked = 0;
    CHECK(strcmp(bl_service_state(&st), "compactable") == 0);
}

static void test_policy_compaction(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    set_policy();
    CHECK(update(2) == B_HEALTHY && settle(3, false) == B_HEALTHY);
    bl_state_t st = state();
    while (BL_MAX_RECS - st.used >= BL_SPARE_RECS) {
        if (bl_append(&APP_IO, &st, BL_K_BOARD, BL_NONE, BL_PINS_DEFAULT, 0) != 0) {
            CHECK(false);
            break;
        }
    }
    int steps = P.steps;
    CHECK(update(3) == B_CRASHED);
    CHECK(P.steps == steps);
    CHECK(bl_app_mark_pending(&APP_IO, &st, bl_app_target_slot(&st), 3) != 0);
    CHECK(policy_full(&st));
    CHECK(settle(3, false) == B_HEALTHY && P.app_img == 2);
    st = state();
    CHECK(policy_full(&st));
    CHECK(bl_app_clear_policy(&APP_IO, &st) == 0);
    CHECK(update(3) == B_HEALTHY && settle(3, false) == B_HEALTHY);
}

/* The power cut at every step of setting the policy: either it is there afterwards, or the
   command reported a failure (nothing half set), and the pod still boots and updates. */
static void test_policy_cut_while_setting(void)
{
    int runs = 0;
    for (int cut = 1; cut < 20; cut++) {
        reset_pod();
        dfu(1);
        CHECK(boot(false) == B_HEALTHY);
        CHECK(update(2) == B_HEALTHY && settle(3, false) == B_HEALTHY);
        P.steps = 0;
        P.cut_at = cut;
        bool done = false;
        if (!setjmp(P.cut)) { set_policy(); done = true; }
        bool hit = P.steps >= cut;
        P.cut_at = 0;
        if (!hit) break;
        runs++;
        CHECK(!done);
        CHECK(settle(4, false) == B_HEALTHY && P.app_img == 2);
        bl_state_t st = state();
        /* what was written is complete: a revoked key is never half there */
        for (unsigned i = 0; i < st.n_revoked; i++)
            CHECK(bl_revoked(&st, BL_KEY_ED25519, KEY_A) || bl_revoked(&st, BL_KEY_LMS, KEY_B));
        set_policy();                       /* the retry */
        st = state();
        CHECK(policy_full(&st));
        CHECK(update(3) == B_HEALTHY && settle(3, false) == B_HEALTHY && P.app_img == 3);
        CHECK(policy_full(&st));
    }
    printf("  policy set with a power cut: %d cut points\n", runs);
    CHECK(runs >= 5);
}

/* No write or erase can be interrupted on a refused automatic compaction. */
static void test_policy_cut_during_compaction(void)
{
    for (int mode = 0; mode < 3; ++mode) {
        reset_pod();
        dfu(1);
        CHECK(boot(false) == B_HEALTHY);
        bl_state_t st = state();
        if (mode != 0) CHECK(bl_app_require_pq(&APP_IO, &st) == 0);
        if (mode != 1) CHECK(bl_app_revoke(&APP_IO, &st, BL_KEY_ED25519, KEY_A) == 0);
        P.steps = 0;
        CHECK(bl_compact(&APP_IO, &st) != 0);
        CHECK(P.steps == 0);
        st = state();
        CHECK(!!st.policy == (mode != 0));
        CHECK(bl_revoked(&st, BL_KEY_ED25519, KEY_A) == (mode != 1));
    }
}

/* Salvaged restrictions also prevent automatic erasure. */
static void test_policy_from_foreign_sector(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    set_policy();
    CHECK(update(2) == B_HEALTHY && settle(3, false) == B_HEALTHY);
    P.rstate[0] = R_TORN;
    bl_state_t st = state();
    CHECK(!st.formatted);
    CHECK(policy_full(&st));
    CHECK(settle(3, false) == B_HEALTHY);   /* boot without erasing */
    st = state();
    CHECK(!st.formatted && policy_full(&st));
    /* the header erased, records left (an erase cut short) */
    P.rstate[0] = R_ERASED;
    st = state();
    CHECK(!st.formatted && policy_full(&st));
    CHECK(settle(3, false) == B_HEALTHY);
    st = state();
    CHECK(!st.formatted && policy_full(&st));
}

/* The USB console's clear: the policy goes, the install state stays; a power cut at any step
   leaves the policy either all there or gone, and the pod booting its firmware. */
static void test_policy_clear(void)
{
    reset_pod();
    dfu(1);
    CHECK(boot(false) == B_HEALTHY);
    bl_state_t st = state();
    CHECK(bl_app_clear_policy(&APP_IO, &st) == 0);   /* nothing to clear */
    set_policy();
    CHECK(update(2) == B_HEALTHY && settle(3, false) == B_HEALTHY);
    bl_state_t before = state();
    CHECK(policy_full(&before) && before.confirmed != BL_NONE);
    st = before;
    CHECK(bl_app_clear_policy(&APP_IO, &st) == 0);
    st = state();
    CHECK(st.policy == 0 && st.n_revoked == 0);
    CHECK(st.confirmed == before.confirmed && st.confirmed_tag == before.confirmed_tag);
    CHECK(st.pin_slot == before.pin_slot);
    CHECK(settle(3, false) == B_HEALTHY && P.app_img == 2);
    CHECK(update(3) == B_HEALTHY && settle(3, false) == B_HEALTHY && P.app_img == 3);   /* rolls back fine */

    int runs = 0, kept = 0, cleared = 0, half = 0;
    for (int cut = 1; cut < 40; cut++) {
        reset_pod();
        dfu(1);
        CHECK(boot(false) == B_HEALTHY);
        set_policy();
        CHECK(update(2) == B_HEALTHY && settle(3, false) == B_HEALTHY);
        st = state();
        P.steps = 0;
        P.cut_at = cut;
        bool done = false;
        if (!setjmp(P.cut)) { (void)bl_app_clear_policy(&APP_IO, &st); done = true; }
        bool hit = P.steps >= cut;
        P.cut_at = 0;
        if (!hit || done) break;
        runs++;
        CHECK(settle(4, false) == B_HEALTHY && P.app_img == 2);
        st = state();
        if (policy_full(&st)) kept++;
        else if (st.policy == 0 && st.n_revoked == 0) cleared++;
        else half++;
        CHECK(update(4) == B_HEALTHY && settle(3, false) == B_HEALTHY && P.app_img == 4);
    }
    printf("  clear with a power cut: %d cut points, %d kept, %d cleared, %d half\n", runs, kept, cleared, half);
    CHECK(runs >= 3);
    CHECK(half == 0);
}

int main(void)
{
    test_record_check();
    test_first_boot_and_update();
    test_rollback();
    test_first_update_rolls_back();
    test_no_rollback_source();
    test_dfu_then_update();
    test_old_in_place_then_update();
    test_bench_sequence();
    test_compaction_keeps_pin();
    test_restore_and_dfu();
    test_bad_pending_slot();
    test_no_update_during_trial();
    test_compaction();
    test_power_cut_everywhere(false);
    test_power_cut_everywhere(true);
    test_cut_during_rollback();
    test_policy_records();
    test_revoke_pairs();
    test_locked_update_room();
    test_policy_compaction();
    test_policy_cut_while_setting();
    test_policy_cut_during_compaction();
    test_policy_from_foreign_sector();
    test_policy_clear();
    if (failures) { printf("test_boot_log: %d FAILED\n", failures); return 1; }
    printf("test_boot_log: all passed\n");
    return 0;
}
