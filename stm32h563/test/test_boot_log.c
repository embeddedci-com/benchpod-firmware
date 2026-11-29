/*
 * test_boot_log.c: the install / trial / confirm / rollback state machine (src/boot_log.c).
 *
 * A model pod: the boot log sector (records that are erased, written, programmed with 0xFF by a
 * DFU write, or torn), two W25Q slots and the app area, each holding a numbered image that is
 * good (reaches boot_guard_healthy) or bad (crashes first). The power is cut at every single
 * step of an update, and the pod is then booted until it settles: it must always end up running
 * a good image, the old or the new one, without USB DFU.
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
    int      app_img;              /* 0 = no valid app (CRC fails) */
    bool     slot_flaky[BL_SLOTS]; /* a failing W25Q: the slot never verifies */
    bool     bad[512];              /* image n crashes before it is healthy */
    int      steps;                /* side effects so far */
    int      cut_at;               /* cut the power at this step (0 = never) */
    jmp_buf  cut;
    int      copies;
} pod_t;

static pod_t P;

static uint32_t tag_of(int img) { return 0xA5000000u | (uint32_t)img; }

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
static bool slot_ok(void *ctx, uint8_t s, uint32_t *tag)
{
    (void)ctx;
    if (s >= BL_SLOTS || P.slot_img[s] == 0 || P.slot_flaky[s]) return false;
    *tag = tag_of(P.slot_img[s]);
    return true;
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

static const bl_io_t IO = { NULL, rd, prog, erase, app_ok, slot_ok, copy };
static const bl_io_t APP_IO = { NULL, rd, prog, erase, NULL, NULL, NULL };

/* A DFU write of image `img`: the log sector holds 0xFF quad-words, the slots stay. */
static void dfu(int img)
{
    for (unsigned i = 0; i < BL_MAX_RECS; i++) P.rstate[i] = R_FF;
    P.app_img = img;
}

static void reset_pod(void)
{
    memset(&P, 0, sizeof(P));
}

typedef enum { B_HEALTHY, B_CRASHED, B_DFU, B_CUT } boot_t;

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
    uint8_t s = bl_app_target_slot(&st);
    if (s == BL_NONE) return B_CRASHED;
    P.slot_img[s] = 0;               /* blob_store: empty from the first erase */
    step(NULL, NULL);
    P.slot_img[s] = img;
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

/* A bad first update has nothing to roll back to: the pod keeps running it (safe mode). */
static void test_no_rollback_source(void)
{
    reset_pod();
    dfu(1);
    P.bad[2] = true;
    CHECK(boot(false) == B_HEALTHY);
    CHECK(update(2) == B_HEALTHY);
    for (int i = 0; i < 6; i++) CHECK(boot(false) != B_DFU);
    CHECK(P.app_img == 2);
    CHECK(state().trial == BL_NONE);   /* stopped counting */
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
    P.slot_img[1] = 5;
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
static void test_power_cut_everywhere(void)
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
                    /* a bad image without a rollback source keeps running (crashed), else healthy */
                    if (bad && !have_source) {
                        if (P.app_img != 7 && P.app_img != old) wrong++;
                        continue;
                    }
                    if (b != B_HEALTHY) wrong++;
                    if (bad && P.app_img != old) wrong++;
                    if (!bad && P.app_img != old && P.app_img != 7) wrong++;
                    bl_state_t st = state();
                    if (st.trial != BL_NONE) wrong++;
                    if (st.formatted == false) wrong++;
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

int main(void)
{
    test_record_check();
    test_first_boot_and_update();
    test_rollback();
    test_no_rollback_source();
    test_restore_and_dfu();
    test_bad_pending_slot();
    test_no_update_during_trial();
    test_compaction();
    test_power_cut_everywhere();
    test_cut_during_rollback();
    if (failures) { printf("test_boot_log: %d FAILED\n", failures); return 1; }
    printf("test_boot_log: all passed\n");
    return 0;
}
