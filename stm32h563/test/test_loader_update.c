/*
 * test_loader_update.c: replacing the loader from the app (src/loader_update.c).
 *
 * The decision: confirmed firmware only, a slot manifest that verifies now (format 2 under the PQ
 * latch), a real loader that reads the signature policy, no version below the running one, every
 * key the app trusts present in the candidate.
 *
 * The write: a model of internal flash sectors 0..2 (erase to 0xFF, program only onto erased
 * quad-words, read back). The power is cut before every single flash operation of an update; the
 * flash is then classified as the old loader, the new loader, or damaged. The damaged cuts are the
 * window the docs state (from the first erase to the last program); outside it the pod boots.
 * Flaky sectors are retried, a sector that never takes the bytes reports LU_W_FAILED, and a
 * second run after a failure (or a cut) finishes the job.
 */
#include "loader_update.h"
#include "fw_info.h"
#include "fw_image.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

/* ---- images ---- */

static uint8_t KEY_A[32], KEY_B[32], ROOT_1[56], ROOT_2[56];

static void keys_init(void)
{
    for (int i = 0; i < 32; i++) { KEY_A[i] = (uint8_t)(0xA0 + i); KEY_B[i] = (uint8_t)(0x50 ^ i * 7); }
    for (int i = 0; i < 56; i++) { ROOT_1[i] = (uint8_t)(0x11 * i + 3); ROOT_2[i] = (uint8_t)(0xC3 ^ i); }
}

typedef struct { uint32_t w[LU_SIZE / 4]; } img_t;

/* A loader image: vectors, fw_info (version `ver`, flags), body filled from `seed`, then keys at
   the given offsets (0 = left out). */
static void make_loader(img_t *im, uint32_t ver, uint32_t flags, unsigned seed,
                        uint32_t off_a, uint32_t off_b, uint32_t off_r1, uint32_t off_r2)
{
    uint8_t *b = (uint8_t *)im->w;
    for (unsigned i = 0; i < LU_SIZE; i++) b[i] = (uint8_t)(i * 31u + seed * 17u);
    for (unsigned i = 0x5000; i < LU_SIZE; i++) b[i] = 0xFF;   /* padding up to 0x6000 */
    uint32_t sp = 0x20006000u, pc = 0x08000201u;
    memcpy(b, &sp, 4);
    memcpy(b + 4, &pc, 4);
    fw_info_t fi = { FW_INFO_MAGIC, FW_IMAGE_LAYOUT, FW_INFO_MIN_FLASH_KB, { flags, ver } };
    memcpy(b + FW_INFO_OFFSET, &fi, sizeof(fi));
    if (off_a)  memcpy(b + off_a, KEY_A, 32);
    if (off_b)  memcpy(b + off_b, KEY_B, 32);
    if (off_r1) memcpy(b + off_r1, ROOT_1, 56);
    if (off_r2) memcpy(b + off_r2, ROOT_2, 56);
}

#define FLAGS_NEW (FW_INFO_FLAG_ENFORCES_SIG | FW_INFO_FLAG_LOADER_POLICY)

static lu_key_t KEYS[4];

static lu_input_t base_input(const img_t *cand, size_t nkeys)
{
    lu_input_t in = {0};
    in.loader_present = true;
    in.confirmed = true;
    in.format = 2;
    in.cand = (const uint8_t *)cand->w;
    in.cur_version = 1;
    in.keys = KEYS;
    in.nkeys = nkeys;
    return in;
}

/* ---- the helpers ---- */

static void test_helpers(void)
{
    img_t im;
    make_loader(&im, 7, FLAGS_NEW, 1, 0x1000, 0, 0x2000, 0);
    CHECK(lu_version((const uint8_t *)im.w, LU_SIZE) == 7);
    CHECK(lu_flags((const uint8_t *)im.w, LU_SIZE) == FLAGS_NEW);
    CHECK(lu_version((const uint8_t *)im.w, 0x100) == 0);          /* too short: no block */
    uint8_t blank[LU_SIZE];
    memset(blank, 0xFF, sizeof(blank));
    CHECK(lu_version(blank, sizeof(blank)) == 0);                  /* erased: version 0 */
    CHECK(lu_find(lu_mem_read, im.w, LU_SIZE, KEY_A, 32) == 1);
    CHECK(lu_find(lu_mem_read, im.w, LU_SIZE, ROOT_1, 56) == 1);
    CHECK(lu_find(lu_mem_read, im.w, LU_SIZE, KEY_B, 32) == 0);
    CHECK(lu_find(lu_mem_read, im.w, LU_SIZE, ROOT_2, 56) == 0);
    /* across every chunk edge: the reader overlaps chunks by key_len - 1 */
    for (uint32_t off = 230; off < 300; off++) {
        make_loader(&im, 1, FLAGS_NEW, 2, 0, 0, off, 0);
        CHECK(lu_find(lu_mem_read, im.w, LU_SIZE, ROOT_1, 56) == 1);
    }
    make_loader(&im, 1, FLAGS_NEW, 2, 0, 0, LU_SIZE - 56, 0);   /* the last bytes */
    CHECK(lu_find(lu_mem_read, im.w, LU_SIZE, ROOT_1, 56) == 1);
    CHECK(lu_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
}

/* ---- the decision ---- */

static void test_decide(void)
{
    img_t c;
    lu_detail_t d;
    KEYS[0] = (lu_key_t){ 0, {1}, KEY_A, 32 };
    KEYS[1] = (lu_key_t){ 1, {2}, ROOT_1, 56 };
    KEYS[2] = (lu_key_t){ 1, {3}, ROOT_2, 56 };
    make_loader(&c, 2, FLAGS_NEW, 3, 0x1000, 0, 0x2000, 0x3000);

    lu_input_t in = base_input(&c, 3);
    CHECK(lu_decide(&in, &d) == LU_OK && d.cand_version == 2 && d.missing == -1);

    in = base_input(&c, 3); in.loader_present = false;
    CHECK(lu_decide(&in, &d) == LU_NO_LOADER);
    in = base_input(&c, 3); in.busy = "a capture";
    CHECK(lu_decide(&in, &d) == LU_BUSY);
    in = base_input(&c, 3); in.low_supply = true;
    CHECK(lu_decide(&in, &d) == LU_LOW_SUPPLY);
    /* confirmed only: trial, pending, untracked all arrive as confirmed = false */
    in = base_input(&c, 3); in.confirmed = false;
    CHECK(lu_decide(&in, &d) == LU_NOT_CONFIRMED);
    /* the slot's manifest must verify now; DFU-installed firmware has none */
    in = base_input(&c, 3); in.format = 0;
    CHECK(lu_decide(&in, &d) == LU_UNSIGNED);
    in = base_input(&c, 3); in.cand = NULL;
    CHECK(lu_decide(&in, &d) == LU_UNSIGNED);
    /* the latch: format 2 only */
    in = base_input(&c, 3); in.format = 1;
    CHECK(lu_decide(&in, &d) == LU_OK);
    in.require_pq = true;
    CHECK(lu_decide(&in, &d) == LU_NEED_FORMAT2);
    in.format = 2;
    CHECK(lu_decide(&in, &d) == LU_OK);

    /* not a loader */
    img_t bad = c;
    ((uint8_t *)bad.w)[FW_INFO_OFFSET] ^= 1;                  /* fw_info magic */
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_BAD_IMAGE);
    bad = c; bad.w[1] = 0x08006201u;                          /* reset handler in the app */
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_BAD_IMAGE);
    bad = c; bad.w[0] = 0x30000000u;                          /* stack outside SRAM */
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_BAD_IMAGE);
    make_loader(&bad, 2, FW_INFO_FLAG_LOADER_POLICY, 3, 0x1000, 0, 0x2000, 0x3000);  /* no enforce flag */
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_BAD_IMAGE);
    /* a loader that does not read the boot log's policy (before 4.0.9) */
    make_loader(&bad, 2, FW_INFO_FLAG_ENFORCES_SIG, 3, 0x1000, 0, 0x2000, 0x3000);
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_NO_POLICY);

    /* the version floor: equal is fine (a rebuild), lower is not */
    in = base_input(&c, 3); in.cur_version = 2;
    CHECK(lu_decide(&in, &d) == LU_OK);
    in.cur_version = 3;
    CHECK(lu_decide(&in, &d) == LU_DOWNGRADE);
    in.cur_version = 0;                                       /* a 4.0.x loader, or unreadable */
    CHECK(lu_decide(&in, &d) == LU_OK);
    /* the same bytes: nothing to do (before the version and key checks) */
    in = base_input(&c, 3); in.cur_same = true; in.cur_version = 9;
    CHECK(lu_decide(&in, &d) == LU_SAME);

    /* every key the app trusts must be in the candidate */
    make_loader(&bad, 2, FLAGS_NEW, 3, 0x1000, 0, 0x2000, 0);   /* lacks root 2 */
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_MISSING_KEY && d.missing == 2);
    make_loader(&bad, 2, FLAGS_NEW, 3, 0, 0, 0x2000, 0x3000);   /* lacks the Ed25519 key */
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_MISSING_KEY && d.missing == 0);
    /* a revoked root is not in the app's list: a loader without it is fine */
    in = base_input(&c, 2);
    make_loader(&bad, 2, FLAGS_NEW, 3, 0x1000, 0, 0x2000, 0);
    in.cand = (const uint8_t *)bad.w;
    CHECK(lu_decide(&in, &d) == LU_OK);
    /* extra keys in the candidate (a new root 3) are fine */
    KEYS[3] = (lu_key_t){ 0, {4}, KEY_B, 32 };
    make_loader(&bad, 3, FLAGS_NEW, 3, 0x1000, 0x1800, 0x2000, 0x3000);
    in = base_input(&bad, 3);
    CHECK(lu_decide(&in, &d) == LU_OK);
    in = base_input(&bad, 4);
    CHECK(lu_decide(&in, &d) == LU_OK);
}

/* ---- the write, with power cuts ---- */

typedef struct {
    uint32_t f[LU_SIZE / 4];   /* the loader area */
    int      ops;              /* erase + program calls so far */
    int      cut_at;           /* the power goes before op number cut_at (0 = never) */
    bool     dead;
    int      prog_fail[LU_SECTORS];    /* program fails this many more times */
    bool     torn;             /* the cut left the sector being programmed half written */
} model_t;

static bool tick(model_t *m)
{
    if (m->dead) return false;
    m->ops++;
    if (m->cut_at && m->ops == m->cut_at) { m->dead = true; return false; }
    return true;
}

static int m_erase(void *ctx, unsigned s)
{
    model_t *m = ctx;
    if (!tick(m)) return -1;
    memset(m->f + s * (LU_SECTOR / 4), 0xFF, LU_SECTOR);
    return 0;
}

static int m_program(void *ctx, unsigned s, const uint32_t *src)
{
    model_t *m = ctx;
    uint32_t *d = m->f + s * (LU_SECTOR / 4);
    if (m->dead) return -1;
    m->ops++;
    if (m->cut_at && m->ops == m->cut_at) {   /* cut a quarter of the way through the sector */
        for (unsigned i = 0; i < LU_SECTOR / 16; i++) d[i] &= src[i];
        m->dead = true;
        return -1;
    }
    for (unsigned i = 0; i < LU_SECTOR / 4; i++) {
        if (d[i] != 0xFFFFFFFFu) return -1;    /* programming over non-erased: PGSERR */
    }
    if (m->prog_fail[s] > 0) {                 /* a flaky sector: half the bytes land */
        m->prog_fail[s]--;
        for (unsigned i = 0; i < LU_SECTOR / 8; i++) d[i] = src[i];
        return -1;
    }
    memcpy(d, src, LU_SECTOR);
    return 0;
}

static int m_equal(void *ctx, unsigned s, const uint32_t *src)
{
    model_t *m = ctx;
    if (m->dead) return -1;
    return memcmp(m->f + s * (LU_SECTOR / 4), src, LU_SECTOR) == 0 ? 0 : -1;
}

static int m_crc(void *ctx, uint32_t *out)
{
    model_t *m = ctx;
    if (m->dead) return -1;
    *out = lu_crc32((const uint8_t *)m->f, LU_SIZE);
    return 0;
}

enum { OLD, NEW, DAMAGED };
static int classify(const model_t *m, const img_t *old, const img_t *nw)
{
    if (memcmp(m->f, old->w, LU_SIZE) == 0) return OLD;
    if (memcmp(m->f, nw->w, LU_SIZE) == 0) return NEW;
    return DAMAGED;
}

static void test_write(void)
{
    img_t old, nw;
    make_loader(&old, 1, FLAGS_NEW, 10, 0x1000, 0, 0x2000, 0);
    make_loader(&nw, 2, FLAGS_NEW, 11, 0x1000, 0, 0x2000, 0x3000);
    uint32_t crc = lu_crc32((const uint8_t *)nw.w, LU_SIZE);

    /* a clean run: 3 erases + 3 programs */
    model_t m = {0};
    memcpy(m.f, old.w, LU_SIZE);
    lu_flash_t io = { &m, m_erase, m_program, m_equal, m_crc };
    unsigned w = 99;
    CHECK(lu_write(&io, nw.w, crc, &w) == LU_W_OK && w == 3);
    CHECK(classify(&m, &old, &nw) == NEW && m.ops == 6);

    /* again: every sector holds the bytes, nothing is touched */
    m.ops = 0;
    CHECK(lu_write(&io, nw.w, crc, &w) == LU_W_SAME && w == 0 && m.ops == 0);

    /* the RAM buffer changed after its CRC was taken: nothing is erased */
    memcpy(m.f, old.w, LU_SIZE);
    m.ops = 0;
    img_t bent = nw;
    bent.w[100] ^= 4;
    CHECK(lu_write(&io, bent.w, crc, &w) == LU_W_RAM && m.ops == 0 && classify(&m, &old, &nw) == OLD);

    /* a power cut before every operation */
    int window = 0, total = 6;
    for (int cut = 1; cut <= total + 1; cut++) {
        model_t c = {0};
        memcpy(c.f, old.w, LU_SIZE);
        c.cut_at = cut;
        lu_flash_t cio = { &c, m_erase, m_program, m_equal, m_crc };
        lu_write_t r = lu_write(&cio, nw.w, crc, NULL);
        int k = classify(&c, &old, &nw);
        if (cut <= total) CHECK(r == LU_W_FAILED);
        else CHECK(r == LU_W_OK && k == NEW);
        if (cut == 1) CHECK(k == OLD);                 /* before the first erase: untouched */
        if (k == DAMAGED) window++;
        if (getenv("LU_DEBUG")) printf("cut %d: r=%d k=%d ops=%d\n", cut, r, k, c.ops);
        /* a failed run that did not lose power (a flash error, not a cut): the app still runs
           and the same command finishes the job */
        c.dead = false; c.cut_at = 0;
        r = lu_write(&cio, nw.w, crc, NULL);
        CHECK((r == LU_W_OK || (r == LU_W_SAME && cut > total)) && classify(&c, &old, &nw) == NEW);
    }
    /* the window: from the first erase until the last program has finished, every cut damages */
    CHECK(window == total - 1);
    printf("loader write: %d of %d cut points leave a damaged loader (the window from the first "
           "erase to the last program)\n", window, total + 1);

    /* a resumed write rewrites only the sectors that differ */
    model_t r = {0};
    memcpy(r.f, nw.w, LU_SIZE);
    memset(r.f + LU_SECTOR / 4, 0xFF, LU_SECTOR);     /* sector 1 erased by a failed run */
    lu_flash_t rio = { &r, m_erase, m_program, m_equal, m_crc };
    CHECK(lu_write(&rio, nw.w, crc, &w) == LU_W_OK && w == 1 && r.ops == 2);

    /* a flaky sector: retried until it reads back */
    model_t f = {0};
    memcpy(f.f, old.w, LU_SIZE);
    f.prog_fail[1] = LU_TRIES - 1;
    lu_flash_t fio = { &f, m_erase, m_program, m_equal, m_crc };
    CHECK(lu_write(&fio, nw.w, crc, &w) == LU_W_OK && w == 3 && classify(&f, &old, &nw) == NEW);

    /* a sector that never takes the bytes: failed, and it stops there */
    model_t g = {0};
    memcpy(g.f, old.w, LU_SIZE);
    g.prog_fail[0] = 100;
    lu_flash_t gio = { &g, m_erase, m_program, m_equal, m_crc };
    CHECK(lu_write(&gio, nw.w, crc, &w) == LU_W_FAILED && w == 1);
    CHECK(memcmp(g.f + LU_SECTOR / 4, old.w + LU_SECTOR / 4, 2 * LU_SECTOR) == 0);   /* 1, 2 untouched */
    g.prog_fail[0] = 0;
    CHECK(lu_write(&gio, nw.w, crc, &w) == LU_W_OK && classify(&g, &old, &nw) == NEW);
}

int main(void)
{
    keys_init();
    test_helpers();
    test_decide();
    test_write();
    if (failures) { printf("test_loader_update: %d FAILED\n", failures); return 1; }
    printf("test_loader_update: all passed\n");
    return 0;
}
