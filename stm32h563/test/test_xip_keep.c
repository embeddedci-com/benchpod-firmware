/*
 * test_xip_keep.c: each firmware slot keeps its own W25Q code images (src/xip_keep.c), on the RAM
 * model of the W25Q. Covers an update (new images arrive later), a rollback (the old images come
 * back), a DFU-installed firmware (no copy), and a power cut during the copy back.
 */
#include "xip_keep.h"
#include "blob_store.h"
#include "w25q.h"
#include "mocks/mock_w25q.h"
#include "mbedtls/sha256.h"

#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d: %s\n", __func__, __LINE__, #cond); fails++; } } while (0)

enum { LEN_XIP = 30000, LEN_PROG = 45000 };
static uint8_t img[6][LEN_PROG];
static blob_manifest_t man[6];

static void make(int n, uint32_t len, uint32_t seed)
{
    uint32_t x = seed;
    for (uint32_t i = 0; i < len; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; img[n][i] = (uint8_t)x; }
    man[n].len = len;
    man[n].version = 0;
    mbedtls_sha256_context c;
    mbedtls_sha256_init(&c); mbedtls_sha256_starts(&c, 0);
    mbedtls_sha256_update(&c, img[n], len); mbedtls_sha256_finish(&c, man[n].sha256); mbedtls_sha256_free(&c);
}

static int mem_src(void *ctx, uint32_t off, uint8_t *buf, uint32_t n)
{
    memcpy(buf, (const uint8_t *)ctx + off, n);
    return 0;
}

/* install-blobs: the live slots get build `b`'s images (0: build A, 1: build B). */
static void install(int b)
{
    CHECK(blob_store_write(BLOB_XIP, man[3 * b].len, 0, man[3 * b].sha256, mem_src, img[3 * b]) == 0);
    CHECK(blob_store_write(BLOB_XIP_PROG, man[3 * b + 1].len, 0, man[3 * b + 1].sha256, mem_src, img[3 * b + 1]) == 0);
    CHECK(blob_store_write(BLOB_XIP_SEQ, man[3 * b + 2].len, 0, man[3 * b + 2].sha256, mem_src, img[3 * b + 2]) == 0);
}

static bool live_is(int b)
{
    const blob_info_t *x = blob_store_info(BLOB_XIP), *p = blob_store_info(BLOB_XIP_PROG), *q = blob_store_info(BLOB_XIP_SEQ);
    return x->present && p->present && q->present && memcmp(q->sha256, man[3 * b + 2].sha256, 32) == 0 && memcmp(x->sha256, man[3 * b].sha256, 32) == 0 &&
           memcmp(p->sha256, man[3 * b + 1].sha256, 32) == 0;
}

static xip_keep_result_t sync(int slot, int b)
{
    const blob_manifest_t *const want[XIP_KEEP_IMAGES] = { &man[3 * b], &man[3 * b + 1], &man[3 * b + 2] };
    return xip_keep_sync(slot, want);
}

static void test_update_and_rollback(void)
{
    mock_w25q_reset();
    CHECK(blob_store_load() >= 0);
    install(0);
    xip_keep_result_t r = sync(0, 0);            /* build A runs from slot fw */
    CHECK(r.saved == 3 && r.restored == 0 && r.stale == 0);
    r = sync(0, 0);
    CHECK(r.saved == 0 && r.restored == 0 && r.stale == 0);   /* nothing to do twice */

    r = sync(1, 1);                              /* build B installed in fw-b, blobs not yet */
    CHECK(r.stale == 3 && r.restored == 0);
    CHECK(live_is(0));                           /* left alone */
    install(1);
    r = sync(1, 1);
    CHECK(r.saved == 3 && r.stale == 0);

    r = sync(0, 0);                              /* rollback to build A */
    CHECK(r.restored == 3 && r.stale == 0);
    CHECK(live_is(0));
    r = sync(1, 1);                              /* and forward again */
    CHECK(r.restored == 3 && live_is(1));

    /* reload from the chip: the copies survive a reboot */
    CHECK(blob_store_load() >= 0);
    r = sync(0, 0);
    CHECK(r.restored == 3 && live_is(0));
}

static void test_verified_rollback(void)
{
    const blob_manifest_t *want[] = { &man[0], &man[1], &man[2] };
    mock_w25q_reset();
    CHECK(blob_store_load() == 0);
    CHECK(!xip_keep_prepare(-1, want));
    CHECK(!xip_keep_prepare(0, want));
    install(0);
    CHECK(xip_keep_prepare(0, want));
    CHECK(xip_keep_prepare(1, want));
    /* Header and digest still match, but the payload changed. */
    uint32_t off = blob_slot_base(BLOB_XIP_SEQ_K0) + BLOB_HDR_SIZE + 12;
    mock_w25q[off] ^= 1;
    CHECK(blob_store_verify(BLOB_XIP_SEQ_K0) != 0);
    CHECK(xip_keep_prepare(0, want));
    CHECK(blob_store_verify(BLOB_XIP_SEQ_K0) == 0);
    mock_w25q[off] ^= 1;
    mock_w25q[blob_slot_base(BLOB_XIP_SEQ) + BLOB_HDR_SIZE] ^= 1;
    CHECK(!xip_keep_prepare(0, want));
    CHECK(xip_keep_prepare(1, want));   /* the other slot is intact */
    install(1);
    CHECK(!xip_keep_prepare(0, want));
    CHECK(live_is(1));
    CHECK(sync(0, 0).stale == 1);
    CHECK(blob_store_verify(BLOB_XIP_SEQ) == 0); /* bad backup did not erase the new image */
    CHECK(memcmp(blob_store_info(BLOB_XIP_SEQ)->sha256, man[5].sha256, 32) == 0);
}

static void test_no_slot(void)
{
    mock_w25q_reset();
    CHECK(blob_store_load() >= 0);
    install(0);
    xip_keep_result_t r = sync(-1, 0);
    CHECK(r.saved == 0 && r.stale == 0);
    r = sync(-1, 1);
    CHECK(r.stale == 3 && r.restored == 0);
}

static void test_cut_during_restore(void)
{
    for (int cut = 1; cut < 40; cut++) {
        mock_w25q_reset();
        CHECK(blob_store_load() >= 0);
        install(0); sync(0, 0);
        install(1); sync(1, 1);
        mock_w25q_cut_after = cut;
        if (setjmp(mock_w25q_power_jmp) == 0) (void)sync(0, 0);
        mock_w25q_cut_after = 0;
        CHECK(blob_store_load() >= 0);           /* the reboot */
        xip_keep_result_t r = sync(0, 0);
        CHECK(r.stale == 0);
        CHECK(live_is(0));
    }
}

/* blob_store's per-build manifest: not used here. */
const blob_manifest_t *blob_manifest(blob_id_t id) { (void)id; return NULL; }

int main(void)
{
    make(0, LEN_XIP, 11); make(1, LEN_PROG, 12); make(2, LEN_XIP, 13);
    make(3, LEN_XIP, 21); make(4, LEN_PROG, 22); make(5, LEN_XIP, 23);
    test_update_and_rollback();
    test_verified_rollback();
    test_no_slot();
    test_cut_during_restore();
    if (fails) { printf("test_xip_keep: %d FAILED\n", fails); return 1; }
    printf("test_xip_keep: all passed\n");
    return 0;
}
