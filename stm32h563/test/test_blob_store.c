/* Host tests for blob_store: slots in the W25Q, written so that a power cut anywhere leaves a
   slot either empty or complete, never present with bad data. */
#include "blob_store.h"
#include "w25q.h"
#include "mocks/mock_w25q.h"
#include "emi_log.h"
#include "c3_image.h"
#include "ice40_flash.h"
#include "mbedtls/sha256.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { \
        printf("FAIL %s:%d: ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static void fill(uint8_t *buf, uint32_t n, uint32_t seed) {
    uint32_t x = seed ? seed : 1u;
    for (uint32_t i = 0; i < n; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; buf[i] = (uint8_t)x; }
}

static void sha(const uint8_t *buf, uint32_t n, uint8_t out[32]) {
    mbedtls_sha256_context c;
    mbedtls_sha256_init(&c); mbedtls_sha256_starts(&c, 0);
    mbedtls_sha256_update(&c, buf, n); mbedtls_sha256_finish(&c, out); mbedtls_sha256_free(&c);
}

static int mem_src(void *ctx, uint32_t off, uint8_t *buf, uint32_t n) {
    memcpy(buf, (const uint8_t *)ctx + off, n);
    return 0;
}

static uint8_t img[1200000];   /* bigger than a gateware slot, smaller than the ESP slot */

static void test_empty_flash(void) {
    mock_w25q_reset();
    CHECK(blob_store_load() == 0, "an erased flash has slots");
    for (int i = 0; i < BLOB_COUNT; i++)
        CHECK(!blob_store_present((blob_id_t)i), "%s present on an erased flash", blob_name((blob_id_t)i));
}

static void test_write_read_verify(void) {
    const uint32_t n = 104090;   /* an iCE40UP5K bitstream */
    uint8_t d[32], back[300];
    mock_w25q_reset();
    blob_store_load();
    fill(img, n, 7); sha(img, n, d);
    CHECK(blob_store_write(BLOB_GW0, n, 46, d, mem_src, img) == 0, "write failed");
    CHECK(mock_w25q_bad_programs == 0, "programmed over unerased bits (%d)", mock_w25q_bad_programs);
    CHECK(blob_store_load() == 1, "reload sees %d slots", blob_store_load());
    const blob_info_t *in = blob_store_info(BLOB_GW0);
    CHECK(in->present && in->len == n && in->version == 46 && memcmp(in->sha256, d, 32) == 0,
          "header does not match what was written");
    CHECK(blob_store_verify(BLOB_GW0) == 0, "verify failed on a good slot");
    CHECK(blob_store_read((void *)(uintptr_t)BLOB_GW0, n - 300, back, 300) == 0 &&
          memcmp(back, img + n - 300, 300) == 0, "read-back differs at the tail");
    CHECK(blob_store_read((void *)(uintptr_t)BLOB_GW0, n - 10, back, 11) != 0, "read past the end allowed");
    CHECK(blob_store_read((void *)(uintptr_t)BLOB_GW1, 0, back, 1) != 0, "read of an empty slot allowed");
    /* The gateware the iCE40 boots from (offset 0) is never touched. */
    for (uint32_t a = 0; a < 0x100000u; a++)
        if (mock_w25q[a] != 0xFF) { CHECK(0, "offset 0x%06x below the slots was written", a); break; }
}

static void test_bad_hash_leaves_slot_empty(void) {
    const uint32_t n = 5000;
    uint8_t d[32];
    mock_w25q_reset();
    fill(img, n, 3); sha(img, n, d);
    d[0] ^= 1;
    CHECK(blob_store_write(BLOB_GW1, n, 1, d, mem_src, img) != 0, "a wrong digest was committed");
    CHECK(!blob_store_present(BLOB_GW1), "slot present after a failed write");
    CHECK(blob_store_load() == 0, "reload finds a slot after a failed write");
}

static void test_limits(void) {
    uint8_t d[32] = {0};
    mock_w25q_reset();
    CHECK(blob_store_write(BLOB_GW0, blob_slot_capacity(BLOB_GW0) + 1, 0, d, mem_src, img) != 0,
          "an oversized gateware was accepted");
    CHECK(blob_store_write(BLOB_ESP, 0, 0, d, mem_src, img) != 0, "an empty blob was accepted");
    CHECK(blob_from_name("esp") == BLOB_ESP && blob_from_name("gw1") == BLOB_GW1 &&
          blob_from_name("nope") == -1, "name lookup");
    /* Slots do not overlap and the ESP slot holds a whole 4 MB C3 flash. */
    CHECK(blob_slot_base(BLOB_GW0) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_GW0) <= blob_slot_base(BLOB_GW1), "gw0/gw1 overlap");
    CHECK(blob_slot_base(BLOB_GW1) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_GW1) <= blob_slot_base(BLOB_ESP), "gw1/esp overlap");
    CHECK(blob_slot_capacity(BLOB_ESP) >= 0x400000u - BLOB_HDR_SIZE, "esp slot too small");
    /* gw2 (the emulation image) sits in the free space between the proxy slot and the ESP slot. */
    CHECK(blob_from_name("gw2") == BLOB_GW2 && blob_listed(BLOB_GW2), "gw2 is a listed release blob");
    /* No ESP32-C3 on the board: esp is neither listed nor found by name; the others are. */
    blob_store_set_esp_listed(false);
    CHECK(!blob_listed(BLOB_ESP) && blob_from_name("esp") == -1, "esp listed on a board without the C3");
    CHECK(blob_listed(BLOB_GW0) && blob_from_name("gw1") == BLOB_GW1, "the C3 setting hid a gateware slot");
    blob_store_set_esp_listed(true);
    CHECK(blob_listed(BLOB_ESP) && blob_from_name("esp") == BLOB_ESP, "esp not listed again");
    /* xip uses the start of the old esp slot (no firmware keeps a C3 copy there any more): listed
       when the board can run it, with or without the C3. */
    CHECK(!blob_listed(BLOB_XIP) && blob_from_name("xip") == -1, "xip listed by default");
    blob_store_set_xip_listed(true);
    CHECK(blob_listed(BLOB_XIP) && blob_listed(BLOB_ESP), "xip and esp not both listed on a pod with the C3");
    blob_store_set_esp_listed(false);
    CHECK(blob_listed(BLOB_XIP) && blob_from_name("xip") == BLOB_XIP, "xip not listed without the C3");
    CHECK(blob_slot_base(BLOB_XIP) == 0x200000u && blob_slot_capacity(BLOB_XIP) == 0x40000u - BLOB_HDR_SIZE,
          "xip slot: 256 KB at the start of the old esp slot");
    CHECK(blob_slot_base(BLOB_XIP) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_XIP) <= 0x5FF000u,
          "xip slot reaches the C3 record sector");
    /* xip_prog: the next 256 KB, listed with xip */
    CHECK(blob_listed(BLOB_XIP_PROG) && blob_from_name("xip_prog") == BLOB_XIP_PROG, "xip_prog not listed with xip");
    CHECK(blob_slot_base(BLOB_XIP_PROG) == 0x240000u && blob_slot_capacity(BLOB_XIP_PROG) == 0x40000u - BLOB_HDR_SIZE,
          "xip_prog slot: 256 KB after the xip slot");
    CHECK(blob_slot_base(BLOB_XIP_PROG) >= blob_slot_base(BLOB_XIP) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_XIP) &&
          blob_slot_base(BLOB_XIP_PROG) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_XIP_PROG) <= 0x5FF000u,
          "xip_prog slot overlaps xip or reaches the C3 record sector");
    /* xip_seq: 0x500000, with its two keep copies after it, all below the C3 record sector */
    CHECK(blob_listed(BLOB_XIP_SEQ) && blob_from_name("xip_seq") == BLOB_XIP_SEQ, "xip_seq not listed with xip");
    CHECK(blob_slot_base(BLOB_XIP_SEQ) == 0x500000u && blob_slot_capacity(BLOB_XIP_SEQ) == 0x40000u - BLOB_HDR_SIZE, "xip_seq slot");
    CHECK(blob_slot_base(BLOB_XIP_SEQ_K0) == 0x540000u && blob_slot_base(BLOB_XIP_SEQ_K1) == 0x580000u &&
          blob_slot_base(BLOB_XIP_SEQ_K1) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_XIP_SEQ_K1) <= 0x5FF000u,
          "xip_seq keep slots overlap each other or reach the C3 record sector");
    blob_store_set_xip_listed(false);
    CHECK(!blob_listed(BLOB_XIP_SEQ) && blob_from_name("xip_seq") == -1, "xip_seq listed without xip");
    CHECK(!blob_listed(BLOB_XIP_PROG) && blob_from_name("xip_prog") == -1, "xip_prog listed without xip");
    blob_store_set_xip_listed(true);
    blob_store_set_esp_listed(true);
    CHECK(blob_listed(BLOB_XIP_PROG), "xip_prog not listed on a pod with the C3");
    blob_store_set_xip_listed(false);
    CHECK(blob_slot_base(BLOB_PROXY) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_PROXY) <= blob_slot_base(BLOB_GW2) &&
          blob_slot_base(BLOB_GW2) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_GW2) <= blob_slot_base(BLOB_ESP),
          "gw2 overlaps the proxy or esp slot");
    CHECK(blob_slot_capacity(BLOB_GW2) == blob_slot_capacity(BLOB_GW0), "gw2 holds a gateware image");
    CHECK(blob_slot_base(BLOB_ESP) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_ESP) <= MOCK_W25Q_BYTES, "esp slot past 8 MB");
}

static void test_other_slots_untouched(void) {
    const uint32_t n1 = 104090, n2 = 150000;
    static uint8_t gw[104090];
    uint8_t d1[32], d2[32];
    mock_w25q_reset();
    fill(gw, n1, 11); sha(gw, n1, d1);
    fill(img, n2, 12); sha(img, n2, d2);
    CHECK(blob_store_write(BLOB_GW0, n1, 46, d1, mem_src, gw) == 0, "gw0 write");
    CHECK(blob_store_write(BLOB_XIP, n2, 0, d2, mem_src, img) == 0, "xip write");
    CHECK(blob_store_load() == 2, "both slots present");
    CHECK(blob_store_verify(BLOB_GW0) == 0 && blob_store_verify(BLOB_XIP) == 0, "verify after both writes");
    CHECK(blob_store_write(BLOB_ESP, n2, 0, d2, mem_src, img) != 0, "legacy write allowed");
    CHECK(blob_store_clear(BLOB_ESP) != 0, "legacy erase allowed");
    CHECK(blob_store_load() == 2 && blob_store_verify(BLOB_XIP) == 0, "legacy access damaged XIP");
    /* Rewriting a slot with new content replaces it. */
    fill(gw, n1, 13); sha(gw, n1, d1);
    CHECK(blob_store_write(BLOB_GW0, n1, 47, d1, mem_src, gw) == 0, "gw0 rewrite");
    CHECK(blob_store_info(BLOB_GW0)->version == 47 && blob_store_verify(BLOB_GW0) == 0, "rewrite took");
    CHECK(blob_store_verify(BLOB_XIP) == 0, "xip damaged by a gw0 rewrite");
    CHECK(mock_w25q_bad_programs == 0, "programmed over unerased bits");
}

/* blob_store_clear empties one slot (now and after a reboot) and leaves the others alone. */
static void test_clear(void) {
    const uint32_t n = 3000;
    uint8_t d[32];
    mock_w25q_reset();
    fill(img, n, 21); sha(img, n, d);
    CHECK(blob_store_write(BLOB_CA, n, 0, d, mem_src, img) == 0, "ca write");
    CHECK(blob_store_write(BLOB_PROXY, n, 0, d, mem_src, img) == 0, "proxy write");
    CHECK(blob_store_clear(BLOB_CA) == 0, "clear failed");
    CHECK(!blob_store_present(BLOB_CA), "present after clear");
    CHECK(blob_store_present(BLOB_PROXY) && blob_store_verify(BLOB_PROXY) == 0, "neighbour damaged");
    blob_store_load();
    CHECK(!blob_store_present(BLOB_CA) && blob_store_present(BLOB_PROXY), "reload after clear");
    CHECK(blob_store_clear(BLOB_CA) == 0, "clearing an empty slot");
    CHECK(blob_store_clear((blob_id_t)BLOB_SLOT_COUNT) != 0, "cleared a slot that does not exist");
    /* A new write into a cleared slot works (the rest of the old data is erased by the write). */
    fill(img, n, 22); sha(img, n, d);
    CHECK(blob_store_write(BLOB_CA, n, 0, d, mem_src, img) == 0 && blob_store_verify(BLOB_CA) == 0,
          "write after clear");
    CHECK(mock_w25q_bad_programs == 0, "programmed over unerased bits");
}

static void test_corruption_detected(void) {
    const uint32_t n = 20000;
    uint8_t d[32];
    mock_w25q_reset();
    fill(img, n, 21); sha(img, n, d);
    CHECK(blob_store_write(BLOB_GW1, n, 2, d, mem_src, img) == 0, "write");
    mock_w25q[blob_slot_base(BLOB_GW1) + BLOB_HDR_SIZE + 1234] ^= 0x10;
    CHECK(blob_store_verify(BLOB_GW1) != 0, "a flipped data bit passed verify");
    mock_w25q[blob_slot_base(BLOB_GW1) + BLOB_COMMIT_OFF] = 0x00;   /* torn commit word */
    blob_store_load();
    CHECK(!blob_store_present(BLOB_GW1), "a slot without its commit word reads as present");
}

/* Replacement starts with a valid boot slot. Interrupt every erase and
   program operation of a full iCE40 image, reboot, then retry the upload. */
static void test_gateware_replace_power_cut(void) {
    enum { N = 104090 };
    static uint8_t old[N], next[N];
    uint8_t before[32], after[32];
    fill(old, N, 71); sha(old, N, before);
    fill(next, N, 72); sha(next, N, after);
    mock_w25q_reset();
    blob_store_load();
    CHECK(blob_store_write(BLOB_GW0, N, 72, after, mem_src, next) == 0, "reference install");
    const int total = mock_w25q_ops;
    CHECK(total > 0, "no flash operations");
    for (int cut = 1; cut <= total; cut++) {
        mock_w25q_reset();
        blob_store_load();
        CHECK(blob_store_write(BLOB_GW0, N, 71, before, mem_src, old) == 0, "original image");
        if (setjmp(mock_w25q_power_jmp) == 0) {
            mock_w25q_cut_after = cut;
            blob_store_write(BLOB_GW0, N, 72, after, mem_src, next);
            CHECK(0, "did not interrupt operation %d", cut);
        }
        mock_w25q_cut_after = 0;
        mock_w25q_open_depth = 0;   /* power-on resets the controller, not flash */
        blob_store_load();
        const blob_info_t *info = blob_store_info(BLOB_GW0);
        if (cut == 1) {
            CHECK(info->present && info->version == 71 && !memcmp(info->sha256, before, 32)
                  && blob_store_verify(BLOB_GW0) == 0, "lost original before first erase");
        } else {
            CHECK(!info->present, "cut %d exposed an incomplete replacement", cut);
        }
        CHECK(blob_store_write(BLOB_GW0, N, 72, after, mem_src, next) == 0, "retry at %d", cut);
        blob_store_load();
        info = blob_store_info(BLOB_GW0);
        CHECK(info->present && info->version == 72 && !memcmp(info->sha256, after, 32)
              && blob_store_verify(BLOB_GW0) == 0 && !mock_w25q_bad_programs, "recovery at %d", cut);
    }
    printf("gateware replacement: %d interruption points checked\n", total);
}

/* Cut the power before every operation of a write: the slot must come back either empty
   (cut before the commit word) or complete and intact, and the other slot must be unharmed. */
static void test_power_cut_anywhere(void) {
    const uint32_t n = 9000;
    static uint8_t a[9000], b[9000];
    uint8_t da[32], db[32];
    fill(a, n, 31); sha(a, n, da);
    fill(b, n, 32); sha(b, n, db);

    mock_w25q_reset();
    CHECK(blob_store_write(BLOB_GW0, n, 1, da, mem_src, a) == 0, "baseline write");
    int total = mock_w25q_ops;
    mock_w25q_reset();
    CHECK(blob_store_write(BLOB_GW1, n, 9, db, mem_src, b) == 0, "other slot");
    int base_ops = mock_w25q_ops;
    (void)base_ops;

    int complete = 0, empty = 0;
    for (int cut = 1; cut <= total; cut++) {
        mock_w25q_reset();
        blob_store_write(BLOB_GW1, n, 9, db, mem_src, b);
        mock_w25q_ops = 0;
        mock_w25q_cut_after = cut;
        if (setjmp(mock_w25q_power_jmp) == 0) {
            blob_store_write(BLOB_GW0, n, 1, da, mem_src, a);
            mock_w25q_cut_after = 0;
        }
        mock_w25q_cut_after = 0;
        blob_store_load();
        if (blob_store_present(BLOB_GW0)) {
            complete++;
            CHECK(blob_store_verify(BLOB_GW0) == 0, "cut %d: slot present but its data is bad", cut);
        } else {
            empty++;
        }
        CHECK(blob_store_present(BLOB_GW1) && blob_store_verify(BLOB_GW1) == 0,
              "cut %d: the other slot was damaged", cut);
    }
    /* Only the very last op (the commit word) makes the slot valid. */
    CHECK(complete == 0 || complete == 1, "slot valid after %d different cut points", complete);
    CHECK(empty >= total - 1, "only %d of %d cuts left the slot empty", empty, total);
}

static void test_no_flash(void) {
    mock_w25q_reset();
    mock_w25q_id[0] = 0xFF; mock_w25q_id[1] = 0xFF; mock_w25q_id[2] = 0xFF;
    CHECK(blob_store_load() == -1, "a missing flash was accepted");
    mock_w25q_reset();
    mock_w25q_id[2] = 0x16;   /* 4 MB: too small for the ESP slot */
    CHECK(blob_store_load() == -1, "a 4 MB flash was accepted");
    int ops = mock_w25q_ops;
    CHECK(blob_store_clear(BLOB_GW0) != 0 && mock_w25q_ops == ops, "erase after failed probe");
    mock_w25q_reset();
    mock_w25q_id[2] = 0x18;   /* W25Q128 */
    CHECK(blob_store_load() == 0, "a W25Q128 was refused");
}

/* The FW slot (firmware copy written at OTA commit): stores and verifies like the others, lies
   above the release slots, touches nothing below it, and stays out of what installers see. */
static void test_fw_slot(void) {
    const uint32_t n = 526216;   /* a 3.5.x firmware image */
    uint8_t d[32], back[64];
    mock_w25q_reset();
    blob_store_load();
    fill(img, n, 41); sha(img, n, d);
    CHECK(blob_slot_base(BLOB_FW) >= blob_slot_base(BLOB_ESP) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_ESP),
          "fw slot overlaps esp");
    CHECK(blob_slot_base(BLOB_FW) + BLOB_HDR_SIZE + blob_slot_capacity(BLOB_FW) <= MOCK_W25Q_BYTES,
          "fw slot past 8 MB");
    CHECK(blob_slot_capacity(BLOB_FW) >= 912u * 1024u, "fw slot smaller than the 912 KB image area");
    CHECK(blob_store_write(BLOB_FW, n, 0, d, mem_src, img) == 0, "fw write failed");
    CHECK(mock_w25q_bad_programs == 0, "programmed over unerased bits");
    blob_store_load();
    CHECK(blob_store_present(BLOB_FW) && blob_store_verify(BLOB_FW) == 0, "fw slot not intact");
    CHECK(blob_store_read((void *)(uintptr_t)BLOB_FW, n - 64, back, 64) == 0 &&
          memcmp(back, img + n - 64, 64) == 0, "fw read-back differs");
    for (uint32_t a = 0; a < blob_slot_base(BLOB_FW); a++)
        if (mock_w25q[a] != 0xFF) { CHECK(0, "fw write touched 0x%06x below its slot", a); break; }
    /* Not a release blob: not addressable by name (OTA targets, installers), no manifest state. */
    CHECK(blob_from_name("fw") == -1, "fw is addressable as a blob name");
    CHECK(blob_state(BLOB_FW) == BLOB_STATE_UNKNOWN, "fw has a manifest state");
    for (int i = 0; i < BLOB_COUNT; i++)
        CHECK(!blob_store_present((blob_id_t)i), "release slot %s present after a fw write", blob_name((blob_id_t)i));
}

/* blob_state_of: what an installer is told about each slot. */
static void test_state(void) {
    blob_info_t have = {0};
    blob_manifest_t want = { .len = 100, .version = 46 };
    memset(want.sha256, 0xAB, 32);
    CHECK(blob_state_of(&have, &want) == BLOB_STATE_MISSING, "empty slot not missing");
    have.present = true; have.len = 100; memset(have.sha256, 0xAB, 32);
    CHECK(blob_state_of(&have, &want) == BLOB_STATE_OK, "matching slot not ok");
    have.sha256[31] ^= 1;
    CHECK(blob_state_of(&have, &want) == BLOB_STATE_OUTDATED, "different blob not outdated");
    have.sha256[31] ^= 1; have.len = 99;
    CHECK(blob_state_of(&have, &want) == BLOB_STATE_OUTDATED, "different length not outdated");
    want.len = 0;
    CHECK(blob_state_of(&have, &want) == BLOB_STATE_UNKNOWN, "no expectation not unknown");
    have.present = false;
    CHECK(blob_state_of(&have, &want) == BLOB_STATE_UNKNOWN, "empty + no expectation not unknown");
    CHECK(strcmp(blob_state_str(BLOB_STATE_OUTDATED), "outdated") == 0, "state names");
}

/* The firmware's generated manifest is not linked into the host test. */
const blob_manifest_t *blob_manifest(blob_id_t id) { (void)id; return NULL; }

/* The EMI test build's run log (emi_log.h) is not a slot, so nothing else stops a slot from moving
   into its range: its erase ahead at every boot would then wipe that slot (gw2 and the wiring
   slots did, while the log sat at 0x192000). No slot, the C3 record sector and the gateware
   identity sector may overlap it, and it must fit the smallest W25Q the store accepts (8 MB). */
static bool overlaps(uint32_t a, uint32_t a_end, uint32_t b, uint32_t b_end) {
    return a < b_end && b < a_end;
}

static void test_emi_log_range(void) {
    CHECK(EMI_LOG_BASE % EMI_LOG_SECTOR == 0 && EMI_LOG_END % EMI_LOG_SECTOR == 0 && EMI_LOG_BASE < EMI_LOG_END,
          "emi log range 0x%lx-0x%lx not whole sectors", (unsigned long)EMI_LOG_BASE, (unsigned long)EMI_LOG_END);
    CHECK(EMI_LOG_END <= MOCK_W25Q_BYTES, "emi log past 8 MB");
    for (int i = 0; i < BLOB_SLOT_COUNT; i++) {
        /* esp is the retired 4 MB slot the newer slots and the log live in: no firmware fills it
           any more (the C3 image goes straight into the C3). */
        if (i == BLOB_ESP) continue;
        const uint32_t b = blob_slot_base((blob_id_t)i);
        const uint32_t e = b + BLOB_HDR_SIZE + blob_slot_capacity((blob_id_t)i);
        const bool cache = i >= BLOB_SDO0 && i <= BLOB_SDO2;
        CHECK(b % BLOB_HDR_SIZE == 0 && e % BLOB_HDR_SIZE == 0 &&
              (cache ? b >= GW_BOOT_LIMIT && e <= GW_IDENT_OFF : b >= GW_IDENT_OFF + BLOB_HDR_SIZE) &&
              e > b && e <= MOCK_W25Q_BYTES,
              "invalid slot bounds %s", blob_name(i));
        CHECK(!overlaps(b, e, C3_IMAGE_REC_ADDR, C3_IMAGE_REC_ADDR + BLOB_HDR_SIZE),
              "slot %s overlaps C3 record", blob_name(i));
        for (int j = 0; j < i; ++j) {
            if (j == BLOB_ESP) continue;
            uint32_t start = blob_slot_base(j);
            CHECK(!overlaps(b, e, start, start + BLOB_HDR_SIZE + blob_slot_capacity(j)),
                  "slots %s and %s overlap", blob_name(i), blob_name(j));
        }
        CHECK(!overlaps(EMI_LOG_BASE, EMI_LOG_END, b, e), "emi log 0x%lx-0x%lx overlaps slot %s 0x%lx-0x%lx",
              (unsigned long)EMI_LOG_BASE, (unsigned long)EMI_LOG_END, blob_name((blob_id_t)i),
              (unsigned long)b, (unsigned long)e);
    }
    CHECK(!overlaps(EMI_LOG_BASE, EMI_LOG_END, C3_IMAGE_REC_ADDR, C3_IMAGE_REC_ADDR + 0x1000u),
          "emi log overlaps the C3 record sector");
    CHECK(!overlaps(EMI_LOG_BASE, EMI_LOG_END, 0u, GW_IDENT_OFF + 0x1000u),
          "emi log overlaps the boot gateware or its identity sector");
}

int main(void) {
    test_state();
    test_empty_flash();
    test_write_read_verify();
    test_bad_hash_leaves_slot_empty();
    test_limits();
    test_other_slots_untouched();
    test_clear();
    test_corruption_detected();
    test_power_cut_anywhere();
    test_gateware_replace_power_cut();
    test_no_flash();
    test_fw_slot();
    test_emi_log_range();
    if (fails) { printf("test_blob_store: %d FAILED\n", fails); return 1; }
    printf("test_blob_store: all passed\n");
    return 0;
}
