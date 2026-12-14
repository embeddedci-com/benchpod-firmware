/*
 * test_ota_pq.c: OTA with a format 2 manifest (src/ota.c, fw_sign.h).
 *
 * The begin carries the 128-byte head (checked on its Ed25519 signature); the client sends the
 * 2,972-byte post-quantum part (HSS) right after the image in the same data stream, and ota_end verifies the
 * image hash and then both signatures over the whole manifest. Vectors: vectors/fwsign2_vectors.h
 * (tools/fwsign.py vectors --format 2).
 */
#include "ota.h"
#include "fw_sign.h"
#include "mocks/mock_ota_psram.h"
#include "mbedtls/sha256.h"

#include "vectors/fwsign2_vectors.h"

#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond, ...)                                        \
    do {                                                        \
        if (!(cond)) {                                           \
            printf("FAIL %s:%d: ", __func__, __LINE__);          \
            printf(__VA_ARGS__);                                 \
            printf("\n");                                        \
            failures++;                                          \
        }                                                        \
    } while (0)

#define NCASES (sizeof(vec_cases) / sizeof(vec_cases[0]))

static int find(const char *name)
{
    for (size_t i = 0; i < NCASES; i++)
        if (strcmp(vec_cases[i].name, name) == 0) return (int)i;
    printf("FAIL: no vector \"%s\"\n", name);
    failures++;
    return 0;
}

static void hex_of(const uint8_t d[32], char out[65])
{
    for (int i = 0; i < 32; i++) sprintf(out + i * 2, "%02x", d[i]);
    out[64] = '\0';
}

/* Begin with the case's head, send the image, then `tail_len` bytes of its LMS part (in one or
   two chunks), end. Returns ota_end's result, or -2 when an earlier step refused. */
static int stage(int c, ota_target_t target, size_t tail_len, bool split)
{
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[c].image];
    const uint8_t *sig = vec_cases[c].sig;
    char hex[65];
    hex_of(img->sha256, hex);
    ota_abort();
    if (ota_begin_signed((uint32_t)img->len, hex, target, 0, sig, FW_SIGN_MANIFEST_LEN) != 0) return -2;
    if (ota_data(0, img->data, (uint32_t)img->len) != 0) return -2;
    const uint8_t *tail = sig + FW_SIGN_MANIFEST_LEN;
    if (tail_len) {
        if (split) {
            size_t a = tail_len / 2;
            if (ota_data((uint32_t)img->len + (uint32_t)a, tail + a, (uint32_t)(tail_len - a)) != 0) return -2;
            if (ota_data((uint32_t)img->len, tail, (uint32_t)a) != 0) return -2;
        } else if (ota_data((uint32_t)img->len, tail, (uint32_t)tail_len) != 0) {
            return -2;
        }
    }
    return ota_end();
}

static void test_format2(void)
{
    int fw = find("format 2 good firmware");
    int blob = find("format 2 good gateware blob");
    int lms_bad = find("format 2 LMS signature byte flipped");
    int path_bad = find("format 2 LMS path byte flipped");
    int ed_bad = find("format 2 Ed25519 byte flipped");
    int swapped = find("format 2 LMS signature of another manifest");
    int f1 = find("format 1 still accepted");

    extern int shim_rtos_fail_after;
    shim_rtos_fail_after = 0;
    CHECK(stage(fw, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == -1, "allocation failure");
    CHECK(strcmp(ota_error(), "out of memory") == 0, "error: %s", ota_error());

    CHECK(stage(fw, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == 0, "good firmware: %s", ota_error());
    CHECK(strcmp(ota_sig_result(), "ok") == 0, "result %s", ota_sig_result());
    CHECK(ota_received() == ota_size() + FW_SIGN_PQ_TAIL_LEN, "received %lu", (unsigned long)ota_received());
    CHECK(stage(blob, OTA_TARGET_GW1, FW_SIGN_PQ_TAIL_LEN, true) == 0, "good blob, tail in two chunks: %s",
          ota_error());

    /* the LMS part missing or cut short: not verified */
    CHECK(stage(fw, OTA_TARGET_FIRMWARE, 0, false) != 0, "no LMS part verified");
    CHECK(strstr(ota_error(), "LMS part missing") != NULL, "error: %s", ota_error());
    CHECK(stage(fw, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN - 1, false) != 0, "short LMS part verified");

    /* a bad LMS part passes the begin (Ed25519) and fails at the end */
    CHECK(stage(lms_bad, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == -1, "bad LMS signature");
    CHECK(strstr(ota_error(), "post-quantum") != NULL, "error: %s", ota_error());
    CHECK(strcmp(ota_sig_result(), "signature") == 0, "result %s", ota_sig_result());
    CHECK(stage(path_bad, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == -1, "bad LMS path");
    CHECK(stage(swapped, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == -1, "another manifest's LMS");

    /* a bad Ed25519 signature is refused at the begin, before anything is staged */
    CHECK(stage(ed_bad, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == -2, "bad Ed25519 began");

    /* nothing may go past the LMS part */
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[fw].image];
    char hex[65];
    hex_of(img->sha256, hex);
    ota_abort();
    CHECK(ota_begin_signed((uint32_t)img->len, hex, OTA_TARGET_FIRMWARE, 0, vec_cases[fw].sig,
                           FW_SIGN_MANIFEST_LEN) == 0, "begin");
    uint8_t one = 0;
    CHECK(ota_data((uint32_t)img->len + FW_SIGN_PQ_TAIL_LEN, &one, 1) != 0, "byte after the LMS part taken");

    /* format 1 is unchanged: no LMS part, and a byte after the image is out of range */
    CHECK(stage(f1, OTA_TARGET_FIRMWARE, 0, false) == 0, "format 1: %s", ota_error());
    ota_abort();
    img = &vec_images[vec_cases[f1].image];
    hex_of(img->sha256, hex);
    CHECK(ota_begin_signed((uint32_t)img->len, hex, OTA_TARGET_FIRMWARE, 0, vec_cases[f1].sig,
                           FW_SIGN_MANIFEST_LEN) == 0, "begin f1");
    CHECK(ota_data((uint32_t)img->len, &one, 1) != 0, "format 1 took a byte after the image");

    /* the bridge checks its manifest itself and knows format 1 only */
    CHECK(stage(blob, OTA_TARGET_BRIDGE, FW_SIGN_PQ_TAIL_LEN, false) == -2, "bridge took format 2");
    CHECK(strcmp(ota_error(), "bad target") == 0 || strstr(ota_error(), "format 1") != NULL,
          "bridge error: %s", ota_error());   /* host builds have no bridge target */

    /* the policy that will require format 2 */
    fw_sign_set_require_pq(true);
    CHECK(stage(f1, OTA_TARGET_FIRMWARE, 0, false) == -2, "format 1 began with format 2 required");
    CHECK(strstr(ota_error(), "requires format 2") != NULL, "error: %s", ota_error());
    CHECK(stage(fw, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == 0, "format 2 required: %s", ota_error());
    fw_sign_set_require_pq(false);
    ota_abort();
    CHECK(mock_psram_acquired == 0, "bus left held");
}

/* Revoked keys (sig_lock, boot log BL_K_REVOKE): the Ed25519 key at the begin, the LMS key at
   the end, both as "revoked-key". */
static void test_revoked(void)
{
    int fw = find("format 2 good firmware");
    int f1 = find("format 1 still accepted");
    uint8_t ed[FW_SIGN_KEY_ID_LEN], lms[FW_SIGN_KEY_ID_LEN];
    CHECK(fw_sign_key_id_at(FW_SIGN_KEY_ED25519, 0, ed) == 0 && fw_sign_key_id_at(FW_SIGN_KEY_LMS, 0, lms) == 0,
          "key ids");
    fw_sign_revoke(FW_SIGN_KEY_LMS, lms);
    CHECK(stage(fw, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == -1, "LMS key revoked, installed");
    CHECK(strcmp(ota_sig_result(), "revoked-key") == 0, "result %s", ota_sig_result());
    CHECK(strstr(ota_error(), "revoked-key") != NULL, "error: %s", ota_error());
    CHECK(stage(f1, OTA_TARGET_FIRMWARE, 0, false) == 0, "format 1 has no LMS key: %s", ota_error());
    fw_sign_revoke(FW_SIGN_KEY_ED25519, ed);
    CHECK(stage(f1, OTA_TARGET_FIRMWARE, 0, false) == -2, "Ed25519 key revoked, began");
    CHECK(strcmp(ota_sig_result(), "revoked-key") == 0, "result %s", ota_sig_result());
    CHECK(strstr(ota_error(), "revoked-key") != NULL, "error: %s", ota_error());
    fw_sign_revoked_clear();
    CHECK(stage(fw, OTA_TARGET_FIRMWARE, FW_SIGN_PQ_TAIL_LEN, false) == 0, "after clearing: %s", ota_error());
    ota_abort();
}

int main(void)
{
    fw_sign_set_policy(FW_SIG_POLICY_REQUIRED);
    test_format2();
    test_revoked();
    if (failures) { printf("test_ota_pq: %d FAILED\n", failures); return 1; }
    printf("test_ota_pq: all passed\n");
    return 0;
}
