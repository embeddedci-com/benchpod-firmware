/*
 * test_fw_sign2.c: format 2 manifests (Ed25519 + LMS) in src/fw_sign.c and src/fw_sign_lms.c.
 *
 * The cases come from tools/fwsign.py vectors --format 2 (vectors/fwsign2_vectors.h, the same
 * bytes as vectors/fwsign2_vectors.json): signed by the Python LMS code (tools/fwlms.py) and
 * checked here by mbedTLS's LMS verifier, two separate implementations of RFC 8554. The PSA hash
 * calls run on src/psa_hash_lite.c, as in the loader.
 */
#include "fw_sign.h"
#include "fw_sign_lms.h"

#include <stdio.h>
#include <string.h>

#include "vectors/fwsign2_vectors.h"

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

static void test_vectors(void)
{
    for (size_t i = 0; i < NCASES; i++) {
        const typeof(vec_cases[0]) *c = &vec_cases[i];
        const typeof(vec_images[0]) *img = &vec_images[c->image];
        fw_sig_manifest_t m;
        fw_sig_result_t r = fw_sign_check(c->sig, c->sig_len, c->target, (uint32_t)img->len,
                                          img->sha256, &m);
        CHECK(strcmp(fw_sign_result_name(r), c->want) == 0, "%s: got %s, want %s", c->name,
              fw_sign_result_name(r), c->want);
        fw_sig_result_t r2 = fw_sign_check_keys2(c->sig, c->sig_len, c->target, (uint32_t)img->len,
                                                 img->sha256, &vec_pub, 1, &vec_lms_pub, 1, NULL);
        CHECK(r2 == r, "%s: explicit key tables disagree", c->name);
    }
}

/* What an OTA begin sees: the 128-byte head. A format 2 head passes on Ed25519 alone (the LMS
   part follows the image), a broken Ed25519 signature does not; the whole manifest decides. */
static void test_head(void)
{
    int g = find("format 2 good firmware");
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[g].image];
    fw_sig_manifest_t m;
    CHECK(fw_sign_check_head(vec_cases[g].sig, FW_SIGN_MANIFEST_LEN, 0, (uint32_t)img->len,
                             img->sha256, &m) == FW_SIG_OK, "good head");
    CHECK(m.format == 2, "format %u", m.format);
    /* a head is not a whole manifest */
    CHECK(fw_sign_check(vec_cases[g].sig, FW_SIGN_MANIFEST_LEN, 0, (uint32_t)img->len, img->sha256,
                        NULL) == FW_SIG_FORMAT, "head as whole");
    int e = find("format 2 Ed25519 byte flipped");
    CHECK(fw_sign_check_head(vec_cases[e].sig, FW_SIGN_MANIFEST_LEN, 0, (uint32_t)img->len,
                             img->sha256, NULL) == FW_SIG_SIGNATURE, "bad head");
    /* the head check never reads past 128 bytes, and a bad LMS part only fails the whole check */
    int l = find("format 2 LMS signature byte flipped");
    CHECK(fw_sign_check_head(vec_cases[l].sig, FW_SIGN_MANIFEST_LEN, 0, (uint32_t)img->len,
                             img->sha256, NULL) == FW_SIG_OK, "head of a bad LMS manifest");
    /* a whole format 2 manifest is not a head */
    CHECK(fw_sign_check_head(vec_cases[g].sig, FW_SIGN_MANIFEST2_LEN, 0, (uint32_t)img->len,
                             img->sha256, NULL) == FW_SIG_FORMAT, "whole as head");
}

/* Every single flipped bit of the LMS part breaks it (spot check across the tail). */
static void test_lms_bits(void)
{
    int g = find("format 2 good firmware");
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[g].image];
    uint8_t buf[FW_SIGN_MANIFEST2_LEN];
    int bad = 0, n = 0;
    for (size_t off = FW_SIGN_MANIFEST_LEN; off < FW_SIGN_MANIFEST2_LEN; off += 37) {
        memcpy(buf, vec_cases[g].sig, sizeof(buf));
        buf[off] ^= (uint8_t)(1u << (off % 8u));
        fw_sig_result_t r = fw_sign_check(buf, sizeof(buf), 0, (uint32_t)img->len, img->sha256, NULL);
        n++;
        if (r == FW_SIG_OK) { bad++; printf("  accepted with byte %zu changed\n", off); }
    }
    CHECK(bad == 0, "%d of %d changed LMS parts accepted", bad, n);
}

/* The policy that will require format 2 later: format 1 then reads as malformed. */
static void test_require_pq(void)
{
    int f1 = find("format 1 still accepted");
    int f2 = find("format 2 good firmware");
    const typeof(vec_images[0]) *img = &vec_images[vec_cases[f1].image];
    CHECK(!fw_sign_require_pq(), "off by default");
    fw_sign_set_require_pq(true);
    CHECK(fw_sign_check(vec_cases[f1].sig, vec_cases[f1].sig_len, 0, (uint32_t)img->len, img->sha256,
                        NULL) == FW_SIG_FORMAT, "format 1 refused");
    CHECK(fw_sign_check_head(vec_cases[f1].sig, vec_cases[f1].sig_len, 0, (uint32_t)img->len,
                             img->sha256, NULL) == FW_SIG_FORMAT, "format 1 head refused");
    CHECK(fw_sign_check(vec_cases[f2].sig, vec_cases[f2].sig_len, 0, (uint32_t)img->len, img->sha256,
                        NULL) == FW_SIG_OK, "format 2 still fine");
    fw_sign_set_require_pq(false);
}

/* The HSS module on its own: key lookup, length, both levels. */
static void test_lms_module(void)
{
    int g = find("format 2 good firmware");
    const uint8_t *sig = vec_cases[g].sig;
    uint8_t msg[sizeof(FW_SIGN_CONTEXT_LMS) + 64 + 8];
    memcpy(msg, FW_SIGN_CONTEXT_LMS, sizeof(FW_SIGN_CONTEXT_LMS));
    memcpy(msg + sizeof(FW_SIGN_CONTEXT_LMS), sig, 64);
    memcpy(msg + sizeof(FW_SIGN_CONTEXT_LMS) + 64, sig + 128, 8);
    const size_t L = FW_SIGN_HSS_SIG_LEN;
    CHECK(L == 2964u, "HSS signature %zu bytes", L);
    CHECK(fw_sign_lms_check(&vec_lms_pub, 1, sig + 128, msg, sizeof(msg), sig + 136, L) == FW_LMS_OK,
          "module ok");
    CHECK(fw_sign_lms_check(&vec_lms_pub, 1, sig + 128, msg, sizeof(msg), sig + 136, L - 1) == FW_LMS_BAD,
          "short");
    CHECK(fw_sign_lms_check(&vec_lms_pub, 0, sig + 128, msg, sizeof(msg), sig + 136, L) ==
          FW_LMS_UNKNOWN_KEY, "no keys");
    /* the release key's own LMS signature is not an HSS signature under the root */
    CHECK(fw_sign_lms_check(&vec_lms_pub, 1, sig + 128, msg, sizeof(msg), sig + 136 + FW_SIGN_HSS_L1_SIG_OFF,
                            FW_SIGN_LMS_SIG_LEN) == FW_LMS_BAD, "one level only");
    msg[0] ^= 1;
    CHECK(fw_sign_lms_check(&vec_lms_pub, 1, sig + 128, msg, sizeof(msg), sig + 136, L) == FW_LMS_BAD,
          "other message");
    CHECK(fw_sign_lms_key_count() == 1, "test key table");
}

int main(void)
{
    test_vectors();
    test_head();
    test_lms_bits();
    test_require_pq();
    test_lms_module();
    if (failures) { printf("test_fw_sign2: %d FAILED\n", failures); return 1; }
    printf("test_fw_sign2: %zu vectors, all passed\n", NCASES);
    return 0;
}
