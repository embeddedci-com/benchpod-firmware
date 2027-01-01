// Format 2 manifests (Ed25519 + HSS/LMS) in fwsig.c and lms.c, on the pod's own vectors: signed by
// tools/fwlms.py, also checked by mbedTLS in stm32h563/test/test_fw_sign2.c.
#include <stdio.h>
#include <string.h>

#include "fwsig.h"
#include "fwsign2_vectors.h"
#include "hmac_sha256.h"

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL test_fwsig2.c:%d: %s\n", __LINE__, #c); failures++; } } while (0)

static fwsig_result_t verdict(const uint8_t *sig, size_t len, size_t nroots, bool pq, uint8_t target,
                              const uint8_t *img, size_t img_len)
{
    // As ota.c: the head is always 128 bytes, the rest counts only when it is all there.
    const uint8_t *tail = len == FWSIG_LEN + FWSIG_TAIL_LEN ? sig + FWSIG_LEN : NULL;
    fwsig_t m;
    fwsig_result_t r = fwsig_check_update(sig, len < FWSIG_LEN ? len : FWSIG_LEN, tail, &vec_pub, 1,
                                          &vec_lms_pub, nroots, pq, target, (uint32_t)img_len, &m);
    if (r == FWSIG_OK) {
        uint8_t h[32];
        sha256_ctx_t c;
        sha256_init(&c);
        sha256_update(&c, img, img_len);
        sha256_final(&c, h);
        if (memcmp(h, m.sha256, 32) != 0) {
            r = FWSIG_IMAGE;
        }
    }
    return r;
}

int test_fwsig2(void)
{
    unsigned good = 0;
    for (size_t i = 0; i < sizeof(vec_cases) / sizeof(vec_cases[0]); i++) {
        const __typeof__(vec_cases[0]) *c = &vec_cases[i];
        const __typeof__(vec_images[0]) *img = &vec_images[c->image];
        const char *got = fwsig_result_str(verdict(c->sig, c->sig_len, 1, false, c->target, img->data, img->len));
        if (strcmp(got, c->want) != 0) {
            printf("fwsig2 case \"%s\": got %s, want %s\n", c->name, got, c->want);
            failures++;
        }
        // A release build gives the same verdicts, but takes no format 1.
        const bool format2 = fwsig_is_format2(c->sig, FWSIG_LEN);
        got = fwsig_result_str(verdict(c->sig, c->sig_len, 1, true, c->target, img->data, img->len));
        CHECK(strcmp(got, format2 ? c->want : "format") == 0);
        if (strcmp(c->want, "ok") != 0 || !format2) {
            continue;
        }
        good++;
        // No trusted root; and every part of the post-quantum half counts.
        CHECK(verdict(c->sig, c->sig_len, 0, true, c->target, img->data, img->len) == FWSIG_UNKNOWN_KEY);
        uint8_t bad[FWSIG_LEN + FWSIG_TAIL_LEN];
        for (size_t at = FWSIG_LEN + 8; at < sizeof(bad); at += 41) {
            memcpy(bad, c->sig, sizeof(bad));
            bad[at] ^= 0x10;
            CHECK(verdict(bad, sizeof(bad), 1, true, c->target, img->data, img->len) == FWSIG_SIGNATURE);
        }
        // A format 2 head relabeled as format 1 fails its Ed25519 signature, wherever format 1 is allowed.
        memcpy(bad, c->sig, sizeof(bad));
        bad[4] = 1;
        CHECK(verdict(bad, FWSIG_LEN, 1, false, c->target, img->data, img->len) == FWSIG_SIGNATURE);
        CHECK(verdict(bad, FWSIG_LEN, 1, true, c->target, img->data, img->len) == FWSIG_FORMAT);
    }
    CHECK(good >= 2);
    return failures;
}
