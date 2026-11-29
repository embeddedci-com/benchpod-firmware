/*
 * fw_sign_lms.c: LMS check for format 2 manifests (see fw_sign_lms.h).
 *
 * mbedTLS hashes through PSA: the app has the PSA core, the loader and the host tests link
 * psa_hash_lite.c, which runs the same calls on mbedtls_sha256.
 */
#include "fw_sign_lms.h"
#include "mbedtls/lms.h"
#include "mbedtls/sha256.h"

#include <string.h>

int fw_sign_lms_key_id(const uint8_t pub[FW_SIGN_LMS_PUB_LEN], uint8_t id[FW_SIGN_LMS_KEY_ID_LEN])
{
    uint8_t h[32];
    if (mbedtls_sha256(pub, FW_SIGN_LMS_PUB_LEN, h, 0) != 0) return -1;
    memcpy(id, h, FW_SIGN_LMS_KEY_ID_LEN);
    return 0;
}

fw_lms_result_t fw_sign_lms_check(const uint8_t (*keys)[FW_SIGN_LMS_PUB_LEN], size_t n,
                                  const uint8_t key_id[FW_SIGN_LMS_KEY_ID_LEN],
                                  const uint8_t *msg, size_t msg_len,
                                  const uint8_t *sig, size_t sig_len)
{
    const uint8_t *pub = NULL;
    for (size_t i = 0; i < n && !pub; i++) {
        uint8_t h[FW_SIGN_LMS_KEY_ID_LEN];
        if (fw_sign_lms_key_id(keys[i], h) != 0) return FW_LMS_BAD;
        if (memcmp(h, key_id, FW_SIGN_LMS_KEY_ID_LEN) == 0) pub = keys[i];
    }
    if (!pub) return FW_LMS_UNKNOWN_KEY;
    /* HSS with L = 2: exactly one signed public key */
    if (sig_len != FW_SIGN_HSS_SIG_LEN || sig[0] != 0u || sig[1] != 0u || sig[2] != 0u || sig[3] != 1u)
        return FW_LMS_BAD;
    const uint8_t *l1_pub = sig + FW_SIGN_HSS_L1_PUB_OFF;

    mbedtls_lms_public_t p;
    mbedtls_lms_public_init(&p);
    /* the release key under the root (the message is its 56-byte public key, RFC 8554 6.3) */
    int rc = mbedtls_lms_import_public_key(&p, pub, FW_SIGN_LMS_PUB_LEN);
    if (rc == 0) rc = mbedtls_lms_verify(&p, l1_pub, FW_SIGN_LMS_PUB_LEN, sig + 4, FW_SIGN_LMS_SIG_LEN);
    mbedtls_lms_public_free(&p);
    if (rc != 0) return FW_LMS_BAD;
    /* the message under the release key */
    mbedtls_lms_public_init(&p);
    rc = mbedtls_lms_import_public_key(&p, l1_pub, FW_SIGN_LMS_PUB_LEN);
    if (rc == 0) rc = mbedtls_lms_verify(&p, msg, msg_len, sig + FW_SIGN_HSS_L1_SIG_OFF, FW_SIGN_LMS_SIG_LEN);
    mbedtls_lms_public_free(&p);
    return rc == 0 ? FW_LMS_OK : FW_LMS_BAD;
}
