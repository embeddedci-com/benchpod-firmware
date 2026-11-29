/*
 * fw_sign_lms.h: the post-quantum half of a format 2 manifest (docs/design/firmware-signing.md).
 *
 * LMS (RFC 8554, NIST SP 800-208), one parameter set: LMS_SHA256_M32_H10 with
 * LMOTS_SHA256_N32_W8, verified by mbedTLS (MBEDTLS_LMS_C). The keys are the LMS public keys built
 * into this firmware (keys/release-lms-N.pub, plus the developer key on a non-RELEASE build), in
 * fw_sign_keys_gen.h next to the Ed25519 keys.
 */
#ifndef FW_SIGN_LMS_H
#define FW_SIGN_LMS_H

#include <stddef.h>
#include <stdint.h>

#define FW_SIGN_LMS_PUB_LEN     56u     /* u32 LMS type, u32 LMOTS type, I (16), root (32) */
#define FW_SIGN_LMS_KEY_ID_LEN  8u      /* SHA-256(public key)[0..7] */
#define FW_SIGN_LMS_SIG_LEN     1452u   /* q, LMOTS signature (1,124), LMS type, 10 path nodes */

typedef enum {
    FW_LMS_OK = 0,
    FW_LMS_UNKNOWN_KEY,     /* key_id names none of `keys` */
    FW_LMS_BAD,             /* the signature does not verify */
} fw_lms_result_t;

/* Find the key `key_id` names in `keys` (n of them) and check `sig` over `msg`. */
fw_lms_result_t fw_sign_lms_check(const uint8_t (*keys)[FW_SIGN_LMS_PUB_LEN], size_t n,
                                  const uint8_t key_id[FW_SIGN_LMS_KEY_ID_LEN],
                                  const uint8_t *msg, size_t msg_len,
                                  const uint8_t *sig, size_t sig_len);

/* key_id of an LMS public key: SHA-256(pub)[0..7]. 0 = ok. */
int fw_sign_lms_key_id(const uint8_t pub[FW_SIGN_LMS_PUB_LEN], uint8_t id[FW_SIGN_LMS_KEY_ID_LEN]);

#endif /* FW_SIGN_LMS_H */
