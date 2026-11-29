/*
 * fw_sign_lms.h: the post-quantum half of a format 2 manifest (docs/design/firmware-signing.md).
 *
 * HSS (RFC 8554 section 6) with two levels, both LMS_SHA256_M32_H10 with LMOTS_SHA256_N32_W8,
 * verified by mbedTLS's LMS verifier (MBEDTLS_LMS_C) once per level. The trust anchors are the
 * HSS root public keys built into this firmware (keys/lms-release-N.pub, plus the developer key
 * on a non-RELEASE build), in fw_sign_keys_gen.h next to the Ed25519 keys: never read from the
 * W25Q. The root signs a release (level-1) key; the release key signs the manifests. A root key
 * lasts 1,024 release keys, a release key 1,024 signatures (about 140 releases).
 */
#ifndef FW_SIGN_LMS_H
#define FW_SIGN_LMS_H

#include <stddef.h>
#include <stdint.h>

#define FW_SIGN_LMS_PUB_LEN     56u     /* u32 LMS type, u32 LMOTS type, I (16), root (32) */
#define FW_SIGN_LMS_KEY_ID_LEN  8u      /* SHA-256(public key)[0..7] */
#define FW_SIGN_LMS_SIG_LEN     1452u   /* q, LMOTS signature (1,124), LMS type, 10 path nodes */
/* The HSS signature, L = 2: Nspk (u32 big-endian, 1), the root's LMS signature over the release
   key, the release (level-1) public key, the release key's LMS signature over the message. */
#define FW_SIGN_HSS_L1_PUB_OFF  (4u + FW_SIGN_LMS_SIG_LEN)                              /* 1,456 */
#define FW_SIGN_HSS_L1_SIG_OFF  (FW_SIGN_HSS_L1_PUB_OFF + FW_SIGN_LMS_PUB_LEN)          /* 1,512 */
#define FW_SIGN_HSS_SIG_LEN     (FW_SIGN_HSS_L1_SIG_OFF + FW_SIGN_LMS_SIG_LEN)          /* 2,964 */

typedef enum {
    FW_LMS_OK = 0,
    FW_LMS_UNKNOWN_KEY,     /* key_id names none of `keys` */
    FW_LMS_BAD,             /* the signature does not verify (at either level) */
} fw_lms_result_t;

/* Find the root key `key_id` names in `keys` (n of them) and check the HSS signature `sig`
   (FW_SIGN_HSS_SIG_LEN bytes) over `msg`: the release key under the root, then `msg` under the
   release key. */
fw_lms_result_t fw_sign_lms_check(const uint8_t (*keys)[FW_SIGN_LMS_PUB_LEN], size_t n,
                                  const uint8_t key_id[FW_SIGN_LMS_KEY_ID_LEN],
                                  const uint8_t *msg, size_t msg_len,
                                  const uint8_t *sig, size_t sig_len);

/* key_id of an LMS public key: SHA-256(pub)[0..7]. 0 = ok. */
int fw_sign_lms_key_id(const uint8_t pub[FW_SIGN_LMS_PUB_LEN], uint8_t id[FW_SIGN_LMS_KEY_ID_LEN]);

#endif /* FW_SIGN_LMS_H */
