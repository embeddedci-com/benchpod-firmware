#ifndef FW_SIGN_H
#define FW_SIGN_H

/*
 * fw_sign — check the detached signed manifest that comes with a firmware or blob image
 * (docs/design/firmware-signing.md; tools/fwsign.py makes them).
 *
 * The manifest (128 bytes) names the target, size and SHA-256 of the image and carries an
 * Ed25519 signature by one of the release keys built into this firmware (keys/release-N.pub, plus the
 * developer key on a non-RELEASE build). ota_begin checks it against the size, SHA-256 and target
 * the client announces, before anything is staged; the existing SHA-256 check at ota_end then
 * ties the received bytes to the signed hash.
 *
 * Format 2 (3,100 bytes): the same 128 bytes with format = 2, then the 8-byte id of an HSS root
 * key and a two-level HSS signature (fw_sign_lms.h: root -> release key -> message) over
 * FW_SIGN_CONTEXT_LMS || bytes 0..63 || root key id. Hybrid: a
 * format 2 manifest passes only when both signatures verify. Format 1 stays accepted until
 * fw_sign_set_require_pq(true).
 *
 * Policy: REQUIRED refuses anything without a good signature; PERMISSIVE refuses a bad
 * signature; AUDIT accepts every image and records the result (ota status, ota.status,
 * upload-status). Firmware 4.0.0 always runs REQUIRED (pod_policy.h): the other two remain for
 * the host tests and for reading records older firmware wrote.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FW_SIGN_MANIFEST_LEN 128u        /* format 1, and the head of format 2 */
#define FW_SIGN_PQ_TAIL_LEN  2972u       /* format 2 after the head: root key id (8) + HSS signature
                                           (2,964, fw_sign_lms.h) */
#define FW_SIGN_MANIFEST2_LEN (FW_SIGN_MANIFEST_LEN + FW_SIGN_PQ_TAIL_LEN)   /* 3,100 */
#define FW_SIGN_KEY_ID_LEN   8u
#define FW_SIGN_CONTEXT      "benchpod-fw-sign:v1"
#define FW_SIGN_CONTEXT_LMS  "benchpod-fw-sign:v2-lms"
/* Manifest flags (byte 7, covered by the signature). */
#define FW_SIG_FLAG_FLOOR    0x01u   /* firmware: installing it raises the pod's rollback floor to its
                                        release (fw_sign_floor; firmware 3.10.7+) */

typedef enum {
    FW_SIG_NONE = 0,       /* no manifest came with the image */
    FW_SIG_OK,
    FW_SIG_FORMAT,         /* wrong length, magic or format */
    FW_SIG_UNKNOWN_KEY,    /* key_id is not one of this build's keys */
    FW_SIG_SIGNATURE,      /* the Ed25519 signature does not verify */
    FW_SIG_TARGET,         /* signed for another target (a gateware blob sent as firmware...) */
    FW_SIG_IMAGE,          /* size or SHA-256 differ from the announced image */
    FW_SIG_REVOKED,        /* signed (Ed25519 or LMS) by a key this pod revoked (fw_sign_revoke) */
} fw_sig_result_t;

typedef enum {
    FW_SIG_POLICY_AUDIT = 0,   /* accept everything, report the result */
    FW_SIG_POLICY_PERMISSIVE,  /* accept unsigned, refuse a bad signature */
    FW_SIG_POLICY_REQUIRED,    /* accept only a good signature */
} fw_sig_policy_t;

typedef struct {
    uint16_t format;          /* 1, or 2 (Ed25519 + LMS) */
    uint8_t  target;          /* ota_target_t numbering: 0 firmware, 1 gw0, 2 gw1, 3 esp, 6 bridge, 7 gw2 */
    uint8_t  flags;
    uint32_t size;
    uint8_t  sha256[32];
    uint32_t version;         /* asset version */
    uint32_t release;         /* packed firmware version of the release */
    uint16_t layout;
    uint16_t min_flash_kb;
    uint8_t  key_id[FW_SIGN_KEY_ID_LEN];
} fw_sig_manifest_t;

/* Check `sig` (NULL or len 0 = none came) against the image the client announced: a whole
   manifest, format 1 (128 bytes) or format 2 (FW_SIGN_MANIFEST2_LEN, both signatures).
   `out` (may be NULL) gets the parsed fields when the format is valid. */
fw_sig_result_t fw_sign_check(const uint8_t *sig, size_t sig_len, uint8_t target, uint32_t size,
                              const uint8_t sha256[32], fw_sig_manifest_t *out);
/* The first FW_SIGN_MANIFEST_LEN bytes only (an OTA begin: the LMS part follows the image). A
   format 2 head passes on its Ed25519 signature with out->format 2: the whole manifest must then
   pass fw_sign_check before the image is used. */
fw_sig_result_t fw_sign_check_head(const uint8_t *sig, size_t sig_len, uint8_t target, uint32_t size,
                                   const uint8_t sha256[32], fw_sig_manifest_t *out);
/* The same against explicit key tables (host tests). */
fw_sig_result_t fw_sign_check_keys(const uint8_t *sig, size_t sig_len, uint8_t target,
                                   uint32_t size, const uint8_t sha256[32],
                                   const uint8_t (*keys)[32], size_t nkeys,
                                   fw_sig_manifest_t *out);
fw_sig_result_t fw_sign_check_keys2(const uint8_t *sig, size_t sig_len, uint8_t target,
                                    uint32_t size, const uint8_t sha256[32],
                                    const uint8_t (*keys)[32], size_t nkeys,
                                    const uint8_t (*lms_keys)[56], size_t nlms,
                                    fw_sig_manifest_t *out);

/* Refuse format 1 (Ed25519 only) from now on: off by default. The boot log's latch turns it on
   (boot_log.h BL_POLICY_PQ, read by the loader and the app at boot; sig_lock sets it). It covers
   the pod's own images; the Wi-Fi bridge's (target 6) and its identity certificates (target 8)
   have no format 2 and stay format 1. */
void fw_sign_set_require_pq(bool on);
bool fw_sign_require_pq(void);

/* Key revocation (boot_log.h BL_K_REVOKE, loaded at boot): a manifest signed by a revoked key is
   FW_SIG_REVOKED, whatever its target but the bridge identity certificates (target 8, made once
   in the factory). Kinds: FW_SIGN_KEY_ED25519, FW_SIGN_KEY_LMS (the same numbers as BL_KEY_*). */
#define FW_SIGN_KEY_ED25519  0u
#define FW_SIGN_KEY_LMS      1u    /* an HSS root key (built in) */
#define FW_SIGN_KEY_LMS_RELEASE 2u /* an HSS release (level-1) key: SHA-256(its public key)[0..7] */
#define FW_SIGN_MAX_REVOKED  8u
void fw_sign_revoke(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN]);
void fw_sign_revoked_clear(void);   /* host tests */
bool fw_sign_is_revoked(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN]);
/* May `id` of `kind` be revoked? FW_REVOKE_OK, or why not: not one of this build's keys, or the
   last one of its kind that is not revoked yet (nothing could be installed any more). A release
   (level-1) key is not built in: any id may be revoked, and the root signs another one. */
typedef enum {
    FW_REVOKE_OK = 0,
    FW_REVOKE_ALREADY,     /* revoked already: nothing to do */
    FW_REVOKE_UNKNOWN,     /* not a key of this build */
    FW_REVOKE_LAST,        /* the last key of its kind */
} fw_revoke_check_t;
fw_revoke_check_t fw_sign_revoke_check(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN]);
/* Revoked key `i` (i < fw_sign_revoked_count()), for listings. */
size_t fw_sign_revoked_count(void);
void fw_sign_revoked_at(size_t i, uint8_t *kind, uint8_t id[FW_SIGN_KEY_ID_LEN]);
/* The id of key `i` of `kind` built into this firmware (i < fw_sign_key_count() or
   fw_sign_lms_key_count()). 0 = ok. */
int fw_sign_key_id_at(uint8_t kind, size_t i, uint8_t id[FW_SIGN_KEY_ID_LEN]);
/* The public key itself (32 bytes Ed25519, 56 an HSS root), NULL past the end: loader_update looks
   for these bytes in a loader image. */
const uint8_t *fw_sign_key_bytes(uint8_t kind, size_t i, size_t *len);

/* Does `policy` let an image with this result in? */
bool fw_sign_accept(fw_sig_result_t r, fw_sig_policy_t policy);

/* "none", "ok", "format", "unknown-key", "signature", "target", "image", "revoked-key" (the
   Python and Go checks use the same words; only the pod knows what it revoked). */
const char *fw_sign_result_name(fw_sig_result_t r);

fw_sig_policy_t fw_sign_policy(void);
/* Set by pod_policy at boot (always REQUIRED); nothing else should call it but the host tests. */
void fw_sign_set_policy(fw_sig_policy_t p);
const char *fw_sign_policy_name(fw_sig_policy_t p);

/* Rollback floor (packed release, major<<16|minor<<8|patch; 0 = none): a signed firmware image
   whose manifest release is below it is refused (firmware 3.10.7+, pod_policy.h). */
uint32_t fw_sign_floor(void);
void fw_sign_set_floor(uint32_t release);
/* "3.10.7" for a packed release (buf at least 16 bytes). */
const char *fw_sign_release_str(uint32_t release, char *buf, size_t cap);

/* Number of keys this build trusts (release keys, plus the dev key on a non-RELEASE build). */
size_t fw_sign_key_count(void);
/* Number of LMS keys (format 2) this build trusts. */
size_t fw_sign_lms_key_count(void);

#endif /* FW_SIGN_H */
