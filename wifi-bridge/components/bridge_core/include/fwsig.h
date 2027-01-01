// The pod's signed firmware manifest (benchpod-firmware tools/fwsign.py,
// docs/design/firmware-signing.md), checked by the bridge before it installs an update.
//
// 128 bytes: "BPSG", format 1, target, flags, size, SHA-256, version, release, layout,
// min_flash_kb, key_id (8 bytes of SHA-512(public key)), then an Ed25519 signature over
// "benchpod-fw-sign:v1\0" || bytes 0..63. Integers little-endian. The keys are the pod's release
// keys (plus the developer key in development builds); see main/fw_keys_gen.h.
//
// Format 2 (<asset>.sig2, 3,100 bytes) is the same 128 bytes with format 2, then the post-quantum
// part: 8 bytes of SHA-256(HSS root key) and an HSS signature over "benchpod-fw-sign:v2-lms\0" ||
// bytes 0..63 || those 8 bytes. Both signatures must verify. Release builds install nothing else;
// identity certificates stay format 1.
#pragma once

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "lms.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FWSIG_LEN            128  // format 1, and the head of format 2
#define FWSIG_TAIL_LEN       (8 + HSS_SIG_LEN)  // the post-quantum part of format 2
#define FWSIG_TARGET_BRIDGE  6   // ota_target_t numbering in the pod firmware
#define FWSIG_TARGET_BRIDGE_ID 8 // an identity certificate (bwp_id.h), never an update

typedef enum {
    FWSIG_OK = 0,
    FWSIG_FORMAT,       // wrong length, magic or format
    FWSIG_UNKNOWN_KEY,  // key_id is not one we trust
    FWSIG_SIGNATURE,    // the Ed25519 signature does not verify
    FWSIG_TARGET,       // signed for another target
    FWSIG_IMAGE,        // size (or, checked by the caller, SHA-256) differs
} fwsig_result_t;

typedef struct {
    uint8_t target;
    uint32_t size;
    uint8_t sha256[32];
    uint32_t version;   // asset version: major << 16 | minor << 8 | patch
    uint32_t release;
    uint8_t key_id[8];
} fwsig_t;

// Checks format, key, signature, target and size. The SHA-256 of the received image is the
// caller's to compare with out->sha256 once it has all of it.
fwsig_result_t fwsig_check(const uint8_t *sig, size_t len, const uint8_t (*keys)[32], size_t nkeys,
                           uint8_t target, uint32_t size, fwsig_t *out);
// Format 2 when the 128-byte head says so (nothing is checked here).
bool fwsig_is_format2(const uint8_t *head, size_t len);
// An update's manifest: format 1 as fwsig_check, unless require_pq; format 2 with its
// FWSIG_TAIL_LEN bytes of post-quantum part (NULL: missing) under one of the HSS roots.
fwsig_result_t fwsig_check_update(const uint8_t *head, size_t len, const uint8_t *tail,
                                  const uint8_t (*keys)[32], size_t nkeys,
                                  const uint8_t (*roots)[LMS_PUB_LEN], size_t nroots, bool require_pq,
                                  uint8_t target, uint32_t size, fwsig_t *out);
const char *fwsig_result_str(fwsig_result_t r);
// An identity certificate (bwp_id.h) for this identity key: format, trusted key, signature,
// target "bridge-id", size 32 and the key's SHA-256. FWSIG_OK or why not.
fwsig_result_t fwsig_check_bridge_id(const uint8_t cert[FWSIG_LEN], const uint8_t id_pub[32],
                                     const uint8_t (*keys)[32], size_t nkeys);  // the same words as the pod: "ok", "format", ...

#ifdef __cplusplus
}
#endif
