/*
 * fw_sign.c — signed-manifest check for OTA images (see fw_sign.h).
 */
#include "fw_sign.h"
#include "fw_sign_keys_gen.h"     /* generated from keys/release-N.pub by the Makefile */
#include "fw_sign_lms.h"
#include "monocypher-ed25519.h"

#include <stdio.h>
#include <string.h>

#define CTX_LEN    (sizeof(FW_SIGN_CONTEXT))   /* includes the NUL separator */
#define CTX_LMS_LEN (sizeof(FW_SIGN_CONTEXT_LMS))
#define SIGNED_LEN 64u

static const uint8_t k_keys[][32] = FW_SIGN_KEYS_INIT;
static const uint8_t k_lms_keys[][FW_SIGN_LMS_PUB_LEN] = FW_SIGN_LMS_KEYS_INIT;
static bool s_require_pq;
static uint8_t s_revoked[FW_SIGN_MAX_REVOKED][1 + FW_SIGN_KEY_ID_LEN];   /* kind, id */
static uint8_t s_n_revoked;

bool fw_sign_is_revoked(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN]) {
    for (unsigned i = 0; i < s_n_revoked; i++)
        if (s_revoked[i][0] == kind && memcmp(s_revoked[i] + 1, id, FW_SIGN_KEY_ID_LEN) == 0) return true;
    return false;
}

void fw_sign_revoke(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN]) {
    if (fw_sign_is_revoked(kind, id) || s_n_revoked >= FW_SIGN_MAX_REVOKED) return;
    s_revoked[s_n_revoked][0] = kind;
    memcpy(s_revoked[s_n_revoked] + 1, id, FW_SIGN_KEY_ID_LEN);
    s_n_revoked++;
}

void fw_sign_revoked_clear(void) { s_n_revoked = 0; }
size_t fw_sign_revoked_count(void) { return s_n_revoked; }
void fw_sign_revoked_at(size_t i, uint8_t *kind, uint8_t id[FW_SIGN_KEY_ID_LEN]) {
    if (i >= s_n_revoked) return;
    *kind = s_revoked[i][0];
    memcpy(id, s_revoked[i] + 1, FW_SIGN_KEY_ID_LEN);
}

_Static_assert(FW_SIGN_PQ_TAIL_LEN == FW_SIGN_LMS_KEY_ID_LEN + FW_SIGN_HSS_SIG_LEN, "format 2 tail");

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* key_id = the first 8 bytes of SHA-512(public key): Monocypher has SHA-512 for Ed25519 anyway. */
static void key_id_of(const uint8_t pub[32], uint8_t id[FW_SIGN_KEY_ID_LEN]) {
    uint8_t h[64];
    crypto_sha512(h, pub, 32);
    memcpy(id, h, FW_SIGN_KEY_ID_LEN);
}

/* head_only: sig is the first FW_SIGN_MANIFEST_LEN bytes; a format 2 head passes without its LMS
   part (fw_sign_check_head). */
static fw_sig_result_t check(const uint8_t *sig, size_t sig_len, uint8_t target, uint32_t size,
                             const uint8_t sha256[32], const uint8_t (*keys)[32], size_t nkeys,
                             const uint8_t (*lms_keys)[FW_SIGN_LMS_PUB_LEN], size_t nlms,
                             bool head_only, fw_sig_manifest_t *out) {
    if (sig == NULL || sig_len == 0) return FW_SIG_NONE;
    /* signed targets: 0 firmware, 1 gw0, 2 gw1, 3 esp, 6 bridge, 7 gw2, 9 xip, 10 xip_prog, 11 xip_seq (4 ca and 5 tls are never
       signed), and 8, a Wi-Fi bridge's identity certificate (bwp_id.h; never an update: OTA has no
       target 8, and a certificate checked as target 8 cannot pass for anything else) */
    if (sig_len < FW_SIGN_MANIFEST_LEN || memcmp(sig, "BPSG", 4) != 0 ||
        (sig[6] > 3u && sig[6] != 6u && sig[6] != 7u && sig[6] != 8u && sig[6] != 9u && sig[6] != 10u && sig[6] != 11u))
        return FW_SIG_FORMAT;
    uint16_t format = rd16(sig + 4);
    /* bridge images (6) and bridge identity certificates (8) have no format 2 */
    const bool bridge = target == 6u || target == 8u;
    if (format == 1u) {
        if (sig_len != FW_SIGN_MANIFEST_LEN || (s_require_pq && !bridge)) return FW_SIG_FORMAT;
    } else if (format == 2u) {
        if (sig_len != (head_only ? FW_SIGN_MANIFEST_LEN : FW_SIGN_MANIFEST2_LEN)) return FW_SIG_FORMAT;
    } else {
        return FW_SIG_FORMAT;
    }

    fw_sig_manifest_t m;
    m.format       = format;
    m.target       = sig[6];
    m.flags        = sig[7];
    m.size         = rd32(sig + 8);
    memcpy(m.sha256, sig + 12, 32);
    m.version      = rd32(sig + 44);
    m.release      = rd32(sig + 48);
    m.layout       = rd16(sig + 52);
    m.min_flash_kb = rd16(sig + 54);
    memcpy(m.key_id, sig + 56, FW_SIGN_KEY_ID_LEN);
    if (out) *out = m;
    if (target != 8u && fw_sign_is_revoked(FW_SIGN_KEY_ED25519, m.key_id)) return FW_SIG_REVOKED;

    const uint8_t *pub = NULL;
    for (size_t i = 0; i < nkeys && !pub; i++) {
        uint8_t id[FW_SIGN_KEY_ID_LEN];
        key_id_of(keys[i], id);
        if (memcmp(id, m.key_id, FW_SIGN_KEY_ID_LEN) == 0) pub = keys[i];
    }
    if (!pub) return FW_SIG_UNKNOWN_KEY;

    uint8_t msg[CTX_LEN + SIGNED_LEN];
    memcpy(msg, FW_SIGN_CONTEXT, CTX_LEN);
    memcpy(msg + CTX_LEN, sig, SIGNED_LEN);
    if (crypto_ed25519_check(sig + SIGNED_LEN, pub, msg, sizeof(msg)) != 0) return FW_SIG_SIGNATURE;

    if (format == 2u && !head_only) {
        /* LMS over its own context, the same 64 signed bytes and the LMS key id */
        const uint8_t *kid = sig + FW_SIGN_MANIFEST_LEN;
        if (fw_sign_is_revoked(FW_SIGN_KEY_LMS, kid)) return FW_SIG_REVOKED;
        uint8_t l1[FW_SIGN_LMS_KEY_ID_LEN];   /* the release key the root signed */
        if (fw_sign_lms_key_id(kid + FW_SIGN_LMS_KEY_ID_LEN + FW_SIGN_HSS_L1_PUB_OFF, l1) != 0 ||
            fw_sign_is_revoked(FW_SIGN_KEY_LMS_RELEASE, l1))
            return FW_SIG_REVOKED;
        uint8_t lmsg[CTX_LMS_LEN + SIGNED_LEN + FW_SIGN_LMS_KEY_ID_LEN];
        memcpy(lmsg, FW_SIGN_CONTEXT_LMS, CTX_LMS_LEN);
        memcpy(lmsg + CTX_LMS_LEN, sig, SIGNED_LEN);
        memcpy(lmsg + CTX_LMS_LEN + SIGNED_LEN, kid, FW_SIGN_LMS_KEY_ID_LEN);
        fw_lms_result_t l = fw_sign_lms_check(lms_keys, nlms, kid, lmsg, sizeof(lmsg),
                                              kid + FW_SIGN_LMS_KEY_ID_LEN, FW_SIGN_HSS_SIG_LEN);
        if (l == FW_LMS_UNKNOWN_KEY) return FW_SIG_UNKNOWN_KEY;
        if (l != FW_LMS_OK) return FW_SIG_SIGNATURE;
    }
    if (m.target != target) return FW_SIG_TARGET;
    if (m.size != size || memcmp(m.sha256, sha256, 32) != 0) return FW_SIG_IMAGE;
    return FW_SIG_OK;
}

fw_sig_result_t fw_sign_check_keys2(const uint8_t *sig, size_t sig_len, uint8_t target,
                                    uint32_t size, const uint8_t sha256[32],
                                    const uint8_t (*keys)[32], size_t nkeys,
                                    const uint8_t (*lms_keys)[56], size_t nlms,
                                    fw_sig_manifest_t *out) {
    return check(sig, sig_len, target, size, sha256, keys, nkeys, lms_keys, nlms, false, out);
}

fw_sig_result_t fw_sign_check_keys(const uint8_t *sig, size_t sig_len, uint8_t target,
                                   uint32_t size, const uint8_t sha256[32],
                                   const uint8_t (*keys)[32], size_t nkeys,
                                   fw_sig_manifest_t *out) {
    return check(sig, sig_len, target, size, sha256, keys, nkeys, k_lms_keys, FW_SIGN_LMS_KEY_COUNT,
                 false, out);
}

fw_sig_result_t fw_sign_check(const uint8_t *sig, size_t sig_len, uint8_t target, uint32_t size,
                              const uint8_t sha256[32], fw_sig_manifest_t *out) {
    return check(sig, sig_len, target, size, sha256, k_keys, FW_SIGN_KEY_COUNT, k_lms_keys,
                 FW_SIGN_LMS_KEY_COUNT, false, out);
}

fw_sig_result_t fw_sign_check_head(const uint8_t *sig, size_t sig_len, uint8_t target, uint32_t size,
                                   const uint8_t sha256[32], fw_sig_manifest_t *out) {
    return check(sig, sig_len, target, size, sha256, k_keys, FW_SIGN_KEY_COUNT, k_lms_keys,
                 FW_SIGN_LMS_KEY_COUNT, true, out);
}

void fw_sign_set_require_pq(bool on) { s_require_pq = on; }
bool fw_sign_require_pq(void) { return s_require_pq; }
size_t fw_sign_lms_key_count(void) { return FW_SIGN_LMS_KEY_COUNT; }

int fw_sign_key_id_at(uint8_t kind, size_t i, uint8_t id[FW_SIGN_KEY_ID_LEN]) {
    if (kind == FW_SIGN_KEY_ED25519 && i < FW_SIGN_KEY_COUNT) { key_id_of(k_keys[i], id); return 0; }
    if (kind == FW_SIGN_KEY_LMS && i < FW_SIGN_LMS_KEY_COUNT) return fw_sign_lms_key_id(k_lms_keys[i], id);
    return -1;
}

const uint8_t *fw_sign_key_bytes(uint8_t kind, size_t i, size_t *len) {
    if (kind == FW_SIGN_KEY_ED25519 && i < FW_SIGN_KEY_COUNT) { *len = 32u; return k_keys[i]; }
    if (kind == FW_SIGN_KEY_LMS && i < FW_SIGN_LMS_KEY_COUNT) { *len = FW_SIGN_LMS_PUB_LEN; return k_lms_keys[i]; }
    *len = 0;
    return NULL;
}

fw_revoke_check_t fw_sign_revoke_check(uint8_t kind, const uint8_t id[FW_SIGN_KEY_ID_LEN]) {
    if (fw_sign_is_revoked(kind, id)) return FW_REVOKE_ALREADY;
    if (kind == FW_SIGN_KEY_LMS_RELEASE) return FW_REVOKE_OK;
    size_t n = kind == FW_SIGN_KEY_ED25519 ? FW_SIGN_KEY_COUNT : kind == FW_SIGN_KEY_LMS ? FW_SIGN_LMS_KEY_COUNT : 0;
    bool known = false;
    size_t live = 0;   /* keys of this kind not revoked */
    for (size_t i = 0; i < n; i++) {
        uint8_t k[FW_SIGN_KEY_ID_LEN];
        if (fw_sign_key_id_at(kind, i, k) != 0) continue;
        if (memcmp(k, id, FW_SIGN_KEY_ID_LEN) == 0) known = true;
        if (!fw_sign_is_revoked(kind, k)) live++;
    }
    if (!known) return FW_REVOKE_UNKNOWN;
    return live <= 1u ? FW_REVOKE_LAST : FW_REVOKE_OK;
}

bool fw_sign_accept(fw_sig_result_t r, fw_sig_policy_t policy) {
    switch (policy) {
    case FW_SIG_POLICY_AUDIT:      return true;
    case FW_SIG_POLICY_PERMISSIVE: return r == FW_SIG_OK || r == FW_SIG_NONE;
    case FW_SIG_POLICY_REQUIRED:   return r == FW_SIG_OK;
    }
    return false;
}

const char *fw_sign_result_name(fw_sig_result_t r) {
    switch (r) {
    case FW_SIG_NONE:        return "none";
    case FW_SIG_OK:          return "ok";
    case FW_SIG_FORMAT:      return "format";
    case FW_SIG_UNKNOWN_KEY: return "unknown-key";
    case FW_SIG_SIGNATURE:   return "signature";
    case FW_SIG_TARGET:      return "target";
    case FW_SIG_IMAGE:       return "image";
    case FW_SIG_REVOKED:     return "revoked-key";
    }
    return "?";
}

/* Held here for the OTA check; pod_policy.c loads and persists them. */
static fw_sig_policy_t s_policy = FW_SIG_POLICY_REQUIRED;   /* firmware 4.0.0: always (pod_policy.c) */
static uint32_t s_floor;
uint32_t fw_sign_floor(void) { return s_floor; }
void fw_sign_set_floor(uint32_t release) { s_floor = release; }

const char *fw_sign_release_str(uint32_t r, char *buf, size_t cap) {
    snprintf(buf, cap, "%u.%u.%u", (unsigned)(r >> 16), (unsigned)((r >> 8) & 0xFFu), (unsigned)(r & 0xFFu));
    return buf;
}
fw_sig_policy_t fw_sign_policy(void) { return s_policy; }
void fw_sign_set_policy(fw_sig_policy_t p) { s_policy = p; }

const char *fw_sign_policy_name(fw_sig_policy_t p) {
    switch (p) {
    case FW_SIG_POLICY_AUDIT:      return "audit";
    case FW_SIG_POLICY_PERMISSIVE: return "permissive";
    case FW_SIG_POLICY_REQUIRED:   return "required";
    }
    return "?";
}

size_t fw_sign_key_count(void) { return FW_SIGN_KEY_COUNT; }
