// LMS and two-level HSS verification (RFC 8554, NIST SP 800-208), for the post-quantum half of a
// format 2 manifest (fwsig.h). Verify only, and only the parameters the pod's releases use:
// LMS_SHA256_M32_H10 with LMOTS_SHA256_N32_W8. The pod checks the same signatures with mbedTLS;
// ESP-IDF's mbedTLS has no option for LMS, so this one runs on hmac_sha256.c. Both are held to the
// same test vectors (stm32h563/test/vectors/fwsign2_vectors.h).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LMS_PUB_LEN     56    // u32 LMS type, u32 LMOTS type, I (16), root (32)
#define LMS_SIG_LEN     1452  // q, LMOTS signature (1,124), LMS type, 10 path nodes
#define HSS_L1_PUB_OFF  (4 + LMS_SIG_LEN)
#define HSS_L1_SIG_OFF  (HSS_L1_PUB_OFF + LMS_PUB_LEN)
#define HSS_SIG_LEN     (HSS_L1_SIG_OFF + LMS_SIG_LEN)  // Nspk = 1, root signature, release key, its signature

bool lms_verify(const uint8_t pub[LMS_PUB_LEN], const uint8_t *msg, size_t msg_len,
                const uint8_t sig[LMS_SIG_LEN]);
// The release key under the root `pub`, then msg under the release key.
bool hss_verify(const uint8_t pub[LMS_PUB_LEN], const uint8_t *msg, size_t msg_len,
                const uint8_t sig[HSS_SIG_LEN]);

#ifdef __cplusplus
}
#endif
