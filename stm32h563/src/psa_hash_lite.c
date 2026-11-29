/*
 * psa_hash_lite.c: the four PSA hash calls mbedTLS's LMS verifier makes (lms.c, lmots.c), run on
 * mbedtls_sha256, for builds without the PSA core: the loader (loader/mbedtls_loader_config.h)
 * and the host tests. The app links the real PSA core instead and must not link this file.
 *
 * SHA-256 only; anything else answers PSA_ERROR_NOT_SUPPORTED.
 */
#include "psa/crypto.h"
#include "mbedtls/sha256.h"

#include <string.h>

/* The SHA-256 context lives in the operation's driver context (a union big enough for it). */
_Static_assert(sizeof(((psa_hash_operation_t *)0)->MBEDTLS_PRIVATE(ctx)) >= sizeof(mbedtls_sha256_context),
               "psa_hash_operation_t cannot hold a SHA-256 context");

#define LITE_ID 0x5A5Au

static mbedtls_sha256_context *ctx_of(psa_hash_operation_t *op)
{
    return (mbedtls_sha256_context *)(void *)&op->MBEDTLS_PRIVATE(ctx);
}

psa_status_t psa_hash_setup(psa_hash_operation_t *op, psa_algorithm_t alg)
{
    if (op->MBEDTLS_PRIVATE(id) != 0u) return PSA_ERROR_BAD_STATE;
    if (alg != PSA_ALG_SHA_256) return PSA_ERROR_NOT_SUPPORTED;
    mbedtls_sha256_init(ctx_of(op));
    if (mbedtls_sha256_starts(ctx_of(op), 0) != 0) return PSA_ERROR_CORRUPTION_DETECTED;
    op->MBEDTLS_PRIVATE(id) = LITE_ID;
    return PSA_SUCCESS;
}

psa_status_t psa_hash_update(psa_hash_operation_t *op, const uint8_t *in, size_t len)
{
    if (op->MBEDTLS_PRIVATE(id) != LITE_ID) return PSA_ERROR_BAD_STATE;
    if (mbedtls_sha256_update(ctx_of(op), in, len) != 0) return PSA_ERROR_CORRUPTION_DETECTED;
    return PSA_SUCCESS;
}

psa_status_t psa_hash_abort(psa_hash_operation_t *op)
{
    if (op->MBEDTLS_PRIVATE(id) == LITE_ID) mbedtls_sha256_free(ctx_of(op));
    memset(op, 0, sizeof(*op));
    return PSA_SUCCESS;
}

psa_status_t psa_hash_finish(psa_hash_operation_t *op, uint8_t *hash, size_t size, size_t *len)
{
    if (op->MBEDTLS_PRIVATE(id) != LITE_ID) return PSA_ERROR_BAD_STATE;
    if (size < 32u) { (void)psa_hash_abort(op); return PSA_ERROR_BUFFER_TOO_SMALL; }
    int rc = mbedtls_sha256_finish(ctx_of(op), hash);
    (void)psa_hash_abort(op);
    if (rc != 0) return PSA_ERROR_CORRUPTION_DETECTED;
    *len = 32u;
    return PSA_SUCCESS;
}

/* psa_util.c's RNG adapter refers to this; signature checks never draw random numbers. */
psa_status_t psa_generate_random(uint8_t *out, size_t len)
{
    (void)out;
    (void)len;
    return PSA_ERROR_NOT_SUPPORTED;
}
