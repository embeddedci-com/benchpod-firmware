/*
 * mlkem768.c: ML-KEM-768 for the TLS 1.3 group X25519MLKEM768 (docs/design/post-quantum.md).
 *
 * The three functions our Mbed TLS asks for (mbedtls/ssl.h, MBEDTLS_SSL_TLS1_3_X25519MLKEM768), on
 * mlkem-native. The library is built into this file, so nothing else can call it.
 */
#define MLK_CONFIG_FILE "mlkem_config.h"
#include "mlkem_native.c"
#include "mlkem_native.h"          /* its error codes: the .c cleans up after itself */

#include "mbedtls/platform.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/ssl.h"
#include "psa/crypto.h"

#include <stdint.h>

/* mlkem-native wants its buffers aligned to `align`, 32 bytes (common.h, MLK_ALLOC: the compiler may rely on
   it), and the FreeRTOS heap aligns to 8. So each buffer starts at the next such address, with the address to free
   right before it. The host tests run this same code on a heap that is only 8-byte aligned. */
void *mlkem768_alloc(size_t len, size_t align)
{
    const size_t extra = sizeof(void *) + align - 1u;
    if (len > SIZE_MAX - extra) return NULL;
    unsigned char *raw = mbedtls_calloc(1, len + extra);
    if (!raw) return NULL;
    void *p = (void *)(((uintptr_t)raw + extra) & ~(uintptr_t)(align - 1u));
    ((void **)p)[-1] = raw;
    return p;
}

void mlkem768_free(void *p)
{
    if (p) mbedtls_free(((void **)p)[-1]);
}

static int to_mbedtls(int rc)
{
    switch (rc) {
    case 0:                       return 0;
    case MLK_ERR_OUT_OF_MEMORY:   return MBEDTLS_ERR_SSL_ALLOC_FAILED;
    case MLK_ERR_INVALID_PK:      return MBEDTLS_ERR_SSL_ILLEGAL_PARAMETER;
    default:                      return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    }
}

int mbedtls_ssl_mlkem768_keypair(unsigned char *ek, unsigned char *dk)
{
    unsigned char coins[64];
    if (psa_generate_random(coins, sizeof coins) != PSA_SUCCESS) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    int rc = bp_mlkem768_keypair_derand(ek, dk, coins);
    mbedtls_platform_zeroize(coins, sizeof coins);
    return to_mbedtls(rc);
}

int mbedtls_ssl_mlkem768_encaps(unsigned char *ct, unsigned char *secret, const unsigned char *ek)
{
    unsigned char coins[32];
    if (psa_generate_random(coins, sizeof coins) != PSA_SUCCESS) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    int rc = bp_mlkem768_enc_derand(ct, secret, ek, coins);    /* checks ek first (FIPS 203, 7.2) */
    mbedtls_platform_zeroize(coins, sizeof coins);
    return to_mbedtls(rc);
}

int mbedtls_ssl_mlkem768_decaps(unsigned char *secret, const unsigned char *ct, const unsigned char *dk)
{
    return to_mbedtls(bp_mlkem768_dec(secret, ct, dk));
}
