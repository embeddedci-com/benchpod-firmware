/* sha256_block.c: the SHA-256 compression for the bridge's HMAC (hmac_sha256.c, built with HMAC_SHA256_EXT_BLOCK):
 * mbedtls' (in flash for TLS anyway) instead of a second copy with its own table. Same result (RFC 4231 vectors). */
#include "mbedtls/sha256.h"

#include <stdint.h>
#include <string.h>

void hmac_sha256_block(uint32_t h[8], const uint8_t p[64]);

void hmac_sha256_block(uint32_t h[8], const uint8_t p[64])
{
    /* A whole block into an empty context is exactly one run of the compression on its state
       (the function itself is static since Mbed TLS 4.x). */
    mbedtls_sha256_context x;
    mbedtls_sha256_init(&x);
    (void)mbedtls_sha256_starts(&x, 0);
    memcpy(x.MBEDTLS_PRIVATE(state), h, 32);
    (void)mbedtls_sha256_update(&x, p, 64);
    memcpy(h, x.MBEDTLS_PRIVATE(state), 32);
    mbedtls_sha256_free(&x);
}
