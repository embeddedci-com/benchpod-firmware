/* sha256_block.c: the SHA-256 compression for the bridge's HMAC (hmac_sha256.c, built with HMAC_SHA256_EXT_BLOCK):
 * mbedtls' (in flash for TLS anyway) instead of a second copy with its own table. Same result (RFC 4231 vectors). */
#include "mbedtls/sha256.h"

#include <stdint.h>
#include <string.h>

void hmac_sha256_block(uint32_t h[8], const uint8_t p[64]);

void hmac_sha256_block(uint32_t h[8], const uint8_t p[64])
{
    mbedtls_sha256_context x;
    memcpy(x.MBEDTLS_PRIVATE(state), h, 32);
    (void)mbedtls_internal_sha256_process(&x, p);
    memcpy(h, x.MBEDTLS_PRIVATE(state), 32);
}
