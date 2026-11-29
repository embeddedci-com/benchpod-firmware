/* mbedTLS for the loader (loader/loader.c) and the host tests of the manifest check: SHA-256 (the
   small variant) and the LMS verifier (format 2 manifests, src/fw_sign_lms.c). LMS hashes through
   PSA: MBEDTLS_PSA_CRYPTO_C is declared for the headers and the config check, but the PSA core is
   not linked; src/psa_hash_lite.c provides the hash calls on mbedtls_sha256. */
#ifndef MBEDTLS_LOADER_CONFIG_H
#define MBEDTLS_LOADER_CONFIG_H
#define MBEDTLS_SHA256_C
#define MBEDTLS_SHA256_SMALLER
#define MBEDTLS_PSA_CRYPTO_C
#define MBEDTLS_PSA_CRYPTO_EXTERNAL_RNG   /* for the config check only: verify draws no random numbers */
#define PSA_WANT_ALG_SHA_256 1
#define MBEDTLS_LMS_C
#endif
