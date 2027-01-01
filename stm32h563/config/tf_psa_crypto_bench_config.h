/*
 * tf_psa_crypto_bench_config.h: the cryptography half of the pod's Mbed TLS 4.x configuration
 * (TF-PSA-Crypto). The TLS and X.509 half is mbedtls_bench_config.h.
 * Selected with -DTF_PSA_CRYPTO_CONFIG_FILE (see Makefile).
 */
#ifndef TF_PSA_CRYPTO_BENCH_CONFIG_H
#define TF_PSA_CRYPTO_BENCH_CONFIG_H

#define TF_PSA_CRYPTO_CONFIG_VERSION 0x01000000
/* Our own code uses a few functions that 4.x made private (SHA-256, the EC math behind the PKA):
   docs/design/mbedtls4.md. */
#define MBEDTLS_DECLARE_PRIVATE_IDENTIFIERS

/* ---- platform: bare metal, heap from FreeRTOS, monotonic clock, no files ---- */
#define MBEDTLS_PLATFORM_C
#define MBEDTLS_PLATFORM_MEMORY
/* Route ALL mbedTLS allocations to the FreeRTOS heap (heap_4, 256 KB) via compile-time
   macros. This is deliberate: the default (function-pointer) path lets LwIP's altcp_tls
   glue OVERRIDE the allocator with its own tls_malloc → lwIP mem_malloc (the 64 KB
   MEM_SIZE), because altcp defines ALTCP_MBEDTLS_PLATFORM_ALLOC=1 whenever
   MBEDTLS_PLATFORM_MEMORY is set without these MACROs. That confines every TLS session to
   the 64 KB lwIP heap — fine for ONE session, but a SECOND concurrent TLS connection
   (the bulk WS) can't fit. Defining the *_MACRO forms makes altcp's condition false
   (ALTCP_MBEDTLS_PLATFORM_ALLOC=0, no override) and sends mbedTLS to the FreeRTOS heap,
   where ~197 KB is free at runtime — room for two sessions. MEM_SIZE then only backs
   pbufs/windows. bench_mbedtls_calloc/free live in mbedtls_port.c. */
#define MBEDTLS_PLATFORM_CALLOC_MACRO   bench_mbedtls_calloc
#define MBEDTLS_PLATFORM_FREE_MACRO     bench_mbedtls_free
#ifndef __ASSEMBLER__
#include <stddef.h>
void *bench_mbedtls_calloc(size_t n, size_t size);
void  bench_mbedtls_free(void *p);
#endif
#define MBEDTLS_AES_ROM_TABLES               /* keep AES tables in flash, not RAM */
/* One forward and one reverse table instead of four each (rotated at run time): 6 KB less
   flash, same results, a little slower per block (AES runs only on TLS records here). */
#define MBEDTLS_AES_FEWER_TABLES

/* A time source is needed only so the vendored (2.x-era) LwIP altcp_tls glue can
   reference mbedtls_ssl_session.start; we have no RTC, so back it with the
   monotonic uptime clock (see bench_mbedtls_time in mbedtls_port.c). Cert
   validity dates are not enforced (no CA / VERIFY_OPTIONAL), so a non-wall clock
   is harmless. */
#define MBEDTLS_HAVE_TIME
#define MBEDTLS_PLATFORM_TIME_TYPE_MACRO   long
#define MBEDTLS_PLATFORM_TIME_MACRO        bench_mbedtls_time
#define MBEDTLS_PLATFORM_MS_TIME_ALT       /* we provide mbedtls_ms_time() */
#ifndef __ASSEMBLER__
long bench_mbedtls_time(long *timer);
#endif


/* Entropy: the STM32H5 TRNG (mbedtls_platform_get_entropy() in mbedtls_port.c). The PSA core owns the
   only random generator (CTR_DRBG); our code draws from it with psa_generate_random(). */
#if defined(BENCHPOD_HOST_TEST)
#define MBEDTLS_PSA_BUILTIN_GET_ENTROPY       /* the host suites: the computer's own */
#else
#define MBEDTLS_PSA_DRIVER_GET_ENTROPY
#endif
#define MBEDTLS_CTR_DRBG_C

/* The PSA core's key slots and random generator are shared by every task that uses cryptography
   (config/threading_alt.h). */
#define MBEDTLS_THREADING_C
#if defined(BENCHPOD_HOST_TEST)
#define MBEDTLS_THREADING_PTHREAD
#else
#define MBEDTLS_THREADING_ALT
#endif

/* ---- what we use (PSA) ---- */
#define MBEDTLS_PSA_CRYPTO_C
/* The key store grows on the heap. Since 4.x every open TLS connection keeps its traffic keys in it (two,
   and about eight during a handshake), next to the server's private key, the ticket keys and the
   sealing key of lan_tls_resume.c: 3 LAN sessions and 2 cloud links reach about 40. With a fixed
   number of slots (static RAM, which the main stack needs) a full store refuses connections. */
#define MBEDTLS_PSA_KEY_STORE_DYNAMIC
/* Persistent and built-in keys only, and we have none. */
#define MBEDTLS_PSA_KEY_SLOT_COUNT 2

#define PSA_WANT_ALG_SHA_224 1
#define PSA_WANT_ALG_SHA_256 1
#define PSA_WANT_ALG_SHA_384 1
#define PSA_WANT_ALG_SHA_512 1
#define PSA_WANT_ALG_HMAC 1
#define PSA_WANT_ALG_HKDF_EXTRACT 1
#define PSA_WANT_ALG_HKDF_EXPAND 1
#define PSA_WANT_KEY_TYPE_DERIVE 1
#define PSA_WANT_KEY_TYPE_HMAC 1
#define PSA_WANT_KEY_TYPE_RAW_DATA 1

/* AES-GCM only: every client we support (Python ssl, Go crypto/tls, Cloudflare in front of
   embeddedci.com) offers ECDHE + AES-GCM. No CBC, no ChaCha20-Poly1305, no SHA-1. */
#define PSA_WANT_KEY_TYPE_AES 1
#define PSA_WANT_ALG_GCM 1

/* Curves: P-256 and P-384 (the embedded EC roots, our certificates) and X25519. RSA stays for a
   company CA the user installs and for a LAN certificate with an RSA key. */
#define PSA_WANT_ALG_ECDH 1
#define PSA_WANT_ALG_ECDSA 1
#define PSA_WANT_ECC_SECP_R1_256 1
#define PSA_WANT_ECC_SECP_R1_384 1
#define PSA_WANT_ECC_MONTGOMERY_255 1
#define PSA_WANT_KEY_TYPE_ECC_PUBLIC_KEY 1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_BASIC 1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_IMPORT 1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_EXPORT 1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_GENERATE 1
#define PSA_WANT_ALG_RSA_PKCS1V15_SIGN 1
#define PSA_WANT_ALG_RSA_PSS 1
#define PSA_WANT_KEY_TYPE_RSA_PUBLIC_KEY 1
#define PSA_WANT_KEY_TYPE_RSA_KEY_PAIR_BASIC 1
#define PSA_WANT_KEY_TYPE_RSA_KEY_PAIR_IMPORT 1
#define PSA_WANT_KEY_TYPE_RSA_KEY_PAIR_EXPORT 1
#if defined(BENCHPOD_TLS12)
#define PSA_WANT_ALG_TLS12_PRF 1
#endif

/* ---- speed of the elliptic-curve math ---- */
/* Bignum inner-loop in assembly. The custom config REPLACES mbedTLS's default
   config, so without this the schoolbook MULADDC runs in pure C — 3-5x slower on
   every MPI multiply, which dominates the ECDHE + cert-chain-verify cost of the
   TLS handshake. On this Cortex-M33 (Armv8-M.main + DSP: __ARM_FEATURE_DSP=1) it
   selects bn_mul.h's single-cycle UMAAL path, cutting the cold-boot handshake
   from ~7.6 s to ~2 s. (Measured lever: LINK_CONNECT phase in the cloud log.) */
#define MBEDTLS_HAVE_ASM

/* Trade a little handshake-time RAM/ROM for faster EC point multiplication:
   a wider comb window (default 4) speeds every ECDHE + ECDSA-verify op, and the
   fixed-point optimisation precomputes the base-point comb. Both are the hot path
   of the handshake on this device. */
#define MBEDTLS_ECP_WINDOW_SIZE        6
#define MBEDTLS_ECP_FIXED_POINT_OPTIM  1
/* ★ The dominant TLS-handshake cost lever. This custom config REPLACES mbedTLS's
   default (which defines it), so without it the NIST primes fall back to GENERIC
   modular reduction (mbedtls_mpi_mod_mpi = long division) on every field op of
   every EC point multiply — NOT accelerated by MBEDTLS_HAVE_ASM. That is what
   made the cold-boot handshake spend ~7.1 s of pure CPU in one step (measured:
   [tls-hs] cpu=7151ms). Enabling the curve-specific fast reduction (ecp_mod_p256
   etc.) is expected to cut that ~10-50x. Pairs with MBEDTLS_HAVE_ASM above. */
#define MBEDTLS_ECP_NIST_OPTIM


/* ---- keys, certificates, PEM ---- */
#define MBEDTLS_MD_C
#define MBEDTLS_ASN1_PARSE_C
#define MBEDTLS_ASN1_WRITE_C
#define MBEDTLS_BASE64_C
#define MBEDTLS_PEM_PARSE_C
#define MBEDTLS_PEM_WRITE_C
#define MBEDTLS_PK_C
#define MBEDTLS_PK_PARSE_C
#define MBEDTLS_PK_WRITE_C

/* LMS verify (no signing): the post-quantum half of a format 2 firmware manifest (fw_sign_lms.c,
   docs/design/firmware-signing.md). */
#define MBEDTLS_LMS_C

#endif /* TF_PSA_CRYPTO_BENCH_CONFIG_H */
