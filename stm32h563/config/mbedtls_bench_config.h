/*
 * mbedtls_bench_config.h — mbedTLS 3.6 config for the bench-pod's outbound
 * TLS WebSocket client (cloud_client.c, via LwIP altcp_tls).
 *
 * Scope: TLS 1.3 only (TLS12=1 adds TLS 1.2): the client, and since the LAN TLS listener (8443,
 * lan_tls.c) also the server side.  No filesystem, no POSIX sockets (the
 * BIO is LwIP's altcp), no threading.  Heap is routed to FreeRTOS via
 * mbedtls_platform_set_calloc_free() (see mbedtls_port.c) and entropy comes from
 * the STM32H5 TRNG (MBEDTLS_ENTROPY_HARDWARE_ALT -> mbedtls_hardware_poll()).
 *
 * Selected via -DMBEDTLS_CONFIG_FILE='"mbedtls_bench_config.h"' (see Makefile).
 */
#ifndef MBEDTLS_BENCH_CONFIG_H
#define MBEDTLS_BENCH_CONFIG_H

/* ---- platform: bare-metal, heap via FreeRTOS, monotonic clock, no fs ------ */
#define MBEDTLS_PLATFORM_C
#define MBEDTLS_PLATFORM_MEMORY              /* mbedtls_calloc/free provided below */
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
#define MBEDTLS_NO_PLATFORM_ENTROPY          /* no /dev/urandom — use the hardware source */
#define MBEDTLS_ENTROPY_HARDWARE_ALT         /* we provide mbedtls_hardware_poll() */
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

/* ---- message digests ----------------------------------------------------- */
#define MBEDTLS_MD_C
#define MBEDTLS_SHA224_C
#define MBEDTLS_SHA256_C
#define MBEDTLS_SHA384_C
#define MBEDTLS_SHA512_C
/* MBEDTLS_MD5_C is off: the ESP ROM flash verify has its own MD5 in xip_mod_esp_rom.c (mbedTLS md.c and
   the PSA hash code pull the library's in, 2.3 KB of internal flash, whenever it is built). */

/* ---- symmetric ciphers + AEAD modes -------------------------------------- */
#define MBEDTLS_CIPHER_C
#define MBEDTLS_AES_C
#define MBEDTLS_GCM_C
/* AES-GCM only: every client we support (Python ssl, Go crypto/tls, Cloudflare in front of
   embeddedci.com) offers ECDHE + AES-GCM. No CBC, no ChaCha20-Poly1305, no SHA-1 (trimmed in
   4.0.1 for flash; put them back here if a client ever needs them). */

/* ---- public-key crypto --------------------------------------------------- */
#define MBEDTLS_BIGNUM_C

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
#define MBEDTLS_OID_C
#define MBEDTLS_ASN1_PARSE_C
#define MBEDTLS_ASN1_WRITE_C
#define MBEDTLS_PK_C
#define MBEDTLS_PK_PARSE_C
#define MBEDTLS_RSA_C
#define MBEDTLS_PKCS1_V15
#define MBEDTLS_ECP_C
#define MBEDTLS_ECDH_C
#define MBEDTLS_ECDSA_C
#define MBEDTLS_ECP_DP_SECP256R1_ENABLED
#define MBEDTLS_ECP_DP_SECP384R1_ENABLED

/* ★ The dominant TLS-handshake cost lever. This custom config REPLACES mbedTLS's
   default (which defines it), so without it the NIST primes fall back to GENERIC
   modular reduction (mbedtls_mpi_mod_mpi = long division) on every field op of
   every EC point multiply — NOT accelerated by MBEDTLS_HAVE_ASM. That is what
   made the cold-boot handshake spend ~7.1 s of pure CPU in one step (measured:
   [tls-hs] cpu=7151ms). Enabling the curve-specific fast reduction (ecp_mod_p256
   etc.) is expected to cut that ~10-50x. Pairs with MBEDTLS_HAVE_ASM above. */
#define MBEDTLS_ECP_NIST_OPTIM

/* ---- DRBG + entropy ------------------------------------------------------ */
#define MBEDTLS_ENTROPY_C
#define MBEDTLS_CTR_DRBG_C

/* ---- X.509 (server cert chain parsing) ----------------------------------- */
#define MBEDTLS_BASE64_C
#define MBEDTLS_PEM_PARSE_C
#define MBEDTLS_X509_USE_C
#define MBEDTLS_X509_CRT_PARSE_C
/* No human-readable certificate dumps (mbedtls_x509_crt_info and the OID descriptions):
   nothing calls them; mbedtls_x509_dn_gets (the subjects in cloud_ca and lan_tls) stays. */
#define MBEDTLS_X509_REMOVE_INFO

/* ---- LAN TLS server certificate (lan_tls.c): generate a key, write a self-signed cert ---- */
#define MBEDTLS_PK_WRITE_C
#define MBEDTLS_PEM_WRITE_C
#define MBEDTLS_X509_CREATE_C
#define MBEDTLS_X509_CRT_WRITE_C

/* ---- TLS client and server ----------------------------------------------- */
#define MBEDTLS_SSL_TLS_C
#define MBEDTLS_SSL_CLI_C
#define MBEDTLS_SSL_SRV_C                    /* the LAN API on 8443 (lan_tls.c, net_server.c) */
#define MBEDTLS_SSL_SESSION_TICKETS          /* and tickets (lwipopts.h) */
#define MBEDTLS_SSL_TICKET_C
#define MBEDTLS_SSL_SERVER_NAME_INDICATION   /* set SNI host on the ClientHello */
#define MBEDTLS_SSL_KEEP_PEER_CERTIFICATE

/* TLS 1.3: the base for a hybrid post-quantum key exchange, which exists only in TLS 1.3
   (docs/design/post-quantum.md). Every client of the pod (the SDK, the CLI, hwe2e) and the cloud
   (Cloudflare) speaks it. It needs the PSA crypto core (psa_crypto_init() runs in
   mbedtls_port_init()), HKDF, RSA-PSS for RSA certificates and X25519, the group every TLS 1.3 peer
   offers first. PSK_EPHEMERAL is resumption from a ticket (with a fresh key exchange): the SDK and
   the CLI open a connection per command. */
#define MBEDTLS_SSL_PROTO_TLS1_3
#define MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_EPHEMERAL_ENABLED
#define MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_PSK_EPHEMERAL_ENABLED
#define MBEDTLS_SSL_TLS1_3_COMPATIBILITY_MODE
#define MBEDTLS_PSA_CRYPTO_C
/* PSA key slots are static RAM (about 40 B each, 32 by default) and the main stack is what static
   RAM leaves: TLS 1.3 holds a few keys per handshake (the ephemeral key exchange), at most 3
   handshakes at once. 8 is plenty and gives the main stack about 1 KB back. */
#define MBEDTLS_PSA_KEY_SLOT_COUNT 8
#define MBEDTLS_HKDF_C
#define MBEDTLS_PKCS1_V21
/* TLS 1.3 signs a CertificateVerify with RSA only as RSA-PSS, and mbedTLS offers the rsa_pss_rsae
   algorithms in its signature_algorithms only with this set. Without it an RSA server (a company
   TLS-inspecting proxy with an RSA CA) cannot finish a TLS 1.3 handshake with the pod. The built-in
   cloud trust stays ECDSA-only (cloud_tls_policy.c); this matters for a company CA. */
#define MBEDTLS_X509_RSASSA_PSS_SUPPORT
#define MBEDTLS_ECP_DP_CURVE25519_ENABLED

/* PKA=1 (Makefile): the P-256/P-384 scalar multiplications run on the STM32H563 PKA through a
   linker wrap of mbedtls_ecp_mul and mbedtls_ecp_mul_restartable, and ECDSA verification is
   replaced outright (src/pka_ecc.c). X25519 and everything else stay in software. */
#if defined(BENCHPOD_PKA)
#define MBEDTLS_ECDSA_VERIFY_ALT
#endif

/* LMS verify (no signing): the post-quantum half of a format 2 firmware manifest (fw_sign_lms.c,
   docs/design/firmware-signing.md). Hashes through the PSA core above. */
#define MBEDTLS_LMS_C

/* TLS 1.2 (TLS12=1 in the Makefile, off by default: 14.8 KB of flash): for a peer that has no
   TLS 1.3, such as an old TLS-inspecting proxy on the way to the cloud. Key exchanges: ECDHE with
   an RSA or ECDSA certificate. No static-RSA key exchange (no forward secrecy). */
#if defined(BENCHPOD_TLS12)
#define MBEDTLS_SSL_PROTO_TLS1_2
#define MBEDTLS_SSL_CACHE_C                  /* session-id resumption (TLS 1.2 only; lwipopts.h) */
#define MBEDTLS_KEY_EXCHANGE_ECDHE_RSA_ENABLED
#define MBEDTLS_KEY_EXCHANGE_ECDHE_ECDSA_ENABLED
#endif

/* Curves: P-256 and P-384 (the embedded EC roots, our certs), X25519 above. The cloud client takes
   only EC certificates from the built-in trust (cloud_tls_policy.h); RSA stays for a user-installed
   company CA and for the LAN TLS server's own RSA key. */

/* TLS record buffers (per connection, from the FreeRTOS heap).  IN is large
   enough to receive a full server certificate flight in one record; OUT is
   small — we only ever send little JSON WS frames. */
#define MBEDTLS_SSL_IN_CONTENT_LEN   16384
#define MBEDTLS_SSL_OUT_CONTENT_LEN   4096

/* NB: do NOT include mbedtls/check_config.h here — build_info.h pulls it in
   automatically AFTER the config_adjust_*.h headers derive MBEDTLS_MD_CAN_*,
   so including it manually would falsely report "no hash algorithm". */

#endif /* MBEDTLS_BENCH_CONFIG_H */
