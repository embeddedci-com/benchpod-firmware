/*
 * pka_ecc.h - the STM32H563 PKA (public key accelerator) behind mbedTLS elliptic-curve math.
 *
 * With PKA=1 (the default, BENCHPOD_PKA) the P-256 and P-384 scalar multiplications of mbedTLS
 * (ECDHE key generation, ECDH shared secret, the k*G of an ECDSA signature: everything that goes
 * through mbedtls_ecp_mul / mbedtls_ecp_mul_restartable) and ECDSA verification
 * (MBEDTLS_ECDSA_VERIFY_ALT) run on the PKA. Any other curve (X25519) stays in software. The link
 * wraps the two mbedTLS entry points (-Wl,--wrap, see the Makefile); the PKA is serialized with a
 * FreeRTOS mutex and is never used from an interrupt.
 */
#ifndef PKA_ECC_H
#define PKA_ECC_H

#include <stdint.h>

#if defined(BENCHPOD_PKA)

/* The error a PKA fault gives (mbedTLS 3.x dropped its HW_ACCEL_FAILED code; -0x4B80 is that slot
   of the ECP error range). */
#define PKA_ERR_HW  (-0x4B80)

/* Enable the PKA clock, initialize it and create the mutex. Idempotent; mbedtls_port_init() calls
   it. Returns 0 or a negative value (every later P-256/P-384 operation then fails with
   PKA_ERR_HW: no silent fallback to software). */
int pka_ecc_init(void);
const uint32_t *pka_ecc_init_diag(void);
/* 1 when the PKA runs in limited mode (verification only; multiplication and signing in software) */
int pka_ecc_limited(void);

/* Counters, for diagnostics: operations done on the PKA and PKA faults since boot. */
uint32_t pka_ecc_ops(void);
uint32_t pka_ecc_faults(void);

#if !defined(BENCHPOD_RELEASE) || defined(BENCHPOD_PKA_SELFTEST)
#include "console.h"
/* Console "pka-selftest [n]": cross-check the PKA against mbedTLS software on random keys and
   print the timings. */
void pka_selftest(int n, console_out_t out, void *ctx);
#endif

#endif /* BENCHPOD_PKA */
#endif /* PKA_ECC_H */
