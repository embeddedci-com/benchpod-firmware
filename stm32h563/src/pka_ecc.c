/*
 * pka_ecc.c - the STM32H563 PKA behind mbedTLS elliptic-curve math (see pka_ecc.h).
 *
 * Which mbedTLS entry points the TLS 1.3 path reaches (mbedTLS 3.6.6, library/):
 *   ECDHE key generation   psa_crypto_ecp.c: mbedtls_psa_ecp_export_public_key and
 *                          mbedtls_psa_ecp_load_public_part -> mbedtls_ecp_mul (k*G)
 *   ECDH shared secret     psa_crypto_ecp.c: mbedtls_psa_key_agreement_ecdh -> mbedtls_ecdh_calc_secret
 *                          -> ecdh.c: ecdh_compute_shared_restartable -> mbedtls_ecp_mul_restartable
 *   ECDSA sign (random k)  pk_wrap.c -> mbedtls_ecdsa_write_signature -> ecdsa.c:
 *                          mbedtls_ecdsa_sign_restartable -> mbedtls_ecp_mul_restartable (k*G); the
 *                          rest of a signature (k^-1, r*d) is a few modular operations in software
 *   ECDSA verify           x509 chain and CertificateVerify -> mbedtls_ecdsa_read_signature ->
 *                          mbedtls_ecdsa_verify, replaced here (MBEDTLS_ECDSA_VERIFY_ALT) so the PKA
 *                          does the whole verification in one operation
 * Every caller above is in another object file than ecp.c, so the linker wraps the two scalar
 * multiplication entry points (-Wl,--wrap=mbedtls_ecp_mul, --wrap=mbedtls_ecp_mul_restartable).
 * Intra-ecp.c callers (mbedtls_ecp_gen_keypair, used only for a new certificate key) stay software.
 *
 * Security:
 *   - the peer's public point is checked with mbedtls_ecp_check_pubkey (on the curve, in range)
 *     and the scalar with mbedtls_ecp_check_privkey before the PKA sees them, as mbedtls_ecp_mul
 *     itself does; the result point is checked to be on the curve too (a PKA fault gives an error,
 *     not a wrong key)
 *   - the H5 PKA has one ECC scalar multiplication mode (the order n is an input of it, which is
 *     what its countermeasures work on); private scalars always go through it
 *   - the PKA RAM is cleared after every operation, secret or not
 *   - one operation at a time (FreeRTOS mutex); refused from an interrupt
 *   - a PKA error is an mbedTLS error (PKA_ERR_HW), never a software retry.
 *     The only software path is a curve the PKA code does not handle (X25519).
 */
#if defined(BENCHPOD_PKA)

#define MBEDTLS_ALLOW_PRIVATE_ACCESS   /* the point and group coordinates */
#include "pka_ecc.h"
#include "rng.h"
#include "bp_log.h"

#include "stm32h5xx_hal.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "mbedtls/ecp.h"
#include "mbedtls/ecdsa.h"
#include "mbedtls/bignum.h"
#include "mbedtls/error.h"
#include "mbedtls/platform_util.h"

#include <stddef.h>
#include <string.h>

#define PKA_MAX_BYTES   48u          /* P-384 */
#define PKA_TIMEOUT_MS  2000u

static PKA_HandleTypeDef s_hpka;
static SemaphoreHandle_t s_lock;
static uint32_t s_init_diag[5];    /* HAL status, PKA SR/CR, RNG CR/SR after init */
const uint32_t *pka_ecc_init_diag(void) { return s_init_diag; }
static int s_state;
static int s_limited;                /* PKA in limited mode: verification only */
int pka_ecc_limited(void) { return s_limited; }                  /* 0 not initialized, 1 ready, -1 failed */
static volatile uint32_t s_ops, s_faults;

/* |a| = 3, negative: a = -3 on both NIST curves. */
static const uint8_t k_a_abs[PKA_MAX_BYTES] = { [PKA_MAX_BYTES - 1] = 3 };

int pka_ecc_init(void)
{
    if (s_state != 0) return s_state > 0 ? 0 : -1;

    /* The mutex first (a short critical section: two callers at boot would both create one),
       then the peripheral under it: HAL_PKA_Init polls on the HAL tick, which needs interrupts. */
    taskENTER_CRITICAL();
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();
    taskEXIT_CRITICAL();
    if (s_lock == NULL) return -1;

    (void)xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state == 0) {
        /* The PKA erases its RAM and sets INITOK only with the RNG clocked and enabled
           (it draws on the RNG for its countermeasures), and our RNG starts lazily. */
        uint32_t w;
        (void)rng_get32(&w);
        __HAL_RCC_PKA_CLK_ENABLE();
        s_hpka.Instance = PKA;
        HAL_StatusTypeDef st = HAL_PKA_Init(&s_hpka);
        s_state = (st == HAL_OK) ? 1 : -1;
        /* SR bit 1 (LMF, limited mode; not named in the H5 header): the PKA refuses the
           operations that take a secret (ECC scalar multiplication, ECDSA signature) and they
           time out. Measured: set on this STM32H563 after HAL_PKA_Init with the RNG running. Those
           stay in software then; ECDSA verification works in limited mode. */
        s_limited = (PKA->SR & (1u << 1)) != 0;
        if (s_limited) LOG_W("[pka] limited mode: ECC scalar multiplication and signing run in software\n");
        s_init_diag[0] = (uint32_t)st;
        s_init_diag[1] = PKA->SR;
        s_init_diag[2] = PKA->CR;
        s_init_diag[3] = RNG->CR;
        s_init_diag[4] = RNG->SR;
        if (s_state > 0) HAL_PKA_RAMReset(&s_hpka);
    }
    (void)xSemaphoreGive(s_lock);
    return s_state > 0 ? 0 : -1;
}

uint32_t pka_ecc_ops(void)    { return s_ops; }
uint32_t pka_ecc_faults(void) { return s_faults; }

static size_t curve_bytes(const mbedtls_ecp_group *grp)
{
    if (grp == NULL) return 0;
    if (grp->id == MBEDTLS_ECP_DP_SECP256R1) return 32;
    if (grp->id == MBEDTLS_ECP_DP_SECP384R1) return 48;
    return 0;
}

/* Take the PKA: 0, or an mbedTLS error. */
static int pka_take(void)
{
    if (xPortIsInsideInterrupt()) return PKA_ERR_HW;
    if (pka_ecc_init() != 0) return PKA_ERR_HW;
    if (xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) return PKA_ERR_HW;
    return 0;
}

static void pka_give(void)
{
    HAL_PKA_RAMReset(&s_hpka);
    (void)xSemaphoreGive(s_lock);
}

/* Curve constants as big-endian byte arrays of curve_bytes() each. */
typedef struct {
    uint8_t p[PKA_MAX_BYTES], b[PKA_MAX_BYTES], n[PKA_MAX_BYTES];
    uint8_t gx[PKA_MAX_BYTES], gy[PKA_MAX_BYTES];
} curve_consts_t;

static int load_curve(const mbedtls_ecp_group *grp, size_t nb, curve_consts_t *c)
{
    int ret;
    if ((ret = mbedtls_mpi_write_binary(&grp->P, c->p, nb)) != 0) return ret;
    if ((ret = mbedtls_mpi_write_binary(&grp->B, c->b, nb)) != 0) return ret;
    if ((ret = mbedtls_mpi_write_binary(&grp->N, c->n, nb)) != 0) return ret;
    if ((ret = mbedtls_mpi_write_binary(&grp->G.X, c->gx, nb)) != 0) return ret;
    return mbedtls_mpi_write_binary(&grp->G.Y, c->gy, nb);
}

/* R = m * P on the PKA. P and m are checked first; so is the result. */
static int pka_mul(mbedtls_ecp_group *grp, mbedtls_ecp_point *R, const mbedtls_mpi *m,
                   const mbedtls_ecp_point *P, size_t nb)
{
    int ret;
    curve_consts_t c;
    uint8_t k[PKA_MAX_BYTES], px[PKA_MAX_BYTES], py[PKA_MAX_BYTES];
    uint8_t rx[PKA_MAX_BYTES], ry[PKA_MAX_BYTES];
    int taken = 0;

    if ((ret = mbedtls_ecp_check_privkey(grp, m)) != 0) return ret;
    if ((ret = mbedtls_ecp_check_pubkey(grp, P)) != 0) return ret;

    if ((ret = load_curve(grp, nb, &c)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(m, k, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(&P->X, px, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(&P->Y, py, nb)) != 0) goto cleanup;

    if ((ret = pka_take()) != 0) goto cleanup;
    taken = 1;

    PKA_ECCMulInTypeDef in = {
        .scalarMulSize = (uint32_t)nb, .modulusSize = (uint32_t)nb, .coefSign = 1,
        .coefA = k_a_abs + (PKA_MAX_BYTES - nb), .coefB = c.b, .modulus = c.p,
        .pointX = px, .pointY = py, .scalarMul = k, .primeOrder = c.n,
    };
    PKA_ECCMulOutTypeDef outp = { .ptX = rx, .ptY = ry };

    if (HAL_PKA_ECCMul(&s_hpka, &in, PKA_TIMEOUT_MS) != HAL_OK) {
        s_init_diag[0] = 0x100u | (uint32_t)s_hpka.ErrorCode;
        s_init_diag[1] = PKA->SR;
        s_init_diag[2] = PKA->CR;
        s_init_diag[3] = RNG->CR;
        s_init_diag[4] = RNG->SR;
        s_faults++;
        ret = PKA_ERR_HW;
        goto cleanup;
    }
    HAL_PKA_ECCMul_GetResult(&s_hpka, &outp);
    s_ops++;

    if ((ret = mbedtls_mpi_read_binary(&R->X, rx, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_read_binary(&R->Y, ry, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_lset(&R->Z, 1)) != 0) goto cleanup;

    /* A faulty PKA must not hand back a wrong key: the result lies on the curve. */
    if (mbedtls_ecp_check_pubkey(grp, R) != 0) {
        s_faults++;
        ret = PKA_ERR_HW;
    }

cleanup:
    if (taken) pka_give();
    mbedtls_platform_zeroize(k, sizeof(k));
    mbedtls_platform_zeroize(rx, sizeof(rx));
    mbedtls_platform_zeroize(ry, sizeof(ry));
    return ret;
}

/* ---- the linker wraps (-Wl,--wrap=...): P-256 and P-384 here, everything else the real one ---- */

int __real_mbedtls_ecp_mul(mbedtls_ecp_group *grp, mbedtls_ecp_point *R, const mbedtls_mpi *m,
                           const mbedtls_ecp_point *P, int (*f_rng)(void *, unsigned char *, size_t),
                           void *p_rng);
int __real_mbedtls_ecp_mul_restartable(mbedtls_ecp_group *grp, mbedtls_ecp_point *R,
                                       const mbedtls_mpi *m, const mbedtls_ecp_point *P,
                                       int (*f_rng)(void *, unsigned char *, size_t), void *p_rng,
                                       mbedtls_ecp_restart_ctx *rs_ctx);

int __wrap_mbedtls_ecp_mul(mbedtls_ecp_group *grp, mbedtls_ecp_point *R, const mbedtls_mpi *m,
                           const mbedtls_ecp_point *P, int (*f_rng)(void *, unsigned char *, size_t),
                           void *p_rng)
{
    size_t nb = curve_bytes(grp);
    if (nb == 0 || pka_ecc_init() != 0 || s_limited) return __real_mbedtls_ecp_mul(grp, R, m, P, f_rng, p_rng);
    return pka_mul(grp, R, m, P, nb);
}

int __wrap_mbedtls_ecp_mul_restartable(mbedtls_ecp_group *grp, mbedtls_ecp_point *R,
                                       const mbedtls_mpi *m, const mbedtls_ecp_point *P,
                                       int (*f_rng)(void *, unsigned char *, size_t), void *p_rng,
                                       mbedtls_ecp_restart_ctx *rs_ctx)
{
    size_t nb = curve_bytes(grp);
    if (nb == 0 || rs_ctx != NULL || pka_ecc_init() != 0 || s_limited) {
        return __real_mbedtls_ecp_mul_restartable(grp, R, m, P, f_rng, p_rng, rs_ctx);
    }
    return pka_mul(grp, R, m, P, nb);
}

/* ---- ECDSA verification (MBEDTLS_ECDSA_VERIFY_ALT): replaces mbedtls_ecdsa_verify ---- */

int mbedtls_ecdsa_verify(mbedtls_ecp_group *grp, const unsigned char *buf, size_t blen,
                         const mbedtls_ecp_point *Q, const mbedtls_mpi *r, const mbedtls_mpi *s)
{
    int ret;
    size_t nb = curve_bytes(grp);
    curve_consts_t c;
    uint8_t qx[PKA_MAX_BYTES], qy[PKA_MAX_BYTES], rb[PKA_MAX_BYTES], sb[PKA_MAX_BYTES];
    uint8_t eb[PKA_MAX_BYTES];
    mbedtls_mpi e;
    int taken = 0;

    if (nb == 0) return MBEDTLS_ERR_ECP_FEATURE_UNAVAILABLE;     /* no other ECDSA curve is built */

    mbedtls_mpi_init(&e);

    /* SEC1 4.1.4: Q valid, 1 <= r, s < n */
    if ((ret = mbedtls_ecp_check_pubkey(grp, Q)) != 0) goto cleanup;
    if (mbedtls_mpi_cmp_int(r, 1) < 0 || mbedtls_mpi_cmp_mpi(r, &grp->N) >= 0 ||
        mbedtls_mpi_cmp_int(s, 1) < 0 || mbedtls_mpi_cmp_mpi(s, &grp->N) >= 0) {
        ret = MBEDTLS_ERR_ECP_VERIFY_FAILED;
        goto cleanup;
    }

    /* e: the leftmost bits of the hash (both curves are a whole number of bytes), below n */
    if ((ret = mbedtls_mpi_read_binary(&e, buf, blen > nb ? nb : blen)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_mod_mpi(&e, &e, &grp->N)) != 0) goto cleanup;

    if ((ret = load_curve(grp, nb, &c)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(&Q->X, qx, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(&Q->Y, qy, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(r, rb, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(s, sb, nb)) != 0) goto cleanup;
    if ((ret = mbedtls_mpi_write_binary(&e, eb, nb)) != 0) goto cleanup;

    if ((ret = pka_take()) != 0) goto cleanup;
    taken = 1;

    PKA_ECDSAVerifInTypeDef in = {
        .primeOrderSize = (uint32_t)nb, .modulusSize = (uint32_t)nb, .coefSign = 1,
        .coef = k_a_abs + (PKA_MAX_BYTES - nb), .modulus = c.p,
        .basePointX = c.gx, .basePointY = c.gy,
        .pPubKeyCurvePtX = qx, .pPubKeyCurvePtY = qy,
        .RSign = rb, .SSign = sb, .hash = eb, .primeOrder = c.n,
    };
    if (HAL_PKA_ECDSAVerif(&s_hpka, &in, PKA_TIMEOUT_MS) != HAL_OK) {
        s_faults++;
        ret = PKA_ERR_HW;
        goto cleanup;
    }
    s_ops++;
    ret = HAL_PKA_ECDSAVerif_IsValidSignature(&s_hpka) ? 0 : MBEDTLS_ERR_ECP_VERIFY_FAILED;

cleanup:
    if (taken) pka_give();
    mbedtls_mpi_free(&e);
    return ret;
}

#endif /* BENCHPOD_PKA */
