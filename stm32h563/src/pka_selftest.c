/*
 * pka_selftest.c - console "pka-selftest [n]": the PKA against mbedTLS software on random keys,
 * P-256 and P-384, with the time of each operation. Only in a build made with PKA_SELFTEST=1 (off by default,
 * dev builds too: it is 3 KB of flash).
 *
 * Software side: __real_mbedtls_ecp_mul (the unwrapped scalar multiplication), mbedtls_ecp_muladd
 * (never wrapped) and the ECDSA sign/verify written out below. PKA side: the public mbedTLS calls,
 * which the link wraps (mbedtls_ecp_mul, mbedtls_ecdsa_sign, mbedtls_ecdsa_verify).
 * Times include any task that preempts the test.
 */
#if defined(BENCHPOD_PKA) && defined(BENCHPOD_PKA_SELFTEST)

#define MBEDTLS_ALLOW_PRIVATE_ACCESS   /* the point and group coordinates */
#include "pka_ecc.h"

#include "stm32h5xx_hal.h"
#include "rng.h"

#include "mbedtls/ecp.h"
#include "mbedtls/ecdsa.h"
#include "mbedtls/bignum.h"
#include "mbedtls/error.h"
#include "mbedtls/entropy.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

int __real_mbedtls_ecp_mul(mbedtls_ecp_group *grp, mbedtls_ecp_point *R, const mbedtls_mpi *m,
                           const mbedtls_ecp_point *P, int (*f_rng)(void *, unsigned char *, size_t),
                           void *p_rng);

static int st_rng(void *ctx, unsigned char *buf, size_t len)
{
    (void)ctx;
    return rng_fill(buf, len) == 0 ? 0 : MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
}

enum { T_KEYGEN, T_ECDH, T_SIGN, T_VERIFY, T_COUNT };
static const char *const k_tname[T_COUNT] = { "keygen k*G", "ecdh k*P", "ecdsa sign", "ecdsa verify" };

typedef struct {
    uint64_t cyc[T_COUNT][2];     /* [op][0 = PKA, 1 = software] */
    uint32_t cnt[T_COUNT][2];
    int fails;
    console_out_t out;
    void *ctx;
} st_t;

static void say(st_t *t, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void say(st_t *t, const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    t->out(t->ctx, buf);
}

static void check(st_t *t, const char *curve, const char *what, int ok)
{
    if (!ok) {
        t->fails++;
        say(t, "  FAIL %s: %s\r\n", curve, what);
    }
}

static void tick_start(uint32_t *c) { *c = DWT->CYCCNT; }
static void tick_end(st_t *t, int op, int sw, uint32_t c0)
{
    t->cyc[op][sw] += (uint32_t)(DWT->CYCCNT - c0);
    t->cnt[op][sw]++;
}

/* e = leftmost bits of the hash, below n (both curves are whole bytes) */
static int hash_to_e(const mbedtls_ecp_group *grp, mbedtls_mpi *e, const uint8_t *h, size_t hl)
{
    size_t nb = (grp->nbits + 7) / 8;
    int ret = mbedtls_mpi_read_binary(e, h, hl > nb ? nb : hl);
    if (ret == 0) ret = mbedtls_mpi_mod_mpi(e, e, &grp->N);
    return ret;
}

/* ECDSA sign in software with a software k*G */
static int sw_sign(mbedtls_ecp_group *grp, mbedtls_mpi *r, mbedtls_mpi *s, const mbedtls_mpi *d,
                   const uint8_t *h, size_t hl)
{
    int ret;
    mbedtls_mpi k, kinv, e, t;
    mbedtls_ecp_point R;
    mbedtls_mpi_init(&k); mbedtls_mpi_init(&kinv); mbedtls_mpi_init(&e); mbedtls_mpi_init(&t);
    mbedtls_ecp_point_init(&R);

    if ((ret = hash_to_e(grp, &e, h, hl)) != 0) goto out;
    do {
        if ((ret = mbedtls_ecp_gen_privkey(grp, &k, st_rng, NULL)) != 0) goto out;
        if ((ret = __real_mbedtls_ecp_mul(grp, &R, &k, &grp->G, st_rng, NULL)) != 0) goto out;
        if ((ret = mbedtls_mpi_mod_mpi(r, &R.X, &grp->N)) != 0) goto out;
        if (mbedtls_mpi_cmp_int(r, 0) == 0) continue;
        if ((ret = mbedtls_mpi_mul_mpi(&t, r, d)) != 0) goto out;
        if ((ret = mbedtls_mpi_add_mpi(&t, &t, &e)) != 0) goto out;
        if ((ret = mbedtls_mpi_mod_mpi(&t, &t, &grp->N)) != 0) goto out;
        if ((ret = mbedtls_mpi_inv_mod(&kinv, &k, &grp->N)) != 0) goto out;
        if ((ret = mbedtls_mpi_mul_mpi(s, &kinv, &t)) != 0) goto out;
        if ((ret = mbedtls_mpi_mod_mpi(s, s, &grp->N)) != 0) goto out;
    } while (mbedtls_mpi_cmp_int(s, 0) == 0);
out:
    mbedtls_mpi_free(&k); mbedtls_mpi_free(&kinv); mbedtls_mpi_free(&e); mbedtls_mpi_free(&t);
    mbedtls_ecp_point_free(&R);
    return ret;
}

/* ECDSA verify in software (mbedtls_ecp_muladd is not wrapped): 0 valid, else an error */
static int sw_verify(mbedtls_ecp_group *grp, const uint8_t *h, size_t hl, const mbedtls_ecp_point *Q,
                     const mbedtls_mpi *r, const mbedtls_mpi *s)
{
    int ret;
    mbedtls_mpi e, w, u1, u2;
    mbedtls_ecp_point R;
    mbedtls_mpi_init(&e); mbedtls_mpi_init(&w); mbedtls_mpi_init(&u1); mbedtls_mpi_init(&u2);
    mbedtls_ecp_point_init(&R);

    if (mbedtls_mpi_cmp_int(r, 1) < 0 || mbedtls_mpi_cmp_mpi(r, &grp->N) >= 0 ||
        mbedtls_mpi_cmp_int(s, 1) < 0 || mbedtls_mpi_cmp_mpi(s, &grp->N) >= 0) {
        ret = MBEDTLS_ERR_ECP_VERIFY_FAILED;
        goto out;
    }
    if ((ret = hash_to_e(grp, &e, h, hl)) != 0) goto out;
    if ((ret = mbedtls_mpi_inv_mod(&w, s, &grp->N)) != 0) goto out;
    if ((ret = mbedtls_mpi_mul_mpi(&u1, &e, &w)) != 0 ||
        (ret = mbedtls_mpi_mod_mpi(&u1, &u1, &grp->N)) != 0) goto out;
    if ((ret = mbedtls_mpi_mul_mpi(&u2, r, &w)) != 0 ||
        (ret = mbedtls_mpi_mod_mpi(&u2, &u2, &grp->N)) != 0) goto out;
    if ((ret = mbedtls_ecp_muladd(grp, &R, &u1, &grp->G, &u2, Q)) != 0) goto out;
    if ((ret = mbedtls_mpi_mod_mpi(&R.X, &R.X, &grp->N)) != 0) goto out;
    ret = mbedtls_mpi_cmp_mpi(&R.X, r) == 0 ? 0 : MBEDTLS_ERR_ECP_VERIFY_FAILED;
out:
    mbedtls_mpi_free(&e); mbedtls_mpi_free(&w); mbedtls_mpi_free(&u1); mbedtls_mpi_free(&u2);
    mbedtls_ecp_point_free(&R);
    return ret;
}

static void test_curve(st_t *t, mbedtls_ecp_group_id id, const char *name, int n)
{
    mbedtls_ecp_group grp;
    mbedtls_mpi da, db, r, s, r2, s2;
    mbedtls_ecp_point QaP, QaS, QbP, QbS, Z1, Z2, Bad;
    uint8_t h[64];
    int ret, i;
    size_t nb;
    uint32_t c0;
    int fails0 = t->fails;

    mbedtls_ecp_group_init(&grp);
    mbedtls_mpi_init(&da); mbedtls_mpi_init(&db); mbedtls_mpi_init(&r); mbedtls_mpi_init(&s);
    mbedtls_mpi_init(&r2); mbedtls_mpi_init(&s2);
    mbedtls_ecp_point_init(&QaP); mbedtls_ecp_point_init(&QaS); mbedtls_ecp_point_init(&QbP);
    mbedtls_ecp_point_init(&QbS); mbedtls_ecp_point_init(&Z1); mbedtls_ecp_point_init(&Z2);
    mbedtls_ecp_point_init(&Bad);

    if (mbedtls_ecp_group_load(&grp, id) != 0) { check(t, name, "group load", 0); goto out; }
    nb = (grp.nbits + 7) / 8;
    say(t, "%s: %d round(s)\r\n", name, n);

    for (i = 0; i < n; i++) {
        size_t hl = nb;
        /* round 0 a hash of the curve's size, 1 a hash of the other size (SHA-256 on P-384, SHA-384
           on P-256), 2 all ones (e above n) */
        if (i % 3 == 1) hl = (nb == 32) ? 48 : 32;
        if (rng_fill(h, hl) != 0) { check(t, name, "rng", 0); goto out; }
        if (i % 3 == 2) memset(h, 0xFF, hl);

        ret = mbedtls_ecp_gen_privkey(&grp, &da, st_rng, NULL);
        ret |= mbedtls_ecp_gen_privkey(&grp, &db, st_rng, NULL);
        check(t, name, "private keys", ret == 0);

        /* key generation: k*G on both sides */
        tick_start(&c0);
        ret = mbedtls_ecp_mul(&grp, &QaP, &da, &grp.G, st_rng, NULL);
        tick_end(t, T_KEYGEN, 0, c0);
        check(t, name, "pka keygen a", ret == 0);
        tick_start(&c0);
        ret = __real_mbedtls_ecp_mul(&grp, &QaS, &da, &grp.G, st_rng, NULL);
        tick_end(t, T_KEYGEN, 1, c0);
        check(t, name, "sw keygen a", ret == 0);
        check(t, name, "public key a, pka == sw", mbedtls_ecp_point_cmp(&QaP, &QaS) == 0);
        ret = mbedtls_ecp_mul(&grp, &QbP, &db, &grp.G, st_rng, NULL);
        ret |= __real_mbedtls_ecp_mul(&grp, &QbS, &db, &grp.G, st_rng, NULL);
        check(t, name, "public key b, pka == sw", ret == 0 && mbedtls_ecp_point_cmp(&QbP, &QbS) == 0);

        /* ECDH: a*Qb == b*Qa on the PKA, and equal to the software value */
        tick_start(&c0);
        ret = mbedtls_ecp_mul(&grp, &Z1, &da, &QbP, st_rng, NULL);
        tick_end(t, T_ECDH, 0, c0);
        check(t, name, "pka ecdh a*Qb", ret == 0);
        ret = mbedtls_ecp_mul(&grp, &Z2, &db, &QaP, st_rng, NULL);
        check(t, name, "pka ecdh b*Qa", ret == 0);
        check(t, name, "ecdh: both directions equal", mbedtls_mpi_cmp_mpi(&Z1.X, &Z2.X) == 0);
        tick_start(&c0);
        ret = __real_mbedtls_ecp_mul(&grp, &Z2, &da, &QbP, st_rng, NULL);
        tick_end(t, T_ECDH, 1, c0);
        check(t, name, "sw ecdh a*Qb", ret == 0);
        check(t, name, "ecdh: pka == sw", mbedtls_mpi_cmp_mpi(&Z1.X, &Z2.X) == 0 &&
                                          mbedtls_mpi_cmp_mpi(&Z1.Y, &Z2.Y) == 0);

        /* sign on the PKA (k*G there), verify in software */
        tick_start(&c0);
        ret = mbedtls_ecdsa_sign(&grp, &r, &s, &da, h, hl, st_rng, NULL);
        tick_end(t, T_SIGN, 0, c0);
        check(t, name, "pka sign", ret == 0);
        ret = sw_verify(&grp, h, hl, &QaS, &r, &s);
        check(t, name, "pka sign -> software verify", ret == 0);

        /* sign in software, verify on the PKA */
        tick_start(&c0);
        ret = sw_sign(&grp, &r2, &s2, &da, h, hl);
        tick_end(t, T_SIGN, 1, c0);
        check(t, name, "software sign", ret == 0);
        tick_start(&c0);
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &QaS, &r2, &s2);
        tick_end(t, T_VERIFY, 0, c0);
        check(t, name, "software sign -> pka verify", ret == 0);
        tick_start(&c0);
        ret = sw_verify(&grp, h, hl, &QaS, &r2, &s2);
        tick_end(t, T_VERIFY, 1, c0);
        check(t, name, "software verify of its own signature", ret == 0);
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &QaS, &r, &s);
        check(t, name, "pka sign -> pka verify", ret == 0);

        /* tampering must fail */
        size_t used = hl > nb ? nb : hl;          /* the bytes of the hash that count */
        h[used - 1] ^= 1;
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &QaS, &r, &s);
        check(t, name, "tampered hash fails", ret == MBEDTLS_ERR_ECP_VERIFY_FAILED);
        h[used - 1] ^= 1;
        mbedtls_mpi_set_bit(&s, 3, mbedtls_mpi_get_bit(&s, 3) ^ 1);
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &QaS, &r, &s);
        check(t, name, "tampered s fails", ret == MBEDTLS_ERR_ECP_VERIFY_FAILED);
        mbedtls_mpi_copy(&s, &grp.N);                       /* s = n: out of range */
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &QaS, &r, &s);
        check(t, name, "s = n fails", ret == MBEDTLS_ERR_ECP_VERIFY_FAILED);
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &QbS, &r2, &s2);   /* the wrong key */
        check(t, name, "wrong public key fails", ret == MBEDTLS_ERR_ECP_VERIFY_FAILED);

        /* a point off the curve is refused as the peer's key and as the verification key */
        mbedtls_ecp_copy(&Bad, &QbP);
        mbedtls_mpi_add_int(&Bad.Y, &Bad.Y, 1);
        ret = mbedtls_ecp_mul(&grp, &Z1, &da, &Bad, st_rng, NULL);
        check(t, name, "off-curve peer point refused (ecdh)", ret == MBEDTLS_ERR_ECP_INVALID_KEY);
        ret = mbedtls_ecdsa_verify(&grp, h, hl, &Bad, &r2, &s2);
        check(t, name, "off-curve public key refused (verify)", ret == MBEDTLS_ERR_ECP_INVALID_KEY);
    }
    say(t, "%s: %s\r\n", name, t->fails != fails0 ? "FAILED" : "ok");
    { const uint32_t *d = pka_ecc_init_diag();
      say(t, "  last PKA diag: %08lx SR %08lx CR %08lx RNG CR %08lx SR %08lx NSCR %08lx HTCR %08lx PKA SR now %08lx\r\n", (unsigned long)d[0],
          (unsigned long)d[1], (unsigned long)d[2], (unsigned long)d[3], (unsigned long)d[4],
          (unsigned long)RNG->NSCR, (unsigned long)RNG->HTCR, (unsigned long)PKA->SR); }
out:
    mbedtls_ecp_group_free(&grp);
    mbedtls_mpi_free(&da); mbedtls_mpi_free(&db); mbedtls_mpi_free(&r); mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r2); mbedtls_mpi_free(&s2);
    mbedtls_ecp_point_free(&QaP); mbedtls_ecp_point_free(&QaS); mbedtls_ecp_point_free(&QbP);
    mbedtls_ecp_point_free(&QbS); mbedtls_ecp_point_free(&Z1); mbedtls_ecp_point_free(&Z2);
    mbedtls_ecp_point_free(&Bad);
}

static void print_times(st_t *t, const char *name)
{
    uint32_t mhz = SystemCoreClock / 1000000u;
    for (int op = 0; op < T_COUNT; op++) {
        if (!t->cnt[op][0] || !t->cnt[op][1]) continue;
        uint32_t pka_us = (uint32_t)(t->cyc[op][0] / t->cnt[op][0] / mhz);
        uint32_t sw_us  = (uint32_t)(t->cyc[op][1] / t->cnt[op][1] / mhz);
        say(t, "  %s %-12s pka %6lu us   software %7lu us   x%lu\r\n", name, k_tname[op],
            (unsigned long)pka_us, (unsigned long)sw_us,
            (unsigned long)(pka_us ? (sw_us + pka_us / 2) / pka_us : 0));
    }
}

void pka_selftest(int n, console_out_t out, void *ctx)
{
    st_t t;
    if (n < 1) n = 3;
    if (n > 12) n = 12;
    memset(&t, 0, sizeof(t));
    t.out = out;
    t.ctx = ctx;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (pka_ecc_init() != 0) {
        { const uint32_t *d = pka_ecc_init_diag(); char m[128];
          snprintf(m, sizeof m, "pka-selftest: PKA init failed (hal %lu PKA SR %08lx CR %08lx RNG CR %08lx SR %08lx)\r\n",
                   (unsigned long)d[0], (unsigned long)d[1], (unsigned long)d[2], (unsigned long)d[3], (unsigned long)d[4]);
          say(&t, m); }
        return;
    }
    uint32_t ops0 = pka_ecc_ops(), faults0 = pka_ecc_faults();
    if (pka_ecc_limited())
        say(&t, "PKA limited mode: scalar multiplication and signing run in software, verification on the PKA\r\n");

    test_curve(&t, MBEDTLS_ECP_DP_SECP256R1, "P-256", n);
    print_times(&t, "P-256");
    memset(t.cyc, 0, sizeof(t.cyc)); memset(t.cnt, 0, sizeof(t.cnt));
    test_curve(&t, MBEDTLS_ECP_DP_SECP384R1, "P-384", n);
    print_times(&t, "P-384");

    say(&t, "pka ops %lu, pka faults %lu\r\n", (unsigned long)(pka_ecc_ops() - ops0),
        (unsigned long)(pka_ecc_faults() - faults0));
    say(&t, "pka-selftest: %s (%d failure(s))\r\n", t.fails ? "FAILED" : "PASSED", t.fails);
}

#endif
