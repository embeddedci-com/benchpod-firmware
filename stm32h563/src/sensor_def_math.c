/* ============================================================================
 * sensor_def_math.c — the engine's own transcendental functions and number
 * parsing.
 *
 * libm's sin/exp/log/pow differ in the last bit between newlib, glibc, Apple's
 * libm and WASM, and a register byte computed from them could differ with
 * them.  These use only + - * /, sqrt and exact bit operations, with fixed
 * polynomial lengths, so every platform gets the same bits.  They are accurate
 * to a few units in the last place, plenty for sensor transfer functions.
 * ========================================================================== */
#include "sensor_def_int.h"

#include <math.h>   /* sqrt, floor, fabs: exact operations, the same everywhere */
#include <string.h>

static uint64_t bits_of(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }
static double of_bits(uint64_t u) { double d; memcpy(&d, &u, 8); return d; }
static bool is_nan(double x) { return x != x; }

/* x * 2^k, exactly (one rounding at most when the result is subnormal). */
static double scale2(double x, int k) {
    while (k > 1000) { x *= of_bits((uint64_t)(1023 + 1000) << 52); k -= 1000; if (k < 0) break; }
    while (k < -1000) { x *= of_bits((uint64_t)(1023 - 1000) << 52); k += 1000; }
    return x * of_bits((uint64_t)(1023 + k) << 52);
}

static const double LN2_HI = 6.93147180369123816490e-01;   /* low bits zero: k * LN2_HI exact */
static const double LN2_LO = 1.90821492927058770002e-10;
static const double INV_LN2 = 1.44269504088896338700e+00;

double sd_exp(double x) {
    if (is_nan(x)) return x;
    if (x > 709.782712893384) return of_bits(0x7FF0000000000000ull);
    if (x < -745.1332191019412) return 0.0;
    double kd = floor(x * INV_LN2 + 0.5);
    int k = (int)kd;
    double r = (x - kd * LN2_HI) - kd * LN2_LO;
    /* Taylor to r^13 on |r| <= 0.35 */
    double p = 1.0 / 6227020800.0;
    static const double c[] = { 1.0 / 479001600.0, 1.0 / 39916800.0, 1.0 / 3628800.0,
                                1.0 / 362880.0, 1.0 / 40320.0, 1.0 / 5040.0, 1.0 / 720.0,
                                1.0 / 120.0, 1.0 / 24.0, 1.0 / 6.0, 0.5, 1.0, 1.0 };
    for (unsigned i = 0; i < sizeof(c) / sizeof(c[0]); i++) p = p * r + c[i];
    return scale2(p, k);
}

double sd_log(double x) {
    if (is_nan(x) || x < 0) return of_bits(0x7FF8000000000000ull);
    if (x == 0) return -of_bits(0x7FF0000000000000ull);
    if (x == of_bits(0x7FF0000000000000ull)) return x;
    int e = 0;
    if (x < 2.2250738585072014e-308) { x *= 18014398509481984.0; e = -54; }   /* subnormal: * 2^54 */
    uint64_t u = bits_of(x);
    e += (int)((u >> 52) & 0x7FF) - 1023;
    double m = of_bits((u & 0x000FFFFFFFFFFFFFull) | 0x3FF0000000000000ull);   /* [1, 2) */
    if (m > 1.4142135623730951) { m *= 0.5; e++; }
    double s = (m - 1.0) / (m + 1.0), s2 = s * s;
    /* 2 * (s + s^3/3 + ... + s^25/25) on |s| <= 0.172 */
    double p = 1.0 / 25.0;
    for (int k = 23; k >= 1; k -= 2) p = p * s2 + 1.0 / (double)k;
    double lm = 2.0 * s * p;
    return (double)e * LN2_HI + (lm + (double)e * LN2_LO);
}

double sd_pow(double x, double y) {
    if (y == 0) return 1.0;
    if (is_nan(x) || is_nan(y)) return of_bits(0x7FF8000000000000ull);
    if (x == 1.0) return 1.0;
    if (y == floor(y) && fabs(y) <= 2147483648.0) {
        /* integer powers by squaring: exact while the result fits 53 bits */
        uint64_t n = (uint64_t)fabs(y);
        double r = 1.0, b = x;
        for (int i = 0; i < 32 && n; i++) {
            if (n & 1u) r *= b;
            b *= b;
            n >>= 1;
        }
        return y < 0 ? 1.0 / r : r;
    }
    if (x < 0) return of_bits(0x7FF8000000000000ull);
    if (x == 0) return y > 0 ? 0.0 : of_bits(0x7FF0000000000000ull);
    return sd_exp(y * sd_log(x));
}

/* sin and cos of r, |r| <= pi/4: Taylor to r^17 / r^18 */
static double k_sin(double r) {
    double r2 = r * r;
    double p = 1.0 / 355687428096000.0;
    p = p * r2 - 1.0 / 1307674368000.0;
    p = p * r2 + 1.0 / 6227020800.0;
    p = p * r2 - 1.0 / 39916800.0;
    p = p * r2 + 1.0 / 362880.0;
    p = p * r2 - 1.0 / 5040.0;
    p = p * r2 + 1.0 / 120.0;
    p = p * r2 - 1.0 / 6.0;
    return r + r * r2 * p;
}
static double k_cos(double r) {
    double r2 = r * r;
    double p = -1.0 / 6402373705728000.0;
    p = p * r2 + 1.0 / 20922789888000.0;
    p = p * r2 - 1.0 / 87178291200.0;
    p = p * r2 + 1.0 / 479001600.0;
    p = p * r2 - 1.0 / 3628800.0;
    p = p * r2 + 1.0 / 40320.0;
    p = p * r2 - 1.0 / 720.0;
    p = p * r2 + 1.0 / 24.0;
    p = p * r2 - 0.5;
    return 1.0 + r2 * p;
}

/* x = n * pi/2 + r, |r| <= pi/4 (three-part pi/2, Cody and Waite). */
static int reduce(double x, double *r) {
    static const double TWO_OVER_PI = 6.36619772367581382433e-01;
    static const double P1 = 1.57079632673412561417e+00, P2 = 6.07710050630396597660e-11,
                        P3 = 2.02226624871116645580e-21;
    double n = floor(x * TWO_OVER_PI + 0.5);
    *r = ((x - n * P1) - n * P2) - n * P3;
    double q = n - 4.0 * floor(n / 4.0);   /* n mod 4, exact */
    return (int)q;
}

static double inf(void) { return of_bits(0x7FF0000000000000ull); }
static double nan_(void) { return of_bits(0x7FF8000000000000ull); }

double sd_sin(double x) {
    if (is_nan(x) || fabs(x) == inf()) return nan_();
    if (fabs(x) > 1e15) return nan_();   /* no meaningful phase left */
    double r;
    switch (reduce(x, &r)) {
    case 0: return k_sin(r);
    case 1: return k_cos(r);
    case 2: return -k_sin(r);
    default: return -k_cos(r);
    }
}

double sd_cos(double x) {
    if (is_nan(x) || fabs(x) == inf()) return nan_();
    if (fabs(x) > 1e15) return nan_();
    double r;
    switch (reduce(x, &r)) {
    case 0: return k_cos(r);
    case 1: return -k_sin(r);
    case 2: return -k_cos(r);
    default: return k_sin(r);
    }
}

double sd_tan(double x) {
    if (is_nan(x) || fabs(x) == inf() || fabs(x) > 1e15) return nan_();
    double r;
    int q = reduce(x, &r);
    double s = k_sin(r), c = k_cos(r);
    return (q & 1) ? -c / s : s / c;
}

static const double PI_2 = 1.57079632679489661923;
static const double PI_ = 3.14159265358979323846;

double sd_atan(double x) {
    if (is_nan(x)) return x;
    double a = fabs(x);
    bool inv = a > 1.0;
    if (inv) a = 1.0 / a;
    /* halve the angle twice: atan(a) = 2 atan(a / (1 + sqrt(1 + a^2))), then |t| <= 0.2 */
    double t = a / (1.0 + sqrt(1.0 + a * a));
    t = t / (1.0 + sqrt(1.0 + t * t));
    double t2 = t * t;
    /* t - t^3/3 + t^5/5 - ... - t^27/27, Horner in t^2 */
    double p = 0.0;
    for (int k = 13; k >= 0; k--) p = p * t2 + ((k & 1) ? -1.0 : 1.0) / (double)(2 * k + 1);
    double r = 4.0 * t * p;
    if (inv) r = PI_2 - r;
    return x < 0 ? -r : r;
}

double sd_atan2(double y, double x) {
    if (is_nan(x) || is_nan(y)) return nan_();
    if (x == 0) return y > 0 ? PI_2 : (y < 0 ? -PI_2 : 0.0);
    double a = sd_atan(y / x);
    if (x > 0) return a;
    return y >= 0 ? a + PI_ : a - PI_;
}

double sd_asin(double x) {
    if (is_nan(x) || x > 1.0 || x < -1.0) return nan_();
    return sd_atan2(x, sqrt((1.0 - x) * (1.0 + x)));
}

double sd_acos(double x) {
    if (is_nan(x) || x > 1.0 || x < -1.0) return nan_();
    return sd_atan2(sqrt((1.0 - x) * (1.0 + x)), x);
}

/* ---- numbers: 25, -1.5, 1e5, 0x58, 0b1010 ----
   Up to 19 significant digits and |exponent| <= 60 convert to the correctly rounded result (as strtod gives):
   the estimate is checked against its halfway points with exact integers (sd_exact). Longer forms round in a
   fixed way. */

/* Exact integers for the check: m < 2^64 times powers of 5 and 2, |e| <= 60: about 410 bits. */
#define BN_W 16u
#define SD_COLD __attribute__((noinline, cold))   /* rare (17 digits and more): small, off the fast path */
typedef struct { uint32_t w[BN_W]; unsigned n; } bn_t;

SD_COLD static void bn_mul(bn_t *a, uint32_t k)
{
    uint64_t c = 0;
    for (unsigned i = 0; i < a->n; i++) { c += (uint64_t)a->w[i] * k; a->w[i] = (uint32_t)c; c >>= 32; }
    if (c && a->n < BN_W) a->w[a->n++] = (uint32_t)c;
}

/* *a = v * 5^p5 * 2^p2 (p5, p2 >= 0) */
SD_COLD static void bn_set(bn_t *a, uint64_t v, int p5, int p2)
{
    a->w[0] = (uint32_t)v; a->w[1] = (uint32_t)(v >> 32); a->n = 2;
    while (p5 > 0) {
        uint32_t f = 1;
        for (int i = 0; i < 13 && p5 > 0; i++, p5--) f *= 5u;
        bn_mul(a, f);
    }
    for (; p2 >= 16; p2 -= 16) bn_mul(a, 65536u);
    bn_mul(a, 1u << p2);
}

/* The sign of m * 10^e - h * 2^f. */
SD_COLD static int bn_cmp(uint64_t m, int e, uint64_t h, int f)
{
    bn_t a, b;
    const int q = e < f ? e : f;
    bn_set(&a, m, e > 0 ? e : 0, e - q);
    bn_set(&b, h, e < 0 ? -e : 0, f - q);
    while (a.n && !a.w[a.n - 1]) a.n--;
    while (b.n && !b.w[b.n - 1]) b.n--;
    if (a.n != b.n) return a.n > b.n ? 1 : -1;
    for (unsigned i = a.n; i-- > 0; ) if (a.w[i] != b.w[i]) return a.w[i] > b.w[i] ? 1 : -1;
    return 0;
}

/* v (within a few ulps of m * 10^e, positive and normal) moved to the double nearest m * 10^e, ties to even. */
SD_COLD static double sd_exact(uint64_t m, int e, double v)
{
    for (int it = 0; it < 8; it++) {
        const uint64_t u = bits_of(v), ex = u >> 52;
        if (ex == 0 || ex >= 0x7FF) return v;
        const uint64_t mm = (u & 0xFFFFFFFFFFFFFull) | (1ull << 52);
        const int f = (int)ex - 1075 - 1;   /* the halfway points: (2 mm +- 1) * 2^f */
        const int hi = bn_cmp(m, e, 2u * mm + 1u, f);
        if (hi > 0 || (hi == 0 && (mm & 1u))) { v = of_bits(u + 1u); continue; }
        /* below: at a power of two the lower neighbour is half as far */
        const int lo = mm == (1ull << 52) && ex > 1 ? bn_cmp(m, e, 4u * mm - 1u, f - 1) : bn_cmp(m, e, 2u * mm - 1u, f);
        if (lo < 0 || (lo == 0 && (mm & 1u))) { v = of_bits(u - 1u); continue; }
        return v;
    }
    return v;
}

double sd_parse_number(const char *s, size_t n, size_t *used) {
    size_t i = 0;
    bool neg = false;
    *used = 0;
    if (i < n && s[i] == '-') { neg = true; i++; }
    if (i + 1 < n && s[i] == '0' && (s[i + 1] == 'x' || s[i + 1] == 'X' || s[i + 1] == 'b' || s[i + 1] == 'B')) {
        unsigned base = (s[i + 1] == 'x' || s[i + 1] == 'X') ? 16u : 2u;
        size_t j = i + 2;
        double v = 0;
        while (j < n) {
            char c = s[j];
            int d = -1;
            if (c >= '0' && c <= '9') d = c - '0';
            else if (base == 16 && c >= 'a' && c <= 'f') d = c - 'a' + 10;
            else if (base == 16 && c >= 'A' && c <= 'F') d = c - 'A' + 10;
            if (d < 0 || d >= (int)base) break;
            v = v * (double)base + (double)d;
            j++;
        }
        if (j == i + 2) return 0;
        *used = j;
        return neg ? -v : v;
    }
    uint64_t m = 0;
    int digits = 0, e10 = 0;
    bool any = false;
    while (i < n && s[i] >= '0' && s[i] <= '9') {
        any = true;
        if (digits < 19) { m = m * 10u + (uint64_t)(s[i] - '0'); if (m) digits++; }
        else e10++;
        i++;
    }
    if (i < n && s[i] == '.') {
        size_t j = i + 1;
        while (j < n && s[j] >= '0' && s[j] <= '9') {
            any = true;
            if (digits < 19) { m = m * 10u + (uint64_t)(s[j] - '0'); if (m) digits++; e10--; }
            j++;
        }
        if (j > i + 1 || any) i = j;
    }
    if (!any) return 0;
    if (i < n && (s[i] == 'e' || s[i] == 'E')) {
        size_t j = i + 1;
        bool eneg = false;
        if (j < n && (s[j] == '+' || s[j] == '-')) { eneg = s[j] == '-'; j++; }
        if (j < n && s[j] >= '0' && s[j] <= '9') {
            int ev = 0;
            while (j < n && s[j] >= '0' && s[j] <= '9') { if (ev < 100000) ev = ev * 10 + (s[j] - '0'); j++; }
            e10 += eneg ? -ev : ev;
            i = j;
        }
    }
    *used = i;
    static const double p10[] = { 1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11,
                                  1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22 };
    double v = (double)m;
    if (m == 0) v = 0;
    else if (e10 >= 0 && e10 <= 22 && m <= (1ull << 53)) v = v * p10[e10];
    else if (e10 < 0 && e10 >= -22 && m <= (1ull << 53)) v = v / p10[-e10];
    else {
        int e = e10;
        while (e > 22 && v != inf()) { v *= 1e22; e -= 22; }
        while (e < -22 && v != 0) { v /= 1e22; e += 22; }
        if (e > 22 || e < -22) e = 0;   /* already inf or 0 */
        v = e >= 0 ? v * p10[e] : v / p10[-e];
        if (e10 >= -60 && e10 <= 60) v = sd_exact(m, e10, v);   /* two roundings or more: check it */
    }
    return neg ? -v : v;
}

int64_t sd_to_i64(double v) {
    if (v != v) return 0;
    if (v >= 9223372036854775807.0) return INT64_MAX;
    if (v <= -9223372036854775808.0) return INT64_MIN;
    return (int64_t)v;   /* truncates toward zero */
}

/* ---- number formatting (templates) ---- */
typedef struct { char *o; size_t cap, n; } wbuf_t;
static void wch(wbuf_t *w, char c) { if (w->n < w->cap) w->o[w->n] = c; w->n++; }
static void wstr(wbuf_t *w, const char *s, size_t n) { for (size_t i = 0; i < n; i++) wch(w, s[i]); }

/* Decimal digits of u into d (reversed); returns the count. */
static unsigned udigits(uint64_t u, char *d) {
    unsigned n = 0;
    do { d[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    return n;
}

static const double P10[] = { 1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12,
                              1e13, 1e14, 1e15 };

/* body: the digits (and point) of |v| without sign; returns length.  From 1e18 on, the
   exponent form d.dddddde+NN (one fixed way on every platform). */
static size_t fixed_body(double a, unsigned prec, char *body, size_t cap) {
    char d[24];
    size_t n = 0;
    double sc = a * P10[prec];
    if (a < 1e18 && sc < 9.2e18) {
        uint64_t s = (uint64_t)llround(sc);
        uint64_t ip = s / (uint64_t)P10[prec], fp = s % (uint64_t)P10[prec];
        unsigned k = udigits(ip, d);
        for (unsigned i = 0; i < k && n < cap; i++) body[n++] = d[k - 1 - i];
        if (prec) {
            if (n < cap) body[n++] = '.';
            k = udigits(fp, d);
            for (unsigned i = k; i < prec && n < cap; i++) body[n++] = '0';
            for (unsigned i = 0; i < k && n < cap; i++) body[n++] = d[k - 1 - i];
        }
    } else {
        unsigned e = 0;
        while (a >= 10.0 && e < 400) { a /= 10.0; e++; }
        n = fixed_body(a, 6, body, cap > 8 ? cap - 6 : cap);
        if (n + 6 <= cap) {
            body[n++] = 'e'; body[n++] = '+';
            body[n++] = (char)('0' + e / 100); body[n++] = (char)('0' + e / 10 % 10); body[n++] = (char)('0' + e % 10);
        }
    }
    return n;
}

size_t sd_fmt_num(double v, uint8_t flags, uint8_t width, uint8_t prec, uint8_t conv, char *out,
                  size_t cap) {
    char body[64];
    size_t bn = 0;
    bool neg = false;
    if (v != v) {
        memcpy(body, "nan", 3); bn = 3;
    } else if (v == sd_inf() || v == -sd_inf()) {
        neg = v < 0;
        memcpy(body, "inf", 3); bn = 3;
    } else if (conv == SDC_D) {
        int64_t i = sd_to_i64(v);
        neg = i < 0;
        uint64_t u = neg ? (uint64_t)0 - (uint64_t)i : (uint64_t)i;
        char d[24];
        unsigned k = udigits(u, d);
        for (unsigned q = 0; q < k; q++) body[bn++] = d[k - 1 - q];
    } else if (conv == SDC_X || conv == SDC_XU) {
        uint64_t u = (uint64_t)sd_to_i64(v);
        const char *hx = conv == SDC_X ? "0123456789abcdef" : "0123456789ABCDEF";
        char d[20];
        unsigned k = 0;
        do { d[k++] = hx[u & 15u]; u >>= 4; } while (u);
        for (unsigned q = 0; q < k; q++) body[bn++] = d[k - 1 - q];
    } else if (conv == SDC_F) {
        neg = v < 0;
        bn = fixed_body(neg ? -v : v, (flags & SDF_PREC) ? (prec > 15 ? 15 : prec) : 6, body, sizeof(body));
    } else {
        /* default: a whole number as an integer, else up to 6 decimals without trailing zeros */
        neg = v < 0;
        double a = neg ? -v : v;
        if (a == floor(a) && a < 1e15) {
            bn = fixed_body(a, 0, body, sizeof(body));
        } else {
            bn = fixed_body(a, 6, body, sizeof(body));
            if (a < 1e18) {
                while (bn > 1 && body[bn - 1] == '0') bn--;
                if (bn > 1 && body[bn - 1] == '.') bn--;
            }
        }
        if (bn == 1 && body[0] == '0') neg = false;   /* -0.0000001 prints 0 */
    }
    wbuf_t w = { out, cap, 0 };
    char sign = neg ? '-' : ((flags & SDF_PLUS) ? '+' : 0);
    size_t len = bn + (sign ? 1u : 0u);
    size_t pad = width > len ? width - len : 0;
    if (!(flags & SDF_MINUS) && !(flags & SDF_ZERO)) for (size_t i = 0; i < pad; i++) wch(&w, ' ');
    if (sign) wch(&w, sign);
    if (!(flags & SDF_MINUS) && (flags & SDF_ZERO)) for (size_t i = 0; i < pad; i++) wch(&w, '0');
    wstr(&w, body, bn);
    if (flags & SDF_MINUS) for (size_t i = 0; i < pad; i++) wch(&w, ' ');
    return w.n > cap ? cap + 1 : w.n;
}
