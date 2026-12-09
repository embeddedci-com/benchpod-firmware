/* shim_stdio.c: formatted output and number parsing for the freestanding WASM build of the sequence
 * code (seq_prep.c, bp_json.c). Exact: %g and %f print the decimal expansion of the double, rounded to
 * even, the same digits as a C library. shim_stdio_test.c compares it with the host libc.
 *
 * Supported: %s %c %d %i %u %x (with l, z and 0-padded width) and %.Ng %.Nf %g %f; %%. */
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#include "stdio_shim.h"

/* ---- the exact decimal digits of a double ---- */
#define NLIMB 100
#define LIMB  1000000000u

static void mul_small(uint32_t *a, int *n, uint32_t m)
{
    uint64_t c = 0;
    for (int i = 0; i < *n; i++) { uint64_t x = (uint64_t)a[i] * m + c; a[i] = (uint32_t)(x % LIMB); c = x / LIMB; }
    while (c) { a[(*n)++] = (uint32_t)(c % LIMB); c /= LIMB; }
}

/* v > 0 finite. digits[] (no leading zero, at most 800), count; v = 0.d1d2... x 10^exp10. */
static int exact_digits(double v, char *digits, int *exp10)
{
    union { double d; uint64_t u; } x = { v };
    int e2 = (int)((x.u >> 52) & 0x7FF);
    uint64_t m = x.u & 0xFFFFFFFFFFFFFull;
    if (e2) m |= 1ull << 52; else e2 = 1;
    e2 -= 1075;
    uint32_t a[NLIMB];
    int n = 0;
    for (uint64_t t = m; t; t /= LIMB) a[n++] = (uint32_t)(t % LIMB);
    int dec_shift = 0;
    if (e2 > 0) { for (; e2 >= 29; e2 -= 29) mul_small(a, &n, 1u << 29); if (e2) mul_small(a, &n, 1u << e2); }
    else if (e2 < 0) {
        int k = -e2;
        dec_shift = k;
        for (; k >= 13; k -= 13) mul_small(a, &n, 1220703125u);   /* 5^13 */
        uint32_t p5 = 1; for (; k > 0; k--) p5 *= 5u;
        if (p5 > 1) mul_small(a, &n, p5);
    }
    int nd = 0;
    char tmp[NLIMB * 9];
    for (int i = n - 1; i >= 0; i--) {
        uint32_t l = a[i];
        char d[9];
        for (int j = 8; j >= 0; j--) { d[j] = (char)('0' + l % 10u); l /= 10u; }
        for (int j = 0; j < 9; j++) tmp[nd++] = d[j];
    }
    int lead = 0;
    while (lead < nd - 1 && tmp[lead] == '0') lead++;
    nd -= lead;
    for (int i = 0; i < nd; i++) digits[i] = tmp[lead + i];
    *exp10 = nd - dec_shift;
    return nd;
}

/* Round the digit string to `keep` digits (half to even); keep may be <= 0. Returns the new count
   (0 when everything rounds away) and may bump *exp10. digits is rewritten. */
static int round_digits(char *digits, int nd, int keep, int *exp10)
{
    if (keep >= nd) return nd;
    if (keep < 0) return 0;
    int up = 0;
    if (digits[keep] > '5') up = 1;
    else if (digits[keep] == '5') {
        int rest = 0;
        for (int i = keep + 1; i < nd; i++) if (digits[i] != '0') { rest = 1; break; }
        up = rest ? 1 : (keep > 0 && ((digits[keep - 1] - '0') & 1));
    }
    nd = keep;
    if (up) {
        int i = nd - 1;
        while (i >= 0 && digits[i] == '9') { digits[i] = '0'; i--; }
        if (i >= 0) digits[i]++;
        else { /* 99.. -> 100..: one more digit in front */
            for (int j = nd; j > 0; j--) digits[j] = digits[j - 1];
            digits[0] = '1';
            (*exp10)++;
            nd++;
            if (keep == 0) nd = 1;
        }
    }
    return nd;
}

typedef struct { char *p; size_t n, len; } out_t;
static void put(out_t *o, char c) { if (o->len + 1 < o->n) o->p[o->len] = c; o->len++; }
static void puts_(out_t *o, const char *s, size_t n) { for (size_t i = 0; i < n; i++) put(o, s[i]); }

static void fmt_double(out_t *o, double v, int prec, char conv)
{
    if (v != v) { puts_(o, "nan", 3); return; }
    if (v < 0 || (v == 0 && 1.0 / v < 0)) { put(o, '-'); v = -v; }
    if (v > 1.7976931348623157e308) { puts_(o, "inf", 3); return; }
    char dg[900];
    int nd, e10;
    if (v == 0) { dg[0] = '0'; nd = 1; e10 = 1; } else nd = exact_digits(v, dg, &e10);
    if (conv == 'f') {
        if (prec < 0) prec = 6;
        const int zero = v == 0;
        nd = zero ? 0 : round_digits(dg, nd, e10 + prec, &e10);
        if (nd == 0) e10 = 0;
        /* integer part */
        if (e10 <= 0) put(o, '0');
        else for (int i = 0; i < e10; i++) put(o, i < nd ? dg[i] : '0');
        if (prec) {
            put(o, '.');
            for (int i = 0; i < prec; i++) { int k = e10 + i; put(o, (k >= 0 && k < nd) ? dg[k] : '0'); }
        }
        return;
    }
    if (prec < 0) prec = 6;
    if (prec == 0) prec = 1;
    if (v != 0) nd = round_digits(dg, nd, prec, &e10);
    const int x = v == 0 ? 0 : e10 - 1;
    while (nd > 1 && dg[nd - 1] == '0') nd--;       /* %g drops trailing zeros */
    if (x < -4 || x >= prec) {
        put(o, dg[0]);
        if (nd > 1) { put(o, '.'); for (int i = 1; i < nd; i++) put(o, dg[i]); }
        put(o, 'e'); put(o, x < 0 ? '-' : '+');
        int ax = x < 0 ? -x : x;
        if (ax >= 100) put(o, (char)('0' + ax / 100));
        put(o, (char)('0' + (ax / 10) % 10)); put(o, (char)('0' + ax % 10));
    } else if (x < 0) {
        put(o, '0'); put(o, '.');
        for (int i = 0; i < -x - 1; i++) put(o, '0');
        for (int i = 0; i < nd; i++) put(o, dg[i]);
    } else {
        for (int i = 0; i <= x; i++) put(o, i < nd ? dg[i] : '0');
        if (nd > x + 1) { put(o, '.'); for (int i = x + 1; i < nd; i++) put(o, dg[i]); }
    }
}

int sdw_vsnprintf(char *buf, size_t n, const char *f, va_list ap)
{
    out_t o = { buf, n, 0 };
    for (; *f; f++) {
        if (*f != '%') { put(&o, *f); continue; }
        f++;
        int zero = 0, width = 0, prec = -1, lng = 0;
        if (*f == '0') { zero = 1; f++; }
        while (*f >= '0' && *f <= '9') width = width * 10 + (*f++ - '0');
        if (*f == '.') { f++; prec = 0; while (*f >= '0' && *f <= '9') prec = prec * 10 + (*f++ - '0'); }
        while (*f == 'l' || *f == 'z') { lng = 1; f++; }
        switch (*f) {
        case 's': { const char *s = va_arg(ap, const char *); if (!s) s = "(null)"; size_t k = 0; while (s[k] && (prec < 0 || (int)k < prec)) k++; puts_(&o, s, k); break; }
        case 'c': put(&o, (char)va_arg(ap, int)); break;
        case 'd': case 'i': case 'u': case 'x': {
            uint64_t u; int neg = 0;
            if (*f == 'd' || *f == 'i') { int64_t v = lng ? va_arg(ap, long) : va_arg(ap, int); if (v < 0) { neg = 1; u = (uint64_t)0 - (uint64_t)v; } else u = (uint64_t)v; }
            else u = lng ? (uint64_t)va_arg(ap, unsigned long) : (uint64_t)va_arg(ap, unsigned);
            char t[24]; int k = 0; const unsigned b = *f == 'x' ? 16u : 10u;
            do { t[k++] = "0123456789abcdef"[u % b]; u /= b; } while (u);
            int len = k + neg;
            if (!zero) for (; len < width; len++) put(&o, ' ');
            if (neg) put(&o, '-');
            if (zero) for (; len < width; len++) put(&o, '0');
            while (k) put(&o, t[--k]);
            break;
        }
        case 'g': case 'f': fmt_double(&o, va_arg(ap, double), prec, *f); break;
        case '%': put(&o, '%'); break;
        default: put(&o, '%'); if (*f) put(&o, *f); else f--; break;
        }
    }
    if (n) buf[o.len < n ? o.len : n - 1] = '\0';
    return (int)o.len;
}

int sdw_snprintf(char *buf, size_t n, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = sdw_vsnprintf(buf, n, fmt, ap);
    va_end(ap);
    return r;
}

/* ---- parsing ---- */
unsigned long sdw_strtoul(const char *s, char **end, int base)
{
    const char *p = s;
    while (*p == ' ' || (*p >= '\t' && *p <= '\r')) p++;
    if (*p == '+') p++;
    if ((base == 0 || base == 16) && p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) { base = 16; p += 2; }
    else if (base == 0) base = p[0] == '0' ? 8 : 10;
    unsigned long v = 0;
    const char *d0 = p;
    for (;; p++) {
        int c = *p, k = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : 99;
        if (k >= base) break;
        v = v * (unsigned long)base + (unsigned long)k;
    }
    if (end) *end = (char *)(p == d0 ? s : p);
    return v;
}

long sdw_strtol(const char *s, char **end, int base)
{
    const char *p = s;
    while (*p == ' ' || (*p >= '\t' && *p <= '\r')) p++;
    int neg = *p == '-';
    if (*p == '-' || *p == '+') p++;
    char *e;
    unsigned long v = sdw_strtoul(p, &e, base);
    if (end) *end = e == p ? (char *)s : e;
    return neg ? -(long)v : (long)v;
}

double sdw_strtod(const char *s, char **end)
{
    const char *p = s;
    while (*p == ' ' || (*p >= '\t' && *p <= '\r')) p++;
    int neg = *p == '-';
    if (*p == '-' || *p == '+') p++;
    const char *d0 = p;
    uint64_t m = 0;
    int nd = 0, e10 = 0, any = 0;
    for (; *p >= '0' && *p <= '9'; p++) { any = 1; if (nd < 19) { m = m * 10 + (uint64_t)(*p - '0'); if (m) nd++; } else e10++; }
    if (*p == '.') {
        p++;
        for (; *p >= '0' && *p <= '9'; p++) { any = 1; if (nd < 19) { m = m * 10 + (uint64_t)(*p - '0'); if (m) nd++; e10--; } }
    }
    if (!any) { if (end) *end = (char *)s; return 0; }
    (void)d0;
    if (*p == 'e' || *p == 'E') {
        const char *q = p + 1;
        int en = 0, es = 1, ok = 0;
        if (*q == '-') { es = -1; q++; } else if (*q == '+') q++;
        for (; *q >= '0' && *q <= '9'; q++) { ok = 1; if (en < 10000) en = en * 10 + (*q - '0'); }
        if (ok) { e10 += es * en; p = q; }
    }
    if (end) *end = (char *)p;
    double v = (double)m;     /* exact up to 2^53; beyond that this is the nearest double of the first 19 digits */
    static const double p10[] = { 1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22 };
    if (e10 < 0) { int k = -e10; while (k > 22) { v /= 1e22; k -= 22; } v /= p10[k]; }
    else { int k = e10; while (k > 22) { v *= 1e22; k -= 22; } v *= p10[k]; }
    return neg ? -v : v;
}
