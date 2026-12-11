/* shim_stdio_test.c: libc/shim_stdio.c against the host libc: %g, %f, integers and the parsers. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libc/stdio_shim.h"

#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)
static int fails, cases;

static void one(const char *fmt, double v)
{
    char a[400], b[400];
    snprintf(a, sizeof(a), fmt, v);
    sdw_snprintf(b, sizeof(b), fmt, v);
    cases++;
    CHECK(!strcmp(a, b), "%s of %.17g: libc '%s' shim '%s'", fmt, v, a, b);
}

int main(void)
{
    static const double vs[] = { 0, 1, -1, 0.5, 0.1, 0.2, 0.30000000000000004, 3.3, 100, 1e-5, 1.5e-5, 123456789012345.0, 1e15, 1e16,
        0.000123456789, 999999999999.5, 0.00001, 2.5, 3.5, 1e21, 1e-300, 1.7976931348623157e308, 5e-324, 4.35, 0.001, 1000000, 12345678.9,
        -0.0001234, 0.9999999999995, 9.9999999999995, 99999.99999999999, 1.0 / 3.0, 2.0 / 3.0, 250000000.0, 1e9, 4.5, 0.5e-4 };
    static const char *const fm[] = { "%.12g", "%.6g", "%.17g", "%.0f", "%g", "%.3f", "%f", "%.1f", "%.10g" };
    for (unsigned i = 0; i < sizeof(vs) / sizeof(vs[0]); i++)
        for (unsigned j = 0; j < sizeof(fm) / sizeof(fm[0]); j++) one(fm[j], vs[i]);
    /* a sweep of pseudo random doubles */
    uint64_t x = 88172645463325252ull;
    for (int i = 0; i < 20000; i++) {
        x ^= x << 13; x ^= x >> 7; x ^= x << 17;
        double v;
        const uint64_t bits = (x & 0x800FFFFFFFFFFFFFull) | ((uint64_t)(1023 - 40 + (x >> 52) % 100) << 52);
        memcpy(&v, &bits, 8);
        one("%.12g", v); one("%.17g", v); one("%.0f", v / 1e5);
    }
    char a[64], b[64];
    snprintf(a, sizeof(a), "%s|%c|%d|%u|%ld|%lu|%04x|%%|%zu", "ab", 'z', -42, 42u, -7L, 7UL, 0xAB, (size_t)5);
    sdw_snprintf(b, sizeof(b), "%s|%c|%d|%u|%ld|%lu|%04x|%%|%zu", "ab", 'z', -42, 42u, -7L, 7UL, 0xAB, (size_t)5);
    CHECK(!strcmp(a, b), "ints: '%s' vs '%s'", a, b);
    sdw_snprintf(b, 5, "%s", "abcdefgh");
    CHECK(!strcmp(b, "abcd"), "truncation '%s'", b);
    CHECK(sdw_snprintf(b, 5, "%s", "abcdefgh") == 8, "length of the full text");
    static const char *const nums[] = { "0", "3.3", "0.002", "-12.5", "1e3", "2.5e-3", "100", "0.1", "1234567.125", "5e-324x" };
    for (unsigned i = 0; i < sizeof(nums) / sizeof(nums[0]); i++) {
        char *e1, *e2;
        double p = strtod(nums[i], &e1), q = sdw_strtod(nums[i], &e2);
        cases++;
        CHECK(p == q && e1 - nums[i] == e2 - nums[i], "strtod %s: %.17g vs %.17g", nums[i], p, q);
    }
    /* 17 significant digits (how a host writes a double back, repr and %.17g), and 18 to 19 digits: the correctly
       rounded double, as libc's (the pod's strtod is the same code); 1e-37 to 1e37, decimal exponents within +-60 */
    for (int i = 0; i < 200000; i++) {
        x ^= x << 13; x ^= x >> 7; x ^= x << 17;
        double v;
        const uint64_t bits = (x & 0x800FFFFFFFFFFFFFull) | ((uint64_t)(1023 - 125 + (x >> 52) % 250) << 52);
        memcpy(&v, &bits, 8);
        char t[48];
        snprintf(t, sizeof(t), i % 3 == 0 ? "%.16e" : i % 3 == 1 ? "%.17g" : "%.18e", v);
        char *e1, *e2;
        const double p = strtod(t, &e1), q = sdw_strtod(t, &e2);
        cases++;
        CHECK(p == q && e1 - t == e2 - t, "strtod %s: %.17g vs %.17g", t, p, q);
        if (fails > 20) break;
    }
    CHECK(sdw_strtol("  -42x", NULL, 10) == -42 && sdw_strtol("0x1F", NULL, 0) == 31 && sdw_strtoul("77", NULL, 10) == 77, "strtol");
    printf("%s: shim stdio, %d case(s), %d failure(s)\n", fails ? "FAIL" : "PASS", cases, fails);
    return fails != 0;
}
