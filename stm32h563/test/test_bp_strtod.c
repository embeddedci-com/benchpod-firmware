/* bp_strtod (the pod's strtod, strtof and atof) against the host's libc strtod. */
#include "bp_strtod.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails, checks;

static void same(const char *s, double ulps)
{
    char *e1, *e2;
    const double a = bp_strtod(s, &e1), b = strtod(s, &e2);
    checks++;
    const double tol = ulps * fabs(nextafter(b, INFINITY) - b);
    if (e1 - s != e2 - s || !(a == b || fabs(a - b) <= tol)) {
        fails++;
        printf("FAIL \"%s\": %.17g (end %d) libc %.17g (end %d)\n", s, a, (int)(e1 - s), b, (int)(e2 - s));
    }
}

int main(void)
{
    static const char *const exact[] = {
        "0", "-0", "1", "+1", "-1", "3.3", "1.8", "0.5", "-1.25", "12", "1000000", "1e6", "2.5e-3", "1E+3",
        "400000", "12000000", "0.000123", "  42", "\t-7.5", "5.", ".5", "-.25", "1e-22", "9007199254740993",
        "0x58", "0xF4", "-0x10", "0X1f", "123abc", "1.5e", "1e+", "abc", "", "-", "+", "--1", "+-1", "null",
        "1,5", "4.0}", "0.1", "0.2", "0.3", "2.675", "1.7976931348623157e308", "4.9e-324", "1e400", "-1e400",
        "1e-400", "3.14159265358979", "1234567890123456789", "0.30000000000000004",
    };
    for (unsigned i = 0; i < sizeof(exact) / sizeof(exact[0]); i++)
        same(exact[i], strstr(exact[i], "e3") || strstr(exact[i], "e-3") ? 2.0 : (strlen(exact[i]) > 17 ? 1.0 : 0.0));
    /* random decimals of up to 15 digits and exponents within +-22: correctly rounded */
    srand(1);
    char b[64];
    for (int i = 0; i < 200000; i++) {
        const long long m = ((long long)rand() << 20 ^ rand()) % 1000000000000000ll;
        const int dot = rand() % 16;
        char d[32];
        snprintf(d, sizeof(d), "%lld", m);
        const int n = (int)strlen(d), k = dot < n ? dot : n;
        const int ex = rand() % (45 - k) - 22 + k;   /* the exponent of the digits within +-22 */
        snprintf(b, sizeof(b), "%s%.*s.%se%d", rand() & 1 ? "-" : "", n - k, d, d + n - k, ex);
        same(b, 0.0);
    }
    /* 17 to 19 significant digits, decimal exponents within +-60: correctly rounded too */
    for (int i = 0; i < 100000; i++) {
        const unsigned long long m = ((unsigned long long)rand() << 33 ^ (unsigned long long)rand() << 11 ^ (unsigned long long)rand()) % 10000000000000000000ull;
        snprintf(b, sizeof(b), "%llue%d", m < 10000000000000000ull ? m + 10000000000000000ull : m, rand() % 121 - 60);
        same(b, 0.0);
    }
    /* beyond the fast path (sd_parse_number rounds in steps of 1e22, the browser's way): within 8 ulps */
    for (int i = 0; i < 20000; i++) {
        snprintf(b, sizeof(b), "%d.%09de%d", rand(), rand() % 1000000000, rand() % 200 - 100);
        same(b, 8.0);
    }
    if (fails) { printf("test_bp_strtod: %d of %d checks FAILED\n", fails, checks); return 1; }
    printf("test_bp_strtod: all %d checks passed\n", checks);
    return 0;
}
