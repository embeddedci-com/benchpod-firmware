/* Host tests for src/bp_scan.c. */
#include "bp_scan.h"

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

int main(void)
{
    unsigned v[3] = { 9, 9, 9 };
    const char *e = bp_scan_dotted("1.20.255", 3, v);
    CHECK(e && *e == '\0' && v[0] == 1 && v[1] == 20 && v[2] == 255);
    e = bp_scan_dotted("1.0-rc", 2, v);
    CHECK(e && !strcmp(e, "-rc") && v[0] == 1 && v[1] == 0);
    CHECK(!bp_scan_dotted("1.2", 3, v) && !bp_scan_dotted("1.256", 2, v) && !bp_scan_dotted("1..2", 2, v));
    CHECK(!bp_scan_dotted("", 1, v) && !bp_scan_dotted("x", 1, v) && !bp_scan_dotted("-1.2", 2, v) && !bp_scan_dotted(NULL, 1, v));
    CHECK(!bp_scan_dotted("99999999999999999999.1", 2, v));

    char a[6], b[16];
    const char *p = bp_scan_word("  abcdefgh stm32\t4003000\n", a, sizeof(a));
    CHECK(!strcmp(a, "abcde"));            /* cut, and the rest of the word is skipped */
    p = bp_scan_word(p, b, sizeof(b));
    CHECK(!strcmp(b, "stm32"));
    p = bp_scan_word(p, b, sizeof(b));
    CHECK(!strcmp(b, "4003000"));
    p = bp_scan_word(p, b, sizeof(b));
    CHECK(b[0] == '\0' && *p == '\0');
    if (failures) { printf("FAIL test_bp_scan: %d failure(s)\n", failures); return 1; }
    printf("PASS test_bp_scan\n");
    return 0;
}
