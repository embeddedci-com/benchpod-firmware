/* Host unit test for log_keep.c: the uptime in front of each line, the pages of the `log` command for
 * this boot and for the one that crashed, and what a clean reboot drops. */
#include "log_keep.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static uint32_t s_ms;
uint32_t HAL_GetTick(void) { return s_ms; }

static void add(const char *s) { log_keep_add(s, strlen(s)); }

int main(void)
{
    char out[256];
    uint32_t from = 0, end = 7;
    add("before boot\n");                                  /* ignored */
    log_keep_boot(false);
    CHECK(log_keep_read(false, &from, &end, out, sizeof(out)) == 0 && end == 0 && from == 0);

    s_ms = 950;
    add("[boot] up\n");
    s_ms = 12345;
    add("[i2c] scan:"); add(" 0x20"); add(""); add("\n");    /* one line in pieces: one time */
    s_ms = 4294967295u;
    add("[net] late\n");
    static const char want[] = "0.9 [boot] up\n12.3 [i2c] scan: 0x20\n4294967.2 [net] late\n";
    size_t n = log_keep_read(false, &from, &end, out, sizeof(out));
    CHECK(n == strlen(want) && strcmp(out, want) == 0 && from == 0 && end == n);
    from = end;
    CHECK(log_keep_read(false, &from, &end, out, sizeof(out)) == 0 && from == end);
    from = 5;
    CHECK(log_keep_read(true, &from, &end, out, sizeof(out)) == 0 && from == 0 && end == 0 && out[0] == '\0');

    log_keep_seal();                                       /* a crash: the same RAM, the next boot */
    log_keep_boot(true);
    from = 0;
    n = log_keep_read(true, &from, &end, out, sizeof(out));
    CHECK(n == strlen(want) && strcmp(out, want) == 0 && end == n);
    CHECK(log_keep_prev() != NULL);
    log_keep_boot(false);                                  /* then a clean reboot: dropped */
    from = 0;
    CHECK(log_keep_read(true, &from, &end, out, sizeof(out)) == 0 && log_keep_prev() == NULL);
    printf(fails ? "test_log_keep: %d FAILED\n" : "test_log_keep: all passed\n", fails);
    return fails ? 1 : 0;
}
