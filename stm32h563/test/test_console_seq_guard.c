/* test_console_seq_guard.c: the USB console's guard while a sequence runs (review M2): commands that
   change state are refused, the ones that read answer, the word is the command's first word. */
#include "console_seq_guard.h"

#include <stdio.h>
#include <string.h>

static int g_fail, g_n;
#define CHECK(c, ...) do { g_n++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    char w[16];
    static const char *const refused[] = { "dac 1000", "power-on", "wifi-set \"x\" \"y\"", "reboot", "  flash-esp32", "gpio 3 1", 0 };
    for (const char *const *c = refused; *c; c++) CHECK(console_seq_refused(*c, w, sizeof(w)), "not refused: %s", *c);
    static const char *const ok[] = { "status", "  help", "ping", "identity", "uid", "wifi-show", "lan-clients", "log 50", "", "   ", 0 };
    for (const char *const *c = ok; *c; c++) CHECK(!console_seq_refused(*c, w, sizeof(w)), "refused: '%s'", *c);
    CHECK(console_seq_refused("  dac 1000", w, sizeof(w)) && !strcmp(w, "dac"), "word %s", w);
    CHECK(console_seq_refused("status-but-longer-than-the-buffer x", w, sizeof(w)) && strlen(w) == sizeof(w) - 1u, "cut word %s", w);
    CHECK(console_seq_refused("statusx", w, sizeof(w)), "a prefix of a read command is not a read command");
    CHECK(!console_seq_refused("status\r\n", w, sizeof(w)), "a line end after the word");
    printf("test_console_seq_guard: %s (%d checks)\n", g_fail ? "FAILED" : "all checks passed", g_n);
    return g_fail != 0;
}
