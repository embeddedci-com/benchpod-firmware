/* test_lan_tls_load.c: when the pod may replace its stored LAN certificate (src/lan_tls_load.h). */
#include "../src/lan_tls_load.h"
#include <stdio.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void)
{
    /* Only with nothing to lose: no record, or a damaged one. */
    CHECK(lan_load_next(true, false, false, false) == LAN_LOAD_GENERATE);
    CHECK(lan_load_next(true, true, false, false) == LAN_LOAD_GENERATE);
    /* An intact record that cannot be used (memory, or a fault in the firmware) is kept. */
    CHECK(lan_load_next(true, true, true, false) == LAN_LOAD_RETRY);
    CHECK(lan_load_next(true, true, true, true) == LAN_LOAD_USED);
    /* Without memory to read it we know nothing, whatever else is said. */
    for (int i = 0; i < 8; i++) CHECK(lan_load_next(false, i & 1, i & 2, i & 4) == LAN_LOAD_RETRY);

    CHECK(lan_load_delay_ms(0) == 5000u && lan_load_delay_ms(1) == 10000u && lan_load_delay_ms(5) == 160000u);
    CHECK(lan_load_delay_ms(6) == 300000u && lan_load_delay_ms(1000000u) == 300000u);
    printf(fails ? "test_lan_tls_load: %d FAILED\n" : "test_lan_tls_load: all passed\n", fails);
    return fails ? 1 : 0;
}
