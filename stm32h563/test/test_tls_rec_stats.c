/* Host unit test for the received TLS record size telemetry (tls_rec_stats.h). */
#include "tls_rec_stats.h"

#include <stdio.h>

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

int main(void)
{
    tls_rec_stats_t s = {0, 0};
    CHECK(s.peak == 0 && s.over_small == 0);

    tls_rec_note(&s, 1000);
    CHECK(s.peak == 1000 && s.over_small == 0);

    /* Exactly 4096 fits a 4 KB buffer: not counted. */
    tls_rec_note(&s, 4096);
    CHECK(s.peak == 4096 && s.over_small == 0);

    tls_rec_note(&s, 4097);
    CHECK(s.peak == 4097 && s.over_small == 1);

    tls_rec_note(&s, 16384);
    CHECK(s.peak == 16384 && s.over_small == 2);

    /* A smaller record later changes neither the peak nor the count of big ones. */
    tls_rec_note(&s, 1000);
    CHECK(s.peak == 16384 && s.over_small == 2);

    printf(fails ? "test_tls_rec_stats: %d FAILED\n" : "test_tls_rec_stats: all passed\n", fails);
    return fails ? 1 : 0;
}
