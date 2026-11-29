/*
 * test_cloud_backoff.c: the jittered cloud reconnect wait (src/cloud_backoff.c).
 *
 * Every wait stays in [base, cap], grows from the previous one by at most 3x, and different
 * random values give different waits (no shared retry grid across pods).
 */
#include "cloud_backoff.h"

#include <stdio.h>
#include <stdlib.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

#define BASE 2000u
#define CAP  30000u

static uint32_t lcg(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s; }

static void test_bounds(void) {
    uint32_t seed = 1;
    for (int pod = 0; pod < 200; pod++) {
        uint32_t prev = BASE;
        for (int i = 0; i < 50; i++) {
            uint32_t d = cloud_backoff_next(prev, BASE, CAP, lcg(&seed));
            CHECK(d >= BASE);
            CHECK(d <= CAP);
            CHECK(d <= prev * 3u);
            prev = d;
        }
    }
}

static void test_extremes(void) {
    /* rnd 0 gives base, the largest rnd reaches the top of the range. */
    CHECK(cloud_backoff_next(BASE, BASE, CAP, 0) == BASE);
    CHECK(cloud_backoff_next(BASE, BASE, CAP, 4000u) == 3u * BASE);
    CHECK(cloud_backoff_next(CAP, BASE, CAP, 0xFFFFFFFFu) <= CAP);
    CHECK(cloud_backoff_next(CAP, BASE, CAP, 28000u) == CAP);
    /* No overflow on a huge previous wait; a bad prev below base acts as base. */
    CHECK(cloud_backoff_next(0xFFFFFFFFu, BASE, CAP, 123u) <= CAP);
    CHECK(cloud_backoff_next(0, BASE, CAP, 4000u) == 3u * BASE);
    /* A cap below base never waits less than base. */
    CHECK(cloud_backoff_next(BASE, BASE, 1000u, 99u) == BASE);
}

static void test_spread(void) {
    /* Pods that dropped together: their first waits spread over the range, not one value. */
    uint32_t seed = 7, lo = 0xFFFFFFFFu, hi = 0;
    for (int pod = 0; pod < 100; pod++) {
        uint32_t d = cloud_backoff_next(BASE, BASE, CAP, lcg(&seed));
        if (d < lo) lo = d;
        if (d > hi) hi = d;
    }
    CHECK(hi - lo > 3000u);
    /* Repeated failures reach the cap region. */
    uint32_t prev = BASE, top = 0;
    seed = 3;
    for (int i = 0; i < 40; i++) {
        prev = cloud_backoff_next(prev, BASE, CAP, lcg(&seed));
        if (prev > top) top = prev;
    }
    CHECK(top > CAP / 2);
}

int main(void) {
    test_bounds();
    test_extremes();
    test_spread();
    if (failures) { printf("test_cloud_backoff: %d failure(s)\n", failures); return 1; }
    printf("test_cloud_backoff: all passed\n");
    return 0;
}
