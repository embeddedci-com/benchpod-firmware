/* test_usb_guard.c: when a dead USB endpoint makes the pod enumerate again (src/usb_guard.h). */
#include "../src/usb_guard.h"

#include <stdio.h>

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __func__, __LINE__, #c); failures++; } } while (0)

/* Look every ms from t0 on for ms; good_every: one good look in so many (0: none). */
static int run(usb_guard_t *g, uint32_t t0, uint32_t ms, uint32_t good_every, uint32_t *first) {
    int n = 0;
    for (uint32_t i = 0; i < ms; i++) {
        const bool good = good_every && i % good_every == 0;
        if (usb_guard_poll(g, t0 + i, good ? USB_LOOK_OK : USB_LOOK_DEAD) && n++ == 0 && first) *first = i;
    }
    return n;
}

/* A hit every 5 s, 100 times: dead, 400 ms to the reattach, 1.5 s off the bus, then working or not. */
static int hits(usb_guard_t *g, bool helps, uint32_t *slowest) {
    int n = 0;
    uint32_t t = 0;
    for (int hit = 0; hit < 100; hit++) {
        const uint32_t t0 = t;
        while (t - t0 < 60000u && !usb_guard_poll(g, t, USB_LOOK_DEAD)) t++;
        if (t - t0 >= 60000u) continue;
        n++;
        if (t - t0 > *slowest) *slowest = t - t0;
        for (uint32_t i = 0; i < 1900u; i++) (void)usb_guard_poll(g, t++, USB_LOOK_OFF);
        if (helps)   /* working, with traffic: some looks fall between two packets */
            for (uint32_t i = 0; i < 2100u; i++) (void)usb_guard_poll(g, t++, i % 7u ? USB_LOOK_OK : USB_LOOK_DEAD);
    }
    return n;
}

int main(void) {
    usb_guard_t g = {0};
    uint32_t first = 0;
    CHECK(run(&g, 0, 100000, 1, NULL) == 0);                  /* healthy */
    CHECK(run(&g, 100000, 100000, 900, NULL) == 0);           /* busy: it looks bad between packets */

    g = (usb_guard_t){0};
    CHECK(run(&g, 0xFFFFFF00u, 5000, 0, &first) == 1);        /* dead, over the clock's wrap: once */
    CHECK(first == USB_GUARD_BAD_MS);

    g = (usb_guard_t){0};
    CHECK(run(&g, 0, 60u * 60u * 1000u, 0, NULL) == (int)USB_GUARD_MAX);    /* never helps: bounded */
    CHECK(g.last - 0u >= (USB_GUARD_MAX - 1u) * USB_GUARD_GAP_MS);
    CHECK(run(&g, g.last + USB_GUARD_CLEAR_MS, 5000, 0, NULL) == 1);        /* and again much later */

    uint32_t slowest = 0;                                     /* many hits: each one gets its attempt at once */
    g = (usb_guard_t){0};
    CHECK(hits(&g, true, &slowest) == 100 && slowest == USB_GUARD_BAD_MS);
    slowest = 0;                                              /* it comes back dead: that is no success */
    g = (usb_guard_t){0};
    CHECK(hits(&g, false, &slowest) <= 2 * (int)USB_GUARD_MAX);

    g = (usb_guard_t){0};                                     /* the task slept: two looks are no proof */
    CHECK(!usb_guard_poll(&g, 1000, USB_LOOK_DEAD));
    CHECK(!usb_guard_poll(&g, 9000, USB_LOOK_DEAD));

    printf("usb_guard: %s\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
