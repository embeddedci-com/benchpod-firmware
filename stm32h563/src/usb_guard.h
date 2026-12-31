#ifndef USB_GUARD_H
#define USB_GUARD_H

#include <stdbool.h>
#include <stdint.h>

/*
 * usb_guard: when to enumerate on USB again because the USB hardware lost an endpoint's state (an
 * ESD hit): the USB stack armed a transfer, and the endpoint does not take part in it (its STAT
 * bits are not VALID). Nothing ends that by itself; the console or the network adapter stays dead
 * while the pod runs on. A computer that just does not read is no such case: its endpoint stays
 * VALID. Decision only, so it runs in the host tests; usb_device.c looks at the endpoints.
 */
#define USB_GUARD_BAD_MS   1000u             /* seen at every look for this long: not a transfer's end */
#define USB_GUARD_GAP_MS   30000u            /* between two attempts */
#define USB_GUARD_MAX      6u                /* attempts, until USB_GUARD_CLEAR_MS after the last */
#define USB_GUARD_CLEAR_MS (60u * 60u * 1000u)

typedef struct {
    bool     bad;
    uint32_t bad_since, looks;
    uint32_t last, n;                        /* the attempts: the last one's time, how many */
} usb_guard_t;

/* One look. bad: an armed endpoint is not VALID. True: enumerate again now. */
static inline bool usb_guard_poll(usb_guard_t *g, uint32_t now, bool bad) {
    if (!bad) { g->bad = false; return false; }
    if (!g->bad) { g->bad = true; g->bad_since = now; g->looks = 0; }
    g->looks++;
    /* Many looks as well: one after a long pause of the task says nothing about the time between. */
    if (now - g->bad_since < USB_GUARD_BAD_MS || g->looks < USB_GUARD_BAD_MS / 10u) return false;
    if (g->n && now - g->last >= USB_GUARD_CLEAR_MS) g->n = 0;
    if (g->n && (now - g->last < USB_GUARD_GAP_MS || g->n >= USB_GUARD_MAX)) return false;
    g->n++;
    g->last = now;
    g->bad = false;
    return true;
}

#endif /* USB_GUARD_H */
