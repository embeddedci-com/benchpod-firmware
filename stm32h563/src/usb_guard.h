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
#define USB_GUARD_OK_MS    2000u             /* working this long: the last attempt helped */
#define USB_GUARD_GAP_MS   5000u             /* between two attempts that did not help */
#define USB_GUARD_MAX      6u                /* of those, until USB_GUARD_CLEAR_MS after the last */
#define USB_GUARD_CLEAR_MS (60u * 60u * 1000u)

typedef enum {
    USB_LOOK_OFF,    /* not enumerated, suspended, or about to enumerate again: says nothing */
    USB_LOOK_OK,
    USB_LOOK_DEAD,   /* an armed endpoint is not VALID (for an instant also at a packet's end) */
} usb_look_t;

typedef struct {
    bool     bad, ok;
    uint32_t bad_since, looks, ok_since;
    uint32_t last, n;                        /* attempts that did not help (yet): the last one's time, how many */
} usb_guard_t;

/* One look. True: enumerate again now. */
static inline bool usb_guard_poll(usb_guard_t *g, uint32_t now, usb_look_t look) {
    if (look != USB_LOOK_DEAD) {
        g->bad = false;
        if (look == USB_LOOK_OFF) { g->ok = false; return false; }
        if (!g->ok) { g->ok = true; g->ok_since = now; }
        /* An endpoint that is still dead shows as soon as the computer enumerated the pod: the
           console's receive transfer is armed all the time. So the next hit starts afresh. */
        if (now - g->ok_since >= USB_GUARD_OK_MS) g->n = 0;
        return false;
    }
    if (!g->bad) { g->bad = true; g->bad_since = now; g->looks = 0; }
    g->looks++;
    /* Many looks as well: one after a long pause of the task says nothing about the time between. */
    if (now - g->bad_since < USB_GUARD_BAD_MS || g->looks < USB_GUARD_BAD_MS / 10u) return false;
    g->ok = false;
    if (g->n && now - g->last >= USB_GUARD_CLEAR_MS) g->n = 0;
    if (g->n && (now - g->last < USB_GUARD_GAP_MS || g->n >= USB_GUARD_MAX)) return false;
    g->n++;
    g->last = now;
    g->bad = false;
    return true;
}

#endif /* USB_GUARD_H */
