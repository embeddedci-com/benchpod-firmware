#ifndef NET_EVICT_H
#define NET_EVICT_H
/*
 * net_evict — which LAN connection to close when the pod needs its slot (docs/design/post-quantum.md).
 *
 * Clients keep their command connection open (like a test instrument's session), so live but idle
 * connections would hold the pod's few TLS sessions (LAN_TLS_MAX_SESSIONS, ~22 KB of heap each)
 * forever. When a TLS client finds them all taken, the pod closes the one idle the longest; and any
 * connection idle for NET_IDLE_CLOSE_MS is closed. Clients notice the close and dial again.
 *
 * Idle: a JSON (or not yet started) connection, no reply bytes waiting, no close pending, the reply
 * to its last request sent (a long command such as gpio_wait sends nothing for a while but is not
 * idle), and nothing received or sent for at least min_idle_ms. UART, DAP, SCPI, upload and other
 * raw modes are never closed this way. Pure logic: net_server.c fills the views.
 */
#include <stdbool.h>
#include <stdint.h>

#define NET_EVICT_MIN_IDLE_MS  2000u     /* a slot is taken from a connection quiet this long */
#define NET_IDLE_CLOSE_MS      120000u   /* and any idle connection is closed after this */

typedef struct {
    bool     open;          /* a client is on this slot */
    bool     tls;
    bool     json;          /* PROTO_JSON or PROTO_UNKNOWN: plain commands, no raw mode */
    bool     busy;          /* a close pending, or reply bytes waiting to go out */
    uint32_t last_rx_ms;    /* request bytes last arrived */
    uint32_t last_tx_ms;    /* reply bytes last went out (or the accept) */
} net_evict_view_t;

/* The idle connection to close for a new TLS client (only TLS ones), the one quiet the longest;
   -1 when none is idle for min_idle_ms. */
int net_evict_pick(const net_evict_view_t *v, int n, uint32_t now_ms, uint32_t min_idle_ms);

/* Whether connection v is idle for at least min_idle_ms (any kind of connection). */
bool net_evict_idle(const net_evict_view_t *v, uint32_t now_ms, uint32_t min_idle_ms);

#endif
