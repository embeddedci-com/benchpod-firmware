/* test_net_evict.c — which idle LAN connection the pod closes (src/net_evict.c). */
#include "net_evict.h"
#include <stdio.h>

static int failures;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, msg); failures++; } } while (0)

static net_evict_view_t conn(bool tls, bool json, uint32_t rx, uint32_t tx)
{
    net_evict_view_t v = { .open = true, .tls = tls, .json = json, .busy = false, .last_rx_ms = rx, .last_tx_ms = tx };
    return v;
}

int main(void)
{
    net_evict_view_t v[5] = {0};
    CHECK(net_evict_pick(v, 5, 10000, NET_EVICT_MIN_IDLE_MS) == -1, "no connections: nothing to close");

    v[0] = conn(true, true, 1000, 1100);    /* idle since 1100 */
    v[1] = conn(true, true, 2500, 2600);    /* idle since 2600 */
    v[2] = conn(true, false, 0, 0);         /* UART proxy: never */
    CHECK(net_evict_pick(v, 5, 6000, NET_EVICT_MIN_IDLE_MS) == 0, "the one idle the longest");
    CHECK(net_evict_pick(v, 5, 3200, NET_EVICT_MIN_IDLE_MS) == 0, "only the one quiet for 2 s");
    CHECK(net_evict_pick(v, 5, 2900, NET_EVICT_MIN_IDLE_MS) == -1, "none quiet for 2 s yet");

    v[0].last_rx_ms = 5500;                 /* a request arrived, its reply not sent (gpio_wait) */
    CHECK(net_evict_pick(v, 5, 20000, NET_EVICT_MIN_IDLE_MS) == 1, "an unanswered request is not idle");
    v[1].busy = true;                       /* reply bytes waiting */
    CHECK(net_evict_pick(v, 5, 20000, NET_EVICT_MIN_IDLE_MS) == -1, "busy is not idle");

    v[3] = conn(false, true, 100, 200);     /* plaintext: idle, but not a TLS slot */
    CHECK(net_evict_pick(v, 5, 20000, NET_EVICT_MIN_IDLE_MS) == -1, "a TLS client takes a TLS slot only");
    CHECK(net_evict_idle(&v[3], 200 + NET_IDLE_CLOSE_MS, NET_IDLE_CLOSE_MS), "plaintext idle 120 s: closed");
    CHECK(!net_evict_idle(&v[3], 199 + NET_IDLE_CLOSE_MS, NET_IDLE_CLOSE_MS), "not before 120 s");
    CHECK(!net_evict_idle(&v[2], 1000000, NET_IDLE_CLOSE_MS), "a raw mode is never closed for idling");

    v[4] = conn(true, true, 0xFFFFF000u, 0xFFFFF100u);   /* tick wrap */
    CHECK(net_evict_idle(&v[4], 0x00000900u, NET_EVICT_MIN_IDLE_MS), "idle across the tick wrap");

    if (failures) { printf("test_net_evict: %d FAILED\n", failures); return 1; }
    puts("test_net_evict: PASS");
    return 0;
}
