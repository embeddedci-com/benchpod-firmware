#include "net_evict.h"

bool net_evict_idle(const net_evict_view_t *v, uint32_t now_ms, uint32_t min_idle_ms)
{
    if (!v->open || !v->json || v->busy) return false;
    if ((int32_t)(v->last_tx_ms - v->last_rx_ms) < 0) return false;   /* a request still unanswered */
    return now_ms - v->last_tx_ms >= min_idle_ms;
}

int net_evict_pick(const net_evict_view_t *v, int n, uint32_t now_ms, uint32_t min_idle_ms)
{
    int best = -1;
    uint32_t best_idle = 0;
    for (int i = 0; i < n; i++) {
        if (!v[i].tls || !net_evict_idle(&v[i], now_ms, min_idle_ms)) continue;
        uint32_t idle = now_ms - v[i].last_tx_ms;
        if (best < 0 || idle > best_idle) { best = i; best_idle = idle; }
    }
    return best;
}
