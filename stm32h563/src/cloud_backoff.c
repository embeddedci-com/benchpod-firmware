#include "cloud_backoff.h"

uint32_t cloud_backoff_next(uint32_t prev_ms, uint32_t base_ms, uint32_t cap_ms, uint32_t rnd) {
    if (cap_ms < base_ms) cap_ms = base_ms;
    if (prev_ms < base_ms) prev_ms = base_ms;
    uint64_t hi = (uint64_t)prev_ms * 3u;
    if (hi > cap_ms) hi = cap_ms;
    uint32_t span = (uint32_t)hi - base_ms;          /* hi >= base */
    return base_ms + (uint32_t)(rnd % ((uint64_t)span + 1u));
}
