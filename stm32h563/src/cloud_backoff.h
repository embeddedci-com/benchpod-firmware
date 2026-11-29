#ifndef CLOUD_BACKOFF_H
#define CLOUD_BACKOFF_H

/*
 * cloud_backoff: the wait before the next cloud reconnect attempt.
 *
 * Decorrelated jitter: each wait is random in [base, min(cap, 3 * previous wait)]. Pods that
 * lose the server at the same moment (a server restart, a site power cut) spread their retries
 * instead of all reconnecting on the same 2/4/8/16/30 s grid. The wait never drops below base,
 * so a server that closes at once still cannot make the pod handshake in a tight loop.
 */

#include <stdint.h>

/* prev_ms: the previous wait (base after a reset). rnd: a random 32-bit value. */
uint32_t cloud_backoff_next(uint32_t prev_ms, uint32_t base_ms, uint32_t cap_ms, uint32_t rnd);

#endif /* CLOUD_BACKOFF_H */
