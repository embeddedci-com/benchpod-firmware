/*
 * recovery.c — the recovery ladder's decisions (recovery.h). Pure: no hardware, no clock.
 */
#include "recovery.h"

#include <string.h>

/* The power-cycle step is the EMC test build's (and the host tests'): release firmware runs only the
   idle iCE40 check, which never restarts the pod, and its flash has no room for unused steps. */
#if defined(BENCHPOD_EMI_TEST) || !defined(STM32H563xx)
#define HAVE_POWER_CYCLE 1
#else
#define HAVE_POWER_CYCLE 0
#endif

void recovery_init(recovery_t *r, uint32_t now_ms) {
    memset(r, 0, sizeof(*r));
    r->healthy_since_ms = now_ms;
}

static uint32_t in_last_hour(const uint32_t *ring, uint32_t size, uint32_t n, uint32_t now_ms) {
    uint32_t c = 0;
    const uint32_t have = n < size ? n : size;
    for (uint32_t i = 0; i < have; i++)
        if (now_ms - ring[i] < RECOVERY_HOUR_MS) c++;
    return c;
}

static bool reload_allowed(const recovery_t *r, uint32_t now_ms) {
    return in_last_hour(r->reload_times, RECOVERY_RELOADS_PER_HOUR, r->reload_n, now_ms) < RECOVERY_RELOADS_PER_HOUR;
}

/* The waits, shorter for an iCE40 that is not configured. */
static uint32_t first_wait(const recovery_t *r) { return r->unconfigured ? RECOVERY_DEAD_MS : RECOVERY_FAIL_MS; }
static uint32_t gap(const recovery_t *r) { return r->unconfigured ? RECOVERY_DEAD_MS : RECOVERY_RELOAD_GAP_MS; }

static bool more_reloads(const recovery_t *r, uint32_t now_ms) {
    const bool one = r->unconfigured || (HAVE_POWER_CYCLE && r->power_cycle);
    return r->episode_reloads < (one ? 1u : RECOVERY_RELOADS_PER_EPISODE) && reload_allowed(r, now_ms);
}

/* The reset's turn: the episode's reloads are done (or none is allowed now), and the last step
   was a gap ago (with no reload, failing that much longer). */
static bool reset_due(const recovery_t *r, uint32_t now_ms, uint32_t fail_ms) {
    if (r->episode_reloads == 0) return fail_ms >= first_wait(r) + gap(r);
    return now_ms - r->last_reload_ms >= gap(r);
}

recovery_action_t recovery_poll(recovery_t *r, uint32_t now_ms, uint32_t fail_ms,
                                uint32_t link_down_ms, uint32_t *resets) {
    if (fail_ms == 0) {
        if (!r->healthy_valid) {
            r->healthy_valid = true;
            r->healthy_since_ms = now_ms;
            r->episode_reloads = 0;
            r->limit_noted = false;
        }
        if (now_ms - r->healthy_since_ms >= RECOVERY_RELOAD_OK_MS) r->reload_n = 0;
        if (r->worked && now_ms - r->healthy_since_ms >= RECOVERY_HEALTHY_MS) *resets = 0;
    } else if (fail_ms >= RECOVERY_BLIP_MS) {
        r->healthy_valid = false;
    }

    const bool power_next = HAVE_POWER_CYCLE && r->power_cycle && *resets == RECOVERY_RESETS_MAX - 1u;
    if (power_next && !r->worked &&   /* the reset did not help */
        fail_ms >= (r->unconfigured ? RECOVERY_DEAD_MS : RECOVERY_RESET_FAIL_MS)) return RECOVERY_POWER_CYCLE;
    if (fail_ms >= first_wait(r)) {
        if (more_reloads(r, now_ms)) {
            if (r->episode_reloads == 0 || now_ms - r->last_reload_ms >= gap(r))
                return RECOVERY_ICE40_RELOAD;
        } else if (*resets < RECOVERY_RESETS_MAX && reset_due(r, now_ms, fail_ms)) {
            return power_next ? RECOVERY_POWER_CYCLE : RECOVERY_MCU_RESET;
        }
    }

    if (link_down_ms) {
        r->eth_ok = false;
    } else if (!r->eth_ok) {
        r->eth_ok = true;
        r->eth_ok_since_ms = now_ms;
    } else if (now_ms - r->eth_ok_since_ms >= RECOVERY_ETH_OK_MS) {
        r->eth_n = 0;
    }
    if (link_down_ms >= RECOVERY_LINK_DOWN_MS &&
        (r->eth_n == 0 || now_ms - r->last_eth_ms >= RECOVERY_ETH_GAP_MS) &&
        in_last_hour(r->eth_times, RECOVERY_ETH_PER_HOUR, r->eth_n, now_ms) < RECOVERY_ETH_PER_HOUR)
        return RECOVERY_ETH_RESTART;
    return RECOVERY_NONE;
}

void recovery_done(recovery_t *r, recovery_action_t a, uint32_t now_ms, uint32_t *resets) {
    switch (a) {
    case RECOVERY_ICE40_RELOAD:
        r->episode_reloads++;
        r->last_reload_ms = now_ms;
        r->reload_times[r->reload_n % RECOVERY_RELOADS_PER_HOUR] = now_ms;
        r->reload_n++;
        break;
    case RECOVERY_MCU_RESET:
#if HAVE_POWER_CYCLE
    case RECOVERY_POWER_CYCLE:
#endif
        (*resets)++;
        break;
    case RECOVERY_ETH_RESTART:
        r->last_eth_ms = now_ms;
        r->eth_times[r->eth_n % RECOVERY_ETH_PER_HOUR] = now_ms;
        r->eth_n++;
        break;
    default:
        break;
    }
}

bool recovery_exhausted(recovery_t *r, uint32_t now_ms, uint32_t fail_ms, uint32_t resets) {
    if (r->limit_noted || fail_ms < first_wait(r)) return false;
    if (more_reloads(r, now_ms) || resets < RECOVERY_RESETS_MAX) return false;
    r->limit_noted = true;
    return true;
}

bool recovery_reload_allowed(const recovery_t *r, uint32_t now_ms) {
    return reload_allowed(r, now_ms) && (r->reload_n == 0 || now_ms - r->last_reload_ms >= RECOVERY_RELOAD_GAP_MS);
}

bool recovery_capture_pending(recovery_capture_t *c, bool stuck, uint32_t finished) {
    if (finished != c->finished) {   /* one worked since */
        c->finished = finished;
        c->in_vain = 0;
        c->pending = false;
    }
    if (stuck) c->pending = true;
    return c->pending;
}

const char *recovery_action_name(recovery_action_t a) {
    switch (a) {
    case RECOVERY_ICE40_RELOAD: return "iCE40 reload";
    case RECOVERY_MCU_RESET:    return "STM32 reset";
    case RECOVERY_ETH_RESTART:  return "Ethernet restart";
    case RECOVERY_POWER_CYCLE:  return "power cycle";
    default:                    return "none";
    }
}
