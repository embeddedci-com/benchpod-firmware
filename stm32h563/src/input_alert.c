/* input_alert.c — the episode logic of the input power alert (pure, host-tested).  The hardware
   side is input_alert_hw.c.  See input_alert.h. */
#include "input_alert.h"

input_alert_edge_t input_alert_step(input_alert_t *s, bool pin_low, int bus_mv, uint32_t now_ms)
{
    input_alert_edge_t edge = INPUT_ALERT_NONE;
    if (pin_low) {
        s->high_seen = false;
        if (!s->active) {
            s->active = true;
            s->events++;
            s->last_ms = s->start_ms = now_ms;
            s->ep_min_mv = -1;
            edge = INPUT_ALERT_STARTED;
        }
        if (bus_mv >= 0) {
            if (s->ep_min_mv < 0 || bus_mv < s->ep_min_mv) s->ep_min_mv = bus_mv;
            if (s->min_mv < 0 || bus_mv < s->min_mv) s->min_mv = bus_mv;
        }
        return edge;
    }
    if (!s->active) return INPUT_ALERT_NONE;
    if (!s->high_seen) {
        s->high_seen = true;
        s->high_since = now_ms;
        return INPUT_ALERT_NONE;
    }
    if ((uint32_t)(now_ms - s->high_since) >= INPUT_ALERT_QUIET_MS) {
        s->active = false;
        s->high_seen = false;
        return INPUT_ALERT_ENDED;
    }
    return INPUT_ALERT_NONE;
}
