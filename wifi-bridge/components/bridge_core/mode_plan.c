// The decision at a start. See mode_plan.h.
#include "mode_plan.h"

mode_plan_t mode_plan(const mode_state_t *s)
{
    mode_plan_t p = {0};
    uint8_t m = s->mode;
    if (m == MODE_NONE || m > MODE_UNDECIDED) {
        // Before 0.1.10 a stored pairing meant pod mode, and an uplink the standalone mode.
        m = s->paired ? MODE_POD : s->saved ? MODE_GENERIC : MODE_UNDECIDED;
    }
    if (m == MODE_UNDECIDED && s->paired) {
        m = MODE_POD;  // paired since the mode was stored
    } else if (m == MODE_POD && !s->paired) {
        // No pairing: not by this firmware when there are generic settings. An older one ran in between.
        m = s->saved ? MODE_GENERIC : MODE_UNDECIDED;
    }
    p.store_mode = m != s->mode;
    p.settings = s->saved || s->pod_wifi || s->trial;  // a trial that setup interrupts goes on after it
    p.trial = s->trial && !s->open;
    p.mode = m;
    if (m == MODE_POD) {
        p.saved_to_pod = s->saved && !s->pod_wifi;
        p.drop_saved = s->saved;
    } else if (m == MODE_GENERIC) {
        p.pod_to_saved = s->pod_wifi && !s->saved;
        p.drop_pod_wifi = s->pod_wifi;
    }
    p.setup = s->open || (!p.settings && !p.trial);
    p.failed = s->open >= SETUP_FAILED ? s->open : 0;
    p.try_pod = s->try_pod && (s->saved || p.pod_to_saved) && m != MODE_POD && !p.setup && !p.trial;
    p.uplink = !p.setup && !p.try_pod && (m == MODE_GENERIC || (m == MODE_UNDECIDED && (s->saved || p.trial)));
    return p;
}
