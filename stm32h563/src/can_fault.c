#include "can_fault.h"

#include <string.h>

int can_fault_add(can_fault_tab_t *t, const can_fault_rule_t *rule)
{
    if ((rule->action != CAN_FAULT_SKIP && rule->action != CAN_FAULT_CORRUPT) || rule->byte > 63u || rule->every == 0u)
        return -2;
    for (unsigned i = 0; i < CAN_FAULT_MAX; i++) {
        if (t->r[i].action) continue;
        t->r[i] = *rule;
        t->r[i].matched = t->r[i].applied = 0;
        t->r[i].gen = ++t->adds;
        t->n++;
        return (int)i;
    }
    return -1;
}

void can_fault_clear(can_fault_tab_t *t) { memset(t, 0, sizeof(*t)); }

int can_fault_remove(can_fault_tab_t *t, unsigned slot)
{
    if (slot >= CAN_FAULT_MAX || !t->r[slot].action) return -1;
    memset(&t->r[slot], 0, sizeof(t->r[slot]));
    t->n--;
    return 0;
}

int can_fault_remove_match(can_fault_tab_t *t, uint32_t id, bool ext, uint8_t action)
{
    int best = -1;
    for (unsigned i = 0; i < CAN_FAULT_MAX; i++)
        if (t->r[i].action && t->r[i].action == action && t->r[i].id == id && t->r[i].ext == ext &&
            (best < 0 || t->r[i].gen > t->r[best].gen)) best = (int)i;
    return best >= 0 && can_fault_remove(t, (unsigned)best) == 0;
}

int can_fault_tx(can_fault_tab_t *t, const can_frame_t *f, can_frame_t *out)
{
    if (!t->n) return 0;
    int rc = 0;
    for (unsigned i = 0; i < CAN_FAULT_MAX; i++) {
        can_fault_rule_t *r = &t->r[i];
        if (!r->action || r->ext != f->ext || ((f->id ^ r->id) & r->mask)) continue;
        r->matched++;
        if (rc || r->matched % r->every || (r->count && r->applied >= r->count)) continue;
        if (r->action == CAN_FAULT_SKIP) rc = 1;
        else if (r->byte < f->dlc && !f->rtr) {
            *out = *f;
            out->data[r->byte] ^= r->xor_;
            rc = 2;
        } else continue;   /* nothing to corrupt: not applied */
        r->applied++;
    }
    return rc;
}

const char can_fault_names[3][8] = { "", "skip", "corrupt" };
