#ifndef CAN_FAULT_H
#define CAN_FAULT_H

/*
 * can_fault — frame-level faults on the frames the pod sends (the `can_fault` verb): skip a frame
 * or corrupt one data byte, for the next N matching frames or every Nth. Applies to every frame
 * the pod queues: responder replies (from the RX interrupt), can_write, and can.write steps of
 * timed sequences. A wrong CRC is not possible from the MCU (the FDCAN computes it): "corrupt" is
 * a wrong payload, as a DUT's end-to-end check sees it.
 *
 * Pure table logic (host-tested, test_can_fault.c). can_bus.c owns the one table and masks the
 * CAN interrupt around the task-side calls; the TX path calls can_fault_tx with it held.
 */

#include <stdbool.h>
#include <stdint.h>

#include "can_bus.h"   /* can_frame_t */

#define CAN_FAULT_MAX 4u

typedef enum { CAN_FAULT_SKIP = 1, CAN_FAULT_CORRUPT = 2 } can_fault_action_t;

typedef struct can_fault_rule_s {
    uint32_t id, mask;     /* a frame matches when (frame id & mask) == (id & mask) and ext agrees */
    bool     ext;
    uint8_t  action;       /* can_fault_action_t, 0 = free slot */
    uint8_t  byte, xor_;   /* corrupt: data[byte] ^= xor_ (a frame shorter than byte + 1 is not changed) */
    uint32_t count;        /* apply to this many frames, then the rule is spent (0 = no limit) */
    uint32_t every;        /* apply to every Nth matching frame (1 = all) */
    uint32_t matched;      /* matching frames seen */
    uint32_t applied;      /* frames skipped or corrupted */
    uint32_t gen;          /* the table's add count when it was added: the newest of equal rules */
} can_fault_rule_t;

typedef struct can_fault_tab_s {
    can_fault_rule_t r[CAN_FAULT_MAX];
    uint8_t          n;    /* rules in use: 0 = the TX path does nothing */
    uint32_t         adds; /* rules added since the last clear (can_fault_rule_t.gen) */
} can_fault_tab_t;

/* Add a rule (matched/applied start at 0). Returns its slot, -1 when the table is full, -2 when
   the rule is invalid (action, byte over 63, every 0). */
int  can_fault_add(can_fault_tab_t *t, const can_fault_rule_t *rule);
void can_fault_clear(can_fault_tab_t *t);
/* Remove the rule in `slot`. 0, or -1 for a free or bad slot. */
int  can_fault_remove(can_fault_tab_t *t, unsigned slot);
/* Remove the newest rule with this id, ext and action (a fault set's switch-off: the rule its switch-on
   added, not an equal one added before it). The number removed: 1, or 0 when none matches. */
int  can_fault_remove_match(can_fault_tab_t *t, uint32_t id, bool ext, uint8_t action);

/* The TX path: `f` is about to be queued. Counts the match on every matching rule; the first rule
   that applies decides. Returns 0 (send `f` as it is), 1 (do not send it), 2 (send *out, a copy
   of `f` with one byte changed). */
int  can_fault_tx(can_fault_tab_t *t, const can_frame_t *f, can_frame_t *out);

/* The action names, by can_fault_action_t ("" for 0). */
extern const char can_fault_names[3][8];

#endif /* CAN_FAULT_H */
