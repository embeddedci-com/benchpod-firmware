#ifndef PROG_REPLY_H
#define PROG_REPLY_H

/* prog_reply — the prog_flash replies, and the warning for a data line the pod cannot pull up.
 *
 * Every two-wire protocol (and UPDI) needs a pull-up on the data line while it is released: with
 * no chip answering, the line must read 1. The pod holds one on the data channel for the job
 * (prog_wire.c), but only a channel with a pull-up resistor can. When it could not, the job still
 * runs (the target may have its own pull-up), the start/info reply and every status reply of that
 * job carry "warning" and "warning_code" (BP0095, informational), and a "no answer" or "protocol
 * error" result gets the same text appended. Pure: host-tested in test/test_prog_reply.c. */

#include "prog_flash.h"

typedef enum {
    PROG_PULL_OK = 0,     /* the pod's pull-up holds the data line */
    PROG_PULL_NONE,       /* the channel has no resistor */
    PROG_PULL_DOWN_ONLY,  /* the channel's resistor only pulls down */
    PROG_PULL_FAILED,     /* the channel can pull up but it could not be engaged (no I/O voltage ...) */
} prog_pull_t;

/* held: the pod's pull-up is on; can_up / can_down: what the channel's resistor can do. */
prog_pull_t prog_pull_decide(bool held, bool can_up, bool can_down);

#define PROG_PULL_WARN_MAX 224u
/* The warning text for channel `la` into buf; "" (and 0) for PROG_PULL_OK. Returns its length. */
size_t prog_pull_warning(char *buf, size_t cap, prog_pull_t kind, unsigned la);

/* The JSON object (without the {"status":"ok","data": wrapper) of a status reply, or of the
   reply to start/info (started = true). Returns its length, 0 when it does not fit cap. */
#define PROG_REPLY_MAX 832u
size_t prog_reply_status(char *buf, size_t cap, const prog_status_t *st);
size_t prog_reply_started(char *buf, size_t cap, const prog_status_t *st);

#endif /* PROG_REPLY_H */
