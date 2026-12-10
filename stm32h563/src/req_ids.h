/* ============================================================================
 * req_ids.h — request ids for safe resends (docs/API.md "Request ids", features request_ids).
 *
 * A client may send "req_id" (1 to 64 characters, its own choice, unique per command) on any
 * command. A command above tier T0 (it changes something on the pod) is recorded: the pod keeps the
 * last REQ_IDS_N ids with their outcome. The same id again never runs the command twice: it gets
 * {"status":"ok","data":{"repeat":true,"state":"done"|"running","ok":true|false|null,"run_id":N}}
 * (run_id 0: none; "code":"BPxxxx" when the first run failed with one). The first reply's data is not kept (results are read by run_id). A T0
 * command (a read) runs again: req_id is not recorded for it.
 *
 * The table is global (a resend comes on a new connection, or over another transport) and only
 * 16 bytes an entry: a 64-bit hash of the id, not the id. Platform-free (host-tested,
 * test_req_ids.c); the command handler (command_handler.c) calls it on the worker task only.
 * ========================================================================== */
#ifndef REQ_IDS_H
#define REQ_IDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define REQ_IDS_N      8u
#define REQ_ID_MAX     64u     /* characters */
#define REQ_REPLY_MAX  96u     /* the repeat reply's buffer */

/* Before a command's handler. record: it changes the pod (tier above T0). Returns:
     0   no req_id, or not recorded: run it (*slot = -1);
     1   a new id, recorded as running: run it, with *slot for req_ids_reply / req_ids_end;
     2   a repeat: do not run it, send reply (len in *len);
    -1   req_id is not 1 to 64 characters: refuse it. */
int req_ids_begin(const char *json, bool record, int *slot, char *reply, size_t *len);

/* The command's first reply line (its bytes as sent, not NUL-terminated): the outcome (ok, or
   the error's BP code) and a run_id in it. Later lines of the same command are ignored. */
void req_ids_reply(int slot, const uint8_t *buf, size_t n);

/* The handler returned. A command that sent no reply (it answers later, or its connection went
   away) is done with ok unknown: a repeat says "ok":null. */
void req_ids_end(int slot);

/* A line whose req_id is running: the hw worker answers it during a sync run (command_handler_light)
   so the client learns the run_id at once. Any length (n bytes, not NUL-terminated, spaces as sent: a
   sync run's line carries the SDK's wiring and is not copied): the first "req_id" key, a plain string
   (no backslash) or a number. */
bool req_ids_running_raw(const uint8_t *p, size_t n);

/* The live sequence run's id, 0 for none (seq_cmd.c; the tests define their own). */
uint32_t seq_cmd_live_run(void);

void req_ids_reset(void);   /* tests */

#endif /* REQ_IDS_H */
