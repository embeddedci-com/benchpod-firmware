/* ============================================================================
 * seq_cmd.h — the `sequence` command (docs/API.md "Timed sequences"): compile, run, status, result,
 * abort. Platform-free: the pod's side comes through seq_ports_t, so the host tests run it whole.
 * ========================================================================== */
#ifndef SEQ_CMD_H
#define SEQ_CMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bp_json.h"
#include "seq_run.h"

typedef struct {
    /* The compiler (the xip_seq image on the pod). 0, SEQ_E_* (err filled), or SEQ_PORT_NO_BLOB with
       err.msg saying why the image cannot run. */
    int (*compile)(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                   seq_err_t *err);
    /* Prepare (seq_prepare; the xip_seq image on the pod). 0, SEQ_E_*, or SEQ_PORT_NO_BLOB with err.msg. */
    int (*prepare)(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                   seq_err_t *err);
    /* The result JSON of a finished run (seq_result_json; the xip_seq image on the pod): its length, 0 on failure. */
    size_t (*result)(const seq_run_t *r, char *out, size_t cap);
    void (*exec)(int conn, const char *json, char *reply, size_t cap);
    bool (*gate)(int conn, const char *verb, const char *json, char *code, size_t ccap, char *why, size_t wcap);
    uint32_t (*ticks)(void);
    void (*idle)(void);
    int (*wire)(const char *name, char *out, size_t cap);
    void *(*alloc)(size_t n);
    void (*release)(void *p);
    /* The sequence clock (TIM5) belongs to one user at a time; NULL: always available. */
    bool (*clock_acquire)(void);
    void (*clock_release)(void);
    /* seq_hooks_t.before_body; NULL: nothing. */
    void (*before_body)(void);
} seq_ports_t;

#define SEQ_PORT_NO_BLOB   100

/* What a failed command reports (the glue turns it into the catalog's error code). */
enum { SEQ_X_NONE = 0, SEQ_X_ERR,          /* a seq_err_t: SEQ_E_* in err.code */
       SEQ_X_NO_PROGRAM, SEQ_X_BUSY, SEQ_X_GONE, SEQ_X_BLOB, SEQ_X_BAD /* plain message */ };
typedef struct {
    int       kind;
    seq_err_t err;
    char      msg[160];
    uint32_t  run_id;
} seq_fail_t;

/* One `sequence` command. 0: e holds the {"status":"ok","data":{...}} line. <0: fail says why. */
int seq_cmd(const seq_ports_t *ports, int conn, const char *json, bp_emit_t *e, seq_fail_t *fail);

/* An async run is in progress: other commands get seq_running (except status, ping and sequence). */
bool seq_cmd_running(void);
/* One step of the async run; the hw worker calls it every loop. */
void seq_cmd_poll(const seq_ports_t *ports);
/* A connection closed: abort the run it started. */
void seq_cmd_conn_closed(int conn);
/* Free everything (tests). */
void seq_cmd_reset(const seq_ports_t *ports);

#endif /* SEQ_CMD_H */
