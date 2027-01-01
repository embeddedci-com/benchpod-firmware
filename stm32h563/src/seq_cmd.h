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

struct seq_tl_args;

typedef struct {
    /* The compiler (the xip_seq image on the pod). 0, SEQ_E_* (err filled), or SEQ_PORT_NO_BLOB with
       err.msg saying why the image cannot run. */
    int (*compile)(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                   seq_err_t *err);
    /* Prepare (seq_prepare; the seqp image on the pod, in the xip_seq slot). 0, SEQ_E_*, or SEQ_PORT_NO_BLOB with err.msg. */
    int (*prepare)(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                   const seq_opts_t *opts, seq_err_t *err);
    /* The result JSON of a finished run (seq_result_json; the seqp image on the pod): its length, 0 on failure. */
    size_t (*result)(const seq_run_t *r, char *out, size_t cap);
    void (*exec)(int conn, const char *json, char *reply, size_t cap);
    bool (*gate)(int conn, const char *verb, const char *json, char *code, size_t ccap, char *why, size_t wcap);
    uint32_t (*ticks)(void);
    uint32_t (*us)(void);   /* seq_hooks_t.us; NULL: none */
    void (*idle)(void);
    int (*wire)(const char *name, char *out, size_t cap);
    void *(*alloc)(size_t n);
    void (*release)(void *p);
    /* The sequence clock (TIM5) belongs to one user at a time; NULL: always available. */
    bool (*clock_acquire)(void);
    void (*clock_release)(void);
    /* seq_hooks_t.before_body; NULL: nothing. */
    void (*before_body)(void);
    void (*warm)(void);   /* seq_hooks_t.warm; NULL: nothing */
    /* Split steps (seq_hooks_t, phase 2); NULL: every step runs best effort. split_prep is set inside the
       xip_seq image on the pod (resident code may not refer to it); the host tests set it here. */
    int  (*split_prep)(void *ctx, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t ccap,
                       char *why, size_t wcap);
    void (*split_session)(void *ctx, bool begin);
    uint32_t (*link_bit_ns)(void *ctx);
    uint32_t (*mask)(void *ctx);
    void (*unmask)(void *ctx, uint32_t prev);
    int  (*split_exec)(void *ctx, const seq_frame_t *f);
    int  (*split_post)(void *ctx, const seq_frame_t *f, double *value, char *why, size_t wcap);
    int  (*split_poll)(void *ctx, bool stop);
    int  (*split_pre)(void *ctx, const seq_frame_t *f, bool undo);
    /* The run's capture (seq_hooks_t, phase 3); NULL: a run with `capture` is refused. */
    int  (*cap_facts)(void *ctx, seq_cap_facts_t *f, char *why, size_t wcap);
    int  (*cap)(void *ctx, int op, seq_cap_t *c);
    int (*power_start)(int rail, uint32_t id, char *why, size_t len);
    bool (*power_poll)(void);
    bool (*supply_poll)(void);   /* the heat limits during a sync run (heat_off_poll, ext_heat_poll); may be NULL */
    void (*power_end)(uint64_t t0_us);
    /* Hard timing (seq_hooks_t, phase 4); NULL: no step runs hard. */
    bool (*hard_avail)(void *ctx);
    int  (*hard_arm)(void *ctx, const seq_frame_t *f);
    int  (*hard_fire)(void *ctx, uint32_t at);
    int  (*hard_wait)(void *ctx, uint32_t at);
    int  (*hard_status)(void *ctx, uint8_t st[4]);
    /* Waits on an LA edge (seq_hooks_t, phase 4); NULL: wait_for and start_on are refused. */
    int  (*hard_edge)(void *ctx, uint8_t cfg);
    /* Fault sets switched by an edge (seq_hooks_t, gateware v71); NULL: refused. */
    bool (*fs_edge_avail)(void *ctx);
    int  (*fs_edge_hit)(void *ctx);
    int  (*sensor_param)(void *ctx, const char *inst, const char *param, uint8_t *slot, uint8_t *pidx);
    int  (*sensor_tick)(void *ctx, unsigned n, const uint8_t *slot, const uint8_t *pidx, const double *val);
    uint32_t (*sensor_cost)(void *ctx);
    /* A stimulus on a DAC output (seq_hooks_t, phase 5c-2b); NULL: refused. */
    int      (*dac_plan)(void *ctx, double *rate, uint16_t *div_wire, uint8_t *sclk);
    uint16_t (*dac_code)(void *ctx, int ch, double volts);
    int      (*dac_load)(void *ctx, const char *path, double vmin, double vmax, const uint16_t *codes, unsigned n, char *why, size_t wc);
    int  (*wait_pin)(void *ctx, unsigned la);
    int  (*uart)(void *ctx, int op, unsigned rx, unsigned tx, uint32_t baud, uint8_t *buf, size_t cap);
    int  (*can)(void *ctx, int op, uint8_t *buf, size_t cap);
    /* Phase 5b: the wake timer (seq_hooks_t.sleep_until), and the queued pings other connections sent
       (seq_hooks_t.serve; skip_conn is the run's own). NULL: spin, none. */
    void (*sleep_until)(uint32_t at);
    int  (*serve)(int skip_conn);
    size_t (*head_len)(void);   /* seq_hooks_t.head_len */
    const char *(*busy_head)(void);   /* the last command serve could not answer, its first bytes (timing.yield.head) */
    void (*serve_parts)(uint32_t out[3]);   /* the last answer's parts in ns (timing.yield.serve_parts_ns) */
    uint32_t (*misses)(bool clear);   /* seq_hooks_t.misses */
    /* Timelines (phase 6): the uptime clock (us), its value at the sequence clock's zero (seq_clock_acquire), the free
       heap, and the timeline ops (seq_tl_op; the seqx image on the pod: SEQ_PORT_NO_BLOB with a->msg when it cannot
       run). NULL: no timelines (clock answers 0). */
    uint64_t (*now_us)(void);
    uint64_t (*epoch_us)(void);
    uint32_t (*heap_free)(void);
    int (*tl)(struct seq_tl_args *a);
} seq_ports_t;

#define SEQ_PORT_NO_BLOB   100
#define SEQ_PORT_BUSY      101   /* the storage bus or the sample pool is in use (err.msg says by what): try again */

/* What a failed command reports (the glue turns it into the catalog's error code). */
enum { SEQ_X_NONE = 0, SEQ_X_ERR,          /* a seq_err_t: SEQ_E_* in err.code */
       SEQ_X_NO_PROGRAM, SEQ_X_BUSY, SEQ_X_GONE, SEQ_X_BLOB, SEQ_X_BAD /* plain message */,
       SEQ_X_BUS /* SEQ_PORT_BUSY: msg says what holds the bus */,
       SEQ_X_TL_OPT /* a timeline's open option: err.bp its name, msg why */ };
typedef struct {
    int       kind;
    seq_err_t err;
    char      msg[160];
    uint32_t  run_id;
    bool      tl_n;     /* a timeline item's refusal: tl_a, tl_b are its numbers (err.step, err.other are 16 bits) */
    int32_t   tl_a, tl_b;
} seq_fail_t;

/* One `sequence` command. 0: e holds the {"status":"ok","data":{...}} line. <0: fail says why. */
int seq_cmd(const seq_ports_t *ports, int conn, const char *json, bp_emit_t *e, seq_fail_t *fail);

/* An async run is in progress: other commands get seq_running (except status, ping and sequence). */
bool seq_cmd_running(void);
/* The run going on now (sync or async), 0 for none: a resent run's request id reports it (req_ids.h). */
uint32_t seq_cmd_live_run(void);
/* Stop the run going on now, as `abort` does (heat_off.h): its safe_state and finally steps still run. Hw worker. */
void seq_cmd_abort_live(void);
/* One step of the async run; the hw worker calls it every loop. True replaces its idle tick. */
bool seq_cmd_poll(const seq_ports_t *ports);
/* A connection closed (from the worker's queue): the run it started trips (reason link). */
void seq_cmd_conn_closed(int conn);
/* The net task, at once (no queue: a sync run holds the worker): the connection closed (its FIN, reset or error), and a
   command came on it (the run's heartbeat, link_timeout_ms; CH_CLOUD_CONN for the cloud's). Any task. */
void seq_link_lost(int conn);
void seq_link_seen(int conn);
/* Free everything (tests). */
void seq_cmd_reset(const seq_ports_t *ports);

#endif /* SEQ_CMD_H */
