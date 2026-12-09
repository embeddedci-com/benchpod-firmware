/* ============================================================================
 * seq_run.h — timed sequences on the pod: prepare (bind arguments, evaluate, turn every call into its
 * JSON command, check every step against the gates, plan the times) and the executor (runs the plan
 * against the pod's own clock through the commands' normal handlers).
 *
 * Platform-free: everything the pod provides comes through seq_hooks_t, so the host tests run the same
 * code against a fake clock and a fake command table.
 * ========================================================================== */
#ifndef SEQ_RUN_H
#define SEQ_RUN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "seq_prog.h"

/* The sequence clock: a free-running 32-bit counter at this rate (TIM5 on the pod); the executor
   extends it to 64 bits, so a run may last an hour. */
#define SEQ_TICKS_PER_S   250000000ull
#define SEQ_MAX_RUN_S     3600u
/* Within this many ticks of a deadline the executor spins instead of sleeping (1.5 ms). */
#define SEQ_SPIN_TICKS    375000ull
#define SEQ_REPLY_MAX     1792u
#define SEQ_RESULT_MAX    (24u * 1024u)
#define SEQ_POOL_MAX      (24u * 1024u)

/* Standard or URL base64, padding optional. 0 ok, -1 malformed or out too small. */
int seq_b64_decode(const char *in, size_t n, uint8_t *out, size_t cap, size_t *out_len);

typedef struct {
    void *ctx;
    /* Run one JSON command through the gates and the verb's handler as the sequence's own connection.
       The reply (one JSON line) goes to reply[cap]. */
    void (*exec)(void *ctx, const char *json, char *reply, size_t cap);
    /* Would the gates accept this command now (tier, lease, board, DAC limits, sensor conflicts)?
       true, or false with the BP code of the refusal and its message in why. */
    bool (*gate)(void *ctx, const char *verb, const char *json, char *code, size_t ccap, char *why, size_t wcap);
    /* The counter (32 bits, SEQ_TICKS_PER_S). */
    uint32_t (*ticks)(void *ctx);
    /* Between deadlines: let the pod do other work for about a millisecond (the hardware task's loop
       or vTaskDelay + watchdog). Nothing happens when this returns early. */
    void (*idle)(void *ctx);
    /* Has the run been aborted (abort command, connection lost)? */
    bool (*aborted)(void *ctx);
    /* A name from the wiring (run request map, else the pod's default profile): its value as "5",
       "LA5" or "3v3". 0 found, <0 unknown. */
    int (*wire)(void *ctx, const char *name, char *out, size_t cap);
    void *(*alloc)(size_t n);
    void (*release)(void *p);
} seq_hooks_t;

typedef struct {
    uint8_t  sec, kind, bi, flags;
    uint16_t line, col, expr, id;     /* expr/id as in the STEP record */
    uint16_t req_off, req_len;        /* the JSON command in the pool (CALL) */
    int8_t   pin;                     /* gpio read: the LA channel whose bit is the value */
    uint8_t  pad[3];
    uint64_t t;                       /* planned time of the step in ticks from the section's start */
} seq_pstep_t;

/* The outcome of one step. */
typedef struct {
    double   value;                   /* a read's number (RESULT steps) */
    int32_t  late_us;                 /* how late the step ran after its time */
    int32_t  issued_us, end_us;       /* when the command started and ended, from the section's start */
    uint8_t  ran;                     /* 0 not run, 1 ok, 2 failed */
    char     code[8];                 /* a refusal's BP code */
} seq_sres_t;

typedef struct seq_run {
    seq_hooks_t h;
    uint8_t    *prog;                 /* the program (copy) */
    uint32_t    prog_len;
    seq_val_t   params[SQ_PARAMS_MAX];
    uint16_t    locals[SQ_LOCALS_MAX];
    uint8_t     nlocals;
    seq_pstep_t *steps;
    uint16_t    nsteps;
    char       *pool;                 /* the requests (and bound text/bytes) */
    uint32_t    pool_len, pool_cap;
    seq_sres_t *res;
    char       *reply;                /* one reply of a command (SEQ_REPLY_MAX) */
    /* execution */
    uint8_t     phase;                /* 0 setup, 1 body, 2 finally, 3 done */
    uint16_t    next;
    uint64_t    t0;                   /* extended tick count at the section's start */
    uint32_t    last_ticks;
    uint64_t    hi;
    uint16_t    body_t0_idx;
    bool        started_body;
    bool        failed;
    bool        aborted;
    uint16_t    fault_step;
    char        fault_code[8];
    char        fault_msg[96];
    uint32_t    run_id;
    uint64_t    total_ticks;
    uint64_t    timeout_ticks;        /* the body may run this long (0: no limit) */
    bool        timed_out;
    uint64_t    started_ticks;
    char       *result;               /* the result JSON, built when the run ends */
    uint32_t    result_len;
} seq_run_t;

/* Prepare: bind `args_json` (the run request's args object, or NULL), resolve names, evaluate, build the
   commands, check the gates, plan the times. 0, or SEQ_E_* with err filled (nothing has moved). The
   program is copied. */
int seq_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                seq_err_t *err);
void seq_run_free(seq_run_t *r);

/* Execute. seq_pump() returns SEQ_PUMP_PENDING when the next step is more than SEQ_SPIN_TICKS away (the
   caller does other work, then pumps again) and SEQ_PUMP_DONE when the run is over (result built). */
#define SEQ_PUMP_PENDING 0
#define SEQ_PUMP_DONE    1
int  seq_pump(seq_run_t *r);
/* Run to the end in the caller's task: pump, idle between deadlines. */
void seq_run_sync(seq_run_t *r);
/* "ok", "failed" or "aborted". */
const char *seq_run_status(const seq_run_t *r);

/* The result JSON of a finished run (also built for a failed one). */
size_t seq_result_json(const seq_run_t *r, char *out, size_t cap);

#endif /* SEQ_RUN_H */
