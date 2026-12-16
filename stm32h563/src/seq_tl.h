/* ============================================================================
 * seq_tl.h — timeline mode (docs/API.md "Timelines"): an async sequence run whose body is a ring of commands
 * the client pushes while the run goes on (sequence ops tl_push, tl_poll, tl_close).
 *
 * The run is an ordinary async run of a wrapper program (safe_state and finally around an empty body): one
 * run_id, the dispatch gate, the link check, trips, safe_state, finally and the result are those of any run.
 * Its body holds a ring of prepared steps instead of a fixed array: the ring's slots are extra entries after
 * the program's own in r->steps and r->res (indices base .. base + depth - 1), their requests and frames in
 * the end of r->pool. Everything after "a prepared step is due" is the executor's normal path.
 *
 * Who runs what:
 *  - seq_tl.c (the seqt image on the pod; platform-free, the host tests run it whole): open (the ring, the
 *    options), push (each item checked against its built-in, planned with the split hooks on the plan's own
 *    pin table, queued), poll (the outbox as JSON), close.
 *  - seq_run.c (internal flash): the ring in the executor (seq_tl_exec_*: take the next item, put its outcome in
 *    the outbox, stop on a stop_on fault).
 * Both only ever run on the worker (the executor between steps), so the ring needs no locks.
 * ========================================================================== */
#ifndef SEQ_TL_H
#define SEQ_TL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bp_json.h"

struct seq_run;

#define SEQ_TL_DEPTH      64u     /* default maximum for faults-only timelines */
#define SEQ_TL_LONG_DEPTH 256u    /* optional long lead; all depths must be powers of two */
#define SEQ_TL_BATCH      8u      /* items in one push, at most */
/* Keep accepting eight for existing and high-latency clients. On USB,
   five leaves room to dispatch the whole request inside a 1 ms gap. */
#define SEQ_TL_BATCH_ANN  5u
#define SEQ_TL_LOW        8u      /* this few queued: a push is answered before the next item even where it does not fit */
#define SEQ_TL_PLAN_BYTES 256u   /* the plan after the queued items (seq_pod_tl_plan) */
#define SEQ_TL_MEMO_BYTES 296u   /* what the last two requests planned to that is the request's alone (seq_tl.c) */
#define SEQ_TL_XMEMO_BYTES 212u  /* the pod split's own: its last two gpio requests as read (seq_split_pod.c) */
#define SEQ_TL_POOL       6144u   /* the queued items' requests and frames */
#define SEQ_TL_OUTBOX     2048u
#define SEQ_TL_HEAP_64    98304u  /* reserve space for the larger step, result and request rings */
#define SEQ_TL_HEAP_32    40960u  /* free heap at open for 32 slots */
#define SEQ_TL_HEAP_16    24576u  /* and for 16 */
#define SEQ_TL_IDLE_NS    2000000u /* a guard's monitors or tasks run: the body looks at the empty queue this often (past the spin range: serves) */
#define SEQ_TL_SERVE_NS   200000u /* the executor answers a queued command between items only with this much room
                                     left after its estimate */

enum { SEQ_TL_OPEN = 0, SEQ_TL_CLOSING };
/* The fault categories of items (stop_on bits; the outbox's cat) */
enum { SEQ_TLC_STEP_ERROR = 0, SEQ_TLC_TIMING, SEQ_TLC_MONITOR, SEQ_TLC__N,
       /* a guard's step faults (the result's categories) */
       SEQ_TLC_CHECK = SEQ_TLC__N, SEQ_TLC_FAIL, SEQ_TLC_WAIT, SEQ_TLC_DEADLINE };
/* Outbox records */
/* ITEM: an item that ran, as the executor left it (seq_run.c); the poll writes its fault (SEQ_TLF_FAULT: cat from
   SEQ_TLF_OK, late_us = late / 1000) and its out (SEQ_TLF_OUT: level = cat). FAULT: a fault the push found. A record's
   o goes out as 2o (its fault) and 2o + 1 (its out). */
enum { SEQ_TLR_SKIP = 0, SEQ_TLR_ITEM, SEQ_TLR_FAULT };
#define SEQ_TLF_OK       0x01u
#define SEQ_TLF_LATE_ARR 0x02u    /* fault: the item arrived after its time (late_arrival) */
#define SEQ_TLF_BROKEN   0x04u    /* fault: guarantee_broken */
#define SEQ_TLF_VALUE    0x08u    /* out: a bounded read's value (value, bi, pin): the poll writes {key: raw} */
#define SEQ_TLF_DATA     0x10u    /* out: the text after the record is the reply's data object */
#define SEQ_TLF_MSG      0x20u    /* fault: the text after the record is its message */
#define SEQ_TLF_FAULT    0x40u    /* item: a fault (failed, or a timing miss) */
#define SEQ_TLF_GUARD    0x40u    /* fault: a guard's (a monitor's: bi = 1 + m; a task step's: pin = the task); n is its line */
#define SEQ_TLF_OUT      0x80u    /* item: an out (failed, a read, or report all) */

typedef struct {
    uint16_t len;                 /* the whole record with its text, 8-aligned */
    uint8_t  kind;                /* SEQ_TLR_* */
    uint8_t  cat;                 /* fault: SEQ_TLC_*; item: SEQ_LV_* */
    uint8_t  flags;               /* SEQ_TLF_* */
    uint8_t  fm;                  /* fault: SEQ_FM_* (0: the text) */
    uint8_t  bi;                  /* out with a value: the built-in */
    int8_t   pin;                 /* out with a value: gpio.read's pin */
    uint32_t o, n;
    int64_t  issued_ns;           /* out: from the epoch */
    int32_t  late;                /* item: late_ns; fault: late_us */
    char     code[8];
    double   value;
} seq_tlr_t;

typedef struct {
    uint32_t n;
    uint16_t pend;                /* request ring read position after retiring this slot */
    bool late;                    /* a late-arrival fault already covers any execution miss */
} seq_tl_slot_t;

typedef struct seq_tl {
    uint16_t base;                /* the ring's first slot in r->steps and r->res (r->nsteps) */
    uint16_t depth;
    uint8_t  state;               /* SEQ_TL_* */
    uint8_t  report_all;
    uint8_t  busy;                /* the executor took the item at `tail` (it runs or ran) */
    uint8_t  stop;                /* stop_on: 1 << SEQ_TLC_* */
    uint8_t  stop_cat;            /* 1 + the category that stopped it, 0 none */
    uint32_t head, tail;          /* items: queued in [tail, head); slot = count % depth */
    uint32_t last_n;              /* the last n accepted (acc) */
    uint32_t done_n;              /* the last n that ran */
    uint32_t skipped;             /* queued items dropped by a stop */
    uint32_t dup, late_arrivals, refused;
    uint32_t gate_t, split_t;     /* this push: ticks in the gate and in the split (the pod's numbers in the reply) */
    uint32_t pushes;              /* pushes planned */
    uint64_t last_tick;           /* the last item's time (ticks from the epoch) */
    int64_t  fpga_end_ns;         /* the last bounded FPGA item's window ends here (ns from the epoch) */
    uint32_t fpga_n;              /* that item's n (0: none yet) */
    uint16_t pool0, pool1;        /* the request ring in r->pool: [pool0, pool1) */
    uint16_t prd, pwr;            /* its read and write offsets */
    uint16_t ob_rd, ob_wr;        /* the outbox: records in [ob_rd, ob_wr), a SKIP record where it wraps */
    uint32_t o_next;              /* the next record's o */
    uint32_t lost;                /* records the full outbox dropped */
    uint8_t  g_sent;              /* the guard's faults put in the outbox: 1 the run's first, 2 << m a monitor's (on_fail fault) */
    uint16_t unknown;             /* pins (and the analog and sensor state) the plan cannot follow until the ring empties */
    bool     plan_valid;          /* plan holds the pin table after the queued items */
    uint8_t  plan[SEQ_TL_PLAN_BYTES];   /* that plan: the pod's split state and its pin table (seq_split_pod.c) */
    uint8_t  memo_next;
    _Alignas(8) uint8_t memo[SEQ_TL_MEMO_BYTES];
    _Alignas(8) uint8_t xmemo[SEQ_TL_XMEMO_BYTES];
    uint16_t ob_cap;
    uint8_t *ob;                  /* follows the slots in this allocation */
    seq_tl_slot_t slots[];
} seq_tl_t;

/* The run's first fault is one tl_poll reports (an item's, a monitor's, a task step's): the result leaves it out
   (seq_fm_text.h: one copy in seqx, one in seqt). */
#if defined(SEQ_EVAL_T)
#define seq_tl_polled seq_tl_polled_xt   /* the seqt image's copy (seq_fm_text.h) */
#endif
bool seq_tl_polled(const struct seq_run *r);

/* The timeline ops, one entry (the seqt image on the pod). */
enum { SEQ_TL_OP_OPEN = 0, SEQ_TL_OP_PUSH, SEQ_TL_OP_POLL, SEQ_TL_OP_CLOSE, SEQ_TL_OP_NAMED /* the json's op */ };
/* The plan's pin table around a push (seq_tl_args_t.plan): from the live table (the ring is empty), from the plan
   after the queued items, and back (the plan saved, the live table restored). */
enum { SEQ_TL_PLAN_RESYNC = 0, SEQ_TL_PLAN_BEGIN, SEQ_TL_PLAN_END };
typedef struct seq_tl_args {
    struct seq_run *r;
    int         op;               /* SEQ_TL_OP_* */
    const char *json;             /* the request */
    bp_emit_t  *e;                /* the reply's data members (the caller opens and closes the object) */
    uint64_t    now_us;           /* the uptime clock now */
    uint64_t    epoch_us;         /* at the sequence clock's zero */
    uint32_t    heap_free;        /* open: the free heap */
    /* push: the plan's pin table (the pod's split, seq_split_pod.c); NULL: none (host tests) */
    void      (*plan)(struct seq_tl *tl, int op);
    /* out: a refusal (rc < 0). code: SEQ_E_* (seq_prog.h); msg the detail; a, b its values (gap: n and
       expected; full: free; backwards: n) */
    int         code;
    int32_t     a, b;
    char        msg[96];
    /* out (close): 1 the caller aborts the run (drain false) */
    int         rc;
    /* the pod's XIP session for this op (xip_seqt_mod.c; 0 in host tests): its begin, us, and whether it reused
       the image in RAM. Sent in push and poll replies ("pod") with the op's time and the serve estimate. */
    uint32_t    xip_us;
    bool        xip_reused;
    /* in: where a refusal goes as the command layer sends it (seq_cmd.h seq_fail_t; NULL: only code and msg) */
    void       *fail;
} seq_tl_args_t;

/* seq_tl.c */
int seq_tl_op(seq_tl_args_t *a);

/* seq_run.c: the executor's side (internal flash). An outbox record and its text (NULL none): false when the
   outbox is full (counted in lost). */
bool seq_tl_put(seq_tl_t *tl, seq_tlr_t *h, const char *text);

#endif /* SEQ_TL_H */
