/* ============================================================================
 * seq_prog.h — timed command sequences: the program format ("SQ"), the compiler's and
 * evaluator's interfaces, and the errors they report.
 *
 * A sequence is one Python function (a strict subset, straight-line statements in phase 1):
 *
 *     def boot(bp, hold=5 * ms):
 *         with setup():                  # untimed
 *             bp.can.start(bitrate=500000)
 *         try:                           # the timed body: t0 is here
 *             bp.power_on(rail="3v3")
 *             sleep(hold)
 *             bp.gpio("BOOT0").high()
 *             return bp.adc_read("ext")
 *         finally:                       # always runs
 *             bp.power_off(rail="3v3")
 *
 * seq_compile() turns the text into a program (below), on the pod inside the xip_seq image and in
 * WASM for the SDK, from the same C code: pure C11, no heap, no globals (the caller supplies the
 * work memory), deterministic doubles.
 *
 * ---- the program ----
 * All integers little-endian, offsets are byte offsets from the start of the program (16 bits:
 * a program is at most SQ_PROG_MAX bytes). A 16-byte header, then records.
 *
 *   header   0  u8 'S'  1 u8 'Q'  2 u8 version  3 u8 flags (0)
 *            4  u32 table hash (seq_builtins.h SEQ_TABLE_HASH: the built-in table it was built for)
 *            8  u16 size of the whole program
 *           10  u16 number of steps
 *           12  u8  number of params   13 u8 number of locals   14 u16 offset of the function name (STR)
 *
 *   record   u16 length (header included, a multiple of 4)  u8 tag  u8 info  payload
 *            tags: PARAM, NUM, STR, BYTES, LIST (constants), EXPR, LOCAL, STEP
 *            A record only refers to records before it. Prepare reads the records in order; a
 *            reader skips a tag it does not know by its length, so later phases can add kinds
 *            (jumps, waits, loops) without a format break.
 *
 *   PARAM    info = declared type (SQ_T_*, SQ_TY_ANY when unknown)  u16 name (STR)  u16 default
 *            (a constant record, 0xFFFF = none)
 *   NUM      f64
 *   STR      NUL-terminated text (UTF-8)
 *   BYTES    u16 count, bytes
 *   LIST     u16 count, u16 0, count x f64
 *   EXPR     info bit 0 = depends on a read result (known only after the run); a postfix program
 *            over a stack of values, ended by OP_END:
 *              OP_K u16 const offset | OP_P u8 param | OP_L u8 local | OP_RES u16 step index
 *              unary: NEG NOT   binary: ADD SUB MUL DIV FDIV MOD POW EQ NE LT LE GT GE AND OR
 *              ABS | ROUND (1 or 2 args) | MIN, MAX with u8 argument count
 *   LOCAL    u16 expr offset (the local's value; locals are numbered in record order; a name that
 *            is assigned again gets a new local)
 *   STEP     u8 section (0 setup, 1 body, 2 finally)  u8 kind  u16 id  u16 line (file line, line_offset added)  u16 col
 *            u8 nargs  u8 flags  u16 expr  then nargs x u16 expr offsets (0xFFFF = left out)
 *            kind CALL: id = built-in, expr = unused, args in the built-in's argument order;
 *                       flags RESULT: the call's reply is local `local` (in expr)
 *            kind SLEEP / AT: expr = seconds     kind CHECK: expr = the condition, id = message STR
 *            kind FAIL: id = message STR          kind RETURN: expr = the value (anywhere: it ends the section)
 *
 * ---- control flow (version 2) ----
 * A jump target is a step index in the same section. Only a loop's end (back to its body's first step) and a
 * polled wait's JUMP (back to its condition's first step, inside its deadline) go backward; prepare refuses any other.
 *            kind JUMP: id = target (break, continue, the end of an if arm; flags BACK: a polled wait's back edge)
 *            kind BRANCH: expr = the condition, id = the target when it is false (if, elif, while)
 *            kind LOOP: args start, stop, step (known before the run), id = the step after its LOOP_END,
 *                       flags = the loop's slot (its nesting depth, 0..3) << 4; flags WHILE: a while loop (no
 *                       args): LOOP, the condition's reads, BRANCH (false: after the LOOP_END), the body, LOOP_END
 *            kind LOOP_END: id = its LOOP (the next value, then back to LOOP + 1 or on; WHILE: always back)
 *            kind DEADLINE: expr = seconds, id = its DEADLINE_END; flags FAULT: expiry is a timing fault,
 *                       WAIT: it is a polled bp.wait_for (expiry is a wait_timeout fault); slot << 4 as LOOP
 *            kind DEADLINE_END: id = its DEADLINE (the block ended in time; expiry jumps after it)
 *            SLEEP flags POLL: a polled wait's interval (the plan moves the read later when it is too short)
 *            EXPR ops (version 2): OP_I u8 slot (a for loop's variable), bit ops BAND BOR BXOR SHL SHR (binary)
 *            and BINV (unary ~) on integers
 *            kind SET: id = a variable's slot (0..15), expr = its new value (a number). A name assigned inside a block,
 *                       or before a block and again inside it, is a variable: the pod sets it when it gets to the step
 *                       (no time of its own). EXPR op OP_V u8 slot reads it (known only during the run).
 *
 * ---- safety (version 3) ----
 * Sections 3 safe_state (straight-line calls and sleeps, run only on a trip), 4 a task's range (phase 5b tasks), 5 a
 * monitor's reads (CALL steps with RESULT, never walked: the executor runs them on the monitor's schedule). Program
 * order: setup, body, the tasks, the monitors' reads, safe_state, finally.
 *            kind MON (body, at the scope's start): id = the monitor's index, expr = its condition (OP_RES refers to its
 *                       reads in section 5), args every (seconds), confirm (1..16), name (STR or 0xFFFF); flags: on_fail
 *                       (SQ_SF_ON_FAIL: 0 fault, 1 abort, 2 safe_state, 3 switch a fault set: its when= with WHEN, else
 *                       its until=, the set in SQ_SF_SLOT; it acts when the condition is true), WHOLE (the statement
 *                       form: until the body ends)
 *            kind MON_END: id = the monitor's index (the `with` form's end)
 *            kind TASK (body, top level): id = the task's first step (in section 4), expr = its name (STR or 0xFFFF),
 *                       flags JOIN (the body's end waits for it)
 *            kind TASK_END (the last step of a task's range): id = the task's index (0..2)
 *            A CALL's argument of kind `seq` (max_duration) is the executor's, not the command's: prepare takes it out.
 *
 * ---- fault sets (version 4, phase 5c) ----
 * A program that declares a fault set is version 4 (one without stays version 3, so an older pod still takes it).
 * Section 6 holds each set's two step lists, after safe_state: FSET, its actions (CALL steps, straight line), FSET_OFF,
 * the restores the compiler wrote for them (CALL steps; a pin's restore is gpio.release with flags RESTORE: prepare
 * makes it the pin's state before the switch-on). Program order: setup, body, the tasks, the monitors' reads,
 * safe_state, the fault sets, finally.
 *            kind FSET (section 6): id = the set's index (0..3), expr = its name (STR); args: duration= (NUM, SQ_NONE
 *              none), then with an edge condition the pins of when= and until= (SQ_NONE none); flags: when='s edge
 *              (SQ_FS_EDGE_*) in bits 1:0, until='s in bits 3:2
 *            kind FSET_OFF (section 6): id = the set's index: the restores follow
 *            kind FSW (body, a task, finally, safe_state): id = the set's index, flags ON: switch it on, else off
 *            EXPR op (version 4): OP_FA u8 set: 1 while the set is on (known only during the run)
 *
 * ---- stimulus (version 5, phase 5c) ----
 * A program with a stimulus is version 5 (an older pod refuses it instead of skipping the steps it does not know).
 *   SEGS     a stimulus: u16 target (STR "instance.param", or a DAC output "3v3", "5v", "12v", "cal1"), u16 name (STR or
 *            0xFFFF), u8 flags (SQ_SG_REPEAT, SQ_SG_DAC: the target is a DAC output), u8 count of segment entries, u16 rate
 *            (a DAC output's rate=: an expression, SQ_NONE none), then count x 16 bytes, in pre-order (a seg_repeat, then
 *            its body):
 *              u8 shape (SQ_SH_*), u8 flags (SQ_SG_START: ramp start / noise mean given, SQ_SG_STEP: data steps),
 *              u8 items (seg_repeat: the top-level entries of its body), u8 0, 6 x u16 expr (SQ_NONE: left out):
 *              hold value, -, -, -, duration | step value | ramp start, end, -, -, duration | sine offset, amplitude,
 *              period, phase_deg, duration | saw low, high, period, -, duration | pulse low, high, period, duty, duration |
 *              noise mean, sigma, -, -, duration, seed | data times (LIST), values (LIST) | seg_repeat -, -, -, -, -, count
 *            Every expression is known before the run (numbers, constants, parameters).
 *            kind STIM (body, a task): id = the stimulus's index (0..3, program order), expr = its SEGS record
 *            kind STIM_STOP (body, a task, finally, safe_state): id = the index of the first stimulus on its target
 *            EXPR op (version 5): OP_SD u8 stimulus: 1 once the last stimulus started on that one's target has ended
 *            (repeat=False, past its segments); known only during the run
 * Version 7 (4.1.0): kind PRINT (setup, the body, a task, finally): print(...) or log(...), nargs u16 EXPR records
 *            (up to 8): the executor keeps the first 4 numbers as they are then, the result's prints[] the text.
 * ========================================================================== */
#ifndef SEQ_PROG_H
#define SEQ_PROG_H

#include <stddef.h>
#include <stdint.h>

#define SQ_VERSION        7u        /* the newest; a program with a print step; with a capture step 6; with a stimulus 5; with fault sets 4, else 3 */
#define SQ_VERSION_MIN    3u
#define SQ_PROG_MAX       16384u    /* bytes of one program */
#define SQ_SRC_MAX        16384u    /* bytes of source */
#define SQ_STEPS_MAX      512u
#define SQ_PARAMS_MAX     16u
#define SQ_LOCALS_MAX     64u
#define SQ_CHAIN_MAX      8u     /* locals that read locals, in a chain (seq_eval.c EV_DEPTH, seq_run.c deval) */
#define SQ_NAME_MAX       32u
#define SQ_HDR_SIZE       16u
#define SQ_NONE           0xFFFFu

enum { SQ_REC_PARAM = 1, SQ_REC_NUM, SQ_REC_STR, SQ_REC_BYTES, SQ_REC_LIST, SQ_REC_EXPR, SQ_REC_LOCAL,
       SQ_REC_STEP, SQ_REC_SEGS, SQ_REC_CAP };
enum { SQ_SEC_SETUP = 0, SQ_SEC_BODY = 1, SQ_SEC_FINALLY = 2, SQ_SEC_SAFE = 3, SQ_SEC_TASK = 4, SQ_SEC_MON = 5, SQ_SEC_FSET = 6 };
enum { SQ_K_CALL = 1, SQ_K_SLEEP, SQ_K_AT, SQ_K_CHECK, SQ_K_FAIL, SQ_K_RETURN,
       SQ_K_JUMP, SQ_K_BRANCH, SQ_K_LOOP, SQ_K_LOOP_END, SQ_K_DEADLINE, SQ_K_DEADLINE_END, SQ_K_SET,
       SQ_K_TASK, SQ_K_TASK_END, SQ_K_MON, SQ_K_MON_END, SQ_K_FSET, SQ_K_FSET_OFF, SQ_K_FSW,
       SQ_K_STIM, SQ_K_STIM_STOP, SQ_K_CAP, SQ_K_PRINT };
#define SQ_SF_ON_FAIL(f)  ((f) & 3u)   /* MON: 0 fault, 1 abort, 2 safe_state */
#define SQ_SF_WHOLE       0x04u  /* MON: the statement form (watches until the body ends) */
#define SQ_SF_JOIN        0x01u  /* TASK: the body's end waits until the task is done */
#define SQ_SF_ON          0x01u  /* FSW: switch on (else off) */
#define SQ_SF_RESTORE     0x02u  /* CALL gpio.release in a set's restores: the pin's state before the switch-on */
#define SQ_FSET_MAX       4u     /* fault sets of a program */
#define SQ_FSET_ACTS      8u     /* actions of one set */
#define SQ_FSET_ACTS_ALL  16u    /* actions of all sets */
#define SQ_FSET_NAME      15u    /* characters of a set's name */
#define SQ_STIM_MAX       4u     /* stimuli of a program */
#define SQ_STIM_SEGS      64u    /* segment entries of one stimulus (a seg_repeat and its body's entries each count) */
#define SQ_STIM_POINTS    256u   /* data points of a program */
#define SQ_SEG_SIZE       16u    /* a SEGS entry */
#define SQ_SG_REPEAT      0x01u  /* SEGS flags: the stimulus repeats until stimulus_stop */
#define SQ_SG_DAC         0x02u  /* SEGS flags: the target is a DAC output (at most one per program) */
/* CAP record (format 6, phase 5c-3): bp.capture(...) as a step, at most one per program, in the body.
     [3] flags: bits 0-1 the trigger's edge (0 none, 1 rising, 2 falling, 3 either), SQ_CP_REQUIRE, SQ_CP_ADC
     u16 la (STR: the channels as written, comma-separated: "5,LA6,ALARM"; SQ_NONE none), u16 adc source (STR: "ext",
     "cal1", "cal2", "current_in" or "" as routed; with SQ_CP_ADC), then expressions (SQ_NONE: not given): u16 rate_hz,
     adc_rate_hz, pre, post, timeout (s), the trigger's pin; 4 bytes of padding. The STEP is kind CAP, expr = the record. */
#define SQ_CAP_REC_SIZE   24u
#define SQ_CP_REQUIRE     0x04u  /* require_trigger=True */
#define SQ_CP_ADC         0x08u  /* the ADC is captured */
#define SQ_SG_START       0x01u  /* a SEGS entry's flags: ramp's start, noise's mean is given (else the value before) */
#define SQ_SG_STEP        0x02u  /* data: step interpolation */
enum { SQ_SH_HOLD = 1, SQ_SH_STEP, SQ_SH_RAMP, SQ_SH_SINE, SQ_SH_SAW, SQ_SH_PULSE, SQ_SH_NOISE, SQ_SH_DATA, SQ_SH_REPEAT };   /* = sensor_stim_int.h SH_* */
enum { SQ_FS_EDGE_NONE = 0, SQ_FS_EDGE_RISING, SQ_FS_EDGE_FALLING, SQ_FS_EDGE_EITHER };   /* FSET flags: when= bits 1:0, until= 3:2 */
#define SQ_TASK_MAX       3u     /* tasks of a program (with the body, 4 cursors) */
enum { SQ_MON_FAULT = 0, SQ_MON_ABORT, SQ_MON_SAFE, SQ_MON_SWITCH };   /* SWITCH: a fault set's when= or until= (5c) */
#define SQ_SF_WHEN        0x08u  /* MON with SWITCH: the set's when= (switch on), else its until= (off); the set in SQ_SF_SLOT */
#define SQ_MON_MAX        4u     /* monitors of a program */
#define SQ_MON_READS      2u     /* reads in one monitor's condition */
#define SQ_SAFE_STEPS_MAX 16u    /* steps of safe_state */
#define SQ_K_FLOW(k)      ((k) >= SQ_K_JUMP && (k) <= SQ_K_DEADLINE_END)
#define SQ_VARS_MAX       16u    /* variables (SET) of a program */
#define SQ_SF_BACK        0x02u  /* JUMP: a while loop's back edge */
#define SQ_SF_FAULT       0x02u  /* DEADLINE: expiry is a timing fault */
#define SQ_SF_WAIT        0x04u  /* DEADLINE: a polled bp.wait_for */
#define SQ_SF_POLL        0x02u  /* SLEEP: a polled wait's interval */
#define SQ_SF_WHILE       0x08u  /* LOOP, LOOP_END: a while loop (its iterations counted, no range) */
#define SQ_SF_SLOT(f)     (((f) >> 4) & 3u)
#define SQ_NEST_MAX       4u     /* loops (and deadlines) inside each other */
#define SQ_LOOP_MAX       10000u /* iterations of a run's loops, nested ones multiplied */
#define SQ_SF_RESULT      1u     /* a CALL whose reply is bound to a local */
#define SQ_EF_DEFER       1u     /* an EXPR that reads a result */
#define SQ_STEP_HDR       16u    /* a STEP record before its argument list */

/* value types: of a declared param, and of a value while evaluating */
enum { SQ_TY_NUM = 0, SQ_TY_STR, SQ_TY_BYTES, SQ_TY_LIST, SQ_TY_ANY, SQ_TY_NONE };

enum {
    SQ_OP_END = 0, SQ_OP_K, SQ_OP_P, SQ_OP_L, SQ_OP_RES,
    SQ_OP_NEG, SQ_OP_NOT,
    SQ_OP_ADD, SQ_OP_SUB, SQ_OP_MUL, SQ_OP_DIV, SQ_OP_FDIV, SQ_OP_MOD, SQ_OP_POW,
    SQ_OP_EQ, SQ_OP_NE, SQ_OP_LT, SQ_OP_LE, SQ_OP_GT, SQ_OP_GE, SQ_OP_AND, SQ_OP_OR,
    SQ_OP_ABS, SQ_OP_ROUND, SQ_OP_MIN, SQ_OP_MAX,
    SQ_OP_I, SQ_OP_BAND, SQ_OP_BOR, SQ_OP_BXOR, SQ_OP_SHL, SQ_OP_SHR, SQ_OP_BINV, SQ_OP_V,
    SQ_OP_FA, SQ_OP_SD,
};

/* ---- errors ---- */
enum {
    SEQ_OK = 0,
    SEQ_E_SYNTAX = 1,       /* seq_compile_error: syntax, names, types */
    SEQ_E_UNKNOWN_BUILTIN,  /* seq_unknown_builtin */
    SEQ_E_NOT_YET,          /* seq_not_supported_yet */
    SEQ_E_BAD_ARG,          /* seq_bad_argument */
    SEQ_E_TOO_MANY_STEPS,   /* seq_too_many_steps (also: the program does not fit) */
    SEQ_E_NOT_TIMED,        /* seq_step_not_timed */
    SEQ_E_TIME_BACKWARDS,   /* seq_time_backwards */
    SEQ_E_TOO_LONG,         /* seq_too_long */
    SEQ_E_TABLE,            /* seq_table_mismatch */
    SEQ_E_STEP,             /* a gate or handler refused a step (prepare): the BP code is in `bp` */
    SEQ_E_SCHEDULE,         /* seq_schedule_conflict: `step` collides with `other` on resource `res` */
    SEQ_E_LEVEL,            /* seq_level_not_met: `step` would run best effort, the run requires bounded */
    SEQ_E_CAPTURE,          /* seq_capture_unavailable: the run's capture cannot be armed; `bp` holds the reason */
    SEQ_E_WAIT,             /* seq_wait_unavailable: a wait_for step (`step`) or start_on (-1) cannot run; `bp` holds the
                               reason (gateware, pin, capture, trigger_out) */
    SEQ_E_OPTS,             /* prepare from a run request (seq_opts_t.run_json): an option is malformed; msg says which
                               (seq_cmd answers a plain error, as before the options moved into prepare) */
    SEQ_E_MONITOR,          /* seq_monitor_unavailable: a monitor (its MON step, `step`) cannot run; `bp` holds the reason
                               (kind, period, load, adc_route, adc_source, count) */
    SEQ_E_RESOURCE,         /* seq_resource_shared: `step` of `task` and `other` of `otask` use resource `bp` at once */
    SEQ_E_FSET,             /* seq_fault_set_unavailable: a fault set (its FSET step, `step`) cannot run; `bp` holds the reason
                               (too_many, action, latch_in_use, gateware, restore) */
    SEQ_E_STIM,             /* seq_stimulus_unavailable: a stimulus (its STIM step, `step`) cannot run; `bp` holds the reason
                               (target, too_many, segments, stim_loaded) */
};
/* timeline mode (seq_tl.h), apart from the list above so the two grow independently */
enum {
    SEQ_E_TL_STOPPED = 40,  /* seq_timeline_stopped: msg the reason */
    SEQ_E_TL_GAP,           /* seq_timeline_gap: step the n, other the expected one */
    SEQ_E_TL_FULL,          /* seq_timeline_full: step the free slots */
};
#define SEQ_MSG_MAX 144u
#define SEQ_FIX_MAX 144u
typedef struct {
    int      code;                 /* SEQ_E_* */
    uint16_t line, col;            /* 1-based, in the user's file (line_offset added) */
    int16_t  step;                 /* prepare: the step index, -1 when none */
    char     bp[16];               /* prepare: a handler's own code ("BP0012"), "" when none; SEQ_E_SCHEDULE: the resource;
                                      SEQ_E_CAPTURE: the reason (rate, memory, engine, gateware, board, bandwidth);
                                      SEQ_E_WAIT, SEQ_E_MONITOR: the reason */
    int16_t  other;                /* SEQ_E_SCHEDULE: the other step */
    uint8_t  res;                  /* SEQ_E_SCHEDULE: SEQ_RES_* */
    char     msg[SEQ_MSG_MAX];
    char     fix[SEQ_FIX_MAX];
    char     task[24], otask[24];  /* SEQ_E_RESOURCE: the two cursors ("body", a task's name or "task N") */
    uint16_t oline;                /* SEQ_E_RESOURCE: the other step's line */
} seq_err_t;

/* ---- compile ---- */

/* Work memory the compiler needs (the caller supplies it: no heap, no globals in the compiler). */
#define SEQ_CC_WORK 8000u   /* about 7790 bytes on the pod and in WASM (4.1.0: the call table, the places parsed later, the chains; 4.1.3: a chained comparison's place), about 7960 on a 64-bit host. From the heap while compiling */

/* Compile `src` into out. 0 or SEQ_E_*; err is filled on failure. `line_offset` is added to every
   reported line (the SDK passes the user's file line of the source's first line, minus 1). */
int seq_compile(void *work, size_t work_cap, const char *src, size_t len, int32_t line_offset,
                uint8_t *out, size_t out_cap, size_t *out_len, seq_err_t *err);

/* The arguments of seq_compile in one struct (the xip_seq table entry takes one pointer). */
typedef struct {
    void *work; size_t work_cap;
    const char *src; size_t len; int32_t line_offset;
    uint8_t *out; size_t out_cap; size_t *out_len;
    seq_err_t *err;
} seq_compile_args_t;

/* ---- reading a program ---- */
static inline uint16_t sq_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t sq_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline int sq_valid(const uint8_t *p, size_t n) {
    return n >= SQ_HDR_SIZE && p[0] == 'S' && p[1] == 'Q' && p[2] >= SQ_VERSION_MIN && p[2] <= SQ_VERSION && sq_u16(p + 8) == n;
}
static inline uint16_t sq_nsteps(const uint8_t *p)  { return sq_u16(p + 10); }
static inline uint8_t  sq_nparams(const uint8_t *p) { return p[12]; }
static inline uint8_t  sq_nlocals(const uint8_t *p) { return p[13]; }
static inline uint32_t sq_hash(const uint8_t *p)    { return sq_u32(p + 4); }

/* ---- values and the evaluator (seq_eval.c, internal flash; the compiler folds constants with it) ---- */
#if defined(SEQ_EVAL_CC)
/* The pod's compiler image has its own copy (seq_eval_cc.c): the two sequence images never call each
   other (xip_image.h), and the planner's image holds seq_eval.c. */
#define seq_eval      seq_eval_cc
#define seq_fmt_num   seq_fmt_num_cc
#define seq_fmt_us    seq_fmt_us_cc
#define seq_const_val seq_const_val_cc
#define seq_truthy    seq_truthy_cc
#elif defined(SEQ_EVAL_X)
/* And the seqx image (seq_eval_x.c): the result writer (seq_result.c, seq_cap_json.c). */
#define seq_eval      seq_eval_x
#define seq_fmt_num   seq_fmt_num_x
#define seq_fmt_us    seq_fmt_us_x
#define seq_const_val seq_const_val_x
#define seq_truthy    seq_truthy_x
#elif defined(SEQ_EVAL_T)
/* And the seqt image (seq_eval_t.c): a timeline's ops (seq_tl.c). */
#define seq_eval      seq_eval_xt
#define seq_fmt_num   seq_fmt_num_xt
#define seq_fmt_us    seq_fmt_us_xt
#define seq_const_val seq_const_val_xt
#define seq_truthy    seq_truthy_xt
#endif
/* In this order: 16 bytes on the pod (24 with t first), and the evaluator holds 16 of them in each frame of a chain
   of locals (seq_eval.c eval_at, on the hw worker's stack). */
typedef struct {
    double         num;      /* NUM */
    const uint8_t *p;        /* STR/BYTES: the bytes; LIST: n x f64, unaligned */
    uint16_t       n;        /* STR: length; BYTES: count; LIST: count */
    uint8_t        t;        /* SQ_TY_NUM, _STR, _BYTES, _LIST, SQ_TY_NONE (left out) */
} seq_val_t;

/* Where a read result's number comes from (after the run). Returns 0 and the number, or <0. */
typedef int (*seq_res_fn)(void *ctx, unsigned step, double *out);

typedef struct {
    const uint8_t   *prog;
    const seq_val_t *params;     /* bound values, nparams of them */
    const uint16_t  *locals;     /* expression offset of each local so far, 0xFFFF = not defined */
    uint8_t          nlocals;
    seq_res_fn       res;        /* NULL: a result is not known yet */
    void            *res_ctx;
    const int32_t   *loop;       /* the for loops' variables by slot (NULL: not known yet, SQ_OP_I defers) */
    const double    *vars;       /* the variables (SET) by slot (NULL: not known yet, SQ_OP_V defers) */
    uint16_t         vset;       /* which of them are set */
} seq_env_t;

#define SEQ_EV_OK     0
#define SEQ_EV_DEFER  1      /* the value depends on a read result that is not known yet */
#define SEQ_EV_ERR   (-1)    /* err text set */
/* Evaluate the EXPR record at `expr`. */
int seq_eval(const seq_env_t *env, uint16_t expr, seq_val_t *out, char *err, size_t err_cap);
/* A number as JSON text without printf (the pod's newlib-nano prints no floats; the WASM build
   must give the same bytes): whole numbers below 1e15 as integers, others with up to 12
   decimals and no trailing zeros. Writes a NUL; returns the length (cap-1 when cut). */
size_t seq_fmt_num(double v, char *out, size_t cap);
/* A time as a test writes it: 250 us, 1.5 ms, 10 ms, 2 s (its unit's value rounded to 3 decimals). */
size_t seq_fmt_us(double us, char *out, size_t cap);
/* The constant record at `off` as a value. */
void seq_const_val(const uint8_t *prog, uint16_t off, seq_val_t *out);
/* Python truthiness of a value. */
int seq_truthy(const seq_val_t *v);

/* The bit operators on whole numbers below 2^53 (Python's on int; shifts 0..63): seq_eval.c and the executor share it.
   0 and the value in *r, or -1. op SQ_OP_BINV takes x only. */
static inline int sq_bitop(unsigned op, double x, double y, double *r)
{
    const double lim = 9007199254740992.0;
    if (!(x > -lim && x < lim) || !(y > -lim && y < lim)) return -1;
    const int64_t a = (int64_t)x, b = (int64_t)y;
    if ((double)a != x || (double)b != y) return -1;
    int64_t q;
    switch (op) {
    case SQ_OP_BAND: q = a & b; break;
    case SQ_OP_BOR:  q = a | b; break;
    case SQ_OP_BXOR: q = a ^ b; break;
    case SQ_OP_BINV: q = ~a; break;
    case SQ_OP_SHL:  if (b < 0 || b > 63) return -1; q = (int64_t)((uint64_t)a << b); if ((q >> b) != a) return -1; break;
    case SQ_OP_SHR:  if (b < 0) return -1; q = b > 63 ? (a < 0 ? -1 : 0) : a >> b; break;
    default: return -1;
    }
    if (q >= (int64_t)lim || q <= -(int64_t)lim) return -1;
    *r = (double)q;
    return 0;
}

/* ---- the built-in table helpers shared by the compiler and prepare ---- */
int seq_builtin_find(const char *name);                 /* index or -1 */
const char *seq_builtin_closest(const char *name);      /* the nearest name, or NULL */

/* ---- prepare (seq_plan.c): bind, evaluate, turn every call into its JSON request, plan times ---- */
#define SEQ_PLAN_REQ_MAX 384u        /* bytes of one request */

#endif /* SEQ_PROG_H */
