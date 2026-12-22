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
#include "seq_split.h"
#include "seq_cap.h"
#include "sensor_def.h"   /* sd_stim_t: a stimulus's player */

/* The sequence clock: a free-running 32-bit counter at this rate (TIM5 on the pod); the executor
   extends it to 64 bits, so a run may last an hour. */
#define SEQ_TICKS_PER_S   250000000ull
#define SEQ_NS_PER_TICK   (1000000000ull / SEQ_TICKS_PER_S)
_Static_assert(1000000000ull % SEQ_TICKS_PER_S == 0, "ns <-> ticks conversions rely on a whole number of ns per tick");
#define SEQ_MAX_RUN_S     3600u
/* Within this many ticks of a deadline the executor spins instead of sleeping (1.5 ms). */
#define SEQ_SPIN_TICKS    375000ull
#define SEQ_REPLY_MAX     1792u
#define SEQ_RESULT_MAX    (24u * 1024u)
#define SEQ_RDATA_MAX     2048u   /* the reply steps' data objects, for the result; a step's: fpga_ts = its offset + 1 */
#define SEQ_PRINTS_MAX    64u     /* print() lines kept for the result (seq_print_t each, allocated by the planner) */
#define SEQ_PRINT_ROOM_NS 100000u /* a print runs the post operations (its reads' values) only this far or more before the next masked window */
#define SEQ_POOL_MAX      (24u * 1024u)

/* Standard or URL base64, padding optional. 0 ok, -1 malformed or out too small. */
int seq_b64_decode(const char *in, size_t n, uint8_t *out, size_t cap, size_t *out_len);

struct seq_run;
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
    /* A microsecond clock (32 bits, wraps every 71 min) that tells how many times the counter wrapped (every
       17.18 s) between two reads of it, so a stretch without a read longer than that keeps its time. NULL: the
       counter alone (one wrap at most between reads). */
    uint32_t (*us)(void);
    /* Between deadlines: let the pod do other work for about a millisecond (the hardware task's loop
       or vTaskDelay + watchdog). Nothing happens when this returns early. */
    void (*idle)(void *ctx);
    /* Has the run been aborted (abort command, connection lost)? */
    bool (*aborted)(void *ctx);
    /* A name from the wiring (run request map, else the pod's default profile): its value as "5",
       "LA5" or "3v3". 0 found, <0 unknown. */
    int (*wire)(void *ctx, const char *name, char *out, size_t cap);
    /* The same from the pod's default profile, asked when `wire` finds nothing. Set by the planner image for
       prepare only (seq_pod_wire, xip_seqp_mod.c), so the profile search runs from the W25Q. NULL: none. */
    int (*wire_profile)(const char *name, char *out, size_t cap);
    void *(*alloc)(size_t n);
    void (*release)(void *p);
    /* The result JSON of a finished run into out (the length, 0 when it cannot be built). On the pod this
       is seq_result_json inside the seqp image (xip_seq slot); without it the run's result has no step list. */
    size_t (*result)(void *ctx, const struct seq_run *r, char *out, size_t cap);
    /* Once, after setup and before t0, for a run with steps on the LA bank (seq_run_t.uses_la): what the
       first such step would do lazily and slowly (the profile's I/O voltage, 2 to 4 ms after a boot), so
       it does not make the first timed step late. NULL: nothing. */
    void (*before_body)(void *ctx);
    /* The hard steps' code into the instruction cache (seq_clock_warm): before a hard step when other code ran since
       the executor last did (the worker's loop between an async run's pumps, a sync run's tick, the wake timer).
       NULL: nothing. */
    void (*warm)(void *ctx);

    /* ---- split steps (phase 2; any may be NULL: every step then runs best effort) ---- */
    /* Prepare only, never during the run: the pod's split of one step (seq_split_pod.c), called in program
       order for every gpio / la_step request, with the step's section and planned time. f arrives holding
       the static split (seq_split_static). SEQ_SPLIT_BOUNDED (f is the frame to run), SEQ_SPLIT_BEST
       (run the handler at the deadline, why may say why), SEQ_SPLIT_REFUSE (the handler would refuse:
       code and why). begin/end around prepare: the pod saves and restores what it tried steps on.
       sec | SEQ_SEC_CHAINED: a body step with no sleep/at since the previous call; it runs once what it
       needs is free (schedule() moves it), so a step train before it has ended by then. */
    int  (*split_prep)(void *ctx, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t ccap,
                       char *why, size_t wcap);
    void (*split_session)(void *ctx, bool begin);
    /* The FPGA link's ns per bit now (0: SEQ_FPGA_BIT_NS). */
    uint32_t (*link_bit_ns)(void *ctx);
    /* The executor: mask interrupts (BASEPRI) and put them back; run a frame's hardware writes (interrupts
       masked: no waits without a bound, no allocation, no logging), 0 or <0 when a write timed out; apply
       its post operations afterwards on the worker (0, or <0 with why when the pin table disagreed). */
    uint32_t (*mask)(void *ctx);
    void (*unmask)(void *ctx, uint32_t prev);
    int  (*split_exec)(void *ctx, const seq_frame_t *f);
    int  (*split_post)(void *ctx, const seq_frame_t *f, double *value, char *why, size_t wcap);
    /* A frame with SEQ_FF_ASYNC left a transfer running after the window (an I2C write: split_exec started it
       and returned anything but -2): called with interrupts on until it is done, 1 still running, 0 done,
       <0 failed (the bus is recovered). stop: give up now (its time ran out). */
    int  (*split_poll)(void *ctx, bool stop);
    /* A frame with SEQ_FF_PRE: the hardware prepared just before the window, interrupts on (an ADC capture
       armed); 0, or <0: the step does not run (a fault). undo: the window failed after a good pre. */
    int  (*split_pre)(void *ctx, const seq_frame_t *f, bool undo);

    /* ---- the run's capture (phase 3, seq_cap.h; NULL: a run with `capture` is refused) ---- */
    /* Prepare only: what the plan needs from the pod (gateware, the ADC, a resident DAC waveform); 0, or <0
       with why: the capture engine is in use. NULL: the planner's defaults. */
    int  (*cap_facts)(void *ctx, seq_cap_facts_t *f, char *why, size_t wcap);
    /* The executor, interrupts on: SEQ_CAP_ARM before t0 (route the ADC, name the regions, the sentinel, the
       bus to the iCE40; 0 or <0), SEQ_CAP_STARTED right after the start write (0), SEQ_CAP_POLL after the
       body (1 recording, 0 done: la_got/adc_got set, -SEQ_CAPE_*), SEQ_CAP_STOP (end it now, keep
       la_got/adc_got samples; 0). */
    int  (*cap)(void *ctx, int op, seq_cap_t *c);

    /* ---- hard timing (phase 4, gateware v70; any NULL: no step runs hard) ---- */
    /* Prepare: does the gateware have the apply pulse (FPGA_FEATURE_STROBE)? NULL: seq_opts_t.hard_plan. */
    bool (*hard_avail)(void *ctx);
    /* Interrupts on. arm: STROBE_ARM with f's frames and the end byte (f NULL: disarm); 0 or <0. fire: the strobe's
       rising edge at counter tick `at` by the timer and DMA; 0, or <0 when `at` is too close or past. wait:
       1 the edge went out (the line is low again), 0 not yet, <0 it did not. status: STROBE_STATUS's 4 bytes
       (flags, apply count (4 bits), timestamp LE 16 bits: the last apply, unarmed edge or edge-latch edge); 0 or <0. */
    int  (*hard_arm)(void *ctx, const seq_frame_t *f);
    int  (*hard_fire)(void *ctx, uint32_t at);
    int  (*hard_wait)(void *ctx, uint32_t at);
    int  (*hard_status)(void *ctx, uint8_t st[4]);
    /* Waits (phase 4, wait_for and start_on): STROBE_EDGE with this byte (seq_split.h; 0 turns the latch off); 0 or
       <0. NULL: a wait is refused. */
    int  (*hard_edge)(void *ctx, uint8_t cfg);
    /* Fault sets switched by an edge (gateware v71: STROBE_EDGE bit 6 replays the armed frames on the edge, and BUSY
       shows the latch). avail (prepare): the gateware has it. hit: the latch fired (BUSY high while bit 6 is set): a GPIO
       read, no SPI frame (one would defer the replay). NULL: edge sets are refused. */
    bool (*fs_edge_avail)(void *ctx);
    int  (*fs_edge_hit)(void *ctx);
    /* Stimuli on emulated sensors (phase 5c). param (prepare): the running instance `inst` and its param `param`: 0 with
       its slot and the param's index, -1 no such instance running, -2 no such param, -3 a loaded stimulus (sensor_stimulus)
       drives that param now. tick (the executor's sensor tick, interrupts on): set each (slot, param) to its value, then
       what the sensor manager's poll does (fault durations, the loaded stimulus, the register images); 0 or <0. NULL: a
       stimulus is refused. */
    int  (*sensor_param)(void *ctx, const char *inst, const char *param, uint8_t *slot, uint8_t *pidx);
    int  (*sensor_tick)(void *ctx, unsigned n, const uint8_t *slot, const uint8_t *pidx, const double *val);
    /* Prepare only: one sensor tick's cost in us (the running instances' longest updates, measured). NULL: SEQ_TICK_NS
       per instance the stimuli drive. */
    uint32_t (*sensor_cost)(void *ctx);
    /* Prepare only: does the pod drive this LA pin now (an output, a bus or an emulation that drives it)? 1 yes, 0 no.
       Called in program order, so the steps before it count (split_prep follows them). NULL: not checked. */
    int  (*wait_pin)(void *ctx, unsigned la);
    /* bp.uart.wait_for: the soft UART on rx/tx at baud. CHECK (prepare): 0 when it can be used during the run (no UART
       session holds it), else <0. BEGIN: armed, its FIFO empty; 0 or <0. READ: the bytes received since, into buf (at
       most cap); their count, or <0. END: disarmed (when BEGIN armed it). NULL: refused. */
    int  (*uart)(void *ctx, int op, unsigned rx, unsigned tx, uint32_t baud, uint8_t *buf, size_t cap);
    /* bp.can.wait_for: the CAN bus's receive ring. BEGIN: 0 when CAN is started (the frames received before are
       dropped), else <0. READ: the next frame received, into buf as id (4 bytes, little endian), ext, length, data;
       its size, or 0 none. NULL: the wait faults. */
    int  (*can)(void *ctx, int op, uint8_t *buf, size_t cap);

    /* ---- safety (phase 5b) ---- */
    /* The run's connection: 1 when it closed (the net task saw its FIN, reset or error), else 0; *seen the count of
       commands received on it so far (the heartbeat: it changes when one comes). NULL: never lost, no heartbeat. */
    int  (*link)(void *ctx, uint32_t *seen);
    /* The wake timer: block until the counter reaches `at` (32 bits, at most SEQ_SPIN_TICKS ahead), letting the other tasks
       run; it may return early. NULL: the executor spins. */
    void (*sleep_until)(void *ctx, uint32_t at);
    /* Prepare only: an LA pin's state before the run (before setup): 0 or 1 the level of a driven output, -1 anything else
       (released). Set by the planner image around prepare (seq_pod_pin_before). NULL: released. */
    int  (*pin_before)(void *ctx, unsigned la);
    /* Queued commands the executor can answer itself (pings from other connections): at a dense stretch's yield and
       between a sync run's pumps. 0: none waited, 1: answered, 2: other commands wait (the yield goes back to the
       worker). With monitors running, a yield with nothing else waiting only sleeps to the next sample. NULL: 2. */
    int  (*serve)(void *ctx);
    /* The length of the command serve would answer next (0: none queued). Short ones (clock, polls, pings) take far
       less than a push: they have their own estimate. NULL: one estimate. */
    size_t (*head_len)(void *ctx);
    /* The instruction cache's misses since the last clear (clear: start again). The executor clears it after a hard
       step's status read and reads it at the next arm (timing.fpga.cache_misses). NULL: not reported. */
    uint32_t (*misses)(void *ctx, bool clear);
    /* A stimulus on a DAC output (phase 5c-2b; any NULL: refused). plan (prepare): the rate the waveform memory plays at for
       *rate S/s asked, the START_DAC divider on the wire and the DAC_CTRL SCLK flags; 0, -1 no DAC8554 or gateware without
       DAC_CTRL, -2 the analog module is off, -3 a DAC waveform or the control loop runs. code: channel ch's calibrated code
       for `volts` (prepare, and the executor's stop). load (prepare): the pod's DAC limits for [vmin, vmax] on `path` (-1,
       why), then the n codes into the waveform memory (-2). */
    int      (*dac_plan)(void *ctx, double *rate, uint16_t *div_wire, uint8_t *sclk);
    uint16_t (*dac_code)(void *ctx, int ch, double volts);
    int      (*dac_load)(void *ctx, const char *path, double vmin, double vmax, const uint16_t *codes, unsigned n, char *why, size_t wc);
} seq_hooks_t;
enum { SEQ_UART_CHECK = 0, SEQ_UART_BEGIN, SEQ_UART_READ, SEQ_UART_END };

/* STROBE_STATUS byte 0 (strobe_apply.v); * sticky, cleared by the read */
#define SEQ_HS_UNARMED   0x01u   /* * an edge with nothing armed */
#define SEQ_HS_ARMED     0x02u
#define SEQ_HS_REPLACED  0x04u   /* * an arm replaced an armed set */
#define SEQ_HS_DEFERRED  0x08u   /* * the edge came while the MCU's chip select was low: applied at its rise */
#define SEQ_HS_COLLISION 0x10u   /* * an MCU frame during a replay was dropped */
#define SEQ_HS_EDGE      0x20u   /* the edge latch fired (cleared by the next STROBE_EDGE) */
#define SEQ_HS_RUNNING   0x80u

#define SEQ_SPLIT_BOUNDED  0
#define SEQ_SPLIT_BEST     1
#define SEQ_SPLIT_REFUSE  (-1)

/* Run options (the run request's members; @on_pod options in the SDK). Pins as given: 1..14, "LA5" or a
   wiring name. */
typedef struct {
    char    trigger_out[24];          /* a 1 us trigger pulse at t0 on this pin ("" none) */
    char    mark_steps[24];           /* this pin toggles with every timed body step ("" none) */
    uint8_t require;                  /* SEQ_REQ_* */
    bool    allow_overlap;            /* schedule conflicts are warnings */
    bool    hard_plan;                /* no hard_avail hook (the WASM planner): plan hard steps (the gateware has it) */
    const char *capture;              /* the capture option's JSON object (NULL none); prepare only: NULL after it */
    char    start_on[24];             /* t0 is an edge on this pin ("" none): start_on {"la": n, "edge": ...} */
    uint8_t start_edge;               /* SEQ_EDGE_*: rising when 0 */
    uint32_t start_timeout_ms;        /* how long to wait for it (0: 10 s) */
    /* seq_cmd's run request (NULL: the members above as given). Prepare reads the options above, args, wiring and
       timeout_s from it (the parsing runs in the seqp image, not from internal flash): args_json is ignored, the
       wiring object is copied to `wiring` (wiring_cap bytes, "" when none), and a malformed option is SEQ_E_OPTS. */
    const char *run_json;
    char    *wiring;
    size_t   wiring_cap;
    /* phase 5b */
    uint32_t link_timeout_ms;         /* 0 off, 200..600000: the run's connection must send a command at least this often */
    uint32_t max_misses1;             /* 0 off, else max_misses + 1 (0..65535): the body stops at timing miss max_misses + 1 */
    bool     safe_any;                /* safe_state_on="any_fault": every fault that stops the body trips */
    const char *miss_ignore;          /* prepare only: the miss_ignore list's JSON text (static step indices), NULL none */
    bool     cap_split;               /* stop at the capture's plan (SEQ_PREP_MORE): the parts as on the pod (tests) */
} seq_opts_t;
enum { SEQ_REQ_NONE = 0, SEQ_REQ_BOUNDED, SEQ_REQ_HARD };

/* seq_pstep_t.flags, set by prepare for a check whose condition does not depend on a read: the executor
   does not evaluate it. */
#define SEQ_PF_CK_KNOWN  0x10u
#define SEQ_PF_CK_TRUE   0x20u
#define SEQ_PF_CK_ERR    0x40u
#define SEQ_PF_DECIDE    0x08u        /* moved later on some path: it came too soon after a decision (if, loop, deadline) */
/* The executor's time from a decision's planned time (the previous steps' end) to the next step's own work. */
#define SEQ_DECIDE_NS    20000u
/* Occurrences of steps a run keeps in full (a loop repeats steps): past it, the per-step counts (seq_ostat_t) and each
   step's last occurrence (seq_sres_t) remain; the result says steps_truncated. */
#define SEQ_OCC_MAX      128u

typedef struct {
    uint8_t  sec, kind, bi, flags;
    uint16_t line, col, expr, id;     /* expr/id as in the STEP record */
    uint16_t req_off, req_len;        /* the JSON command in the pool (CALL) */
    int8_t   pin;                     /* gpio read: the LA channel whose bit is the value */
    uint8_t  ret, vbit;               /* a read: SEQ_RET_* of the table, and whether the value is one bit of the reply */
    uint8_t  wedge;                   /* a wait (SEQ_XF_WAIT): SEQ_EDGE_*; dur_us is its timeout, pin its LA channel,
                                         comp_ns its detection budget (seq_wait_detect_ns). SEQ_EDGE_UART: pin the RX
                                         pin, lo the TX pin, hi the baud rate, key_off the pattern (a length byte, then it).
                                         SEQ_EDGE_CAN: key_off a length byte, then the id (4 bytes, little endian),
                                         ext and the data the frame starts with */
    uint16_t key_off;                 /* the pool offset of "reply key\0scale", for a value read */
    uint64_t t;                       /* planned time of the step in ticks from the section's start */
    /* phase 2 */
    uint8_t  level;                   /* SEQ_LV_* */
    uint8_t  res;                     /* SEQ_RES_* (0 none) */
    uint8_t  xf;                      /* SEQ_XF_* */
    uint8_t  late_max_100ns;          /* bounded: the class bound, 100 ns units */
    int16_t  conflict;                /* the step it collides with (allow_overlap), -1 none */
    uint16_t frame;                   /* bounded: pool offset of its seq_frame_t; else a mark frame or SQ_NONE */
    uint32_t win_ns;                  /* bounded: guard + the frame's exec time (the masked window); hard: the arm */
    uint32_t comp_ns;                 /* bounded: issue to effect (an I2C power step: about 0.28 ms) */
    uint32_t dur_us;                  /* its resource stays busy this long after the effect */
    uint16_t lat_hclk;                /* hard: the strobe edge to the effect, half FPGA clocks */
    uint16_t replay_extra_ns;         /* additional wait after effect + minimum status delay */
    uint32_t bcomp_ns;                /* hard: the bounded comp_ns (the fallback when the arm or the sync fails);
                                         comp_ns is then the strobe edge to the effect, win_ns the arm's link time */
    /* phase 5: control flow. t of a flow step is its logical time (the cursor: flow steps take no time of their own) */
    uint16_t tgt;                     /* JUMP, BRANCH (false), LOOP (empty or done: after LOOP_END), LOOP_END (back: LOOP + 1),
                                         DEADLINE (its DEADLINE_END) */
    uint8_t  slot;                    /* LOOP, LOOP_END, DEADLINE, DEADLINE_END: the slot */
    uint8_t  nest;                    /* the loops around the step (its result's iter has this many entries) */
    int64_t  dj;                      /* ticks t0 moves by when the jump is taken (DEADLINE: its length in ticks) */
    int32_t  lo, hi, inc;             /* LOOP: range(lo, hi, inc). FSET with an edge condition: lo the LA pin of when=, hi
                                         of until= (0 none), wedge the edges (SQ_FS_EDGE_* in bits 1:0 and 3:2) */
    uint16_t dyn;                     /* CALL: 1 + the pool offset of its run-time arguments (a count byte, then
                                         seq_dyn_t from +4); 0 none */
    uint64_t dec;                     /* prepare only: a flow step's decision time (ticks; the steps before it are done) */
    /* phase 5b */
    uint8_t  sf;                      /* SEQ_S5_* */
    int8_t   md;                      /* max_duration: the output's entry (seq_md_t) the step writes, -1 none */
    uint32_t md_us;                   /* a CALL's max_duration (us, 0 none) */
} seq_pstep_t;
#define SEQ_S5_MISS_IGNORE 0x01u      /* miss_ignore: its timing misses do not count for max_misses */
#define SEQ_S5_MD_START    0x02u      /* starts (or restarts) its output's max_duration timer */
#define SEQ_S5_MD_CLEAR    0x04u      /* puts its output back to its default: the timer stops */
#define SEQ_S5_FLOAT       0x08u      /* tasks: its time is not fixed on the body's t0 (a wait or a decision before it in its
                                         cursor, or in the body before its task) */
/* Tasks (phase 5b): in prepare and the run a task's steps carry section SEQ_SEC_T0 + the task's index (the program's
   section 4), so a pass over one section walks one cursor's steps. */
#define SEQ_SEC_T0         7u   /* after the program's sections (SQ_SEC_FSET is 6) */
#define SEQ_TIMED(sec)     ((sec) == SQ_SEC_BODY || (sec) >= SEQ_SEC_T0)
#define SEQ_XF_TRIGGER  0x01u         /* a trigger_out step */
#define SEQ_XF_MARK     0x02u         /* carries the mark_steps toggle */
#define SEQ_SEC_CHAINED 0x80u       /* split_prep's sec: chained (see split_prep) */
#define SEQ_SEC_ALONE   0x40u       /* split_prep's sec: plan it on the state now and keep none of its effect (safe_state's
                                       steps, a monitor's reads: they may never run, or run any number of times) */
#define SEQ_SEC_MD      0x20u       /* split_prep's sec (with ALONE): a max_duration reset, run only after the step that set the
                                       output: a dac_out finds its path routed and the DAC holding a level */
#define SEQ_XF_CHAIN    0x04u         /* no sleep/at before it: moved to run right after the previous step's resource is free */
#define SEQ_XF_WAIT     0x08u         /* bp.wait_for: the executor waits for the edge; the steps after it are on its time */
#define SEQ_XF_REACT    0x10u         /* moved to the reaction time after a wait's (or start_on's) edge */
#define SEQ_XF_LATCH    0x20u         /* its write also sets the next step's edge latch (a wait right after it) */
#define SEQ_XF_ARMED    0x40u         /* a wait whose latch is set before the step before it (SEQ_XF_LATCH or _PRELATCH) */
#define SEQ_XF_PRELATCH 0x80u         /* the executor sets the next step's edge latch before it runs (a wait right after it
                                         whose edge it may cause: a best-effort or an I2C step) */

/* A call's argument known only during the run (a variable, a loop variable, a read result): its expression and where
   its number goes in the request (the template holds a one-character placeholder there). Such a call runs best effort,
   its request written just before it runs. */
#define SEQ_DYN_MAX 4u
enum { SEQ_DYN_NUM = 0, SEQ_DYN_INT, SEQ_DYN_BOOL, SEQ_DYN_BOOL01 };
typedef struct { uint16_t expr, pos; uint8_t fmt, pad; uint16_t pad2; int32_t scale; } seq_dyn_t;

/* The outcome of one step. */
typedef struct {
    double   value;                   /* a read's number (RESULT steps) */
    int32_t  late_us;                 /* how late the step ran after its time */
    int32_t  late_ns;                 /* the same in ns (bounded steps: issued against deadline - comp) */
    int32_t  issued_us, end_us;       /* when the command started and ended, from the section's start (t0 then) */
    int32_t  anchor_us;               /* flow programs, the body: t0 then, from the body's first t0 (jumps, waits and late
                                         decisions move it); the result's times add it */
    uint16_t masked_ns;               /* bounded: how long interrupts were masked (at most 65535) */
    uint8_t  ran;                     /* 0 not run, 1 ok, 2 failed (a wait: timed out) */
    uint8_t  hard;                    /* SEQ_HR_*: how a hard step went */
    char     code[8];                 /* a refusal's BP code */
    int64_t  fpga_ts;                 /* hard: the effect on the FPGA counter (24 MHz, extended from the run's sync edge);
                                         a wait: its edge */
    uint16_t iter[SQ_NEST_MAX];       /* the loops' iteration numbers when it ran (outermost first) */
} seq_sres_t;
/* ---- safety (phase 5b) ---- */
#define SEQ_MON_MAX          SQ_MON_MAX
#define SEQ_MD_MAX           8u          /* outputs with a max_duration timer */
#define SEQ_SAFE_SLEEP_MAX_MS 100u       /* safe_state's sleeps together */
#define SEQ_WAKE_MIN_NS      80000u      /* the executor sleeps (the wake timer) when its next item is further away */
#define SEQ_WAKE_EARLY_NS    50000u      /* and wakes this long before it */
#define SEQ_TASK_START_NS    80000u      /* tasks: t0's extra lead for a TASK step before the first timed steps (its start, switches) */
#define SEQ_TASK_SWITCH_NS   25000u      /* tasks: a switch between cursors (cold code), after another cursor's step */
#define SEQ_YIELD_NS         20000000u   /* the executor spins at most this long, then yields one tick (network, watchdog) */
#define SEQ_WARM_NS          40000u      /* the warm hook (about 16 us: 6 KB of lines from flash) only this far before a hard step */
#define SEQ_YIELD_HARD_NS    100000000u  /* and past this, it yields even with a timed step close (that step may be late) */
#define SEQ_YIELD_MON_NS     20000u      /* with monitors: the yield sleeps to the next sample instead, when it is this far */
#define SEQ_WAIT_POLL_GAP_NS 2500000u   /* an edge wait's polls further apart: its timestamp is not exact */
#define SEQ_ASYNC_LOOP_NS    3000000u   /* async: the worker's loop and tick may take this long between two pumps */
#define SEQ_WAKE_STEP_NS     500000u     /* never closer to a step than this: the last stretch is spun (the code stays cached) */
#define SEQ_MON_GPIO_NS      20000u      /* a GPIO monitor sample's executor time (the read frame, the guard, the check; bench
                                            2c262570 7p: read_ns 0.2 + 11.1 + 1.4 + 3.2 us at the most) */
#define SEQ_MON_ADC_NS       150000u     /* an ADC monitor sample's (the arm, the burst, the read back; bench 9p: read_ns 16.4 +
                                            27.5 + 84.6 + 3.4 us at the most, 132 us: at 100 us a sample ran 30 us into the room
                                            of the step after it) */
#define SEQ_MON_START_NS     50000u      /* monitors: t0's extra lead (their scopes' start and the first sample's check run as
                                            cold code right before the first timed step: bench 7p/9p, a bounded step at t0 ran
                                            3.9 us late and a hard one missed its edge, every run) */
#define SEQ_FS_POST_NS       5000u       /* a fault set's bounded action: its table update after the frame */
#define SEQ_FS_BEST_NS       300000u     /* a fault set's best-effort action (bp.sensor.fault, bp.can.fault): its handler */
#define SEQ_TICK_HZ          100u        /* the sensor tick (stimuli): its fastest rate (and the noise segments' grid) */
#define SEQ_TICK_NS          400000u     /* and its cost per sensor instance it steps, when the pod cannot measure it */
#define SEQ_TICK_MARGIN_PCT  125u        /* the measured cost (sensor_cost: the instances' steady-state updates) x this, */
#define SEQ_TICK_LOAD_PCT    25u         /* the tick's share of the executor, besides the monitors' 40 %: its period (10-100 ms) */
#define SEQ_TICK_FIXED_NS    50000u      /* plus this (the stimuli's values, the poll's other instances) */
#define SEQ_TICK_SLIP_NS     50000u      /* a tick later than this slipped (its values are at the tick's own time) */
#define SEQ_MON_TICK         4u          /* seq_mon_t.on_fail of the sensor tick (after the program's monitors) */
#define SEQ_MON_LOAD_PCT     40u         /* the monitors together, of the executor */
#define SEQ_MON_COLD_NS      10000u      /* a sample's room before a timed step's window: the step's code runs cold after it
                                            (bench: a hard step's prep 9.9 us after samples, 3.2 us without) */
#define SEQ_LINK_TIMEOUT_MIN_MS 200u
#define SEQ_LINK_TIMEOUT_MAX_MS 600000u
/* Why the body stopped on an emergency: what runs safe_state (seq_run_t.trip). */
enum { SEQ_TRIP_NONE = 0, SEQ_TRIP_MONITOR, SEQ_TRIP_LINK, SEQ_TRIP_ABORT, SEQ_TRIP_TIMEOUT, SEQ_TRIP_MAX_DURATION,
       SEQ_TRIP_MAX_MISSES, SEQ_TRIP_FAULT };
/* A monitor: its plan (prepare) and its run. */
typedef struct {
    uint16_t step;                    /* its MON step */
    uint16_t rd[SQ_MON_READS];        /* its reads (section mon) */
    uint8_t  nrd, on_fail, confirm, whole;
    uint8_t  adc;                     /* reads the ADC */
    uint16_t name;                    /* STR offset or SQ_NONE */
    uint32_t every;                   /* ticks */
    uint32_t cost_ns;
    uint32_t sw_ns;                   /* a fault set's when=/until=: the switch a sample may run (its actions or restores) */
    /* the run */
    uint8_t  state;                   /* 0 not started, 1 sampling, 2 ended */
    uint8_t  run;                     /* violating samples in a row */
    uint8_t  tripped;                 /* its confirmed violation acted (fault, abort, safe_state) */
    uint64_t due, start, end;         /* ticks: the next sample, the scope (end UINT64_MAX: to the body's end) */
    uint64_t last;                    /* the last sample's tick */
    uint32_t hold0;                   /* the run's hold (ticks) at the last sample */
    uint32_t samples, violations, slipped, errors;
    uint32_t max_gap, max_slip;       /* ticks */
    int32_t  max_gap_at;              /* us from t0: the sample that began the longest gap */
    uint32_t gaps;                    /* gaps over 2 x every (monitor_gap) */
    uint32_t rd_max[4];               /* ticks, the most a sample took: the reads' pre (an ADC's arm), write, post, the check */
    int64_t  first_viol;              /* the first confirmed violation's sample (ticks from t0b), -1 none */
    float    first_value[SQ_MON_READS], vmin[SQ_MON_READS], vmax[SQ_MON_READS];
} seq_mon_t;
/* An output with a max_duration timer. */
typedef struct {
    uint8_t  kind;                    /* SEQ_MDK_* */
    uint8_t  id;                      /* the LA pin, the DAC path, the rail */
    uint16_t reset;                   /* pool offset of the reset request (its default), NUL-terminated */
    uint16_t frame;                   /* its bounded frame (a GPIO level the body only writes levels to), SQ_NONE: the request */
    uint16_t step;                    /* the step that (re)started the timer last */
    uint8_t  active, expired, at_end;
    uint32_t limit_us;
    uint64_t set, expiry, reset_at;   /* ticks */
} seq_md_t;
enum { SEQ_MDK_GPIO = 1, SEQ_MDK_DAC, SEQ_MDK_RAIL, SEQ_MDK_CURRENT };

/* A static step's occurrences over the run (programs with control flow). */
typedef struct {
    uint32_t n;                       /* occurrences */
    uint32_t faults;
    int32_t  late_min_ns, late_max_ns;
    int64_t  late_sum_ns;
} seq_ostat_t;
/* One kept occurrence (the first SEQ_OCC_MAX). */
typedef struct {
    seq_sres_t r;
    uint16_t   step;
} seq_occ_t;
/* A wait's outcome in its seq_sres_t: issued_us when its latch was set and end_us when the executor saw the edge
   (both on the timeline before it), value the move of every later step (us, the edge minus the wait's planned
   time, plus late_ns), hard SEQ_HR_APPLIED when the edge's time is the FPGA's timestamp (else the time the executor
   saw it), late_ns how much later than its detection budget the executor saw the edge (a step before the wait still
   ran: the steps after it keep their reaction time from when it was seen, so they are that much later on the edge). */
#define SEQ_HR_APPLIED   0x01u        /* the strobe applied the armed frames */
#define SEQ_HR_BROKEN    0x02u        /* guarantee_broken: off the plan by more than SEQ_HARD_TOL_NS, or not applied as armed */
#define SEQ_HR_FALLBACK  0x04u        /* the arm or the sync failed: the frame ran bounded at its time */
#define SEQ_HR_MISS      0x08u        /* a timeline item off its level's bound (a miss, step_done) */

/* A cursor's state (tasks, phase 5b): in seq_run_t for the running one, saved in seq_cur_t by the others (one memcpy). */
#define SEQ_CUR_FIELDS \
    uint64_t t0;                      /* extended tick count at the section's start */ \
    uint64_t dl[SQ_NEST_MAX], dls[SQ_NEST_MAX];   /* the deadlines by slot: expiry and start (ticks) */ \
    uint64_t dl_min;                  /* the first expiry among them */ \
    uint64_t w_set, w_dl;             /* the latch was set at; the wait times out at */ \
    uint64_t u_last, u_spin0;         /* a UART/CAN wait: the last poll that read bytes; when its polling without a break began */ \
    uint64_t w_poll;                  /* the edge wait's last status read (a gap over a counter period: not exact) */ \
    uint64_t w_sync;                  /* the edge wait's last sync edge (the anchor kept fresh between polls), 0 none */ \
    uint64_t w_pre;                   /* the step before the wait set the latch at this tick (0: the wait sets it) */ \
    int32_t  lv[SQ_NEST_MAX];         /* the for loops' variables by slot */ \
    uint16_t lc[SQ_NEST_MAX];         /* and their iteration numbers */ \
    uint16_t dl_step[SQ_NEST_MAX]; \
    uint16_t next; \
    uint16_t pend;                    /* the end of the running phase's steps (its section's range) */ \
    uint16_t post_next;               /* the first step whose post operations have not run */ \
    uint16_t ent;                     /* 1 + the step whose occurrence was entered last */ \
    uint8_t  dmask;                   /* the deadlines that run */ \
    uint8_t  wst;                     /* 0 none, 1 start_on's edge, 2 a wait_for step's (r->next) */ \
    bool     wslow;                   /* the wait idles between polls (its timeout is over SEQ_WAIT_SPIN_MAX_US) */
enum { SEQ_CS_IDLE = 0, SEQ_CS_RUN, SEQ_CS_DONE, SEQ_CS_CANCELLED, SEQ_CS_FAILED };
typedef struct {
    struct { SEQ_CUR_FIELDS } s;
    uint64_t end, at;                 /* end: its logical end (end_t); at: when it wants the executor next (its next item's
                                         start), UINT64_MAX while the body waits for joined tasks */
    uint64_t t_start, t_end;          /* ticks */
    uint8_t  state;                   /* SEQ_CS_* */
} seq_cur_t;
#define SEQ_CP_MAX 8u                 /* conflicts_possible kept (the plan's) */
typedef struct {
    seq_cur_t c[1u + SQ_TASK_MAX];    /* [0] the body, [k] task k (1..3) */
    uint16_t  task_step[SQ_TASK_MAX]; /* each task's TASK step (in the body) */
    uint16_t  end_step[SQ_TASK_MAX];  /* and its TASK_END (its range's end) */
    uint8_t   ntask, ncp;
    uint16_t  cp[SEQ_CP_MAX][2];      /* conflicts_possible: pairs of steps of two cursors that may meet at run time */
    uint16_t  coll[];                 /* per step: 1 + the step of another cursor it waited for (collided_with), 0 none */
} seq_tasks_t;

/* One print() line as it ran: its step, its time (us from its section's start; the body's first t0 in the body) and the
   numbers among its values then (mask: which values, in order). The result writer formats the line. */
typedef struct {
    int32_t  t_us;
    uint16_t step;
    uint8_t  mask, miss;              /* miss: values whose read was not in yet (shown as ?) */
    double   v[4];
} seq_print_t;

/* Fault sets (phase 5c, program section 6): each set's step lists and its switches. On the run's heap, allocated by
   seq_fs_prep (the seqx pass) when the program has sets. */
#define SEQ_FS_SW 8u                  /* switches kept per set for the result (the rest counted) */
typedef struct {
    int32_t  t_us;                    /* from the body's first t0 */
    uint16_t step;                    /* the FSW step, SQ_NONE: the run switched it off (after safe_state, before finally, at the end) */
    uint8_t  on;
    uint8_t  cur;                     /* the cursor that switched it: 0 the body, k task k */
    uint8_t  src;                     /* SEQ_FSS_*: what switched it */
    uint16_t took_us;                 /* the switch's own time: its actions or restores and the posts before them */
    uint8_t  edge;                    /* an edge's switch: SEQ_FSE_* */
    uint16_t t_ns;                    /* t_us's fraction (ns): an edge's time is the FPGA's */
} seq_fsw_t;
enum { SEQ_FSS_STEP = 0, SEQ_FSS_END, SEQ_FSS_WHEN, SEQ_FSS_UNTIL, SEQ_FSS_DURATION };
#define SEQ_FSE_EDGE     0x01u        /* the gateware switched it on the edge (t_us: the edge's FPGA timestamp) */
#define SEQ_FSE_DEFERRED 0x02u        /* the replay waited for an SPI frame of the MCU's (STROBE_STATUS deferred) */
#define SEQ_FSE_LATE     0x04u        /* the executor saw the latch only after the set's state changed (not replayed) */
#define SEQ_FSE_TIMED    0x08u        /* duration='s switch-off, replayed by the strobe at its time (hard, not an edge) */
typedef struct {
    uint16_t fset, off0, end;         /* its FSET step (the actions follow), its FSET_OFF (the restores follow), past them */
    uint16_t nsw, noop;               /* switches, switches to the state it was in */
    uint32_t dur;                     /* duration= (ticks, 0 none): on that long after each switch-on */
    uint64_t off_due;                 /* the duration's switch-off (ticks, UINT64_MAX none) */
    seq_fsw_t sw[SEQ_FS_SW];
} seq_fset_t;
/* The edge set (seq_run_t.fs_edge): its arm images, the actions' FPGA frames (on) and the restores' (off, with until= an
   edge), each [n][bytes]... at most SEQ_HARD_BUF - 1 bytes; the steps they cover (bit j: the list's j-th step) run
   only their table updates after the edge. The other steps run from the executor when it sees the latch. */
#define SEQ_FS_EDGE_POLL_NS 50000u    /* the executor reads BUSY (the latch) this often while the set is armed */
#define SEQ_CAP_POLL_ROOM_NS 20000u  /* a capture step's latch poll runs only this far or more before a step's start */
enum { SEQ_FSA_OFF = 0, SEQ_FSA_ON, SEQ_FSA_OFF_LIST, SEQ_FSA_TIMED };   /* armed: nothing, the on image (when=), the off
   image (until= an edge), the off image for duration='s end (the strobe fires it at off_due) */
/* duration='s hard end: the executor takes the item this long before off_due, fires the strobe at it, and reads the
   status after the replay (its own busy time: no frame of the MCU's can collide with the replay). */
#define SEQ_FS_HOFF_LEAD_NS 60000u
typedef struct {
    uint8_t    n, on;                 /* the sets, the ones on (bit k) */
    uint16_t   safe_end;              /* where safe_state's steps end (the first FSET step) */
    seq_fset_t s[SQ_FSET_MAX];
    uint8_t    eimg[2][SEQ_HARD_BUF], elen[2], ecov[2];   /* [1]: until= an edge, or duration= (no until= edge) */
    uint16_t   replay_ns[2];          /* entire list, from strobe to earliest status read */
    uint8_t    ecfg[2];               /* STROBE_EDGE's byte for when= and until= (bit 6 set; 0 none) */
    uint8_t    armed, fired;          /* SEQ_FSA_*; when= fired once (it switches once) */
    uint64_t   epoll;                 /* the next latch poll (ticks, UINT64_MAX none) */
    uint64_t   etick;                 /* fs_switch from the latch: the edge's tick, its SEQ_FSE_* and the steps the replay ran */
    uint8_t    eflags, ecur;
    uint8_t    stop;                  /* the body ended: never armed again */
} seq_fsets_t;

/* Stimuli on emulated sensors (phase 5c, version 5): one block on the run's heap (seq_stim_prep, the seqx pass): the table,
   then each stimulus's player program (sensor_stim_int.h, 8-byte aligned). The sensor tick (a monitor entry with on_fail
   SEQ_MON_TICK, after the program's monitors) steps the running ones. */
enum { SEQ_STS_IDLE = 0, SEQ_STS_RUN, SEQ_STS_END, SEQ_STS_STOP };
typedef struct {
    sd_stim_t st;                     /* the player (sensor_stim.c) */
    uint16_t  step, tgt_str, name;    /* its STIM step, its target and name (STR offsets, name SQ_NONE none) */
    uint8_t   slot, pidx;             /* the sensor instance's slot and the param's index */
    uint8_t   tgt;                    /* the first stimulus on the same target (the stops and stimulus_done) */
    uint8_t   state;                  /* SEQ_STS_* */
    uint8_t   repeat, stop_step;      /* stopped by: 1 a stimulus_stop step, 2 another stimulus on the target, 3 the run's end
                                         (a DAC's: the body's end), 4 bp.dac_stop */
    uint64_t  start;                  /* ticks */
    int32_t   start_us, stop_us;      /* from the body's first t0 (-1 none) */
    uint32_t  ticks, late;            /* ticks it was stepped by, of them late by more than a period */
    double    dur;                    /* one pass (s) */
    double    last;                   /* the last value it set */
    /* a stimulus on a DAC output (5c-2b): the waveform memory plays it, a timer or a stop writes the level it ends on */
    uint8_t   dac;                    /* 1 + the DAC8554 channel (0 3v3, 1 5v or cal1, 2 12v); 0 a sensor's */
    uint16_t  code_end;               /* the program's last sample */
    uint16_t  n, nreal;               /* samples in the waveform memory; of them the program's (the rest repeat the last) */
    int32_t   end_late_us;            /* the end's or stop's level write after its time (-1 none) */
    double    rate;                   /* the rate it plays at (S/s) */
    double    tstep;                  /* the program's seconds per sample (repeat: one pass / n) */
} seq_stim_t;
typedef struct {
    uint8_t    n, ninst;              /* stimuli, sensor instances they drive */
    uint8_t    last[SQ_STIM_MAX];     /* by target (seq_stim_t.tgt): 1 + the stimulus started on it last, 0 none */
    int8_t     dac;                   /* the stimulus on a DAC output (one per program), -1 none */
    uint32_t   tick_max;              /* ticks: the longest tick */
    uint32_t   tick_plan_ns;          /* what prepare planned one tick at */
    uint8_t    tick_hz;               /* and its rate (100, 50, 40, 20, 10) */
    uint64_t   dac_due;               /* the DAC stimulus's end: its last level written then (ticks, UINT64_MAX none) */
    seq_stim_t s[SQ_STIM_MAX];
} seq_stims_t;
/* seq_pstep_t.md of a step the DAC stimulus's bookkeeping follows (its STIM step: started; a bp.dac_stop: it ended) */
#define SEQ_MD_STIM 0x7F
bool seq_stim_done(const struct seq_run *r, unsigned k);   /* stimulus_done (seq_run.c) */
/* A step the planner places like a call: a call, or a stimulus on a DAC output (its STIM step has the start frame). */
static inline bool seq_placed(const seq_pstep_t *st) { return st->kind == SQ_K_CALL || (st->kind == SQ_K_STIM && st->frame != SQ_NONE); }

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
    char       *rdata;                /* the data objects of the steps that return a reply (SEQ_RDATA_MAX, on the first) */
    uint16_t    rdata_len;
    seq_print_t *prints;              /* print() lines (SEQ_PRINTS_MAX, when the program prints) */
    uint8_t     nprint;
    uint8_t     pr_on, pr_pend;       /* print_now: a read whose post is still to run refuses (res_cb) */
    uint32_t    prints_dropped;       /* print() lines past SEQ_PRINTS_MAX (or no heap) */
    /* execution */
    uint8_t     phase;                /* SEQ_PH_*: 0 setup, 1 body, 2 finally, 3 safe_state, 4 done */
    struct { SEQ_CUR_FIELDS };        /* the running cursor's (tasks: the others' in tk->c) */
    uint32_t    last_ticks;
    uint64_t    hi;
    uint64_t    sync_ext;             /* the counter (extended) at the last clock_sync */
    uint32_t    last_us;              /* h.us at the last clock_sync (with us_on) */
    bool        us_on;
    uint16_t    body_t0_idx;
    bool        started_body;
    bool        uses_la;              /* a step of class F or B (prepare): before_body runs */
    bool        failed;
    bool        aborted;
    uint16_t    fault_step;
    char        fault_code[8];
    char        fault_msg[96];        /* the fault's text when it is not one of the result's (fault_id 0) */
    uint8_t     fault_id;             /* SEQ_FM_*: the result writes its text (seq_result.c), not internal flash */
    uint32_t    run_id;
    uint64_t    total_ticks;
    uint64_t    timeout_ticks;        /* the body may run this long (0: no limit) */
    bool        timed_out;
    uint64_t    started_ticks;
    int       (*res_fn)(void *ctx, unsigned step, double *out);   /* a read's number (seq_run.c), for seq_result.c */
    char       *result;               /* the result JSON, built when the run ends */
    uint32_t    result_len;
    /* phase 2 */
    seq_opts_t  opts;
    uint32_t    lead[3];              /* ticks between a section's start and its t0 (the first window's lead) */
    uint16_t    pre_frame;            /* pool offset of the frame run before the body's t0 (mark pin), SQ_NONE */
    uint16_t    trig_frame;           /* pool offset of the trigger_out frame at t0, SQ_NONE */
    int16_t     trig_step;            /* >= 0: the frame rides in this step's write instead (it came too soon) */
    uint16_t    trig_comp_ns, trig_win_ns;
    seq_sres_t  trig_res;
    bool        trig_done;
    int8_t      trig_la, mark_la;
    bool        trig_post;            /* the trigger's post operations are pending */
    bool        mark_dirty;           /* the mark pin was driven: put it back low when the body ends */
    uint32_t    post_max_ns;          /* the longest run of post operations between two steps (result: timing.max_post_ns) */
    int16_t     async;                /* the step whose transfer still runs after its window (SEQ_FF_ASYNC), -1 none */
    uint64_t    async_dl;             /* ticks: it is stopped (a fault) when not done by then */
    /* phase 3 */
    seq_cap_t   cap;                  /* the run's capture (state SEQ_CAPS_OFF: none) */
    uint32_t    prep_bit_ns;          /* prepare: the FPGA link (its last part reads it) */
    uint64_t    cap_dl;               /* ticks: the capture must have ended by then */
    /* phase 4: hard timing. The FPGA counter against the sequence clock: hk FPGA clocks a tick, from the sync edge
       (hs_*) and the latest apply (hl_*); ht0 the body's t0 on the FPGA counter. */
    uint16_t    nhard;                /* hard steps planned */
    bool        hard_ok;              /* the sync edges worked: hard steps run hard */
    int8_t      fs_edge;              /* the fault set switched by an edge (-1 none): the latch and the arm buffer are its
                                         for the whole body */
    uint8_t     hcount;               /* the gateware's apply count (4 bits) after the last read */
    double      hk, ht0;              /* for the result and the cache: the run itself uses the integers below */
    uint64_t    h_kq, h_rq;           /* FPGA clocks a tick (Q48), ticks an FPGA clock (Q32) */
    int64_t     ht0_q;                /* ht0, Q16 clocks */
    uint64_t    hs_tick, hl_tick, ha_tick;   /* ha: the last apply (finish() measures the ratio up to it) */
    int64_t     hs_ts, hl_ts, ha_ts;
    /* the executor's own times over the hard steps (ticks; timing.fpga): the longest arm (link + set up of the
       compare), the longest status read, the least time left between the fire's set up and its edge, the least
       time between the previous step's end and this step's arm start; UINT32_MAX none yet */
    uint32_t    h_arm_max, h_stat_max, h_slack_min, h_gap_min, h_prep_max, h_post, h_check_max;
    uint32_t    h_miss_max;   /* the most instruction cache misses from a status read to the next arm, steps < 100 us apart */
    uint16_t    h_br[4];      /* guarantee_broken hard steps by cause: off the plan, the status's flags, not applied, arm/status failed */
    uint32_t    h_br_off_ns;  /* the most a broken step was off its plan (ns) */
    uint32_t    h_lead_min;   /* the least time from reaching a hard step (its spin, warm and arm still ahead) to its edge */
    uint16_t    h_lead_step;  /* that step */
    uint64_t    h_prev_end;
    /* phase 4: waits (wait_for, start_on). tb the body's start (the run's timeout counts from it); a wait moves t0
       (and ht0_q) to put the steps after it on its edge. */
    uint64_t    tb;
    uint16_t    nwait;                /* wait_for steps */
    bool        uend;                 /* a UART wait ended: the UART and its pins still to put back (off the timed path) */
    bool        bg;                   /* an async run: pumped by the worker's loop (seq_cmd sets it) */
    uint64_t    pump_in;              /* when seq_pump was entered (the executor's last yield) */
    uint32_t    yields;               /* SEQ_YIELD_NS: the executor gave the CPU away in a dense stretch */
    /* which way the yields and a sync run's pauses went (timing.yield, for the bench): a tick given away, a sleep to
       the next monitor sample, serve calls that answered pings, serve calls that found other work (and that work's
       kind, hw_worker.c WK_*) */
    uint32_t    y_tick, y_mon, y_served, y_busy;
    uint32_t    y_forced;             /* yields past SEQ_YIELD_HARD_NS with a timed step close (each a late decision) */
    bool        y_force;              /* one just ran: count it at the next step check */
    uint64_t    y_serve_at;           /* the last serve between monitor samples (they come at most every SEQ_SERVE_EVERY_NS) */
    uint32_t    y_serve_max;          /* a serve's longest time (ticks) */
    uint32_t    y_parts[3];           /* the slowest answer's parts (ns): before it, taking it off the queue, handling it */
    uint32_t    warms;                /* the warm hook ran (timing.fpga.warms) */
    bool        cold;                 /* other code ran since the executor last did: warm before the next hard step */
    uint8_t     y_busy_kind;
    char        y_head[33];           /* the last command a serve could not answer, its first bytes (timing.yield.head) */
    uint8_t     uwin[SEQ_UART_PAT_MAX];   /* bp.uart.wait_for: the last bytes received (un of them) */
    uint8_t     un;
    int8_t      start_la;             /* start_on's pin (0: none) */
    uint8_t     start_edge;           /* SEQ_EDGE_* */
    uint32_t    start_to_us;
    uint8_t     start_ok;             /* 0 not yet, 1 the edge (start_ts exact), 2 the edge (start_ts from the tick it was seen) */
    int64_t     start_ts;             /* the start edge on the FPGA counter (extended) */
    int32_t     start_wait_us;        /* from the latch's set to the edge */
    uint32_t    start_det_ns;         /* start_on's detection budget (seq_wait_detect_ns) */
    int32_t     start_late_us;        /* the pod saw the edge this much later than its budget: t0 moved by it */
    uint8_t     fcat;                 /* SEQ_FC_*: the fault's category when it is a wait's */
    /* phase 5: control flow. A jump moves t0 by its dj: the steps after it keep their planned times from the jump. */
    bool        flow;                 /* the program has flow steps */
    double      vval[SQ_VARS_MAX];    /* the variables (SET steps) by slot */
    uint16_t    vset;                 /* which of them are set */
    uint64_t    end_t[4];             /* a section's logical end (flow programs hold the section until it) */
    uint64_t    t0b;                  /* the body's first t0 (start_on's edge, if any): the result's times are from it */
    uint32_t    dec_late_n;           /* decisions later than SEQ_DECIDE_NS / 2 (t0 moved by it) and the latest, in ns */
    uint32_t    dec_late_max_ns;
    seq_ostat_t *ostat;               /* per static step (flow programs) */
    seq_occ_t  *occ;                  /* the kept occurrences */
    uint16_t    nocc;
    uint32_t    occ_dropped;          /* occurrences not kept (only counted in ostat) */
    /* phase 5b: safety */
    uint16_t    safe0, fin0;          /* the first step of safe_state and of finally (nsteps when none) */
    uint8_t     trip;                 /* SEQ_TRIP_*: the body stopped on an emergency */
    uint8_t     trip_mon;             /* the monitor that tripped */
    uint8_t     safe_ran;             /* 1 safe_state ran (it had steps), 2 it was done */
    uint16_t    trip_ignored;         /* trips during safe_state or finally */
    uint64_t    trip_tick;            /* when */
    int64_t     safe_first;           /* safe_state's first effect (ticks), -1 none */
    uint8_t     safe_fail;            /* safe_state steps that failed */
    uint8_t     link_lost;            /* 0, 1 closed, 2 the heartbeat ran out */
    uint32_t    link_n;               /* the link hook's count last seen */
    uint64_t    link_seen, link_lost_at;   /* ticks */
    uint32_t    misses;               /* timing misses that count (max_misses) */
    int16_t     miss_step;            /* the step whose miss exceeded max_misses, -1 none */
    uint64_t    busy;                 /* ticks the executor was busy in the body (windows, arms, posts, samples): load_pct */
    uint64_t    mon_busy;             /* of it the monitors' samples */
    uint64_t    body_end;             /* ticks: when the body ended (load_pct) */
    seq_mon_t   mon[SEQ_MON_MAX + 1u];   /* the program's, then the sensor tick (ntick) */
    uint8_t     nmon, ntick;
    uint8_t     mon_on;               /* monitors sampling */
    seq_md_t    md[SEQ_MD_MAX];
    uint8_t     nmd;
    uint64_t    md_min;               /* the first expiry of a running timer, UINT64_MAX none */
    uint32_t    hold;                 /* ticks the executor gave the timed steps and the fault set switches (from where it went
                                         for a step to its end): a monitor's gap over them is planned, not a miss */
    bool        in_step;
    bool        mon_fault;            /* a monitor with on_fail="fault" tripped: the run failed, the body went on */
    /* phase 5b: tasks */
    seq_tasks_t *tk;                  /* NULL: no tasks */
    uint64_t    c_min;                /* the earliest `at` of the other running cursors, UINT64_MAX none */
    uint8_t     ci;                   /* the running cursor: 0 the body, k task k */
    /* phase 5c: fault sets */
    seq_fsets_t *fsx;                 /* NULL: none */
    seq_stims_t *stx;                 /* NULL: none */
    /* phase 6: a timeline's ring (seq_tl.h), NULL: a program's own body */
    struct seq_tl *tl;
} seq_run_t;
enum { SEQ_PH_SETUP = 0, SEQ_PH_BODY, SEQ_PH_FINALLY, SEQ_PH_SAFE, SEQ_PH_DONE };
enum { SEQ_FC_NONE = 0, SEQ_FC_WAIT, SEQ_FC_START, SEQ_FC_DEADLINE, SEQ_FC_MONITOR, SEQ_FC_CONNECTION, SEQ_FC_MAX_DURATION, SEQ_FC_TIMING,
       SEQ_FC_CAPTURE };
/* seq_run_t.fault_id: the executor's own fault texts, written by the result (seq_result.c, in the seqp image) */
enum { SEQ_FM_NONE = 0, SEQ_FM_REFUSED, SEQ_FM_NO_VALUE, SEQ_FM_CHECK_EVAL, SEQ_FM_CHECK, SEQ_FM_FAIL, SEQ_FM_PIN_TABLE,
       SEQ_FM_I2C_LATE, SEQ_FM_I2C_FAIL, SEQ_FM_MARK, SEQ_FM_ABORTED, SEQ_FM_TIMEOUT, SEQ_FM_START_LATCH, SEQ_FM_TRIGGER,
       SEQ_FM_WAIT_DRIVES, SEQ_FM_WAIT_LATCH, SEQ_FM_ENGINE, SEQ_FM_FPGA, SEQ_FM_CAN, SEQ_FM_I2C_BUSY, SEQ_FM_WAIT_STATUS,
       SEQ_FM_WAIT_EDGE, SEQ_FM_START_STATUS, SEQ_FM_START_EDGE, SEQ_FM_BRANCH_EVAL, SEQ_FM_DEADLINE, SEQ_FM_WAIT_POLL,
       SEQ_FM_SET_EVAL, SEQ_FM_ARG_EVAL, SEQ_FM_UART_ARM, SEQ_FM_UART_READ, SEQ_FM_UART_TIMEOUT, SEQ_FM_CAN_ARM,
       SEQ_FM_CAN_TIMEOUT, SEQ_FM_MONITOR, SEQ_FM_LINK_CLOSED, SEQ_FM_LINK_TIMEOUT, SEQ_FM_MAX_DURATION, SEQ_FM_MAX_MISSES,
       SEQ_FM_CAP_TRIGGER, SEQ_FM_CAP_LATCH };
#define SEQ_FM_LAST SEQ_FM_CAP_LATCH

/* The FPGA clocks per sequence-clock tick last measured (a run without a cached ratio measures it with two sync
   edges 10 ms apart before t0). 0: none. Host tests reset it. */
extern double seq_hard_k_cache;

/* Prepare: bind `args_json` (the run request's args object, or NULL), resolve names, evaluate, build the
   commands, check the gates, plan the times. 0, or SEQ_E_* with err filled (nothing has moved). The
   program is copied. */
int seq_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                const seq_opts_t *opts, seq_err_t *err);
void seq_run_free(seq_run_t *r);
/* Ticks: how long answering a queued command between steps takes (the longest lately, decaying). */
extern uint32_t seq_serve_est, seq_serve_est_s;
extern volatile uint8_t seq_sleep_kick;   /* the executor sleeps between a timeline's items: a queued command wakes it */
/* Prepare in parts (the pod: one W25Q image at a time). seq_prepare with opts->cap_split (or built with SEQ_PREP_XIP:
   the seqp image) stops after the schedule with SEQ_PREP_MORE; then seq_prep_x (seq_prep_end.c, the seqx image: the
   checks across tasks, the capture's window and plan, the fault sets' table, the hard steps, the leads; on an error
   the caller frees the run). Without them (host, WASM) seq_prepare does all of it. */
#define SEQ_PREP_MORE 99
int seq_cap_prep(seq_run_t *r, seq_err_t *err);
int seq_fs_prep(seq_run_t *r, seq_err_t *err);   /* the fault sets' table (seq_fset.c) */
int seq_stim_prep(seq_run_t *r, seq_err_t *err); /* the stimuli and the sensor tick (seq_stim.c) */
int seq_prep_x(seq_run_t *r, seq_err_t *err);

/* seq_result.c (the seqx image on the pod; seqt's copy seq_fm_t.c): an executor fault's plain text (SEQ_FM_*), ""
   when it has none. */
#if defined(SEQ_EVAL_T)
#define seq_fm_text    seq_fm_text_xt
#define seq_fault_text seq_fault_text_xt
#define seq_tl_polled  seq_tl_polled_xt
#endif
const char *seq_fm_text(unsigned id);
/* The run's first fault's message (m: room for the texts it builds) */
const char *seq_fault_text(const seq_run_t *r, char *m, size_t cap);
/* seq_result.c (xip_seq on the pod): not called by seq_run.c except through seq_hooks_t.result. */
typedef struct { const seq_run_t *r; char *out; size_t cap; size_t n; } seq_result_args_t;

/* The arguments of seq_prepare in one struct (the xip_seq table entry takes one pointer). */
typedef struct {
    seq_run_t *r; const seq_hooks_t *h; const uint8_t *prog; size_t len; const char *args_json;
    seq_err_t *err; int rc; const seq_opts_t *opts;
} seq_prepare_args_t;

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
