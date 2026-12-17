/* ============================================================================
 * seq_cap.h: timed sequences, phase 3: the run's own capture (docs/API.md "Capture during a run").
 *
 * The run option `capture` records the LA (all 14 channels, raw words) and optionally the ADC into the
 * PSRAM while the body runs, with one CMD_CAPTURE (0x31): armed before t0 (seq_hooks_t.cap, SEQ_CAP_ARM),
 * started by a masked write of its own planned so that LA sample 0 is pre_us before t0, and ended by its own
 * sample count, planned at prepare to reach post_us after the body's last step (or the sample memory's end).
 * The samples stay in the PSRAM and are read with capture_read, like a capture_dual's.
 *
 * Platform-free: parse, plan (window, rates, sample counts, the start frame) and the JSON object, so the
 * pod (seqp image), the WASM planner and the host tests share them. What only the pod knows (gateware,
 * the ADC, a resident DAC waveform) comes in seq_cap_facts_t.
 *
 * Time: both producers count the 24 MHz control clock. Sample i of a stream with period `div` clocks is
 * the pin (or the ADC's conversion start) at E + (div - 3) + i * div clocks, where E is the clock edge the
 * capture command starts them on (ice40/src/la_psram_capture.v, adc_mcp33131.v "restart").
 * ========================================================================== */
#ifndef SEQ_CAP_H
#define SEQ_CAP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "seq_split.h"
#include "bp_json.h"

#define SEQ_CAP_CLK_HZ          24000000u   /* FPGA_HFOSC_HZ: the producers' clock */
#define SEQ_CAP_LA_MAX_HZ       12000000u   /* the raw LA's top rate (period 2) */
#define SEQ_CAP_LA_OLD_DUAL_HZ  8000000u    /* the raw LA with the ADC on gateware before SEQ_CAP_FULL_GW */
#define SEQ_CAP_DIV_MAX         65535u
#define SEQ_CAP_WAIT_DIV_MAX    24u         /* 1 MS/s: the slowest automatic LA rate of a body with waits */
#define SEQ_CAP_STREAM_MAX_N    2097152u    /* samples per stream (4 MB): LA_PSRAM_MAX_SAMPLES, ADC_CAP_MAX_SAMPLES */
#define SEQ_CAP_MIN_GW          40u         /* CMD_CAPTURE with both counts (CAPTURE_OPCODE_ONLY_MIN_GW) */
#define SEQ_CAP_FULL_GW         53u         /* DUAL_LA_FULL_RATE_MIN_GW */
#define SEQ_CAP_OPCODE          0x31u       /* CMD_CAPTURE */
#define SEQ_CAP_FIRST_CLK       3u          /* sample 0 is the pin div - 3 clocks after the start edge */
/* The capture's start edge comes this much after the frame's decode (SEQ_FPGA_DECODE_NS): the pod issues the
   start write that much earlier. Bench 2026-12-09, benchpod-30a9f1 (gw 68), seq-phase3 2ffe6bc4, 12 and
   6 MS/s, 5 runs each: gpio steps landed 0.33 us (0.20..0.40) earlier in the samples than effect_us said,
   trigger_out pulses 0.12 us. Only the difference between the step and the capture latency is measured;
   this puts the whole offset on the capture (GPIO_SET's 125 ns is the fabric's), the stepper's 0.21 us in
   SEQ_FPGA_STEP_DECODE_NS. Residual spread about +-0.1 us: SEQ_CAP_T0_UNC_NS stays. */
#define SEQ_CAP_START_LAT_NS    330u
#define SEQ_CAP_OPT_MAX         192u        /* the option's JSON object, at most this long (with its NUL) */
#define SEQ_CAP_MAX_PRE_US      1000000u
#define SEQ_CAP_MAX_POST_US     10000000u
/* How well the start edge is known against the sequence clock (TIM5): the issue time is read right before
   the masked write; the write's length is fixed by the SPI clock; the command's last bit is taken into the
   24 MHz domain and starts the producers 2 to 4 control clocks later (the model takes 3). */
#define SEQ_CAP_T0_UNC_NS       100u
/* The ADC's sample of a conversion reaches the writer this long after the conversion starts (59 clocks). */
#define SEQ_CAP_ADC_LAT_CLK     59u
#define SEQ_CAP_ADC_FAST_LAT_CLK 53u

enum { SEQ_CAPS_OFF = 0, SEQ_CAPS_PLANNED, SEQ_CAPS_ARMED, SEQ_CAPS_STARTED, SEQ_CAPS_DONE,
       SEQ_CAPS_STEP };   /* a capture step's: armed before t0, its start write is an executor item (c->due) */
/* A capture step's executor phase (seq_cap_t.sphase): its start write, the trigger's latch polls, its stop. */
enum { SEQ_CSP_START = 0, SEQ_CSP_POLL, SEQ_CSP_STOP, SEQ_CSP_END };
/* Why a capture holds less than its window (seq_cap_t.err): the result's capture.error.reason. */
enum { SEQ_CAPE_NONE = 0, SEQ_CAPE_MEMORY, SEQ_CAPE_LATE, SEQ_CAPE_OVERFLOW, SEQ_CAPE_NOT_WRITTEN, SEQ_CAPE_TIMEOUT,
       SEQ_CAPE_ABORTED, SEQ_CAPE_ARM, SEQ_CAPE_START, SEQ_CAPE_SKIPPED };
/* The ops of seq_hooks_t.cap (seq_run.h). */
enum { SEQ_CAP_ARM = 1, SEQ_CAP_STARTED, SEQ_CAP_POLL, SEQ_CAP_STOP };
/* adc.source: 0 as routed, else the source the pod routes before the arm. */
enum { SEQ_CAP_SRC_NONE = 0, SEQ_CAP_SRC_EXT, SEQ_CAP_SRC_CAL1, SEQ_CAP_SRC_CAL2, SEQ_CAP_SRC_CURRENT_IN };

/* What only the pod knows (seq_hooks_t.cap_facts); the planner without one assumes the newest gateware, an
   analog board and no resident DAC waveform. */
typedef struct {
    uint8_t  gw;                  /* running gateware (0: the newest) */
    bool     adc;                 /* the ADC can capture (analog board, module on) */
    uint32_t dac_bytes;           /* PSRAM a resident deep-DAC waveform holds */
} seq_cap_facts_t;

typedef struct {
    uint8_t  state, err;          /* SEQ_CAPS_*, SEQ_CAPE_* */
    uint8_t  adc_src;             /* SEQ_CAP_SRC_* */
    uint8_t  adc_range;           /* ARM: 1 when the ADC was in its low range */
    uint8_t  adc_on, auto_rate;   /* the ADC is in the capture; the LA rate was not given */
    uint16_t la_mask;             /* the channels asked for (bit la - 1); 0: no LA */
    uint16_t frame;               /* pool offset of the start frame (seq_frame_t) */
    uint16_t auto_div_max;        /* no rate given: the slowest it picks (0: SEQ_CAP_DIV_MAX); a body with waits stops at
                                     1 MS/s (SEQ_CAP_WAIT_DIV_MAX) and is truncated instead */
    uint32_t la_req_hz, adc_req_hz;
    uint32_t la_div, adc_div;     /* sample periods in 24 MHz clocks (0: that stream is off) */
    uint32_t la_n, adc_n;         /* samples armed */
    uint32_t la_want, adc_want;   /* samples the window needs */
    uint32_t la_got, adc_got;     /* samples kept (the pod, at the end) */
    uint32_t adc_base;            /* PSRAM byte address of the ADC region (the LA's is 0) */
    uint32_t pre_req_us, post_us; /* as asked */
    uint32_t pre_ns;              /* sample 0 this long before t0 (raised when the start write needs room) */
    uint8_t  power;               /* optional supply profile: 1 = 5v, 2 = external (uses alignment padding) */
    int64_t  start_ns;            /* planned start edge, from t0 (negative) */
    int64_t  body_end_ns;         /* the body's last step (its planned effect + its resource's busy time) */
    uint32_t comp_ns, win_ns;     /* the start write: issue to start edge; its masked window */
    uint32_t back_ns;             /* the start write's target, before t0 (-start_ns + comp_ns) */
    uint32_t dur_ms;              /* the longer stream's length, rounded up */
    uint64_t issued;              /* executor: extended ticks of the start write's issue */
    int32_t  late_ns;             /* executor: the write started this late (the edge moved with it) */
    uint32_t masked_ns;
    /* a capture step (bp.capture, phase 5c-3): the window counts from its step's planned time (org_ns from t0), the
       fields above from there: start_ns, pre_ns, sample 0 */
    uint8_t  step_on;             /* 1: a capture step (no run option `capture`) */
    uint8_t  trig;                /* the trigger's STROBE_EDGE byte: (la - 1) | edge << 4; 0 none */
    uint8_t  require_trig;        /* require_trigger=True: no edge is a fault */
    uint8_t  sphase;              /* executor: SEQ_CSP_* */
    uint8_t  triggered, t_exact;  /* the edge came; its time is the FPGA's timestamp (else the poll's) */
    uint16_t cstep;               /* the step */
    uint32_t timeout_us;          /* with a trigger: the wait for it from the step */
    uint32_t tpre_us;             /* pre= as asked (with a trigger: before the edge, from the step on; pre_req_us grows
                                     when the start write needs room) */
    int64_t  org_ns;              /* the step's planned time from t0 */
    int64_t  e_ns;                /* the trigger's edge from t0 */
    uint64_t due, tdl;            /* executor: the next item, the trigger's timeout (ticks; UINT64_MAX none) */
    uint64_t st_tk, to_tk, post_tk; /* prepare, in ticks: the start write's issue and the trigger's timeout from the
                                     body's t0, post= (the executor adds no ns math) */
    uint64_t target;              /* executor: the start write's planned issue (ticks) */
    /* prepare to the plan (seq_cap_prep, the seqx image on the pod): the earliest body window, the link, the facts */
    int64_t  x_first;
    uint32_t x_bit;
    seq_cap_facts_t x_f;
} seq_cap_t;


/* The `capture` run option (a JSON object) into c (state PLANNED). LA channels given as 1..14 or "LA5" go
   into c->la_mask; any other text (a wiring name) into names[*nnames] for the caller to resolve. 0, or -1
   with msg. */
#define SEQ_CAP_NAME_MAX 24u
int seq_cap_parse(const char *json, seq_cap_t *c, char names[][SEQ_CAP_NAME_MAX], unsigned *nnames, char *msg, size_t mcap);

/* The plan: rates, sample counts, the ADC region, the start (pre raised so its masked window ends
   SEQ_CHAIN_MARGIN_NS before first_win_ns, the earliest body window from t0), the start frame into f.
   bit_ns: the FPGA link (0: SEQ_FPGA_BIT_NS). 0, or -1 with reason (a short word: rate, memory, board,
   bandwidth, gateware) and msg: the run is refused. A window longer than the memory is not refused:
   c->err = SEQ_CAPE_MEMORY (truncated). */
int seq_cap_plan(seq_cap_t *c, const seq_cap_facts_t *f, int64_t first_win_ns, uint32_t bit_ns, seq_frame_t *fr,
                 char *reason, size_t rcap, char *msg, size_t mcap);

/* Sample i of the stream with period div, ns from t0 (late_ns: the start write's lateness, which moves every
   sample), and where t0 falls in that stream: a sample index with a fraction. */
/* Sample 0 of the first stream (the LA, else the ADC) is pre_ns before t0, moved by late_ns with the start
   write; the other's sample 0 is (its period - the first's) clocks after that (both start on the same edge).
   Inline: on the pod the result (seq_cap_json.c) and the plan (seq_cap_plan.c) are in the seqx image, the executor
   in internal flash. */
#define SEQ_CAP_CLK_NS (1e9 / (double)SEQ_CAP_CLK_HZ)   /* 41.67 ns */
static inline double seq_cap_sample_ns(const seq_cap_t *c, int32_t late_ns, uint32_t div, uint32_t i)
{
    const uint32_t d0 = c->la_div ? c->la_div : c->adc_div;
    return -(double)c->pre_ns + (double)late_ns + ((double)div - (double)d0 + (double)i * (double)div) * SEQ_CAP_CLK_NS;
}
static inline double seq_cap_t0_sample(const seq_cap_t *c, int32_t late_ns, uint32_t div)
{
    return div ? -seq_cap_sample_ns(c, late_ns, div, 0) / (SEQ_CAP_CLK_NS * (double)div) : 0.0;
}

/* The samples a stream of period div (n armed) holds `clk` 24 MHz clocks after its start edge (an aborted
   run): the samples latched by then (lat_clk: the stream's own delay to the writer), less one for the margin.
   In seq_run.c (the executor, resident on the pod). */
uint32_t seq_cap_recorded(uint64_t clk, uint32_t div, uint32_t n, uint32_t lat_clk);

/* The capture object for the run's result (result: the start's real time, the kept samples, the late check
   against body_last_end_ns, the error) or the plan (seq_plan). */
void seq_cap_json(const seq_cap_t *c, bp_emit_t *e, bool result, int64_t body_last_end_ns);

#endif /* SEQ_CAP_H */
