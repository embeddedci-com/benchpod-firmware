/* ============================================================================
 * seq_prep_end.c: prepare's part after the schedule (seq_run.h SEQ_PREP_MORE).
 *
 * In the seqx image on the pod (built with SEQ_EVAL_X), after seqp's seq_prepare: the resource check across tasks
 * (BP0114), their overlaps (BP0110), the capture's window, the fault sets' table and the capture's plan, the hard
 * steps, require="hard", the pairs that may meet, and the leads. Host and WASM builds call it from seq_prepare.
 * No static state.
 * ========================================================================== */
#include "seq_run.h"
#include "seq_prep_int.h"
#include "seq_builtins.h"
#include "bp_json.h"

#include <stdio.h>
#include <string.h>

static bool cross_busy(const seq_run_t *r, unsigned i, int64_t a, int64_t b);
static bool busy_of(const seq_run_t *r, const seq_pstep_t *st, int64_t *a, int64_t *b);
/* require="bounded" (before schedule) / "hard" (after hard_pass): the first body step below the level.
   SEQ_E_LEVEL: e->other is the step's level (SEQ_LV_*), e->res the required one (SEQ_REQ_*). */
static int require_check(seq_run_t *r, seq_err_t *e, bool after)
{
    if (r->opts.require != (after ? SEQ_REQ_HARD : SEQ_REQ_BOUNDED)) return 0;
    const bool hard = after;
    const uint8_t need = hard ? SEQ_LV_HARD : SEQ_LV_BOUNDED;
    bool any = false;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (!SEQ_TIMED(st->sec) || st->kind != SQ_K_CALL || (st->xf & SEQ_XF_WAIT)) continue;
        any = true;
        if (st->level >= need) continue;
        char m[SEQ_MSG_MAX];
        const char *fix = hard ? "use a command that runs hard (gpio steps at least 41 us apart), or use require=\"bounded\""
                               : "use a command that runs bounded, or drop require";
        if (!hard) snprintf(m, sizeof(m), "step %u (bp.%.20s) would run best effort", i, k_seq_names[st->bi].name);
        else if (r->fs_edge >= 0) {   /* the arm buffer and the latch are the edge set's for the whole body */
            snprintf(m, sizeof(m), "step %u (bp.%.20s): the arm buffer is the fault set \"%.15s\"'s, switched by an edge", i, k_seq_names[st->bi].name,
                     r->fsx ? str_at(r, r->steps[r->fsx->s[r->fs_edge].fset].expr) : "");
            perr(e, SEQ_E_SCHEDULE, st, (int)i, m, NULL, NULL, "use require=\"bounded\", or switch the set with a sampled condition");
            snprintf(e->bp, sizeof(e->bp), "latch_in_use");
            e->other = -1;
            e->res = SEQ_RES_FPGA;
            return e->code;
        }
        else if (!r->hard_ok) { snprintf(m, sizeof(m), "step %u (bp.%.20s): the gateware has no hard timing (version 70 or later)", i, k_seq_names[st->bi].name); fix = "update the gateware, or use require=\"bounded\""; }
        else if (st->level == SEQ_LV_BOUNDED && st->frame != SQ_NONE && !seq_hard_fits((const seq_frame_t *)(const void *)(r->pool + st->frame))) {
            snprintf(m, sizeof(m), "step %u (bp.%.20s) writes no FPGA frame that can be armed", i, k_seq_names[st->bi].name);
            fix = "use require=\"bounded\"";
        } else if (st->level == SEQ_LV_BOUNDED) {
            int64_t a, b;
            const bool x = r->tk && busy_of(r, st, &a, &b) && cross_busy(r, i, a - 45000, b + 15000);   /* as its hard window */
            snprintf(m, sizeof(m), "step %u (bp.%.20s) is too close to the step before or after it%s to be armed in between", i, k_seq_names[st->bi].name,
                     x ? " (or another task's)" : "");
            fix = "leave more time around it (the arm takes about 40 us), or use require=\"bounded\"";
        } else snprintf(m, sizeof(m), "step %u (bp.%.20s) would run best effort", i, k_seq_names[st->bi].name);
        perr(e, SEQ_E_LEVEL, st, (int)i, m, NULL, NULL, fix);
        e->other = (int16_t)st->level;
        e->res = r->opts.require;
        return e->code;
    }
    if (hard && !any) {
        perr(e, SEQ_E_LEVEL, NULL, -1, "the body has no step to run hard", NULL, NULL, "use require=\"bounded\"");
        e->other = SEQ_LV_BEST_EFFORT;
        e->res = SEQ_REQ_HARD;
        return e->code;
    }
    return 0;
}

/* Phase 4: a bounded FPGA step becomes hard when the gateware has the apply pulse, its frames fit the arm buffer,
   and its arm (before the strobe edge) and status read (after the replay) fit between the steps around it: the
   executor runs one step at a time, so the previous step must be done before the arm starts, and the status read
   done before the next step's own link work. Runs after schedule() (the bounded plan is the fallback). */
static int64_t hard_start(const seq_run_t *r, const seq_pstep_t *st)
{
    const int64_t t = ns_of(st->t);
    if (st->level == SEQ_LV_HARD) return t - st->comp_ns - st->win_ns - SEQ_HARD_PREP_NS;   /* the executor's prep first */
    if (st->level == SEQ_LV_BOUNDED && st->frame != SQ_NONE) return t - st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st);
    return t;
}
/* A capture step's start write (masked, 5c-3): its window from t0 [a, b], with the loop's margin either side. */
static bool cap_win(const seq_run_t *r, int64_t *a, int64_t *b)
{
    const seq_cap_t *c = &r->cap;
    if (!c->step_on || !c->state) return false;
    *a = c->org_ns + c->start_ns - (int64_t)c->comp_ns - SEQ_GUARD_NS - SEQ_CHAIN_MARGIN_NS;
    *b = c->org_ns + c->start_ns - (int64_t)c->comp_ns + (int64_t)c->win_ns + SEQ_CHAIN_MARGIN_NS + (c->trig ? (int64_t)SEQ_CAP_ARM_ROOM_NS : 0);
    return true;
}
static bool cap_meets(const seq_run_t *r, int64_t a, int64_t b)
{
    int64_t x, y;
    return cap_win(r, &x, &y) && a < y && x < b;
}

static void hard_sec(seq_run_t *r, uint32_t bit_ns, uint8_t sec)
{
    int64_t prev_end = INT64_MIN;
    if (sec == SQ_SEC_BODY && r->trig_frame != SQ_NONE && r->trig_step < 0) prev_end = -(int64_t)r->trig_comp_ns + (int64_t)r->trig_win_ns;
    if (sec == SQ_SEC_BODY && r->cap.state && (!r->cap.step_on || r->cap.back_ns)) { const int64_t c = -(int64_t)r->cap.back_ns + r->cap.win_ns + SEQ_CHAIN_MARGIN_NS; if (c > prev_end) prev_end = c; }
    const uint32_t stat_ns = seq_hard_status_ns(bit_ns);
    if (r->start_la > 0) prev_end = seq_wait_detect_ns(r->start_to_us, bit_ns);   /* t0 is the edge: seen this much later */
    for (unsigned i = 0; i < r->nsteps; i++) {
        seq_pstep_t *st = &r->steps[i];
        if (st->sec == sec && SQ_K_FLOW(st->kind)) { if (!loop_enters(st) && ns_of(st->dec) > prev_end) prev_end = ns_of(st->dec); continue; }
        if (st->sec != sec || !seq_placed(st)) continue;
        const int64_t t = ns_of(st->t);
        const int64_t pe = st->dec && t - ns_of(st->dec - 1u) > prev_end ? t - ns_of(st->dec - 1u) : prev_end;   /* every path to it */
        if (st->xf & SEQ_XF_WAIT) {   /* the steps after it start once its edge is seen */
            const int64_t d = t + wait_det(st, bit_ns);
            /* a UART or CAN wait starts after the steps before it are done (a transfer too): its match is the time */
            if (d > prev_end || st->wedge >= SEQ_EDGE_UART) prev_end = d;
            continue;
        }
        const seq_frame_t *f = st->frame != SQ_NONE ? (const seq_frame_t *)(const void *)(r->pool + st->frame) : NULL;
        /* not a write that sets a wait's latch: the edge would overwrite its apply's timestamp before the status read */
        if (st->kind == SQ_K_CALL && st->level == SEQ_LV_BOUNDED && f && seq_hard_fits(f) && !(f->flags & SEQ_FF_ASYNC) && !(st->xf & (SEQ_XF_LATCH | SEQ_XF_PRELATCH))) {
            const uint32_t hclk = seq_hard_lat_hclk(f);
            const uint32_t lat = (uint32_t)(((uint64_t)hclk * 1000000000ull + SEQ_HARD_CLK_HZ) / (2ull * SEQ_HARD_CLK_HZ));
            const uint32_t arm = seq_hard_arm_ns(f, bit_ns) + (uint32_t)pre_ns(r, st);
            const int64_t start = t - lat - arm;
            const uint32_t replay = seq_replay_ns(f->b, f->len);
            const uint32_t min_wait = lat + SEQ_HARD_REPLAY_WAIT_NS;
            const uint16_t extra = replay > min_wait ? (uint16_t)(replay - min_wait) : 0u;
            const int64_t end = t + stat_ns + extra;
            int64_t next = INT64_MAX;
            for (unsigned j = i + 1u; j < r->nsteps && r->steps[j].sec == sec; j++) {
                if (loop_enters(&r->steps[j])) continue;
                if (SQ_K_FLOW(r->steps[j].kind)) { next = ns_of(r->steps[j].dec) + SEQ_DECIDE_NS; break; }
                if (seq_placed(&r->steps[j])) {   /* a wait sets its latch at its time: the status read is done by then */
                    next = (r->steps[j].xf & SEQ_XF_WAIT) ? ns_of(r->steps[j].t) : hard_start(r, &r->steps[j]);
                    break;
                }
            }
            /* tasks: not where another cursor's step is planned (the body's steps keep theirs: a task's runs bounded) */
            if (hclk < 65536u && start - SEQ_HARD_PREP_NS >= pe && end <= next && (!r->tk || !cross_busy(r, i, start - SEQ_HARD_PREP_NS, end)) &&
                !cap_meets(r, start - SEQ_HARD_PREP_NS, end)) {
                st->lat_hclk = (uint16_t)hclk;
                st->replay_extra_ns = extra;
                st->bcomp_ns = st->comp_ns;
                st->comp_ns = lat;
                st->win_ns = arm;
                st->level = SEQ_LV_HARD;
                r->nhard++;
            }
        }
        int64_t e;
        if (st->level == SEQ_LV_HARD) e = t + stat_ns + st->replay_extra_ns;
        else if (st->level == SEQ_LV_BOUNDED && f) e = t - st->comp_ns - SEQ_GUARD_NS + st->win_ns + SEQ_CHAIN_MARGIN_NS + (int64_t)((f->flags & SEQ_FF_ASYNC) ? SEQ_ASYNC_MAX_NS : 0u);
        else e = t + SEQ_BE_SLACK_NS;
        if (e > prev_end) prev_end = e;
    }
}
static void hard_pass(seq_run_t *r, uint32_t bit_ns)
{
    if (!r->hard_ok) return;
    hard_sec(r, bit_ns, SQ_SEC_BODY);
    for (unsigned k = 0; r->tk && k < r->tk->ntask; k++) hard_sec(r, bit_ns, (uint8_t)(SEQ_SEC_T0 + k));
}

/* The ticks between a section's start and its t0: room for the first masked window. */
static void leads(seq_run_t *r)
{
    int64_t need = r->trig_frame != SQ_NONE && r->trig_step < 0 ? (int64_t)r->trig_comp_ns + SEQ_GUARD_NS : 0;
    bool tk = false;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        tk |= st->kind == SQ_K_TASK;
        if (!SEQ_TIMED(st->sec) || st->level == SEQ_LV_BEST_EFFORT) continue;
        /* after a TASK step (its start and two switches, cold code on the pod: bench 6138bb8d 4a/5a, the first hard
           step at t0 reached after its edge) */
        const int64_t n = (st->level == SEQ_LV_HARD ? (int64_t)st->comp_ns + st->win_ns + SEQ_HARD_PREP_NS - ns_of(st->t)
                                                    : (int64_t)st->comp_ns + SEQ_GUARD_NS + pre_ns(r, st) - ns_of(st->t)) + (tk ? SEQ_TASK_START_NS : 0) + (r->nmon ? SEQ_MON_START_NS : 0);
        if (n > need) need = n;
    }
    if (r->cap.state == SEQ_CAPS_PLANNED) {   /* the capture's start window, before the others */
        const int64_t n = (int64_t)r->cap.comp_ns + SEQ_GUARD_NS - r->cap.start_ns - r->cap.org_ns;
        if (n > need) need = n;
    }
    r->lead[1] = need > 0 && r->start_la <= 0 ? (uint32_t)((need + 2000) / (int64_t)SEQ_NS_PER_TICK) : 0u;
}

/* ---- the run's capture (phase 3, seq_cap.c) ---- */

static int cap_refuse(seq_err_t *e, const seq_pstep_t *st, int step, const char *reason, const char *m, const char *fix)
{
    perr(e, SEQ_E_CAPTURE, st, step, m, NULL, NULL, fix);
    snprintf(e->bp, sizeof(e->bp), "%s", reason);
    return e->code;
}

/* The body's longest path beyond its first pass (ns): every for loop's further iterations (nested ones multiplied),
   a deadline block at most its timeout, a while loop (its passes unknown) up to its deadline's. 0 without flow. */
#define SPAN_INF (INT64_MAX / 8)
#define SPAN_MAX ((int64_t)SEQ_MAX_RUN_S * 1000000000 * 4)   /* past the longest run: the capture is truncated anyway */
static int64_t flow_span(const seq_run_t *r, uint8_t sec)
{
    struct { uint16_t at; uint8_t inf; int64_t ex; } fr[2u * SQ_NEST_MAX + 1u];
    unsigned n = 1;
    fr[0].ex = 0; fr[0].inf = 0; fr[0].at = 0;
    for (unsigned i = 0; r->flow && i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->sec != sec) continue;
        if ((st->kind == SQ_K_LOOP || st->kind == SQ_K_DEADLINE) && n < sizeof(fr) / sizeof(fr[0])) {
            fr[n].at = (uint16_t)i;
            fr[n].inf = st->kind == SQ_K_LOOP && (st->flags & SQ_SF_WHILE);
            fr[n++].ex = 0;
        } else if ((st->kind == SQ_K_LOOP_END || st->kind == SQ_K_DEADLINE_END) && n > 1u) {
            n--;
            const seq_pstep_t *o = &r->steps[fr[n].at];
            const int64_t lin = ns_of(st->t) - ns_of(o->t);   /* one pass, as planned */
            int64_t all;
            if (fr[n].inf) all = SPAN_INF;
            else if (st->kind == SQ_K_LOOP_END) {
                const int64_t span = o->inc > 0 ? (int64_t)o->hi - o->lo : (int64_t)o->lo - o->hi;
                const int64_t stp = o->inc > 0 ? o->inc : -(int64_t)o->inc;
                const int64_t cnt = span <= 0 ? 0 : (span + stp - 1) / stp;
                const int64_t it = (st->dj > 0 ? ns_of((uint64_t)st->dj) : lin) + fr[n].ex;   /* one iteration with its jump */
                all = fr[n].ex >= SPAN_INF ? SPAN_INF : (it > 0 && cnt > SPAN_MAX / it) ? SPAN_MAX : cnt * it;
            } else {
                const int64_t t = ns_of((uint64_t)o->dj) + SEQ_DECIDE_NS;   /* the block ends at its timeout at the latest */
                all = fr[n].ex >= SPAN_INF ? t : (lin + fr[n].ex < t ? lin + fr[n].ex : t);
            }
            const int64_t ex = all >= SPAN_INF ? SPAN_INF : (all > lin ? all - lin : 0);
            fr[n - 1u].ex = ex >= SPAN_INF || fr[n - 1u].ex >= SPAN_INF ? SPAN_INF
                          : fr[n - 1u].ex + ex > SPAN_MAX ? SPAN_MAX : fr[n - 1u].ex + ex;
        }
    }
    return fr[0].ex >= SPAN_INF ? 0 : fr[0].ex;   /* SPAN_INF only for a while outside a deadline: refused earlier */
}

/* After schedule(): the window (pre_us before t0 to post_us after the body's longest path), the rates and sample
   counts, the start frame. Steps that use the capture engine themselves are refused. */
static int cap_plan(seq_run_t *r, uint32_t bit_ns, seq_err_t *e)
{
    seq_cap_t *c = &r->cap;
    int64_t first = INT64_MAX / 4, end = 0, waits = 0;   /* waits: the steps after a wait come up to its timeout later */
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->kind == SQ_K_FSW && SEQ_TIMED(st->sec)) {   /* a fault set switched in the body: the window covers it, */
            int64_t fe = ns_of(st->t);                       /* and a duration= after a switch on */
            for (unsigned j = 0; (st->flags & SQ_SF_ON) && j < r->nsteps; j++)
                if (r->steps[j].kind == SQ_K_FSET && r->steps[j].id == st->id) { fe += (int64_t)r->steps[j].dur_us * 1000; break; }
            if (fe > end) end = fe;
            continue;
        }
        if (st->sec == SQ_SEC_SETUP || !seq_placed(st)) continue;
        char verb[24] = "";
        if (st->kind == SQ_K_CALL) req_verb(r, st, verb, sizeof(verb));
        if (!strcmp(verb, "adc_read") || !strcmp(verb, "adc_range")) {
            char m[SEQ_MSG_MAX];
            if (st->sec == SQ_SEC_MON) {   /* an ADC monitor samples on the same engine: it cannot share the run with a capture */
                snprintf(m, sizeof(m), "capture: the monitor's bp.%.20s (step %u) needs the capture engine the run's capture holds, an LA-only capture too", k_seq_names[st->bi].name, i);
                return cap_refuse(e, st, (int)i, "engine", m, "run the ADC monitor without the run's capture (its result has the samples' stats and the reaction), or monitor a GPIO");
            }
            snprintf(m, sizeof(m), "capture: step %u (bp.%.20s) needs the capture engine the run's capture holds", i, k_seq_names[st->bi].name);
            return cap_refuse(e, st, (int)i, "engine", m, "read the ADC from the capture's samples, or move the step into prepare()");
        }
        if (!SEQ_TIMED(st->sec)) continue;
        if (st->xf & SEQ_XF_WAIT) { waits += (int64_t)st->dur_us * 1000; continue; }
        const int64_t t = ns_of(st->t);
        const int64_t w = st->level == SEQ_LV_BOUNDED ? t - (int64_t)st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st) : t;
        if (w < first) first = w;
        if (t + (int64_t)st->dur_us * 1000 > end) end = t + (int64_t)st->dur_us * 1000;
    }
    if (r->trig_frame != SQ_NONE && r->trig_step < 0 && -(int64_t)r->trig_comp_ns - SEQ_GUARD_NS < first)
        first = -(int64_t)r->trig_comp_ns - SEQ_GUARD_NS;
    int64_t span = flow_span(r, SQ_SEC_BODY);
    for (unsigned k = 0; r->tk && k < r->tk->ntask; k++) { const int64_t ts = flow_span(r, (uint8_t)(SEQ_SEC_T0 + k)); if (ts > span) span = ts; }
    end += waits + span;
    c->body_end_ns = end;
    /* the window holds the waits' timeouts and the loops' and deadlines' longest path, while the run usually ends
       early: keep the rate useful (the capture then ends early, the result's capture.error says when) rather than
       slow enough for the longest path */
    if (waits || r->flow) c->auto_div_max = SEQ_CAP_WAIT_DIV_MAX;
    if (c->step_on) {   /* a capture step: its window from its step, [T - pre, T + post] or [T, T + timeout + post] */
        const seq_pstep_t *cs = &r->steps[c->cstep];
        c->org_ns = ns_of(cs->t);
        if (c->trig) {   /* the edge latch: nothing else may use it while the trigger waits */
            const char *who = r->fs_edge >= 0 ? "an edge-switched fault set" : NULL;
            unsigned j = c->cstep + 1u;
            for (; !who && j < r->nsteps; j++)
                if (SEQ_TIMED(r->steps[j].sec) && (r->steps[j].xf & SEQ_XF_WAIT) && r->steps[j].wedge < SEQ_EDGE_UART) who = "an edge wait (bp.wait_for)";
            if (who) {
                char m[SEQ_MSG_MAX];
                snprintf(m, sizeof(m), "capture: the trigger needs the edge latch, which %s of the program also uses", who);
                return cap_refuse(e, cs, (int)c->cstep, "latch_in_use", m, "trigger the capture on another edge only without edge waits and edge fault sets, or capture without trigger=");
            }
        }
        if ((int64_t)c->pre_req_us * 1000 > c->org_ns) {
            char m[SEQ_MSG_MAX], t1[24], t2[24];
            seq_fmt_us((double)c->pre_req_us, t1, sizeof(t1));
            seq_fmt_us((double)(c->org_ns / 1000), t2, sizeof(t2));
            snprintf(m, sizeof(m), "capture: pre= reaches %s before t0 (the step is %s after it)", t1, t2);
            return cap_refuse(e, cs, (int)c->cstep, "pre_before_t0", m, "shorten pre=, move the step later, or use the run option capture= (its pre reaches before t0)");
        }
        c->body_end_ns = c->trig ? (int64_t)c->timeout_us * 1000 : 0;   /* the window's end from the step, less post */
        c->auto_div_max = 0;
        first = INT64_MAX / 4;   /* its start write is placed among the body's windows by cap_step_plan */
    }
    seq_cap_facts_t f = { 0, true, 0 };
    char why[SEQ_MSG_MAX] = "";
    if (r->h.cap_facts && r->h.cap_facts(r->h.ctx, &f, why, sizeof(why)) != 0)
        return cap_refuse(e, NULL, -1, "engine", why, "stop the capture, DAC stream or loop that uses the capture engine, then run again");
    if (r->h.exec && !r->h.cap)
        return cap_refuse(e, NULL, -1, "board", "capture: this pod cannot capture during a run", "run without capture");
    /* the plan itself: seq_cap_prep (seq_cap_plan.c; the seqx image on the pod) */
    c->x_first = first;
    c->x_bit = bit_ns;
    c->x_f = f;
    return 0;
}

/* Two steps can run at the same time: different cursors, and a task's against the body's after its TASK step (a monitor
   watches the whole body). */
static bool concurrent(const seq_run_t *r, unsigned i, unsigned j)
{
    int a = lane_of(&r->steps[i]), b = lane_of(&r->steps[j]);
    if (a == -2) a = 0, i = r->nsteps;
    if (b == -2) b = 0, j = r->nsteps;
    if (a < 0 || b < 0 || a == b) return false;
    if (a && b) return true;
    return (a ? j : i) > r->tk->task_step[(a ? a : b) - 1];
}

/* What a step holds that only one cursor may use (BP0114): the LA pins it drives (wr) or waits on (wt), and up to three
   other resources, each kind << 8 | an id (0: all of that kind). */
enum { RK_STEPPER = 1, RK_LATCH, RK_UART, RK_CANWAIT, RK_DAC, RK_ROUTE, RK_ADC, RK_RAIL, RK_CURRENT, RK_NRST, RK_SPI, RK_I2C, RK_CAN, RK_SENSOR };
typedef struct { uint16_t wr, wt, k[3]; uint8_t n; } rk_t;

static uint8_t rk_id(const char *q, const char *key)
{
    char v[16];
    uint8_t h = 0;
    if (!bp_json_get(q, key, v, sizeof(v))) return 0;
    for (const char *c = v; *c; c++) h = (uint8_t)(h * 31u + (uint8_t)*c);
    return h ? h : 1u;
}

static void res_keys(const seq_run_t *r, unsigned i, rk_t *o)
{
    static const char *const vb[] = { "la_step", "dac_stop", "analog_path", "adc_range", "current_out", "nrst", "spi_", "i2c_", "can_", "sensor_", 0 };
    static const uint8_t kd[] = { RK_STEPPER, RK_DAC, RK_ROUTE, RK_ROUTE, RK_CURRENT, RK_NRST, RK_SPI, RK_I2C, RK_CAN, RK_SENSOR };
    const seq_pstep_t *st = &r->steps[i];
    memset(o, 0, sizeof(*o));
    if (seq_placed(st) && st->kind == SQ_K_STIM) { o->k[o->n++] = RK_DAC << 8; return; }   /* a DAC stimulus: the DAC engine */
    if (st->kind != SQ_K_CALL) return;
    const char *q = r->pool + st->req_off;
    const uint16_t pins = r->tk->coll[i];
    if (st->xf & SEQ_XF_WAIT) {
        const bool u = st->wedge == SEQ_EDGE_UART;
        o->k[o->n++] = (uint16_t)((u ? RK_UART : st->wedge == SEQ_EDGE_CAN ? RK_CANWAIT : RK_LATCH) << 8);
        if (u) o->wr = pins; else o->wt = pins;
        return;
    }
    if (strcmp(q, "{\"cmd\":\"gpio\"}")) o->wr = pins;   /* a gpio read only reads */
    char v[24];
    req_verb(r, st, v, sizeof(v));
    if (!strcmp(v, "dac_out")) {
        o->k[o->n++] = (uint16_t)(RK_DAC << 8 | rk_id(q, "path"));
        if (!strstr(q, "\"v\":")) o->k[o->n++] = RK_ROUTE << 8;   /* routing only */
    } else if (!strcmp(v, "adc_read")) o->k[o->n++] = (uint16_t)(RK_ADC << 8 | rk_id(q, "source"));
    else if (!strcmp(v, "target_power")) o->k[o->n++] = (uint16_t)(RK_RAIL << 8 | rk_id(q, "supply"));
    else if (strcmp(v, "can_write") && strcmp(v, "can_read") && strcmp(v, "can_status"))
        for (unsigned k = 0; vb[k]; k++) if (!strncmp(v, vb[k], strlen(vb[k]))) { o->k[o->n++] = (uint16_t)(kd[k] << 8); break; }
}

/* Two keys of concurrent steps that may not meet: the same resource (an id 0 is all of its kind), but reads of one ADC
   source; routing against any ADC read. */
static bool rk_clash(uint16_t a, uint16_t b)
{
    const unsigned ka = a >> 8, kb = b >> 8;
    if ((ka == RK_ROUTE && kb == RK_ADC) || (ka == RK_ADC && kb == RK_ROUTE)) return true;
    if (ka != kb) return false;
    if (ka == RK_ADC) return (a & 0xFFu) != (b & 0xFFu);
    return !(a & 0xFFu) || !(b & 0xFFu) || a == b;
}

static const char *rk_text(uint16_t k)
{
    static const char *const t[] = { "", "stepper", "edge_latch", "soft_uart", "can_receive", "dac_path", "routing", "adc", "power_rail",
                                     "current_out", "nrst", "spi", "i2c", "can", "sensor" };
    return (k >> 8) < sizeof(t) / sizeof(t[0]) ? t[k >> 8] : "";
}

static int res_refuse(seq_run_t *r, seq_err_t *e, unsigned i, unsigned j, const char *what)
{
    char t[24], o[24], m[SEQ_MSG_MAX];
    lane_name(r, lane_of(&r->steps[i]), t, sizeof(t));
    lane_name(r, lane_of(&r->steps[j]) < 0 ? 0 : lane_of(&r->steps[j]), o, sizeof(o));
    const bool ob = lane_of(&r->steps[j]) <= 0, tb = lane_of(&r->steps[i]) <= 0;   /* the body, else a task: "task blink" */
    snprintf(m, sizeof(m), "%s%s (line %u) and %s%s (line %u) both use %s: only one of them may while both run", ob ? "the " : "task ", o,
             r->steps[j].line, tb ? "the " : "task ", t, r->steps[i].line, what);
    perr(e, SEQ_E_RESOURCE, &r->steps[i], (int)i, m, NULL, NULL,
         "move both steps into one task (or into the body), or end the task before the other uses it");
    snprintf(e->bp, sizeof(e->bp), "%.11s", what);
    snprintf(e->task, sizeof(e->task), "%s", t);
    snprintf(e->otask, sizeof(e->otask), "%s", o);
    e->other = (int16_t)j;
    e->oline = r->steps[j].line;
    return e->code;
}

/* BP0114: the cursors that run at once share no resource. The pins were kept in tk->coll (cleared here). */
static int tasks_check(seq_run_t *r, seq_err_t *e)
{
    int rc = 0;
    for (unsigned j = 0; j < r->nsteps && !rc; j++) {
        if (lane_of(&r->steps[j]) < 1 || !seq_placed(&r->steps[j])) continue;   /* each pair once: j is a task's */
        rk_t b;
        res_keys(r, j, &b);
        for (unsigned i = 0; i < r->nsteps && !rc; i++) {
            if (i == j || !seq_placed(&r->steps[i]) || (lane_of(&r->steps[i]) > 0 && i > j) || !concurrent(r, i, j)) continue;
            rk_t a;
            res_keys(r, i, &a);
            char m[SEQ_MSG_MAX];
            const uint16_t pw = (uint16_t)(a.wr & b.wr), pt = (uint16_t)((a.wt & b.wr) | (a.wr & b.wt));
            if (pt) {
                const unsigned w = (a.wt & b.wr) ? i : j, d = w == i ? j : i;
                snprintf(m, sizeof(m), "step %u (bp.wait_for) waits on LA%d, which step %u of another task drives", w, __builtin_ctz(pt) + 1, d);
                perr(e, SEQ_E_WAIT, &r->steps[w], (int)w, m, NULL, NULL, "wait on a pin no other task drives");
                snprintf(e->bp, sizeof(e->bp), "pin");
                rc = e->code;
                break;
            }
            if (pw) { snprintf(m, sizeof(m), "LA%d", __builtin_ctz(pw) + 1); rc = res_refuse(r, e, j, i, m); break; }
            for (unsigned x = 0; x < a.n && !rc; x++)
                for (unsigned y = 0; y < b.n && !rc; y++)
                    if (rk_clash(a.k[x], b.k[y])) rc = res_refuse(r, e, j, i, rk_text(b.k[y]));
        }
    }
    memset(r->tk->coll, 0, sizeof(uint16_t) * (r->nsteps + 1u));
    return rc;
}

/* Where a step keeps the executor (ns from t0): a bounded window, a hard step's arm to its status read. */
static bool busy_of(const seq_run_t *r, const seq_pstep_t *st, int64_t *a, int64_t *b)
{
    if (!seq_placed(st) || (st->xf & SEQ_XF_WAIT) || st->frame == SQ_NONE || st->level == SEQ_LV_BEST_EFFORT) return false;
    const int64_t t = ns_of(st->t);
    if (st->level == SEQ_LV_HARD) {
        *a = t - st->comp_ns - st->win_ns - SEQ_HARD_PREP_NS;
        *b = t + st->replay_extra_ns + seq_hard_status_ns(r->h.link_bit_ns ? r->h.link_bit_ns(r->h.ctx) : 0u);
    } else {
        *a = t - st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st);
        *b = t - st->comp_ns - SEQ_GUARD_NS + st->win_ns + SEQ_CHAIN_MARGIN_NS;
    }
    *b += SEQ_TASK_SWITCH_NS;   /* the switch to the other cursor after it (bench 6138bb8d 6: 4 us apart, 8.8 us late) */
    return true;
}

/* A step's passes: n, p ns apart (the for loop around it; loops around that one widen its last pass by w). */
typedef struct { int64_t p, w; uint32_t n; } pass_t;
static __attribute__((noinline)) pass_t passes(const seq_run_t *r, unsigned i)
{
    pass_t ps = { 0, 0, 1 };
    for (unsigned j = i; j-- > 0;) {
        const seq_pstep_t *s = &r->steps[j];
        if (s->kind == SQ_K_LOOP_END) { j = s->id; continue; }   /* a loop before the step: skipped */
        if (s->kind != SQ_K_LOOP || s->tgt <= i || (s->flags & SQ_SF_WHILE)) continue;
        /* range() is known to run (lo < hi, or > for a negative step) and to stay under SQ_LOOP_MAX: 32 bits */
        const uint32_t span = s->inc > 0 ? (uint32_t)s->hi - (uint32_t)s->lo : (uint32_t)s->lo - (uint32_t)s->hi, st = s->inc > 0 ? (uint32_t)s->inc : 0u - (uint32_t)s->inc;
        const int64_t cnt = span ? (span - 1u) / st + 1u : 1u, per = r->steps[s->tgt - 1u].dj * (int64_t)(1000000000u / SEQ_TICKS_PER_S);
        if (ps.n > 1u || ps.w) { ps.w += (int64_t)(ps.n - 1u) * ps.p + (cnt - 1) * per; ps.n = 1; ps.p = 0; }
        else { ps.n = (uint32_t)cnt; ps.p = per; }
    }
    return ps;
}

/* Two steps' windows [a, b) and [x, y) over all their passes: one pass of each meets */
static __attribute__((noinline)) bool meet(int64_t a, int64_t b, pass_t u, int64_t x, int64_t y, pass_t v)
{
    const int64_t q = v.p > 0 ? v.p : 1;
    b += u.w; y += v.w;
    for (uint32_t k = 0; k < u.n; k++, a += u.p, b += u.p) {
        const int64_t lo = a < y ? 0 : (a - y) / q + 1;   /* the first pass of v that ends after a */
        if (lo < (int64_t)v.n && x + lo * q < b) return true;
    }
    return false;
}

/* An anchored step i (on the body's t0) and [a, b): another cursor's anchored step is planned there, in any pass of a
   loop around either (bench 59b9eef0 6: a task's 45 us loop and a body step 2 ms in, both promoted, 5 misses) */
static bool cross_busy(const seq_run_t *r, unsigned i, int64_t a, int64_t b)
{
    if (r->steps[i].sf & SEQ_S5_FLOAT) return false;
    const pass_t u = passes(r, i);
    for (unsigned j = 0; j < r->nsteps; j++) {
        int64_t x, y;
        if (r->steps[j].sf & SEQ_S5_FLOAT || !concurrent(r, i, j) || !busy_of(r, &r->steps[j], &x, &y)) continue;
        if (meet(a, b, u, x, y, passes(r, j))) return true;
    }
    return false;
}

/* BP0110 across cursors: two anchored bounded steps whose masked writes meet (after schedule). allow_overlap runs them. */
static int tasks_cross(seq_run_t *r, seq_err_t *e)
{
    for (unsigned i = 0; i < r->nsteps; i++) {
        int64_t a, b;
        if (lane_of(&r->steps[i]) < 1 || (r->steps[i].sf & SEQ_S5_FLOAT) || !busy_of(r, &r->steps[i], &a, &b)) continue;
        for (unsigned j = 0; j < r->nsteps; j++) {
            int64_t x, y;
            if ((lane_of(&r->steps[j]) > 0 && j > i) || (r->steps[j].sf & SEQ_S5_FLOAT) || !concurrent(r, i, j) || !busy_of(r, &r->steps[j], &x, &y) ||
                !(x < b && a < y)) continue;
            char m[SEQ_MSG_MAX + 64], n1[24], n2[24], t1[24], t2[24];   /* perr keeps what fits */
            lane_name(r, lane_of(&r->steps[i]), n1, sizeof(n1));
            lane_name(r, lane_of(&r->steps[j]), n2, sizeof(n2));
            seq_fmt_us((double)((ns_of(r->steps[i].t) > ns_of(r->steps[j].t) ? ns_of(r->steps[i].t) - ns_of(r->steps[j].t) : ns_of(r->steps[j].t) - ns_of(r->steps[i].t)) / 1000), t1, sizeof(t1));
            seq_fmt_us((double)(((a < x ? y - a : b - x) + 999) / 1000), t2, sizeof(t2));
            snprintf(m, sizeof(m), "step %u of %s and step %u of %s are %s apart; their masked writes need %s", i, n1, j, n2, t1, t2);
            if (conflict(r, e, (int)i, (int)j, SEQ_RES_FPGA, m)) return e->code;
        }
    }
    return 0;
}

/* After hard_pass: pairs of steps of two cursors that may meet at run time (one of them floats: its earliest time is its
   plan, its latest unknown). require refuses the first (BP0111); the plan lists them (conflicts_possible). */
static int tasks_possible(seq_run_t *r, seq_err_t *e)
{
    seq_tasks_t *tk = r->tk;
    for (unsigned i = 0; i < r->nsteps; i++) {
        int64_t a, b;
        if (lane_of(&r->steps[i]) < 1 || !busy_of(r, &r->steps[i], &a, &b)) continue;
        for (unsigned j = 0; j < r->nsteps; j++) {
            int64_t x, y;
            const seq_pstep_t *si = &r->steps[i], *sj = &r->steps[j];
            if ((lane_of(sj) > 0 && j > i) || !concurrent(r, i, j) || !busy_of(r, sj, &x, &y)) continue;
            if (!((si->sf | sj->sf) & SEQ_S5_FLOAT)) {   /* both anchored: a later pass of a loop (the first: tasks_cross) */
                if ((x < b && a < y) || !meet(a, b, passes(r, i), x, y, passes(r, j))) continue;
            } else if (!(x < ((si->sf & SEQ_S5_FLOAT) ? INT64_MAX : b) && a < ((sj->sf & SEQ_S5_FLOAT) ? INT64_MAX : y))) continue;
            if (r->opts.require != SEQ_REQ_NONE) {
                char m[SEQ_MSG_MAX], n[24];
                lane_name(r, lane_of(sj), n, sizeof(n));
                snprintf(m, sizeof(m), "step %u may meet step %u of %s at run time", i, j, n);
                perr(e, SEQ_E_LEVEL, si, (int)i, m, NULL, NULL, "fix both on one anchor (no wait or decision before them), or drop require");
                e->other = (int16_t)si->level;
                e->res = r->opts.require;
                return e->code;
            }
            if (tk->ncp < SEQ_CP_MAX) { tk->cp[tk->ncp][0] = (uint16_t)j; tk->cp[tk->ncp][1] = (uint16_t)i; tk->ncp++; }
        }
    }
    return 0;
}

/* A capture step before its plan is stored (seq_cap_prep): the whole window must fit (else BP0112 memory with the rate
   that fits), and its start write goes where no body window is (pre grows: the start moves earlier). A plan that fails
   is left to seq_cap_prep, which reports it. */
static int cap_step_plan(seq_run_t *r, seq_err_t *e)
{
    seq_cap_t *c = &r->cap;
    const seq_pstep_t *cs = &r->steps[c->cstep];
    char m[SEQ_MSG_MAX], fix[96], reason[12];
    for (unsigned tries = 0; tries < 16u; tries++) {
        seq_frame_t fr;
        if (seq_cap_plan(c, &c->x_f, c->x_first, c->x_bit, &fr, reason, sizeof(reason), m, sizeof(m)) != 0) return 0;
        if (c->la_n < c->la_want || c->adc_n < c->adc_want) {
            const bool la = c->la_n < c->la_want;
            const uint32_t div = la ? c->la_div : c->adc_div;
            const double fit = (double)SEQ_CAP_CLK_HZ / (double)div * (double)(la ? c->la_n : c->adc_n) / (double)(la ? c->la_want : c->adc_want);
            const unsigned long win_us = (unsigned long)(((double)c->pre_ns + (double)c->body_end_ns) / 1e3 + (double)c->post_us + 0.5);   /* newlib-nano's printf has no %f */
            snprintf(m, sizeof(m), "capture: the %s window of %lu.%03lu ms does not fit the sample memory at %lu S/s: %lu S/s or less fits", la ? "LA" : "ADC", win_us / 1000u, win_us % 1000u,
                     (unsigned long)(SEQ_CAP_CLK_HZ / div), (unsigned long)fit);
            snprintf(fix, sizeof(fix), "%s=%lu, or a shorter %s", la ? "rate_hz" : "adc_rate_hz", (unsigned long)fit, c->trig ? "timeout or post" : "pre or post");
            return cap_refuse(e, cs, (int)c->cstep, "memory", m, fix);
        }
        int64_t a, b, d = 0;
        (void)cap_win(r, &a, &b);
        for (unsigned i = 0; i < r->nsteps && !d; i++) {
            const seq_pstep_t *st = &r->steps[i];
            if (!SEQ_TIMED(st->sec) || !seq_placed(st) || st->level == SEQ_LV_BEST_EFFORT || st->frame == SQ_NONE || (st->xf & SEQ_XF_WAIT)) continue;
            const int64_t t = ns_of(st->t);
            const int64_t x = t - (int64_t)st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st), y = t - (int64_t)st->comp_ns + (int64_t)st->win_ns;
            if (x < b && a < y) d = b - x;   /* the start goes before that window */
        }
        if (!d) return 0;
        c->pre_req_us += (uint32_t)((d + 999) / 1000);
    }
    snprintf(m, sizeof(m), "capture: no room for the capture's start write between the steps before line %u", cs->line);
    return cap_refuse(e, cs, (int)c->cstep, "schedule", m, "leave 100 us without other steps before the capture's window");
}

int seq_prep_x(seq_run_t *r, seq_err_t *e)
{
    int rc;
    if (r->tk && (rc = tasks_check(r, e)) != 0) return rc;
    if (r->tk && (rc = tasks_cross(r, e)) != 0) return rc;
    if (r->cap.state && (rc = cap_plan(r, r->prep_bit_ns, e)) != 0) return rc;
    if ((rc = seq_fs_prep(r, e)) != 0) return rc;
    if ((rc = seq_stim_prep(r, e)) != 0) return rc;
    /* a stimulus in the body that ends by itself keeps its target busy for its program: the run option's window covers
       it (bench 1c: a 10 ms ramp at 1 ms, the window ended 4 ms after its step); a capture step has its own window */
    for (unsigned k = 0; r->cap.state && !r->cap.step_on && r->stx && k < r->stx->n; k++) {
        const seq_stim_t *s = &r->stx->s[k];
        if (s->repeat || r->steps[s->step].sec != SQ_SEC_BODY) continue;
        const int64_t end = ns_of(r->steps[s->step].t) + (int64_t)(s->dur * 1e9);
        if (end > r->cap.body_end_ns) r->cap.body_end_ns = end;
    }
    if (r->cap.state && r->cap.step_on && (rc = cap_step_plan(r, e)) != 0) return rc;
    if (r->cap.state && (rc = seq_cap_prep(r, e)) != 0) return rc;
    if (r->cap.step_on) {   /* a capture step whose start write comes before t0: the body's lead holds it (as the run option's) */
        const int64_t a = r->cap.org_ns + r->cap.start_ns - (int64_t)r->cap.comp_ns;
        r->cap.back_ns = a < 0 ? (uint32_t)-a : 0u;
        r->cap.st_tk = a > 0 ? (uint64_t)a / SEQ_NS_PER_TICK : 0u;
        r->cap.to_tk = (uint64_t)(r->cap.org_ns + (int64_t)r->cap.timeout_us * 1000) / SEQ_NS_PER_TICK;
        r->cap.post_tk = (uint64_t)r->cap.post_us * 1000u / SEQ_NS_PER_TICK;
        /* its step has nothing to do at its time (the timer items do it): the executor passes it as a sleep() */
        r->steps[r->cap.cstep].kind = SQ_K_SLEEP;
    }
    /* an edge set holds the arm buffer, a capture's trigger the edge latch (an edge would replay an armed step): the
       steps stay bounded */
    if (r->fs_edge < 0 && !r->cap.trig) hard_pass(r, r->prep_bit_ns);
    if ((rc = require_check(r, e, true)) != 0) return rc;
    if (r->tk && (rc = tasks_possible(r, e)) != 0) return rc;
    r->hard_ok = r->nhard != 0 || r->nwait != 0 || r->start_la > 0 || r->fs_edge >= 0 || r->cap.trig;   /* the executor's: the sync edges have not run yet */
    leads(r);
    return 0;
}
