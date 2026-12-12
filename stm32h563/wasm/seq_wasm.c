/* seq_wasm.c: the timed-sequence compiler (../src/seq_compile.c, seq_lex.c, seq_eval.c) behind the
 * same WASM ABI as sd_wasm.c (README.md). One export:
 *
 *   seq_compile(src_ptr, len, line_offset) -> out_len     JSON at out_ptr():
 *     {"ok":true,"prog_bytes":N,"steps":N,"params":[{"name":"x","required":true}]}
 *     {"ok":false,"code":"seq_compile_error","line":L,"col":C,"message":"...","fix":"..."}
 *     (a fault set's or a stimulus's refusal also has "reason", as the pod's error)
 *
 *   seq_plan(...)       the planned steps and times, no run (below)
 *   seq_simulate(...)   run the program on the pod's own executor with a virtual clock (the end of this file)
 *
 * The pod runs the same C in its xip_seq image, so the SDK reports the pod's own messages before
 * anything is sent. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "sd_wasm.h"
#include "seq_prog.h"
#include "seq_run.h"
#include "seq_builtins.h"
#include "seq_sim.h"
#include "bp_json.h"
#include <stdio.h>
#include <stdlib.h>

#if defined(__wasm__)
#define EXPORT(name) __attribute__((export_name(name)))
#else
#define EXPORT(name)
#endif

uint32_t sdw_out_text(const char *s, size_t n);
void sdw_out_begin(void);
void sdw_out_put(const char *s, size_t n);
uint32_t sdw_out_finish(void);
void *sdw_alloc(uint32_t n);
void sdw_free(void *p);

static _Alignas(8) uint8_t g_work[SEQ_CC_WORK];
static _Alignas(8) uint8_t g_prog[SQ_PROG_MAX];
static char g_text[2048 + 64 * 40];
static size_t g_n;

static void ch(char c) { if (g_n + 1 < sizeof(g_text)) g_text[g_n++] = c; }
static void lit(const char *s) { while (*s) ch(*s++); }
static void num(unsigned u) {
    char d[12]; unsigned n = 0;
    do { d[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    while (n) ch(d[--n]);
}
static void jstr(const char *s) {
    ch('"');
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { ch('\\'); ch((char)c); }
        else if (c == '\n') lit("\\n");
        else if (c < 0x20) { lit("\\u00"); ch("0123456789abcdef"[c >> 4]); ch("0123456789abcdef"[c & 15]); }
        else ch((char)c);
    }
    ch('"');
}

static const char *code_name(int c)
{
    switch (c) {
    case SEQ_E_SYNTAX: return "seq_compile_error";
    case SEQ_E_UNKNOWN_BUILTIN: return "seq_unknown_builtin";
    case SEQ_E_NOT_YET: return "seq_not_supported_yet";
    case SEQ_E_BAD_ARG: return "seq_bad_argument";
    case SEQ_E_TOO_MANY_STEPS: return "seq_too_many_steps";
    case SEQ_E_NOT_TIMED: return "seq_step_not_timed";
    case SEQ_E_TIME_BACKWARDS: return "seq_time_backwards";
    case SEQ_E_TOO_LONG: return "seq_too_long";
    case SEQ_E_SCHEDULE: return "seq_schedule_conflict";
    case SEQ_E_LEVEL: return "seq_level_not_met";
    case SEQ_E_CAPTURE: return "seq_capture_unavailable";
    case SEQ_E_WAIT: return "seq_wait_unavailable";
    case SEQ_E_MONITOR: return "seq_monitor_unavailable";
    case SEQ_E_RESOURCE: return "seq_resource_shared";
    case SEQ_E_FSET: return "seq_fault_set_unavailable";
    case SEQ_E_STIM: return "seq_stimulus_unavailable";
    case SEQ_E_TABLE: return "seq_table_mismatch";
    case SEQ_E_OPTS: return "seq_bad_option";
    default: return "seq_compile_error";
    }
}

EXPORT("seq_compile") uint32_t seqw_compile(const char *src, uint32_t len, int32_t line_offset)
{
    size_t plen = 0;
    seq_err_t err;
    memset(&err, 0, sizeof(err));
    g_n = 0;
    int rc = seq_compile(g_work, sizeof(g_work), src, len, line_offset, g_prog, sizeof(g_prog), &plen, &err);
    if (rc != 0) {
        lit("{\"ok\":false,\"code\":"); jstr(code_name(rc));
        lit(",\"line\":"); num(err.line); lit(",\"col\":"); num(err.col);
        lit(",\"message\":"); jstr(err.msg); lit(",\"fix\":"); jstr(err.fix);
        if (err.bp[0]) { lit(",\"reason\":"); jstr(err.bp); }   /* a fault set's or a stimulus's refusal: as the pod's */
        ch('}');
    } else {
        lit("{\"ok\":true,\"prog_bytes\":"); num((unsigned)plen);
        lit(",\"steps\":"); num(sq_nsteps(g_prog)); lit(",\"params\":[");
        bool first = true;
        uint32_t o = SQ_HDR_SIZE;
        while (o + 4u <= plen) {
            const uint8_t *r = g_prog + o;
            if (sq_u16(r) < 4u) break;
            if (r[2] == SQ_REC_PARAM) {
                if (!first) ch(',');
                first = false;
                lit("{\"name\":"); jstr((const char *)g_prog + sq_u16(r + 4) + 4);
                lit(",\"required\":"); lit(sq_u16(r + 6) == SQ_NONE ? "true" : "false"); ch('}');
            }
            o += sq_u16(r);
        }
        lit("]}");
    }
    g_text[g_n] = 0;
    return sdw_out_text(g_text, g_n);
}

/* ---- seq_plan: compile, bind the arguments, resolve the names, build every command, plan the times ----
 *
 *   seq_plan(src, len, args, args_len, wiring, wiring_len[, opts, opts_len]) -> out_len     JSON at out_ptr():
 *     {"ok":true,"steps":[{"i":0,"line":5,"builtin":"gpio.high","cmd":"gpio","class":"F","section":"body",
 *                          "planned_us":0,"level":"bounded","resource":"fpga","effect_us":0,"request":{...}}],"total_us":N}
 *     {"ok":false,"code":"seq_bad_argument","step":2,"line":7,"col":5,"message":"...","fix":"...","other":3,"resource":"fpga"}
 *
 * Everything that needs no live pod: no gate checks (those need the pod's state), no clock. args is the run
 * request's args object, wiring a map of names to "LA5" or "3v3" (either may be empty), opts the run options
 * (trigger_out, mark_steps, require, allow_overlap, start_on, start_timeout_ms, gateware: the pod's gateware version, hard
 * steps and waits from 70 on, left out: 70; may be left out). A bp.wait_for step shows "level":"wait" and its "wait"
 * (la, edge, timeout_us); the first step after a wait (or start_on's edge) that moved to the reaction time says
 * "after_edge":true. Times after a wait are from its planned time (the pod puts them on the edge). A step with no sleep/at before it chains:
 * it moves to run once the previous step's resource is free ("chained":true, planned_us moved, and every later
 * step moves with it until the next at). level is what the step's command runs at
 * from its request alone, with the same schedule check as the pod; the pod may still run a step best effort
 * (its pin state before the run decides, for example a pull-up change in 5 V mode). effect_us (bounded steps):
 * when the change reaches the pin (the planned time to 0.1 us; the pod starts the write that much earlier).
 * Safety (phase 5b): safe_state's steps have "section":"safe_state" and their level (they run from the trip, as soon as
 * possible); a step with max_duration has "max_duration_us"; "monitors" lists each monitor (read kind, every_us,
 * cost_us, load_pct, on_fail, confirm, scope: "body" or "block") with "monitor_load_pct" in total (the pod refuses over
 * 40); "max_duration" lists each timed output's reset request (its default). A monitor's reads are not in "steps". */
static char g_args[4096], g_wiring[4096], g_opts[512];

static void *plan_alloc(size_t n) { void *p = sdw_alloc((uint32_t)n); if (p) memset(p, 0, n); return p; }
static void plan_release(void *p) { sdw_free(p); }
static int plan_wire(void *ctx, const char *name, char *out, size_t cap)
{
    (void)ctx;
    return g_wiring[0] && bp_json_get(g_wiring, name, out, cap) && out[0] ? 0 : -1;
}

static void put(const char *s) { sdw_out_put(s, strlen(s)); }
static void putn(unsigned long v) { char t[24]; snprintf(t, sizeof(t), "%lu", v); put(t); }
static void putj(const char *s)
{
    char t[2];
    sdw_out_put("\"", 1);
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') sdw_out_put("\\", 1);
        if ((unsigned char)*s < 0x20) { put("?"); continue; }
        t[0] = *s; sdw_out_put(t, 1);
    }
    sdw_out_put("\"", 1);
}

/* A refusal of compile or prepare as JSON (seq_plan and seq_simulate). */
static uint32_t put_prep_error(int rc, const seq_err_t *err_)
{
    const seq_err_t err = *err_;
    put("{\"ok\":false,\"code\":"); putj(code_name(rc));
    put(",\"step\":"); if (err.step < 0) put("-1"); else putn((unsigned long)err.step);
    put(",\"line\":"); putn(err.line); put(",\"col\":"); putn(err.col);
    put(",\"message\":"); putj(err.msg); put(",\"fix\":"); putj(err.fix);
    if (rc == SEQ_E_LEVEL) { put(",\"level\":"); putj(err.other == SEQ_LV_HARD ? "hard" : err.other == SEQ_LV_BOUNDED ? "bounded" : "best_effort"); put(",\"required\":"); putj(err.res == SEQ_REQ_HARD ? "hard" : "bounded"); }
    if (rc == SEQ_E_CAPTURE || rc == SEQ_E_WAIT || rc == SEQ_E_MONITOR || rc == SEQ_E_FSET || rc == SEQ_E_STIM) { put(",\"reason\":"); putj(err.bp); }
    if (rc == SEQ_E_RESOURCE) {
        put(",\"task\":"); putj(err.task); put(",\"resource\":"); putj(err.bp); put(",\"other\":"); putn((unsigned long)err.other);
        put(",\"other_task\":"); putj(err.otask); put(",\"other_line\":"); putn(err.oline);
    }
    if (rc == SEQ_E_SCHEDULE) { put(",\"other\":"); put(err.other < 0 ? "-1" : ""); if (err.other >= 0) putn((unsigned long)err.other); put(",\"resource\":"); putj(err.bp); }
    put("}");
    return sdw_out_finish();
}

EXPORT("seq_plan") uint32_t seqw_plan(const char *src, uint32_t len, const char *args, uint32_t alen, const char *wiring, uint32_t wlen,
                                      const char *opts, uint32_t olen)
{
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    o.hard_plan = true;   /* the gateware has the apply pulse unless opts.gateware says otherwise */
    g_opts[0] = '\0';
    if (opts && olen && olen < sizeof(g_opts)) { memcpy(g_opts, opts, olen); g_opts[olen] = '\0'; }
    if (g_opts[0]) {
        char v[16];
        (void)bp_json_get_fit(g_opts, "trigger_out", o.trigger_out, sizeof(o.trigger_out));
        (void)bp_json_get_fit(g_opts, "mark_steps", o.mark_steps, sizeof(o.mark_steps));
        if (!strcmp(o.trigger_out, "null")) o.trigger_out[0] = '\0';
        if (!strcmp(o.mark_steps, "null")) o.mark_steps[0] = '\0';
        if (bp_json_get(g_opts, "require", v, sizeof(v))) o.require = !strcmp(v, "bounded") ? SEQ_REQ_BOUNDED : !strcmp(v, "hard") ? SEQ_REQ_HARD : SEQ_REQ_NONE;
        o.allow_overlap = bp_json_flag(g_opts, "allow_overlap");
        if (bp_json_get(g_opts, "gateware", v, sizeof(v)) && strcmp(v, "null") != 0) o.hard_plan = strtol(v, NULL, 10) >= (long)SEQ_HARD_GW_MIN;
        static char capture[SEQ_CAP_OPT_MAX];
        if (bp_json_object(g_opts, "capture", capture, sizeof(capture))) o.capture = capture;
        char so[64];
        if (bp_json_object(g_opts, "start_on", so, sizeof(so))) {
            (void)bp_json_get_fit(so, "la", o.start_on, sizeof(o.start_on));
            char ev[12];
            if (!bp_json_get(so, "edge", ev, sizeof(ev))) ev[0] = '\0';   /* rising */
            o.start_edge = !strcmp(ev, "falling") ? SEQ_EDGE_FALLING : !strcmp(ev, "edge") ? SEQ_EDGE_EITHER : SEQ_EDGE_RISING;
        }
        if (bp_json_get(g_opts, "start_timeout_ms", v, sizeof(v)) && strcmp(v, "null") != 0) o.start_timeout_ms = (uint32_t)strtoul(v, NULL, 10);
    }
    size_t plen = 0;
    seq_err_t err;
    memset(&err, 0, sizeof(err));
    sdw_out_begin();
    g_args[0] = g_wiring[0] = '\0';
    if (args && alen && alen < sizeof(g_args)) { memcpy(g_args, args, alen); g_args[alen] = '\0'; }
    if (wiring && wlen && wlen < sizeof(g_wiring)) { memcpy(g_wiring, wiring, wlen); g_wiring[wlen] = '\0'; }
    int rc = seq_compile(g_work, sizeof(g_work), src, len, 0, g_prog, sizeof(g_prog), &plen, &err);
    seq_run_t r;
    memset(&r, 0, sizeof(r));
    if (rc == 0) {
        const seq_hooks_t h = { .wire = plan_wire, .alloc = plan_alloc, .release = plan_release };
        rc = seq_prepare(&r, &h, g_prog, plen, g_args[0] ? g_args : NULL, &o, &err);
    }
    if (rc != 0) return put_prep_error(rc, &err);
    static const char *const sec[] = { "setup", "body", "finally", "safe_state" };
    put("{\"ok\":true,\"steps\":[");
    bool first = true;
    uint64_t end_ticks = 0;
    for (unsigned i = 0; i < r.nsteps; i++) {
        const seq_pstep_t *st = &r.steps[i];
        if ((SEQ_TIMED(st->sec) || st->sec == SQ_SEC_FINALLY) && st->t > end_ticks) end_ticks = st->t;
        if (st->kind != SQ_K_CALL || st->sec == SQ_SEC_MON) continue;   /* a monitor's reads: in monitors */
        const seq_bname_t *bn = &k_seq_names[st->bi];
        const char *req = r.pool + st->req_off;
        char verb[24];
        unsigned vn = 0;
        while (req[8 + vn] && req[8 + vn] != '"' && vn + 1 < sizeof(verb)) { verb[vn] = req[8 + vn]; vn++; }
        verb[vn] = '\0';
        if (!first) put(",");
        first = false;
        put("{\"i\":"); putn(i); put(",\"line\":"); putn(st->line);
        if (st->sec >= SEQ_SEC_T0) { put(",\"task\":"); putn(st->sec - SEQ_SEC_T0 + 1u); }
        put(",\"builtin\":");
        putj(bn->name);
        put(",\"cmd\":"); putj(verb);
        put(",\"class\":\""); { char c[2] = { "FBPRWS"[bn->cls < 6 ? bn->cls : 0], 0 }; put(c); }
        put("\",\"section\":"); putj(sec[SEQ_TIMED(st->sec) ? 1 : st->sec < 4 ? st->sec : 2]);
        put(",\"planned_us\":"); putn((unsigned long)(st->sec == SQ_SEC_SETUP ? 0 : st->t * 1000000ull / SEQ_TICKS_PER_S));
        if (st->sec == SQ_SEC_SAFE) {   /* from the trip, as soon as possible */
            put(",\"level\":"); putj(st->level != SEQ_LV_BEST_EFFORT ? "bounded" : "best_effort");
            if (st->res) { put(",\"resource\":"); putj(seq_res_name(st->res)); }
        }
        if (st->md_us && (st->sf & SEQ_S5_MD_START)) { put(",\"max_duration_us\":"); putn((unsigned long)st->md_us); }
        if (st->xf & SEQ_XF_WAIT) {
            static const char *const en[] = { "rising", "rising", "falling", "edge" };
            put(",\"level\":\"wait\",\"wait\":{\"la\":"); putn((unsigned long)st->pin); put(",\"edge\":"); putj(en[st->wedge & 3u]);
            put(",\"timeout_us\":"); putn(st->dur_us); put("}");
        } else if (SEQ_TIMED(st->sec)) {
            const bool bnd = st->level != SEQ_LV_BEST_EFFORT;
            put(",\"level\":"); putj(st->level == SEQ_LV_HARD ? "hard" : bnd ? "bounded" : "best_effort");
            if (st->res) { put(",\"resource\":"); putj(seq_res_name(st->res)); }
            if (bnd) {   /* the write starts its latency earlier, so the change lands at the planned time; 1/10 us */
                const unsigned long long t10 = (st->t * 10000000ull + SEQ_TICKS_PER_S / 2u) / SEQ_TICKS_PER_S;   /* 64-bit: 0.1 us passes 2^32 at 429 s */
                put(",\"effect_us\":"); putn((unsigned long)(t10 / 10u)); if (t10 % 10u) { char d[3] = { '.', (char)('0' + t10 % 10u), 0 }; put(d); }
            }
            if (st->xf & SEQ_XF_TRIGGER) put(",\"trigger\":true");
            if (st->xf & SEQ_XF_CHAIN) put(",\"chained\":true");
            if (st->xf & SEQ_XF_REACT) put(",\"after_edge\":true");
            if (st->flags & SEQ_PF_DECIDE) put(",\"after_decision\":true");
            if (st->conflict >= 0) { put(",\"conflict_with\":"); putn((unsigned long)st->conflict); }
            if (st->sf & SEQ_S5_FLOAT) put(",\"anchored\":false");   /* tasks: after a wait or a decision, its time moves at run time */
        }
        if (st->nest) { put(",\"loops\":"); putn(st->nest); }
        put(",\"request\":");
        sdw_out_put(req, st->req_len);
        put("}");
    }
    put("]");
    if (r.flow) {   /* control flow: each flow step, its target, a loop's range, a deadline's length; planned_us is on its own path's time */
        static const char *const kn[] = { "jump", "branch", "loop", "loop_end", "deadline", "deadline_end" };
        put(",\"flow\":[");
        first = true;
        for (unsigned i = 0; i < r.nsteps; i++) {
            const seq_pstep_t *st = &r.steps[i];
            if (!SQ_K_FLOW(st->kind)) continue;
            if (!first) put(",");
            first = false;
            put("{\"i\":"); putn(i); put(",\"line\":"); putn(st->line); put(",\"kind\":"); putj(kn[(st->kind - SQ_K_JUMP) % 6u]);
            put(",\"target\":"); putn(st->tgt);
            if (st->kind == SQ_K_LOOP && (st->flags & SQ_SF_WHILE)) put(",\"while\":true");
            else if (st->kind == SQ_K_LOOP) {
                char t[48];
                snprintf(t, sizeof(t), ",\"range\":[%ld,%ld,%ld]", (long)st->lo, (long)st->hi, (long)st->inc);
                put(t);
            }
            if (st->kind == SQ_K_DEADLINE) {
                put(",\"timeout_us\":"); putn((unsigned long)((uint64_t)st->dj * 1000000ull / SEQ_TICKS_PER_S));
                if (st->flags & SQ_SF_WAIT) put(",\"wait_for\":true");
                if (st->flags & SQ_SF_FAULT) put(",\"fault\":true");
            }
            put("}");
        }
        put("]");
    }
    if (r.nmon) {   /* the monitors: their schedule, their share of the executor */
        static const char *const onf[] = { "fault", "abort", "safe_state" };
        unsigned long load = 0;
        put(",\"monitors\":[");
        for (unsigned k = 0; k < r.nmon; k++) {
            const seq_mon_t *m = &r.mon[k];
            const unsigned long every_us = (unsigned long)((uint64_t)m->every * 1000000ull / SEQ_TICKS_PER_S);
            const unsigned long ppm = every_us ? (unsigned long)((uint64_t)m->cost_ns * 1000ull / every_us) : 0u;   /* cost / every, ppm */
            load += ppm;
            if (k) put(",");
            put("{\"m\":"); putn(k); put(",\"line\":"); putn(r.steps[m->step].line);
            put(",\"name\":"); if (m->name != SQ_NONE) putj((const char *)r.prog + m->name + 4u); else put("null");
            put(",\"read\":"); putj(m->adc ? "adc" : "gpio");
            put(",\"every_us\":"); putn(every_us); put(",\"cost_us\":"); putn(m->cost_ns / 1000u);
            put(",\"load_pct\":"); putn(ppm / 10000u);
            put(",\"on_fail\":"); putj(onf[m->on_fail < 3u ? m->on_fail : 0]); put(",\"confirm\":"); putn(m->confirm);
            put(m->whole ? ",\"scope\":\"body\"}" : ",\"scope\":\"block\"}");
        }
        put("],\"monitor_load_pct\":"); putn(load / 10000u);
    }
    if (r.tk) {   /* tasks: each one's start and its planned end (the longest path), the pairs that may meet at run time */
        put(",\"tasks\":[");
        for (unsigned k = 0; k < r.tk->ntask; k++) {
            const seq_pstep_t *ts = &r.steps[r.tk->task_step[k]];
            if (k) put(",");
            put("{\"task\":"); putn(k + 1u); put(",\"name\":");
            if (ts->expr != SQ_NONE) putj((const char *)r.prog + ts->expr + 4u); else put("null");
            put(",\"line\":"); putn(ts->line); put(",\"join\":"); put((ts->flags & SQ_SF_JOIN) ? "true" : "false");
            put(",\"start_us\":"); putn((unsigned long)(ts->t * 1000000ull / SEQ_TICKS_PER_S));
            put(",\"end_us\":"); putn((unsigned long)(r.steps[r.tk->end_step[k]].t * 1000000ull / SEQ_TICKS_PER_S));
            put(",\"anchored\":"); put((ts->sf & SEQ_S5_FLOAT) ? "false}" : "true}");
        }
        put("],\"conflicts_possible\":[");
        for (unsigned k = 0; k < r.tk->ncp; k++) {
            const unsigned a = r.tk->cp[k][0], b = r.tk->cp[k][1];
            if (k) put(",");
            put("{\"i\":"); putn(a); put(",\"task\":"); putn(r.steps[a].sec >= SEQ_SEC_T0 ? r.steps[a].sec - SEQ_SEC_T0 + 1u : 0u);
            put(",\"other\":"); putn(b); put(",\"other_task\":"); putn(r.steps[b].sec - SEQ_SEC_T0 + 1u); put("}");
        }
        put("]");
    }
    if (r.nmd) {   /* max_duration: the outputs with a timer, their default (the reset request) */
        put(",\"max_duration\":[");
        for (unsigned k = 0; k < r.nmd; k++) {
            if (k) put(",");
            put("{\"reset\":"); put(r.pool + r.md[k].reset); put("}");
        }
        put("]");
    }
    put(",\"total_us\":"); putn((unsigned long)(end_ticks * 1000000ull / SEQ_TICKS_PER_S));
    if (r.start_la > 0) put(",\"t0_source\":\"start_on\"");
    if (r.cap.state) {   /* the run's capture: its window from t0, rates and sample counts (the pod's gateware may lower them) */
        char cj[640];
        bp_emit_t ce;
        bp_emit_init(&ce, cj, sizeof(cj));
        seq_cap_json(&r.cap, &ce, false, -1);
        if (bp_emit_ok(&ce)) { put(",\"capture\":"); sdw_out_put(cj, bp_emit_len(&ce)); }
    }
    put("}");
    seq_run_free(&r);
    return sdw_out_finish();
}

/* ---- seq_simulate: the pod's executor on a virtual clock, against a scripted world (seq_sim.c) ----
 *
 *   seq_simulate(src, len, run, run_len, stim, stim_len, line_offset) -> out_len     JSON at out_ptr():
 *     {"ok":true,"result":{...}}     the run's result JSON as the pod writes it (status done or failed)
 *     {"ok":false,"code":"seq_...",...}   a refusal of compile or prepare, as seq_plan's
 *     {"ok":false,"code":"sim_missing_input","what":"pin","name":"LA4","step":2,"line":7}   an input the program
 *                         reads or waits on is not in the script ("what": pin, source, edge_pin, uart, can)
 *     {"ok":false,"code":"sim_too_long"}   the run never ended (a loop with no sleep)
 *
 * run is the run request's JSON ({"args":{...},"wiring":{...},"timeout_s":..,"require":..,"start_on":{..},..}),
 * parsed by prepare as on the pod; stim the world's text (seq_sim.c); line_offset as seq_compile's (the lines in the
 * result and the messages are the file's). */
static char g_run_json[8192], g_sim_msg[96];

EXPORT("seq_simulate") uint32_t seqw_simulate(const char *src, uint32_t len, const char *run, uint32_t rlen, const char *stim, uint32_t slen, int32_t line_offset)
{
    size_t plen = 0;
    seq_err_t err;
    memset(&err, 0, sizeof(err));
    sdw_out_begin();
    if (rlen >= sizeof(g_run_json)) {
        put("{\"ok\":false,\"code\":\"sim_bad_input\",\"message\":\"the run request is too large\"}");
        return sdw_out_finish();
    }
    memcpy(g_run_json, run, rlen);
    g_run_json[rlen] = '\0';
    if (seqsim_load(stim, slen, g_sim_msg, sizeof(g_sim_msg)) != 0) {
        put("{\"ok\":false,\"code\":\"sim_bad_input\",\"message\":"); putj(g_sim_msg); put("}");
        return sdw_out_finish();
    }
    int rc = seq_compile(g_work, sizeof(g_work), src, len, line_offset, g_prog, sizeof(g_prog), &plen, &err);
    if (rc != 0) return put_prep_error(rc, &err);
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    o.run_json = g_run_json;
    o.wiring = seqsim_wiring_buf(&o.wiring_cap);
    seq_run_t r;
    memset(&r, 0, sizeof(r));
    rc = seq_prepare(&r, seqsim_hooks(), g_prog, plen, NULL, &o, &err);
    if (rc != 0) return put_prep_error(rc, &err);
    seqsim_bind(&r);
    seq_run_sync(&r);
    seqsim_bind(NULL);
    const seqsim_err_t *se = seqsim_error();
    if (se->kind) {
        static const char *const what[] = { "", "pin", "source", "edge_pin", "uart", "can", "" };
        if (se->kind == SEQSIM_TOO_LONG) put("{\"ok\":false,\"code\":\"sim_too_long\"}");
        else {
            put("{\"ok\":false,\"code\":\"sim_missing_input\",\"what\":"); putj(what[se->kind]);
            put(",\"name\":"); putj(se->name);
            put(",\"step\":"); if (se->step < 0) put("-1"); else putn((unsigned long)se->step);
            put(",\"line\":"); putn(se->line); put("}");
        }
    } else if (!r.result) {
        put("{\"ok\":false,\"code\":\"sim_no_result\"}");
    } else {
        put("{\"ok\":true,\"result\":");
        sdw_out_put(r.result, r.result_len);
        put("}");
    }
    seq_run_free(&r);
    return sdw_out_finish();
}
