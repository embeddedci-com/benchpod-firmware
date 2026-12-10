/* ============================================================================
 * seq_result.c — the result JSON of a finished run (seq_run.h). Runs once, after the last step, so it
 * lives in the compiler's XIP image (built with SEQ_EVAL_CC: its copy of the evaluator); the executor asks
 * for it through seq_hooks_t.result.
 * ========================================================================== */
#include "seq_run.h"
#include "seq_builtins.h"
#include "bp_json.h"

#include <stdio.h>
#include <string.h>

/* newlib-nano's printf has no %lld: write a signed 64-bit integer by hand */
static const char *fmt_i64(int64_t v, char *buf, size_t n)
{
    char t[24];
    unsigned k = 0;
    uint64_t u = v < 0 ? (uint64_t)0 - (uint64_t)v : (uint64_t)v;
    do { t[k++] = (char)('0' + (int)(u % 10u)); u /= 10u; } while (u && k < sizeof(t));
    size_t o = 0;
    if (v < 0 && o + 1 < n) buf[o++] = '-';
    while (k && o + 1 < n) buf[o++] = t[--k];
    buf[o] = 0;
    return buf;
}

static const char *str_at(const seq_run_t *r, uint16_t off) { return off == SQ_NONE ? "" : (const char *)r->prog + off + 4; }
#define NS_TICK (1000000000ul / (unsigned long)SEQ_TICKS_PER_S)
static int32_t to_us(uint64_t t) { return (int32_t)(t * 1000000ull / SEQ_TICKS_PER_S); }

/* The body's last step's real end, ns from t0 (-1: none ran): a write's change plus its resource's busy
   time (a step train), or a handler's return. */
static int64_t body_last_end(const seq_run_t *r)
{
    int64_t end = -1, sh = 0;   /* sh: the waits' moves so far (ns): the times after a wait are on its edge */
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        const seq_sres_t *rs = &r->res[i];
        if (st->sec != SQ_SEC_BODY || st->kind != SQ_K_CALL || !rs->ran) continue;
        if (st->xf & SEQ_XF_WAIT) { if (rs->ran == 1 && !r->flow) sh += (int64_t)(rs->value * 1000.0); continue; }
        int64_t e = (int64_t)rs->end_us * 1000;
        const int64_t eff = (int64_t)(st->t * 1000000000ull / SEQ_TICKS_PER_S) + rs->late_ns + (int64_t)st->dur_us * 1000;
        if (eff > e) e = eff;
        e += (int64_t)rs->anchor_us * 1000;   /* flow programs: t0 then, from the first */
        if (e + sh > end) end = e + sh;
    }
    return end;
}

static long rnd(double v) { return (long)(v >= 0 ? v + 0.5 : v - 0.5); }
static const char *edge_name(uint8_t e) { return e == SEQ_EDGE_FALLING ? "falling" : e == SEQ_EDGE_EITHER ? "edge" : e == SEQ_EDGE_UART ? "uart" : e == SEQ_EDGE_CAN ? "can" : "rising"; }

/* A wait_for step: its edge (measured_us, from t0 like every time here), how long it waited, when the executor saw it. */
static void wait_json(bp_emit_t *e, const seq_pstep_t *st, const seq_sres_t *rs, double sh)
{
    const double pl = (double)st->t * 1e6 / (double)SEQ_TICKS_PER_S + sh;
    bp_emit(e, ",\"planned_us\":%ld", rnd(pl));
    if (st->pin > 0) bp_emit(e, ",\"la\":%d", st->pin);
    bp_emit(e, ",\"edge\":\"%s\",\"timeout_us\":%lu", edge_name(st->wedge), (unsigned long)st->dur_us);
    if (!rs->ran) { bp_emit_raw(e, ",\"ok\":false,\"ran\":false"); return; }
    bp_emit(e, ",\"issued_us\":%ld,\"end_us\":%ld,\"ok\":%s", rnd(rs->issued_us + sh), rnd(rs->end_us + sh), rs->ran == 1 ? "true" : "false");
    if (rs->ran != 1) return;
    char a[24], b[24];
    const double edge = pl + rs->value - (double)rs->late_ns / 1000.0;   /* the steps after it are late_ns later */
    seq_fmt_num(edge, a, sizeof(a));
    seq_fmt_num(edge - (rs->issued_us + sh), b, sizeof(b));
    bp_emit(e, ",\"measured_us\":%s,\"waited_us\":%s", a, b);
    if (rs->late_ns > 0) { char c[24]; seq_fmt_num((double)rs->late_ns / 1000.0, c, sizeof(c)); bp_emit(e, ",\"seen_late_us\":%s", c); }
    if (rs->hard & SEQ_HR_APPLIED) { char q[24]; bp_emit(e, ",\"fpga_ts\":%s", fmt_i64(rs->fpga_ts, q, sizeof(q))); }
    else bp_emit_raw(e, ",\"edge_from_poll\":true");
}
/* The fault's text: the executor's own (fault_id) written here, in the XIP image; as long as fault_msg holds. */
static const char *fault_text(const seq_run_t *r, char *m, size_t cap)
{
    static const char *const k[] = {
        [SEQ_FM_REFUSED] = "the command was refused",
        [SEQ_FM_NO_VALUE] = "the reply has no value",
        [SEQ_FM_CHECK_EVAL] = "a check could not be evaluated",
        [SEQ_FM_PIN_TABLE] = "the pin table refused the step after its write",
        [SEQ_FM_I2C_LATE] = "the I2C transfer did not end in time",
        [SEQ_FM_I2C_FAIL] = "the I2C transfer failed (no acknowledge or a bus error)",
        [SEQ_FM_MARK] = "mark_steps: the FPGA write timed out",
        [SEQ_FM_ABORTED] = "aborted",
        [SEQ_FM_TIMEOUT] = "the run exceeded its timeout",
        [SEQ_FM_START_LATCH] = "start_on: the FPGA's edge latch could not be set",
        [SEQ_FM_TRIGGER] = "trigger_out: the FPGA write timed out",
        [SEQ_FM_WAIT_LATCH] = "bp.wait_for: the FPGA's edge latch could not be set",
        [SEQ_FM_ENGINE] = "the step's engine was not ready at its time (the ADC busy, or the bus session gone)",
        [SEQ_FM_FPGA] = "the FPGA write timed out",
        [SEQ_FM_CAN] = "the CAN frame was refused at the step's time (CAN not started, bus off, TX FIFO full or an invalid frame)",
        [SEQ_FM_I2C_BUSY] = "the I2C bus was not free at the step's time",
        [SEQ_FM_BRANCH_EVAL] = "a condition could not be evaluated",
        [SEQ_FM_DEADLINE] = "the deadline ran out",
        [SEQ_FM_WAIT_POLL] = "bp.wait_for: the condition was not met within its timeout",
        [SEQ_FM_SET_EVAL] = "an assignment's value could not be evaluated (a name not assigned on this path, or a failed read)",
        [SEQ_FM_UART_ARM] = "bp.uart.wait_for: the UART could not be armed (a UART session took it)",
        [SEQ_FM_UART_READ] = "bp.uart.wait_for: reading the UART failed",
        [SEQ_FM_UART_TIMEOUT] = "bp.uart.wait_for: the bytes did not come within the timeout",
        [SEQ_FM_CAN_ARM] = "bp.can.wait_for: CAN is not started (bp.can.start before the wait)",
        [SEQ_FM_CAN_TIMEOUT] = "bp.can.wait_for: the frame did not come within the timeout",
        [SEQ_FM_ARG_EVAL] = "an argument could not be evaluated (a name not assigned on this path, or a failed read)",
    };
    const unsigned id = r->fault_id;
    const bool start = id == SEQ_FM_START_STATUS || id == SEQ_FM_START_EDGE;
    const seq_pstep_t *st = r->fault_step < r->nsteps ? &r->steps[r->fault_step] : NULL;
    if (id == SEQ_FM_NONE || id > SEQ_FM_CAN_TIMEOUT) return r->fault_msg;
    if (id < sizeof(k) / sizeof(k[0]) && k[id]) snprintf(m, cap, "%s", k[id]);
    else if (id == SEQ_FM_WAIT_STATUS || id == SEQ_FM_START_STATUS)
        snprintf(m, cap, "%s: the FPGA's edge latch did not answer", start ? "start_on" : "bp.wait_for");
    else if (!start && !st) m[0] = '\0';
    else if (id == SEQ_FM_CHECK) snprintf(m, cap, "check failed: %s", str_at(r, st->id));
    else if (id == SEQ_FM_FAIL) snprintf(m, cap, "%s", str_at(r, st->id));
    else if (id == SEQ_FM_WAIT_DRIVES) snprintf(m, cap, "bp.wait_for: the pod drives LA%d (a step before made it an output)", st->pin);
    else {
        const uint8_t ed = start ? r->start_edge : st->wedge;
        snprintf(m, cap, "%s: no %s edge on LA%d within %lu us", start ? "start_on" : "bp.wait_for",
                 ed == SEQ_EDGE_FALLING ? "falling" : ed == SEQ_EDGE_EITHER ? "rising or falling" : "rising",
                 start ? r->start_la : st->pin, (unsigned long)(start ? r->start_to_us : st->dur_us));
    }
    return m;
}

/* The room the result keeps after the steps array (the truncation counts, the faults, timing, the capture). */
#define TAIL_RESERVE 3072u
static bool fits(const bp_emit_t *e) { return bp_emit_ok(e) && bp_emit_len(e) + TAIL_RESERVE < e->cap; }

/* One occurrence of step i (rs: its outcome) in the steps array. false: no room (nothing written). */
static bool step_json(bp_emit_t *e, const seq_run_t *r, unsigned i, const seq_sres_t *rs, double sh, bool first)
{
    static const char *const sec[] = { "setup", "body", "finally" };
    const seq_pstep_t *st = &r->steps[i];
    const size_t mark = bp_emit_len(e);
    bp_emit(e, "%s{\"i\":%u,\"line\":%u,", first ? "" : ",", i, st->line);
    if (rs->anchor_us && st->sec == SQ_SEC_BODY) bp_emit(e, "\"anchor_us\":%ld,", (long)rs->anchor_us);   /* flow: the times below include it */
    if (st->nest) {
        bp_emit_raw(e, "\"iter\":[");
        for (unsigned k = 0; k < st->nest && k < SQ_NEST_MAX; k++) bp_emit(e, "%s%u", k ? "," : "", rs->iter[k]);
        bp_emit_raw(e, "],");
    }
    if (st->kind == SQ_K_DEADLINE) {   /* a polled wait_for or a deadline block: how long it took, whether it ran out */
        char w[24];
        seq_fmt_num(rs->value, w, sizeof(w));
        bp_emit(e, "\"cmd\":\"%s\",\"sec\":\"body\",\"ok\":%s,\"waited_us\":%s,\"expired\":%s", (st->flags & SQ_SF_WAIT) ? "wait_for" : "deadline",
                rs->ran == 1 ? "true" : "false", w, (rs->hard & 0x80u) ? "true" : "false");
        /* a polled wait that was met: its last read's time (from the body's first t0) */
        if ((st->flags & SQ_SF_WAIT) && rs->ran == 1 && !(rs->hard & 0x80u) && rs->fpga_ts >= 0) bp_emit(e, ",\"measured_us\":%ld", (long)rs->fpga_ts);
        bp_emit_raw(e, "}");
        if (!fits(e)) { bp_emit_rewind(e, mark); return false; }
        return true;
    }
    bp_emit_raw(e, "\"cmd\":");
    if (st->xf & SEQ_XF_WAIT) {
        bp_emit_raw(e, st->wedge == SEQ_EDGE_UART ? "\"uart.wait_for\",\"sec\":\"body\"" : st->wedge == SEQ_EDGE_CAN ? "\"can.wait_for\",\"sec\":\"body\""
                                                  : "\"wait_for\",\"sec\":\"body\"");
        wait_json(e, st, rs, sh);
        bp_emit_raw(e, "}");
        if (!fits(e)) { bp_emit_rewind(e, mark); return false; }
        return true;
    }
    {   /* the request begins {"cmd":"<verb>" */
        const char *v = r->pool + st->req_off + 8;
        char vb[24];
        size_t vn = 0;
        while (v[vn] && v[vn] != '"' && vn + 1 < sizeof(vb)) { vb[vn] = v[vn]; vn++; }
        vb[vn] = '\0';
        bp_emit_jstr(e, vb);
    }
    bp_emit(e, ",\"sec\":\"%s\"", sec[st->sec < 3 ? st->sec : 2]);
    const double ssh = st->sec == SQ_SEC_BODY ? sh : 0.0;
    if (st->sec != SQ_SEC_SETUP) bp_emit(e, ",\"planned_us\":%ld", rnd((double)to_us(st->t) + ssh));
    if (rs->ran) {
        if (st->sec != SQ_SEC_SETUP) bp_emit(e, ",\"issued_us\":%ld,\"end_us\":%ld,\"late_us\":%ld", rnd(rs->issued_us + ssh), rnd(rs->end_us + ssh), (long)rs->late_us);
        bp_emit(e, ",\"ok\":%s", rs->ran == 1 ? "true" : "false");
        if (st->ret == SEQ_RET_REPLY && rs->ran == 1 && rs->fpga_ts > 0 && r->rdata) bp_emit(e, ",\"data\":%s", r->rdata + rs->fpga_ts - 1);
        else if (st->flags & SQ_SF_RESULT && rs->ran == 1) { char nb[40]; seq_fmt_num(rs->value, nb, sizeof(nb)); bp_emit(e, ",\"data\":{\"value\":%s}", nb); }
    } else bp_emit_raw(e, ",\"ok\":false,\"ran\":false");
    const bool bnd = st->level != SEQ_LV_BEST_EFFORT;
    if (st->sec != SQ_SEC_SETUP) {
        bp_emit(e, ",\"level\":\"%s\"", st->level == SEQ_LV_HARD ? "hard" : bnd ? "bounded" : "best_effort");
        if (st->res) bp_emit(e, ",\"resource\":\"%s\"", seq_res_name(st->res));
        if (bnd && rs->ran) {
            char nb[24];
            /* the write started late_ns after its target (planned time - its latency): the change landed then */
            seq_fmt_num((double)st->t * 1e6 / (double)SEQ_TICKS_PER_S + (double)rs->late_ns / 1000.0 + ssh, nb, sizeof(nb));
            bp_emit(e, ",\"effect_us\":%s,\"masked_ns\":%lu,\"late_ns\":%ld", nb, (unsigned long)rs->masked_ns, (long)rs->late_ns);
            if (rs->hard & SEQ_HR_APPLIED) { char q[24]; bp_emit(e, ",\"fpga_ts\":%s", fmt_i64(rs->fpga_ts, q, sizeof(q))); }
            if (rs->hard & SEQ_HR_FALLBACK) bp_emit_raw(e, ",\"ran_bounded\":true");
            if (rs->hard & SEQ_HR_BROKEN) bp_emit_raw(e, ",\"guarantee_broken\":true");
        }
        if (st->xf & SEQ_XF_TRIGGER) bp_emit_raw(e, ",\"trigger\":true");
        if (st->xf & SEQ_XF_CHAIN) bp_emit_raw(e, ",\"chained\":true");
        if (st->xf & SEQ_XF_REACT) bp_emit_raw(e, ",\"after_edge\":true");
        if (st->flags & SEQ_PF_DECIDE) bp_emit_raw(e, ",\"after_decision\":true");
        if (st->conflict >= 0) bp_emit(e, ",\"conflict_with\":%d", st->conflict);
    }
    bp_emit_raw(e, bnd ? "}" : ",\"unsplit\":true}");
    if (!fits(e)) { bp_emit_rewind(e, mark); return false; }
    return true;
}

size_t seq_result_json(const seq_run_t *r, char *out, size_t cap)
{
    bp_emit_t e;
    bp_emit_init(&e, out, cap);
    bp_emit(&e, "{\"ok\":%s,\"run_id\":%lu,\"status\":\"%s\",\"t0_clock\":\"tim5\"", r->failed ? "false" : "true", (unsigned long)r->run_id,
            seq_run_status(r));
    if (r->start_la > 0) {   /* t0 is start_on's edge: on the FPGA counter (exact), or the tick the executor saw it */
        bp_emit(&e, ",\"t0_source\":\"start_on\",\"start_on\":{\"la\":%d,\"edge\":\"%s\",\"timeout_us\":%lu,\"seen\":%s", r->start_la,
                edge_name(r->start_edge), (unsigned long)r->start_to_us, r->start_ok ? "true" : "false");
        if (r->start_ok) bp_emit(&e, ",\"waited_us\":%ld", (long)r->start_wait_us);
        if (r->start_late_us > 0) bp_emit(&e, ",\"seen_late_us\":%ld", (long)r->start_late_us);
        bp_emit_raw(&e, "}");
        if (r->start_ok == 1u) { char q[24]; bp_emit(&e, ",\"t0_edge_fpga_ts\":%s", fmt_i64(r->start_ts, q, sizeof(q))); }
    } else bp_emit_raw(&e, ",\"t0_source\":\"timer\"");
    int ret = -1;
    for (unsigned i = 0; i < r->nsteps; i++) if (r->steps[i].kind == SQ_K_RETURN && r->res[i].ran) ret = (int)i;
    bp_emit_raw(&e, ",\"value\":");
    if (ret >= 0 && r->steps[ret].expr != SQ_NONE) {
        const seq_env_t env = { r->prog, r->params, r->locals, r->nlocals, r->res_fn, (void *)r, NULL, r->vval, r->vset };
        seq_val_t v;
        char et[48];
        if (seq_eval(&env, r->steps[ret].expr, &v, et, sizeof(et)) == SEQ_EV_OK && v.t == SQ_TY_NUM) { char nb[40]; seq_fmt_num(v.num, nb, sizeof(nb)); bp_emit_raw(&e, nb); }
        else bp_emit_raw(&e, "null");
    } else bp_emit_raw(&e, "null");

    bp_emit_raw(&e, ",\"steps\":[");
    bool first = true;
    double sh = 0;   /* us: every time after a wait is on its edge; shown from t0 */
    unsigned cut = 0;   /* steps the result had no room for */
    if (r->flow) {   /* control flow: every occurrence kept, then each step's last; a step that never ran is left out */
        for (unsigned k = 0; k < r->nocc; k++) {
            if (cut || !step_json(&e, r, r->occ[k].step, &r->occ[k].r, (double)r->occ[k].r.anchor_us, first)) { cut++; continue; }
            first = false;
        }
        for (unsigned i = 0; i < r->nsteps; i++) {
            const seq_pstep_t *st = &r->steps[i];
            if ((st->kind != SQ_K_CALL && st->kind != SQ_K_DEADLINE) || !r->res[i].ran) continue;
            if (cut || !step_json(&e, r, i, &r->res[i], (double)r->res[i].anchor_us, first)) { cut++; continue; }
            first = false;
        }
    } else for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        const seq_sres_t *rs = &r->res[i];
        if (st->kind != SQ_K_CALL) continue;
        if (cut || !step_json(&e, r, i, rs, sh, first)) { cut++; continue; }
        if ((st->xf & SEQ_XF_WAIT) && rs->ran == 1) sh += rs->value;
        first = false;
    }
    bp_emit_raw(&e, "]");
    if (cut) bp_emit(&e, ",\"steps_cut\":%u", cut);   /* no room in the result: the steps after the last one listed */
    if (r->flow && r->occ_dropped) {   /* past SEQ_OCC_MAX: the counts of every step that ran more than once */
        bp_emit(&e, ",\"steps_truncated\":{\"dropped\":%lu,\"per_step\":[", (unsigned long)r->occ_dropped);
        bool f2 = true;
        for (unsigned i = 0; i < r->nsteps; i++) {
            const seq_ostat_t *o = &r->ostat[i];
            if (o->n < 2u) continue;
            const size_t mark = bp_emit_len(&e);
            char q[24];
            bp_emit(&e, "%s{\"i\":%u,\"count\":%lu,\"faults\":%lu,\"late_min_ns\":%ld,\"late_max_ns\":%ld,\"late_mean_ns\":%s}", f2 ? "" : ",", i,
                    (unsigned long)o->n, (unsigned long)o->faults, (long)o->late_min_ns, (long)o->late_max_ns, fmt_i64(o->late_sum_ns / (int64_t)o->n, q, sizeof(q)));
            if (!bp_emit_ok(&e)) { bp_emit_rewind(&e, mark); break; }
            f2 = false;
        }
        bp_emit_raw(&e, "]}");
    }
    bp_emit_raw(&e, ",\"faults\":[");
    if (r->failed) {
        const seq_pstep_t *fs = &r->steps[r->fault_step < r->nsteps ? r->fault_step : 0];
        const char *cat = r->aborted ? "abort" : r->timed_out ? "timeout" : r->fcat == SEQ_FC_WAIT ? "wait_timeout" : r->fcat == SEQ_FC_START ? "start_timeout" :
                          r->fcat == SEQ_FC_DEADLINE ? (r->fault_id == SEQ_FM_WAIT_POLL ? "wait_timeout" : "deadline") :
                          r->fault_code[0] ? "step_error" : (r->nsteps && fs->kind == SQ_K_CHECK) ? "check" : "fail";
        bp_emit(&e, "{\"cat\":\"%s\",\"step\":%u,\"line\":%u,\"code\":", cat, r->fault_step, r->nsteps ? fs->line : 0);
        bp_emit_jstr(&e, r->fault_code);
        bp_emit_raw(&e, ",\"message\":");
        char fm[sizeof(r->fault_msg)];
        bp_emit_jstr(&e, fault_text(r, fm, sizeof(fm)));
        bp_emit_raw(&e, "}");
    }
    /* timing: a bounded step later than its class bound (a warning: ok and status stay) */
    unsigned nb = 0, nh = 0;
    int32_t max_late = 0;
    uint32_t max_masked = 0;
    int max_step = -1;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        const seq_sres_t *rs = &r->res[i];
        if (st->level == SEQ_LV_BEST_EFFORT || st->sec != SQ_SEC_BODY || !rs->ran) continue;
        nb++;
        if (st->level == SEQ_LV_HARD) nh++;
        if (max_step < 0 || rs->late_ns > max_late) { max_late = rs->late_ns; max_step = (int)i; }
        if (rs->masked_ns > max_masked) max_masked = rs->masked_ns;
        const bool broken = (rs->hard & SEQ_HR_BROKEN) != 0;
        if (!broken && (st->level == SEQ_LV_HARD || rs->late_ns <= (int32_t)st->late_max_100ns * 100)) continue;
        const size_t mark = bp_emit_len(&e);
        char a[24], b[24], m[128];
        seq_fmt_num((double)rs->late_ns / 1000.0, a, sizeof(a));
        seq_fmt_num((double)st->late_max_100ns / 10.0, b, sizeof(b));
        if (!broken) snprintf(m, sizeof(m), "step %u ran %s us late; its bound is %s us", i, a, b);
        else if (rs->hard & SEQ_HR_FALLBACK) snprintf(m, sizeof(m), "hard step %u was not applied by the strobe; it ran bounded, %s us late", i, a);
        else snprintf(m, sizeof(m), "hard step %u landed %ld ns off its plan (the FPGA timestamp); the guarantee is %u ns", i, (long)rs->late_ns, SEQ_HARD_TOL_NS);
        bp_emit(&e, "%s{\"cat\":\"timing\",\"step\":%u,\"line\":%u,\"code\":\"\",\"message\":", e.buf[bp_emit_len(&e) - 1] != '[' ? "," : "", i, st->line);
        bp_emit_jstr(&e, m);
        if (broken) bp_emit_raw(&e, ",\"guarantee_broken\":true");
        bp_emit_raw(&e, "}");
        if (!bp_emit_ok(&e)) { bp_emit_rewind(&e, mark); break; }
    }
    /* the capture stopped early or holds less than its window (a warning: ok and status stay) */
    const int64_t body_end = r->cap.state ? body_last_end(r) : -1;
    if (r->cap.state) {
        char cj[640];
        bp_emit_t ce;
        bp_emit_init(&ce, cj, sizeof(cj));
        seq_cap_json(&r->cap, &ce, true, body_end);
        const char *er = strstr(cj, "\"error\":{");
        const char *m = er ? strstr(er, "\"message\":") : NULL;
        if (bp_emit_ok(&ce) && m) {   /* m ends with the error object's and the capture's closing braces */
            const size_t mark = bp_emit_len(&e);
            bp_emit(&e, "%s{\"cat\":\"capture\",\"step\":-1,\"line\":0,\"code\":\"\",\"message\":", e.buf[bp_emit_len(&e) - 1] != '[' ? "," : "");
            bp_emit_raw(&e, m + 10);
            if (!bp_emit_ok(&e)) bp_emit_rewind(&e, mark);
            else bp_emit_rewind(&e, bp_emit_len(&e) - 1);
        }
    }
    bp_emit_raw(&e, "],\"checks\":[");
    first = true;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->kind != SQ_K_CHECK || !r->res[i].ran) continue;
        const size_t mark = bp_emit_len(&e);
        bp_emit(&e, "%s{\"line\":%u,\"ok\":%s,\"message\":", first ? "" : ",", st->line, r->res[i].ran == 1 ? "true" : "false");
        bp_emit_jstr(&e, str_at(r, st->id));
        bp_emit_raw(&e, "}");
        if (!bp_emit_ok(&e)) { bp_emit_rewind(&e, mark); break; }
        first = false;
    }
    bp_emit_raw(&e, "]");
    {
        char a[24];
        seq_fmt_num((double)max_late / 1000.0, a, sizeof(a));
        bp_emit(&e, ",\"timing\":{\"bounded_steps\":%u,\"hard_steps\":%u,\"max_late_us\":%s,\"max_late_step\":%d,\"max_masked_ns\":%lu,\"max_post_ns\":%lu", nb - nh, nh,
                a, max_step, (unsigned long)max_masked, (unsigned long)r->post_max_ns);
        if (r->dec_late_n) {   /* flow: decisions that came late (t0 moved by them; see anchor_us) */
            char d[24];
            seq_fmt_num((double)r->dec_late_max_ns / 1000.0, d, sizeof(d));
            bp_emit(&e, ",\"late_decisions\":%lu,\"late_decision_max_us\":%s", (unsigned long)r->dec_late_n, d);
        }
        if (r->hard_ok && r->hk > 0) {   /* the FPGA counter: t0 on it, and its rate against the sequence clock (synced) */
            char p[24];
            seq_fmt_num((r->hk * (double)SEQ_TICKS_PER_S / (double)SEQ_HARD_CLK_HZ - 1.0) * 1e6, p, sizeof(p));
            char q[24];
            bp_emit(&e, ",\"fpga\":{\"clk_hz\":%lu,\"t0_ts\":%s,\"ppm\":%s", (unsigned long)SEQ_HARD_CLK_HZ, fmt_i64((int64_t)(r->ht0 + 0.5), q, sizeof(q)), p);
            /* the executor's own times (the margins of the hard plan): the longest arm and status read, the least
               slack before an edge and the least gap between a status read and the next arm, in ns */
            bp_emit(&e, ",\"arm_ns\":%lu,\"status_ns\":%lu", (unsigned long)r->h_arm_max * NS_TICK, (unsigned long)r->h_stat_max * NS_TICK);
            if (r->h_slack_min != UINT32_MAX) bp_emit(&e, ",\"slack_ns\":%lu", (unsigned long)r->h_slack_min * NS_TICK);
            if (r->h_prep_max) bp_emit(&e, ",\"prep_ns\":%lu", (unsigned long)r->h_prep_max * NS_TICK);
            if (r->h_check_max) bp_emit(&e, ",\"check_ns\":%lu", (unsigned long)r->h_check_max * NS_TICK);
            if (r->h_gap_min != UINT32_MAX) bp_emit(&e, ",\"gap_ns\":%lu", (unsigned long)r->h_gap_min * NS_TICK);
            bp_emit_raw(&e, "}");
        } else if (r->nhard || r->nwait || r->start_la > 0) bp_emit_raw(&e, ",\"fpga\":null");   /* no sync (it failed, or the body did not run) */
        bp_emit_raw(&e, "}");
    }
    if (r->trig_la > 0) {
        bp_emit(&e, ",\"trigger_out\":{\"la\":%d", r->trig_la);
        const seq_sres_t *ts = r->trig_step >= 0 ? &r->res[r->trig_step] : &r->trig_res;
        if (r->trig_step >= 0) bp_emit(&e, ",\"with_step\":%d", r->trig_step);
        if (ts->ran) {
            /* alone: aimed at t0; merged: its frames go first in that step's write (same latency from the write's start) */
            double eff = (double)ts->late_ns / 1000.0;
            if (r->trig_step >= 0) {
                const seq_pstep_t *ms = &r->steps[r->trig_step];
                eff += ((double)ms->t * 1e6 / (double)SEQ_TICKS_PER_S) - (double)ms->comp_ns / 1000.0 + (double)r->trig_comp_ns / 1000.0;
            }
            char a2[24];
            seq_fmt_num(eff, a2, sizeof(a2));
            bp_emit(&e, ",\"issued_us\":%ld,\"effect_us\":%s,\"late_ns\":%ld,\"ok\":%s", (long)ts->issued_us, a2, (long)ts->late_ns,
                    ts->ran == 1 ? "true" : "false");
        }
        bp_emit_raw(&e, "}");
    }
    if (r->mark_la > 0) bp_emit(&e, ",\"mark_steps\":{\"la\":%d}", r->mark_la);
    if (r->cap.state) {
        bp_emit_raw(&e, ",\"capture\":");
        seq_cap_json(&r->cap, &e, true, body_end);
    }
    bp_emit_raw(&e, "}");
    return bp_emit_ok(&e) ? e.len : 0;
}
