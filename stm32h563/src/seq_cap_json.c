/* ============================================================================
 * seq_cap_json.c: the run's capture as JSON (seq_cap.h), for the plan and the result. Platform-free; on the
 * pod it is in the compiler's image with the result (seq_result.c, built with SEQ_EVAL_CC), and the WASM
 * planner and the host tests link it.
 * ========================================================================== */
#include "seq_cap.h"
#include "seq_prog.h"     /* seq_fmt_num */

#include <stdio.h>

/* ---- JSON ---- */

static void num(bp_emit_t *e, const char *key, double v)
{
    char nb[32];
    seq_fmt_num(v, nb, sizeof(nb));
    bp_emit(e, ",\"%s\":%s", key, nb);
}

static double us_of(int64_t ns) { return (double)ns / 1000.0; }

/* A capture step's own fields (5c-3): its step, the window it asked for (the result trims to it: window_us), the
   trigger. Times from t0, as the others. */
static void step_json(const seq_cap_t *c, bp_emit_t *e, bool result, int32_t late)
{
    const int64_t t = c->org_ns, pre = (int64_t)c->tpre_us * 1000, post = (int64_t)c->post_us * 1000;
    int64_t a = t - pre, b = t + post;
    bp_emit(e, ",\"step\":%u", c->cstep);
    if (c->trig) {
        const bool hit = result && c->triggered;
        a = hit && c->e_ns - pre > t ? c->e_ns - pre : t;
        b = hit ? c->e_ns + post : t + (int64_t)c->timeout_us * 1000 + (result ? 0 : post);
        bp_emit(e, ",\"trigger\":{\"kind\":\"%s\",\"la\":%u", (c->trig >> 4) == 1u ? "rising" : (c->trig >> 4) == 2u ? "falling" : "edge", (c->trig & 15u) + 1u);
        num(e, "timeout_us", (double)c->timeout_us);
        if (!result) bp_emit_raw(e, "}");
        else if (!hit) bp_emit_raw(e, ",\"triggered\":false,\"t_us\":null,\"sample\":null}");
        else {
            const uint32_t div = c->la_div ? c->la_div : c->adc_div;
            const double k = ((double)(c->e_ns - t) - seq_cap_sample_ns(c, late, div, 0)) / (SEQ_CAP_CLK_NS * (double)div);
            bp_emit(e, ",\"triggered\":true,\"exact\":%s", c->t_exact ? "true" : "false");
            num(e, "t_us", us_of(c->e_ns));
            bp_emit(e, ",\"sample\":%ld}", (long)(k < 0 ? 0 : k + 0.5));
        }
    }
    char na[32], nb[32];
    seq_fmt_num(us_of(a), na, sizeof(na));
    seq_fmt_num(us_of(b), nb, sizeof(nb));
    bp_emit(e, ",\"window_us\":[%s,%s]", na, nb);
}

void seq_cap_json(const seq_cap_t *c, bp_emit_t *e, bool result, int64_t body_last_end_ns)
{
    static const char *const srcs[] = { NULL, "ext", "cal1", "cal2", "current_in" };
    static const char *const why[] = { NULL, "memory", "late", "overflow", "not_written", "timeout", "aborted", "arm", "start", "skipped" };
    /* the start: planned, or where the write really put it (late_ns moves every sample with it) */
    const int32_t late = result ? c->late_ns : 0;
    const double off = c->step_on ? (double)c->org_ns : 0.0;   /* a capture step's times count from its step */
    const bool ran = !result || c->state == SEQ_CAPS_DONE;
    const uint32_t la_n = !ran ? 0u : result ? c->la_got : c->la_n, adc_n = !ran ? 0u : result ? c->adc_got : c->adc_n;
    int err = c->err;
    double stop = (double)(c->start_ns + late);
    if (c->la_div && la_n) { const double s = seq_cap_sample_ns(c, late, c->la_div, la_n - 1u); if (s > stop) stop = s; }
    if (c->adc_div && adc_n) { const double s = seq_cap_sample_ns(c, late, c->adc_div, adc_n - 1u); if (s > stop) stop = s; }
    if (result && err == SEQ_CAPE_NONE && ran && body_last_end_ns >= 0 && !c->step_on) {
        /* late: the capture ended before the body's last step did. A stop a few us short of post_us (the plan's
           end against the real one) is neither an error nor truncation. */
        const double need = (double)body_last_end_ns;
        if ((c->la_div && (!la_n || seq_cap_sample_ns(c, late, c->la_div, la_n - 1u) < need)) ||
            (c->adc_div && (!adc_n || seq_cap_sample_ns(c, late, c->adc_div, adc_n - 1u) < need))) err = SEQ_CAPE_LATE;
    }
    bp_emit_raw(e, "{\"la\":[");
    for (unsigned la = 1, first = 1; la <= 14u; la++)
        if (c->la_mask & (1u << (la - 1u))) { bp_emit(e, "%s%u", first ? "" : ",", la); first = 0; }
    bp_emit_raw(e, "]");
    if (c->power) bp_emit(e, ",\"power\":\"%s\"", c->power == 2 ? "external" : "5v");
    if (c->la_div) { num(e, "la_rate_hz", (double)SEQ_CAP_CLK_HZ / c->la_div); bp_emit(e, ",\"la_samples\":%lu", (unsigned long)la_n); num(e, "la_t0_sample", seq_cap_t0_sample(c, late, c->la_div) - off / (SEQ_CAP_CLK_NS * c->la_div)); }
    else bp_emit_raw(e, ",\"la_rate_hz\":null,\"la_samples\":0,\"la_t0_sample\":null");
    if (c->adc_div) { num(e, "adc_rate_hz", (double)SEQ_CAP_CLK_HZ / c->adc_div); bp_emit(e, ",\"adc_samples\":%lu", (unsigned long)adc_n); num(e, "adc_t0_sample", seq_cap_t0_sample(c, late, c->adc_div) - off / (SEQ_CAP_CLK_NS * c->adc_div)); }
    else bp_emit_raw(e, ",\"adc_rate_hz\":null,\"adc_samples\":0,\"adc_t0_sample\":null");
    if (c->adc_on) {
        bp_emit(e, ",\"adc_source\":%s%s%s", srcs[c->adc_src] ? "\"" : "", srcs[c->adc_src] ? srcs[c->adc_src] : "null", srcs[c->adc_src] ? "\"" : "");
        if (result) bp_emit(e, ",\"adc_range\":\"%s\"", c->adc_range ? "low" : "normal");
    }
    num(e, "pre_us", us_of((int64_t)c->pre_ns));
    bp_emit(e, ",\"post_us\":%lu", (unsigned long)c->post_us);
    stop += off;
    num(e, "start_us", us_of(c->start_ns + late + (int64_t)off));
    num(e, "stop_us", (double)(int64_t)(stop + (stop < 0 ? -0.5 : 0.5)) / 1000.0);
    if (c->step_on) step_json(c, e, result, late);
    if (!result) bp_emit(e, ",\"la_window_samples\":%lu,\"adc_window_samples\":%lu", (unsigned long)c->la_want, (unsigned long)c->adc_want);
    else bp_emit(e, ",\"t0_uncertainty_ns\":%u", SEQ_CAP_T0_UNC_NS);
    bp_emit(e, ",\"truncated\":%s,\"error\":", err ? "true" : "false");
    if (!err) { bp_emit_raw(e, "null}"); return; }
    char m[160], t1[24], t2[24], t3[24];
    switch (err) {
    case SEQ_CAPE_MEMORY:
        seq_fmt_us((double)(long)(stop / 1000.0), t1, sizeof(t1));
        seq_fmt_us((double)((c->body_end_ns + 999) / 1000 + (int64_t)c->post_us), t2, sizeof(t2));
        snprintf(m, sizeof(m), "the sample memory at this rate ends the capture %s after t0, before the window's end at %s", t1, t2);
        break;
    case SEQ_CAPE_LATE:
        seq_fmt_us((double)(body_last_end_ns / 1000), t1, sizeof(t1));
        seq_fmt_us((double)(long)(stop / 1000.0), t2, sizeof(t2));
        seq_fmt_us((double)c->post_us, t3, sizeof(t3));
        snprintf(m, sizeof(m), "the body ran past the capture: its last step ended %s after t0, the capture at %s (post was %s)", t1, t2, t3);
        break;
    case SEQ_CAPE_OVERFLOW: snprintf(m, sizeof(m), "the PSRAM could not keep up and the capture overflowed: nothing was kept; lower a rate"); break;
    case SEQ_CAPE_NOT_WRITTEN: snprintf(m, sizeof(m), "the iCE40 did not write the ADC region (run cap-selftest): nothing was kept"); break;
    case SEQ_CAPE_TIMEOUT: snprintf(m, sizeof(m), "the capture did not finish in time: nothing was kept"); break;
    case SEQ_CAPE_ABORTED: snprintf(m, sizeof(m), "the run was aborted or timed out: the capture holds the samples up to then"); break;
    case SEQ_CAPE_ARM: snprintf(m, sizeof(m), "the capture could not be armed at the run's start (the PSRAM bus was busy)"); break;
    case SEQ_CAPE_START: snprintf(m, sizeof(m), "the capture's start write timed out: nothing was captured"); break;
    default: snprintf(m, sizeof(m), "the body did not run (setup failed or the run was aborted): nothing was captured"); break;
    }
    bp_emit(e, "{\"reason\":\"%s\",\"message\":", why[err < 10 ? err : 9]);
    bp_emit_jstr(e, m);
    bp_emit_raw(e, "}}");
}
