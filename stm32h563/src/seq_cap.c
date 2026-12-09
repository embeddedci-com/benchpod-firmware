/* ============================================================================
 * seq_cap.c: the run's own capture (seq_cap.h): the option, the plan and its JSON. Platform-free; on the
 * pod it is in the seqp image (prepare and the result), and the WASM planner and the host tests link it.
 * ========================================================================== */
#include "seq_cap.h"
#include "seq_prog.h"     /* seq_fmt_num */
#include "la_rate.h"
#include "psram_alloc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- the option ---- */

static const char *ws(const char *p) { while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++; return p; }

/* Past one JSON value (string, number, literal, object or array); NULL when malformed. */
static const char *skip_val(const char *p)
{
    p = ws(p);
    if (*p == '"') {
        for (p++; *p && *p != '"'; p++) if (*p == '\\' && p[1]) p++;
        return *p ? p + 1 : NULL;
    }
    if (*p == '{' || *p == '[') {
        int depth = 0;
        for (; *p; p++) {
            if (*p == '"') { p = skip_val(p); if (!p) return NULL; p--; continue; }
            if (*p == '{' || *p == '[') depth++;
            else if ((*p == '}' || *p == ']') && --depth == 0) return p + 1;
        }
        return NULL;
    }
    const char *s = p;
    while (*p && *p != ',' && *p != '}' && *p != ']' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') p++;
    return p > s ? p : NULL;
}

/* Every key of the object is one of `keys` (a typo would otherwise fall back to a default). The first other
   one into bad. */
static bool keys_ok(const char *json, const char *const *keys, char *bad, size_t cap)
{
    const char *p = ws(json);
    if (*p != '{') return false;
    p = ws(p + 1);
    while (*p == '"') {
        const char *k = ++p;
        while (*p && *p != '"') p++;
        if (!*p) return false;
        const size_t kn = (size_t)(p - k);
        bool known = false;
        for (const char *const *q = keys; *q; q++) if (strlen(*q) == kn && !memcmp(*q, k, kn)) known = true;
        if (!known) {   /* no %.*s: the WASM build's printf has none */
            const size_t n = kn < cap - 1u ? kn : cap - 1u;
            memcpy(bad, k, n);
            bad[n] = '\0';
            return false;
        }
        p = ws(p + 1);
        if (*p != ':' || !(p = skip_val(p + 1))) return false;
        p = ws(p);
        if (*p == ',') p = ws(p + 1);
    }
    return *p == '}';
}

/* A whole number 0..max from a JSON scalar; absent: dflt. -1 malformed. */
static int num_opt(const char *json, const char *key, uint32_t max, uint32_t dflt, uint32_t *out)
{
    char v[32];
    *out = dflt;
    if (!bp_json_get(json, key, v, sizeof(v)) || !strcmp(v, "null")) return 0;
    char *end;
    const double d = strtod(v, &end);
    if (end == v || *end || !(d >= 0.0) || d > (double)max) return -1;
    *out = (uint32_t)(d + 0.5);
    return 0;
}

static int perr(char *msg, size_t mcap, const char *m)
{
    snprintf(msg, mcap, "capture: %s", m);
    return -1;
}

int seq_cap_parse(const char *json, seq_cap_t *c, char names[][SEQ_CAP_NAME_MAX], unsigned *nnames, char *msg, size_t mcap)
{
    static const char *const keys[] = { "la", "rate_hz", "pre_us", "post_us", "adc", 0 };
    static const char *const akeys[] = { "source", "rate_hz", 0 };
    static const char *const srcs[] = { "", "ext", "cal1", "cal2", "current_in", 0 };
    char bad[28] = "", m[96];
    memset(c, 0, sizeof(*c));
    *nnames = 0;
    if (!keys_ok(json, keys, bad, sizeof(bad))) {
        snprintf(m, sizeof(m), bad[0] ? "unknown member `%s` (use la, rate_hz, pre_us, post_us, adc)" : "must be a JSON object", bad);
        return perr(msg, mcap, m);
    }
    /* la: [1, "LA2", "SDA"] */
    const char *p = strstr(json, "\"la\"");
    if (p) {
        p = ws(p + 4);
        if (*p == ':') p = ws(p + 1);
        if (*p == '[') {
            for (p = ws(p + 1); *p && *p != ']';) {
                char t[40];
                size_t n = 0;
                if (*p == '"') { for (p++; *p && *p != '"' && n + 1 < sizeof(t); ) t[n++] = *p++; if (*p != '"') return perr(msg, mcap, "la: a bad channel name"); p++; }
                else while (*p && *p != ',' && *p != ']' && *p != ' ' && n + 1 < sizeof(t)) t[n++] = *p++;
                t[n] = '\0';
                const char *d = t + ((t[0] == 'L' || t[0] == 'l') && (t[1] == 'A' || t[1] == 'a') ? 2 : 0);
                char *end;
                const long la = strtol(d, &end, 10);
                if (n && end != d && !*end && la >= 1 && la <= 14) c->la_mask |= (uint16_t)(1u << (la - 1));
                else if (n && end == d && *nnames < 14u && n < SEQ_CAP_NAME_MAX) memcpy(names[(*nnames)++], t, n + 1u);
                else {
                    snprintf(m, sizeof(m), "la: `%.24s` is not an LA channel 1..14 or a wiring name", t);
                    return perr(msg, mcap, m);
                }
                p = ws(p);
                if (*p == ',') p = ws(p + 1);
            }
            if (*p != ']') return perr(msg, mcap, "la must be a list of channels, like [1, 2, \"LA6\"]");
        } else if (strncmp(p, "null", 4)) return perr(msg, mcap, "la must be a list of channels, like [1, 2, \"LA6\"]");
    }
    if (num_opt(json, "rate_hz", 1000000000u, 0, &c->la_req_hz) || (c->la_req_hz && c->la_req_hz < 367u))
        return perr(msg, mcap, "rate_hz must be the LA sample rate in Hz, 367 to 12000000");
    if (num_opt(json, "pre_us", SEQ_CAP_MAX_PRE_US, 100u, &c->pre_req_us)) return perr(msg, mcap, "pre_us must be 0 to 1000000");
    if (num_opt(json, "post_us", SEQ_CAP_MAX_POST_US, 1000u, &c->post_us)) return perr(msg, mcap, "post_us must be 0 to 10000000");
    /* adc: {"source": "ext", "rate_hz": 400000}, "ext" or true */
    char obj[96], v[24];
    if (bp_json_object(json, "adc", obj, sizeof(obj))) {
        if (!keys_ok(obj, akeys, bad, sizeof(bad))) { snprintf(m, sizeof(m), "adc: unknown member `%s` (use source, rate_hz)", bad); return perr(msg, mcap, m); }
        c->adc_on = 1;
        if (bp_json_get(obj, "source", v, sizeof(v)) && strcmp(v, "null")) {
            for (unsigned i = 1; srcs[i]; i++) if (!strcmp(v, srcs[i])) c->adc_src = (uint8_t)i;
            if (!c->adc_src) return perr(msg, mcap, "adc source must be ext, cal1, cal2 or current_in");
        }
        if (num_opt(obj, "rate_hz", 1000000000u, 0, &c->adc_req_hz) || (c->adc_req_hz && c->adc_req_hz < 367u))
            return perr(msg, mcap, "adc rate_hz must be 367 to 400000");
    } else if (bp_json_get(json, "adc", v, sizeof(v)) && strcmp(v, "null") && strcmp(v, "false")) {
        c->adc_on = 1;
        if (strcmp(v, "true")) {
            for (unsigned i = 1; srcs[i]; i++) if (!strcmp(v, srcs[i])) c->adc_src = (uint8_t)i;
            if (!c->adc_src) return perr(msg, mcap, "adc must be an object, true, or a source: ext, cal1, cal2 or current_in");
        }
    }
    if (!c->la_mask && !*nnames && !c->adc_on) return perr(msg, mcap, "name the LA channels (la) or the ADC (adc) to capture");
    c->auto_rate = (c->la_mask || *nnames) && !c->la_req_hz;
    c->state = SEQ_CAPS_PLANNED;
    return 0;
}

/* ---- time ---- */

#define CLK_NS (1e9 / (double)SEQ_CAP_CLK_HZ)   /* 41.67 ns */

static uint32_t first_div(const seq_cap_t *c) { return c->la_div ? c->la_div : c->adc_div; }

/* Sample 0 of the first stream (the LA, else the ADC) is pre_ns before t0, moved by late_ns with the start
   write; the other's sample 0 is (its period - the first's) clocks after that (both start on the same edge). */
double seq_cap_sample_ns(const seq_cap_t *c, int32_t late_ns, uint32_t div, uint32_t i)
{
    return -(double)c->pre_ns + (double)late_ns + ((double)div - (double)first_div(c) + (double)i * (double)div) * CLK_NS;
}

double seq_cap_t0_sample(const seq_cap_t *c, int32_t late_ns, uint32_t div)
{
    return div ? -seq_cap_sample_ns(c, late_ns, div, 0) / (CLK_NS * (double)div) : 0.0;
}

/* The start edge: sample 0 of a stream with period div is the pin (div - 3) clocks after it. */
static int64_t start_for(const seq_cap_t *c)
{
    const double s = -(double)c->pre_ns - ((double)first_div(c) - SEQ_CAP_FIRST_CLK) * CLK_NS;
    return (int64_t)(s - 0.5);
}

/* Samples from sample 0 of a stream (period div) through end_ns. */
static uint32_t want_n(const seq_cap_t *c, uint32_t div, int64_t end_ns)
{
    const double s0 = seq_cap_sample_ns(c, 0, div, 0);
    if ((double)end_ns <= s0) return 1;
    const double n = ((double)end_ns - s0) / (CLK_NS * (double)div);
    return n >= 4e9 ? 0xFFFFFFFFu : (uint32_t)n + 2u;   /* through the sample at or after end_ns */
}

static uint32_t div_of(uint32_t hz, uint32_t lo)
{
    uint32_t d = (uint32_t)((double)SEQ_CAP_CLK_HZ / (double)hz + 0.5);
    if (d < lo) d = lo;
    if (d > SEQ_CAP_DIV_MAX) d = SEQ_CAP_DIV_MAX;
    return d;
}

static int refuse(char *reason, size_t rcap, const char *r, char *msg, size_t mcap, const char *m)
{
    snprintf(reason, rcap, "%s", r);
    snprintf(msg, mcap, "%s", m);
    return -1;
}

static void put_frame(seq_cap_t *c, seq_frame_t *fr, unsigned gw)
{
    const uint16_t aw = c->adc_n ? cap_divider_wire(c->adc_div, (uint8_t)gw) : 0u;
    const uint16_t lw = c->la_n ? la_divider_wire(c->la_div, (uint8_t)gw) : 0u;
    const uint8_t b[11] = { SEQ_CAP_OPCODE,
                            (uint8_t)c->adc_n, (uint8_t)(c->adc_n >> 8), (uint8_t)(c->adc_n >> 16), (uint8_t)aw, (uint8_t)(aw >> 8),
                            (uint8_t)c->la_n, (uint8_t)(c->la_n >> 8), (uint8_t)(c->la_n >> 16), (uint8_t)lw, (uint8_t)(lw >> 8) };
    memset(fr, 0, sizeof(*fr));
    fr->kind = SEQ_FK_FPGA;
    fr->res = SEQ_RES_FPGA;
    (void)seq_frame_add(fr, b, sizeof(b));
}

int seq_cap_plan(seq_cap_t *c, const seq_cap_facts_t *f, int64_t first_win_ns, uint32_t bit_ns, seq_frame_t *fr,
                 char *reason, size_t rcap, char *msg, size_t mcap)
{
    char m[SEQ_MSG_MAX];
    const unsigned gw = f->gw ? f->gw : 255u;
    if (gw < SEQ_CAP_MIN_GW) {
        snprintf(m, sizeof(m), "capture: a run's capture needs gateware %u or later; this pod runs %u", SEQ_CAP_MIN_GW, gw);
        return refuse(reason, rcap, "gateware", msg, mcap, m);
    }
    if (c->adc_on && !f->adc)
        return refuse(reason, rcap, "board", msg, mcap, "capture: this pod cannot capture the ADC (a digital board, or the analog module is off)");
    const uint32_t top_hz = (c->adc_on && gw < SEQ_CAP_FULL_GW) ? SEQ_CAP_LA_OLD_DUAL_HZ : SEQ_CAP_LA_MAX_HZ;
    const uint32_t min_div = SEQ_CAP_CLK_HZ / top_hz;
    if (c->la_mask) {
        if (c->la_req_hz && (double)c->la_req_hz > (double)top_hz * 1.001) {
            snprintf(m, sizeof(m), "capture: the LA runs at most %lu MS/s in a run's capture%s (asked %lu Hz)", (unsigned long)(top_hz / 1000000u),
                     top_hz < SEQ_CAP_LA_MAX_HZ ? " with the ADC on this gateware" : "", (unsigned long)c->la_req_hz);
            return refuse(reason, rcap, "rate", msg, mcap, m);
        }
        c->la_div = c->la_req_hz ? div_of(c->la_req_hz, min_div) : min_div;
    }
    if (c->adc_on) {
        if (c->adc_req_hz > 400500u) return refuse(reason, rcap, "rate", msg, mcap, "capture: the ADC runs at most 400000 S/s");
        c->adc_div = c->adc_req_hz ? div_of(c->adc_req_hz, SEQ_CAP_ADC_MIN_DIV) : SEQ_CAP_ADC_MIN_DIV;
    }
    /* the start write's cost (its length does not depend on the counts) */
    c->la_n = c->adc_n = 1;
    put_frame(c, fr, gw);
    uint32_t exec = 0;
    seq_frame_cost(fr, bit_ns, &c->comp_ns, &exec);
    c->comp_ns += SEQ_CAP_START_LAT_NS;
    c->win_ns = exec + SEQ_GUARD_NS;
    if (c->win_ns > SEQ_WINDOW_MAX_NS) {
        snprintf(m, sizeof(m), "capture: the start write would mask interrupts for %lu us, at most %u (a slow FPGA link: update the gateware)",
                 (unsigned long)(c->win_ns / 1000u), SEQ_WINDOW_MAX_NS / 1000u);
        return refuse(reason, rcap, "gateware", msg, mcap, m);
    }
    const uint32_t avail = f->dac_bytes >= PSRAM_USABLE_BYTES ? 0u : PSRAM_USABLE_BYTES - f->dac_bytes;
    const int64_t end = c->body_end_ns + (int64_t)c->post_us * 1000;
    for (;;) {
        c->pre_ns = c->pre_req_us * 1000u;
        c->start_ns = start_for(c);
        /* the start's window ends a loop's margin before the body's first window (the trigger, a step at t0) */
        const int64_t over = c->start_ns - (int64_t)c->comp_ns + (int64_t)exec + SEQ_CHAIN_MARGIN_NS - first_win_ns;
        if (over > 0) {
            c->pre_ns += (uint32_t)((over + 999) / 1000 * 1000);
            c->start_ns = start_for(c);
        }
        c->adc_want = c->adc_div ? want_n(c, c->adc_div, end) : 0u;
        c->adc_n = c->adc_want;
        if (c->adc_n > SEQ_CAP_STREAM_MAX_N) c->adc_n = SEQ_CAP_STREAM_MAX_N;
        if (c->adc_n > avail / 2u) c->adc_n = avail / 2u;
        c->la_want = c->la_div ? want_n(c, c->la_div, end) : 0u;
        c->la_n = 0;
        if (c->la_div) {
            uint32_t room = (avail - 2u * c->adc_n) / 2u;
            if (room > SEQ_CAP_STREAM_MAX_N) room = SEQ_CAP_STREAM_MAX_N;
            /* the burst buffer: a raw capture longer than it holds at this rate would overflow */
            const uint32_t most = la_psram_max_samples_at(SEQ_CAP_CLK_HZ, (float)SEQ_CAP_CLK_HZ / (float)c->la_div, room);
            c->la_n = c->la_want < most ? c->la_want : most;
            /* no rate given: the fastest that holds the whole window */
            const uint32_t dmax = c->auto_div_max ? c->auto_div_max : SEQ_CAP_DIV_MAX;
            if (c->auto_rate && c->la_n < c->la_want && c->la_div < dmax) {
                uint32_t d = c->la_div + (c->la_div < 16u ? 1u : c->la_div / 16u);
                c->la_div = d > dmax ? dmax : d;
                continue;
            }
        }
        break;
    }
    /* the bus: the streams together, a resident DAC waveform playing */
    psram_request_t rq = { .la_samples = c->la_n, .adc_samples = c->adc_n, .dac_bytes = f->dac_bytes,
                           .la_rate_hz = c->la_div ? SEQ_CAP_CLK_HZ / c->la_div : 0u,
                           .adc_rate_hz = c->adc_div ? SEQ_CAP_CLK_HZ / c->adc_div : 0u,
                           .dac_rate_hz = f->dac_bytes ? 873000u : 0u };
    if (rq.la_rate_hz > (uint32_t)LA_PSRAM_DRAIN_HZ) rq.la_rate_hz = (uint32_t)LA_PSRAM_DRAIN_HZ;
    const psram_layout_t lo = psram_plan(&rq);
    if (lo.status == PSRAM_ALLOC_ERR_BANDWIDTH)
        return refuse(reason, rcap, "bandwidth", msg, mcap, "capture: the streams together (with the DAC waveform playing from the PSRAM) are more than the PSRAM bus takes; lower a rate or stop the DAC");
    c->adc_base = lo.adc_base;
    /* it must reach t0: what comes after is the run */
    if ((c->la_div && (double)c->la_n <= seq_cap_t0_sample(c, 0, c->la_div) + 1.0) ||
        (c->adc_div && (double)c->adc_n <= seq_cap_t0_sample(c, 0, c->adc_div) + 1.0) || lo.status != PSRAM_ALLOC_OK) {
        snprintf(m, sizeof(m), "capture: the sample memory%s does not reach t0 at this rate; lower the rate or pre_us",
                 f->dac_bytes ? " (less a resident DAC waveform)" : "");
        return refuse(reason, rcap, "memory", msg, mcap, m);
    }
    c->err = (c->la_n < c->la_want || c->adc_n < c->adc_want) ? SEQ_CAPE_MEMORY : SEQ_CAPE_NONE;
    c->back_ns = (uint32_t)(-c->start_ns) + c->comp_ns;
    const uint64_t la_clk = (uint64_t)c->la_n * c->la_div, adc_clk = (uint64_t)c->adc_n * c->adc_div;
    c->dur_ms = (uint32_t)(((la_clk > adc_clk ? la_clk : adc_clk) + SEQ_CAP_CLK_HZ / 1000u - 1u) / (SEQ_CAP_CLK_HZ / 1000u));
    put_frame(c, fr, gw);
    return 0;
}

/* ---- JSON ---- */

static void num(bp_emit_t *e, const char *key, double v)
{
    char nb[32];
    seq_fmt_num(v, nb, sizeof(nb));
    bp_emit(e, ",\"%s\":%s", key, nb);
}

static double us_of(int64_t ns) { return (double)ns / 1000.0; }

void seq_cap_json(const seq_cap_t *c, bp_emit_t *e, bool result, int64_t body_last_end_ns)
{
    static const char *const srcs[] = { NULL, "ext", "cal1", "cal2", "current_in" };
    static const char *const why[] = { NULL, "memory", "late", "overflow", "not_written", "timeout", "aborted", "arm", "start", "skipped" };
    /* the start: planned, or where the write really put it (late_ns moves every sample with it) */
    const int32_t late = result ? c->late_ns : 0;
    const bool ran = !result || c->state == SEQ_CAPS_DONE;
    const uint32_t la_n = !ran ? 0u : result ? c->la_got : c->la_n, adc_n = !ran ? 0u : result ? c->adc_got : c->adc_n;
    int err = c->err;
    double stop = (double)(c->start_ns + late);
    if (c->la_div && la_n) { const double s = seq_cap_sample_ns(c, late, c->la_div, la_n - 1u); if (s > stop) stop = s; }
    if (c->adc_div && adc_n) { const double s = seq_cap_sample_ns(c, late, c->adc_div, adc_n - 1u); if (s > stop) stop = s; }
    if (result && err == SEQ_CAPE_NONE && ran && body_last_end_ns >= 0) {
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
    if (c->la_div) { num(e, "la_rate_hz", (double)SEQ_CAP_CLK_HZ / c->la_div); bp_emit(e, ",\"la_samples\":%lu", (unsigned long)la_n); num(e, "la_t0_sample", seq_cap_t0_sample(c, late, c->la_div)); }
    else bp_emit_raw(e, ",\"la_rate_hz\":null,\"la_samples\":0,\"la_t0_sample\":null");
    if (c->adc_div) { num(e, "adc_rate_hz", (double)SEQ_CAP_CLK_HZ / c->adc_div); bp_emit(e, ",\"adc_samples\":%lu", (unsigned long)adc_n); num(e, "adc_t0_sample", seq_cap_t0_sample(c, late, c->adc_div)); }
    else bp_emit_raw(e, ",\"adc_rate_hz\":null,\"adc_samples\":0,\"adc_t0_sample\":null");
    if (c->adc_on) {
        bp_emit(e, ",\"adc_source\":%s%s%s", srcs[c->adc_src] ? "\"" : "", srcs[c->adc_src] ? srcs[c->adc_src] : "null", srcs[c->adc_src] ? "\"" : "");
        if (result) bp_emit(e, ",\"adc_range\":\"%s\"", c->adc_range ? "low" : "normal");
    }
    num(e, "pre_us", us_of((int64_t)c->pre_ns));
    bp_emit(e, ",\"post_us\":%lu", (unsigned long)c->post_us);
    num(e, "start_us", us_of(c->start_ns + late));
    num(e, "stop_us", (double)(int64_t)(stop + (stop < 0 ? -0.5 : 0.5)) / 1000.0);
    if (!result) bp_emit(e, ",\"la_window_samples\":%lu,\"adc_window_samples\":%lu", (unsigned long)c->la_want, (unsigned long)c->adc_want);
    else bp_emit(e, ",\"t0_uncertainty_ns\":%u", SEQ_CAP_T0_UNC_NS);
    bp_emit(e, ",\"truncated\":%s,\"error\":", err ? "true" : "false");
    if (!err) { bp_emit_raw(e, "null}"); return; }
    char m[160];
    switch (err) {
    case SEQ_CAPE_MEMORY:
        snprintf(m, sizeof(m), "the sample memory at this rate ends the capture %ld us after t0, before the window's end at %ld us",
                 (long)(stop / 1000.0), (long)((c->body_end_ns + 999) / 1000 + (int64_t)c->post_us));
        break;
    case SEQ_CAPE_LATE:
        snprintf(m, sizeof(m), "the body ran past the capture: its last step ended %ld us after t0, the capture at %ld us (post_us was %lu)",
                 (long)(body_last_end_ns / 1000), (long)(stop / 1000.0), (unsigned long)c->post_us);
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
