/* ============================================================================
 * seq_stim.c: the stimuli on emulated sensors and the sensor tick (phase 5c), between prepare's two parts.
 *
 * Runs in the seqx image on the pod (seq_run.h SEQ_PREP_MORE), after the fault sets' table. Each STIM step's SEGS record
 * (seq_prog.h) becomes a stimulus player program, the layout sensor_stim.c plays (sensor_stim_int.h): the executor's
 * sensor tick asks sd_stim_value for the value at its time and the sensor manager sets it. The tick is a monitor entry
 * (on_fail SEQ_MON_TICK) after the program's monitors, so the executor plans it as it plans their samples.
 * ========================================================================== */
#include "seq_run.h"
#include "seq_prep_int.h"
#include "sensor_stim_int.h"
#include "seq_builtins.h"

#include <stddef.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

static int stim_bad(seq_err_t *e, const seq_pstep_t *st, unsigned idx, const char *reason, const char *m, const char *fix)
{
    perr(e, SEQ_E_STIM, st, (int)idx, m, NULL, NULL, fix);
    snprintf(e->bp, sizeof(e->bp), "%s", reason);
    return e->code;
}

static const uint8_t *ent(const uint8_t *rec, unsigned i) { return rec + 12u + SQ_SEG_SIZE * i; }
static uint16_t slot_expr(const uint8_t *en, unsigned slot) { return sq_u16(en + 4u + 2u * slot); }

/* A number argument (SQ_NONE: def; a missing required one never reaches here: the compiler checks). */
static int num_arg(const seq_env_t *env, const uint8_t *en, unsigned slot, double def, double *out)
{
    const uint16_t x = slot_expr(en, slot);
    if (x == SQ_NONE) { *out = def; return 0; }
    seq_val_t v;
    char et[48];
    if (seq_eval(env, x, &v, et, sizeof(et)) != SEQ_EV_OK || v.t != SQ_TY_NUM || !isfinite(v.num)) return -1;
    *out = v.num;
    return 0;
}

static int list_arg(const seq_env_t *env, const uint8_t *en, unsigned slot, seq_val_t *v)
{
    char et[48];
    const uint16_t x = slot_expr(en, slot);
    return x != SQ_NONE && seq_eval(env, x, v, et, sizeof(et)) == SEQ_EV_OK && v->t == SQ_TY_LIST ? 0 : -1;
}

static double list_at(const seq_val_t *v, unsigned i) { double d; memcpy(&d, v->p + 8u * i, 8); return d; }

typedef struct {
    const seq_env_t *env;
    const uint8_t   *rec;
    uint8_t         *p;            /* the program being written (NULL: size only) */
    uint32_t         len;          /* bytes so far (the points go here) */
    uint16_t         segoff[SQ_STIM_SEGS];
    unsigned         points;
    const char      *why;
    double           fine;         /* a DAC: the finest feature's seconds per sample it needs (ramp 8, a period 16, a pulse's
                                      high or low 2 samples), 0 none */
    const char      *fwhat;
} sb_t;

static void feature(sb_t *b, double t, unsigned samples, const char *what)
{
    if (!(t > 0)) return;
    const double f = t / samples;
    if (b->fine == 0 || f < b->fine) { b->fine = f; b->fwhat = what; }
}

/* Entry i and (a seg_repeat) its body: the records, their spans and durations. The next entry's index, -1 bad. */
static int build(sb_t *b, unsigned i, unsigned n, double *dur)
{
    if (i >= n) { b->why = "a seg_repeat's body is cut off"; return -1; }
    const uint8_t *en = ent(b->rec, i);
    st_seg_t s;
    memset(&s, 0, sizeof(s));
    s.shape = en[0];
    s.has_start = (en[1] & SQ_SG_START) != 0;
    s.interp_step = (en[1] & SQ_SG_STEP) != 0;
    s.span = 1;
    const double BIG = 1e12, T = (double)SEQ_MAX_RUN_S;
    double seed = 1, cnt = 1;
    int bad = 0;
    switch (s.shape) {
    case SH_HOLD: case SH_STEP:
        bad = num_arg(b->env, en, 0, 0, &s.a) || num_arg(b->env, en, 4, 0, &s.dur);
        break;
    case SH_RAMP:
        bad = num_arg(b->env, en, 0, 0, &s.a) || num_arg(b->env, en, 1, 0, &s.b) || num_arg(b->env, en, 4, 0, &s.dur);
        if (!bad) feature(b, s.dur, 8u, "ramp");
        break;
    case SH_SINE: case SH_SAW: case SH_PULSE:
        bad = num_arg(b->env, en, 0, 0, &s.a) || num_arg(b->env, en, 1, 0, &s.b) || num_arg(b->env, en, 2, 0, &s.c) ||
              num_arg(b->env, en, 3, s.shape == SH_PULSE ? 0.5 : 0.0, &s.d) || num_arg(b->env, en, 4, 0, &s.dur);
        if (!bad && !(s.c >= 1e-6)) { b->why = "a period is above 0"; return -1; }
        if (!bad && s.shape == SH_PULSE && !(s.d >= 0 && s.d <= 1)) { b->why = "pulse: duty is 0 to 1"; return -1; }
        if (!bad && s.shape != SH_PULSE) feature(b, s.c, 16u, s.shape == SH_SINE ? "sine's period" : "saw's period");
        if (!bad && s.shape == SH_PULSE && s.d > 0 && s.d < 1) feature(b, s.c * (s.d < 0.5 ? s.d : 1 - s.d), 2u, "pulse's high or low");
        break;
    case SH_NOISE:
        bad = num_arg(b->env, en, 0, 0, &s.a) || num_arg(b->env, en, 1, 0, &s.b) || num_arg(b->env, en, 5, 1, &seed) ||
              num_arg(b->env, en, 4, 0, &s.dur);
        if (!bad && !(s.b >= 0)) { b->why = "noise: sigma is 0 or more"; return -1; }
        s.seed = (uint64_t)(int64_t)seed;
        break;
    case SH_DATA: {
        seq_val_t tv, vv;
        if (list_arg(b->env, en, 0, &tv) || list_arg(b->env, en, 1, &vv) || tv.n != vv.n || !tv.n) {
            b->why = "data: two lists of the same length, the times and the values";
            return -1;
        }
        if (b->points + tv.n > SQ_STIM_POINTS) { b->why = "a sequence's data segments have at most 256 points"; return -1; }
        double last = 0;
        for (unsigned k = 0; k < tv.n; k++) {
            const double t = list_at(&tv, k), v = list_at(&vv, k);
            if (!(t >= last && t <= T) || !isfinite(v) || fabs(v) > BIG) { b->why = "data: the times start at 0 or later and never go back"; return -1; }
            last = t;
            if (b->p) { memcpy(b->p + b->len + 16u * k, &t, 8); memcpy(b->p + b->len + 16u * k + 8u, &v, 8); }
        }
        s.points = (uint16_t)b->len;
        s.npoints = (uint16_t)tv.n;
        s.dur = last;
        b->len += 16u * tv.n;
        b->points += tv.n;
        break;
    }
    case SH_REPEAT: {
        if (num_arg(b->env, en, 5, 1, &cnt) || cnt != floor(cnt) || cnt < 1 || cnt > 1e6) { b->why = "seg_repeat: the count is a whole number 1 to 1000000"; return -1; }
        s.count = (uint32_t)cnt;
        s.items = en[2];
        unsigned j = i + 1u;
        double bd = 0;
        for (unsigned q = 0; q < s.items; q++) {
            double d;
            const int nx = build(b, j, n, &d);
            if (nx < 0) return -1;
            j = (unsigned)nx;
            bd += d;
        }
        s.span = (uint16_t)(j - i);
        s.body_dur = bd;
        s.dur = bd * cnt;
        break;
    }
    default: b->why = "an unknown segment"; return -1;
    }
    if (bad || !(s.dur >= 0 && s.dur <= T) || fabs(s.a) > BIG || fabs(s.b) > BIG) { b->why = "a segment's numbers are out of range (durations 0 to an hour)"; return -1; }
    if (s.shape == SH_STEP) s.dur = 0;
    if (b->p) memcpy(b->p + b->segoff[i], &s, sizeof(s));
    *dur = s.dur;
    return (int)(i + (s.shape == SH_REPEAT ? s.span : 1u));
}

/* The player program of one SEGS record into p (NULL: its size only). Its size, 0 bad (b->why). fine, fwhat (NULL: not
   wanted): the finest feature (sb_t). */
static uint32_t program(const seq_env_t *env, const uint8_t *rec, uint8_t *p, const char **why, double *dur_out, double *fine, const char **fwhat)
{
    const unsigned n = rec[9];
    const char *name = (const char *)env->prog + sq_u16(rec + 4) + 4;
    const size_t nl = strlen(name);
    sb_t b;
    memset(&b, 0, sizeof(b));
    b.env = env; b.rec = rec; b.p = p;
    const uint32_t a8 = 7u;
    const uint32_t sig = (sizeof(st_hdr_t) + a8) & ~a8, nm = sig + sizeof(st_sig_t);
    uint32_t segs = (nm + 1u + (uint32_t)nl + a8) & ~a8;
    for (unsigned i = 0; i < n; i++) b.segoff[i] = (uint16_t)(segs + i * sizeof(st_seg_t));
    b.len = segs + n * (uint32_t)sizeof(st_seg_t);
    st_sig_t sg;
    memset(&sg, 0, sizeof(sg));
    sg.name = (uint16_t)nm;
    sg.first = 0;
    unsigned i = 0;
    while (i < n) {
        double d;
        const int nx = build(&b, i, n, &d);
        if (nx < 0) { *why = b.why; return 0; }
        i = (unsigned)nx;
        sg.items++;
        sg.dur += d;
    }
    if (fine) { *fine = b.fine; *fwhat = b.fwhat; }
    const uint32_t idx = b.len;
    const uint32_t size = (idx + 2u * n + a8) & ~a8;
    if (size > 0xFFF0u) { *why = "the stimulus is too large"; return 0; }
    *dur_out = sg.dur;
    if (!p) return size;
    st_hdr_t h;
    memset(&h, 0, sizeof(h));
    h.magic = STP_MAGIC;
    h.version = 1;
    h.n_signals = 1;
    h.repeat = (rec[8] & SQ_SG_REPEAT) != 0;
    h.size = size;
    h.rate_hz = SEQ_TICK_HZ;
    h.duration = sg.dur;
    h.signals = (uint16_t)sig;
    h.segs = (uint16_t)idx;
    h.n_segs = (uint16_t)n;
    memcpy(p, &h, sizeof(h));
    memcpy(p + sig, &sg, sizeof(sg));
    p[nm] = (uint8_t)nl;
    memcpy(p + nm + 1u, name, nl);
    memcpy(p + idx, b.segoff, 2u * n);
    return size;
}

static bool needs_tick(const seq_run_t *r)
{
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->kind == SQ_K_STIM && st->frame == SQ_NONE) return true;   /* a sensor's (a DAC's has its start frame) */
        if (st->kind != SQ_K_CALL || !SEQ_TIMED(st->sec)) continue;
        const char *q = r->pool + st->req_off;
        if (!strncmp(q, "{\"cmd\":\"sensor_stimulus_start\"", 30) || (!strncmp(q, "{\"cmd\":\"sensor_fault\"", 21) && strstr(q, "\"duration_s\"")))
            return true;
    }
    return false;
}

/* ---- a stimulus on a DAC output (5c-2b) ---- */

#define DAC_MAX_SAMPLES   2048u    /* the waveform memory (SIGNAL_BUF_SIZE / 2) */
#define DAC_PROG_SAMPLES  2007u    /* a program that ends: 2 % of the memory repeats its last sample after it (the end's
                                      write may come that late before the waveform would start again) */
#define DAC_RATE_MAX      608000.0 /* S/s: the planner's ceiling without a pod (the pod's plan has the gateware's) */
#define DAC_RATE_MIN      731.0    /* S/s: the slowest (divider 65535) */

static int dac_ch(const char *path) { return !strcmp(path, "3v3") ? 0 : !strcmp(path, "12v") ? 2 : 1; }

/* A program's value at sample i (the program's last at its end when it ends). */
static double dac_t(const seq_stim_t *s, unsigned i) { return !s->repeat && i + 1u >= s->nreal ? s->dur : (double)i * s->tstep; }

static int dac_bad(seq_err_t *e, const seq_pstep_t *st, unsigned i, const char *reason, const char *m, const char *fix)
{
    return stim_bad(e, st, i, reason, m, fix);
}

/* A rate for a message: whole samples per second (newlib-nano's printf has no %f). */
static unsigned long sps(double v) { return v >= 4294967295.0 ? 4294967295ul : (unsigned long)(v + 0.5); }

/* The rate (at most `rate=`, the fastest that holds the program in the waveform memory), the resolution check, the
   samples into the waveform memory and the start frame's rate bytes. */
static int dac_prep(seq_run_t *r, const seq_env_t *env, seq_stim_t *s, unsigned i, const uint8_t *rec, double fine, const char *fwhat,
                    seq_err_t *e)
{
    seq_pstep_t *st = &r->steps[i];
    const char *path = (const char *)r->prog + sq_u16(rec + 4) + 4;
    const int ch = dac_ch(path);
    const double L = s->dur;
    const unsigned cap = s->repeat ? DAC_MAX_SAMPLES : DAC_PROG_SAMPLES;
    char m[SEQ_MSG_MAX], a[24], b[24];
    s->dac = (uint8_t)(ch + 1);
    if (s->repeat && !(L > 0)) return dac_bad(e, st, i, "segments", "a repeating stimulus needs segments longer than 0", "give its segments a duration");
    double want = DAC_RATE_MAX;
    const uint16_t rx = sq_u16(rec + 10);
    if (rx != SQ_NONE) {
        seq_val_t v;
        char et[48];
        if (seq_eval(env, rx, &v, et, sizeof(et)) != SEQ_EV_OK || v.t != SQ_TY_NUM || !(v.num >= 1 && v.num <= 1e7))
            return dac_bad(e, st, i, "segments", "rate= is a number of samples per second, 1 to 10000000", "rate=20_000");
        want = v.num;
    }
    if (L > 0 && (double)(cap - (s->repeat ? 0u : 1u)) / L < want) want = (double)(cap - (s->repeat ? 0u : 1u)) / L;
    uint16_t div = 0;
    uint8_t sclk = 0;
    double rate = want;
    for (unsigned tries = 0; tries < 4u; tries++) {   /* the divider rounds: a rate a little over the one asked gives a sample too many */
        rate = want;
        if (r->h.dac_plan) {
            const int rc = r->h.dac_plan(r->h.ctx, &rate, &div, &sclk);
            if (rc == -3) return dac_bad(e, st, i, "engine_busy", "a DAC waveform or the control loop plays now (or played until loading the sequence stopped it)", "bp.dac_stop() before the run");
            if (rc) return dac_bad(e, st, i, "target", rc == -2 ? "the analog module is off" : "a stimulus on a DAC output needs the analog v3r2 module (DAC8554) and gateware 49 or later",
                                   rc == -2 ? "turn the analog module on" : "use an emulated sensor's value, or update the pod");
        } else rate = want < DAC_RATE_MIN ? DAC_RATE_MIN : want > DAC_RATE_MAX ? DAC_RATE_MAX : want;
        if (!(L > 0) || L * rate < (s->repeat ? cap + 0.5 : cap - 1e-6) || rate <= DAC_RATE_MIN) break;
        want = want * (double)(cap - (s->repeat ? 0u : 1u)) / (L * rate) * 0.9995;
    }
    s->rate = rate;
    if (s->repeat) {
        const double nn = floor(L * rate + 0.5);
        s->n = s->nreal = (uint16_t)(nn > 65535 ? 65535 : nn);
        s->tstep = s->n ? L / s->n : 0;
    } else {
        const double nn = floor(L * rate + 1e-6) + 1;
        s->nreal = (uint16_t)(nn > 65535 ? 65535 : nn);
        s->n = (uint16_t)(s->nreal + (s->nreal * 2u + 99u) / 100u);   /* + 2 %, at least 1 */
        s->tstep = 1.0 / rate;
    }
    /* the program fits the memory at the rate, and its finest feature gets the samples it needs */
    const double top = r->h.dac_plan ? rate : DAC_RATE_MAX;
    if (s->n > DAC_MAX_SAMPLES || s->nreal > cap || (s->repeat && s->n < 2u) || (fine > 0 && rate * fine < 0.999)) {
        seq_fmt_num(L, a, sizeof(a));
        if (s->n > DAC_MAX_SAMPLES || s->nreal > cap) {
            seq_fmt_num((double)(cap - (s->repeat ? 0u : 1u)) / DAC_RATE_MIN, b, sizeof(b));
            snprintf(m, sizeof(m), "a %.12s s program does not fit the DAC's waveform memory (%u samples at %lu S/s at the slowest): %.12s s at most",
                     a, cap, sps(DAC_RATE_MIN), b);
        } else if (s->repeat && s->n < 2u) {
            snprintf(m, sizeof(m), "one pass of %.12s s is under 2 samples at %lu S/s", a, sps(rate));
        } else {
            const double lfit = (double)(cap - (s->repeat ? 0u : 1u)) * fine;
            seq_fmt_num(lfit, b, sizeof(b));
            if (1.0 / fine > (rx != SQ_NONE ? want : top) * 1.001 && (rx != SQ_NONE || lfit >= L))
                snprintf(m, sizeof(m), "the %s needs %lu S/s, more than %s %lu S/s", fwhat, sps(1.0 / fine), rx != SQ_NONE ? "rate=" : "the DAC's", sps(rx != SQ_NONE ? want : top));
            else
                snprintf(m, sizeof(m), "%.12s s at %lu S/s is too coarse for the %s (%lu S/s needed): a program up to %.12s s fits", a, sps(rate), fwhat, sps(1.0 / fine), b);
        }
        return dac_bad(e, st, i, "resolution", m, "shorten the stimulus or make its fastest part slower (2048 samples in all)");
    }
    /* the samples, the DAC limits on their range, the load */
    if (r->h.dac_code && r->h.dac_load) {
        uint16_t *codes = r->h.alloc((size_t)s->n * 2u);
        if (!codes) {
            e->code = SEQ_E_TOO_MANY_STEPS;
            snprintf(e->msg, sizeof(e->msg), "the pod is out of memory");
            return e->code;
        }
        double vmin = 0, vmax = 0;
        for (unsigned k = 0; k < s->nreal; k++) {
            const double v = sd_stim_value(&s->st, 0, dac_t(s, k));
            if (!k || v < vmin) vmin = v;
            if (!k || v > vmax) vmax = v;
            codes[k] = r->h.dac_code(r->h.ctx, ch, v);
        }
        for (unsigned k = s->nreal; k < s->n; k++) codes[k] = codes[s->nreal - 1u];
        s->code_end = codes[s->nreal - 1u];
        char why[SEQ_MSG_MAX] = "";
        const int rc = r->h.dac_load(r->h.ctx, path, vmin, vmax, codes, s->n, why, sizeof(why));
        if (r->h.release) r->h.release(codes);
        if (rc) return dac_bad(e, st, i, "target", rc == -1 ? why : "the waveform could not be loaded into the DAC",
                               rc == -1 ? "keep the stimulus inside the DAC limits (dac_limits)" : "run it again; if it keeps failing, reset the pod");
    }
    s->last = sd_stim_value(&s->st, 0, s->repeat ? 0 : L);
    /* the start frame's rate bytes (the frame's length is the planner's) */
    seq_frame_t f;
    seq_dacstim_start(&f, (unsigned)ch, s->n, div, sclk);
    seq_frame_t *pf = (seq_frame_t *)(void *)(r->pool + st->frame);
    if (pf->len != f.len || pf->plen != f.plen) goto bad;
    memcpy(pf, &f, offsetof(seq_frame_t, b) + f.len + f.plen);
    st->md = SEQ_MD_STIM;
    return 0;
bad:
    e->code = SEQ_E_TABLE;
    snprintf(e->msg, sizeof(e->msg), "the program's stimuli are not valid");
    snprintf(e->fix, sizeof(e->fix), "compile the sequence again");
    return e->code;
}

/* With a DAC stimulus nothing else may move the DAC, its routing or the waveform memory while it can play: the body's
   dac_output, analog_path, current_out, adc_range, fpga_image and calibration come before it (no control flow between),
   never in a task or a fault set; no max_duration on the DAC or the 4-20 mA output (its reset would stop the stream).
   bp.dac_stop is allowed: it ends the stimulus (its step is followed, SEQ_MD_STIM). BP0114. */
static int dac_own(seq_run_t *r, unsigned si, seq_err_t *e)
{
    static const char *const vb[] = { "dac_out", "analog_path", "current_out", "adc_range", "fpga_image", "calibrate", 0 };
    const seq_pstep_t *ss = &r->steps[si];
    for (unsigned k = 0; k < r->nmd; k++)
        if (r->md[k].kind == SEQ_MDK_DAC || r->md[k].kind == SEQ_MDK_CURRENT) {
            unsigned j = 0;
            while (j < r->nsteps && !(r->steps[j].md == (int8_t)k && (r->steps[j].sf & SEQ_S5_MD_START))) j++;
            perr(e, SEQ_E_RESOURCE, j < r->nsteps ? &r->steps[j] : NULL, j < r->nsteps ? (int)j : -1,
                 "max_duration on the DAC would stop the stimulus on it when it runs out", NULL, NULL, "drop max_duration: the stimulus's end sets the level");
            goto other;
        }
    for (unsigned j = 0; j < r->nsteps; j++) {
        seq_pstep_t *st = &r->steps[j];
        if (st->kind != SQ_K_CALL || (!SEQ_TIMED(st->sec) && st->sec != SQ_SEC_FSET && st->sec != SQ_SEC_MON)) continue;
        char v[24];
        req_verb(r, st, v, sizeof(v));
        if (!strcmp(v, "dac_stop")) { if (SEQ_TIMED(st->sec) && st->md < 0) st->md = SEQ_MD_STIM; continue; }
        unsigned k = 0;
        while (vb[k] && strcmp(v, vb[k])) k++;
        if (!vb[k]) continue;
        bool before = st->sec == SQ_SEC_BODY && ss->sec == SQ_SEC_BODY && j < si;
        for (unsigned q = j + 1u; before && q <= si; q++) if (SQ_K_FLOW(r->steps[q].kind)) before = false;
        if (before) continue;
        char m[SEQ_MSG_MAX];
        snprintf(m, sizeof(m), "step %u (line %u, bp.%.20s) would move the DAC while the stimulus on %.8s (step %u, line %u) plays", j, st->line,
                 k_seq_names[st->bi].name, str_at(r, sq_u16(r->prog + ss->expr + 4)), si, ss->line);
        perr(e, SEQ_E_RESOURCE, st, (int)j, m, NULL, NULL, "it would move the DAC while the stimulus plays: set the DAC before the stimulus, or in finally after stimulus_stop()");
        goto other;
    }
    return 0;
other:
    snprintf(e->bp, sizeof(e->bp), "dac_path");
    lane_name(r, e->step >= 0 ? lane_of(&r->steps[e->step]) : 0, e->task, sizeof(e->task));
    lane_name(r, lane_of(ss) < 0 ? 0 : lane_of(ss), e->otask, sizeof(e->otask));
    e->other = (int16_t)si;
    e->oline = ss->line;
    return e->code;
}

int seq_stim_prep(seq_run_t *r, seq_err_t *e)
{
    bool any = false;
    for (unsigned i = 0; i < r->nsteps && !any; i++) any = r->steps[i].kind == SQ_K_STIM;
    const bool tick = needs_tick(r);
    if (!tick && !any) return 0;
    const seq_env_t env = { r->prog, r->params, r->locals, r->nlocals, NULL, NULL, NULL, NULL, 0 };
    unsigned n = 0, first = 0;
    bool firsts = false;
    uint32_t size = (sizeof(seq_stims_t) + 7u) & ~7u, sz[SQ_STIM_MAX];
    double dur[SQ_STIM_MAX];
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->kind == SQ_K_STIM_STOP && st->id >= SQ_STIM_MAX) goto table;
        if (st->kind != SQ_K_STIM) continue;
        if (st->id != n || n >= SQ_STIM_MAX || st->expr == SQ_NONE || !SEQ_TIMED(st->sec)) goto table;
        const uint8_t *rec = r->prog + st->expr;
        if (rec[2] != SQ_REC_SEGS || sq_u16(rec) < 12u + SQ_SEG_SIZE * rec[9] || !rec[9] || rec[9] > SQ_STIM_SEGS) goto table;
        if (((rec[8] & SQ_SG_DAC) != 0) != (st->frame != SQ_NONE)) goto table;
        const char *why = NULL;
        if (!(sz[n] = program(&env, rec, NULL, &why, &dur[n], NULL, NULL))) return stim_bad(e, st, i, "segments", why, "fix the segment's numbers");
        if (!firsts && st->frame == SQ_NONE) { first = i; firsts = true; }
        size += sz[n];
        n++;
    }
    {
        uint8_t *blk = r->h.alloc(size);
        if (!blk) {
            e->code = SEQ_E_TOO_MANY_STEPS;
            snprintf(e->msg, sizeof(e->msg), "the pod is out of memory");
            return e->code;
        }
        seq_stims_t *sx = (seq_stims_t *)(void *)blk;
        memset(sx, 0, sizeof(*sx));
        sx->dac = -1;
        sx->dac_due = UINT64_MAX;
        r->stx = sx;
        uint32_t at = (sizeof(seq_stims_t) + 7u) & ~7u;
        uint8_t inst = 0;   /* the instances they drive (bit per slot) */
        for (unsigned i = 0, k = 0; i < r->nsteps; i++) {
            const seq_pstep_t *st = &r->steps[i];
            if (st->kind != SQ_K_STIM) continue;
            const uint8_t *rec = r->prog + st->expr;
            seq_stim_t *s = &sx->s[k];
            const char *why = NULL, *fwhat = NULL;
            double d, fine = 0;
            if (program(&env, rec, blk + at, &why, &d, &fine, &fwhat) != sz[k] || sd_stim_init(&s->st, blk + at, sz[k]) != 0) goto table;
            at += sz[k];
            s->step = (uint16_t)i;
            s->tgt_str = sq_u16(rec + 4);
            s->name = sq_u16(rec + 6);
            s->repeat = (rec[8] & SQ_SG_REPEAT) != 0;
            s->dur = dur[k];
            s->start_us = s->stop_us = s->end_late_us = -1;
            s->tgt = (uint8_t)k;
            if (rec[8] & SQ_SG_DAC) {   /* a DAC output (the compiler allows one) */
                int rc;
                if (sx->dac >= 0) goto table;
                sx->dac = (int8_t)k;
                if ((rc = dac_prep(r, &env, s, i, rec, fine, fwhat, e)) != 0 || (rc = dac_own(r, i, e)) != 0) return rc;
                k++;
                continue;
            }
            /* the target: a running instance's param */
            char t[72], m[SEQ_MSG_MAX];
            snprintf(t, sizeof(t), "%s", (const char *)r->prog + s->tgt_str + 4);
            char *dot = strchr(t, '.');
            if (!dot) goto table;
            *dot = 0;
            const int rc = r->h.sensor_param ? r->h.sensor_param(r->h.ctx, t, dot + 1, &s->slot, &s->pidx) : -4;
            if (rc == -3) {
                snprintf(m, sizeof(m), "a loaded stimulus drives %.32s.%.32s now", t, dot + 1);
                return stim_bad(e, st, i, "stim_loaded", m, "stop it first (bp.sensors.stimulus_stop()), or put the change in the loaded stimulus");
            }
            if (rc) {
                if (rc == -1) snprintf(m, sizeof(m), "no emulated sensor \"%.32s\" is running", t);
                else if (rc == -2) snprintf(m, sizeof(m), "the sensor \"%.32s\" has no param \"%.32s\"", t, dot + 1);
                else snprintf(m, sizeof(m), "this pod cannot drive sensor values from a sequence");
                return stim_bad(e, st, i, "target", m, rc == -2 ? "use one of the instance's params (sensor_show lists them)"
                                                                 : "start the emulation before the run: bp.sensors.start(...)");
            }
            for (unsigned j = 0; j < k; j++) if (!sx->s[j].dac && sx->s[j].slot == s->slot && sx->s[j].pidx == s->pidx) { s->tgt = sx->s[j].tgt; break; }
            if (!(inst & (1u << (s->slot & 7u)))) { inst |= (uint8_t)(1u << (s->slot & 7u)); sx->ninst++; }
            k++;
        }
        sx->n = (uint8_t)n;
    }
    if (!tick) return 0;
    /* the sensor tick: after the program's monitors, sampled like them */
    {
        seq_mon_t *m = &r->mon[r->nmon];
        memset(m, 0, sizeof(*m));
        m->step = (uint16_t)first;
        m->on_fail = SEQ_MON_TICK;
        m->first_viol = -1;
        /* the tick's cost: what the pod's sensor updates measure (a BME280's three solve()s are ms), with a margin */
        uint64_t cost = (uint64_t)SEQ_TICK_NS * (r->stx->ninst ? r->stx->ninst : 1u);
        if (r->h.sensor_cost) cost = (uint64_t)r->h.sensor_cost(r->h.ctx) * 10u * SEQ_TICK_MARGIN_PCT + SEQ_TICK_FIXED_NS;
        if (cost > 0xFFFFFFFFu) cost = 0xFFFFFFFFu;
        /* its period: the shortest of 10/20/25/50/100 ms that keeps the tick at SEQ_TICK_LOAD_PCT of the executor
           (100 Hz for a cheap sensor, slower for one that solves its raw codes) */
        static const uint8_t k_ms[] = { 10, 20, 25, 50, 100 };
        unsigned ms = 0;
        for (unsigned i = 0; i < sizeof(k_ms) && !ms; i++)
            if (cost * 100u <= (uint64_t)k_ms[i] * 1000000u * SEQ_TICK_LOAD_PCT) ms = k_ms[i];
        if (!ms) {
            char d[SEQ_MSG_MAX];
            snprintf(d, sizeof(d), "the sensor tick takes about %lu us: more than %u %% of the executor even every 100 ms",
                     (unsigned long)(cost / 1000u), SEQ_TICK_LOAD_PCT);
            perr(e, SEQ_E_MONITOR, &r->steps[first], (int)first, d, NULL, NULL, "drive fewer sensor instances, or drive them outside the sequence");
            snprintf(e->bp, sizeof(e->bp), "load");
            return e->code;
        }
        m->every = (uint32_t)(SEQ_TICKS_PER_S / 1000u * ms);
        m->cost_ns = (uint32_t)cost;
        r->stx->tick_plan_ns = m->cost_ns;
        r->stx->tick_hz = (uint8_t)(1000u / ms);
        r->ntick = 1;
        /* a monitor waits out a whole tick: one longer than a monitor's period would hide that monitor's samples */
        for (unsigned k = 0; k < r->nmon; k++) {
            const uint64_t every_ns = (uint64_t)r->mon[k].every * (1000000000ull / SEQ_TICKS_PER_S);
            if (cost + r->mon[k].cost_ns <= every_ns) continue;
            char d[SEQ_MSG_MAX];
            char t1[24], t2[24];
            seq_fmt_us((double)(cost / 1000u), t1, sizeof(t1));
            seq_fmt_us((double)(every_ns / 1000u), t2, sizeof(t2));
            snprintf(d, sizeof(d), "the sensor tick takes about %s, longer than monitor %u's every (%s)", t1, k, t2);
            perr(e, SEQ_E_MONITOR, &r->steps[r->mon[k].step], (int)r->mon[k].step, d, NULL, NULL,
                 "sample the monitor less often (every= at least the tick's time), or drive the sensor outside the sequence");
            snprintf(e->bp, sizeof(e->bp), "period");
            return e->code;
        }
        /* the monitors have their own 40 % (prepare checked it); the tick its 25 % on top (its period gives it) */
    }
    return 0;
table:
    e->code = SEQ_E_TABLE;
    snprintf(e->msg, sizeof(e->msg), "the program's stimuli are not valid");
    snprintf(e->fix, sizeof(e->fix), "compile the sequence again");
    return e->code;
}
