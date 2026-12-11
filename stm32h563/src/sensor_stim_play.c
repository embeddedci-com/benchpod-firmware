/* ============================================================================
 * sensor_stim_play.c: the stimulus player (format.md sections 7 and 8): a pure function of time over the program
 * sensor_stim_cc.c lays out (sensor_stim_int.h). Split from the fault parser (sensor_stim.c) so the timed sequences'
 * planner and executor (and their WASM and host builds) take the player alone.
 * ========================================================================== */
#include "sensor_def_int.h"
#include "sensor_stim_int.h"

#include <math.h>

/* ---- player ---- */
static const st_hdr_t *sh(const sd_stim_t *s) { return (const st_hdr_t *)(const void *)s->prog; }
static const st_seg_t *seg(const sd_stim_t *s, unsigned i) {
    const uint16_t *idx = (const uint16_t *)(const void *)(s->prog + sh(s)->segs);
    return (const st_seg_t *)(const void *)(s->prog + idx[i]);
}

int sd_stim_init(sd_stim_t *s, const void *prog, size_t prog_len) {
    const st_hdr_t *h = (const st_hdr_t *)prog;
    if (!s || !prog || ((uintptr_t)prog & 7u) || prog_len < sizeof(st_hdr_t) || h->magic != STP_MAGIC ||
        h->version != 1 || h->size != prog_len)
        return SD_E_ARG;
    memset(s, 0, sizeof(*s));
    s->prog = (const uint8_t *)prog;
    return SD_OK;
}

unsigned sd_stim_n_signals(const sd_stim_t *s) { return sh(s)->n_signals; }
unsigned sd_stim_n_faults(const sd_stim_t *s) { return sh(s)->n_faults; }
double sd_stim_rate_hz(const sd_stim_t *s) { return sh(s)->rate_hz; }
double sd_stim_duration_s(const sd_stim_t *s) { return sh(s)->duration; }
bool sd_stim_repeats(const sd_stim_t *s) { return sh(s)->repeat != 0; }

static const st_sig_t *sig_of(const sd_stim_t *s, unsigned i) {
    return (const st_sig_t *)(const void *)(s->prog + sh(s)->signals) + i;
}

int sd_stim_signal(const sd_stim_t *s, unsigned i, const char **inst, size_t *inst_len,
                   const char **param, size_t *param_len) {
    if (i >= sh(s)->n_signals) return SD_E_ARG;
    const uint8_t *r = s->prog + sig_of(s, i)->name;
    const char *n = (const char *)r + 1;
    size_t l = r[0];
    const char *dot = memchr(n, '.', l);
    if (dot) {
        *inst = n; *inst_len = (size_t)(dot - n);
        *param = dot + 1; *param_len = l - (size_t)(dot - n) - 1;
    } else {
        *inst = n; *inst_len = 0;
        *param = n; *param_len = l;
    }
    return SD_OK;
}

int sd_stim_fault(const sd_stim_t *s, unsigned i, sd_fault_t *out) {
    if (i >= sh(s)->n_faults || !out) return SD_E_ARG;
    memcpy(out, s->prog + sh(s)->faults + i * sizeof(sd_fault_t), sizeof(*out));
    return SD_OK;
}

static double frac(double x) { return x - floor(x); }

static double gauss(uint64_t seed, int64_t k) {
    uint64_t a = seed * 0x9E3779B97F4A7C15ull + (uint64_t)k * 0xD1B54A32D192ED03ull;
    uint64_t x = a + 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull; x = (x ^ (x >> 27)) * 0x94D049BB133111EBull; x ^= x >> 31;
    uint64_t y = x + 0x9E3779B97F4A7C15ull;
    y = (y ^ (y >> 30)) * 0xBF58476D1CE4E5B9ull; y = (y ^ (y >> 27)) * 0x94D049BB133111EBull; y ^= y >> 31;
    double u1 = ((double)(x >> 11) + 1.0) / 9007199254740993.0;   /* (0, 1] */
    double u2 = (double)(y >> 11) / 9007199254740992.0;
    return sqrt(-2.0 * sd_log(u1)) * sd_cos(2.0 * SD_PI * u2);
}

static double list_value(const sd_stim_t *s, unsigned first, unsigned items, double t, double prev, bool *inside);
static double list_end(const sd_stim_t *s, unsigned first, unsigned items, double prev);

static double data_value(const sd_stim_t *s, const st_seg_t *g, double t) {
    const uint8_t *p = s->prog + g->points;
    double t0, v0;
    memcpy(&t0, p, 8); memcpy(&v0, p + 8, 8);
    if (t <= t0) return v0;
    for (unsigned k = 1; k < g->npoints; k++) {
        double t1, v1;
        memcpy(&t1, p + 16u * k, 8); memcpy(&v1, p + 16u * k + 8, 8);
        if (t < t1) {
            if (g->interp_step || t1 == t0) return v0;
            return v0 + (v1 - v0) * (t - t0) / (t1 - t0);
        }
        t0 = t1; v0 = v1;
    }
    return v0;
}

/* Segment value at local time t (0 <= t < dur), given the value before it. */
static double seg_value(const sd_stim_t *s, unsigned i, double t, double prev) {
    const st_seg_t *g = seg(s, i);
    switch (g->shape) {
    case SH_HOLD: case SH_STEP: return g->a;
    case SH_RAMP: {
        double a = g->has_start ? g->a : prev;
        return g->dur > 0 ? a + (g->b - a) * (t / g->dur) : g->b;
    }
    case SH_SINE: return g->a + g->b * sd_sin(2.0 * SD_PI * t / g->c + g->d * (SD_PI / 180.0));
    case SH_SAW: return g->a + (g->b - g->a) * frac(t / g->c);
    case SH_PULSE: return frac(t / g->c) < g->d ? g->b : g->a;
    case SH_NOISE: {
        double m = g->has_start ? g->a : prev;
        return m + g->b * gauss(g->seed, (int64_t)floor(t * sh(s)->rate_hz));
    }
    case SH_DATA: return data_value(s, g, t);
    case SH_REPEAT: {
        if (g->body_dur <= 0) return list_end(s, i + 1, g->items, prev);
        double k = floor(t / g->body_dur);
        if (k >= (double)g->count) k = (double)g->count - 1;
        double p = k >= 1 ? list_end(s, i + 1, g->items, prev) : prev;
        bool inside;
        return list_value(s, i + 1, g->items, t - k * g->body_dur, p, &inside);
    }
    default: return prev;
    }
}

/* The value a segment leaves behind. */
static double seg_end(const sd_stim_t *s, unsigned i, double prev) {
    const st_seg_t *g = seg(s, i);
    switch (g->shape) {
    case SH_HOLD: case SH_STEP: return g->a;
    case SH_RAMP: return g->b;
    case SH_NOISE: return g->has_start ? g->a : prev;
    case SH_DATA: { double v; memcpy(&v, s->prog + g->points + 16u * (g->npoints - 1u) + 8u, 8); return v; }
    case SH_REPEAT: return list_end(s, i + 1, g->items, prev);
    default: return seg_value(s, i, g->dur, prev);   /* sine, saw, pulse: their value at the end */
    }
}

static double list_end(const sd_stim_t *s, unsigned first, unsigned items, double prev) {
    unsigned i = first;
    for (unsigned q = 0; q < items; q++) {
        prev = seg_end(s, i, prev);
        i += seg(s, i)->span;
    }
    return prev;
}

static double list_value(const sd_stim_t *s, unsigned first, unsigned items, double t, double prev, bool *inside) {
    unsigned i = first;
    *inside = true;
    for (unsigned q = 0; q < items; q++) {
        const st_seg_t *g = seg(s, i);
        if (t < g->dur) return seg_value(s, i, t, prev);
        t -= g->dur;
        prev = seg_end(s, i, prev);
        i += g->span;
    }
    *inside = false;
    return prev;   /* after the last segment: hold its value */
}

static double eff_time(const sd_stim_t *s, double t) {
    const st_hdr_t *h = sh(s);
    if (t < 0) t = 0;
    if (h->repeat && h->duration > 0) t = fmod(t, h->duration);
    return t;
}

double sd_stim_value(const sd_stim_t *s, unsigned i, double t) {
    if (i >= sh(s)->n_signals) return 0;
    const st_sig_t *g = sig_of(s, i);
    bool inside;
    return list_value(s, g->first, g->items, eff_time(s, t), 0.0, &inside);
}

static bool fault_active(const sd_fault_t *f, double t) {
    return t >= f->at_s && (f->duration_s < 0 || t < f->at_s + f->duration_s);
}

int sd_stim_step(sd_stim_t *s, double t, sd_stim_event_t *ev, unsigned max) {
    const st_hdr_t *h = sh(s);
    unsigned n = 0;
    for (unsigned i = 0; i < h->n_signals && n < max; i++) {
        ev[n].kind = SD_EV_VALUE;
        ev[n].index = (uint8_t)i;
        ev[n].value = sd_stim_value(s, i, t);
        n++;
    }
    double te = eff_time(s, t);
    uint32_t now = 0;
    for (unsigned i = 0; i < h->n_faults; i++) {
        sd_fault_t f;
        memcpy(&f, s->prog + h->faults + i * sizeof(sd_fault_t), sizeof(f));
        if (fault_active(&f, te)) now |= 1u << i;
    }
    uint32_t was = s->stepped ? s->active : 0;
    for (unsigned i = 0; i < h->n_faults && n < max; i++) {
        uint32_t b = 1u << i;
        if ((now & b) == (was & b)) continue;
        ev[n].kind = (now & b) ? SD_EV_FAULT_ON : SD_EV_FAULT_OFF;
        ev[n].index = (uint8_t)i;
        ev[n].value = 0;
        n++;
    }
    s->active = now;
    s->stepped = true;
    s->t_last = t;
    return (int)n;
}
