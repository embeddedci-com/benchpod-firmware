/*
 * test_sensor_solve.c — the sensor definition solver (solve() in src/sensor_def_vm.c).
 *
 * solve() finds the raw register code whose forward formula gives a wanted value.  The firmware searches with
 * sd_solve_fast (secant steps, then a replay of the bisection's path) and falls back to the plain bisection.
 * The answer must be exactly the bisection's.  This test keeps the original bisection below as the reference
 * and compares:
 *   1. synthetic formulas (linear, cubic, exponential, reciprocal, quantized with plateaus, steps; rising and
 *      falling; targets inside, on a plateau, exact, outside the range) over many ranges, and
 *   2. every sensor definition in fixtures/sensor_lib, through the whole engine (the VM is built with
 *      SD_SOLVE_TEST_HOOK, which can run the reference in place of the fast search): same register images,
 *      data-ready rates, analog outputs and UART text over parameter sweeps.
 * It also counts formula evaluations, old against new: per solve(), and for a stimulus that moves a little every
 * tick, which is how the pod uses it (each search starts from where the last one ended, see sd_solve_fast).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sensor_def.h"
#include "sensor_def_int.h"

extern int sd_solve_mode;
extern unsigned long sd_solve_evals, sd_solve_calls;
extern unsigned long sd_solve_evals_by[16], sd_solve_calls_by[16];

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static uint64_t rng = 88172645463325252ull;
static uint64_t xr(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng; }
static double unit(void) { return (double)(xr() >> 11) / 9007199254740992.0; }

/* The reference: the bisection as it was before the fast search (kept verbatim). */
int sd_solve_ref(sd_solve_ev_t ev, void *ctx, int64_t lo, int64_t hi, double target, int64_t *out) {
    double flo, fhi;
    int rc = ev(ctx, lo, &flo);
    if (!rc) rc = ev(ctx, hi, &fhi);
    if (rc) return rc;
    bool rising = !(flo > fhi);
    double vlo = flo, vhi = fhi;
    int64_t best = lo;
    double best_err = sd_inf();
    for (unsigned it = 0; lo <= hi && it < SD_SOLVE_MAX_ITER; it++) {
        int64_t mid = lo + (hi - lo) / 2;
        double v;
        rc = ev(ctx, mid, &v);
        if (rc) return rc;
        if (!(v == v) || v == sd_inf() || v == -sd_inf()) { hi = mid - 1; continue; }
        if ((vlo == vlo && vhi == vhi) && fabs(vlo) != sd_inf() && fabs(vhi) != sd_inf() &&
            (rising ? (v < vlo || v > vhi) : (v > vlo || v < vhi)))
            return SD_SOLVE_NOMONO;
        double e = fabs(v - target);
        if (e < best_err) { best_err = e; best = mid; }
        if (v == target) break;
        if (rising ? v < target : v > target) { lo = mid + 1; vlo = v; }
        else { hi = mid - 1; vhi = v; }
    }
    *out = best;
    return 0;
}

/* ---- 1. synthetic formulas ---- */
typedef struct { int kind; bool fall; double a, b, q; int64_t lo; } fn_t;
static unsigned long n_ev;
static int fn_ev(void *p, int64_t x, double *out) {
    const fn_t *f = p;
    double t = (double)(x - f->lo), v;
    n_ev++;
    switch (f->kind) {
    case 0: v = f->a * t + f->b; break;
    case 1: v = f->a * t * t * t + f->b * t; break;
    case 2: v = f->a * exp(t * f->q); break;
    case 3: v = f->a / (t + f->q); break;
    case 4: v = floor((f->a * t + f->b) / f->q) * f->q; break;
    case 5: v = floor(t / f->q); break;
    case 6: v = floor(t * t / f->q) + t; break;
    case 7: v = f->a * sqrt(t) + floor(t / f->q); break;
    case 8: v = f->a * sin(t * f->q) + t * f->b; break;          /* not monotonic */
    default: v = f->a * (double)(((int64_t)t * 7919) % 101) + t * f->b; break;   /* not monotonic */
    }
    *out = f->fall ? -v : v;
    return 0;
}
static int64_t last_hint;
static double last_t, last_slope;
static int n_hint;
static int run_new(void *c, int64_t lo, int64_t hi, double t, int64_t *best) {
    int64_t guess = last_hint;
    if (n_hint && last_slope != 0) {
        double p = (double)last_hint + (t - last_t) / last_slope;
        if (p > (double)lo && p < (double)hi) guess = (int64_t)(p + 0.5);
    }
    int rc = sd_solve_fast(fn_ev, c, lo, hi, t, n_hint > 0, guess, last_slope, best);
    double chord = 0;
    if (rc) rc = sd_solve_bisect(fn_ev, c, lo, hi, t, best, &chord);
    if (!rc) {
        if (n_hint && *best != last_hint && t != last_t) chord = (t - last_t) / (double)(*best - last_hint);
        if (chord - chord == 0 && chord != 0 && (last_slope == 0 || *best != last_hint)) last_slope = chord;
        last_hint = *best; last_t = t; n_hint = 1;
    }
    return rc;
}
static int run_ref(void *c, int64_t lo, int64_t hi, double t, int64_t *best) {
    return sd_solve_ref(fn_ev, c, lo, hi, t, best);
}

#ifndef SYN_ITERS
#define SYN_ITERS 80000u   /* formulas; five targets each */
#endif
static void synthetic(void) {
    static const int64_t spans[] = { 0, 1, 7, 31, 32, 33, 100, 4095, 0xFFFF, 0xFFFFF, 1000000, 1ll << 30, 1ll << 40 };
    unsigned long cases[2] = { 0, 0 }, bad[2] = { 0, 0 }, ev_new[2] = { 0, 0 }, ev_ref[2] = { 0, 0 };
    for (unsigned it = 0; it < SYN_ITERS; it++) {
        fn_t f;
        f.kind = (int)(xr() % 10);
        f.fall = xr() & 1;
        f.lo = (int64_t)(xr() % 3) == 0 ? -(int64_t)(xr() % 5000) : 0;
        int64_t span = spans[xr() % (sizeof spans / sizeof *spans)];
        if (xr() % 4 == 0) span += (int64_t)(xr() % 1000);
        int64_t lo = f.lo + (xr() % 4 == 0 ? (int64_t)(xr() % 100) : 0), hi = lo + span;
        double s = (double)span + 1;
        f.a = (0.1 + unit() * 10) / s * (xr() % 3 ? 1000.0 : 1.0);
        f.b = (xr() & 1) ? 0 : unit() * 3;
        f.q = 1;
        switch (f.kind) {
        case 2: f.q = 20.0 / s; f.a = 0.01 + unit(); break;
        case 3: f.q = 1 + unit() * s; f.a = 1e3 * (1 + unit()); break;
        case 4: f.q = (double)(1 + xr() % 40) * (xr() & 1 ? 0.01 : 1.0); f.a = (0.5 + unit() * 5000) / s * 100; break;
        case 5: f.q = (double)(1 + xr() % ((uint64_t)s / 4 + 1)); break;
        case 6: f.q = (double)(1 + xr() % 100000); break;
        case 7: f.q = (double)(1 + xr() % ((uint64_t)s / 3 + 1)); break;
        case 8: f.q = 0.0001 + unit() * 0.01; f.b = unit(); break;
        case 9: f.a = 1 + unit() * 50; f.b = unit() * 0.3; break;
        default: break;
        }
        bool mono = f.kind < 8;
        double flo, fhi, tg;
        fn_ev(&f, lo, &flo); fn_ev(&f, hi, &fhi);
        double mn = fmin(flo, fhi), mx = fmax(flo, fhi), w = mx - mn;
        n_hint = 0; last_slope = 0;
        double prev = 0;
        for (unsigned j = 0; j < 5; j++) {   /* several targets for one formula, so the searches have hints to use */
        if (j > 0 && xr() % 4 != 0) tg = prev + (xr() % 3 ? (unit() - 0.5) * w * 0.02 : 0.0);   /* a little on from the last */
        else
        switch (xr() % 8) {
        case 0: { int64_t x = lo + (int64_t)(unit() * s); fn_ev(&f, x, &tg); break; }                  /* exact value */
        case 1: { int64_t x = lo + (int64_t)(unit() * s); fn_ev(&f, x, &tg); tg = nextafter(tg, INFINITY); break; }
        case 2: tg = mn - unit() * w * 0.2 - (xr() & 1); break;                                       /* below range */
        case 3: tg = mx + unit() * w * 0.2 + (xr() & 1); break;                                       /* above range */
        case 4: tg = (xr() & 1) ? flo : fhi; break;                                                   /* an end point */
        case 5: { int64_t x = lo + (int64_t)(unit() * s); fn_ev(&f, x, &tg); tg += (unit() - 0.5) * w / s; break; }
        default: tg = mn + unit() * w; break;
        }
        prev = tg;
        int64_t br, bn;
        int rr = run_ref(&f, lo, hi, tg, &br);
        unsigned long e0 = n_ev;
        int rn = run_new(&f, lo, hi, tg, &bn);
        unsigned long e1 = n_ev - e0;
        e0 = n_ev; run_ref(&f, lo, hi, tg, &br); unsigned long e2 = n_ev - e0;
        cases[mono]++; ev_new[mono] += e1; ev_ref[mono] += e2;
        if (rr != rn || (!rr && br != bn)) {
            bad[mono]++;
            if (mono && bad[mono] < 6)
                printf("  mismatch kind %d fall %d lo %lld hi %lld target %.17g: ref %d/%lld new %d/%lld\n", f.kind, f.fall,
                       (long long)lo, (long long)hi, tg, rr, (long long)br, rn, (long long)bn);
        }
        }
    }
    printf("  synthetic monotonic: %lu cases, %lu mismatches, evaluations per solve %.1f new, %.1f reference\n",
           cases[1], bad[1], (double)ev_new[1] / (double)cases[1], (double)ev_ref[1] / (double)cases[1]);
    printf("  synthetic not monotonic (not required to match): %lu cases, %lu differ\n", cases[0], bad[0]);
    CHECK(bad[1] == 0, "the fast search differs from the bisection");
}

/* ---- 2. every library definition through the whole engine ---- */
static _Alignas(8) uint8_t g_work[SD_COMPILE_WORK];
typedef struct { _Alignas(8) uint8_t prog[SD_PROG_MAX]; size_t len; sd_inst_t in; uint8_t live[SD_REGIMAGE]; } sim_t;
typedef struct { unsigned char b[SD_REGIMAGE + 2200]; size_t n; } out_t;

static void put(out_t *o, const void *p, size_t n) { if (o->n + n <= sizeof o->b) { memcpy(o->b + o->n, p, n); o->n += n; } }
static void outputs(sim_t *s, int64_t t, out_t *o) {
    sd_kind_t k = sd_kind(&s->in);
    o->n = 0;
    if (k == SD_KIND_I2C || k == SD_KIND_SPI) {
        uint8_t img[SD_REGIMAGE]; sd_img_result_t r;
        sd_set_time_ms(&s->in, t);
        int rc = sd_regs_rebuild(&s->in, s->live, img, &r);
        int ec = sd_last_error(&s->in)->code;
        put(o, &rc, sizeof rc); put(o, &ec, sizeof ec);
        if (!rc) memcpy(s->live, img, SD_REGIMAGE);
        put(o, s->live, SD_REGIMAGE);
        double hz = 0; bool en = false;
        if (sd_drdy_eval(&s->in, s->live, &hz, &en) == SD_OK) { put(o, &hz, sizeof hz); put(o, &en, 1); }
    } else if (k == SD_KIND_ANALOG) {
        double v = 0, v0 = 0; int rc = sd_analog_eval(&s->in, 1.234, &v); int rc0 = sd_analog_eval(&s->in, 0.0, &v0);
        put(o, &rc, sizeof rc); put(o, &v, sizeof v); put(o, &rc0, sizeof rc0); put(o, &v0, sizeof v0);
    } else if (k == SD_KIND_UART) {
        char b[2048]; size_t n = 0; int64_t at = 0;
        sd_set_time_ms(&s->in, t);
        int rc = sd_uart_epoch(&s->in, b, sizeof b, &n, &at);
        put(o, &rc, sizeof rc); put(o, &at, sizeof at); put(o, b, n < 2048 ? n : 2048);
    }
}

static unsigned long lib_evals[2], lib_calls[2];
static unsigned long by_evals[16][2], by_calls[16][2];   /* per formula (function number in the definition) */
static unsigned long cat_evals[4][2], cat_calls[4][2];   /* edge values, in-range sweep, random, slow ramp */
static const char *const cat_name[4] = { "edge values", "in-range sweep", "random combinations", "slow ramp (ticks)" };
static void library(const char *name) {
    char path[256];
    snprintf(path, sizeof path, "fixtures/sensor_lib/%s.json", name);
    FILE *fp = fopen(path, "rb");
    if (!fp) { printf("FAIL: cannot open %s\n", path); fails++; return; }
    static char js[SD_JSON_MAX];
    size_t jn = fread(js, 1, sizeof js, fp);
    fclose(fp);
    static sim_t sim[2];
    sd_err_t e;
    for (int m = 0; m < 2; m++) {
        if (sd_compile(js, jn, sim[m].prog, sizeof sim[m].prog, g_work, sizeof g_work, &sim[m].len, &e) ||
            sd_inst_init(&sim[m].in, sim[m].prog, sim[m].len, &e)) { printf("FAIL: %s does not compile: %s\n", name, e.msg); fails++; return; }
        memset(sim[m].live, 0, sizeof sim[m].live);
    }
    sd_kind_t k = sd_kind(&sim[0].in);
    if (k == SD_KIND_I2C || k == SD_KIND_SPI) {
        sd_img_result_t r;
        for (int m = 0; m < 2; m++) { sd_solve_mode = m ? 2 : 0; sd_regs_power_on(&sim[m].in, sim[m].live, &r); }
        CHECK(!memcmp(sim[0].live, sim[1].live, SD_REGIMAGE), "%s: power-on images differ", name);
    }
    unsigned np = sd_n_params(&sim[0].in);
    unsigned long steps = 0, diff = 0;
    int64_t t = 0;
    /* one sweep step: set the same parameter values in both, rebuild, compare */
#define STEP(cat, pset) do { \
        out_t o[2]; \
        for (int m = 0; m < 2; m++) { \
            sim_t *s_ = &sim[m]; sd_solve_mode = m ? 2 : 0; unsigned long e_ = sd_solve_evals, c_ = sd_solve_calls, eb_[16], cb_[16]; \
            memcpy(eb_, sd_solve_evals_by, sizeof eb_); memcpy(cb_, sd_solve_calls_by, sizeof cb_); \
            pset; outputs(s_, t, &o[m]); lib_evals[m] += sd_solve_evals - e_; lib_calls[m] += sd_solve_calls - c_; \
            for (int q_ = 0; q_ < 16; q_++) if (cat == 3) { by_evals[q_][m] += sd_solve_evals_by[q_] - eb_[q_]; by_calls[q_][m] += sd_solve_calls_by[q_] - cb_[q_]; } \
            cat_evals[cat][m] += sd_solve_evals - e_; cat_calls[cat][m] += sd_solve_calls - c_; } \
        steps++; \
        if (o[0].n != o[1].n || memcmp(o[0].b, o[1].b, o[0].n)) { if (!diff++) printf("  %s: first difference at step %lu\n", name, steps); } \
    } while (0)
    for (unsigned p = 0; p < np; p++) {
        sd_param_info_t pi; sd_param_info(&sim[0].in, p, &pi);
        double lo = pi.min, hi = pi.max, span = hi - lo;
        double v[24]; unsigned nv = 0;
        v[nv++] = lo; v[nv++] = hi; v[nv++] = lo - 1; v[nv++] = hi + 1; v[nv++] = lo - span; v[nv++] = hi + span;
        v[nv++] = nextafter(lo, hi); v[nv++] = nextafter(hi, lo); v[nv++] = NAN; v[nv++] = INFINITY; v[nv++] = -INFINITY;
        v[nv++] = 0; v[nv++] = -0.0; v[nv++] = 1e300; v[nv++] = -1e300; v[nv++] = 5e-324; v[nv++] = 0.5; v[nv++] = -0.5;
        for (unsigned c = 0; c < 2; c++) for (unsigned i = 0; i < nv; i++) { t += 7; STEP(0, sd_set_param(&s_->in, p, v[i], c == 1)); }
        for (unsigned i = 0; i <= 400; i++) {   /* uniform, plus a fraction off the grid */
            double x = lo + span * i / 400.0 + (i & 1 ? span * 1e-7 : 0);
            t += 13; STEP(1, sd_set_param(&s_->in, p, x, true));
        }
    }
    for (unsigned it = 0; it < 600; it++) {   /* random combinations, also outside the range */
        double xs[SD_MAX_PARAMS]; bool cl[SD_MAX_PARAMS];
        for (unsigned p = 0; p < np; p++) {
            sd_param_info_t pi; sd_param_info(&sim[0].in, p, &pi);
            double x = pi.min + (pi.max - pi.min) * (unit() * 1.2 - 0.1);
            if ((xr() & 7) == 0) x = floor(x);
            xs[p] = x; cl[p] = (xr() & 3) != 0;
        }
        t += (int64_t)(xr() % 2000);
        STEP(2, for (unsigned p = 0; p < np; p++) sd_set_param(&s_->in, p, xs[p], cl[p]));
    }
    /* a stimulus ramp, as the pod ticks it: every parameter moves a little each tick */
    for (unsigned it = 0; it < 1500; it++) {
        double xs[SD_MAX_PARAMS];
        for (unsigned p = 0; p < np; p++) {
            sd_param_info_t pi; sd_param_info(&sim[0].in, p, &pi);
            xs[p] = pi.min + (pi.max - pi.min) * (0.2 + 0.5 * (double)it / 1500.0 + 0.003 * (double)p);
        }
        t += 10;
        STEP(3, for (unsigned p = 0; p < np; p++) sd_set_param(&s_->in, p, xs[p], true));
    }
#undef STEP
    sd_solve_mode = 0;
    CHECK(diff == 0, "%s: %lu of %lu steps differ between the fast search and the bisection", name, diff, steps);
    printf("  %-18s %5lu steps, %lu differ", name, steps, diff);
    printf("\n");
}

int main(void) {
    printf("synthetic formulas\n");
    synthetic();
    printf("library definitions (evaluations per solve())\n");
    static const char *const names[] = { "bme280", "bmp280", "gps_nmea", "ina219", "lis3dh", "lis3dh_fifo", "mhz19b", "mpu6050",
                                         "ntc_10k_divider", "pressure_4_20ma", "scd4x", "sht3x", "sht4x", "tmp117" };
    for (unsigned i = 0; i < sizeof names / sizeof *names; i++) {
        unsigned long e[2] = { lib_evals[0], lib_evals[1] }, c[2] = { lib_calls[0], lib_calls[1] };
        library(names[i]);
        if (lib_calls[0] != c[0])
            for (int q = 0; q < 16; q++) if (by_calls[q][0])
                printf("    slow ramp, formula %d: %lu solves, %.2f evaluations new, %.2f bisection\n", q, by_calls[q][0],
                       (double)by_evals[q][0] / (double)by_calls[q][0], (double)by_evals[q][1] / (double)by_calls[q][1]);
        memset(by_evals, 0, sizeof by_evals); memset(by_calls, 0, sizeof by_calls);
        if (lib_calls[0] != c[0])
            printf("    solve() calls %lu: evaluations per call %.2f new, %.2f bisection\n", lib_calls[0] - c[0],
                   (double)(lib_evals[0] - e[0]) / (double)(lib_calls[0] - c[0]),
                   (double)(lib_evals[1] - e[1]) / (double)(lib_calls[1] - c[1]));
    }
    CHECK(lib_calls[0] > 1000 && lib_calls[0] == lib_calls[1], "solve() calls differ: %lu / %lu", lib_calls[0], lib_calls[1]);
    double nw = (double)lib_evals[0] / (double)lib_calls[0], rf = (double)lib_evals[1] / (double)lib_calls[1];
    printf("  all: %.2f evaluations per solve() new, %.2f bisection (%.1fx fewer)\n", nw, rf, rf / nw);
    for (int k = 0; k < 4; k++)
        if (cat_calls[k][0])
            printf("  %-20s %.2f evaluations per solve() new, %.2f bisection (%lu solves)\n", cat_name[k],
                   (double)cat_evals[k][0] / (double)cat_calls[k][0], (double)cat_evals[k][1] / (double)cat_calls[k][1], cat_calls[k][0]);
    CHECK(nw * 2.4 < rf, "the fast search saves too little: %.2f against %.2f", nw, rf);
    /* what the pod does: a stimulus moving a little every tick */
    double rn = (double)cat_evals[3][0] / (double)cat_calls[3][0], rr = (double)cat_evals[3][1] / (double)cat_calls[3][1];
    CHECK(rn * 2.8 < rr, "slow ramp: %.2f evaluations against %.2f", rn, rr);
    if (fails) { printf("test_sensor_solve: %d FAILED\n", fails); return 1; }
    printf("test_sensor_solve: all passed\n");
    return 0;
}
