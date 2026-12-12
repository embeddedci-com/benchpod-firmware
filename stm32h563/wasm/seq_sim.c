/* seq_sim.c: a simulated pod for the sequence executor (../src/seq_run.c). seq_simulate (seq_wasm.c) prepares a
 * program with the hooks below and runs it with seq_run_sync: the same executor the pod runs, on a virtual clock,
 * against a scripted world instead of the hardware.
 *
 * The clock: every read of the counter moves it on by a fraction of a microsecond (so a spin loop ends), the
 * wake timer jumps to its time, an idle takes 1 ms, and each command costs what the table below says (a frame
 * the cost model of seq_split.c). Nothing else takes time.
 *
 * The world (the stimulus text, one line each, fields separated by blanks, times in seconds from t0):
 *   P <la> [t:v ...]      an LA pin's level over time; a pin the program drives reads what it drives
 *   A <name> [t:v ...]    an ADC source's voltage over time ("ext", "cal1", ...)
 *   U                     UART input is scripted (possibly with nothing in it)
 *   u <t> <hex|->         bytes the soft UART receives at t
 *   C                     CAN input is scripted
 *   c <t> <id> <ext> <hex|->   a frame received at t
 *   R <builtin> <json>    the data of one call of a command that replies; the calls take them in order, the
 *                         last repeats
 * A series holds each value from its time to the next point and is 0 before the first.
 *
 * The FPGA (strobe_apply.v: the apply pulse and the edge latch) is a fake with a 24 MHz counter that runs at exactly
 * its nominal rate against the sequence clock (no drift), so hard steps and waits keep the executor's own
 * arithmetic. A frame's effect on the world is its request's (the JSON of the step it belongs to), applied when
 * the frame is written.
 *
 * Not modeled: gate and handler refusals (every command succeeds), the capture, trigger_out and mark_steps, I2C
 * and CAN writes as frames (they run through their handlers, best effort), sensors and stimuli. A program that
 * uses one of the last gets the pod's refusal for a missing hook from prepare. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sd_wasm.h"
#include "seq_sim.h"
#include "seq_builtins.h"
#include "seq_split.h"
#include "bp_json.h"

#define TICKS_PER_US   (SEQ_TICKS_PER_S / 1000000u)
#define CLOCK_STEP     25u                       /* ticks (100 ns) a counter read advances the clock */
#define IDLE_TICKS     (TICKS_PER_US * 1000u)    /* an idle: the worker's 1 ms tick */
#define WAKE_LATENCY   (TICKS_PER_US * 10u)      /* the wake timer: the IRQ and the switch */
#define MAX_CLOCK_READS 100000000ull             /* a program that never ends (a loop with no sleep) */

/* ---- the scripted world ---- */
#define MAX_SERIES  48u
#define MAX_POINTS  16384u
#define MAX_REPLIES 64u
#define MAX_UART_EV 512u
#define MAX_CAN_EV  512u
#define POOL_BYTES  16384u

typedef struct { int8_t la; char name[24]; uint32_t at, n; } series_t;
typedef struct { uint64_t t; double v; } point_t;
typedef struct { uint64_t t; uint32_t off, len, used; } uev_t;
typedef struct { uint64_t t; uint32_t id; uint8_t ext, len; uint32_t off; } cev_t;
typedef struct { char builtin[24]; uint32_t off; uint32_t calls; } reply_t;

static struct {
    series_t ser[MAX_SERIES]; unsigned nser;
    point_t  pts[MAX_POINTS]; unsigned npts;
    uev_t    uev[MAX_UART_EV]; unsigned nuev; bool has_uart;
    cev_t    cev[MAX_CAN_EV];  unsigned ncev; bool has_can;
    reply_t  rep[MAX_REPLIES]; unsigned nrep;
    uint8_t  pool[POOL_BYTES]; uint32_t pool_n;
} W;

/* ---- the run's state ---- */
static uint64_t g_clock;
static uint64_t g_reads;
static const seq_run_t *g_run;
static char g_wiring[512];
static seqsim_err_t g_err;
static bool g_stop;
static int8_t g_driven[16];          /* 1..14: -1 released, else the level the program drives */
static uint64_t g_world0;            /* the clock at world time 0 (start_on runs); else the body's t0 */
static bool g_world0_set;

char *seqsim_wiring_buf(size_t *cap) { *cap = sizeof(g_wiring); return g_wiring; }
const seqsim_err_t *seqsim_error(void) { return &g_err; }
void seqsim_bind(const seq_run_t *r) { g_run = r; }

/* ---- reading the world's text ---- */
/* a stimulus time is a finite number of seconds, up to a million */
static bool time_ok(double t) { return t == t && t >= -1e6 && t <= 1e6; }
/* (a NaN, or a time past a million seconds, must not reach the double to integer conversion: undefined in C) */
static uint64_t to_ticks(double t)
{
    if (!(t > 0)) return 0;
    if (t > 1e6) t = 1e6;
    return (uint64_t)(t * (double)SEQ_TICKS_PER_S + 0.5);
}

static const char *skip_blanks(const char *p, const char *end) { while (p < end && (*p == ' ' || *p == '\t' || *p == '\r')) p++; return p; }
static const char *tok_end(const char *p, const char *end) { while (p < end && *p != ' ' && *p != '\t' && *p != '\r') p++; return p; }

static int hexval(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

/* hex (or "-") into the pool; the offset and length, -1 malformed or full */
static int put_hex(const char *p, const char *e, uint32_t *off, uint32_t *len)
{
    *off = W.pool_n; *len = 0;
    if (e - p == 1 && *p == '-') return 0;
    if ((e - p) & 1) return -1;
    while (p < e) {
        const int a = hexval(p[0]), b = hexval(p[1]);
        if (a < 0 || b < 0 || W.pool_n >= POOL_BYTES) return -1;
        W.pool[W.pool_n++] = (uint8_t)(a << 4 | b);
        (*len)++;
        p += 2;
    }
    return 0;
}

/* (the WASM build's snprintf has no "%.*s") */
static void copy_name(char *dst, size_t cap, const char *src, size_t n)
{
    if (n >= cap) n = cap - 1u;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static int load_series(const char *p, const char *end, int la, const char *name, size_t nl, char *msg, size_t cap)
{
    if (W.nser >= MAX_SERIES) { snprintf(msg, cap, "too many inputs"); return -1; }
    series_t *s = &W.ser[W.nser++];
    s->la = (int8_t)la;
    copy_name(s->name, sizeof(s->name), name, nl);
    s->at = W.npts; s->n = 0;
    uint64_t last = 0;
    for (;;) {
        p = skip_blanks(p, end);
        if (p >= end) break;
        const char *q = tok_end(p, end);
        char t[48];
        const size_t n = (size_t)(q - p) < sizeof(t) - 1u ? (size_t)(q - p) : sizeof(t) - 1u;
        memcpy(t, p, n); t[n] = '\0';
        char *colon = strchr(t, ':');
        if (!colon || W.npts >= MAX_POINTS) { snprintf(msg, cap, "a malformed input point"); return -1; }
        *colon = '\0';
        char *te, *ve;
        const double secs = strtod(t, &te), val = strtod(colon + 1, &ve);
        if (te == t || *te || ve == colon + 1 || *ve || !time_ok(secs) || val != val || val > 1e300 || val < -1e300) { snprintf(msg, cap, "a malformed input point"); return -1; }
        point_t *pt = &W.pts[W.npts++];
        pt->t = to_ticks(secs);
        pt->v = val;
        if (s->n && pt->t < last) { snprintf(msg, cap, "input points are not in time order"); return -1; }
        last = pt->t;
        s->n++;
        p = q;
    }
    return 0;
}

int seqsim_load(const char *stim, size_t n, char *msg, size_t cap)
{
    memset(&W, 0, sizeof(W));
    memset(&g_err, 0, sizeof(g_err));
    g_err.step = -1;
    msg[0] = '\0';
    const char *p = stim, *end = stim + n;
    while (p < end) {
        const char *le = memchr(p, '\n', (size_t)(end - p));
        if (!le) le = end;
        const char *q = skip_blanks(p, le);
        if (q < le) {
            const char kind = *q++;
            q = skip_blanks(q, le);
            const char *a = q, *ae = tok_end(q, le);
            if (kind == 'P') {
                const int la = (int)strtol(a, NULL, 10);
                if (la < 1 || la > 14) { snprintf(msg, cap, "a pin is LA1 to LA14"); return -1; }
                if (load_series(ae, le, la, "", 0, msg, cap) != 0) return -1;
            } else if (kind == 'A') {
                if (a == ae) { snprintf(msg, cap, "a source needs a name"); return -1; }
                if (load_series(ae, le, 0, a, (size_t)(ae - a), msg, cap) != 0) return -1;
            } else if (kind == 'U') W.has_uart = true;
            else if (kind == 'C') W.has_can = true;
            else if (kind == 'u') {
                const char *h = skip_blanks(ae, le), *he = tok_end(h, le);
                uint32_t off, len;
                if (W.nuev >= MAX_UART_EV || put_hex(h, he, &off, &len) != 0) { snprintf(msg, cap, "a malformed uart input"); return -1; }
                char *ue;
                const double us = strtod(a, &ue);
                if (ue != ae || !time_ok(us)) { snprintf(msg, cap, "a malformed uart input"); return -1; }
                W.uev[W.nuev++] = (uev_t){ to_ticks(us), off, len, 0 };
                W.has_uart = true;
            } else if (kind == 'c') {
                const char *b = skip_blanks(ae, le), *be = tok_end(b, le);
                const char *c = skip_blanks(be, le), *ce = tok_end(c, le);
                const char *h = skip_blanks(ce, le), *he = tok_end(h, le);
                uint32_t off, len;
                if (W.ncev >= MAX_CAN_EV || put_hex(h, he, &off, &len) != 0 || len > 64u) { snprintf(msg, cap, "a malformed can input"); return -1; }
                char *e1, *e2, *e3;
                const double ct = strtod(a, &e1);
                const unsigned long cid = strtoul(b, &e2, 10);
                const long cext = strtol(c, &e3, 10);
                if (e1 != ae || e2 != be || e3 != ce || !time_ok(ct) || cid > 0x1FFFFFFFul) { snprintf(msg, cap, "a malformed can input"); return -1; }
                W.cev[W.ncev++] = (cev_t){ to_ticks(ct), (uint32_t)cid, (uint8_t)(cext != 0), (uint8_t)len, off };
                W.has_can = true;
            } else if (kind == 'R') {
                const char *j = skip_blanks(ae, le);
                const size_t jl = (size_t)(le - j);
                if (W.nrep >= MAX_REPLIES || W.pool_n + jl + 1u > POOL_BYTES) { snprintf(msg, cap, "too many replies"); return -1; }
                reply_t *r = &W.rep[W.nrep++];
                copy_name(r->builtin, sizeof(r->builtin), a, (size_t)(ae - a));
                r->off = W.pool_n;
                memcpy(W.pool + W.pool_n, j, jl);
                W.pool[W.pool_n + jl] = '\0';
                W.pool_n += (uint32_t)jl + 1u;
            } else { snprintf(msg, cap, "unknown input line '%c'", kind); return -1; }
        }
        p = le + 1;
    }
    /* the UART bytes in time order: several due between two polls come out in that order (a stable insertion sort) */
    for (unsigned i = 1; i < W.nuev; i++) {
        const uev_t e = W.uev[i];
        unsigned j = i;
        while (j > 0 && W.uev[j - 1u].t > e.t) { W.uev[j] = W.uev[j - 1u]; j--; }
        W.uev[j] = e;
    }
    /* the frames in time order, so the poll can stop at the first one that is not due yet (a stable insertion sort) */
    for (unsigned i = 1; i < W.ncev; i++) {
        const cev_t e = W.cev[i];
        unsigned j = i;
        while (j > 0 && W.cev[j - 1u].t > e.t) { W.cev[j] = W.cev[j - 1u]; j--; }
        W.cev[j] = e;
    }
    g_clock = 0x10000u;
    g_reads = 0;
    g_run = NULL;
    g_stop = false;
    g_world0 = 0;
    g_world0_set = false;
    for (unsigned i = 0; i < 16u; i++) g_driven[i] = -1;
    g_wiring[0] = '\0';
    return 0;
}

static const series_t *pin_series(unsigned la)
{
    for (unsigned i = 0; i < W.nser; i++) if (W.ser[i].la == (int)la) return &W.ser[i];
    return NULL;
}
static const series_t *src_series(const char *name)
{
    for (unsigned i = 0; i < W.nser; i++) if (!W.ser[i].la && !strcmp(W.ser[i].name, name)) return &W.ser[i];
    char alias[24];
    if (g_wiring[0] && bp_json_get(g_wiring, name, alias, sizeof(alias)) && alias[0])
        for (unsigned i = 0; i < W.nser; i++) if (!W.ser[i].la && !strcmp(W.ser[i].name, alias)) return &W.ser[i];
    return NULL;
}

/* the value at world time t (ticks): the last point at or before it, 0 before the first */
static double ser_value(const series_t *s, uint64_t t)
{
    unsigned lo = 0, hi = s->n;
    while (lo < hi) {
        const unsigned mid = (lo + hi) / 2u;
        if (W.pts[s->at + mid].t <= t) lo = mid + 1u; else hi = mid;
    }
    return lo ? W.pts[s->at + lo - 1u].v : 0.0;
}

/* world time zero on the executor's clock: t0 of the body, or (start_on) where the wait for t0 began */
static uint64_t world0(void)
{
    if (g_world0_set) return g_world0;
    if (g_run && g_run->phase >= 1u) return g_run->t0b;
    return 0;
}
static uint64_t world_now(void)
{
    if (!g_run || g_run->phase < 1u) return 0;
    const uint64_t w = world0();
    return g_clock > w ? g_clock - w : 0;
}

/* ---- errors: an input the program needs and the script lacks ---- */
static void fail_input(int kind, const char *name, int step)
{
    if (g_err.kind) return;
    g_err.kind = kind;
    snprintf(g_err.name, sizeof(g_err.name), "%s", name);
    g_err.step = step;
    g_err.line = g_run && step >= 0 && (unsigned)step < g_run->nsteps ? g_run->steps[step].line : 0u;
    g_stop = true;
}

/* ---- the world's answers to a request ---- */
static int find_step_of_frame(const seq_frame_t *f)
{
    if (!g_run || !g_run->pool) return -1;
    const char *c = (const char *)f;
    if (c < g_run->pool || c >= g_run->pool + g_run->pool_len) return -1;
    const uint16_t off = (uint16_t)(c - g_run->pool);
    for (unsigned i = 0; i < g_run->nsteps; i++)
        if (g_run->steps[i].frame == off && g_run->steps[i].kind == SQ_K_CALL) return (int)i;
    return -1;
}

static unsigned levels_now(int step, int *missing)
{
    unsigned lv = 0;
    const uint64_t wt = world_now();
    const int readpin = step >= 0 ? g_run->steps[step].pin : 0;
    for (unsigned la = 1; la <= 14u; la++) {
        int v;
        if (g_driven[la] >= 0) v = g_driven[la];
        else {
            const series_t *s = pin_series(la);
            if (s) v = ser_value(s, wt) != 0.0;
            else { v = 0; if ((int)la == readpin) *missing = (int)la; }
        }
        if (v) lv |= 1u << (la - 1u);
    }
    return lv;
}

static const char *reply_for(const char *builtin)
{
    unsigned first = W.nrep, n = 0;
    for (unsigned i = 0; i < W.nrep; i++) if (!strcmp(W.rep[i].builtin, builtin)) { if (first == W.nrep) first = i; n++; }
    if (!n) return "{}";
    reply_t *r = &W.rep[first];
    unsigned k = r->calls++;
    if (k >= n) k = n - 1u;
    for (unsigned i = first, seen = 0; i < W.nrep; i++)
        if (!strcmp(W.rep[i].builtin, builtin)) { if (seen == k) return (const char *)W.pool + W.rep[i].off; seen++; }
    return "{}";
}

/* One request against the world: its effect on the pins it drives and the reply it gets. `step` is the program's step
   (-1 unknown). Returns the number a value read would give (levels or mv). */
static double world_exec(const char *json, int step, char *reply, size_t cap)
{
    char cmd[24] = "", v[24], mode[16] = "";
    double value = 0;
    (void)bp_json_get(json, "cmd", cmd, sizeof(cmd));
    const bool is_step = step >= 0 && (unsigned)step < g_run->nsteps;
    if (!strcmp(cmd, "gpio")) {
        int la = 0;
        if (bp_json_get(json, "la", v, sizeof(v))) la = (int)strtol(v, NULL, 10);
        if (la >= 1 && la <= 14 && bp_json_get(json, "mode", mode, sizeof(mode))) {
            int lvl = -1;
            if (bp_json_get(json, "level", v, sizeof(v))) lvl = (int)strtol(v, NULL, 10) != 0;
            if (!strcmp(mode, "output")) g_driven[la] = (int8_t)(lvl < 0 ? 0 : lvl);
            else if (!strcmp(mode, "open_drain")) g_driven[la] = (int8_t)(lvl == 0 ? 0 : -1);
            else g_driven[la] = -1;
            snprintf(reply, cap, "{\"status\":\"ok\"}\n");
        } else {
            int missing = 0;
            const unsigned lv = levels_now(step, &missing);
            if (missing) { char nm[8]; snprintf(nm, sizeof(nm), "LA%d", missing); fail_input(SEQSIM_NO_PIN, nm, step); }
            value = (double)lv;
            snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"levels\":%u}}\n", lv);
        }
    } else if (!strcmp(cmd, "la_step")) {   /* a pulse train: the pin ends where it started, driven */
        int la = 0;
        if (bp_json_get(json, "la", v, sizeof(v))) la = (int)strtol(v, NULL, 10);
        if (la >= 1 && la <= 14 && g_driven[la] < 0) g_driven[la] = 0;
        snprintf(reply, cap, "{\"status\":\"ok\"}\n");
    } else if (!strcmp(cmd, "adc_read")) {
        char srcn[24] = "ext";
        (void)bp_json_get(json, "source", srcn, sizeof(srcn));
        const series_t *s = src_series(srcn);
        if (!s) fail_input(SEQSIM_NO_SOURCE, srcn, step);
        const double volts = s ? ser_value(s, world_now()) : 0.0;
        value = volts * 1000.0;
        snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"mv\":%.9g}}\n", value);
    } else if (is_step && g_run->steps[step].ret == SEQ_RET_REPLY) {
        snprintf(reply, cap, "{\"status\":\"ok\",\"data\":%s}\n", reply_for(k_seq_names[g_run->steps[step].bi].name));
    } else snprintf(reply, cap, "{\"status\":\"ok\"}\n");
    return value;
}

/* What a command takes on the pod, in microseconds (best-effort steps only: a frame has its own cost model).
   Figures from the bench where the pod's handlers were measured; the rest are round numbers. */
static uint32_t exec_cost_us(const char *json)
{
    char cmd[24] = "", v[24];
    (void)bp_json_get(json, "cmd", cmd, sizeof(cmd));
    if (!strcmp(cmd, "target_power")) return 300;     /* the power switch is on the I2C bus */
    if (!strcmp(cmd, "nrst")) {
        double ms = 0;
        if (bp_json_get(json, "pulse_ms", v, sizeof(v))) ms = strtod(v, NULL);
        return (uint32_t)(ms * 1000.0) + 100u;
    }
    if (!strcmp(cmd, "i2c_xfer")) return 250;
    if (!strcmp(cmd, "spi_xfer")) return 100;
    if (!strcmp(cmd, "adc_read")) return 200;
    if (!strcmp(cmd, "gpio")) return 30;
    return 50;
}

/* ---- the hooks ---- */
static void h_exec(void *c, const char *json, char *reply, size_t cap)
{
    (void)c;
    const int step = g_run && g_run->phase < SEQ_PH_DONE && g_run->next < g_run->nsteps ? (int)g_run->next : -1;
    (void)world_exec(json, step, reply, cap);
    g_clock += (uint64_t)exec_cost_us(json) * TICKS_PER_US;
}
static bool h_gate(void *c, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{
    (void)c; (void)verb; (void)json; (void)code; (void)cc; (void)why; (void)wc;
    return true;
}
static uint32_t h_ticks(void *c)
{
    (void)c;
    g_clock += CLOCK_STEP;
    if (++g_reads > MAX_CLOCK_READS) fail_input(SEQSIM_TOO_LONG, "", -1);
    return (uint32_t)g_clock;
}
static void h_idle(void *c) { (void)c; g_clock += IDLE_TICKS; }
static bool h_aborted(void *c) { (void)c; return g_stop; }
static void h_sleep_until(void *c, uint32_t at)
{
    (void)c;
    const int32_t d = (int32_t)(at - (uint32_t)g_clock);
    if (d > 0) g_clock += (uint64_t)d;
    g_clock += WAKE_LATENCY;
}
static int h_wire(void *c, const char *name, char *out, size_t cap)
{
    (void)c;
    return g_wiring[0] && bp_json_get(g_wiring, name, out, cap) && out[0] ? 0 : -1;
}
static void *h_alloc(size_t n) { void *p = sdw_alloc((uint32_t)n); if (p) memset(p, 0, n); return p; }
static void h_release(void *p) { sdw_free(p); }
static size_t h_result(void *c, const seq_run_t *r, char *out, size_t cap) { (void)c; return seq_result_json(r, out, cap); }

/* ---- split steps: the frames of the planner's static split, run against the world ---- */
#define MAX_FRAMES 256u
static struct { uint8_t len, plen, kind, flags; uint8_t b[SEQ_FRAME_MAX]; char json[200]; } g_fr[MAX_FRAMES];
static unsigned g_nfr;

static int h_split_prep(void *c, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t cc, char *why, size_t wc)
{
    (void)c; (void)sec; (void)t; (void)code; (void)cc; (void)why; (void)wc;
    if (f->kind != SEQ_FK_FPGA || !f->len) return SEQ_SPLIT_BEST;   /* I2C and CAN heads: their handlers, at the deadline */
    if (g_nfr < MAX_FRAMES && strlen(json) < sizeof(g_fr[0].json)) {
        g_fr[g_nfr].len = f->len; g_fr[g_nfr].plen = f->plen; g_fr[g_nfr].kind = f->kind; g_fr[g_nfr].flags = f->flags;
        memcpy(g_fr[g_nfr].b, f->b, (size_t)f->len + f->plen);
        memcpy(g_fr[g_nfr].json, json, strlen(json) + 1u);
        g_nfr++;
    }
    return SEQ_SPLIT_BOUNDED;
}

static const char *json_of_frame(const seq_frame_t *f, int *step)
{
    *step = find_step_of_frame(f);
    if (*step >= 0 && !g_run->steps[*step].dyn) return g_run->pool + g_run->steps[*step].req_off;
    for (unsigned i = 0; i < g_nfr; i++)
        if (g_fr[i].len == f->len && g_fr[i].plen == f->plen && g_fr[i].kind == f->kind && !memcmp(g_fr[i].b, f->b, (size_t)f->len + f->plen))
            return g_fr[i].json;
    return NULL;
}

/* the values of the frames written and not yet posted (a read's levels, an ADC's mv), oldest first */
static struct { const seq_frame_t *f; double v; } g_pend[64];
static unsigned g_npend;

static void latch_set(uint8_t cfg);
/* the FPGA's opcodes in a frame that matter here: STROBE_EDGE (0x48), the wait's latch written with the step before it */
static void frame_latch(const seq_frame_t *f)
{
    if (f->kind != SEQ_FK_FPGA) return;
    for (unsigned o = 0; o < f->len; o += 1u + f->b[o])
        if (f->b[o] >= 2u && f->b[o + 1u] == 0x48u) latch_set(f->b[o + 2u]);
}
static void apply_frame(const seq_frame_t *f, bool keep)
{
    frame_latch(f);
    int step;
    const char *json = json_of_frame(f, &step);
    char reply[96];
    double v = 0;
    if (json) v = world_exec(json, step, reply, sizeof(reply));
    if (keep && (f->flags & (SEQ_FF_VALUE | SEQ_FF_READ)) && g_npend < 64u) { g_pend[g_npend].f = f; g_pend[g_npend].v = v; g_npend++; }
}
static int h_split_exec(void *c, const seq_frame_t *f)
{
    (void)c;
    uint32_t lat, ex;
    seq_frame_cost(f, 0, &lat, &ex);
    apply_frame(f, true);
    g_clock += (uint64_t)ex * SEQ_TICKS_PER_S / 1000000000ull;
    return 0;
}
static int h_split_post(void *c, const seq_frame_t *f, double *v, char *why, size_t wc)
{
    (void)c; (void)why; (void)wc;
    for (unsigned i = 0; i < g_npend; i++)
        if (g_pend[i].f == f) {
            *v = g_pend[i].v;
            memmove(&g_pend[i], &g_pend[i + 1u], (g_npend - i - 1u) * sizeof(g_pend[0]));
            g_npend--;
            return 0;
        }
    *v = 0;
    return 0;
}
static int h_split_pre(void *c, const seq_frame_t *f, bool undo) { (void)c; (void)f; if (!undo) g_clock += TICKS_PER_US * 23u; return 0; }

/* ---- the FPGA: a 24 MHz counter on the sequence clock, the apply pulse and the edge latch ---- */
static uint32_t fpga_at(uint64_t tick) { return (uint32_t)((tick * 12u) / 125u) & 0xFFFFu; }   /* 24 MHz / 250 MHz = 0.096 */
static bool h_hard_avail(void *c) { (void)c; return true; }
static const seq_frame_t *g_armed;
static uint8_t g_hcount, g_hflags;
static uint32_t g_ts_apply;
static uint64_t g_fire;
static uint8_t g_ecfg;
static bool g_ehit;
static uint64_t g_edge_at;

static void edge_check(void)
{
    if (g_ecfg && !g_ehit && g_edge_at && g_edge_at <= g_clock) { g_ehit = true; g_ts_apply = (fpga_at(g_edge_at) + 2u) & 0xFFFFu; }
}
static int wait_step_index(void)
{
    if (!g_run) return -1;
    for (unsigned i = g_run->next; i < g_run->nsteps && i < g_run->next + 3u; i++) if (g_run->steps[i].xf & SEQ_XF_WAIT) return (int)i;
    return g_run->next < g_run->nsteps ? (int)g_run->next : -1;
}
static void latch_set(uint8_t cfg)
{
    g_ecfg = cfg; g_ehit = false; g_edge_at = 0;
    if (!cfg) return;
    const unsigned la = (cfg & 0x0Fu) + 1u, kind = (cfg >> 4) & 3u;
    if (g_run && g_run->phase == 1u && g_run->start_la > 0 && !g_world0_set) { g_world0 = g_clock; g_world0_set = true; }
    const series_t *s = pin_series(la);
    if (!s) { char nm[8]; snprintf(nm, sizeof(nm), "LA%u", la); fail_input(SEQSIM_NO_EDGE_PIN, nm, wait_step_index()); return; }
    const uint64_t w0 = world0();
    for (unsigned k = 0; k < s->n; k++) {
        const point_t *pt = &W.pts[s->at + k];
        const uint64_t at = w0 + pt->t;
        if (at < g_clock) continue;
        const bool before = k ? W.pts[s->at + k - 1u].v != 0.0 : false, now = pt->v != 0.0;
        if ((kind == 1u && now && !before) || (kind == 2u && before && !now) || (kind == 3u && now != before)) { g_edge_at = at; break; }
    }
}
static int h_hard_edge(void *c, uint8_t cfg) { (void)c; g_clock += 1000u; latch_set(cfg); return 0; }
static int h_hard_arm(void *c, const seq_frame_t *f)
{
    (void)c;
    g_clock += 200u + (uint64_t)(f ? f->len + 2u : 1u) * 605u;
    if (!f) { g_armed = NULL; return 0; }
    if (g_armed) g_hflags |= SEQ_HS_REPLACED;
    g_armed = f;
    return 0;
}
static int h_hard_fire(void *c, uint32_t at)
{
    (void)c;
    if ((int32_t)(at - (uint32_t)g_clock) < (int32_t)SEQ_HARD_FIRE_AHEAD_TICKS) return -1;
    g_clock += 115u;
    g_fire = g_clock + (uint32_t)(at - (uint32_t)g_clock);
    return 0;
}
static int h_hard_wait(void *c, uint32_t at)
{
    (void)c; (void)at;
    if (g_clock < g_fire) g_clock = g_fire + 10u;
    if (!g_armed) {   /* an edge with nothing armed (a sync edge): its timestamp replaces a latched edge's */
        edge_check();
        g_hflags |= SEQ_HS_UNARMED;
        g_ts_apply = fpga_at(g_fire);
        return 1;
    }
    const seq_frame_t *f = g_armed;
    g_armed = NULL;
    g_hcount = (uint8_t)((g_hcount + 1u) & 0x0Fu);
    g_ts_apply = fpga_at(g_fire);
    apply_frame(f, true);   /* its value, for the post operations after the status read */
    return 1;
}
static int h_hard_status(void *c, uint8_t st[4])
{
    (void)c;
    g_clock += (SEQ_FPGA_SETUP_NS + 5u * 8u * 256u + 400u + 150u) / 4u;   /* the bench: 12.7 us */
    edge_check();
    st[0] = (uint8_t)(g_hflags | (g_armed ? SEQ_HS_ARMED : 0u) | (g_ehit ? SEQ_HS_EDGE : 0u));
    st[1] = g_hcount;
    st[2] = (uint8_t)g_ts_apply; st[3] = (uint8_t)(g_ts_apply >> 8);
    g_hflags = 0;
    return 0;
}
static int h_wait_pin(void *c, unsigned la) { (void)c; return la >= 1u && la <= 14u && g_driven[la] >= 0; }

/* ---- the soft UART and the CAN ring ---- */
static uint64_t g_uart_from, g_can_from;
static unsigned g_can_next;
static int h_uart(void *c, int op, unsigned rx, unsigned tx, uint32_t baud, uint8_t *buf, size_t cap)
{
    (void)c; (void)rx; (void)tx; (void)baud;
    if (op == SEQ_UART_CHECK) return 0;
    if (op == SEQ_UART_BEGIN) {
        if (!W.has_uart) { fail_input(SEQSIM_NO_UART, "uart", g_run && g_run->next < g_run->nsteps ? (int)g_run->next : -1); return -1; }
        g_uart_from = g_clock;
        return 0;
    }
    if (op == SEQ_UART_END) { g_clock += TICKS_PER_US * 1400u; return 0; }   /* the pins and the pull-up back, over I2C */
    g_clock += TICKS_PER_US * 20u;
    const uint64_t w0 = world0();
    size_t n = 0;
    for (unsigned i = 0; i < W.nuev && n < cap; i++) {
        uev_t *e = &W.uev[i];
        if (w0 + e->t < g_uart_from || w0 + e->t > g_clock) continue;
        while (e->used < e->len && n < cap) buf[n++] = W.pool[e->off + e->used++];
    }
    return (int)n;
}
static int h_can(void *c, int op, uint8_t *buf, size_t cap)
{
    (void)c;
    if (op == SEQ_UART_BEGIN) {
        if (!W.has_can) { fail_input(SEQSIM_NO_CAN, "can", g_run && g_run->next < g_run->nsteps ? (int)g_run->next : -1); return -1; }
        g_can_from = g_clock;
        g_can_next = 0;
        return 0;
    }
    g_clock += TICKS_PER_US * 5u;
    if (op != SEQ_UART_READ) return 0;
    const uint64_t w0 = world0();
    for (; g_can_next < W.ncev; g_can_next++) {
        const cev_t *e = &W.cev[g_can_next];
        if (w0 + e->t < g_can_from) continue;   /* received before the wait began: dropped */
        if (w0 + e->t > g_clock || cap < 6u + e->len) return 0;
        memcpy(buf, &e->id, 4);
        buf[4] = e->ext; buf[5] = e->len;
        memcpy(buf + 6, W.pool + e->off, e->len);
        g_can_next++;
        return 6 + (int)e->len;
    }
    return 0;
}

static const seq_hooks_t k_hooks = {
    .exec = h_exec, .gate = h_gate, .ticks = h_ticks, .idle = h_idle, .aborted = h_aborted, .wire = h_wire,
    .alloc = h_alloc, .release = h_release, .result = h_result,
    .split_prep = h_split_prep, .split_exec = h_split_exec, .split_post = h_split_post, .split_pre = h_split_pre,
    .hard_avail = h_hard_avail, .hard_arm = h_hard_arm, .hard_fire = h_hard_fire, .hard_wait = h_hard_wait,
    .hard_status = h_hard_status, .hard_edge = h_hard_edge, .wait_pin = h_wait_pin,
    .uart = h_uart, .can = h_can, .sleep_until = h_sleep_until,
};
const seq_hooks_t *seqsim_hooks(void)
{
    g_nfr = g_npend = 0;
    g_armed = NULL; g_hcount = g_hflags = 0; g_ts_apply = 0; g_fire = 0; g_ecfg = 0; g_ehit = false; g_edge_at = 0;
    g_uart_from = g_can_from = 0; g_can_next = 0;
    seq_hard_k_cache = (double)SEQ_HARD_CLK_HZ / (double)SEQ_TICKS_PER_S;   /* the counter has no drift: no measuring */
    return &k_hooks;
}
