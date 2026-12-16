/* ============================================================================
 * seq_tl.c — timeline mode, the ops (seq_tl.h): open, push, poll, close. In the seqt image on the pod (built with
 * SEQ_EVAL_T: its own copies of the evaluator, the frame helpers, the static split and the fault texts); platform-free, the host tests and the
 * WASM build run it whole. The executor's side of the ring is in seq_run.c.
 * ========================================================================== */
#include "seq_tl.h"
#include "seq_run.h"
#include "seq_builtins.h"
#include "seq_cmd.h"   /* seq_fail_t: a refusal as seq_cmd sends it */
#include "seq_prep_int.h"   /* ns_of, pre_ns: the bounded window as prepare plans it */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NS_TICK (1000000000ull / SEQ_TICKS_PER_S)   /* 4 */

static const char *u64s(uint64_t v, char *b)
{
    char t[24];
    unsigned k = 0;
    do { t[k++] = (char)('0' + (int)(v % 10u)); v /= 10u; } while (v);
    unsigned o = 0;
    while (k) b[o++] = t[--k];
    b[o] = 0;
    return b;
}
static const char *i64s(int64_t v, char *b)
{
    if (v >= 0) return u64s((uint64_t)v, b);
    b[0] = '-';
    u64s((uint64_t)0 - (uint64_t)v, b + 1);
    return b;
}

/* A decimal number (no libc strtoull: it is not linked otherwise). */
static uint64_t dec(const char *p)
{
    uint64_t v = 0;
    while (*p >= '0' && *p <= '9') v = v * 10u + (uint64_t)(*p++ - '0');
    return v;
}

static int fail(seq_tl_args_t *a, int code, const char *msg, int32_t va, int32_t vb)
{
    a->code = code;
    a->a = va;
    a->b = vb;
    snprintf(a->msg, sizeof(a->msg), "%.95s", msg ? msg : "");
    return -1;
}

/* ---- JSON: the members of the outermost object, and a request in the executor's form ---- */

static const char *skip_ws(const char *p) { while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++; return p; }
/* past one value (string, object, array or scalar); NULL when malformed */
static const char *skip_val(const char *p)
{
    p = skip_ws(p);
    if (*p == '"') {
        for (p++; *p && *p != '"'; p++) if (*p == '\\' && p[1]) p++;
        return *p == '"' ? p + 1 : NULL;
    }
    if (*p == '{' || *p == '[') {
        int depth = 0;
        bool str = false;
        for (; *p; p++) {
            if (str) { if (*p == '\\' && p[1]) p++; else if (*p == '"') str = false; continue; }
            if (*p == '"') str = true;
            else if (*p == '{' || *p == '[') depth++;
            else if ((*p == '}' || *p == ']') && --depth == 0) return p + 1;
        }
        return NULL;
    }
    const char *s = p;
    while (*p && *p != ',' && *p != '}' && *p != ']' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') p++;
    return p > s ? p : NULL;
}
/* The next member of an object from p (after '{' or a member): its key and value. NULL at the end or malformed. */
/* The key of the next member from p (after '{' or a member) and the start of its value, or NULL. */
static const char *key_at(const char *p, const char **k, size_t *kn)
{
    p = skip_ws(p);
    if (*p == ',') p = skip_ws(p + 1);
    if (*p != '"') return NULL;
    *k = ++p;
    while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; }
    if (*p != '"') return NULL;
    *kn = (size_t)(p - *k);
    p = skip_ws(p + 1);
    return *p == ':' ? skip_ws(p + 1) : NULL;
}
static const char *member(const char *p, const char **k, size_t *kn, const char **v, const char **ve)
{
    if ((*v = key_at(p, k, kn)) == NULL) return NULL;
    *ve = skip_val(*v);
    return *ve;
}
/* The value of `key` in the outermost object at json, or NULL (its end in *ve; ve NULL: not looked for). */
static const char *top(const char *json, const char *key, const char **ve)
{
    const char *p = skip_ws(json), *k, *v;
    size_t kn, n = strlen(key);
    if (*p != '{') return NULL;
    for (p++; (v = key_at(p, &k, &kn)) != NULL; )
        if (kn == n && !memcmp(k, key, n)) { if (ve) *ve = skip_val(v); return v; }
        else if ((p = skip_val(v)) == NULL) return NULL;
    return NULL;
}
/* A value without its blanks (outside strings) into o[cap]: its length, 0 when it does not fit. */
static size_t compact(const char *v, const char *ve, char *o, size_t cap)
{
    size_t n = 0;
    bool str = false;
    for (const char *p = v; p < ve; p++) {
        const char c = *p;
        if (!str && (c == ' ' || c == '\t' || c == '\r' || c == '\n')) continue;
        if (n + 1u >= cap) return 0;
        o[n++] = c;
        if (str) { if (c == '\\' && p + 1 < ve) { if (n + 1u >= cap) return 0; o[n++] = *++p; } else if (c == '"') str = false; }
        else if (c == '"') str = true;
    }
    o[n] = 0;
    return n;
}
/* The request object at v..ve as the executor sends it: {"cmd":"<verb>" first, no blanks. Its length, 0 when it is
   not an object with a string cmd or does not fit. */
static size_t req_form(const char *v, const char *ve, char *o, size_t cap, char *verb, size_t vcap)
{
    if (*v != '{') return 0;
    if (!strncmp(v, "{\"cmd\":\"", 8) && (size_t)(ve - v) < cap) {   /* already in that form (the SDK's): as it is */
        const char *p = v + 8, *q;
        for (q = p; q < ve && *q != '"' && *q != '\\'; q++) {}
        bool str = false, ok = *q == '"' && (size_t)(q - p) < vcap && q > p;
        for (const char *c = v; ok && c < ve; c++) {
            if (str) { if (*c == '\\') c++; else if (*c == '"') str = false; }
            else if (*c == '"') str = true;
            else if (*c == ' ' || *c == '\t' || *c == '\r' || *c == '\n') ok = false;
        }
        if (ok) {
            memcpy(verb, p, (size_t)(q - p)); verb[q - p] = 0;
            memcpy(o, v, (size_t)(ve - v)); o[ve - v] = 0;
            return (size_t)(ve - v);
        }
    }
    const char *k, *mv, *me, *p = v + 1;
    size_t kn;
    verb[0] = 0;
    for (const char *q = p; (q = member(q, &k, &kn, &mv, &me)) != NULL && q <= ve;)
        if (kn == 3 && !memcmp(k, "cmd", 3) && *mv == '"' && (size_t)(me - mv - 2) < vcap) { memcpy(verb, mv + 1, (size_t)(me - mv - 2)); verb[me - mv - 2] = 0; }
    if (!verb[0]) return 0;
    int n = snprintf(o, cap, "{\"cmd\":\"%s\"", verb);
    if (n < 0 || (size_t)n >= cap) return 0;
    size_t len = (size_t)n;
    for (const char *q = p; (q = member(q, &k, &kn, &mv, &me)) != NULL && q <= ve;) {
        if (kn == 3 && !memcmp(k, "cmd", 3)) continue;
        if (len + kn + 5u >= cap) return 0;
        o[len++] = ',';
        o[len++] = '"';
        memcpy(o + len, k, kn);
        len += kn;
        o[len++] = '"';
        o[len++] = ':';
        const size_t m = compact(mv, me, o + len, cap - len);
        if (!m) return 0;
        len += m;
    }
    if (len + 2u > cap) return 0;
    o[len++] = '}';
    o[len] = 0;
    return len;
}

/* ---- the built-in an item names ---- */

static int builtin_of(const char *name)
{
    for (unsigned i = 0; i < SEQ_NBUILTIN; i++) if (!strcmp(k_seq_names[i].name, name)) return (int)i;
    return -1;
}
/* The request matches the built-in: its verb and its constant members. NULL, or what differs. */
static const char *req_matches(unsigned bi, const char *req, const char *verb)
{
    const seq_bdef_t *d = &k_seq_def[bi];
    if (strcmp(d->verb, verb)) return "its cmd is not the built-in's command";
    for (unsigned p = d->p0; p < (unsigned)d->p0 + d->npairs; p++) {
        const seq_bpair_t *q = &k_seq_pairs[p];
        if (q->t == SEQ_PT_ARG) continue;
        char v[32];
        if (!bp_json_get(req, q->key, v, sizeof(v))) return "a member of the built-in is missing";
        if (q->t == SEQ_PT_STR ? strcmp(v, q->v.s) != 0 : q->t == SEQ_PT_BOOL ? strcmp(v, q->v.i ? "true" : "false") != 0 : atol(v) != q->v.i)
            return "a constant member differs from the built-in's";
    }
    return NULL;
}

/* ---- planning (as prepare's split_step for a body step; seq_prep.c) ---- */

#define UNK_ANALOG 0x4000u
#define UNK_SENSOR 0x8000u
static uint16_t touches(const char *verb, uint16_t pins)
{
    static const char *const all[] = { "spi_stop", "i2c_stop", "sensor_stop", "fpga_image", "la_voltage", 0 };
    static const char *const own[] = { "la_pull", "la_dir", "spi_start", "i2c_start", "la_step", "gpio", 0 };
    static const char *const ana[] = { "analog_path", "dac_stop", "current_out", "adc_read", "adc_range", "calibrate", "fpga_image", 0 };
    uint16_t m = 0;
    for (const char *const *v = ana; *v; v++) if (!strcmp(*v, verb)) m = UNK_ANALOG;
    if (!strncmp(verb, "sensor_", 7) || !strcmp(verb, "fpga_image")) m |= UNK_SENSOR;
    for (const char *const *v = all; *v; v++) if (!strcmp(*v, verb)) return (uint16_t)(m | 0x3FFFu);
    for (const char *const *v = own; *v; v++) if (!strcmp(*v, verb)) return pins;
    return m;
}
static uint16_t relies(const char *verb, uint16_t pins)
{
    return (uint16_t)(pins | ((!strcmp(verb, "dac_out") || !strcmp(verb, "adc_read")) ? UNK_ANALOG : 0u) |
                      (!strncmp(verb, "sensor_fault", 12) ? UNK_SENSOR : 0u));
}

/* Room in the request ring for n bytes (4-aligned): its offset, or -1. */
static int ring_alloc(seq_tl_t *tl, size_t n)
{
    n = (n + 3u) & ~(size_t)3u;
    const bool empty = tl->head == tl->tail && !tl->busy;
    if (empty) tl->prd = tl->pwr = tl->pool0;
    uint32_t at = tl->pwr;
    if (tl->pwr >= tl->prd) {   /* [prd, pwr) used: room after pwr, else from pool0 up to prd */
        if (at + n > tl->pool1) {
            if (tl->pool0 + n >= tl->prd && !empty) return -1;
            at = tl->pool0;
        }
    } else if (at + n >= tl->prd) return -1;
    tl->pwr = (uint16_t)(at + n);
    return (int)at;
}

/* What a request plans to by itself (a pure function of the request and its built-in): kept for the last two
   requests, so an item that repeats one (a pin toggled high, low, high) does not read it again. Planning is mostly
   reading JSON, which is slow on the pod. */
#define MEMO_REQ 64u
typedef struct {
    uint8_t len;                  /* the request's length, 0: empty */
    uint8_t bi;
    uint8_t st;                   /* seq_split_static's answer */
    uint16_t pins;                /* seq_req_pins */
    const seq_split_def_t *d;
    uint32_t gated;               /* the push (tl->pushes) whose gate passed it: not asked again in that push */
    seq_frame_t f;                /* seq_split_static's frame */
    char req[MEMO_REQ];
} memo_t;
_Static_assert(2u * sizeof(memo_t) <= SEQ_TL_MEMO_BYTES, "seq_tl_t.memo is too small");
/* The request's entry (bi, req: req_form's), or NULL when it does not match its built-in (*bad says why). */
static memo_t *memo_of(seq_tl_t *tl, unsigned bi, const char *req, size_t rl, const char *verb, const char **bad)
{
    memo_t *m = (memo_t *)(void *)tl->memo;
    for (unsigned i = 0; i < 2u; i++)
        if (m[i].len && m[i].len == rl && m[i].bi == bi && !memcmp(m[i].req, req, rl)) return &m[i];
    if ((*bad = req_matches(bi, req, verb)) != NULL) return NULL;
    memo_t *e = &m[tl->memo_next++ & 1u];
    e->len = rl < MEMO_REQ ? (uint8_t)rl : 0u;   /* a longer request is planned from here, not kept */
    e->gated = 0;
    e->bi = (uint8_t)bi;
    e->pins = seq_req_pins(req);
    e->d = seq_split_def(verb);
    e->st = (uint8_t)(seq_split_static(req, &e->f, 0) != 0);
    if (e->len) memcpy(e->req, req, rl);
    return e;
}

/* An item's request exactly as one kept (the SDK sends them in req_form's form): that entry, its request in o and its
   verb in verb; NULL otherwise. */
static memo_t *memo_raw(seq_tl_t *tl, unsigned bi, const char *v, const char *ve, char *o, char *verb, size_t vcap)
{
    memo_t *m = (memo_t *)(void *)tl->memo;
    const size_t n = (size_t)(ve - v);
    for (unsigned i = 0; i < 2u; i++) {
        if (!m[i].len || m[i].len != n || m[i].bi != bi || memcmp(m[i].req, v, n)) continue;
        size_t k = 0;   /* {"cmd":"<verb>" */
        while (m[i].req[8 + k] != '"' && k + 1u < vcap) { verb[k] = m[i].req[8 + k]; k++; }
        verb[k] = 0;
        memcpy(o, v, n); o[n] = 0;
        return &m[i];
    }
    return NULL;
}

/* How long a step's resource stays busy (st->dur_us), as prepare's dur_us_of (seq_prep.c): a frame holds it in 32 bits
   of ns, so a step train past 4.29 s is capped there and its length comes from the request (steps x 2 x delay_us). */
static uint32_t dur_us_of(const seq_frame_t *f, const char *req)
{
    uint64_t us = ((uint64_t)f->dur_ns + 999u) / 1000u;
    char v[16];
    if (f->dur_ns == 0xFFFFFFFFu && bp_json_get(req, "steps", v, sizeof(v))) {
        const uint64_t n = (uint64_t)strtoul(v, NULL, 10);
        us = bp_json_get(req, "delay_us", v, sizeof(v)) ? n * 2u * (uint64_t)strtoul(v, NULL, 10) : us;
    }
    return us > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)us;
}

static void set_timing(seq_pstep_t *st, const seq_frame_t *f, uint32_t bit_ns)
{
    uint32_t lat, ex;
    seq_frame_cost(f, bit_ns, &lat, &ex);
    st->comp_ns = lat;
    const uint32_t w = ex + SEQ_GUARD_NS;
    st->win_ns = (uint16_t)(w > 0xFFFFu ? 0xFFFFu : w);
}

/* One item into slot k: its step (request, frame, level). 0, or a refusal: code (the gate's or the split's BP code,
   else BP0100's name in name) and why. */
static int plan_item(seq_run_t *r, seq_tl_t *tl, unsigned k, unsigned bi, const char *req, size_t rlen, const char *verb,
                     memo_t *mo, uint64_t tick, char *code, size_t cc, char *why, size_t wc)
{
    seq_pstep_t *st = &r->steps[tl->base + k];
    seq_sres_t *rs = &r->res[tl->base + k];
    const seq_bdef_t *bd = &k_seq_def[bi];
    memset(st, 0, sizeof(*st));
    memset(rs, 0, sizeof(*rs));
    st->sec = SQ_SEC_BODY;
    st->kind = SQ_K_CALL;
    st->bi = (uint8_t)bi;
    st->frame = SQ_NONE;
    st->key_off = SQ_NONE;
    st->conflict = -1;
    st->md = -1;
    st->pin = -1;
    st->ret = bd->ret;
    st->t = tick;   /* from the epoch until the executor takes it (seq_run.c tl_body) */
    code[0] = why[0] = 0;
    const uint32_t g0 = r->h.ticks ? r->h.ticks(r->h.ctx) : 0u;
    /* the gate reads the pod's state, which no item of this push changes: the same request passes again */
    const bool gated = !r->h.gate || mo->gated == tl->pushes || r->h.gate(r->h.ctx, verb, req, code, cc, why, wc);
    if (gated) mo->gated = tl->pushes;
    const uint32_t g1 = r->h.ticks ? r->h.ticks(r->h.ctx) : 0u;
    tl->gate_t += g1 - g0;
    if (!gated) return -1;
    /* the request, then the reply key ("key\0" "1": the raw value, no scale), then the frame. Its room is taken
       first, for the largest frame, so a full ring refuses before planning leaves the item in the plan's pin
       table and tl->unknown; trimmed to what it needs after. */
    const size_t kn = bd->ret == SEQ_RET_VALUE && bd->value_key ? strlen(bd->value_key) + 3u : 0u;
    const uint16_t prd0 = tl->prd, pwr0 = tl->pwr;
    const int at = ring_alloc(tl, rlen + 1u + kn + sizeof(seq_frame_t) + 4u);
    if (at < 0) { snprintf(why, wc, "the timeline's request memory is full"); return -2; }
    seq_frame_t f;
    memset(&f, 0, sizeof(f));
    const uint16_t pins = mo->pins;
    const seq_split_def_t *d = mo->d;
    int lv = SEQ_SPLIT_BEST;
    if (!d && r->h.split_prep) {   /* the bus sessions the pod's split follows (spi.xfer, i2c.write after them) */
        static const char *const sess[] = { "spi_start", "i2c_start", "spi_stop", "i2c_stop", "fpga_image", 0 };
        for (const char *const *v = sess; *v; v++)
            if (!strcmp(*v, verb)) { (void)r->h.split_prep(r->h.ctx, req, SQ_SEC_BODY, st->t, &f, code, cc, why, wc); memset(&f, 0, sizeof(f)); }
        code[0] = why[0] = 0;
    }
    const bool rd = !strcmp(req, "{\"cmd\":\"gpio\"}");
    /* a read that returns the reply object runs its handler (the data is the reply) */
    if (d && bd->ret != SEQ_RET_REPLY && (rd || !(relies(verb, pins) & tl->unknown))) {
        f = mo->f;
        if (!mo->st) {
            if (r->h.split_prep && (!strcmp(verb, "dac_out") || !strcmp(verb, "target_power") || !strcmp(verb, "spi_xfer") || !strcmp(verb, "i2c_xfer"))) {
                memset(&f, 0, sizeof(f));
                (void)r->h.split_prep(r->h.ctx, req, SQ_SEC_BODY, st->t, &f, code, cc, why, wc);
            }
            code[0] = why[0] = 0;
            lv = SEQ_SPLIT_BEST;
        } else {
            lv = r->h.split_prep ? r->h.split_prep(r->h.ctx, req, SQ_SEC_BODY, st->t, &f, code, cc, why, wc) : SEQ_SPLIT_BEST;
            tl->split_t += (r->h.ticks ? r->h.ticks(r->h.ctx) : 0u) - g1;
        }
        if (lv == SEQ_SPLIT_REFUSE) { tl->prd = prd0; tl->pwr = pwr0; return -1; }
        code[0] = why[0] = 0;
    }
    if (lv == SEQ_SPLIT_BOUNDED) {
        st->res = !strcmp(verb, "la_step") ? (uint8_t)SEQ_RES_STEPPER : f.res;
        st->dur_us = dur_us_of(&f, req);
        st->level = SEQ_LV_BOUNDED;
        st->late_max_100ns = (uint8_t)(d->late_max_ns / 100u);
        set_timing(st, &f, r->h.link_bit_ns ? r->h.link_bit_ns(r->h.ctx) : r->prep_bit_ns);
    } else {
        tl->unknown |= touches(verb, pins);
        if (d && mo->st && mo->f.res != SEQ_RES_FPGA) {
            st->res = !strcmp(verb, "la_step") ? (uint8_t)SEQ_RES_STEPPER : mo->f.res;
            st->dur_us = dur_us_of(&mo->f, req);
        }
    }
    const size_t fn = lv == SEQ_SPLIT_BOUNDED ? offsetof(seq_frame_t, b) + f.len + f.plen : 0u;
    const size_t need = rlen + 1u + kn + (fn ? fn + 4u : 0u);
    tl->pwr = (uint16_t)(at + (int)((need + 3u) & ~(size_t)3u));
    char *p = r->pool + at;
    memcpy(p, req, rlen + 1u);
    st->req_off = (uint16_t)at;
    st->req_len = (uint16_t)rlen;
    if (kn) {
        st->key_off = (uint16_t)(at + (int)rlen + 1);
        memcpy(p + rlen + 1u, bd->value_key, kn - 2u);
        memcpy(p + rlen + kn - 1u, "1", 2);
    }
    if (fn) {
        const uint32_t fo = ((uint32_t)at + (uint32_t)(rlen + 1u + kn) + 3u) & ~3u;
        memcpy(r->pool + fo, &f, fn);
        st->frame = (uint16_t)fo;
    }
    tl->slots[k].pend = tl->pwr;
    return 0;
}

/* ---- the state, as the replies say it ---- */

static bool tl_running(const seq_run_t *r) { return r->phase <= SEQ_PH_BODY && !r->failed && !r->aborted && !r->trip; }
static const char *tl_state(const seq_run_t *r)
{
    if (r->phase <= SEQ_PH_BODY && !r->failed && !r->aborted && !r->trip) return "open";
    if (r->phase < SEQ_PH_DONE) return r->failed || r->aborted || r->trip ? "stopped" : "open";   /* finally runs */
    return r->failed || r->aborted || r->timed_out || r->mon_fault ? "stopped" : "done";
}
static const char *tl_reason(const seq_run_t *r, char *b, size_t n)
{
    static const char *const cat[] = { "step_error", "timing", "monitor" };
    const seq_tl_t *tl = r->tl;
    if (tl->stop_cat) snprintf(b, n, "fault %s", cat[tl->stop_cat - 1u]);
    else if (r->trip == SEQ_TRIP_LINK) snprintf(b, n, "link");
    else if (r->trip == SEQ_TRIP_ABORT || r->aborted) snprintf(b, n, "abort");
    else if (r->trip == SEQ_TRIP_TIMEOUT || r->timed_out) snprintf(b, n, "timeout");
    else if (r->trip == SEQ_TRIP_MONITOR) {   /* the monitor that tripped: its name, else its line */
        const seq_mon_t *mo = r->trip_mon < r->nmon ? &r->mon[r->trip_mon] : NULL;
        if (mo && mo->name != SQ_NONE) snprintf(b, n, "monitor \"%.24s\"", (const char *)r->prog + mo->name + 4);
        else if (mo) snprintf(b, n, "monitor (line %u)", r->steps[mo->step].line);
        else snprintf(b, n, "monitor");
    }
    else if (r->trip == SEQ_TRIP_MAX_MISSES) snprintf(b, n, "max_misses");
    else if (r->trip == SEQ_TRIP_MAX_DURATION) snprintf(b, n, "fault max_duration");
    else if (r->failed) snprintf(b, n, "fault %s", r->fcat == SEQ_FC_CONNECTION ? "connection" : r->fcat == SEQ_FC_MONITOR ? "monitor" : "step_error");
    else if (tl->state == SEQ_TL_CLOSING || r->phase > SEQ_PH_BODY) snprintf(b, n, "closed");
    else b[0] = 0;
    return b;
}

/* ---- a guard's tasks (rev 43): what an item may not share with them (BP0114, as prepare's check between tasks) ---- */

/* What a step holds that one cursor at a time may use: the pins it drives (wr) or waits on (wt), and two resources,
   each kind << 8 | an id (0: all of that kind). seq_prep.c's res_keys, from the request. */
enum { TK_STEPPER = 1, TK_LATCH, TK_UART, TK_CANWAIT, TK_DAC, TK_ROUTE, TK_ADC, TK_RAIL, TK_CURRENT, TK_NRST, TK_SPI, TK_I2C, TK_CAN, TK_SENSOR };
typedef struct { uint16_t wr, wt, k[2]; } tkres_t;

static uint8_t tk_id(const char *q, const char *key)
{
    char v[16];
    uint8_t h = 0;
    if (!bp_json_get(q, key, v, sizeof(v))) return 0;
    for (const char *c = v; *c; c++) h = (uint8_t)(h * 31u + (uint8_t)*c);
    return h ? h : 1u;
}

static void tk_keys(const char *verb, const char *q, tkres_t *o)
{
    static const char *const vb[] = { "la_step", "dac_stop", "analog_path", "adc_range", "current_out", "nrst", "spi_", "i2c_", "can_", "sensor_", 0 };
    static const uint8_t kd[] = { TK_STEPPER, TK_DAC, TK_ROUTE, TK_ROUTE, TK_CURRENT, TK_NRST, TK_SPI, TK_I2C, TK_CAN, TK_SENSOR };
    memset(o, 0, sizeof(*o));
    if (strcmp(q, "{\"cmd\":\"gpio\"}")) o->wr = seq_req_pins(q);   /* a gpio read only reads */
    if (!strcmp(verb, "dac_out")) {
        o->k[0] = (uint16_t)(TK_DAC << 8 | tk_id(q, "path"));
        if (!strstr(q, "\"v\":")) o->k[1] = TK_ROUTE << 8;   /* routing only */
    } else if (!strcmp(verb, "adc_read")) o->k[0] = (uint16_t)(TK_ADC << 8 | tk_id(q, "source"));
    else if (!strcmp(verb, "target_power")) o->k[0] = (uint16_t)(TK_RAIL << 8 | tk_id(q, "supply"));
    else if (strcmp(verb, "can_write") && strcmp(verb, "can_read") && strcmp(verb, "can_status"))
        for (unsigned k = 0; vb[k]; k++) if (!strncmp(verb, vb[k], strlen(vb[k]))) { o->k[0] = (uint16_t)(kd[k] << 8); break; }
}

static bool tk_clash(uint16_t a, uint16_t b)
{
    const unsigned ka = a >> 8, kb = b >> 8;
    if (!a || !b) return false;
    if ((ka == TK_ROUTE && kb == TK_ADC) || (ka == TK_ADC && kb == TK_ROUTE)) return true;
    if (ka != kb) return false;
    if (ka == TK_ADC) return (a & 0xFFu) != (b & 0xFFu);
    return !(a & 0xFFu) || !(b & 0xFFu) || a == b;
}

/* An item (n) against the steps of the tasks that still run (each runs next to every item): true and why when it
   uses what one of them uses. */
static bool task_clash(const seq_run_t *r, const char *verb, const char *req, uint32_t n, char *why, size_t wc, char *ext, size_t ec)
{
    static const char *const t[] = { "", "the stepper", "the edge latch", "the soft UART", "the CAN receiver", "the DAC path", "the routing",
                                     "the ADC", "a power rail", "current_out", "nrst", "SPI", "I2C", "CAN", "the sensor" };
    tkres_t a, b;
    tk_keys(verb, req, &a);
    const seq_tasks_t *tk = r->tk;
    for (unsigned k = 0; k < tk->ntask; k++) {
        if (tk->c[k + 1u].state > SEQ_CS_RUN) continue;   /* ended */
        for (unsigned i = tk->task_step[k] + 1u; i < tk->end_step[k] && i < r->nsteps; i++) {
            const seq_pstep_t *st = &r->steps[i];
            if (st->kind != SQ_K_CALL) continue;
            if (st->xf & SEQ_XF_WAIT) {
                memset(&b, 0, sizeof(b));
                b.k[0] = (uint16_t)((st->wedge == SEQ_EDGE_UART ? TK_UART : st->wedge == SEQ_EDGE_CAN ? TK_CANWAIT : TK_LATCH) << 8);
                if (st->pin > 0 && st->wedge != SEQ_EDGE_UART && st->wedge != SEQ_EDGE_CAN) b.wt = (uint16_t)(1u << (st->pin - 1));
            } else {
                char v[24];
                const char *q = r->pool + st->req_off, *p = q + 8;   /* {"cmd":"<verb>" */
                size_t m = 0;
                while (p[m] && p[m] != '"' && m + 1u < sizeof(v)) { v[m] = p[m]; m++; }
                v[m] = 0;
                tk_keys(v, q, &b);
            }
            const uint16_t pw = (uint16_t)((a.wr & b.wr) | (a.wr & b.wt));
            const char *what = NULL;
            char pin[8];
            if (pw) { snprintf(pin, sizeof(pin), "LA%d", __builtin_ctz(pw) + 1); what = pin; }
            for (unsigned x = 0; x < 2 && !what; x++)
                for (unsigned y = 0; y < 2 && !what; y++)
                    if (tk_clash(a.k[x], b.k[y])) what = t[(b.k[y] >> 8) < sizeof(t) / sizeof(t[0]) ? b.k[y] >> 8 : 0];
            if (!what) continue;
            const seq_pstep_t *ts = &r->steps[tk->task_step[k]];
            char nm[24];
            if (ts->expr != SQ_NONE) snprintf(nm, sizeof(nm), "\"%.20s\"", (const char *)r->prog + ts->expr + 4);
            else snprintf(nm, sizeof(nm), "%u", k + 1u);
            snprintf(why, wc, "command %lu and task %s (line %u) both use %s; the task runs next to every command",
                     (unsigned long)n, nm, st->line, what);
            snprintf(ext, ec, ",\"task\":%s,\"resource\":\"%s\",\"line\":%u", nm, what, st->line);
            return true;
        }
    }
    return false;
}


/* The guard's faults since the last look into the outbox (tl_poll): the run's first when it is a monitor's or a task
   step's, and each monitor with on_fail "fault" that tripped. The result leaves them out (seq_tl_polled). */
static void guard_faults(seq_run_t *r, seq_tl_t *tl)
{
    seq_tlr_t h;
    char m[SEQ_MSG_MAX];
    if (r->failed && !(tl->g_sent & 1u) && r->fault_step < tl->base && seq_tl_polled(r)) {
        tl->g_sent |= 1u;
        const seq_pstep_t *fs = &r->steps[r->fault_step];
        memset(&h, 0, sizeof(h));
        h.kind = SEQ_TLR_FAULT;
        h.flags = SEQ_TLF_GUARD | SEQ_TLF_MSG;
        h.n = fs->line;
        memcpy(h.code, r->fault_code, sizeof(h.code) - 1u);
        if (r->fcat == SEQ_FC_MONITOR) { h.cat = SEQ_TLC_MONITOR; h.bi = (uint8_t)(1u + fs->id); }
        else {
            for (unsigned k = 0; k < r->tk->ntask; k++)
                if (r->fault_step > r->tk->task_step[k] && r->fault_step <= r->tk->end_step[k]) h.pin = (int8_t)(k + 1u);
            h.cat = r->fcat == SEQ_FC_WAIT ? SEQ_TLC_WAIT : r->fcat == SEQ_FC_DEADLINE ? (r->fault_id == SEQ_FM_WAIT_POLL ? SEQ_TLC_WAIT : SEQ_TLC_DEADLINE) :
                    r->fault_code[0] ? SEQ_TLC_STEP_ERROR : fs->kind == SQ_K_CHECK ? SEQ_TLC_CHECK : SEQ_TLC_FAIL;
        }
        (void)seq_tl_put(tl, &h, seq_fault_text(r, m, sizeof(m)));
    }
    for (unsigned k = 0; k < r->nmon && k < 7u; k++) {
        const seq_mon_t *mo = &r->mon[k];
        if (!mo->tripped || mo->on_fail != SQ_MON_FAULT || (tl->g_sent & (2u << k)) || (r->failed && r->fcat == SEQ_FC_MONITOR && r->fault_step == mo->step))
            continue;
        tl->g_sent |= (uint8_t)(2u << k);
        const seq_pstep_t *ms = &r->steps[mo->step];
        memset(&h, 0, sizeof(h));
        h.kind = SEQ_TLR_FAULT;
        h.flags = SEQ_TLF_GUARD | SEQ_TLF_MSG;
        h.cat = SEQ_TLC_MONITOR;
        h.n = ms->line;
        h.bi = (uint8_t)(1u + k);
        snprintf(m, sizeof(m), "monitor %s%s%s(line %u): its condition was not met", mo->name != SQ_NONE ? "\"" : "",
                 mo->name != SQ_NONE ? (const char *)r->prog + mo->name + 4 : "", mo->name != SQ_NONE ? "\" " : "", ms->line);
        (void)seq_tl_put(tl, &h, m);
    }
}

/* ---- open ---- */

/* An open option that is missing or wrong: seq_timeline_option (BP0121) with the option's name (k_opt) and why. */
#define SEQ_TL_E_OPTION 0x7F01
static const char *const k_opt[] = { "timeline", "async", "link_timeout_ms", "report", "stop_on" };
static int bad_opt(seq_tl_args_t *a, int32_t k, const char *msg) { return fail(a, SEQ_TL_E_OPTION, msg, k, 0); }

_Static_assert((SEQ_TL_LONG_DEPTH & (SEQ_TL_LONG_DEPTH - 1u)) == 0u, "slot indexing masks the counter");
_Static_assert(SEQ_TL_LONG_DEPTH / 32u * SEQ_TL_OUTBOX < UINT16_MAX, "outbox offsets are 16 bits");
_Static_assert(SEQ_TL_DEPTH * sizeof(seq_tlr_t) < 2u * SEQ_TL_OUTBOX,
               "the deep outbox must retain a ring of late arrivals");

static int op_open(seq_tl_args_t *a)
{
    seq_run_t *r = a->r;
    char v[200];
    char obj[96];
    if (!bp_json_object(a->json, "timeline", obj, sizeof(obj))) return bad_opt(a, 0, "must be an object: {\"lead_us\": 50000, \"report\": \"faults\"}");
    if (!bp_json_flag(a->json, "async")) return bad_opt(a, 1, "must be true: a timeline runs async");
    if (!r->opts.link_timeout_ms) return bad_opt(a, 2, "is required on a timeline (200 to 600000)");
    if (r->cap.state || r->start_la > 0 || r->trig_frame != SQ_NONE || r->mark_la > 0)
        return fail(a, SEQ_E_NOT_YET, "capture, start_on, trigger_out and mark_steps do not run on a timeline", 0, 0);
    uint8_t report_all = 0;
    if (bp_json_get(obj, "report", v, sizeof(v)) && strcmp(v, "null")) {
        if (!strcmp(v, "all")) report_all = 1;
        else if (strcmp(v, "faults")) return bad_opt(a, 3, "must be \"faults\" or \"all\"");
    }
    uint8_t stop = 0;
    {
        const char *ve, *s = top(a->json, "stop_on", &ve);
        static const char *const cat[] = { "\"step_error\"", "\"timing\"", "\"monitor\"" };
        if (s && *s == '[') for (unsigned c = 0; c < SEQ_TLC__N; c++) {
            const size_t n = strlen(cat[c]);
            for (const char *p = s; p + n <= ve; p++) if (!memcmp(p, cat[c], n)) { stop |= (uint8_t)(1u << c); break; }
        } else if (s && strncmp(s, "null", 4)) return bad_opt(a, 4, "must be a list of fault categories");
    }
    unsigned depth = a->heap_free >= SEQ_TL_HEAP_32 ? 32u : a->heap_free >= SEQ_TL_HEAP_16 ? 16u : 0u;
    if (!depth) {
        snprintf(v, sizeof(v), "a timeline needs %u bytes of free heap, %lu are free", SEQ_TL_HEAP_16, (unsigned long)a->heap_free);
        return fail(a, SEQ_E_TOO_LONG, v, 0, 0);
    }
    /* the ring's slots after the program's steps; its requests and frames after the pool's */
    const uint32_t p0 = (r->pool_len + 3u) & ~3u;
    if (p0 + SEQ_TL_POOL >= SQ_NONE - 1u) return fail(a, SEQ_E_TOO_LONG, "the wrapper program is too large for a timeline", 0, 0);
    /* Buffer more work through USB scheduling gaps. Keep report-all at its
       existing depth because the outbox must also hold every successful item.
       Preserve the per-slot request budget and retry the normal layout if
       the heap has enough total space but no large contiguous block. */
    if (!report_all && a->heap_free >= SEQ_TL_HEAP_64 && p0 + 2u * SEQ_TL_POOL < SQ_NONE - 1u)
        depth = SEQ_TL_DEPTH;
    /* A long USB lead is useful only if the ring can hold it. The SDK
       explicitly requests this layout. Keep 40 KiB for other tasks and
       allow the normal layout if the heap or 16-bit pool cannot fit it. */
    char hint[8];
    if (depth == SEQ_TL_DEPTH && bp_json_get_fit(obj, "depth", hint, sizeof(hint)) > 0 && !strcmp(hint, "256"))
        depth = SEQ_TL_LONG_DEPTH;
    seq_tl_t *tl;
    seq_pstep_t *steps;
    seq_sres_t *res;
    char *pool;
    unsigned ns, cap, outbox;
    for (;;) {
        ns = r->nsteps + depth;
        const unsigned scale = depth > 32u ? depth / 32u : 1u;
        cap = p0 + scale * SEQ_TL_POOL;
        outbox = scale * SEQ_TL_OUTBOX;
        const size_t meta = sizeof(*tl) + depth * sizeof(seq_tl_slot_t) + outbox;
        const size_t need = meta + ns * (sizeof(*steps) + sizeof(*res)) + cap;
        if (depth == SEQ_TL_LONG_DEPTH && (cap >= SQ_NONE - 1u || need + 40960u > a->heap_free)) {
            depth = SEQ_TL_DEPTH;
            continue;
        }
        tl = r->h.alloc(meta);
        steps = r->h.alloc(ns * sizeof(seq_pstep_t));
        res = r->h.alloc(ns * sizeof(seq_sres_t));
        pool = r->h.alloc(cap);
        if (tl && steps && res && pool) break;
        r->h.release(tl); r->h.release(steps); r->h.release(res); r->h.release(pool);
        if (depth <= 32u) {
            return fail(a, SEQ_E_TOO_LONG, "out of memory for the timeline's ring", 0, 0);
        }
        depth = depth == SEQ_TL_LONG_DEPTH ? SEQ_TL_DEPTH : 32u;
    }
    memset(tl, 0, sizeof(*tl));
    tl->ob_cap = (uint16_t)outbox;
    tl->ob = (uint8_t *)(tl->slots + depth);
    memset(steps, 0, ns * sizeof(seq_pstep_t));
    memset(res, 0, ns * sizeof(seq_sres_t));
    if (r->nsteps) { memcpy(steps, r->steps, r->nsteps * sizeof(seq_pstep_t)); memcpy(res, r->res, r->nsteps * sizeof(seq_sres_t)); }
    if (r->pool_len) memcpy(pool, r->pool, r->pool_len);
    r->h.release(r->steps); r->h.release(r->res); r->h.release(r->pool);
    r->steps = steps; r->res = res; r->pool = pool;
    r->pool_cap = cap;
    tl->base = r->nsteps;
    tl->depth = (uint16_t)depth;
    tl->report_all = report_all;
    tl->stop = stop;
    tl->pool0 = tl->prd = tl->pwr = (uint16_t)p0;
    tl->pool1 = (uint16_t)cap;
    r->tl = tl;
    char b1[24], b2[24];
    bp_emit(a->e, ",\"timeline\":{\"epoch_us\":%s,\"now_us\":%s,\"depth\":%u,\"batch_max\":%u}", u64s(a->epoch_us, b1), u64s(a->now_us, b2),
            depth, depth == SEQ_TL_LONG_DEPTH ? SEQ_TL_BATCH : SEQ_TL_BATCH_ANN);
    return 0;
}

/* ---- push ---- */

static void put_fault(seq_tl_t *tl, uint32_t n, uint8_t cat, uint8_t flags, int32_t late_us, const char *code, const char *msg)
{
    seq_tlr_t h;
    memset(&h, 0, sizeof(h));
    h.kind = SEQ_TLR_FAULT;
    h.cat = cat;
    h.flags = (uint8_t)(flags | (msg && msg[0] ? SEQ_TLF_MSG : 0u));
    h.n = n;
    h.late = late_us;
    snprintf(h.code, sizeof(h.code), "%s", code ? code : "");
    (void)seq_tl_put(tl, &h, msg && msg[0] ? msg : NULL);
}

/* An item whose FPGA window overlaps the queued item `with`'s: it runs about `need_ns` late (a timing warning now). */
static void put_collided(seq_tl_t *tl, uint32_t n, uint32_t with, int64_t need_ns)
{
    char m[120];
    snprintf(m, sizeof(m), "item %lu comes too soon after item %lu on the FPGA link: it will run about %ld us late",
             (unsigned long)n, (unsigned long)with, (long)((need_ns + 999) / 1000));
    seq_tlr_t h;
    memset(&h, 0, sizeof(h));
    h.kind = SEQ_TLR_FAULT;
    h.cat = SEQ_TLC_TIMING;
    h.flags = SEQ_TLF_MSG;
    h.n = n;
    h.late = (int32_t)((need_ns + 999) / 1000);
    h.value = (double)with;   /* collided_with */
    (void)seq_tl_put(tl, &h, m);
}

/* The run's fault, set here (a stop_on category): the body stops at the executor's next look. */
static void stop_on(seq_run_t *r, seq_tl_t *tl, unsigned cat, unsigned step, const char *msg)
{
    if (r->failed) return;
    tl->stop_cat = (uint8_t)(cat + 1u);
    r->failed = true;
    r->fault_step = (uint16_t)step;
    r->fault_id = SEQ_FM_NONE;
    r->fault_code[0] = 0;
    r->fcat = cat == SEQ_TLC_TIMING ? SEQ_FC_TIMING : SEQ_FC_NONE;
    snprintf(r->fault_msg, sizeof(r->fault_msg), "%.95s", msg);
}

/* Avoid a trip through the printf formatter per field on the worker.
   These counters are unsigned and need at most ten decimal digits. */
static void stat_u32(bp_emit_t *e, const char *prefix, uint32_t v)
{
    char digits[11], *p = digits + sizeof(digits);
    *--p = 0;
    do { *--p = (char)('0' + v % 10u); v /= 10u; } while (v);
    bp_emit_raw(e, prefix);
    bp_emit_raw(e, p);
}

/* The pod's own numbers for an op: its XIP session's begin (us) and reuse, the op's time, the serve estimate and how
   many queued commands the run answered between its steps. */
static void pod_stats(const seq_tl_args_t *a, uint32_t t0, bool push)
{
    const seq_run_t *r = a->r;
    const uint32_t op = r->h.ticks ? r->h.ticks(r->h.ctx) - t0 : 0u, us = SEQ_TICKS_PER_S / 1000000u;
    bp_emit_t *e = a->e;
    stat_u32(e, ",\"pod\":{\"xip_us\":", a->xip_us);
    bp_emit_raw(e, a->xip_reused ? ",\"reused\":true" : ",\"reused\":false");
    stat_u32(e, ",\"op_us\":", op / us);
    stat_u32(e, ",\"srv_est_us\":", seq_serve_est / us);
    stat_u32(e, ",\"srv_est_short_us\":", seq_serve_est_s / us);
    stat_u32(e, ",\"served\":", r->y_served);
    if (push) {
        stat_u32(e, ",\"gate_us\":", r->tl->gate_t / us);
        stat_u32(e, ",\"split_us\":", r->tl->split_t / us);
    }
    /* Slowest answer in us, then the head that prevented service (hw_worker_serve_light). */
    stat_u32(e, ",\"srv_parts_us\":[", r->y_parts[0] / 1000u);
    stat_u32(e, ",", r->y_parts[1] / 1000u);
    stat_u32(e, ",", r->y_parts[2] / 1000u);
    stat_u32(e, "],\"busy\":", r->y_busy);
    stat_u32(e, ",\"busy_kind\":", r->y_busy_kind);
    bp_emit_raw(e, ",\"busy_head\":");
    bp_emit_jstr(a->e, r->y_head);
    bp_emit_raw(a->e, "}");
}

static int op_push(seq_tl_args_t *a)
{
    seq_run_t *r = a->r;
    const uint32_t t0 = r->h.ticks ? r->h.ticks(r->h.ctx) : 0u;
    seq_tl_t *tl = r->tl;
    char rb[40];
    if (!tl_running(r) || tl->state != SEQ_TL_OPEN) return fail(a, SEQ_E_TL_STOPPED, tl_reason(r, rb, sizeof(rb)), 0, 0);
    const char *items = top(a->json, "items", NULL);
    if (!items || *items != '[') return fail(a, SEQ_E_OPTS, "items must be a list of {n, t_ns, bi, req}", 0, 0);
    /* the whole push first: numbering, times and room (refused whole, nothing queued). Each item is read here once:
       the plan below works from these (the pod's planning time is mostly reading JSON) */
    unsigned cnt = 0, fresh = 0;
    struct { const char *p, *e, *bi, *bie, *rq, *rqe; uint32_t n; uint64_t tk; bool md; } it[SEQ_TL_BATCH];
    {
        uint32_t want = tl->last_n + 1u;
        uint64_t last = tl->last_tick;
        const char *p = skip_ws(items + 1);
        while (*p == '{') {
            if (cnt == SEQ_TL_BATCH) return fail(a, SEQ_E_OPTS, "at most 8 items in one push", 0, 0);
            char nb[24];
            const char *nv = NULL, *ne = NULL, *tv = NULL, *te = NULL, *e = p + 1;
            it[cnt].bi = it[cnt].rq = NULL;
            it[cnt].md = false;
            {   /* the members of this item (top level of the item), then its end */
                const char *k, *mv, *me, *q;
                size_t kn;
                while ((q = member(e, &k, &kn, &mv, &me)) != NULL) {
                    e = q;
                    if (kn == 1 && *k == 'n') { nv = mv; ne = me; }
                    else if (kn == 4 && !memcmp(k, "t_ns", 4)) { tv = mv; te = me; }
                    else if (kn == 2 && !memcmp(k, "bi", 2)) { it[cnt].bi = mv; it[cnt].bie = me; }
                    else if (kn == 3 && !memcmp(k, "req", 3)) { it[cnt].rq = mv; it[cnt].rqe = me; }
                    else if (kn == 5 && !memcmp(k, "md_us", 5)) it[cnt].md = me - mv != 4 || memcmp(mv, "null", 4);
                }
                e = skip_ws(e);
                if (*e != '}') return fail(a, SEQ_E_OPTS, "items: a malformed item", 0, 0);
                e++;
            }
            if (!nv || !tv || (size_t)(ne - nv) >= sizeof(nb) || (size_t)(te - tv) >= sizeof(nb))
                return fail(a, SEQ_E_OPTS, "each item needs n and t_ns", 0, 0);
            memcpy(nb, nv, (size_t)(ne - nv)); nb[ne - nv] = 0;
            const uint32_t n = (uint32_t)strtoul(nb, NULL, 10);
            memcpy(nb, tv, (size_t)(te - tv)); nb[te - tv] = 0;
            const uint64_t t_ns = dec(nb);
            it[cnt].p = p; it[cnt].e = e; it[cnt].n = n; it[cnt].tk = t_ns / NS_TICK;
            if (n >= want) {
                if (n != want) return fail(a, SEQ_E_TL_GAP, "", (int32_t)n, (int32_t)want);
                if (t_ns % NS_TICK) return fail(a, SEQ_E_OPTS, "t_ns must be a multiple of 4", 0, 0);
                const uint64_t tk = t_ns / NS_TICK;
                if (tk < last) return fail(a, SEQ_E_TIME_BACKWARDS, "an item's t_ns is earlier than the item before it", (int32_t)n, 0);
                last = tk;
                want++;
                fresh++;
            }
            cnt++;
            p = skip_ws(e);
            if (*p == ',') p = skip_ws(p + 1);
        }
        if (*p != ']') return fail(a, SEQ_E_OPTS, "items must be a list of objects", 0, 0);
        const uint32_t free_ = tl->depth - (tl->head - tl->tail);
        if (fresh > free_) return fail(a, SEQ_E_TL_FULL, "", (int32_t)free_, 0);
    }
    /* the plan's table: the queued items' (or the live one when the ring is empty) */
    const bool resync = tl->head == tl->tail && !tl->busy;
    if (resync) tl->unknown = 0;
    if (a->plan) a->plan(tl, resync ? SEQ_TL_PLAN_RESYNC : SEQ_TL_PLAN_BEGIN);
    const uint64_t now_tick = a->now_us > a->epoch_us ? (a->now_us - a->epoch_us) * (SEQ_TICKS_PER_S / 1000000u) : 0u;
    const uint32_t p0 = r->h.ticks ? r->h.ticks(r->h.ctx) : 0u;   /* the plan's time (plan_us) */
    tl->gate_t = tl->split_t = 0;
    if (++tl->pushes == 0) tl->pushes = 1;   /* 0: no push (memo_t.gated) */
    bp_emit_raw(a->e, "\"refused\":[");
    bool first = true;
    char req[SEQ_PLAN_REQ_MAX];
    for (unsigned ii = 0; ii < cnt; ii++) {
        const size_t il = (size_t)(it[ii].e - it[ii].p);
        char name[32] = "", verb[24], code[8] = "", why[SEQ_MSG_MAX] = "", ext[80] = "";
        const char *nm = NULL;   /* a refusal's name when it has no code of its own */
        const uint32_t n = it[ii].n;
        const uint64_t tk = it[ii].tk;
        size_t rl = 0;
        int bi = -1;
        memo_t *mo = NULL;
        if (n <= tl->last_n) { tl->dup++; continue; }   /* a resent push: already processed */
        tl->last_n = n;
        if (il >= SEQ_PLAN_REQ_MAX + 160u) { nm = "seq_bad_argument"; snprintf(why, sizeof(why), "the item is over %u bytes", SEQ_PLAN_REQ_MAX); goto refuse; }
        {
            const char *rv = it[ii].rq, *re = it[ii].rqe, *bv = it[ii].bi;
            if (bv && *bv == '"' && (size_t)(it[ii].bie - bv - 2) < sizeof(name)) { memcpy(name, bv + 1, (size_t)(it[ii].bie - bv - 2)); name[it[ii].bie - bv - 2] = 0; }
            if (!bv || (bi = builtin_of(name)) < 0) {
                nm = "seq_unknown_builtin"; snprintf(why, sizeof(why), "unknown built-in \"%.24s\"", name); goto refuse;
            }
            if (k_seq_names[bi].cls == SEQ_C_S || k_seq_names[bi].cls == SEQ_C_W) {
                nm = "seq_step_not_timed"; snprintf(why, sizeof(why), "%s cannot run on a timeline", name); goto refuse;
            }
            if (it[ii].md) {
                nm = "seq_not_supported_yet"; snprintf(why, sizeof(why), "max_duration on a timeline item is not supported yet"); goto refuse;
            }
            if (rv && (mo = memo_raw(tl, (unsigned)bi, rv, re, req, verb, sizeof(verb))) != NULL) rl = mo->len;   /* as one before */
            else if (!rv || !(rl = req_form(rv, re, req, sizeof(req), verb, sizeof(verb)))) {
                nm = "seq_bad_argument"; snprintf(why, sizeof(why), "req must be the command's JSON object (cmd first), at most %u bytes", SEQ_PLAN_REQ_MAX); goto refuse;
            }
            const char *bad = NULL;
            if (!mo && (mo = memo_of(tl, (unsigned)bi, req, rl, verb, &bad)) == NULL) { nm = "seq_bad_argument"; snprintf(why, sizeof(why), "%s: %s", name, bad); goto refuse; }
        }
        if (r->tk && task_clash(r, verb, req, n, why, sizeof(why), ext, sizeof(ext))) { snprintf(code, sizeof(code), "BP0114"); nm = "seq_resource_shared"; goto refuse; }
        {
            const unsigned k = tl->head & (tl->depth - 1u);
            const int rc = plan_item(r, tl, k, (unsigned)bi, req, rl, verb, mo, tk, code, sizeof(code), why, sizeof(why));
            if (rc != 0) { if (!code[0]) nm = rc == -2 ? "seq_too_long" : "seq_bad_argument"; goto refuse; }
            tl->slots[k].n = n;
            tl->slots[k].late = false;
            const uint64_t prev_tick = tl->last_tick;
            tl->last_tick = tk;
            tl->head++;
            seq_pstep_t *st = &r->steps[tl->base + k];
            if (st->level == SEQ_LV_BOUNDED && st->frame != SQ_NONE) {
                /* FPGA windows: an item at the same time as the one before chains after it (as a sequence's calls with no
                   sleep between them); one at another time that overlaps it runs late, said now (collided_with) */
                const int64_t pre = pre_ns(r, st);
                int64_t w0 = ns_of(st->t) - (int64_t)st->comp_ns - (int64_t)SEQ_GUARD_NS - pre;
                if (tl->fpga_n && w0 < tl->fpga_end_ns + (int64_t)SEQ_CHAIN_MARGIN_NS) {
                    const int64_t need = tl->fpga_end_ns + (int64_t)SEQ_CHAIN_MARGIN_NS - w0;
                    if (tk == prev_tick) {
                        const uint64_t d = (uint64_t)(need + (int64_t)SEQ_NS_PER_TICK - 1) / SEQ_NS_PER_TICK;
                        st->t += d;
                        st->xf |= SEQ_XF_CHAIN;
                        w0 += (int64_t)(d * SEQ_NS_PER_TICK);
                    } else {
                        put_collided(tl, n, tl->fpga_n, need);
                        w0 += need;   /* it runs after the one before it */
                    }
                }
                const int64_t end = w0 + pre + (int64_t)st->win_ns;
                if (!tl->fpga_n || end > tl->fpga_end_ns) { tl->fpga_end_ns = end; tl->fpga_n = n; }   /* the busiest end stays */
            }
            /* late: its window (bounded: the issue lead and the guard) has begun already */
            const uint64_t lead = st->level == SEQ_LV_BEST_EFFORT ? 0u : (st->comp_ns + SEQ_GUARD_NS) / NS_TICK;
            if (now_tick + lead > tk) {
                const int64_t late_us = now_tick > tk ? (int64_t)(now_tick - tk) / (int64_t)(SEQ_TICKS_PER_S / 1000000u) : 0;
                tl->late_arrivals++;
                tl->slots[k].late = true;   /* its late_arrival is its timing fault: not again when it runs */
                put_fault(tl, n, SEQ_TLC_TIMING, SEQ_TLF_LATE_ARR, late_us > INT32_MAX ? INT32_MAX : (int32_t)late_us, "", NULL);
                if (tl->stop & (1u << SEQ_TLC_TIMING)) stop_on(r, tl, SEQ_TLC_TIMING, tl->base + k, "a command arrived after its time (stop_on timing)");
            }
            continue;
        }
    refuse:
        tl->refused++;
        {
            char cb[8];
            if (code[0]) snprintf(cb, sizeof(cb), "%s", code);
            else if (nm && !strcmp(nm, "seq_unknown_builtin")) snprintf(cb, sizeof(cb), "BP0098");
            else if (nm && !strcmp(nm, "seq_not_supported_yet")) snprintf(cb, sizeof(cb), "BP0099");
            else if (nm && !strcmp(nm, "seq_step_not_timed")) snprintf(cb, sizeof(cb), "BP0101");
            else if (nm && !strcmp(nm, "seq_too_long")) snprintf(cb, sizeof(cb), "BP0103");
            else snprintf(cb, sizeof(cb), "BP0100");
            bp_emit(a->e, "%s{\"n\":%lu,\"code\":\"%s\",\"name\":", first ? "" : ",", (unsigned long)n, cb);
            bp_emit_jstr(a->e, nm ? nm : "");
            bp_emit_raw(a->e, ",\"message\":");
            bp_emit_jstr(a->e, why);
            bp_emit_raw(a->e, ext);
            bp_emit_raw(a->e, "}");
            first = false;
            /* a refused item is a step_error: the timeline stops when stop_on has it */
            if (tl->stop & (1u << SEQ_TLC_STEP_ERROR)) stop_on(r, tl, SEQ_TLC_STEP_ERROR, tl->base, why);
        }
    }
    if (a->plan) a->plan(tl, SEQ_TL_PLAN_END);
    char b1[24];
    const uint32_t pt = r->h.ticks ? r->h.ticks(r->h.ctx) - p0 : 0u;
    bp_emit(a->e, "],\"acc\":%lu,\"free\":%u,\"now_us\":%s,\"state\":\"%s\",\"plan_us\":%lu", (unsigned long)tl->last_n,
            (unsigned)(tl->depth - (tl->head - tl->tail)), u64s(a->now_us, b1), tl_state(r), (unsigned long)(pt / (SEQ_TICKS_PER_S / 1000000u)));
    if (!tl_running(r)) { bp_emit_raw(a->e, ",\"reason\":"); bp_emit_jstr(a->e, tl_reason(r, rb, sizeof(rb))); }
    pod_stats(a, t0, true);
    return 0;
}

/* ---- poll ---- */

static seq_tlr_t rec_at(const seq_tl_t *tl, unsigned at) { seq_tlr_t h; memcpy(&h, tl->ob + at, sizeof(h)); return h; }
static uint16_t rec_len(const seq_tl_t *tl, unsigned at) { uint16_t n; memcpy(&n, tl->ob + at, 2); return n; }
static uint8_t rec_kind(const seq_tl_t *tl, unsigned at) { return tl->ob[at + 2u]; }

/* The records from `at` to the outbox's end, at most `budget` bytes of JSON: the first `o` left out (0: none). */
static unsigned next_rec(const seq_tl_t *tl, unsigned at)
{
    at += rec_len(tl, at);
    if (at != tl->ob_wr && at < tl->ob_cap && rec_kind(tl, at) == SEQ_TLR_SKIP) at = 0;
    if (at >= tl->ob_cap) at = 0;
    return at;
}
static unsigned first_rec(const seq_tl_t *tl)
{
    unsigned at = tl->ob_rd;
    if (at != tl->ob_wr && (at >= tl->ob_cap || rec_kind(tl, at) == SEQ_TLR_SKIP)) at = 0;
    return at;
}

static const char *const k_lv[] = { "best_effort", "bounded", "hard" };
static const char *const k_cat[] = { "step_error", "timing", "monitor", "check", "fail", "wait_timeout", "deadline" };

/* A record's out (out) or its fault (!out): an item's (SEQ_TLR_ITEM) or a push's fault (SEQ_TLR_FAULT). */
static void emit_rec(seq_tl_args_t *a, const seq_tlr_t *h, const char *text, bool out, bool *first)
{
    bp_emit_t *e = a->e;
    char b1[24];
    if (out) {
        bp_emit(e, "%s{\"o\":%lu,\"n\":%lu,\"ok\":%s,\"issued_ns\":%s,\"late_ns\":%ld,\"level\":\"%s\"", *first ? "" : ",", (unsigned long)h->o * 2u + 1u,
                (unsigned long)h->n, (h->flags & SEQ_TLF_OK) ? "true" : "false", i64s(h->issued_ns, b1), (long)h->late, k_lv[h->cat < 3u ? h->cat : 0]);
        if (h->code[0]) { bp_emit_raw(e, ",\"code\":"); bp_emit_jstr(e, h->code); }
        if (h->flags & SEQ_TLF_DATA) { bp_emit_raw(e, ",\"data\":"); bp_emit_raw(e, text); }
        else if ((h->flags & SEQ_TLF_VALUE) && h->bi < SEQ_NBUILTIN && k_seq_def[h->bi].value_key) {
            char nb[40];
            const char *key = k_seq_def[h->bi].value_key;
            seq_fmt_num(h->value, nb, sizeof(nb));
            bp_emit(e, ",\"data\":{\"%s\":%s", key, nb);
            if (!strcmp(key, "mv")) { seq_fmt_num(h->value >= 0 ? (double)(int64_t)(h->value * 1000.0 + 0.5) : -(double)(int64_t)(-h->value * 1000.0 + 0.5), nb, sizeof(nb)); bp_emit(e, ",\"uv\":%s", nb); }
            bp_emit_raw(e, "}");
        }
        bp_emit_raw(e, "}");
    } else {
        const bool item = h->kind == SEQ_TLR_ITEM;
        const unsigned cat = item ? ((h->flags & SEQ_TLF_OK) ? SEQ_TLC_TIMING : SEQ_TLC_STEP_ERROR) : h->cat;
        const long late = item ? (long)(h->late / 1000) : (long)h->late;
        bp_emit(e, "%s{\"o\":%lu,\"cat\":\"%s\",\"%s\":%lu,", *first ? "" : ",", (unsigned long)h->o * 2u,
                k_cat[cat < sizeof(k_cat) / sizeof(k_cat[0]) ? cat : 0], !item && (h->flags & SEQ_TLF_GUARD) ? "line" : "n", (unsigned long)h->n);
        if (!item && (h->flags & SEQ_TLF_GUARD)) {
            if (h->bi) bp_emit(e, "\"m\":%u,", h->bi - 1u);
            if (h->pin > 0) bp_emit(e, "\"task\":%d,", h->pin);
        }
        bp_emit_raw(e, "\"code\":");
        bp_emit_jstr(e, h->code);
        bp_emit_raw(e, ",\"message\":");
        if (h->flags & SEQ_TLF_MSG) bp_emit_jstr(e, text);
        else if (h->fm) bp_emit_jstr(e, seq_fm_text(h->fm));
        else if (cat == SEQ_TLC_TIMING && !(h->flags & SEQ_TLF_LATE_ARR)) bp_emit_jstr(e, "the command ran later than its timing level's bound");
        else bp_emit_jstr(e, "");
        if (cat == SEQ_TLC_TIMING) bp_emit(e, ",\"late_us\":%ld", late);
        if (h->flags & SEQ_TLF_LATE_ARR) bp_emit_raw(e, ",\"late_arrival\":true");
        if (!item && cat == SEQ_TLC_TIMING && h->value > 0) bp_emit(e, ",\"collided_with\":%lu", (unsigned long)h->value);
        if (h->flags & SEQ_TLF_BROKEN) bp_emit_raw(e, ",\"guarantee_broken\":true");
        bp_emit_raw(e, "}");
    }
    *first = false;
}

static int op_poll(seq_tl_args_t *a)
{
    seq_run_t *r = a->r;
    const uint32_t t0 = r->h.ticks ? r->h.ticks(r->h.ctx) : 0u;
    seq_tl_t *tl = r->tl;
    char nb[24];
    if (!bp_json_get(a->json, "ack", nb, sizeof(nb))) return fail(a, SEQ_E_OPTS, "ack required (the last o read, 0 at first)", 0, 0);
    const uint32_t ack = (uint32_t)strtoul(nb, NULL, 10);
    if (r->nmon || r->tk) guard_faults(r, tl);
    /* free what the client has */
    while (tl->ob_rd != tl->ob_wr) {
        const unsigned at = first_rec(tl);
        if (at == tl->ob_wr) break;
        const seq_tlr_t h = rec_at(tl, at);
        if (h.o * 2u + (h.kind == SEQ_TLR_ITEM && (h.flags & SEQ_TLF_OUT) ? 1u : 0u) > ack) { tl->ob_rd = (uint16_t)at; break; }
        tl->ob_rd = (uint16_t)(at + h.len);
    }
    if (tl->ob_rd == tl->ob_wr) tl->ob_rd = tl->ob_wr = 0;
    /* what fits this reply: the same records in both lists (the client acks the highest o it saw) */
    size_t budget = a->e->cap > a->e->len + 260u ? a->e->cap - a->e->len - 260u : 0u;
    unsigned cut = tl->ob_wr, at = first_rec(tl);
    bool more = false;
    for (; at != tl->ob_wr; at = next_rec(tl, at)) {
        const seq_tlr_t h = rec_at(tl, at);
        const char *text = (const char *)tl->ob + at + sizeof(seq_tlr_t);
        const size_t tn = (h.flags & (SEQ_TLF_DATA | SEQ_TLF_MSG)) ? strlen(text) : 0u;
        const size_t need = (h.kind == SEQ_TLR_ITEM && (h.flags & SEQ_TLF_FAULT) && (h.flags & SEQ_TLF_OUT) ? 340u : 170u) +
                            ((h.flags & SEQ_TLF_DATA) ? tn : 2u * tn) + (h.fm ? 260u : 0u);
        if (need > budget) { cut = at; more = true; break; }
        budget -= need;
    }
    char b1[24];
    bp_emit(a->e, "\"now_us\":%s,\"done\":%lu,\"out\":[", u64s(a->now_us, b1), (unsigned long)tl->done_n);
    for (int pass = 0; pass < 2; pass++) {
        bool first = true;
        for (at = first_rec(tl); at != tl->ob_wr && at != cut; at = next_rec(tl, at)) {
            const seq_tlr_t h = rec_at(tl, at);
            const bool out = pass == 0;
            if (out ? !(h.kind == SEQ_TLR_ITEM && (h.flags & SEQ_TLF_OUT)) : (h.kind == SEQ_TLR_ITEM && !(h.flags & SEQ_TLF_FAULT))) continue;
            emit_rec(a, &h, (const char *)tl->ob + at + sizeof(seq_tlr_t), out, &first);
        }
        if (pass == 0) bp_emit_raw(a->e, "],\"faults\":[");
    }
    char rb[40];
    bp_emit(a->e, "],\"more\":%s,\"state\":\"%s\",\"reason\":", more ? "true" : "false", tl_state(r));
    bp_emit_jstr(a->e, tl_reason(r, rb, sizeof(rb)));
    bp_emit(a->e, ",\"lost\":%lu,\"skipped\":%lu", (unsigned long)tl->lost, (unsigned long)tl->skipped);
    pod_stats(a, t0, false);
    return 0;
}

/* ---- close ---- */

static int op_close(seq_tl_args_t *a)
{
    seq_run_t *r = a->r;
    seq_tl_t *tl = r->tl;
    const bool drain = !bp_json_get(a->json, "drain", (char[8]){0}, 8) || bp_json_flag(a->json, "drain");
    if (tl_running(r)) {
        if (drain) tl->state = SEQ_TL_CLOSING;
        else a->rc = 1;   /* the caller aborts the run (the abort flag): the queue is dropped, then finally */
    }
    bp_emit(a->e, "\"closing\":true,\"done\":%lu", (unsigned long)tl->done_n);
    return 0;
}

static int tl_op(seq_tl_args_t *a);

/* The op, its refusal into a->fail (here, not in seq_cmd.c: resident flash). */
int seq_tl_op(seq_tl_args_t *a)
{
    const int rc = tl_op(a);
    seq_fail_t *f = (seq_fail_t *)a->fail;
    if (rc == 0 || !f) return rc;
    if (a->code == SEQ_E_OPTS) { f->kind = SEQ_X_BAD; snprintf(f->msg, sizeof(f->msg), "%s", a->msg); return rc; }
    if (a->code == SEQ_TL_E_OPTION) { f->kind = SEQ_X_TL_OPT; snprintf(f->err.bp, sizeof(f->err.bp), "%s", k_opt[a->a]); snprintf(f->msg, sizeof(f->msg), "%s", a->msg); return rc; }
    f->kind = SEQ_X_ERR; f->err.code = a->code; f->err.step = (int16_t)a->a; f->err.other = (int16_t)a->b;
    f->tl_n = true; f->tl_a = a->a; f->tl_b = a->b;   /* item numbers pass 32767 (65 s at 2 ms) */
    snprintf(f->err.msg, sizeof(f->err.msg), "%s", a->msg);
    return rc;
}

static int tl_op(seq_tl_args_t *a)
{
    a->code = 0;
    a->msg[0] = 0;
    a->rc = 0;
    if (a->op == SEQ_TL_OP_OPEN) return op_open(a);
    if (!a->r->tl) return fail(a, SEQ_E_OPTS, "the run is not a timeline", 0, 0);
    if (a->op == SEQ_TL_OP_NAMED) {
        char op[12];
        if (!bp_json_get(a->json, "op", op, sizeof(op))) op[0] = 0;
        a->op = !strcmp(op, "tl_push") ? SEQ_TL_OP_PUSH : !strcmp(op, "tl_poll") ? SEQ_TL_OP_POLL : !strcmp(op, "tl_close") ? SEQ_TL_OP_CLOSE : -1;
        if (a->op < 0) return fail(a, SEQ_E_OPTS, "op must be tl_push, tl_poll or tl_close", 0, 0);
    }
    if (a->op == SEQ_TL_OP_PUSH) return op_push(a);
    if (a->op == SEQ_TL_OP_POLL) return op_poll(a);
    return op_close(a);
}
