/* ============================================================================
 * seq_run.c — the executor and result of timed sequences (seq_run.h). Resident code: the compiler and prepare are in
 * the xip_seq image, this is the small part that has to run while commands are running.
 * ========================================================================== */
#include "seq_run.h"
#include "seq_tl.h"
#include "seq_clock.h"   /* SEQ_PATH_TEXT */
#include "seq_builtins.h"
#include "bp_json.h"
#include "b64url.h"
#include "sensor_def_int.h"   /* sd_parse_number */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Standard or URL base64, padding optional. */
int seq_b64_decode(const char *in, size_t n, uint8_t *out, size_t cap, size_t *out_len)
{
    while (n && in[n - 1] == '=') n--;
    if (n % 4 == 1) return -1;
    size_t o = 0;
    uint32_t acc = 0;
    unsigned bits = 0;
    for (size_t i = 0; i < n; i++) {
        const unsigned char c = (unsigned char)in[i];
        int v = c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : c >= '0' && c <= '9' ? c - '0' + 52
              : (c == '+' || c == '-') ? 62 : (c == '/' || c == '_') ? 63 : -1;
        if (v < 0) return -1;
        acc = (acc << 6) | (uint32_t)v;
        bits += 6;
        if (bits >= 8) { bits -= 8; if (o >= cap) return -1; out[o++] = (uint8_t)(acc >> bits); }
    }
    *out_len = o;
    return 0;
}


void seq_run_free(seq_run_t *r)
{
    if (!r->h.release) return;
    r->h.release(r->prog); r->h.release(r->pool); r->h.release(r->steps); r->h.release(r->res); r->h.release(r->reply); r->h.release(r->result);
    r->h.release(r->ostat); r->h.release(r->occ); r->h.release(r->rdata); r->h.release(r->tk); r->h.release(r->fsx); r->fsx = NULL; r->h.release(r->stx); r->h.release(r->tl); r->h.release(r->prints); r->prints = NULL; r->stx = NULL; r->ostat = NULL; r->occ = NULL; r->rdata = NULL;
    r->tk = NULL; r->tl = NULL;
    r->reply = NULL; r->prog = NULL; r->pool = NULL; r->steps = NULL; r->res = NULL; r->result = NULL;
}

/* ---- executor ---- */

/* Not on the timed path: small before fast. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif
SEQ_PATH_TEXT static uint64_t now_ext(seq_run_t *r)
{
    const uint32_t t = r->h.ticks(r->h.ctx);
    if (t < r->last_ticks) r->hi += 1ull << 32;
    r->last_ticks = t;
    return r->hi | t;
}

/* After a hook that can block (a command, idle, serve, sleep_until): now_ext sees at most one wrap of the counter
   (every 17.18 s) between two reads, so a longer stretch lost 17.18 s. The microsecond clock (h.us) since the last
   sync counts the wraps it missed. Not in now_ext: the spins read the counter in a tight loop. */
__attribute__((noinline, optimize("Os"))) static void clock_sync(seq_run_t *r)
{
    if (!r->h.us) return;
    const uint64_t now = now_ext(r);
    const uint32_t u = r->h.us();
    if (r->us_on) {
        const uint64_t want = (uint64_t)(uint32_t)(u - r->last_us) * (SEQ_TICKS_PER_S / 1000000u), have = now - r->sync_ext;
        if (want > have + (1ull << 31)) r->hi += ((want - have + (1ull << 31)) >> 32) << 32;
    }
    r->sync_ext = r->hi | r->last_ticks;
    r->last_us = u;
    r->us_on = true;
}

static int res_cb(void *ctx, unsigned step, double *out)
{
    const seq_run_t *r = ctx;
    if (step >= r->nsteps || r->res[step].ran != 1) return -1;
    if (r->pr_on && step >= r->post_next && r->steps[step].frame != SQ_NONE && r->steps[step].level != SEQ_LV_BEST_EFFORT) {
        ((seq_run_t *)r)->pr_pend = 1;   /* a print's read whose value comes with its post (not run yet) */
        return -1;
    }
    *out = r->res[step].value;
    return 0;
}

/* The run's first fault: a text (msg), or one of the result's (id, SEQ_FM_*: its text is not in internal flash). */
static void fault_as(seq_run_t *r, unsigned step, const char *code, const char *msg, uint8_t id)
{
    if (r->failed) return;
    r->failed = true;
    r->fault_step = (uint16_t)step;
    r->fault_id = id;
    snprintf(r->fault_code, sizeof(r->fault_code), "%s", code ? code : "");
    snprintf(r->fault_msg, sizeof(r->fault_msg), "%s", msg ? msg : "");
}
static void faultm(seq_run_t *r, unsigned step, uint8_t id) { fault_as(r, step, "", NULL, id); }

static bool reply_number(const char *reply, const char *key, double *out)
{
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(reply, pat);
    if (!p) return false;
    p += strlen(pat);
    char *end;
    double d = strtod(p, &end);
    if (end == p) return false;
    *out = d;
    return true;
}

static void parse_error(const char *reply, char *code, size_t ccap, char *msg, size_t mcap)
{
    code[0] = '\0'; msg[0] = '\0';
    const char *p = strstr(reply, "\"code\":\"");
    if (p) { p += 8; size_t n = 0; while (p[n] && p[n] != '"' && n < ccap - 1u) { code[n] = p[n]; n++; } code[n] = '\0'; }
    p = strstr(reply, "\"error\":\"");
    if (!p) p = strstr(reply, "\"message\":\"");
    if (p) { p = strchr(p + 2, ':') + 2; size_t n = 0; while (p[n] && p[n] != '"' && n < mcap - 1u) { msg[n] = p[n]; n++; } msg[n] = '\0'; }
}

static int32_t to_us(uint64_t t) { return (int32_t)(t * 1000000ull / SEQ_TICKS_PER_S); }

/* The numbers of a condition that depends on a read (the checks prepare could not settle). The same
   operators and rounding as seq_eval.c (test_seq_run.c compares the two); anything but numbers is an error. */
/* floor and rint (ties to even) are exactly seq_eval.c's dfloor and dround_even. */
#define dfloor floor
#define dround_even rint

/* depth SEQ_DV_OPS (a check that failed): when the expression ends in a comparison, out[0] and out[1] get its two
   operands instead, out[2] the operator, and the answer is SEQ_DV_OPS. */
#define SEQ_DV_OPS 0x100u
static int deval(const seq_run_t *r, uint16_t expr, unsigned depth, double *out)
{
    const uint8_t *rec = r->prog + expr;
    const uint8_t *ip = rec + 4, *end = rec + sq_u16(rec);
    double st[16];
    unsigned sp = 0;
    if ((depth & 0xFFu) > 8u || rec[2] != SQ_REC_EXPR) return SEQ_EV_ERR;
    while (ip < end && *ip != SQ_OP_END) {
        const unsigned op = *ip++;
        if (op == SQ_OP_FA) {   /* 1 while the fault set is on */
            const unsigned k = *ip++;
            if (sp >= 16u) return SEQ_EV_ERR;
            st[sp++] = r->fsx && ((r->fsx->on >> (k & 7u)) & 1u) ? 1.0 : 0.0;
            continue;
        }
        if (op == SQ_OP_SD) {   /* 1 once the last stimulus started on that one's target has ended */
            const unsigned k = *ip++;
            if (sp >= 16u) return SEQ_EV_ERR;
            st[sp++] = seq_stim_done(r, k) ? 1.0 : 0.0;
            continue;
        }
        if (op == SQ_OP_K || op == SQ_OP_P || op == SQ_OP_L || op == SQ_OP_RES || op == SQ_OP_I || op == SQ_OP_V) {
            if (sp >= 16u) return SEQ_EV_ERR;
            double *v = &st[sp++];
            if (op == SQ_OP_V) {
                const unsigned slot = *ip++;
                if (slot >= SQ_VARS_MAX || !((r->vset >> slot) & 1u)) return SEQ_EV_ERR;
                *v = r->vval[slot];
            } else if (op == SQ_OP_I) {
                const unsigned slot = *ip++;
                if (slot >= SQ_NEST_MAX) return SEQ_EV_ERR;
                *v = (double)r->lv[slot];
            } else if (op == SQ_OP_K) {
                const uint8_t *c = r->prog + sq_u16(ip); ip += 2;
                if (c[2] != SQ_REC_NUM) return SEQ_EV_ERR;
                memcpy(v, c + 4, 8);
            } else if (op == SQ_OP_P) {
                const unsigned i = *ip++;
                if (i >= r->prog[12] || r->params[i].t != SQ_TY_NUM) return SEQ_EV_ERR;
                *v = r->params[i].num;
            } else if (op == SQ_OP_L) {
                const unsigned i = *ip++;
                if (i >= r->nlocals || r->locals[i] == SQ_NONE) return SEQ_EV_ERR;
                if (deval(r, r->locals[i], (depth & 0xFFu) + 1u, v) != SEQ_EV_OK) return SEQ_EV_ERR;
            } else {
                const unsigned step = sq_u16(ip); ip += 2;
                if (res_cb((void *)r, step, v) != 0) return SEQ_EV_ERR;
            }
            continue;
        }
        if (op == SQ_OP_NEG || op == SQ_OP_NOT || op == SQ_OP_ABS || op == SQ_OP_BINV || (op == SQ_OP_ROUND && ip[0] == 1u)) {
            if (op == SQ_OP_ROUND) ip++;
            if (sp < 1u) return SEQ_EV_ERR;
            double *a = &st[sp - 1u];
            if (op == SQ_OP_BINV) { if (sq_bitop(op, *a, 0.0, a) != 0) return SEQ_EV_ERR; continue; }
            *a = op == SQ_OP_NOT ? (*a == 0.0 ? 1.0 : 0.0) : op == SQ_OP_NEG ? -*a : op == SQ_OP_ABS ? (*a < 0 ? -*a : *a) : dround_even(*a);
            continue;
        }
        if (op == SQ_OP_ROUND || op == SQ_OP_MIN || op == SQ_OP_MAX) {
            const unsigned n = *ip++;
            if (n == 0u || sp < n) return SEQ_EV_ERR;
            double *a = &st[sp - n], x = a[0];
            if (op == SQ_OP_ROUND) {
                double scale = 1.0;
                if (a[1] < -15.0 || a[1] > 15.0) return SEQ_EV_ERR;
                for (int d = (int)(a[1] < 0 ? -a[1] : a[1]); d > 0; d--) scale *= 10.0;
                x = a[1] >= 0 ? dround_even(a[0] * scale) / scale : dround_even(a[0] / scale) * scale;
            } else {
                for (unsigned i = 1; i < n; i++) if (op == SQ_OP_MIN ? a[i] < x : a[i] > x) x = a[i];
            }
            sp -= n - 1u;
            st[sp - 1u] = x;
            continue;
        }
        if (sp < 2u) return SEQ_EV_ERR;
        const double y = st[--sp], x = st[sp - 1u];
        if ((depth & SEQ_DV_OPS) && sp == 1u && (ip >= end || *ip == SQ_OP_END) && op >= SQ_OP_EQ && op <= SQ_OP_GE) {
            out[0] = x; out[1] = y; out[2] = (double)op;
            return (int)SEQ_DV_OPS;
        }
        double q = 0;
        switch (op) {
        case SQ_OP_AND: q = (x != 0.0 && y != 0.0); break;
        case SQ_OP_OR: q = (x != 0.0 || y != 0.0); break;
        case SQ_OP_EQ: q = x == y; break;
        case SQ_OP_NE: q = x != y; break;
        case SQ_OP_ADD: q = x + y; break;
        case SQ_OP_SUB: q = x - y; break;
        case SQ_OP_MUL: q = x * y; break;
        case SQ_OP_DIV: if (y == 0.0) return SEQ_EV_ERR; q = x / y; break;
        case SQ_OP_FDIV: if (y == 0.0) return SEQ_EV_ERR; q = dfloor(x / y); break;
        case SQ_OP_MOD: if (y == 0.0) return SEQ_EV_ERR; q = x - y * dfloor(x / y); break;
        case SQ_OP_POW: q = sd_pow(x, y); if (q != q) return SEQ_EV_ERR; break;
        case SQ_OP_LT: q = x < y; break;
        case SQ_OP_LE: q = x <= y; break;
        case SQ_OP_GT: q = x > y; break;
        case SQ_OP_GE: q = x >= y; break;
        case SQ_OP_BAND: case SQ_OP_BOR: case SQ_OP_BXOR: case SQ_OP_SHL: case SQ_OP_SHR:
            if (sq_bitop(op, x, y, &q) != 0) return SEQ_EV_ERR;
            break;
        default: return SEQ_EV_ERR;
        }
        if (q != q || q > 1.0e308 || q < -1.0e308) return SEQ_EV_ERR;
        st[sp - 1u] = q;
    }
    if (sp != 1u) return SEQ_EV_ERR;
    *out = st[0];
    return SEQ_EV_OK;
}

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif

#if defined(__GNUC__) && !defined(__clang__)
#define SEQ_HOT __attribute__((optimize("O2")))
#else
#define SEQ_HOT
#endif
#if defined(__GNUC__) && !defined(__clang__)
#define SEQ_COLD __attribute__((noinline, optimize("Os")))
#elif defined(__GNUC__)
#define SEQ_COLD __attribute__((noinline))
#else
#define SEQ_COLD
#endif
/* A run-time argument's number as JSON text (no printf: newlib-nano has no floats). Its length, 0 when it cannot be
   written (not finite, too large for the command). */
static size_t dyn_num(double v, const seq_dyn_t *d, char *out)
{
    if (d->fmt == SEQ_DYN_BOOL) { memcpy(out, v != 0.0 ? "true" : "false", v != 0.0 ? 4u : 5u); return v != 0.0 ? 4u : 5u; }
    if (d->fmt == SEQ_DYN_BOOL01) { out[0] = v != 0.0 ? '1' : '0'; return 1; }
    if (d->scale) v *= (double)d->scale;
    if (!(v > -1e15 && v < 1e15)) return 0;
    size_t n = 0;
    if (v < 0) { out[n++] = '-'; v = -v; }
    uint64_t ip, fr = 0;
    if (d->fmt == SEQ_DYN_INT) ip = (uint64_t)(v + 0.5);   /* half away from zero, as prepare's */
    else {
        ip = (uint64_t)v;
        fr = (uint64_t)((v - (double)ip) * 1e9 + 0.5);
        if (fr >= 1000000000u) { ip++; fr -= 1000000000u; }
    }
    char t[20];
    unsigned k = 0;
    do { t[k++] = (char)('0' + ip % 10u); ip /= 10u; } while (ip);
    while (k) out[n++] = t[--k];
    if (fr) {
        out[n++] = '.';
        for (uint64_t p = 100000000u; p && fr; p /= 10u) { out[n++] = (char)('0' + fr / p); fr %= p; }
    }
    if (n == 1 && out[0] == '-') return 0;
    if (n == 2 && out[0] == '-' && out[1] == '0') { out[0] = '0'; n = 1; }   /* no -0 */
    return n;
}

/* The request of a call with run-time arguments: its template with the numbers in place. 0, or -1 (an argument could
   not be evaluated or written). */
static int dyn_req(const seq_run_t *r, const seq_pstep_t *st, char *out, size_t cap)
{
    const char *tp = r->pool + st->req_off;
    const unsigned n = (uint8_t)r->pool[st->dyn - 1u];
    size_t o = 0;
    for (size_t p = 0; p < st->req_len; p++) {
        unsigned q = 0;
        seq_dyn_t d;
        for (; q < n; q++) { memcpy(&d, r->pool + st->dyn - 1u + 4u + q * sizeof(seq_dyn_t), sizeof(d)); if (d.pos == p) break; }
        if (o + 28u >= cap) return -1;   /* dyn_num writes up to 26 characters (sign, 15 digits, point, 9 decimals) */
        if (q < n) {
            double v;
            if (deval(r, d.expr, 0, &v) != SEQ_EV_OK) return -1;
            const size_t k = dyn_num(v, &d, out + o);
            if (!k) return -1;
            o += k;
        } else out[o++] = tp[p];
    }
    out[o] = '\0';
    return 0;
}

/* A reply step's data object, kept for the result (as the command returns it): its offset + 1 in fpga_ts (a best-effort
   call has no other use for it). Left out when the store is full. */
/* The reply's data object: its start in *d and its length, 0 none. */
static size_t data_obj(const char *reply, const char **out)
{
    const char *d = strstr(reply, "\"data\":{");
    if (!d) return 0;
    d += 7;
    *out = d;
    size_t n = 0;
    int depth = 0;
    bool str = false;
    for (;; n++) {
        const char c = d[n];
        if (!c) return 0;
        if (str) { if (c == '\\' && d[n + 1]) n++; else if (c == '"') str = false; continue; }
        if (c == '"') str = true;
        else if (c == '{' || c == '[') depth++;
        else if ((c == '}' || c == ']') && --depth == 0) return n + 1u;
    }
}
static void keep_data(seq_run_t *r, seq_sres_t *rs, const char *reply)
{
    const char *d = NULL;
    const size_t n = data_obj(reply, &d);
    if (!n) return;
    if (!r->rdata && r->h.alloc) r->rdata = r->h.alloc(SEQ_RDATA_MAX);
    if (!r->rdata || r->rdata_len + n + 1u > SEQ_RDATA_MAX) return;
    memcpy(r->rdata + r->rdata_len, d, n);
    r->rdata[r->rdata_len + n] = '\0';
    rs->fpga_ts = (int64_t)r->rdata_len + 1;
    r->rdata_len = (uint16_t)(r->rdata_len + n + 1u);
}

/* A best-effort step (the whole handler at its time) or a check: not the masked path, small. */
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, optimize("Os")))
#endif
static void fs_switch(seq_run_t *r, unsigned k, bool on, unsigned at, uint8_t src);
static void md_update(seq_run_t *r);
static void stim_step(seq_run_t *r, const seq_pstep_t *st);
static void run_step(seq_run_t *r, unsigned i, int32_t late_us, uint64_t issued)
{
    const seq_pstep_t *st = &r->steps[i];
    seq_sres_t *rs = &r->res[i];
    rs->late_us = late_us;
    rs->late_ns = late_us > 2147483 ? INT32_MAX : late_us < -2147483 ? -INT32_MAX : late_us * 1000;   /* past 2.1 s: saturated */
    rs->issued_us = to_us(issued - r->t0);
    rs->ran = 1;
    if (st->kind == SQ_K_CALL) {
        char *reply = r->reply;
        reply[0] = '\0';
        const char *req = r->pool + st->req_off;
        char dq[SEQ_PLAN_REQ_MAX + 48u];
        if (st->dyn) {
            if (dyn_req(r, st, dq, sizeof(dq)) != 0) { rs->ran = 2; rs->end_us = rs->issued_us; faultm(r, i, SEQ_FM_ARG_EVAL); return; }
            req = dq;
        }
        r->h.exec(r->h.ctx, req, reply, SEQ_REPLY_MAX);
        clock_sync(r);
        rs->end_us = to_us(now_ext(r) - r->t0);
        if (!strstr(reply, "\"status\":\"ok\"")) {
            char code[8], msg[96];
            parse_error(reply, code, sizeof(code), msg, sizeof(msg));
            rs->ran = 2;
            snprintf(rs->code, sizeof(rs->code), "%s", code);
            fault_as(r, i, code, msg[0] ? msg : NULL, msg[0] ? SEQ_FM_NONE : SEQ_FM_REFUSED);
            return;
        }
        if (st->ret == SEQ_RET_VALUE) {
            double d;
            const char *key = r->pool + st->key_off;
            if (reply_number(reply, key, &d)) {
                if (st->vbit) d = (double)((((unsigned long)d) >> (st->pin > 0 ? st->pin - 1 : 0)) & 1ul);   /* bit la - 1 */
                rs->value = d * strtod(key + strlen(key) + 1u, NULL);
            } else {
                rs->ran = 2;
                faultm(r, i, SEQ_FM_NO_VALUE);
            }
        } else if (st->ret == SEQ_RET_REPLY) {
            rs->value = 1.0;
            if (i < r->nsteps) keep_data(r, rs, reply);   /* a timeline's item: its outbox record has it */
        }
    } else if (st->kind == SQ_K_CHECK) {
        double v = 0;
        int er;
        if (st->flags & SEQ_PF_CK_KNOWN) { er = (st->flags & SEQ_PF_CK_ERR) ? SEQ_EV_ERR : SEQ_EV_OK; v = (st->flags & SEQ_PF_CK_TRUE) ? 1.0 : 0.0; }
        else er = deval(r, st->expr, 0, &v);
        if (er != SEQ_EV_OK) { rs->ran = 2; faultm(r, i, SEQ_FM_CHECK_EVAL); }
        else if (v == 0.0) {
            rs->ran = 2;
            faultm(r, i, SEQ_FM_CHECK);
            double xy[3];   /* the comparison's two values and operator, for the message (seq_fm_text.h) */
            if (r->fault_step == i && st->expr != SQ_NONE && deval(r, st->expr, SEQ_DV_OPS, xy) == (int)SEQ_DV_OPS) {
                r->fault_msg[0] = 1;
                r->fault_msg[1] = (char)(uint8_t)xy[2];
                memcpy(r->fault_msg + 2, xy, 2u * sizeof(double));
            }
        }
    } else if (st->kind == SQ_K_FAIL) {
        rs->ran = 2;
        faultm(r, i, SEQ_FM_FAIL);
    } else if (st->kind == SQ_K_FSW) fs_switch(r, st->id, (st->flags & SQ_SF_ON) != 0u, i, SEQ_FSS_STEP);
    else if (st->kind == SQ_K_STIM || st->kind == SQ_K_STIM_STOP) stim_step(r, st);
}

/* ---- split steps ---- */

#define GUARD_TICKS ((uint64_t)SEQ_GUARD_NS * SEQ_TICKS_PER_S / 1000000000ull)
#define POST_GAP_TICKS ((uint64_t)SEQ_POST_GAP_NS * SEQ_TICKS_PER_S / 1000000000ull)
/* 4 ns a tick: a shift, not a 64-bit division (it runs between hard steps) */
SEQ_PATH_TEXT static uint64_t ns_ticks(uint32_t ns) { return ns / (uint32_t)(1000000000ull / SEQ_TICKS_PER_S); }
static int32_t ticks_ns(uint64_t t) { const uint32_t k = 1000000000u / (uint32_t)SEQ_TICKS_PER_S; return t > (uint64_t)INT32_MAX / k ? INT32_MAX : (int32_t)(t * k); }   /* saturated past 2.1 s */
/* ticks to us: a 32-bit division when it fits (the hard steps' path, a step's issued_us a tick before t0 too),
   else the 64-bit one (a libgcc call off the cached path) */
SEQ_PATH_TEXT static int32_t sto_us(int64_t t)
{
    if (t >= 0 && t <= 0xFFFFFFFFll) return (int32_t)((uint32_t)t / (uint32_t)(SEQ_TICKS_PER_S / 1000000u));
    if (t < 0 && t >= -0xFFFFFFFFll) return -(int32_t)((uint32_t)-t / (uint32_t)(SEQ_TICKS_PER_S / 1000000u));
    return (int32_t)(t * 1000000ll / (int64_t)SEQ_TICKS_PER_S);
}
SEQ_PATH_TEXT static const seq_frame_t *frame_at(const seq_run_t *r, uint16_t off) { return (const seq_frame_t *)(const void *)(r->pool + off); }

/* A read's raw number as the result has it (as run_step scales the reply's). */
SEQ_COLD static double scaled(const seq_run_t *r, const seq_pstep_t *st, double v)
{
    const char *key = r->pool + st->key_off;
    if (st->vbit) v = (double)((((unsigned long)v) >> (st->pin > 0 ? st->pin - 1 : 0)) & 1ul);
    return v * strtod(key + strlen(key) + 1u, NULL);
}

static void post_one(seq_run_t *r, uint16_t off, unsigned step)
{
    char why[160];
    why[0] = '\0';
    const seq_frame_t *f = frame_at(r, off);
    double v = 0;
    if (r->h.split_post && r->h.split_post(r->h.ctx, f, &v, why, sizeof(why)) != 0) {
        if (f->flags & (SEQ_FF_VALUE | SEQ_FF_PRE)) r->res[step].ran = 2;   /* a tail that fails: the step failed */
        fault_as(r, step, "", why[0] ? why : NULL, why[0] ? SEQ_FM_NONE : SEQ_FM_PIN_TABLE);
    } else if ((f->flags & SEQ_FF_VALUE) && r->steps[step].ret == SEQ_RET_VALUE) r->res[step].value = scaled(r, &r->steps[step], v);
}

/* A transfer still running after its window (an I2C power write): poll it with interrupts on, once or (wait)
   to its end. Its end is the step's end_us; a failure or the time running out is the step's fault. */
SEQ_PATH_TEXT static void async_poll(seq_run_t *r, bool wait)
{
    while (r->async >= 0) {
        const bool late = now_ext(r) > r->async_dl;
        const int rc = r->h.split_poll ? r->h.split_poll(r->h.ctx, late) : -1;
        if (rc == 1) { if (!wait) return; continue; }
        const unsigned i = (unsigned)r->async;
        r->async = -1;
        r->res[i].end_us = sto_us((int64_t)(now_ext(r) - r->t0));
        if (rc != 0) {
            r->res[i].ran = 2;
            faultm(r, i, late ? SEQ_FM_I2C_LATE : SEQ_FM_I2C_FAIL);
        }
    }
}

/* The post operations of the bounded steps that ran (the state their handlers record), in order. Not while a
   transfer still runs: its step's state counts only once it ended well. */
static void posts(seq_run_t *r)
{
    if (r->async >= 0 || (!r->trig_post && r->post_next >= r->next)) return;
    const uint64_t t0 = now_ext(r);
    bool any = false;
    if (r->trig_post) { r->trig_post = false; post_one(r, r->trig_frame, r->post_next); any = true; }
    for (; r->post_next < r->next; r->post_next++) {
        const seq_pstep_t *st = &r->steps[r->post_next];
        if (st->frame != SQ_NONE && st->level != SEQ_LV_BEST_EFFORT && r->res[r->post_next].ran == 1) { post_one(r, st->frame, r->post_next); any = true; }
    }
    if (any) {
        const uint32_t ns = (uint32_t)((now_ext(r) - t0) * 1000000000ull / SEQ_TICKS_PER_S);
        if (ns > r->post_max_ns) r->post_max_ns = ns;
    }
}

/* A step before `next` whose post is still to run arms the same capture as f (its value is in the buffer f's arming
   overwrites). */
static bool pre_pending(const seq_run_t *r, const seq_frame_t *f)
{
    for (unsigned i = r->post_next; i < r->next; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->frame == SQ_NONE || st->level == SEQ_LV_BEST_EFFORT || r->res[i].ran != 1) continue;
        const seq_frame_t *g = frame_at(r, st->frame);
        if ((g->flags & SEQ_FF_PRE) && g->res == f->res) return true;
    }
    return r->trig_post;
}

/* The ticks until the next bounded step's masked window opens (from r->next on), UINT64_MAX when none
   is in this section: the post operations wait while that is closer than SEQ_POST_GAP_NS. */
SEQ_PATH_TEXT static uint64_t next_window(const seq_run_t *r, uint64_t now)
{
    if (r->phase != SEQ_PH_BODY) return UINT64_MAX;
    for (unsigned i = r->next; i < r->pend; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->level == SEQ_LV_BEST_EFFORT || st->frame == SQ_NONE) continue;
        const uint64_t w = r->t0 + st->t - ns_ticks(st->comp_ns + (st->level == SEQ_LV_HARD ? st->win_ns + SEQ_HARD_PREP_NS : SEQ_GUARD_NS));
        return w > now ? w - now : 0;
    }
    return UINT64_MAX;
}

/* print() (4.1.0): not timed, so it never waits for its time and never delays a step. It runs as soon as the step
   before it is done, in the slack before the next one, records its planned time and copies its numbers (constants,
   parameters, loop variables, variables, reads: cheap). Only the post operations (several us each: a bounded read's
   value) wait for a window SEQ_PRINT_ROOM_NS or more away; a value that needs one not run yet is marked (miss, "?" in
   the text). The buffer is the planner's (seq_prep.c); seq_result.c formats the line. */
static void print_now(seq_run_t *r, uint64_t now)
{
    const unsigned i = r->next++;
    const seq_pstep_t *st = &r->steps[i];
    seq_sres_t *rs = &r->res[i];
    const uint64_t at = r->phase ? r->t0 + st->t : now;
    rs->ran = 1;
    rs->issued_us = rs->end_us = to_us(at - r->t0);
    if (!r->prints || r->nprint >= SEQ_PRINTS_MAX) { if (r->prints_dropped != UINT32_MAX) r->prints_dropped++; return; }
    seq_print_t *p = &r->prints[r->nprint++];
    p->t_us = r->phase == 1u ? to_us(at - r->t0b) : rs->issued_us;
    p->step = (uint16_t)i; p->mask = p->miss = 0;
    if (next_window(r, now) >= ns_ticks(SEQ_PRINT_ROOM_NS)) posts(r);
    const uint8_t *rec = r->prog + st->req_off;
    r->pr_on = 1;
    for (unsigned k = 0, j = 0; k < rec[12] && j < 4u; k++) {
        r->pr_pend = 0;
        if (deval(r, sq_u16(rec + 16 + 2u * k), 0, &p->v[j]) == SEQ_EV_OK) { p->mask |= (uint8_t)(1u << k); j++; }
        else if (r->pr_pend) p->miss |= (uint8_t)(1u << k);
    }
    r->pr_on = 0;
}

/* Back to low after the body (done, failed or aborted): the next run starts from the same level. */
static void mark_reset(seq_run_t *r)
{
    if (!r->mark_dirty || r->pre_frame == SQ_NONE || !r->h.split_exec) return;
    r->mark_dirty = false;
    const uint32_t m = r->h.mask ? r->h.mask(r->h.ctx) : 0u;
    const int rc = r->h.split_exec(r->h.ctx, frame_at(r, r->pre_frame));
    if (r->h.unmask) r->h.unmask(r->h.ctx, m);
    if (rc == 0) post_one(r, r->pre_frame, r->next < r->nsteps ? r->next : 0);
    else faultm(r, r->next < r->nsteps ? r->next : 0, SEQ_FM_MARK);
}

/* Unmasked until `target - guard`, then masked: wait for target, write the frame, unmask. */
SEQ_HOT static int run_split(seq_run_t *r, uint16_t off, uint64_t target, seq_sres_t *rs)
{
    uint64_t now = now_ext(r);
    while (now + GUARD_TICKS < target) { async_poll(r, false); now = now_ext(r); }
    const uint32_t m = r->h.mask ? r->h.mask(r->h.ctx) : 0u;
    const uint64_t w0 = now_ext(r);
    now = w0;
    while (now < target) now = now_ext(r);
    const int rc = r->h.split_exec(r->h.ctx, frame_at(r, off));
    const uint64_t end = now_ext(r);
    if (r->h.unmask) r->h.unmask(r->h.ctx, m);
    const int32_t mns = ticks_ns(end - w0);
    rs->masked_ns = (uint16_t)(mns > 0xFFFF ? 0xFFFF : mns);
    rs->late_ns = ticks_ns(now - target);
    rs->late_us = (rs->late_ns + 500) / 1000;
    rs->issued_us = sto_us((int64_t)(now - r->t0));
    rs->end_us = sto_us((int64_t)(end - r->t0));
    rs->ran = rc == 0 ? 1 : 2;
    return rc;
}

/* A best-effort step's mark toggle, as it starts. */
static void mark_now(seq_run_t *r, unsigned i)
{
    const seq_pstep_t *st = &r->steps[i];
    if (st->frame == SQ_NONE || st->level != SEQ_LV_BEST_EFFORT || !r->h.split_exec) return;
    const uint32_t m = r->h.mask ? r->h.mask(r->h.ctx) : 0u;
    (void)r->h.split_exec(r->h.ctx, frame_at(r, st->frame));
    if (r->h.unmask) r->h.unmask(r->h.ctx, m);
    post_one(r, st->frame, i);
}

/* ---- fault sets (phase 5c) ---- */

/* Set k on or off (at: the FSW step, else SQ_NONE; src: SEQ_FSS_*): its actions or its restores, at once, in order;
   one with a frame (planned bounded) on its frame, the others through their handlers. Already in that state: counted.
   A switch-on starts its duration= (md_expire switches it off). */
SEQ_COLD static void fs_edge_check(seq_run_t *r);
SEQ_COLD static void fs_edge_sync(seq_run_t *r, bool live);
SEQ_PATH_TEXT static uint32_t h_ts16(const uint8_t *b);
static int64_t h_q_at(const seq_run_t *r, uint64_t tick);
static uint64_t h_tick_at(const seq_run_t *r, int64_t q);
SEQ_COLD static void fs_switch(seq_run_t *r, unsigned k, bool on, unsigned at, uint8_t src)
{
    seq_fsets_t *x = r->fsx;
    if (!x || k >= x->n) return;
    if (x->armed && !x->etick && (int)k == r->fs_edge) fs_edge_check(r);   /* an edge that came first: it switched already */
    seq_fset_t *f = &x->s[k];
    const uint64_t t = x->etick ? x->etick : now_ext(r);
    const uint8_t cov = x->ecur, ef = x->eflags;
    x->etick = 0; x->ecur = x->eflags = 0;
    if ((((x->on >> k) & 1u) != 0u) == on) { f->noop++; return; }
    x->on = (uint8_t)(on ? x->on | (1u << k) : x->on & ~(1u << k));
    if (f->nsw < SEQ_FS_SW) {
        seq_fsw_t *w = &f->sw[f->nsw];
        w->t_us = sto_us((int64_t)(t - r->t0b));
        w->t_ns = t > r->t0b ? (uint16_t)(((t - r->t0b) % (SEQ_TICKS_PER_S / 1000000u)) * (1000000000u / SEQ_TICKS_PER_S)) : 0u;
        w->step = (uint16_t)at;
        w->on = on;
        w->cur = r->ci;
        w->src = src;
        w->edge = ef;
    }
    const unsigned wi = f->nsw;
    const uint64_t s0 = now_ext(r);
    f->nsw++;
    f->off_due = on && f->dur ? t + f->dur : UINT64_MAX;
    md_update(r);
    posts(r);
    for (unsigned i = (on ? f->fset : f->off0) + 1u, e = on ? f->off0 : f->end, j = 0; i < e; i++, j++) {
        const seq_pstep_t *st = &r->steps[i];
        if ((cov >> j) & 1u) {   /* the gateware replayed it on the edge: its table update */
            r->res[i].ran = 1;
            r->res[i].issued_us = r->res[i].end_us = sto_us((int64_t)(t - r->t0));
            post_one(r, st->frame, i);
        } else if (st->frame != SQ_NONE && st->level == SEQ_LV_BOUNDED && r->h.split_exec) {
            if (run_split(r, st->frame, now_ext(r), &r->res[i]) == 0) post_one(r, st->frame, i);
            else faultm(r, i, SEQ_FM_FPGA);
        } else run_step(r, i, 0, now_ext(r));
    }
    if (!r->in_step) r->hold += (uint32_t)(now_ext(r) - s0);   /* a step's switch counts in the step's */
    if (wi < SEQ_FS_SW) { const int32_t u = sto_us((int64_t)(now_ext(r) - s0)); f->sw[wi].took_us = (uint16_t)(u > 0xFFFF ? 0xFFFF : u < 0 ? 0 : u); }
    fs_edge_sync(r, true);
}

/* The sets still on switch off: after safe_state, before finally, at the run's end. */
SEQ_COLD static void fs_all_off(seq_run_t *r)
{
    for (unsigned k = 0; r->fsx && r->fsx->on && k < r->fsx->n; k++) if ((r->fsx->on >> k) & 1u) fs_switch(r, k, false, SQ_NONE, SEQ_FSS_END);
}

/* The edge set (gateware v71): armed for what its state needs (live: the body runs), the on image while it is off and
   when= has not fired, the off image while it is on with until= an edge, else nothing and the latch off (BUSY back to
   the capture's). STROBE_EDGE's bit 6 replays the armed frames on the edge; BUSY shows the latch. */
SEQ_COLD static void fs_edge_sync(seq_run_t *r, bool live)
{
    seq_fsets_t *x = r->fsx;
    if (r->fs_edge < 0 || !x || !r->h.fs_edge_hit) return;
    const bool on = ((x->on >> r->fs_edge) & 1u) != 0u;
    if (!live) x->stop = 1;
    const seq_fset_t *ef = &x->s[r->fs_edge];
    const bool timed = on && !x->ecfg[1] && x->elen[1] && ef->off_due != UINT64_MAX &&
                       ef->off_due > now_ext(r) + ns_ticks(SEQ_FS_HOFF_LEAD_NS + SEQ_FS_EDGE_POLL_NS);
    const uint8_t want = x->stop ? SEQ_FSA_OFF : !on && x->ecfg[0] && !x->fired ? SEQ_FSA_ON : on && x->ecfg[1] ? SEQ_FSA_OFF_LIST :
                         timed ? SEQ_FSA_TIMED : SEQ_FSA_OFF;
    if (want == x->armed) return;
    x->armed = want;
    x->epoll = UINT64_MAX;
    if (want == SEQ_FSA_OFF || want == SEQ_FSA_TIMED) (void)r->h.hard_edge(r->h.ctx, 0);
    const unsigned d = want >= SEQ_FSA_OFF_LIST;
    seq_frame_t f;
    memset(&f, 0, sizeof(f));
    f.kind = SEQ_FK_FPGA;
    f.len = want ? x->elen[d] : 0u;
    if (f.len > sizeof(f.b) || (want && !r->hard_ok)) {
        if (r->h.hard_edge) (void)r->h.hard_edge(r->h.ctx, 0);
        if (r->h.hard_arm) (void)r->h.hard_arm(r->h.ctx, NULL);
        x->armed = SEQ_FSA_OFF;
        faultm(r, x->s[r->fs_edge].fset, SEQ_FM_FPGA);
        md_update(r);
        return;
    }
    memcpy(f.b, x->eimg[d], f.len);
    if (r->h.hard_arm(r->h.ctx, f.len ? &f : NULL) != 0 || (want && want != SEQ_FSA_TIMED && r->h.hard_edge(r->h.ctx, x->ecfg[d] | SEQ_EDGE_FINE) != 0)) {
        faultm(r, x->s[r->fs_edge].fset, SEQ_FM_FPGA);
        (void)r->h.hard_edge(r->h.ctx, 0);
        (void)r->h.hard_arm(r->h.ctx, NULL);
        x->armed = SEQ_FSA_OFF;
    } else if (want && want != SEQ_FSA_TIMED) x->epoll = now_ext(r) + ns_ticks(SEQ_FS_EDGE_POLL_NS);
    md_update(r);
}

/* BUSY means latched, not finished. During replay even STATUS is dropped.
   Bound retries and require an independent edge indication for latch reads.
   A latch with no FPGA actions timestamps the edge without incrementing count. */
SEQ_PATH_TEXT SEQ_COLD static bool hard_ack(seq_run_t *r, uint8_t b[4], bool edge, bool replay, uint64_t due)
{
    const unsigned expected = (r->hcount + replay) & 15u;
    uint8_t sticky = 0;
    bool saw_zero = false;
    for (unsigned i = 0; i < 3u; i++) {
        if (r->h.hard_status(r->h.ctx, b) != 0) continue;
        sticky |= b[0] & (SEQ_HS_DEFERRED | SEQ_HS_COLLISION | SEQ_HS_REPLACED);
        if (b[0] & (SEQ_HS_RUNNING | SEQ_HS_ARMED)) continue;
        if (edge && !(b[0] & SEQ_HS_EDGE)) continue;
        /* Ignore only valid edge phase metadata. Keep checking the
           rejection bit, reserved bit and all four count bits. */
        unsigned count = b[1];
        if (edge && (count & SEQ_PHASE_VALID)) count &= ~(SEQ_PHASE_VALID | SEQ_PHASE_EARLY);
        if (count != expected) continue;
        if (!(b[0] | b[1] | b[2] | b[3])) {
            /* A valid all-zero reply requires BOTH counters to wrap. Retry
               and corroborate with the independent deadline clock. */
            const int16_t predicted = (int16_t)(h_q_at(r, due) >> 16);
            if (predicted < -64 || predicted > 64) continue;
            if (!saw_zero) { saw_zero = true; continue; }
        }
        b[0] |= sticky;
        r->hcount = (uint8_t)expected;
        return true;
    }
    return false;
}

/* duration='s end of the edge set, armed (SEQ_FSA_TIMED): the strobe at off_due replays the restores, as a hard step's
   frames; the executor waits through it (no frame of its own meets the replay), then switches the set off with the
   restores the replay ran only posting their table updates. Too late to fire, or not applied: the restores run now. */
SEQ_COLD static void fs_hard_off(seq_run_t *r, unsigned k)
{
    seq_fsets_t *x = r->fsx;
    const uint64_t due = x->s[k].off_due;
    uint8_t b[4] = { 0 };
    x->armed = SEQ_FSA_OFF;
    int ok = r->h.hard_status(r->h.ctx, b) == 0 && now_ext(r) + SEQ_HARD_FIRE_AHEAD_TICKS + ns_ticks(1000u) < due;
    if (ok) ok = (b[0] & SEQ_HS_ARMED) && b[1] == r->hcount;
    if (ok) ok = r->h.hard_fire(r->h.ctx, (uint32_t)due) == 0;
    if (ok) {
        int w;
        while ((w = r->h.hard_wait(r->h.ctx, (uint32_t)due)) == 0) { }
        while (now_ext(r) < due + ns_ticks(x->replay_ns[1])) { }
        ok = hard_ack(r, b, false, true, due);
        if (!ok || w < 0) {
            /* Never report a hard switch or reissue an uncertain transaction.
               Leave the set on the normal fault-cleanup list. */
            x->s[k].off_due = UINT64_MAX;
            x->stop = 1;
            (void)r->h.hard_arm(r->h.ctx, NULL);
            faultm(r, x->s[k].fset, SEQ_FM_FPGA);
            md_update(r);
            return;
        }
    }
    if (ok) {
        x->etick = due;
        x->eflags = (uint8_t)(SEQ_FSE_TIMED | ((b[0] & SEQ_HS_DEFERRED) ? SEQ_FSE_DEFERRED : 0u));
        x->ecur = x->ecov[1];
    } else (void)r->h.hard_arm(r->h.ctx, NULL);
    fs_switch(r, k, false, SQ_NONE, SEQ_FSS_DURATION);
}

/* The latched edge's FPGA timestamp as a tick, from its status b read at s1 (the timestamp nearest below the
   read: polled every 50 us, well within its 2.73 ms) */
SEQ_COLD static uint64_t edge_tick(seq_run_t *r, uint64_t s1, const uint8_t *b)
{
    const int64_t ref = ((h_q_at(r, s1) + 32768) >> 16) + 64;
    const int64_t ts = ref - (int64_t)(uint16_t)((uint32_t)ref - h_ts16(b));
    return h_tick_at(r, seq_edge_q16(ts, b[1]));
}

/* The edge set's latch poll (BUSY, a GPIO read): when it fired, the replay's end, the edge's FPGA timestamp, and the
   switch (the steps the replay ran only post their table updates; the others run now). */
SEQ_COLD static void fs_edge_check(seq_run_t *r)
{
    seq_fsets_t *x = r->fsx;
    if (!x || !x->armed || x->armed == SEQ_FSA_TIMED) return;
    if (r->h.fs_edge_hit(r->h.ctx) != 1) { x->epoll = now_ext(r) + ns_ticks(SEQ_FS_EDGE_POLL_NS); md_update(r); return; }
    const uint64_t s1 = now_ext(r);
    uint8_t b[4];
    const unsigned d = x->armed == SEQ_FSA_OFF_LIST;
    while (now_ext(r) < s1 + ns_ticks(x->replay_ns[d])) { }
    if (!hard_ack(r, b, true, x->elen[d] != 0, 0)) {
        faultm(r, x->s[r->fs_edge].fset, SEQ_FM_FPGA);
        fs_edge_sync(r, false);
        /* A lost acknowledgement may still have changed the outputs. Include
           the set in end-of-run cleanup without claiming a successful switch. */
        x->on |= (uint8_t)(1u << r->fs_edge);
        return;
    }
    uint64_t tick = edge_tick(r, s1, b);
    if (tick > s1) tick = s1;
    uint8_t fl = SEQ_FSE_EDGE;
    if (b[0] & SEQ_HS_DEFERRED) fl |= SEQ_FSE_DEFERRED;
    x->armed = SEQ_FSA_OFF;   /* the latch is one-shot: the switch's sync arms what the new state needs */
    x->epoll = UINT64_MAX;
    (void)r->h.hard_edge(r->h.ctx, 0);
    if (!d) x->fired = 1;
    x->etick = tick ? tick : 1u;
    x->eflags = fl;
    x->ecur = x->ecov[d];
    fs_switch(r, (unsigned)r->fs_edge, !d, SQ_NONE, d ? SEQ_FSS_UNTIL : SEQ_FSS_WHEN);
}

/* ---- the run's capture (phase 3) ---- */
/* Not on the timed path (cap_start's write is run_split's): small, never inlined into seq_pump. */
#define NS_PER_TICK (1000000000u / (uint32_t)SEQ_TICKS_PER_S)   /* 4: SEQ_TICKS_PER_S divides a second's ns */
_Static_assert(1000000000ull % SEQ_TICKS_PER_S == 0, "NS_PER_TICK");

/* ---- hard timing (phase 4): arm before the deadline, the timer + DMA strobe at it, the FPGA's timestamp ----
   The FPGA counter (24 MHz, 16 bits, extended here) against the sequence clock: an unarmed strobe edge at a known tick before
   t0 (and a second one 10 ms later when no ratio is cached) gives hk, FPGA clocks a tick; every apply refines it
   over a longer base. Each strobe edge goes where the FPGA counter is when the sequence clock reaches t0 + plan (at the
   measured ratio, minus the frame's replay latency): the run has one time base, the sequence clock's. */
double seq_hard_k_cache;
#define HK_NOM ((double)SEQ_HARD_CLK_HZ / (double)SEQ_TICKS_PER_S)
#define HARD_LEAD_TICKS 1000u      /* a sync edge: 4 us after it is set up */
#define HARD_SPAN_TICKS (SEQ_TICKS_PER_S / 100u)   /* the two sync edges: 10 ms apart */

SEQ_PATH_TEXT static uint32_t h_ts16(const uint8_t *b) { return (uint32_t)b[2] | (uint32_t)b[3] << 8; }
/* The 16-bit counter value nearest to pred (extended): pred must be within 1.3 ms (32768 clocks). */
static int64_t h_unwrap(double pred, uint32_t raw)
{
    const int64_t p = (int64_t)(pred + 0.5);
    return p + (int16_t)(uint16_t)(raw - (uint32_t)p);
}

/* The run-time math of hard steps is integer (and single-precision float, in hardware): the M33 has no double
   FPU, and the soft-float version took 24-28 us a step on the bench (prep_ns, a10dce28). Clocks are Q16
   fixed point; h_kq FPGA clocks a tick in Q48, h_rq ticks an FPGA clock in Q32. */
/* (a * b) >> 32 from 32-bit halves (four UMULLs); the result must fit 64 bits */
SEQ_PATH_TEXT static uint64_t mulq32(uint64_t a, uint64_t b)
{
    const uint64_t al = (uint32_t)a, ah = a >> 32, bl = (uint32_t)b, bh = b >> 32;
    return ((ah * bh) << 32) + al * bh + ah * bl + ((al * bl) >> 32);
}

/* Saturating conversions for the refinement (hardware VCVT; the host's casts are undefined past the range) */
SEQ_PATH_TEXT static int32_t i_sat(int64_t v) { return v > INT32_MAX ? INT32_MAX : v < -INT32_MAX ? -INT32_MAX : (int32_t)v; }
SEQ_PATH_TEXT static int32_t f2i_sat(float v) { return v >= 2147483520.0f ? INT32_MAX : v <= -2147483520.0f ? -INT32_MAX : (int32_t)v; }

/* One unarmed edge at a known tick: the tick and its timestamp (raw). 0 or -1. */
SEQ_COLD static int hard_edge(seq_run_t *r, uint64_t *tick, uint32_t *ts)
{
    const uint64_t at = now_ext(r) + HARD_LEAD_TICKS;
    if (r->h.hard_fire(r->h.ctx, (uint32_t)at) != 0) return -1;
    int w;
    while ((w = r->h.hard_wait(r->h.ctx, (uint32_t)at)) == 0) { }
    uint8_t st[4];
    if (w < 0 || r->h.hard_status(r->h.ctx, st) != 0 || !(st[0] & SEQ_HS_UNARMED)) return -1;
    *tick = at;
    *ts = h_ts16(st);
    r->hcount = st[1] & 0x0Fu;
    return 0;
}

/* During a UART or CAN wait and a long sleep (no apply to re-anchor on): a sync edge every HARD_REFRESH_TICKS keeps the
   hard steps' time base fresh, the anchor and the ratio over the base since the first sync edge. Without it the
   ratio's error (0.1 ppm) over a 2 s wait put the first hard step after it 0.3 us off its plan, and the tolerance
   (which grows with the distance from the anchor) let it pass. */
static int64_t h_q_at(const seq_run_t *r, uint64_t tick);
#define HARD_REFRESH_TICKS (SEQ_TICKS_PER_S / 50u)   /* 20 ms */
/* A sync edge now: the anchor and the ratio. 0 when it moved; the old anchor stays when not. */
SEQ_COLD static int hard_reanchor(seq_run_t *r)
{
    if (r->fsx && r->fsx->armed) return -1;   /* a sync edge would replay the edge set's armed frames */
    uint64_t tk;
    uint32_t t16;
    if (hard_edge(r, &tk, &t16) != 0) return -1;
    const int64_t pred = (h_q_at(r, tk) + 32768) >> 16;
    const int64_t ts = pred + (int16_t)(uint16_t)(t16 - (uint32_t)pred);
    const double dt = (double)(tk - r->hs_tick), dc = (double)(ts - r->hs_ts);
    if (dt <= 0 || dc <= 0) return -1;
    const double k = dc / dt;
    if (!(k > HK_NOM * 0.999 && k < HK_NOM * 1.001)) return -1;
    r->hk = k;
    r->h_kq = (uint64_t)(k * 281474976710656.0 + 0.5);
    r->h_rq = (uint64_t)(4294967296.0 / k + 0.5);
    r->hl_tick = tk;
    r->hl_ts = ts;
    return 0;
}
/* A hard step within HARD_NEAR_TICKS gets an anchor at most HARD_FRESH_TICKS old: after a loop's 10 ms sleep the
   high's edge was 98 to 112 ns off its plan on iterations 2 and 3 (bench loop7c, off_plan), the ratio's error over
   the distance from the anchor while its base was still short. */
#define HARD_NEAR_TICKS  (SEQ_TICKS_PER_S * 6u / 1000u)   /* 6 ms: an async run pauses up to 4.5 ms before a step */
#define HARD_FRESH_TICKS (SEQ_TICKS_PER_S / 500u)    /* 2 ms */
SEQ_COLD static void hard_refresh(seq_run_t *r, uint64_t to_hard)
{
    if (!r->hard_ok || (!r->nhard && r->cap.state == SEQ_CAPS_OFF)) return;
    if (now_ext(r) - r->hl_tick < (to_hard < HARD_NEAR_TICKS ? HARD_FRESH_TICKS : HARD_REFRESH_TICKS)) return;
    (void)hard_reanchor(r);
}

/* Before t0: nothing armed, the sync edges. hard_ok false: the hard steps run bounded (SEQ_HR_FALLBACK). */
SEQ_COLD static void hard_sync(seq_run_t *r)
{
    r->hard_ok = false;
    r->h_arm_max = r->h_stat_max = r->h_prep_max = r->h_post = r->h_check_max = r->h_miss_max = 0;
    r->h_slack_min = r->h_gap_min = r->h_lead_min = UINT32_MAX;
    r->h_br[0] = r->h_br[1] = r->h_br[2] = r->h_br[3] = 0;
    r->h_br_off_ns = 0;
    r->h_prev_end = 0;
    r->ha_tick = 0;
    /* a captured run too: the capture runs on the FPGA's clock, the result's ppm lets the SDK match its times */
    if ((!r->nhard && !r->nwait && r->start_la <= 0 && r->fs_edge < 0 && r->cap.state != SEQ_CAPS_ARMED && r->cap.state != SEQ_CAPS_STEP) || !r->h.hard_arm) return;
    uint64_t t0k, t1k;
    uint32_t ts0, ts1;
    if (r->h.hard_arm(r->h.ctx, NULL) != 0 || hard_edge(r, &t0k, &ts0) != 0) return;
    r->hs_tick = r->hl_tick = t0k;
    r->hs_ts = r->hl_ts = (int64_t)ts0;
    double k = seq_hard_k_cache;
    if (!(k > HK_NOM * 0.999 && k < HK_NOM * 1.001)) {   /* none cached (or nonsense): measure it */
        while (now_ext(r) < t0k + HARD_SPAN_TICKS) { r->h.idle(r->h.ctx); clock_sync(r); }
        if (hard_edge(r, &t1k, &ts1) != 0) return;
        const double dt = (double)(t1k - t0k);
        const int64_t d = h_unwrap(dt * HK_NOM, (ts1 - ts0) & 0xFFFFu);
        k = (double)d / dt;
        if (!(k > HK_NOM * 0.999 && k < HK_NOM * 1.001)) return;
        r->hl_tick = t1k;
        r->hl_ts = (int64_t)ts0 + d;
    }
    r->hk = k;
    r->h_kq = (uint64_t)(k * 281474976710656.0 + 0.5);     /* 2^48 */
    r->h_rq = (uint64_t)(4294967296.0 / k + 0.5);           /* 2^32 */
    r->hard_ok = true;
}

/* The host tests charge the target's CPU time to their clock (SEQ_HOST_COST): the bench's figures for this
   integer path (the double-precision version it replaced cost 24-28 us a step, and the tests charged 13.8 us in
   each of its two places to show it). */
#ifdef SEQ_HOST_COST
void seq_host_cost(uint32_t ns);
#define CPU_COST(ns) seq_host_cost(ns)
#else
#define CPU_COST(ns) ((void)0)
#endif

static int64_t h_q_at(const seq_run_t *r, uint64_t tick);
/* A hard step's planned edge on the FPGA counter, Q16 clocks: its time on the sequence clock (t0 plus the plan, as for
   every other step) there, at the measured ratio from the latest anchor, minus the frame's replay latency (half
   clocks). One time base for the run: a hard step lands where a bounded one at the same time would. */
SEQ_PATH_TEXT static int64_t hard_plan_q(const seq_run_t *r, const seq_pstep_t *st)
{
    return h_q_at(r, r->t0 + st->t) - (int64_t)st->lat_hclk * 32768;
}
/* Its strobe tick: from the latest anchor (the sync edge or an apply) at the measured ratio. */
SEQ_PATH_TEXT static uint64_t hard_fire_at(const seq_run_t *r, const seq_pstep_t *st)
{
    CPU_COST(300u);
    const int64_t d = hard_plan_q(r, st) - (r->hl_ts << 16);
    return d <= 0 ? r->hl_tick : r->hl_tick + ((mulq32((uint64_t)d, r->h_rq) + 0x8000u) >> 16);
}

/* Arm (interrupts on), the strobe at its tick, the status after the replay. A failed arm, or one that ended too
   late for the timer, runs the frame bounded right away (late, SEQ_HR_FALLBACK); an edge not applied as armed,
   or a timestamp off the plan by more than SEQ_HARD_TOL_NS (plus the ratio's uncertainty), breaks the guarantee. */
/* The next timed step after step i is due within SEQ_HARD_NEAR_NS of `now`: the ratio update after a hard step waits for
   an apply with room after it (bench 7c: a loop's high, then its low 41 us later, missed on the iterations where the
   base had doubled, 1 and 3: the update's 1.9 us ate the low's slack). In program order: a loop's back edge ends it. */
#define SEQ_HARD_NEAR_NS 200000u
SEQ_PATH_TEXT static bool step_near(const seq_run_t *r, unsigned i, uint64_t now)
{
    for (unsigned j = i + 1u; j < r->pend; j++) {
        const seq_pstep_t *st = &r->steps[j];
        if (st->level == SEQ_LV_BEST_EFFORT || st->frame == SQ_NONE) continue;
        return r->t0 + st->t < now + ns_ticks(SEQ_HARD_NEAR_NS);
    }
    return false;
}

SEQ_PATH_TEXT SEQ_COLD static int run_hard(seq_run_t *r, unsigned i, uint64_t fire)
{
    const seq_pstep_t *st = &r->steps[i];
    seq_sres_t *rs = &r->res[i];
    rs->hard = 0;
    const uint64_t a0 = now_ext(r);
    if (r->h_prev_end && a0 > r->h_prev_end && a0 - r->h_prev_end < r->h_gap_min) r->h_gap_min = (uint32_t)(a0 - r->h_prev_end);
    if (r->h.misses && r->h_prev_end && a0 - r->h_prev_end < ns_ticks(100000u)) {
        const uint32_t m = r->h.misses(r->h.ctx, false);
        if (m > r->h_miss_max) r->h_miss_max = m;
    }
    int rc = r->h.hard_arm(r->h.ctx, frame_at(r, st->frame));
    if (rc == 0) rc = r->h.hard_fire(r->h.ctx, (uint32_t)fire);
    const uint64_t a1 = now_ext(r);
    if (a1 - a0 > r->h_arm_max) r->h_arm_max = (uint32_t)(a1 - a0);
    if (fire > a1 && fire - a1 < r->h_slack_min) r->h_slack_min = (uint32_t)(fire - a1);
    else if (fire <= a1) r->h_slack_min = 0;
    if (rc != 0) {
        (void)r->h.hard_arm(r->h.ctx, NULL);
        rs->hard = SEQ_HR_BROKEN | SEQ_HR_FALLBACK;
        r->h_br[3]++;
        return run_split(r, st->frame, r->t0 + st->t - ns_ticks(st->bcomp_ns), rs);
    }
    int w;
    while ((w = r->h.hard_wait(r->h.ctx, (uint32_t)fire)) == 0) { }
    while (now_ext(r) < fire + ns_ticks(st->comp_ns + SEQ_HARD_REPLAY_WAIT_NS + st->replay_extra_ns)) { }   /* the replay ends: then the status */
    uint8_t b[4];
    const uint64_t s0 = now_ext(r);
    const bool ack = hard_ack(r, b, false, true, fire);
    const uint64_t end = now_ext(r);
    if (end - s0 > r->h_stat_max) r->h_stat_max = (uint32_t)(end - s0);
    r->h_prev_end = end;
    if (r->h.misses) (void)r->h.misses(r->h.ctx, true);
    rs->masked_ns = 0;
    rs->issued_us = sto_us((int64_t)(fire - r->t0));
    rs->end_us = sto_us((int64_t)(end - r->t0));
    if (!ack || w < 0) {
        /* Once the compare was armed we cannot prove that a missing reply
           means no effect. Disarm and fault without duplicating the command. */
        (void)r->h.hard_arm(r->h.ctx, NULL);
        rs->hard = SEQ_HR_BROKEN;
        rs->ran = 2;
        r->h_br[3]++;
        return -1;
    }
    CPU_COST(700u);   /* the checks below, before the next step's arm (the plan's prep) */
    const int64_t plan = hard_plan_q(r, st);
    const int64_t pred = (plan + 32768) >> 16;
    const int64_t ts = pred + (int16_t)(uint16_t)(h_ts16(b) - (uint32_t)pred);
    int64_t lq = (ts << 16) - plan;   /* late, Q16 clocks */
    if (lq > (1ll << 30)) lq = 1ll << 30;
    if (lq < -(1ll << 30)) lq = -(1ll << 30);
    /* ns = clocks * 1e9 / 24e6 = Q16 * 0.000635783: * 2730667 >> 32 (0.4 ppm) */
    const int64_t lns = (lq * 2730667ll) >> 32;   /* a shift: the 64-bit division was a libgcc call off the cached path */
    rs->late_ns = (int32_t)lns;
    rs->late_us = (rs->late_ns + 500) / 1000;
    rs->fpga_ts = ts + (st->lat_hclk + 1u) / 2u;
    rs->hard = SEQ_HR_APPLIED;
    rs->ran = 1;
    r->ha_tick = fire;
    r->ha_ts = ts;
    /* the ratio's uncertainty: 2 clocks over the base it was measured on, carried over the distance since
       (8 * dt / base ns); off when |late| - tol is more, compared without a division */
    const uint64_t base = r->hl_tick - r->hs_tick > HARD_SPAN_TICKS ? r->hl_tick - r->hs_tick : HARD_SPAN_TICKS;
    const uint32_t al = (uint32_t)(lns < 0 ? -lns : lns);
    const uint64_t over = al > SEQ_HARD_TOL_NS ? (al - SEQ_HARD_TOL_NS > (1u << 20) ? (1u << 20) : al - SEQ_HARD_TOL_NS) : 0u;
    if (over * base > 8ull * (fire - r->hl_tick) || (b[0] & (SEQ_HS_DEFERRED | SEQ_HS_COLLISION | SEQ_HS_REPLACED))) {
        rs->hard |= SEQ_HR_BROKEN;
        r->h_br[(b[0] & (SEQ_HS_DEFERRED | SEQ_HS_COLLISION | SEQ_HS_REPLACED)) ? 1 : 0]++;
        if (al > r->h_br_off_ns) r->h_br_off_ns = al;
    }
    else if (fire - r->hs_tick > HARD_SPAN_TICKS && fire - r->hs_tick >= 2u * (r->hl_tick - r->hs_tick) && !step_near(r, i, end)) {
        /* a longer base, once it has doubled: the ratio from the sync edge to this apply. One Newton step each way on
           the fixed-point ratios; the corrections (ppm of them) in hardware single precision, no libgcc conversion.
           Not at every apply: with no cached ratio (the sync edges 10 ms apart, so every step was past the span) it ran
           after each one and the next step 41 us later found its edge gone (bench, b0573c21: every second step). */
        const uint64_t dt = fire - r->hs_tick;
        const int64_t dc = ts - r->hs_ts;
        if (dc > 0) {
            CPU_COST(500u);
            const int64_t et = (int64_t)(dt << 16) - (int64_t)mulq32((uint64_t)dc << 16, r->h_rq);   /* Q16 ticks */
            const int64_t ec = ((int64_t)dc << 16) - (int64_t)mulq32(dt, r->h_kq);                  /* Q16 clocks */
            const float fdt = (float)(uint32_t)(dt >> 8) * 256.0f, fdc = (float)(uint32_t)((uint64_t)dc >> 8) * 256.0f;
            r->h_rq += f2i_sat((float)i_sat(et >> 8) * (16777216.0f / fdc));
            r->h_kq += f2i_sat((float)i_sat(ec >> 8) * (1099511627776.0f / fdt));
            r->hl_tick = fire;
            r->hl_ts = ts;
        }
    }
    r->h_post = (uint32_t)(now_ext(r) - end);
    if (r->h_post > r->h_check_max) r->h_check_max = r->h_post;
    return 0;
}

/* ---- waits (phase 4): an edge on an LA pin, latched by the FPGA (STROBE_EDGE), seen by polling STROBE_STATUS ----
   The steps after the wait keep their offsets from its edge: t0 (on the sequence clock: the hard steps follow it)
   move by the edge's time against the wait's planned time. start_on is the same wait before the body: t0 is its edge. */
/* The FPGA counter at a tick (Q16 clocks), and back, from the latest anchor at the measured ratio. */
SEQ_PATH_TEXT static int64_t h_q_at(const seq_run_t *r, uint64_t tick)
{
    return tick >= r->hl_tick ? (r->hl_ts << 16) + (int64_t)mulq32(tick - r->hl_tick, r->h_kq)
                              : (r->hl_ts << 16) - (int64_t)mulq32(r->hl_tick - tick, r->h_kq);
}
static uint64_t h_tick_at(const seq_run_t *r, int64_t q)
{
    const int64_t d = q - (r->hl_ts << 16);
    return d >= 0 ? r->hl_tick + ((mulq32((uint64_t)d, r->h_rq) + 0x8000u) >> 16)
                  : r->hl_tick - ((mulq32((uint64_t)-d, r->h_rq) + 0x8000u) >> 16);
}

/* Set the latch (unless the step before did, in its write) and start polling. */
SEQ_COLD static int wait_begin(seq_run_t *r, int la, uint8_t edge, uint32_t to_us, bool armed, uint64_t set_at)
{
    if (!armed && (!r->h.hard_edge || r->h.hard_edge(r->h.ctx, (uint8_t)(SEQ_EDGE_FINE | (la - 1) | (edge << 4))) != 0)) return -1;
    r->w_set = r->w_poll = armed ? set_at : now_ext(r);
    r->w_sync = 0;
    r->w_dl = r->w_set + (uint64_t)to_us * (SEQ_TICKS_PER_S / 1000000u);
    r->wslow = to_us > SEQ_WAIT_SPIN_MAX_US;
    return 0;
}

/* The wait is over: the latch off (an edge after it would overwrite the next apply's timestamp), or the UART, and the
   state. */
SEQ_COLD static void wait_end(seq_run_t *r)
{
    const uint8_t w = r->wst == 2u && r->next < r->nsteps ? r->steps[r->next].wedge : 0u;
    if (w == SEQ_EDGE_UART) r->uend = true;   /* not here: the steps after it run 60 us later (uart_end_now) */
    else if (w != SEQ_EDGE_CAN && r->h.hard_edge) (void)r->h.hard_edge(r->h.ctx, 0);
    r->wst = 0;
}

/* A UART wait's teardown (the UART off, its pins and RX's pull-up put back: I2C writes, about 1.5 ms), deferred from
   its end to a gap in the plan, a best-effort step, the next UART wait or the section's end. */
SEQ_COLD static void uart_end_now(seq_run_t *r)
{
    if (!r->uend) return;
    r->uend = false;
    if (r->h.uart) (void)r->h.uart(r->h.ctx, SEQ_UART_END, 0, 0, 0, NULL, 0);
}

/* bp.uart.wait_for at its time: the UART armed, its FIFO empty. bp.can.wait_for: CAN started, its ring emptied. */
SEQ_COLD static void uart_begin(seq_run_t *r, const seq_pstep_t *st)
{
    r->un = 0;
    r->u_last = 0;
    r->u_spin0 = now_ext(r);
    const bool can = st->wedge == SEQ_EDGE_CAN;
    if (!can) uart_end_now(r);   /* an earlier UART wait's */
    async_poll(r, true);         /* the steps after it are planned from its match alone: no transfer runs on */
    if (can ? r->h.can && r->h.can(r->h.ctx, SEQ_UART_BEGIN, NULL, 0) == 0
            : r->h.uart && r->h.uart(r->h.ctx, SEQ_UART_BEGIN, (unsigned)st->pin, (unsigned)st->lo, (uint32_t)st->hi, NULL, 0) == 0) {
        r->w_set = now_ext(r);
        r->w_dl = r->w_set + (uint64_t)st->dur_us * (SEQ_TICKS_PER_S / 1000000u);
        r->wslow = st->dur_us > SEQ_WAIT_SPIN_MAX_US;
        r->wst = 2;
    } else { r->res[r->next].ran = 2; faultm(r, r->next, can ? SEQ_FM_CAN_ARM : SEQ_FM_UART_ARM); r->next++; }
}

static void shift_t0(seq_run_t *r, int64_t d);
/* One poll of bp.uart.wait_for: the bytes since, matched against its pattern (the last bytes received). As wait_poll.
   bp.can.wait_for: the frames received since (8 a poll), the first with its id, ext and leading data. */
SEQ_COLD static int uart_poll(seq_run_t *r)
{
    const unsigned i = r->next;
    const seq_pstep_t *st = &r->steps[i];
    seq_sres_t *rs = &r->res[i];
    if (r->failed || r->aborted) { wait_end(r); return 1; }
    uint8_t b[72];
    const uint8_t *pat = (const uint8_t *)r->pool + st->key_off;
    const unsigned pl = pat[0];
    bool hit = false;
    int n = 0;
    hard_refresh(r, UINT64_MAX);
    if (st->wedge == SEQ_EDGE_CAN) {   /* pat: id (4), ext, data; a frame: id (4), ext, length, data */
        for (unsigned k = 0; k < 8u && !hit && (n = r->h.can(r->h.ctx, SEQ_UART_READ, b, sizeof(b))) > 0; k++)
            hit = !memcmp(b, pat + 1, 5) && b[5] >= pl - 5u && !memcmp(b + 6, pat + 6, pl - 5u);
    } else {
        n = r->h.uart(r->h.ctx, SEQ_UART_READ, 0, 0, 0, b, 64);
        for (int k = 0; k < n && !hit; k++) {
            if (r->un == pl) { memmove(r->uwin, r->uwin + 1, pl - 1u); r->un--; }
            r->uwin[r->un++] = b[k];
            hit = r->un == pl && !memcmp(r->uwin, pat + 1, pl);
        }
    }
    const uint64_t s1 = now_ext(r);
    rs->issued_us = sto_us((int64_t)(r->w_set - r->t0));
    rs->end_us = sto_us((int64_t)(s1 - r->t0));
    if (hit) {   /* the steps after it count from when the pod saw the bytes */
        wait_end(r);
        const int64_t shift = (int64_t)(s1 - (r->t0 + st->t));
        rs->ran = 1;
        rs->value = (double)shift / (double)(SEQ_TICKS_PER_S / 1000000u);
        r->t0 += (uint64_t)shift;
        /* the hard steps' t0 on the FPGA counter: the match's tick there, from the anchor hard_refresh kept fresh */
        r->next++;
        return 1;
    }
    if (n >= 0 && s1 <= r->w_dl) {
        /* a long wait sleeps a tick (up to 1 ms) between polls, except while bytes arrive and SEQ_UART_LINGER_NS after
           them: a pattern inside or at the end of a burst is seen within one read, not a tick later */
        if (n > 0) r->u_last = s1;
        const bool burst = r->u_last && s1 - r->u_last < ns_ticks(SEQ_UART_LINGER_NS);
        if (!r->wslow || (burst && s1 - r->u_spin0 < ns_ticks(SEQ_UART_SPIN_MAX_NS))) return 1;
        r->u_spin0 = s1;   /* a spell without a break counts from here (the sleep's start) */
        return 0;
    }
    wait_end(r);
    rs->ran = 2;
    faultm(r, i, n < 0 ? SEQ_FM_UART_READ : st->wedge == SEQ_EDGE_CAN ? SEQ_FM_CAN_TIMEOUT : SEQ_FM_UART_TIMEOUT);
    if (n >= 0) r->fcat = SEQ_FC_WAIT;
    r->next++;
    return 1;
}

/* One poll. 1: a step to run or the run to go on (the edge, the timeout, an abort); 0 not yet (a slow wait returns
   to the caller between polls: SEQ_PUMP_PENDING). */
SEQ_COLD static int wait_poll(seq_run_t *r)
{
    const bool start = r->wst == 1u;
    const unsigned i = r->next;
    if (!start && r->steps[i].wedge >= SEQ_EDGE_UART) return uart_poll(r);
    if (r->failed || r->aborted) { wait_end(r); return 1; }   /* the pump's checks (an abort, the run's timeout) */
    uint8_t b[4];
    const int sr = r->h.hard_status(r->h.ctx, b);
    const uint64_t s1 = now_ext(r);
    if (sr == 0 && (b[0] & SEQ_HS_EDGE)) {
        uint64_t tick = s1;
        int64_t ts = 0, eq = 0;
        /* exact only when the poll before this one was less than a counter period (2.73 ms) ago: else the edge
           may be older than the 16-bit timestamp tells */
        bool exact = r->hard_ok && s1 - r->w_poll < ns_ticks(SEQ_WAIT_POLL_GAP_NS);
        /* the edge came between the last poll and the poll's sync edge (a few us): the sync edge's timestamp
           replaced the edge's. The edge is at the sync edge, give or take those us: not exact */
        const bool over = exact && r->w_sync && r->w_sync == r->hl_tick && h_ts16(b) == ((uint32_t)r->hl_ts & 0xFFFFu);
        if (over) {
            exact = false;
            tick = r->hl_tick;
            eq = r->hl_ts << 16;
            ts = r->hl_ts;
        } else if (exact) {
            /* after a long wait, a sync edge right now, and the edge's timestamp back from it (less than a period
               before it): the anchor of a long wait is old, its prediction off by the ratio's error times the wait
               (3 ppm over 60 s: 4320 clocks), and an unwrap against it lost a period. Not after a short one (an anchor
               under 20 ms old is off by a clock or two): the sync edge and its math took 22 us between the edge seen
               and the step after it, which then ran 22 us past its bound (bench, wait A) */
            const uint32_t e16 = h_ts16(b);
            if (s1 - r->hl_tick > HARD_REFRESH_TICKS && hard_reanchor(r) == 0) ts = r->hl_ts - (int64_t)(uint16_t)((uint32_t)r->hl_ts - e16);
            else {   /* no sync edge: the timestamp nearest below the read's end, on the old anchor */
                const int64_t ref = ((h_q_at(r, s1) + 32768) >> 16) + 64;
                ts = ref - (int64_t)(uint16_t)((uint32_t)ref - e16);
            }
            eq = seq_edge_q16(ts, b[1]);
            tick = h_tick_at(r, eq);
        } else if (r->hard_ok) {   /* seen at the read: the FPGA counter there, for the hard steps after it */
            eq = h_q_at(r, s1);
            ts = eq >> 16;
        }
        wait_end(r);
        /* seen later than the detection budget (a step before the wait ran on after the edge, a busy pod): the steps
           after it move by the difference, so the first one keeps its reaction time from when the edge was seen */
        const uint64_t budget = ns_ticks(start ? r->start_det_ns : r->steps[i].comp_ns);
        const uint64_t lateseen = s1 > tick + budget ? s1 - tick - budget : 0u;
        if (start) {
            r->t0 = r->t0b = tick + lateseen;
            r->ht0_q = eq + (int64_t)mulq32(lateseen, r->h_kq);
            r->ht0 = (double)r->ht0_q / 65536.0;
            r->start_late_us = sto_us((int64_t)lateseen);
            r->start_ok = exact ? 1u : 2u;
            r->start_ts = ts;
            r->start_wait_us = sto_us((int64_t)(tick - r->w_set));
            return 1;
        }
        const seq_pstep_t *st = &r->steps[i];
        seq_sres_t *rs = &r->res[i];
        const int64_t shift = (int64_t)(tick + lateseen - (r->t0 + st->t));
        rs->issued_us = sto_us((int64_t)(r->w_set - r->t0));
        rs->end_us = sto_us((int64_t)(s1 - r->t0));
        rs->ran = 1;
        rs->hard = exact ? SEQ_HR_APPLIED : 0u;
        rs->fpga_ts = ts;
        rs->value = (double)shift / (double)(SEQ_TICKS_PER_S / 1000000u);
        rs->late_ns = ticks_ns(lateseen);
        r->t0 += (uint64_t)shift;
        r->next++;
        return 1;
    }
    r->w_poll = s1;
    if (sr == 0 && s1 <= r->w_dl) {
        /* the hard steps' anchor kept fresh while the wait runs (every 20 ms, between polls): at the edge, the sync
           edge an old anchor needs (above) would sit between the edge seen and the step after it (22 us) */
        if (r->hard_ok && s1 - r->hl_tick > HARD_REFRESH_TICKS && hard_reanchor(r) == 0) r->w_sync = r->hl_tick;
        return r->wslow ? 0 : 1;
    }
    /* the timeout (or the status read failed): a wait_timeout / start_timeout fault, the body stops, finally runs */
    wait_end(r);
    if (!start) { r->res[i].ran = 2; r->res[i].issued_us = sto_us((int64_t)(r->w_set - r->t0)); r->res[i].end_us = sto_us((int64_t)(s1 - r->t0)); }
    faultm(r, i, (uint8_t)((sr != 0 ? SEQ_FM_WAIT_STATUS : SEQ_FM_WAIT_EDGE) + (start ? SEQ_FM_START_STATUS - SEQ_FM_WAIT_STATUS : 0)));
    if (sr == 0) r->fcat = start ? SEQ_FC_START : SEQ_FC_WAIT;
    if (!start) r->next++;
    return 1;
}

/* Before t0, interrupts on: route the ADC, the regions, the bus to the iCE40. A capture that cannot be armed
   is reported in the result (capture.error); the run goes on. */
SEQ_COLD static void cap_arm(seq_run_t *r, bool go)
{
    seq_cap_t *c = &r->cap;
    if (c->state != SEQ_CAPS_PLANNED) return;
    if (!go) { c->state = SEQ_CAPS_DONE; c->err = SEQ_CAPE_SKIPPED; return; }
    if (!r->h.cap || r->h.cap(r->h.ctx, SEQ_CAP_ARM, c) != 0) { c->state = SEQ_CAPS_DONE; c->err = SEQ_CAPE_ARM; return; }
    c->state = c->step_on && !c->back_ns ? SEQ_CAPS_STEP : SEQ_CAPS_ARMED;   /* a step's start after t0 is a timer item (c->due) */
    c->sphase = SEQ_CSP_START;
}

/* End it now (an abort, a timeout, a start that failed): keep what the writer has (from the start edge to
   now), or nothing. */
/* seq_cap.h: resident, the executor stops a capture with it. */
SEQ_COLD uint32_t seq_cap_recorded(uint64_t clk, uint32_t div, uint32_t n, uint32_t lat_clk)
{
    if (!div || !n || clk <= lat_clk) return 0;
    const uint64_t got = (clk - lat_clk) / div;   /* sample i is latched (i + 1) periods after the start */
    return got <= 1u ? 0u : got - 1u >= n ? n : (uint32_t)(got - 1u);   /* one held back: the writer's margin */
}

SEQ_COLD static void cap_stop(seq_run_t *r, int err, bool keep)
{
    seq_cap_t *c = &r->cap;
    if (c->state != SEQ_CAPS_ARMED && c->state != SEQ_CAPS_STARTED && c->state != SEQ_CAPS_STEP) return;
    if (c->trig && c->sphase == SEQ_CSP_POLL && r->h.hard_edge) (void)r->h.hard_edge(r->h.ctx, 0);   /* the trigger's latch off */
    c->sphase = SEQ_CSP_END;
    c->due = UINT64_MAX;
    c->la_got = c->adc_got = 0;
    if (keep && c->state == SEQ_CAPS_STARTED) {
        const uint64_t now = now_ext(r), edge = c->issued + c->comp_ns / NS_PER_TICK;
        const uint64_t clk = now > edge ? (now - edge) * (SEQ_CAP_CLK_HZ / 1000000u) / (SEQ_TICKS_PER_S / 1000000u) : 0u;
        c->la_got = seq_cap_recorded(clk, c->la_div, c->la_n, 0u);
        c->adc_got = seq_cap_recorded(clk, c->adc_div, c->adc_n,
            c->adc_div < 60u ? SEQ_CAP_ADC_FAST_LAT_CLK : SEQ_CAP_ADC_LAT_CLK);
    }
    if (r->h.cap) (void)r->h.cap(r->h.ctx, SEQ_CAP_STOP, c);
    c->state = SEQ_CAPS_DONE;
    if (err > c->err || c->err == SEQ_CAPE_MEMORY) c->err = (uint8_t)err;
}

/* ---- a capture step (bp.capture, 5c-3): timer items (c->due, md_update): its start write at its time from the body's
   t0, then with a trigger the edge latch's poll (every 50 us), and its stop at the edge + post (or at the timeout) ---- */
static int cap_write(seq_run_t *r, uint64_t target);
SEQ_COLD static void cap_item(seq_run_t *r)
{
    seq_cap_t *c = &r->cap;
    if (c->state == SEQ_CAPS_STEP) (void)cap_write(r, c->target);
    else if (c->sphase == SEQ_CSP_POLL) {
        uint8_t b[4];
        const int sr = r->h.hard_status(r->h.ctx, b);
        const uint64_t s1 = now_ext(r);
        if (sr == 0 && (b[0] & SEQ_HS_EDGE)) {
            uint64_t tick = s1;
            /* the FPGA's timestamp, unless a sync edge since the last poll replaced it (then the poll's time) */
            c->t_exact = r->hard_ok && r->hl_tick < c->target && s1 - c->target < ns_ticks(SEQ_WAIT_POLL_GAP_NS);
            if (c->t_exact) {
                tick = edge_tick(r, s1, b);
                if (tick > s1 || tick + ns_ticks(SEQ_WAIT_POLL_GAP_NS) < c->target) { tick = s1; c->t_exact = 0; }
            }
            (void)r->h.hard_edge(r->h.ctx, 0);
            c->triggered = 1;
            c->e_ns = (int64_t)(tick - r->t0b) * (int64_t)SEQ_NS_PER_TICK;
            c->sphase = SEQ_CSP_STOP;
            c->due = tick + c->post_tk;
        } else if (sr != 0 || s1 >= c->tdl) {   /* the timeout (or the latch did not answer): no trigger */
            if (c->require_trig) {
                faultm(r, c->cstep, sr != 0 ? SEQ_FM_CAP_LATCH : SEQ_FM_CAP_TRIGGER);
                if (sr == 0) r->fcat = SEQ_FC_CAPTURE;
            }
            cap_stop(r, SEQ_CAPE_NONE, true);
        } else {
            c->target = s1;
            c->due = s1 + ns_ticks(SEQ_FS_EDGE_POLL_NS);
        }
    } else if (c->sphase == SEQ_CSP_STOP) cap_stop(r, SEQ_CAPE_NONE, true);
    md_update(r);
}

/* After finally: wait for the capture's end (its own sample count). 1: still recording. */
SEQ_COLD static int cap_wait(seq_run_t *r)
{
    seq_cap_t *c = &r->cap;
    if (c->state == SEQ_CAPS_ARMED || c->state == SEQ_CAPS_STEP) { cap_stop(r, SEQ_CAPE_SKIPPED, false); return 0; }
    if (c->state != SEQ_CAPS_STARTED) return 0;
    if (r->aborted) { cap_stop(r, SEQ_CAPE_ABORTED, true); return 0; }
    /* a capture step's trigger or stop after the body: at its time, not at the worker's next tick (bench #367: the
       stop came 0.95 ms after edge + post). A sync run sleeps to it; an async one only for the last stretch (its
       stop, or the trigger's timeout) within a worker tick, else the worker's loop runs between (polls a tick apart) */
    while (c->sphase == SEQ_CSP_POLL || c->sphase == SEQ_CSP_STOP) {
        const uint64_t now = now_ext(r);
        if (now >= c->due) cap_item(r);
        if (c->state != SEQ_CAPS_STARTED) return 0;
        if (c->sphase == SEQ_CSP_END) break;
        const uint64_t end = c->sphase == SEQ_CSP_STOP ? c->due : c->tdl;
        if (!r->h.sleep_until || r->async >= 0 || (r->bg && end > now + ns_ticks(SEQ_ASYNC_LOOP_NS))) return 1;
        if (c->due > now_ext(r)) { r->h.sleep_until(r->h.ctx, (uint32_t)c->due); clock_sync(r); }
    }
    const int rc = r->h.cap(r->h.ctx, SEQ_CAP_POLL, c);
    if (rc == 1) {
        if (now_ext(r) <= r->cap_dl) return 1;
        cap_stop(r, SEQ_CAPE_TIMEOUT, false);
        return 0;
    }
    c->state = SEQ_CAPS_DONE;
    if (rc < 0) { c->la_got = c->adc_got = 0; c->err = (uint8_t)-rc; }
    return 0;
}

/* At its time before t0: the capture's start write, masked like a bounded step's. 1: not yet, 0 started,
   -1 failed. */
SEQ_COLD static int cap_start(seq_run_t *r, uint64_t now)
{
    seq_cap_t *c = &r->cap;
    const uint64_t target = r->t0 - c->back_ns / NS_PER_TICK;   /* lead[1] holds it: t0 is later */
    if (target > now + SEQ_SPIN_TICKS) return 1;
    return cap_write(r, target);
}

/* The capture's start write at target (the run option's before t0, a step's at its time): masked like a bounded
   step's; then a step's trigger (cap_go). 0 started, -1 failed. */
SEQ_COLD static int cap_write(seq_run_t *r, uint64_t target)
{
    seq_cap_t *c = &r->cap;
    seq_sres_t rs;
    const int rc = run_split(r, c->frame, target, &rs);
    c->issued = target + (uint32_t)(rs.late_ns > 0 ? rs.late_ns : 0) / NS_PER_TICK;
    c->late_ns = rs.late_ns;
    c->masked_ns = rs.masked_ns;
    if (rc != 0) { cap_stop(r, SEQ_CAPE_START, false); return -1; }
    c->state = SEQ_CAPS_STARTED;
    (void)r->h.cap(r->h.ctx, SEQ_CAP_STARTED, c);
    r->cap_dl = c->issued + ((uint64_t)c->dur_ms + 2000u) * (SEQ_TICKS_PER_S / 1000u);   /* its window, the writer, the poll */
    if (!c->step_on) return 0;
    /* a capture step: with a trigger, the edge latch armed and its polls from here; else it records its window
       and ends on its own */
    c->due = UINT64_MAX;
    c->sphase = SEQ_CSP_END;
    if (!c->trig) return 0;
    if (!r->h.hard_edge || r->h.hard_edge(r->h.ctx, c->trig | SEQ_EDGE_FINE) != 0) {
        faultm(r, c->cstep, SEQ_FM_CAP_LATCH);
        cap_stop(r, SEQ_CAPE_START, true);
        return 0;
    }
    c->sphase = SEQ_CSP_POLL;
    c->tdl = r->t0b + c->to_tk;
    c->target = now_ext(r);   /* from here: the last poll */
    c->due = c->target + ns_ticks(SEQ_FS_EDGE_POLL_NS);
    md_update(r);
    return 0;
}

static void occ_close(seq_run_t *r, unsigned i);
static void finish(seq_run_t *r)
{
    if (r->hard_ok) {
        r->hk = (double)r->h_kq / 281474976710656.0;
        /* the ratio over the whole base, from the sync edge to the last apply (the run refines it only as the base
           doubles, off the 41 us path): the result's ppm and the next run's cache */
        if (r->ha_tick > r->hl_tick && r->ha_ts > r->hs_ts) {
            const double k = (double)(r->ha_ts - r->hs_ts) / (double)(r->ha_tick - r->hs_tick);
            if (k > HK_NOM * 0.999 && k < HK_NOM * 1.001) { r->hk = k; r->hl_tick = r->ha_tick; r->hl_ts = r->ha_ts; }
        }
        /* the next run's ratio: only one measured over 100 ms or more (one clock in 2.4 million: 0.4 ppm) */
        if (r->hl_tick - r->hs_tick >= SEQ_TICKS_PER_S / 10u) seq_hard_k_cache = r->hk;
    }
    posts(r);
    uart_end_now(r);
    mark_reset(r);
    if (r->ostat) for (unsigned i = 0; i < r->nsteps; i++) occ_close(r, i);
    r->phase = SEQ_PH_DONE;
    r->total_ticks = now_ext(r) - r->started_ticks;
    r->res_fn = res_cb;
    if (r->h.alloc && !r->result) {
        r->result = r->h.alloc(SEQ_RESULT_MAX);
        if (r->result && r->h.result) r->result_len = (uint32_t)r->h.result(r->h.ctx, r, r->result, SEQ_RESULT_MAX);
        if (r->result && r->result_len == 0) {   /* the result image could not run (busy, missing) or the result had no room */
            bp_emit_t e;
            bp_emit_init(&e, r->result, SEQ_RESULT_MAX);
            bp_emit(&e, "{\"ok\":false,\"run_id\":%lu,\"status\":\"%s\",\"steps\":[],\"steps_unavailable\":true,\"faults\":[{\"cat\":\"result\","
                        "\"step\":-1,\"line\":0,\"code\":\"\",\"message\":\"the pod could not write this run's result: its steps and checks are "
                        "unknown\"}]}", (unsigned long)r->run_id, seq_run_status(r));
            r->result_len = (uint32_t)bp_emit_len(&e);
        }
    }
}


/* ---- control flow (phase 5) ---- */

/* The executor goes on at step tgt (a jump, a deadline's expiry, return): the post operations of the steps that ran
   before it first (they are in program order from post_next: a loop's next pass would leave them out, and the read
   values with them), then post_next follows. */
SEQ_COLD static void jump_to(seq_run_t *r, unsigned tgt)
{
    async_poll(r, true);
    posts(r);
    r->next = (uint16_t)tgt;
    r->post_next = (uint16_t)tgt;
}

/* t0 moves by d ticks: the steps after a jump keep their planned times from it. Every time is on the sequence clock
   (the hard steps' too, hard_plan_q), so a loop of N iterations lands where its unrolled form does. */
SEQ_COLD static void shift_t0(seq_run_t *r, int64_t d)
{
    r->t0 += (uint64_t)d;
}

static void dl_update(seq_run_t *r)
{
    r->dl_min = UINT64_MAX;
    for (unsigned k = 0; k < SQ_NEST_MAX; k++) if ((r->dmask & (1u << k)) && r->dl[k] < r->dl_min) r->dl_min = r->dl[k];
}

/* A step's occurrence ended: its counts, and a copy while there is room. */
/* occ_close and occ_enter in the hard steps' block: in a loop they run between two hard steps 41 us apart (bench 7c:
   cache_misses 43, prep 5.6 us instead of 2.4, the second step of every pass missed) */
SEQ_PATH_TEXT SEQ_COLD static void occ_close(seq_run_t *r, unsigned i)
{
    seq_sres_t *rs = &r->res[i];
    if (!rs->ran || !r->ostat) return;
    seq_ostat_t *o = &r->ostat[i];
    if (o->n == 0u || rs->late_ns < o->late_min_ns) o->late_min_ns = rs->late_ns;
    if (o->n == 0u || rs->late_ns > o->late_max_ns) o->late_max_ns = rs->late_ns;
    o->late_sum_ns += rs->late_ns;
    o->n++;
    if (rs->ran == 2u) o->faults++;
}

/* The executor comes to step i: the occurrence before (the same step, an iteration ago) is complete. */
SEQ_PATH_TEXT SEQ_COLD static void occ_enter(seq_run_t *r, unsigned i)
{
    seq_sres_t *rs = &r->res[i];
    const uint8_t k = r->steps[i].kind;
    if (rs->ran && (k == SQ_K_CALL || k == SQ_K_DEADLINE)) {   /* the ones the result lists */
        occ_close(r, i);
        if (r->occ && r->nocc < SEQ_OCC_MAX) { r->occ[r->nocc].r = *rs; r->occ[r->nocc].step = (uint16_t)i; r->nocc++; }
        else r->occ_dropped++;
    }
    if (rs->ran) {   /* not memset: libc, outside the block (the barrier keeps the compiler from making it one) */
        uint32_t *w = (uint32_t *)(void *)rs;
        for (unsigned k = 0; k < sizeof(*rs) / 4u; k++) { w[k] = 0; __asm__ volatile("" ::: "memory"); }
    }
    for (unsigned k = 0; k < SQ_NEST_MAX; k++) rs->iter[k] = r->lc[k];
    if (r->phase == 1u) rs->anchor_us = sto_us((int64_t)(r->t0 - r->t0b));
}

#define SEQ_REANCHOR_NS 3000u   /* from a decision to the next step's work: the flow steps, its result entry */
/* After a decision (a jump, a deadline's expiry) at `now`: the next call must still have the time it needs before it
   (a bounded step's window lead, all of it; a best-effort one half the reaction time). When the decision came later than
   that (a best-effort step before it ran long), t0 moves by the difference: the steps after it keep their times from
   the decision instead of all reporting the same, growing lateness (each occurrence's anchor_us says where t0 was).
   timing counts these moves. A flow step before the next call makes its own check. */
SEQ_COLD static void reanchor(seq_run_t *r, uint64_t now)
{
    unsigned c = r->next;
    /* a block's end decides nothing: the step after a met wait or a loop that ended by its condition counts too */
    while (c < r->pend && r->steps[c].kind != SQ_K_CALL && (!SQ_K_FLOW(r->steps[c].kind) || r->steps[c].kind == SQ_K_DEADLINE_END)) c++;
    if (c >= r->pend || r->steps[c].kind != SQ_K_CALL) return;
    const seq_pstep_t *cs = &r->steps[c];
    uint32_t own = 0;
    if (cs->level != SEQ_LV_BEST_EFFORT && cs->frame != SQ_NONE) {
        const seq_frame_t *f = frame_at(r, cs->frame);
        own = (uint32_t)cs->comp_ns + SEQ_GUARD_NS + (cs->level == SEQ_LV_HARD ? cs->win_ns + SEQ_HARD_PREP_NS : 0u) +
              ((f->flags & SEQ_FF_PRE) ? (f->res == SEQ_RES_ADC ? SEQ_PRE_ADC_NS : SEQ_PRE_BUS_NS) : 0u);
    }
    /* a bounded or hard step keeps all of its own lead (its window, the guard, the work before it) and the executor's
       few us to get to it: never late. A best-effort one: half the reaction time. */
    const uint64_t need = now + ns_ticks(own ? own + SEQ_REANCHOR_NS : SEQ_DECIDE_NS / 2u);
    const uint64_t due = r->t0 + cs->t;
    if (due >= need) return;
    const uint64_t d = need - due;
    shift_t0(r, (int64_t)d);
    r->dec_late_n++;
    if ((uint32_t)ticks_ns(d) > r->dec_late_max_ns) r->dec_late_max_ns = (uint32_t)ticks_ns(d);
}

/* A deadline expired: on after its block, t0 on now (the steps after it keep their times from the block's end). */
SEQ_COLD static void dl_expire(seq_run_t *r, uint64_t now)
{
    unsigned k = SQ_NEST_MAX;
    while (k-- > 0u) if ((r->dmask & (1u << k)) && r->dl[k] <= now) break;
    if (k >= SQ_NEST_MAX) return;
    const unsigned d = r->dl_step[k];
    const seq_pstep_t *ds = &r->steps[d];
    for (unsigned j = k; j < SQ_NEST_MAX; j++) r->dmask &= (uint8_t)~(1u << j);   /* and the ones inside it */
    dl_update(r);
    seq_sres_t *rs = &r->res[d];
    rs->value = (double)sto_us((int64_t)(now - r->dls[k]));
    rs->end_us = sto_us((int64_t)(now - r->t0));
    rs->ran = (ds->flags & SQ_SF_FAULT) ? 2u : 1u;
    rs->hard = 0x80u;   /* expired */
    const unsigned end = ds->tgt;
    shift_t0(r, (int64_t)(now - (r->t0 + r->steps[end].t)));
    jump_to(r, end + 1u);
    reanchor(r, now_ext(r));
    if (ds->flags & SQ_SF_FAULT) {
        const bool first = !r->failed;   /* the run's category: only when this is its first fault */
        faultm(r, d, (ds->flags & SQ_SF_WAIT) ? SEQ_FM_WAIT_POLL : SEQ_FM_DEADLINE);
        if (first) r->fcat = SEQ_FC_DEADLINE;
    }
}

/* Run the flow step at r->next. */
SEQ_COLD static void flow_step(seq_run_t *r, const seq_pstep_t *st)
{
    const unsigned i = r->next;
    seq_sres_t *rs = &r->res[i];
    const uint64_t now = now_ext(r);
    rs->ran = 1;
    rs->issued_us = sto_us((int64_t)(now - r->t0));
    bool take = false;
    switch (st->kind) {
    case SQ_K_JUMP:
        take = true;
        if ((st->flags & SQ_SF_BACK) && r->dmask && now >= r->dl_min) { dl_expire(r, now); return; }
        break;
    case SQ_K_BRANCH: {
        double v = 0;
        async_poll(r, true);
        posts(r);
        const bool ev = deval(r, st->expr, 0, &v) == SEQ_EV_OK;
        take = ev && v == 0.0;
        /* past a deadline: a while loop's condition that ends the loop still counts (its reads started before the
           deadline: a wait's read that met it); anything else ends the block */
        const seq_pstep_t *pe = take && st->tgt > 0u ? &r->steps[st->tgt - 1u] : NULL;   /* the step before its target */
        if (r->dmask && now >= r->dl_min && !(pe && (pe->kind == SQ_K_LOOP_END || (pe->kind == SQ_K_JUMP && (pe->flags & SQ_SF_BACK))))) {
            dl_expire(r, now);
            return;
        }
        if (!ev) { rs->ran = 2; faultm(r, i, SEQ_FM_BRANCH_EVAL); r->next++; return; }
        rs->value = v != 0.0 ? 1.0 : 0.0;
        break;
    }
    case SQ_K_LOOP:
        r->lv[st->slot] = st->lo;
        r->lc[st->slot] = 0;
        take = !(st->flags & SQ_SF_WHILE) && (st->inc > 0 ? st->lo >= st->hi : st->lo <= st->hi);
        if (!take) { r->next++; return; }   /* no decision: the first iteration is planned as straight-line code */
        break;
    case SQ_K_LOOP_END: {
        const seq_pstep_t *l = &r->steps[st->tgt - 1u];
        const int64_t v = (int64_t)r->lv[st->slot] + l->inc;   /* 64 bits: range() near the int32 limit ends, never wraps */
        take = (st->flags & SQ_SF_WHILE) || (l->inc > 0 ? v < l->hi : v > l->hi);
        if (take) { r->lv[st->slot] = (int32_t)v; r->lc[st->slot]++; }
        else r->lc[st->slot] = 0;
        break;
    }
    case SQ_K_DEADLINE: {   /* its time counts from its place on the plan (the executor comes to it early, after a sleep) */
        const uint64_t at = r->t0 + st->t > now ? r->t0 + st->t : now;
        r->dl_step[st->slot] = (uint16_t)i;
        r->dls[st->slot] = at;
        r->dl[st->slot] = at + (uint64_t)st->dj;
        r->dmask |= (uint8_t)(1u << st->slot);
        dl_update(r);
        r->next++;
        return;
    }
    case SQ_K_SET: {   /* a variable: its value now (a read before it posted first) */
        double v = 0;
        async_poll(r, true);
        posts(r);
        if (deval(r, st->expr, 0, &v) != SEQ_EV_OK) { rs->ran = 2; faultm(r, i, SEQ_FM_SET_EVAL); }
        else { r->vval[st->id & (SQ_VARS_MAX - 1u)] = v; r->vset |= (uint16_t)(1u << (st->id & (SQ_VARS_MAX - 1u))); }
        r->next++;
        return;
    }
    case SQ_K_DEADLINE_END: {
        const unsigned d = st->tgt;
        r->res[d].fpga_ts = -1;   /* a polled wait: its last read's time, from the body's first t0 (the result's measured_us) */
        for (unsigned j = i; j-- > d + 1u;)
            if (r->steps[j].kind == SQ_K_CALL && r->res[j].ran) { r->res[d].fpga_ts = (int64_t)r->res[j].issued_us + r->res[j].anchor_us; break; }
        r->dmask &= (uint8_t)~(1u << st->slot);
        dl_update(r);
        r->res[d].value = now > r->dls[st->slot] ? (double)sto_us((int64_t)(now - r->dls[st->slot])) : 0.0;
        r->res[d].end_us = sto_us((int64_t)(now - r->t0));
        rs->ran = 0;
        r->next++;
        return;
    }
    default: break;
    }
    if (take) { shift_t0(r, st->dj); jump_to(r, st->tgt); }
    else r->next++;
    reanchor(r, now_ext(r));
}


/* ---- safety (phase 5b): the trip, safe_state, link loss, max_duration, max_misses, monitors ---- */

/* An emergency: the body stops, safe_state runs (when the program has one), then finally. Only during the body; a second
   one (or one during safe_state or finally) is only counted. The caller recorded the fault (the body stops on it). */
SEQ_COLD static void seq_trip(seq_run_t *r, uint8_t reason)
{
    if (r->phase != SEQ_PH_BODY || r->trip) { r->trip_ignored++; return; }
    r->trip = reason;
    r->trip_tick = now_ext(r);
}

/* The run's connection: closed (the net task's flag) or silent past link_timeout_ms. */
SEQ_PATH_TEXT SEQ_COLD static void link_check(seq_run_t *r, uint64_t now)
{
    uint32_t seen = r->link_n;
    const int closed = r->h.link(r->h.ctx, &seen);
    if (seen != r->link_n) { r->link_n = seen; r->link_seen = now; }
    if (r->link_lost || r->phase >= SEQ_PH_DONE) return;
    const uint64_t to = (uint64_t)r->opts.link_timeout_ms * (SEQ_TICKS_PER_S / 1000u);
    if (!closed && !(to && now > r->link_seen + to)) return;
    r->link_lost = closed ? 1u : 2u;
    r->link_lost_at = now;
    if (r->phase > SEQ_PH_BODY) return;   /* safe_state and finally run to their end (recorded in the result) */
    faultm(r, r->next < r->nsteps ? r->next : 0, closed ? SEQ_FM_LINK_CLOSED : SEQ_FM_LINK_TIMEOUT);
    r->fcat = SEQ_FC_CONNECTION;
    seq_trip(r, SEQ_TRIP_LINK);
}

SEQ_COLD static void md_update(seq_run_t *r)
{
    r->md_min = UINT64_MAX;
    for (unsigned k = 0; k < r->nmd; k++) if (r->md[k].active && r->md[k].expiry < r->md_min) r->md_min = r->md[k].expiry;
    for (unsigned k = 0; r->fsx && k < r->fsx->n; k++) {   /* duration= (a hard end: its lead before) */
        const uint64_t d = r->fsx->s[k].off_due - ((int)k == r->fs_edge && r->fsx->armed == SEQ_FSA_TIMED ? ns_ticks(SEQ_FS_HOFF_LEAD_NS) : 0u);
        if (r->fsx->s[k].off_due != UINT64_MAX && d < r->md_min) r->md_min = d;
    }
    if (r->fsx && r->fsx->epoll < r->md_min) r->md_min = r->fsx->epoll;   /* the edge set's latch poll */
    if (r->stx && r->stx->dac_due < r->md_min) r->md_min = r->stx->dac_due;   /* the DAC stimulus's end */
    if (r->cap.step_on && r->cap.due < r->md_min) r->md_min = r->cap.due;   /* a capture step's item */
}

/* ---- the stimulus on a DAC output (5c-2b): the waveform memory plays it from its STIM step's start frame ---- */

/* Its value and code at `now`: the sample the waveform memory plays then (it ends on the program's last). */
SEQ_COLD static uint16_t dac_level(const seq_run_t *r, seq_stim_t *s, uint64_t now)
{
    const double el = now > s->start ? (double)(now - s->start) / (double)SEQ_TICKS_PER_S : 0;
    uint32_t k = (uint32_t)(el * s->rate);
    if (s->repeat) k %= s->n ? s->n : 1u;
    if (!s->repeat && k + 1u >= s->nreal) { s->last = sd_stim_value(&s->st, 0, s->dur); return s->code_end; }
    s->last = sd_stim_value(&s->st, 0, (double)k * s->tstep);
    return r->h.dac_code ? r->h.dac_code(r->h.ctx, s->dac - 1, s->last) : s->code_end;
}

/* It ends (why 0: its program's end, the timer; 1 stimulus_stop, 3 the body's end): the waveform stops and the DAC
   holds the level it played (STOP_DAC, DAC_CTRL hold), the state the handler records. */
SEQ_COLD static void dac_end(seq_run_t *r, uint8_t why)
{
    seq_stims_t *sx = r->stx;
    seq_stim_t *s = &sx->s[sx->dac];
    if (s->state != SEQ_STS_RUN) return;
    const uint64_t now = now_ext(r);
    const bool natural = !s->repeat && now >= sx->dac_due;
    const uint64_t at = natural ? sx->dac_due : now;
    sx->dac_due = UINT64_MAX;
    uint16_t code = s->code_end;
    if (natural) s->last = sd_stim_value(&s->st, 0, s->dur);   /* the program's last sample */
    else code = dac_level(r, s, at);
    seq_frame_t f;
    seq_dacstim_end(&f, (unsigned)(s->dac - 1), code);
    int rc = -1;
    if (r->h.split_exec) {
        const uint32_t m = r->h.mask ? r->h.mask(r->h.ctx) : 0u;
        rc = r->h.split_exec(r->h.ctx, &f);
        if (r->h.unmask) r->h.unmask(r->h.ctx, m);
    }
    const uint64_t done = now_ext(r);
    if (rc == 0 && r->h.split_post) { double v; char w[8]; r->h.split_post(r->h.ctx, &f, &v, w, sizeof(w)); }
    if (rc != 0) fault_as(r, s->step, "", "the DAC stimulus's end level could not be written", SEQ_FM_NONE);
    s->state = natural ? SEQ_STS_END : SEQ_STS_STOP;
    s->stop_step = natural ? 0u : why;
    s->stop_us = natural ? s->start_us + (int32_t)(s->dur * 1e6 + 0.5) : sto_us((int64_t)(now - r->t0b));
    s->end_late_us = sto_us((int64_t)(done > at ? done - at : 0));
    md_update(r);
}

/* Its STIM step's start frame went out (eff: the START_DAC frame's effect), or a bp.dac_stop ended it. */
SEQ_COLD static void dac_md(seq_run_t *r, const seq_pstep_t *st, unsigned i, uint64_t eff)
{
    seq_stims_t *sx = r->stx;
    if (!sx || sx->dac < 0 || r->res[i].ran != 1) return;
    seq_stim_t *s = &sx->s[sx->dac];
    if (st->kind == SQ_K_STIM) {
        s->state = SEQ_STS_RUN;
        s->start = eff;
        s->start_us = sto_us((int64_t)(eff - r->t0b));
        s->stop_us = -1;
        s->stop_step = 0;
        sx->last[s->tgt] = (uint8_t)(sx->dac + 1);
        if (!s->repeat) sx->dac_due = eff + (uint64_t)((double)(s->nreal - 1u) / s->rate * (double)SEQ_TICKS_PER_S + 0.5);
    } else if (s->state == SEQ_STS_RUN) {   /* bp.dac_stop: the DAC is the handler's again */
        (void)dac_level(r, s, eff);
        s->state = SEQ_STS_STOP;
        s->stop_step = 4u;
        s->stop_us = sto_us((int64_t)(eff - r->t0b));
        sx->dac_due = UINT64_MAX;
    }
    md_update(r);
}

/* A body step that writes an output with a timer ran (its effect at `eff`): start it or stop it. */
SEQ_COLD static void md_step(seq_run_t *r, const seq_pstep_t *st, unsigned i, uint64_t eff)
{
    if (st->md == SEQ_MD_STIM) { dac_md(r, st, i, eff); return; }
    seq_md_t *m = &r->md[st->md];
    if (r->res[i].ran != 1) return;
    if (st->sf & SEQ_S5_MD_START) {
        m->active = 1;
        m->step = (uint16_t)i;
        m->limit_us = st->md_us;
        m->set = eff;
        m->expiry = eff + (uint64_t)st->md_us * (SEQ_TICKS_PER_S / 1000000u);
    } else m->active = 0;
    md_update(r);
}

/* Put an output back to its default (its prebuilt request, best effort: the handler). */
SEQ_COLD static void md_reset(seq_run_t *r, seq_md_t *m)
{
    m->active = 0;
    if (m->frame != SQ_NONE && r->phase == SEQ_PH_BODY && r->h.split_exec) {   /* bounded: at once, then its table update */
        seq_sres_t rs;
        memset(&rs, 0, sizeof(rs));
        const int rc = run_split(r, m->frame, now_ext(r), &rs);
        m->reset_at = now_ext(r);
        if (rc == 0) post_one(r, m->frame, m->step);
        m->expired |= rc == 0 ? 0u : 2u;
        md_update(r);
        return;
    }
    r->reply[0] = '\0';
    r->h.exec(r->h.ctx, r->pool + m->reset, r->reply, SEQ_REPLY_MAX);
    clock_sync(r);
    m->reset_at = now_ext(r);
    m->expired |= strstr(r->reply, "\"status\":\"ok\"") ? 0u : 2u;   /* 2: the reset failed */
    md_update(r);
}

/* A timer ran out: the reset now, then (in the body) the max_duration fault and the trip. */
SEQ_COLD static void md_expire(seq_run_t *r, uint64_t now)
{
    if (r->fsx && r->fsx->epoll <= now) fs_edge_check(r);
    for (unsigned k = 0; r->fsx && k < r->fsx->n; k++)
        if ((int)k == r->fs_edge && r->fsx->armed == SEQ_FSA_TIMED && r->fsx->s[k].off_due <= now + ns_ticks(SEQ_FS_HOFF_LEAD_NS)) fs_hard_off(r, k);
        else if (r->fsx->s[k].off_due <= now) fs_switch(r, k, false, SQ_NONE, SEQ_FSS_DURATION);   /* a fault set's duration= */
    if (r->stx && r->stx->dac_due <= now) dac_end(r, 0);
    if (r->cap.step_on && r->cap.due <= now) cap_item(r);
    for (unsigned k = 0; k < r->nmd; k++) {
        seq_md_t *m = &r->md[k];
        if (!m->active || m->expiry > now) continue;
        m->expired |= 1u;
        md_reset(r, m);
        if (r->phase == SEQ_PH_BODY) {
            faultm(r, m->step, SEQ_FM_MAX_DURATION);
            r->fcat = SEQ_FC_MAX_DURATION;
            seq_trip(r, SEQ_TRIP_MAX_DURATION);
        }
    }
}

/* safe_state and finally: a max_duration that runs out there is reset (reported expired, no fault: these sections
   run to their end). true: one was. */
SEQ_COLD static bool md_late(seq_run_t *r)
{
    const uint64_t now = now_ext(r);
    bool any = false;
    for (unsigned k = 0; k < r->nmd; k++) {
        seq_md_t *m = &r->md[k];
        if (!m->active || m->expiry > now) continue;
        m->expired |= 1u;
        md_reset(r, m);
        any = true;
    }
    r->md_min = UINT64_MAX;   /* the outputs' timers only: the other timers ended with the body */
    for (unsigned k = 0; k < r->nmd; k++) if (r->md[k].active && r->md[k].expiry < r->md_min) r->md_min = r->md[k].expiry;
    return any;
}

/* A bounded or hard body step missed (step_done): it counts toward max_misses (not in miss_ignore). */
SEQ_COLD static void miss_count(seq_run_t *r, const seq_pstep_t *st, unsigned i)
{
    if (st->sf & SEQ_S5_MISS_IGNORE) return;
    if (++r->misses < r->opts.max_misses1 || !r->opts.max_misses1 || r->miss_step >= 0) return;
    r->miss_step = (int16_t)i;
    faultm(r, i, SEQ_FM_MAX_MISSES);
    r->fcat = SEQ_FC_TIMING;
    seq_trip(r, SEQ_TRIP_MAX_MISSES);
}

/* The monitors: the next sample's tick (UINT64_MAX none); those past their scope end. */
SEQ_COLD static uint64_t mon_next(seq_run_t *r)
{
    uint64_t n = UINT64_MAX;
    for (unsigned k = 0; k < r->nmon + r->ntick; k++) {
        seq_mon_t *m = &r->mon[k];
        if (m->state != 1u) continue;
        if (m->due > m->end) { m->state = 2; r->mon_on--; continue; }
        if (m->due < n) n = m->due;
    }
    return n;
}

/* A monitor's sample due now, and room for it before the next window (nw ticks away): its index, else -1 (it slips). */
SEQ_COLD static int mon_pick(seq_run_t *r, uint64_t now, uint64_t nw)
{
    if (mon_next(r) > now) return -1;
    for (unsigned k = 0; k < r->nmon + r->ntick; k++) {
        const seq_mon_t *m = &r->mon[k];
        /* a when=/until= that may switch its set now: the room holds the switch too */
        const uint32_t sw = m->on_fail == SQ_MON_SWITCH && r->fsx && (((r->fsx->on >> SQ_SF_SLOT(r->steps[m->step].flags)) & 1u) != 0u) !=
                            ((r->steps[m->step].flags & SQ_SF_WHEN) != 0u) ? m->sw_ns : 0u;
        if (m->state == 1u && m->due <= now && nw > ns_ticks(m->cost_ns + sw + SEQ_MON_COLD_NS) + GUARD_TICKS) return (int)k;
    }
    return -1;
}

/* A fault set's when= (switch on, once) or until= (switch off, each time the set is on) whose condition held `confirm`
   samples in a row. A set already in that state: the samples are not counted toward it. */
SEQ_COLD static bool mon_switch(seq_run_t *r, seq_mon_t *m, uint64_t b0, const double *val)
{
    const unsigned k = SQ_SF_SLOT(r->steps[m->step].flags);
    const bool on = (r->steps[m->step].flags & SQ_SF_WHEN) != 0u;
    if (!r->fsx || k >= r->fsx->n || (((r->fsx->on >> k) & 1u) != 0u) == on) { m->run = 0; return false; }
    m->violations++;   /* the condition held while it could switch */
    if (++m->run < m->confirm) return false;
    m->run = 0;
    if (!m->tripped) {
        m->tripped = 1;
        m->first_viol = (int64_t)(b0 - r->t0b);
        for (unsigned j = 0; j < m->nrd; j++) m->first_value[j] = (float)val[j];
    }
    fs_switch(r, k, on, SQ_NONE, on ? SEQ_FSS_WHEN : SEQ_FSS_UNTIL);
    if (on && m->state == 1u) { m->state = 2; m->end = b0; r->mon_on--; }   /* when= switches once */
    return true;
}

/* One sample: the reads (their bounded frames, now), the condition, the stats; a confirmed violation acts. */
/* ---- stimuli on emulated sensors (phase 5c): their steps and the sensor tick ---- */

bool seq_stim_done(const seq_run_t *r, unsigned k)
{
    const seq_stims_t *sx = r->stx;
    if (!sx || k >= sx->n) return false;
    const unsigned j = sx->last[sx->s[k].tgt];
    return j && sx->s[j - 1u].state == SEQ_STS_END;
}

/* STIM: the stimulus starts now (one running on its target stops); STIM_STOP: the target's stops (it holds its value). */
SEQ_COLD static void stim_step(seq_run_t *r, const seq_pstep_t *st)
{
    seq_stims_t *sx = r->stx;
    if (!sx || st->id >= sx->n) return;
    if (sx->s[st->id].dac) {   /* the DAC's: its start frame (dac_md); a stop holds the level it plays */
        if (st->kind == SQ_K_STIM_STOP) dac_end(r, 1);
        return;
    }
    const uint64_t now = now_ext(r);
    const int32_t us = sto_us((int64_t)(now - r->t0b));
    const unsigned tg = sx->s[st->id].tgt;
    for (unsigned k = 0; k < sx->n; k++) {
        seq_stim_t *s = &sx->s[k];
        if (s->tgt != tg || s->state != SEQ_STS_RUN) continue;
        s->state = SEQ_STS_STOP;
        s->stop_us = us;
        s->stop_step = st->kind == SQ_K_STIM ? 2u : 1u;
    }
    if (st->kind != SQ_K_STIM) return;
    seq_stim_t *s = &sx->s[st->id];
    s->state = SEQ_STS_RUN;
    s->start = now;
    s->start_us = us;
    s->stop_us = -1;
    s->stop_step = 0;
    sx->last[tg] = (uint8_t)(st->id + 1u);
    if (r->ntick) {   /* its first value at the tick's next room */
        seq_mon_t *m = &r->mon[r->nmon];
        if (m->state == 1u && m->due > now) m->due = now;
    }
}

/* The sensor tick: the running stimuli's values at their time, set by the sensor manager with its update. */
SEQ_COLD static void stim_tick(seq_run_t *r, seq_mon_t *m)
{
    seq_stims_t *sx = r->stx;
    const uint64_t b0 = now_ext(r);
    const bool late = b0 - m->due > m->every;
    uint8_t slot[SQ_STIM_MAX], pidx[SQ_STIM_MAX];
    double val[SQ_STIM_MAX];
    unsigned n = 0;
    for (unsigned k = 0; sx && k < sx->n; k++) {
        seq_stim_t *s = &sx->s[k];
        if (s->state != SEQ_STS_RUN) continue;
        double t = (double)(b0 - s->start) / (double)SEQ_TICKS_PER_S;
        if (!s->repeat && t >= s->dur) {   /* past its segments: the last value, then it holds */
            t = s->dur;
            s->state = SEQ_STS_END;
            s->stop_us = s->start_us + (int32_t)(s->dur * 1e6 + 0.5);   /* its segments' end (the tick that saw it is later) */
        }
        val[n] = sd_stim_value(&s->st, 0, t);
        s->last = val[n];
        slot[n] = s->slot;
        pidx[n] = s->pidx;
        n++;
        s->ticks++;
        if (late) s->late++;
    }
    if (r->h.sensor_tick && r->h.sensor_tick(r->h.ctx, n, slot, pidx, val) != 0) m->errors++;
    const uint64_t b1 = now_ext(r);
    const uint64_t slip = b0 - m->due;
    if (slip > ns_ticks(SEQ_TICK_SLIP_NS)) { m->slipped++; if (slip > m->max_slip) m->max_slip = (uint32_t)(slip > 0xFFFFFFFFu ? 0xFFFFFFFFu : slip); }
    {   /* planned work (prepare counted it against every monitor's period): not a gap, up to the plan (an overrun shows) */
        const uint64_t plan = sx ? ns_ticks(sx->tick_plan_ns) : 0u;
        r->hold += (uint32_t)(b1 - b0 < plan ? b1 - b0 : plan);
    }
    if (sx && b1 - b0 > sx->tick_max) sx->tick_max = (uint32_t)(b1 - b0 > 0xFFFFFFFFu ? 0xFFFFFFFFu : b1 - b0);
    m->samples++;
    m->last = b0;
    m->hold0 = r->hold;
    while (m->due <= b1) m->due += m->every;
    r->busy += b1 - b0;
    r->mon_busy += b1 - b0;
}

SEQ_COLD static void mon_sample(seq_run_t *r, unsigned k)
{
    seq_mon_t *m = &r->mon[k];
    if (m->on_fail == SEQ_MON_TICK) { stim_tick(r, m); return; }
    if (r->post_next < r->next) {   /* a body read's post first: the sample's read would overwrite its value */
        if (r->async >= 0) return;
        posts(r);
    }
    const uint64_t b0 = now_ext(r);
    bool err = false;
    double val[SQ_MON_READS] = { 0, 0 };
    uint64_t tp[4] = { 0, 0, 0, 0 };   /* the parts' ticks (the monitor's read_ns) */
    for (unsigned j = 0; j < m->nrd; j++) {
        const unsigned ri = m->rd[j];
        const seq_pstep_t *st = &r->steps[ri];
        seq_sres_t *rs = &r->res[ri];
        const seq_frame_t *f = frame_at(r, st->frame);
        rs->ran = 2;
        uint64_t t = now_ext(r);
        if (f->flags & SEQ_FF_PRE) {
            if (pre_pending(r, f)) posts(r);
            if (!r->h.split_pre || r->h.split_pre(r->h.ctx, f, false) != 0) { err = true; continue; }
        }
        uint64_t t1 = now_ext(r);
        tp[0] += t1 - t;
        if (run_split(r, st->frame, t1, rs) != 0) {
            if (f->flags & SEQ_FF_PRE) r->h.split_pre(r->h.ctx, f, true);
            rs->ran = 2; err = true; continue;
        }
        t = now_ext(r);
        tp[1] += t - t1;
        char why[8];
        double v = 0;
        const int pr = r->h.split_post ? r->h.split_post(r->h.ctx, f, &v, why, sizeof(why)) : 0;
        tp[2] += now_ext(r) - t;
        if (pr != 0) { rs->ran = 2; err = true; continue; }
        rs->value = val[j] = scaled(r, st, v);
        rs->ran = 1;
        if (m->samples == 0u || val[j] < m->vmin[j]) m->vmin[j] = (float)val[j];
        if (m->samples == 0u || val[j] > m->vmax[j]) m->vmax[j] = (float)val[j];
    }
    double c = 0;
    const uint64_t bc = now_ext(r);
    const bool sw = m->on_fail == SQ_MON_SWITCH;   /* a fault set's when= or until=: it acts when its condition is true */
    const int ev = deval(r, r->steps[m->step].expr, 0, &c);
    const bool viol = sw ? !err && ev == SEQ_EV_OK && c != 0.0 : err || ev != SEQ_EV_OK || c == 0.0;
    const uint64_t b1 = now_ext(r);
    tp[3] = b1 - bc;
    for (unsigned q = 0; q < 4u; q++) if (tp[q] > m->rd_max[q]) m->rd_max[q] = (uint32_t)(tp[q] > 0xFFFFFFFFu ? 0xFFFFFFFFu : tp[q]);
    /* the stats: the slip (from when it was due), the gap since the sample before */
    const uint64_t slip = b0 - m->due;
    if (slip > ns_ticks(5000u)) { m->slipped++; if (slip > m->max_slip) m->max_slip = (uint32_t)(slip > 0xFFFFFFFFu ? 0xFFFFFFFFu : slip); }
    if (m->samples) {
        const uint64_t held = (uint32_t)(r->hold - m->hold0), raw = b0 - m->last;
        const uint64_t gap = raw > held ? raw - held : 0;   /* the steps' and switches' time is planned: not a miss */
        if (gap > m->max_gap) { m->max_gap = (uint32_t)(gap > 0xFFFFFFFFu ? 0xFFFFFFFFu : gap); m->max_gap_at = sto_us((int64_t)(m->last - r->t0b)); }
        if (gap > 2ull * m->every) m->gaps++;
    }
    m->samples++;
    if (err) m->errors++;
    m->last = b0;
    m->hold0 = r->hold;
    while (m->due <= b1) m->due += m->every;   /* on its grid: the ones missed meanwhile are gone (the gap shows it) */
    r->busy += b1 - b0;
    r->mon_busy += b1 - b0;
    if (!viol) { m->run = 0; return; }
    if (sw) { (void)mon_switch(r, m, b0, val); return; }   /* its switch's time is the run's hold (fs_switch) */
    m->violations++;
    if (++m->run < m->confirm || m->tripped) return;
    m->tripped = 1;
    m->first_viol = (int64_t)(b0 - r->t0b);
    for (unsigned j = 0; j < m->nrd; j++) m->first_value[j] = (float)val[j];
    /* the body goes on, unless a timeline stops on monitor faults (stop_on: the queue is dropped, then finally) */
    if (m->on_fail == SQ_MON_FAULT && !(r->tl && (r->tl->stop & (1u << SEQ_TLC_MONITOR)))) { r->mon_fault = true; return; }
    faultm(r, m->step, SEQ_FM_MONITOR);
    r->fcat = SEQ_FC_MONITOR;
    if (m->on_fail == SQ_MON_SAFE) { seq_trip(r, SEQ_TRIP_MONITOR); r->trip_mon = (uint8_t)k; }
}

/* A MON step (at its time: the scope's start) or MON_END (the scope's end). */

/* ---- tasks (phase 5b): one executor, a cursor per task. The running cursor's state is in seq_run_t's fields (the
   step path is the body's, unchanged); a cursor that gives the executor away keeps them in tk->c. Cold: a switch
   happens between steps, never inside a window. ---- */
#ifdef SEQ_HOST_COST
uint32_t seq_host_xchg_ns;   /* host tests: what a cursor switch (or a task's start) costs on the pod (cold code) */
#define SEQ_TASK_XCHG_COST_NS seq_host_xchg_ns
#endif
#define SEQ_TASK_POLL_NS 200000u  /* a parked wait's poll before another cursor's step: its room (status, a sync edge, the switches, warm) */
#define SEQ_TASK_ROOM_NS 50000u   /* a cursor keeps the executor this long before its step (the warm before a hard one) */
#define SEQ_TASK_LATE_NS 2000u    /* a cursor back this late: its step waited for another's (collided_with) */

/* The earliest of the other running cursors (ties: the lower index). */
SEQ_COLD static unsigned cur_best(seq_run_t *r)
{
    unsigned b = r->ci;
    r->c_min = UINT64_MAX;
    for (unsigned k = 0; k <= r->tk->ntask; k++) {
        const seq_cur_t *c = &r->tk->c[k];
        if (k == r->ci || c->state != SEQ_CS_RUN || c->at >= r->c_min) continue;
        r->c_min = c->at;
        b = k;
    }
    return b;
}

/* The executor to cursor `to`; this one wants it back at `at`. */
SEQ_COLD static void cur_xchg(seq_run_t *r, unsigned to, uint64_t at)
{
    seq_tasks_t *tk = r->tk;
    seq_cur_t *c = &tk->c[r->ci];
    const unsigned from = r->ci;
    unsigned last = r->next - 1u;
    while (last && last < r->nsteps && (r->steps[last].kind == SQ_K_SLEEP || r->steps[last].kind == SQ_K_AT)) last--;   /* its last call */
    CPU_COST(SEQ_TASK_XCHG_COST_NS);
    memcpy(&c->s, &r->t0, sizeof(c->s));
    c->end = r->end_t[1];
    c->at = r->dmask && r->dl_min < at ? r->dl_min : at;   /* a deadline of its own that expires first */
    c = &tk->c[to];
    memcpy(&r->t0, &c->s, sizeof(c->s));
    r->end_t[1] = c->end;
    r->ci = (uint8_t)to;
    r->cold = true;
    (void)cur_best(r);
    const uint64_t now = now_ext(r);
    /* back late, after another cursor's step: the step it waited for */
    if (to != from && c->at && c->at + ns_ticks(SEQ_TASK_LATE_NS) < now && c->at != UINT64_MAX && last < r->nsteps && r->next <= r->nsteps &&
        r->steps[last].kind == SQ_K_CALL)   /* not a timeline's item (its slot is past coll) */
        tk->coll[r->next] = (uint16_t)(last + 1u);
}

/* Before an item at `start`: another cursor's comes first (ties: the body, then the tasks in order). Its posts run
   when there is room before it. start 0: a wait polls; another cursor's item within the spin range takes the
   executor, this one polls again when it comes back (SEQ_TASK_ROOM_NS before that one's next step at the latest). */
SEQ_COLD static bool cur_yield(seq_run_t *r, uint64_t start)
{
    const uint64_t now = now_ext(r);
    const bool step = start != 0;
    uint64_t at = start;
    if (!start) { start = now + SEQ_SPIN_TICKS; at = now + ns_ticks(SEQ_TASK_ROOM_NS); }
    const unsigned b = cur_best(r);
    if (b == r->ci || r->c_min > start || (r->c_min == start && b > r->ci)) return false;
    /* a parked wait polls at its time, and only with room before this cursor's step (its status read, a sync edge
       every 20 ms, the switches and the warm): it polled on every switch and pushed a hard step past its edge
       (bench 59b9eef0 4a: 2 misses, 44 us late). pre_item waits for its time. */
    if (r->tk->c[b].s.wst && (r->c_min > now || (step && r->c_min + ns_ticks(SEQ_TASK_POLL_NS) > start))) return false;
    if (r->c_min > now + POST_GAP_TICKS) posts(r);
    cur_xchg(r, b, at);
    return true;
}

/* The body reached a TASK step: the task's cursor starts, on the body's t0 (its steps' times are on it). */
SEQ_COLD static void task_start(seq_run_t *r, const seq_pstep_t *st)
{
    seq_tasks_t *tk = r->tk;
    unsigned k = 0;
    while (k + 1u < tk->ntask && tk->task_step[k] != r->next) k++;
    seq_cur_t *c = &tk->c[k + 1u];
    CPU_COST(SEQ_TASK_XCHG_COST_NS);
    memset(c, 0, sizeof(*c));
    c->s.next = c->s.post_next = st->id;
    c->s.pend = tk->end_step[k];
    c->s.t0 = r->t0;
    c->end = r->steps[c->s.pend].t;
    c->s.dl_min = UINT64_MAX;
    c->state = SEQ_CS_RUN;
    c->t_start = now_ext(r);
    r->c_min = 0;
}

/* A joined task still runs */
SEQ_COLD static bool cur_joined(const seq_run_t *r)
{
    for (unsigned k = 0; k < r->tk->ntask; k++)
        if (r->tk->c[k + 1u].state == SEQ_CS_RUN && (r->steps[r->tk->task_step[k]].flags & SQ_SF_JOIN)) return true;
    return false;
}

/* A cursor's range ended (sec_end, the body's phase). true: another cursor runs (go on); false: the body ends, the
   tasks still running are stopped (their waits ended), the body's state is back. */
SEQ_COLD static bool cur_end(seq_run_t *r)
{
    seq_tasks_t *tk = r->tk;
    const uint64_t now = now_ext(r);
    const bool stop = r->failed || r->aborted;
    if (!stop && r->ci) {   /* a task is done: the body comes back once no joined task runs */
        tk->c[r->ci].state = SEQ_CS_DONE;
        tk->c[r->ci].t_end = now;
        if (tk->c[0].at == UINT64_MAX && !cur_joined(r)) tk->c[0].at = 0;
        cur_xchg(r, cur_best(r), 0);
        return true;
    }
    if (!stop && cur_joined(r)) { cur_xchg(r, cur_best(r), UINT64_MAX); return true; }   /* the body waits for them */
    const unsigned fl = r->fault_step < r->nsteps && r->steps[r->fault_step].sec >= SEQ_SEC_T0 ? r->steps[r->fault_step].sec - SEQ_SEC_T0 + 1u : 0u;
    for (unsigned k = 1; k <= tk->ntask; k++) {
        if (tk->c[k].state != SEQ_CS_RUN) continue;
        cur_xchg(r, k, 0);
        if (r->wst) wait_end(r);
        posts(r);
        tk->c[k].state = stop && k == fl ? SEQ_CS_FAILED : SEQ_CS_CANCELLED;
        tk->c[k].t_end = now;
    }
    cur_xchg(r, 0, 0);
    return false;
}

SEQ_COLD static void mon_step(seq_run_t *r, const seq_pstep_t *st)
{
    if (st->kind == SQ_K_TASK) { task_start(r, st); return; }
    seq_mon_t *m = &r->mon[st->id < SEQ_MON_MAX ? st->id : 0];
    const uint64_t now = now_ext(r), at = r->t0 + st->t > now ? r->t0 + st->t : now;
    if (st->kind == SQ_K_MON_END) { if (at < m->end) m->end = at; return; }
    if (m->state) return;
    m->state = 1;
    m->start = m->due = at;
    m->end = UINT64_MAX;
    r->mon_on++;
}

/* The body ended: the monitors stop. */
SEQ_COLD static void mon_stop(seq_run_t *r, uint64_t now)
{
    for (unsigned k = 0; k < r->nmon + r->ntick; k++) {
        seq_mon_t *m = &r->mon[k];
        if (m->state == 1u) { m->state = 2; if (now < m->end) m->end = now; }
    }
    r->mon_on = 0;
}

/* serve's answer (0 none, 1 answered, 2 | kind << 4 other work waits): the counters; 2 or not */
SEQ_COLD static int serve_count(seq_run_t *r, int rc)
{
    if ((rc & 3) == 1) r->y_served++;
    else if ((rc & 3) == 2) { r->y_busy++; r->y_busy_kind = (uint8_t)(rc >> 4); return 2; }
    return rc & 3;
}

/* A serve, timed: its longest time in this run, and the estimate a monitor's idle time is checked against, from the
   serves that did something (an empty queue costs nothing). The estimate outlives the run: a serve that does not fit
   is never tried, so a run with a tight monitor could not learn it. */
#define SEQ_SERVE_EST0_NS  100000u   /* before the first serve that did something */
volatile uint8_t seq_sleep_kick;
uint32_t seq_serve_est;   /* ticks: how long answering a queued command takes (the longest lately); in tl replies */
uint32_t seq_serve_est_s;   /* the same for short commands (SEQ_SERVE_SHORT): a clock, a poll, a ping */
/* Bench #357 round 4: one estimate, set by the pushes (1.1 ms), never fit between items 1 ms apart, so a clock read
   waited for the queue to run low (its p99 round trip grew 5.9 ms) though it takes a tenth of that */
#define SEQ_SERVE_SHORT 240u   /* a poll is about 165 B, a push of one item 260 */
/* Longer ones by their length: a push of 8 took 1.26 ms, one of 1 far less, and the estimate the small ones had
   pulled down (0.78 ms) let a push of 8 overrun the next item (bench #357 round 5, items 1.5 ms apart).
   The length's part comes on top of a short command's time: by length alone a poll (0.37 ms for 163 B) made a push
   of 8 (0.94 ms for 950 B) look like 2.2 ms, which no gap between items 2 ms apart fit; the pushes waited for the
   ring to run empty and the worker's loop answered them together, items up to 1.4 ms late (bench #357 round 8). */
uint32_t seq_serve_rate;   /* ticks per 64 bytes of a long command beyond seq_serve_est_s (the most lately) */
SEQ_COLD static size_t serve_head(seq_run_t *r) { return r->h.head_len ? r->h.head_len(r->h.ctx) : SIZE_MAX; }
SEQ_COLD static uint32_t serve_est(size_t n)
{
    if (n <= SEQ_SERVE_SHORT) return seq_serve_est_s ? seq_serve_est_s : seq_serve_est;   /* none answered yet: the long one's */
    if (n == SIZE_MAX || !seq_serve_rate) return seq_serve_est;
    const uint64_t e = seq_serve_est_s + (uint64_t)seq_serve_rate * n / 64u;
    return e > UINT32_MAX ? UINT32_MAX : (uint32_t)e;
}
SEQ_COLD static void serve_timed(seq_run_t *r)
{
    const size_t n = serve_head(r);
    uint32_t *est = n <= SEQ_SERVE_SHORT ? &seq_serve_est_s : &seq_serve_est;
    const uint64_t t = now_ext(r);
    const int rc = r->h.serve(r->h.ctx);
    clock_sync(r);
    const uint64_t e = now_ext(r);
    serve_count(r, rc);
    r->y_serve_at = e;
    if (!(rc & 3)) return;
    const uint32_t d = (uint32_t)(e - t);
    if (d > r->y_serve_max) r->y_serve_max = d;
    *est = d > *est ? d : *est - (*est - d) / 4u;
    if (n > SEQ_SERVE_SHORT && n != SIZE_MAX) {
        const uint64_t q64 = (uint64_t)(d > seq_serve_est_s ? d - seq_serve_est_s : 0u) * 64u / n;
        const uint32_t q = q64 > UINT32_MAX ? UINT32_MAX : (uint32_t)q64;
        seq_serve_rate = q > seq_serve_rate ? q : seq_serve_rate - (seq_serve_rate - q) / 4u;
    }
}

/* Between monitor samples: the queued pings (and sequence status) of other connections, at most one a millisecond,
   and only where the estimate fits before the next sample (or timer). Bench 9 (c469af28): an answer took 326 us; it
   never fits a 100 us monitor, so the pings wait for a long sleep or the run's end. */
#define SEQ_SERVE_EVERY_NS 1000000u
SEQ_COLD static bool mon_serve(seq_run_t *r, uint64_t until)
{
    const uint64_t now = now_ext(r);
    if (!r->h.serve || !r->mon_on || now - r->y_serve_at < ns_ticks(SEQ_SERVE_EVERY_NS)) return false;
    const uint32_t e0 = serve_est(serve_head(r));
    const uint64_t est = e0 ? e0 : ns_ticks(SEQ_SERVE_EST0_NS);
    /* a timeline's pushes cannot wait for the run's end: served anyway, the samples slip (max_slip) */
    if (until < now + est + ns_ticks(SEQ_YIELD_MON_NS) && !r->tl) return false;
    serve_timed(r);
    return true;
}

/* Before an item at `start` (a step's window, or with step false the hold to a section's end): the samples and timers
   due first, the wake timer for a gap. 0: start is close (spin as before), 1: further than the spin range
   (SEQ_PUMP_PENDING), 2: something ran or the executor slept (look again).
   The wake timer sleeps toward a sample or a timer at least SEQ_WAKE_STEP_NS before a step, never toward the step:
   the other tasks running up to the step leave the executor's code out of the cache, and a hard step's checks then
   took 5.5 us instead of 2.1 us (bench), which ate the 2.7 us slack of the next hard step 41 us later (its edge came
   before the arm: not applied, 12.8 us late). The last stretch to a step is spun (samples on the way), as before
   the wake timer. Not in the hard steps' block: a step 41 us after the one before skips it (near), and the block
   needs the room (occ_enter). */
SEQ_COLD static int pre_item(seq_run_t *r, uint64_t now, uint64_t start, bool step)
{
    uint64_t item = start;
    if (r->mon_on) { const uint64_t m = mon_next(r); if (m < item) item = m; }
    if (r->md_min < item) item = r->md_min;
    if (r->c_min < item) item = r->c_min;   /* tasks: a parked wait's poll */
    /* an async run gives the worker its whole loop (I2C polls, queued commands) and a tick: only that far ahead */
    if (item > now + SEQ_SPIN_TICKS + (r->bg ? ns_ticks(SEQ_ASYNC_LOOP_NS) : 0u)) {
        /* an I2C power write still running is fed here, not once per worker tick: its second byte and its end came
           1 ms apart and passed the 2 ms bound (bench 5d, 86373bc0: "the I2C transfer did not end in time") */
        if (r->async >= 0) { async_poll(r, false); return 2; }
        return 1;
    }
    if (item < start && start > now + SEQ_SPIN_TICKS && mon_serve(r, item)) return 2;   /* pings, between samples */
    if (item < start && item <= now) {   /* a sample or a timer before the step */
        if (r->md_min <= now) {
            /* a capture's latch poll (an FPGA read) right before a step waits for it: it made a bounded step 2.9 us
               late (bench #367); the step's start is its next time */
            if (step && r->cap.sphase == SEQ_CSP_POLL && r->cap.due <= now && start < now + ns_ticks(SEQ_CAP_POLL_ROOM_NS)) {
                r->cap.due = start;
                md_update(r);
                return 2;
            }
            md_expire(r, now);
            return 2;
        }
        if (r->c_min <= now && cur_yield(r, start)) return 2;
        const int k = mon_pick(r, now, start > now ? start - now : 0u);
        if (k >= 0) { mon_sample(r, (unsigned)k); return 2; }
        item = start;   /* no room: it slips past the step */
    }
    if (r->h.sleep_until && r->async < 0 && (!step || item + ns_ticks(SEQ_WAKE_STEP_NS) <= start) && item > now + ns_ticks(SEQ_WAKE_MIN_NS)) {
        if (next_window(r, now) > POST_GAP_TICKS) posts(r);
        r->h.sleep_until(r->h.ctx, (uint32_t)(item - ns_ticks(SEQ_WAKE_EARLY_NS)));
        clock_sync(r);
        r->pump_in = 0;   /* the other tasks ran */
        r->cold = true;
        return 2;
    }
    if (item < start) { while (now_ext(r) < item) { } return 2; }   /* a sample or a timer just ahead of the step */
    return 0;
}

/* A section's end (or a failed setup): the next section's start, or the run's end. -1: go on; else seq_pump's return.
   Not on the timed path (the body's t0 is set at its end): small. */
SEQ_COLD static int sec_end(seq_run_t *r)
{
    if (r->phase == SEQ_PH_BODY && r->tk && cur_end(r)) return -1;
    /* a failed or aborted setup skips the body; finally still runs (setup may have changed state) */
    async_poll(r, true);
    posts(r);
    if (r->phase == SEQ_PH_BODY && r->opts.safe_any && r->failed && !r->trip) seq_trip(r, SEQ_TRIP_FAULT);
    const bool safe = r->phase == SEQ_PH_BODY && r->trip && r->safe0 < r->fin0;
    if (!safe) uart_end_now(r);   /* a trip's safe_state first: the UART's teardown (I2C, 1.5 ms) after it */
    if (r->phase == 0u) {
        const bool go = !r->failed && !r->aborted;
        if (r->uses_la && r->h.before_body && go) r->h.before_body(r->h.ctx);
        if (go && r->pre_frame != SQ_NONE && r->h.split_exec) {   /* the mark pin, before t0 */
            const uint32_t m = r->h.mask ? r->h.mask(r->h.ctx) : 0u;
            const int rc = r->h.split_exec(r->h.ctx, frame_at(r, r->pre_frame));
            if (r->h.unmask) r->h.unmask(r->h.ctx, m);
            if (rc == 0) { post_one(r, r->pre_frame, r->next); r->mark_dirty = true; }
            else faultm(r, r->next, SEQ_FM_MARK);
        }
        cap_arm(r, go && !r->failed);
        if (go && !r->failed) hard_sync(r);
        if (go && !r->failed) fs_edge_sync(r, true);   /* the edge set armed before t0 */
        r->phase = 1;
        r->pend = r->safe0 < r->fin0 ? r->safe0 : r->fin0;
        while (r->pend > r->next && r->steps[r->pend - 1u].sec != SQ_SEC_BODY) r->pend--;   /* the tasks' ranges, the monitors' reads */
        r->t0 = r->tb = r->t0b = now_ext(r) + r->lead[1];
        r->link_seen = r->t0b;
        if (r->cap.state == SEQ_CAPS_STEP) {   /* a capture step after t0: its start write is a timer item */
            r->cap.target = r->t0b + r->cap.st_tk;
            /* its guard before its time, as a step's window: 1.5 ms early (SEQ_SPIN_TICKS) it spun in run_split up to its
               time and every step planned in between waited for it (bench: a gpio 50 us before it ran 73.5 us late) */
            r->cap.due = r->cap.target - GUARD_TICKS;
            md_update(r);
        }
        if (r->ntick) {   /* the sensor tick runs while the body does */
            seq_mon_t *m = &r->mon[r->nmon];
            m->state = 1;
            m->start = m->due = r->t0b;
            m->end = UINT64_MAX;
            r->mon_on++;
        }
        r->pump_in = 0;   /* hard_sync's 10 ms went to idle calls */
        if (r->hard_ok) {   /* t0 on the FPGA counter (Q16; the double for the result) */
            r->ht0_q = (r->hl_ts << 16) + (int64_t)mulq32(r->t0 - r->hl_tick, r->h_kq);
            r->ht0 = (double)r->ht0_q / 65536.0;
        }
        if (r->start_la > 0 && go && !r->failed) {   /* start_on: t0 is the edge */
            if (wait_begin(r, r->start_la, r->start_edge, r->start_to_us, false, 0) == 0) r->wst = 1;
            else faultm(r, r->next, SEQ_FM_START_LATCH);
        }
        return -1;
    }
    if (r->phase == 1u) {
        if (r->fsx && r->fsx->armed) { fs_edge_check(r); fs_edge_sync(r, false); }   /* a last edge, then the latch off (BUSY back) */
        if (r->aborted || r->timed_out) cap_stop(r, SEQ_CAPE_ABORTED, true);
        /* leaving the body, by its end, return, a fault, abort, timeout or a trip: everything the body had armed */
        if (r->wst || ((r->nwait || r->start_la > 0) && r->failed)) wait_end(r);   /* the latch off */
        if (r->cap.state != SEQ_CAPS_OFF) hard_refresh(r, UINT64_MAX);   /* a captured run's ppm over the whole body */
        r->wst = 0;
        r->w_pre = 0;
        r->dmask = 0;   /* a deadline left armed would expire in finally and jump back (finally ran twice) */
        dl_update(r);
        mark_reset(r);
        r->body_end = now_ext(r);
        mon_stop(r, r->body_end);
        if (r->stx && r->stx->dac >= 0) dac_end(r, 3);   /* the body's end stops the DAC stimulus, on the level it plays */
        if (!safe) fs_all_off(r);
        r->phase = safe ? SEQ_PH_SAFE : SEQ_PH_FINALLY;
        r->next = r->post_next = safe ? r->safe0 : r->fin0;
        r->pend = safe ? (r->fsx ? r->fsx->safe_end : r->fin0) : r->nsteps;
        r->t0 = now_ext(r);
        if (safe) r->safe_ran = 1;
        /* the yield's 20 ms count from here: a trip's safe_state never gives a tick away first (bench: a trip 20 ms
           into a spun body reacted in 948 us instead of 44 us) */
        r->pump_in = 0;
        return -1;
    }
    if (r->phase == SEQ_PH_SAFE) {
        r->safe_ran = 2;
        fs_all_off(r);
        r->phase = SEQ_PH_FINALLY;
        r->next = r->post_next = r->fin0;
        r->pend = r->nsteps;
        r->t0 = now_ext(r);
        return -1;
    }
    if (cap_wait(r)) return SEQ_PUMP_PENDING;
    for (unsigned k = 0; k < r->nmd; k++) if (r->md[k].active) { r->md[k].at_end = 1; md_reset(r, &r->md[k]); }   /* never outlives the run */
    fs_all_off(r);   /* a set finally switched on */
    finish(r);
    return SEQ_PUMP_DONE;
}

/* A step of the body or safe_state ran (its effect at eff, the executor busy since b0): the run's safety bookkeeping. */
SEQ_PATH_TEXT SEQ_COLD static void step_done(seq_run_t *r, const seq_pstep_t *st, unsigned i, uint64_t eff, uint64_t b0)
{
    if (r->phase == SEQ_PH_SAFE) {
        r->res[i].anchor_us = sto_us((int64_t)(r->t0 - r->t0b));   /* its times from the body's first t0 */
        if (r->res[i].ran == 2) r->safe_fail++;
        else if (r->safe_first < 0 && st->kind == SQ_K_CALL) r->safe_first = (int64_t)(eff - r->t0b);
        return;
    }
    if (r->phase != SEQ_PH_BODY) return;
    const uint64_t t = now_ext(r);
    r->busy += t > b0 ? t - b0 : 0u;
    if (st->md >= 0) md_step(r, st, i, eff);
    const seq_sres_t *rs = &r->res[i];
    if (st->level != SEQ_LV_BEST_EFFORT && st->frame != SQ_NONE &&
        ((rs->hard & SEQ_HR_BROKEN) || (st->level != SEQ_LV_HARD && rs->late_ns > (int32_t)st->late_max_100ns * 100)))
    {   /* a miss */
        if (r->tl) r->res[i].hard |= SEQ_HR_MISS;   /* for tl_retire */
        miss_count(r, st, i);
    }
}

/* ---- seq_pump's rare branches, out of the hard steps' path (.text.seq_path fills the 8 KB ICACHE: each byte here
   is one the cache keeps for the path between two hard steps) ---- */

/* The first pump: the run's start. */
SEQ_COLD static void pump_init(seq_run_t *r)
{
    r->started_ticks = now_ext(r);
    r->t0 = r->started_ticks;
    r->link_seen = r->started_ticks;
    r->miss_step = -1;
    r->safe_first = -1;
    r->md_min = UINT64_MAX;
    r->c_min = UINT64_MAX;
    r->pend = 0;
    while (r->pend < r->nsteps && r->steps[r->pend].sec == SQ_SEC_SETUP) r->pend++;
    for (unsigned k = 0; k < r->nmon + r->ntick; k++) r->mon[k].first_viol = -1;
}

/* An abort (fm SEQ_FM_ABORTED) or the body's timeout: the fault and the trip. */
SEQ_COLD static void pump_trip(seq_run_t *r, bool abort)
{
    if (abort) r->aborted = true; else r->timed_out = true;
    faultm(r, r->next < r->nsteps ? r->next : 0, abort ? SEQ_FM_ABORTED : SEQ_FM_TIMEOUT);
    seq_trip(r, abort ? SEQ_TRIP_ABORT : SEQ_TRIP_TIMEOUT);
}

/* A dense stretch's yield: 1 the pump returns pending, 2 it goes on (slept), 0 nothing (a sample just ahead). */
SEQ_COLD static int pump_yield(seq_run_t *r, uint64_t now)
{
    /* past SEQ_YIELD_HARD_NS the yield goes even with a timed step close (12-09 #1: a loop of bounded steps under
       1.5 ms apart never yielded, the watchdog and the network starved): counted when the run goes on */
    if (now - r->pump_in > ns_ticks(SEQ_YIELD_HARD_NS) && next_window(r, now) <= SEQ_SPIN_TICKS) r->y_force = true;
    /* monitors keep their cadence (a tick's yield was a 1 to 2.4 ms gap, bench): the pings answered here, the
       other tasks get the time to the next sample, which slips by the wake's latency (tens of us) at most */
    if (r->mon_on && r->h.sleep_until) {
        /* never a tick with monitors, other work waiting or not (bench 9: 6 tick yields, 2 ms gaps each): the
           worker runs nothing but this run's pings until it ends, and the sleep gives the other tasks the CPU */
        uint64_t m = mon_next(r);
        if (r->md_min < m) m = r->md_min;
        r->y_serve_at = 0;   /* the yield always tries (if it fits) */
        (void)mon_serve(r, m);
        now = now_ext(r);
        if (m > now + SEQ_SPIN_TICKS) m = now + SEQ_SPIN_TICKS;
        if (m > now + ns_ticks(SEQ_YIELD_MON_NS)) {
            r->h.sleep_until(r->h.ctx, (uint32_t)m);
            clock_sync(r);
            r->yields++;
            r->y_mon++;
            r->cold = true;
            r->pump_in = 0;
            return 2;
        }
        return 0;   /* a sample just ahead: it first, the yield on a later pass */
    }
    r->yields++;
    r->y_tick++;
    posts(r);
    return 1;
}

/* After a forced yield: a late decision (t0 moved, in a flow program, when the next step is now late). */
SEQ_COLD static void pump_forced(seq_run_t *r, uint64_t now)
{
    r->y_force = false;
    r->y_forced++;
    const uint32_t n = r->dec_late_n;
    if (r->flow && r->phase == SEQ_PH_BODY) reanchor(r, now);
    if (r->dec_late_n == n) r->dec_late_n++;
}

/* The body's first items: the capture's start, then trigger_out's edge. 1 the pump returns pending, 2 it goes on, 0
   neither is due. */
SEQ_COLD static int pump_start(seq_run_t *r, uint64_t now)
{
    if (r->cap.state == SEQ_CAPS_ARMED) return cap_start(r, now) == 1 ? 1 : 2;   /* before the trigger and the steps */
    if (r->trig_done || r->trig_frame == SQ_NONE || r->trig_step >= 0 || !r->h.split_exec) return 0;
    const uint64_t target = r->t0 - ns_ticks(r->trig_comp_ns);
    if (target > now + SEQ_SPIN_TICKS) return 1;
    r->trig_done = true;
    if (run_split(r, r->trig_frame, target, &r->trig_res) == 0) r->trig_post = true;
    else faultm(r, r->next, SEQ_FM_TRIGGER);
    return 2;
}

/* A deadline around a wait passed: the block ends. */
SEQ_COLD static void pump_wait_dl(seq_run_t *r, uint64_t now)
{
    seq_sres_t *ws = &r->res[r->next];
    ws->ran = 1;
    ws->issued_us = sto_us((int64_t)(r->w_set - r->t0));
    ws->end_us = sto_us((int64_t)(now - r->t0));
    wait_end(r);
    dl_expire(r, now);
}

/* A wait follows the step: its latch first, just before the step's own work. */
SEQ_COLD static void pump_prelatch(seq_run_t *r, const seq_pstep_t *st, uint64_t start)
{
    const seq_pstep_t *w = &r->steps[r->next + 1u];
    while (now_ext(r) + ns_ticks(SEQ_WAIT_LATCH_LEAD_NS) < start) { }
    if ((st->xf & SEQ_XF_LATCH) || (r->h.hard_edge && r->h.hard_edge(r->h.ctx, (uint8_t)(SEQ_EDGE_FINE | (w->pin - 1) | (w->wedge << 4))) == 0))
        r->w_pre = now_ext(r);
}

/* A wait's step at its time: set the latch (the step before may have), then the pump polls it. */
SEQ_COLD static void pump_wait_step(seq_run_t *r, const seq_pstep_t *st, uint64_t due)
{
    while (now_ext(r) < due) { }
    if (st->wedge >= SEQ_EDGE_UART) { uart_begin(r, st); return; }
    if (r->h.wait_pin && r->h.wait_pin(r->h.ctx, (unsigned)st->pin) == 1) {   /* a step before it made the pin an output */
        r->res[r->next].ran = 2; faultm(r, r->next, SEQ_FM_WAIT_DRIVES); r->next++;
    } else if (wait_begin(r, st->pin, st->wedge, st->dur_us, r->w_pre != 0, r->w_pre) == 0) r->wst = 2;
    else { r->res[r->next].ran = 2; faultm(r, r->next, SEQ_FM_WAIT_LATCH); r->next++; }
    r->w_pre = 0;
}

/* An earlier capture is read back before this one is armed: false, it could not be (the step faulted). */
SEQ_COLD static bool pump_pre(seq_run_t *r, const seq_frame_t *f)
{
    async_poll(r, true);
    if (pre_pending(r, f)) posts(r);   /* only then: the other steps' posts (a write's) would eat its lead */
    if (r->h.split_pre && r->h.split_pre(r->h.ctx, f, false) == 0) return true;
    r->res[r->next].ran = 2;
    faultm(r, r->next, SEQ_FM_ENGINE);
    r->next++;
    return false;
}

/* return ends its section. */
SEQ_COLD static void pump_return(seq_run_t *r, const seq_pstep_t *st, uint64_t now)
{
    unsigned e = r->next;
    while (e < r->nsteps && r->steps[e].sec == st->sec) e++;
    jump_to(r, e);
    if (r->flow) shift_t0(r, (int64_t)(now - (r->t0 + r->end_t[r->phase])));
}

/* The pump sleeps until a step's start: the end of a soft UART's line, the hard anchor kept fresh, the posts. */
SEQ_COLD static void pump_rest(seq_run_t *r, uint64_t now, uint64_t start, bool hard_run)
{
    if (r->uend && start - now > ns_ticks(SEQ_UART_END_GAP_NS)) uart_end_now(r);
    if (r->phase == 1u) hard_refresh(r, hard_run ? start - now : UINT64_MAX);   /* a long sleep: the anchor kept fresh */
    posts(r);
}


/* ---- timeline mode (seq_tl.h): the ring in the body ---- */

bool seq_tl_put(seq_tl_t *tl, seq_tlr_t *h, const char *text)
{
    const size_t tn = text ? strlen(text) + 1u : 0u;
    const size_t len = (sizeof(*h) + tn + 7u) & ~(size_t)7u;
    size_t at = tl->ob_wr;
    if (at >= tl->ob_rd) {   /* [rd, wr) used: after wr, else from 0 up to rd (never onto it: rd == wr is empty) */
        if (at + len > tl->ob_cap) {
            if (len >= tl->ob_rd) { tl->lost++; return false; }
            if (at < tl->ob_cap) { const uint16_t k = (uint16_t)(tl->ob_cap - at); memcpy(tl->ob + at, &k, 2); tl->ob[at + 2u] = SEQ_TLR_SKIP; }
            at = 0;
        }
    } else if (at + len >= tl->ob_rd) { tl->lost++; return false; }
    h->len = (uint16_t)len;
    h->o = ++tl->o_next;
    memcpy(tl->ob + at, h, sizeof(*h));
    if (tn) memcpy(tl->ob + at + sizeof(*h), text, tn);
    tl->ob_wr = (uint16_t)(at + len);
    return true;
}

/* The item that ran (the slot at tail): its posts, its outcome into the outbox (one record; seq_tl.c writes it
   out), its slot free. A failure the timeline does not stop on is the item's own (the run goes on). */
SEQ_COLD static void tl_retire(seq_run_t *r, seq_tl_t *tl)
{
    const unsigned k = tl->tail & (tl->depth - 1u), i = tl->base + k;
    const seq_pstep_t *st = &r->steps[i];
    const seq_sres_t *rs = &r->res[i];
    async_poll(r, true);
    posts(r);
    tl->busy = 0;
    tl->tail++;
    tl->prd = tl->pend[k];
    tl->done_n = tl->n[k];
    const bool ok = rs->ran == 1, mine = r->failed && r->fault_step == i;
    const bool miss = ok && (rs->hard & SEQ_HR_MISS) && !(tl->late_slots & (UINT64_C(1) << k));   /* step_done's; a late arrival's is sent */
    tl->late_slots &= ~(UINT64_C(1) << k);
    seq_tlr_t h;
    memset(&h, 0, sizeof(h));
    h.kind = SEQ_TLR_ITEM;
    h.n = tl->n[k];
    h.cat = st->level;
    h.late = rs->late_ns;
    h.issued_ns = (int64_t)(r->t0 + st->t) * 4 + rs->late_ns;   /* 4 ns a tick */
    h.flags = (uint8_t)((ok ? SEQ_TLF_OK : 0u) | ((rs->hard & SEQ_HR_BROKEN) ? SEQ_TLF_BROKEN : 0u) | (!ok || miss ? SEQ_TLF_FAULT : 0u) |
                        (!ok || st->ret != SEQ_RET_NONE || tl->report_all ? SEQ_TLF_OUT : 0u));
    memcpy(h.code, rs->code[0] || !mine ? rs->code : r->fault_code, sizeof(h.code) - 1u);
    char *txt = NULL, *d = NULL, c = 0;
    size_t n = 0;
    if (!ok) {
        h.fm = mine ? r->fault_id : SEQ_FM_REFUSED;
        if (mine && !r->fault_id && r->fault_msg[0]) { h.flags |= SEQ_TLF_MSG; txt = r->fault_msg; }
    } else if (st->ret != SEQ_RET_NONE) {
        if (st->level != SEQ_LV_BEST_EFFORT) { h.flags |= SEQ_TLF_VALUE; h.value = rs->value; h.bi = st->bi; }
        else if ((n = data_obj(r->reply, (const char **)&d)) != 0 && n < SEQ_TL_OUTBOX / 2u) {
            h.flags |= SEQ_TLF_DATA;
            c = d[n];   /* the data object's text: the reply goes on after it */
            d[n] = 0;
            txt = d;
        }
    }
    if (h.flags & (SEQ_TLF_FAULT | SEQ_TLF_OUT)) (void)seq_tl_put(tl, &h, txt);
    if (d) d[n] = c;
    /* stop_on: the item's category stops the timeline; else its failure is not the run's */
    if ((h.flags & SEQ_TLF_FAULT) && (tl->stop & (1u << (ok ? SEQ_TLC_TIMING : SEQ_TLC_STEP_ERROR)))) {
        if (!tl->stop_cat) tl->stop_cat = (uint8_t)((ok ? SEQ_TLC_TIMING : SEQ_TLC_STEP_ERROR) + 1u);
        if (!r->failed) { fault_as(r, i, h.code, NULL, SEQ_FM_NONE); if (ok) r->fcat = SEQ_FC_TIMING; }
    } else if (mine) r->failed = false;
}

/* The body of a timeline, where the program's would end: 1 an item to run (r->next on its slot) or a command was
   answered (look again), 2 nothing queued (the caller returns pending), 3 nothing queued and a guard's monitors or
   tasks run (the body holds to end_t, then looks again), 0 the body ends (closing and nothing queued, or stopping:
   the queue is dropped). */
SEQ_COLD static bool tl_held(const seq_run_t *r) { return r->phase == SEQ_PH_BODY && !r->ci && r->tl->state == SEQ_TL_OPEN; }
SEQ_COLD static int tl_body(seq_run_t *r)
{
    if (r->phase != SEQ_PH_BODY || !((r->next >= r->pend && !r->ci) || r->failed || r->aborted || r->trip)) return 0;
    seq_tl_t *tl = r->tl;
    if (tl->busy) {
        if (r->res[tl->base + (tl->tail & (tl->depth - 1u))].ran) tl_retire(r, tl);
        else tl->busy = 0;   /* taken, not run (a trip while a task had the executor): dropped below */
    }
    if (r->failed || r->aborted || r->trip) {
        tl->skipped += tl->head - tl->tail;
        tl->tail = tl->head;
        return 0;
    }
    if (tl->tail == tl->head) {
        if (tl->state != SEQ_TL_OPEN) return 0;
        posts(r);
        if (!r->mon_on && !r->tk) return 2;
        r->end_t[SEQ_PH_BODY] = now_ext(r) + ns_ticks(SEQ_TL_IDLE_NS) - r->t0;
        return 3;
    }
    const unsigned i = tl->base + (tl->tail & (tl->depth - 1u));
    seq_pstep_t *st = &r->steps[i];
    const uint64_t at = st->t;   /* queued: ticks from the epoch (the clock's zero) */
    size_t head = SIZE_MAX;
    if (r->h.serve) {   /* a queued command (the next push) where it fits before the item, else at the next gap */
        const uint64_t now = now_ext(r), m = ns_ticks(SEQ_TL_SERVE_NS);
        const uint32_t y = r->y_served;
        /* or, with few commands left, where it does not fit: without the next push they would all arrive late (bench
           #357: once behind, no gap fit, the pushes waited for the 20 ms yield and the host never caught up) */
        /* low still waits for a gap the answer fits (without the margin): a push answered 0.2 ms before an item made
           it up to 0.6 ms late (bench round 6, items 2 ms apart: 2 late, max 516 us) */
        head = serve_head(r);
        /* Before the first measured serve, a full batch can cost most of
           a millisecond. A poll sample says nothing about a push. */
        uint32_t est = serve_est(head);
        if (head && head != SIZE_MAX && !est)
            est = (uint32_t)ns_ticks(head <= SEQ_SERVE_SHORT ? 400000u : head <= 700u ? 850000u : 950000u);
        const uint64_t need = est > m ? est : m;
        const bool fits = at > now + need + ns_ticks(SEQ_TL_SERVE_NS / 2u);
        const bool low = tl->head - tl->tail <= SEQ_TL_LOW && at > now + need;
        if ((fits || low) && at < now + SEQ_SPIN_TICKS + ns_ticks(SEQ_ASYNC_LOOP_NS)) {
            serve_timed(r);
            if (r->y_served != y) return 1;
        }
    }
    /* nothing to answer: the other tasks run until shortly before the item, the network among them, which brings the
       next push. Spinning the whole gap kept it out (bench #357, items 2 ms apart: no push answered between items, the
       pushes waited for the 20 ms yield and the host fell behind). The last stretch is spun, as before a step.
       Only where the executor would hold the worker anyway: an item further off goes back to the worker's loop (as
       pre_item does), which answers what serve cannot (the cloud's commands: bench round 5, pushes 200 ms slower). */
    if (r->h.sleep_until && r->async < 0 && !r->mon_on && !r->tk) {
        const uint64_t now = now_ext(r), w = ns_ticks(SEQ_WAKE_STEP_NS);
        if (at > now + w + ns_ticks(SEQ_WAKE_MIN_NS) && at < now + SEQ_SPIN_TICKS + (r->bg ? ns_ticks(SEQ_ASYNC_LOOP_NS) : 0u)) {
            if (next_window(r, now) > POST_GAP_TICKS) posts(r);
            seq_sleep_kick = 1;   /* a command queued meanwhile wakes it: answered where it fits, not after the item */
            /* A push arriving after the empty peek but before enabling kicks
               could otherwise wait through this entire gap. */
            if (head || !serve_head(r)) r->h.sleep_until(r->h.ctx, (uint32_t)(at - w));
            clock_sync(r);
            seq_sleep_kick = 0;
            r->pump_in = 0;
            r->cold = true;
            return 1;   /* again: what came in meanwhile is answered first */
        }
        /* Once the last admission check is over, let USB and the network
           finish their handoff. No new work can be admitted by this wait.
           Keep the final 160 us for wakeup, cache warmup and the step. */
        const uint64_t final = ns_ticks(160000u) +
            (st->level == SEQ_LV_BOUNDED ? ns_ticks(st->comp_ns) + GUARD_TICKS : 0u);
        if (st->level != SEQ_LV_HARD && at <= now + w + ns_ticks(SEQ_WAKE_MIN_NS) &&
            at > now + final + ns_ticks(SEQ_WAKE_MIN_NS)) {
            r->h.sleep_until(r->h.ctx, (uint32_t)(at - final));
            clock_sync(r);
            r->pump_in = 0;
            r->cold = true;
        }
    }
    st->t = at > r->t0 ? at - r->t0 : 0u;   /* from the body's t0, as the executor has them */
    tl->busy = 1;
    r->next = r->post_next = (uint16_t)i;
    r->pend = (uint16_t)(i + 1u);
    return 1;
}

SEQ_PATH_TEXT SEQ_HOT int seq_pump(seq_run_t *r)
{
    r->cold = true;   /* the worker's loop (async) or a tick (sync) ran other code since the last pump */
    if (r->phase == 0 && r->next == 0 && r->started_ticks == 0) { pump_init(r); clock_sync(r); }   /* the clock's baseline */
    r->pump_in = 0;   /* set at the first step check: no extra clock read */
    for (;;) {
        if (r->phase >= SEQ_PH_DONE) return SEQ_PUMP_DONE;
        if (!r->aborted && r->h.aborted && r->h.aborted(r->h.ctx)) pump_trip(r, true);
        if (r->phase == 1u && r->timeout_ticks && !r->failed && (int64_t)(now_ext(r) - r->tb) > (int64_t)r->timeout_ticks) pump_trip(r, false);
        if (r->h.link) link_check(r, now_ext(r));
        async_poll(r, false);
        /* a timeline: its next item, or idle (the body's cursor; any cursor when the run stops: the queue is dropped) */
        if (r->tl) {   /* out of line: seq_pump is the hard steps' path, kept as main has it (bench 7c) */
            const int tb = tl_body(r);
            if (tb == 2) return SEQ_PUMP_PENDING;
            if (tb == 1) continue;
        }
        const bool stop = (r->failed || r->aborted) && r->phase < 2u;
        if (r->phase == SEQ_PH_BODY && !stop && (r->mon_on || r->md_min != UINT64_MAX)) {   /* the monitors' samples and the timers, between the steps */
            const uint64_t tn = now_ext(r);
            /* a capture's latch poll due within SEQ_CAP_POLL_ROOM_NS of a timed step: pre_item moves it past the step
               (checked here first, it ran the poll anyway, whenever its time came at the top of a pass) */
            if (r->md_min <= tn && !(r->cap.sphase == SEQ_CSP_POLL && r->cap.due <= tn && next_window(r, tn) < ns_ticks(SEQ_CAP_POLL_ROOM_NS))) {
                md_expire(r, tn);
                continue;
            }
            if (r->mon_on && !r->wst) {
                const int k = mon_pick(r, tn, next_window(r, tn));
                if (k >= 0) { mon_sample(r, (unsigned)k); continue; }
            }
        }
        if (r->phase >= SEQ_PH_FINALLY && r->md_min != UINT64_MAX && r->md_min <= now_ext(r) && md_late(r)) continue;   /* max_duration after the body too */
        const bool at_end = r->next >= r->pend;
        if (at_end && ((r->flow && r->phase >= 1u) || r->phase == SEQ_PH_BODY || r->phase == SEQ_PH_SAFE) && !stop) {   /* hold the section to its end */
            const uint64_t e = r->t0 + r->end_t[r->phase];
            const uint64_t tn = now_ext(r);
            if (r->c_min <= e && cur_yield(r, e)) continue;
            if (tn < e) {
                const int pi = r->phase == SEQ_PH_BODY ? pre_item(r, tn, e, false) : e > tn + SEQ_SPIN_TICKS;
                if (pi == 1) { posts(r); return SEQ_PUMP_PENDING; }
                if (pi == 2) continue;
                while (now_ext(r) < e) { }
            }
        }
        if (at_end && !stop && r->tl && tl_held(r)) continue;   /* held: look again */
        if (at_end || stop) {
            const int rc = sec_end(r);
            if (rc >= 0) return rc;
            continue;
        }
        uint64_t now = now_ext(r);
        /* a dense stretch (a loop, a polled wait, monitors): after 20 ms one tick for the network and the watchdog,
           where no timed step's window is close and no transfer or edge wait runs */
        if (!r->pump_in) { r->pump_in = now; if (r->y_force) pump_forced(r, now); }
        else if (now - r->pump_in > ns_ticks(SEQ_YIELD_NS) && r->async < 0 && !r->wst &&
                 (next_window(r, now) > SEQ_SPIN_TICKS || now - r->pump_in > ns_ticks(SEQ_YIELD_HARD_NS))) {
            const int y = pump_yield(r, now);
            if (y == 1) return SEQ_PUMP_PENDING;
            if (y == 2) continue;
        }
        if (r->phase == 1u && (r->cap.state == SEQ_CAPS_ARMED || (!r->trig_done && r->trig_frame != SQ_NONE && r->trig_step < 0))) {   /* capture, trigger_out */
            const int ps = pump_start(r, now);
            if (ps == 1) return SEQ_PUMP_PENDING;
            if (ps == 2) continue;
        }
        if (r->wst == 2u && r->dmask && now >= r->dl_min) { pump_wait_dl(r, now); continue; }   /* a deadline around a wait */
        if (r->wst) {   /* a wait: poll its latch (tasks: another cursor's item comes first) */
            const int wp = wait_poll(r);
            if (r->wst && r->c_min != UINT64_MAX && cur_yield(r, 0)) continue;
            if (!wp) return SEQ_PUMP_PENDING;
            continue;
        }
        const seq_pstep_t *st = &r->steps[r->next];
        if (st->kind >= SQ_K_TASK && st->kind <= SQ_K_MON_END) { mon_step(r, st); r->next++; continue; }   /* a monitor's scope, a task's start */
        /* a branch decides itself (a loop's condition met by a read before the deadline); a block that came to its end
           is done */
        if (r->dmask && now >= r->dl_min && st->kind != SQ_K_BRANCH && st->kind != SQ_K_DEADLINE_END) { dl_expire(r, now); continue; }
        if (r->flow && r->ent != r->next + 1u) { occ_enter(r, r->next); r->ent = (uint16_t)(r->next + 1u); }
        if (SQ_K_FLOW(st->kind) || st->kind == SQ_K_SET) { flow_step(r, st); continue; }
        if (st->kind == SQ_K_PRINT) { print_now(r, now); continue; }
        if ((st->kind == SQ_K_SLEEP || st->kind == SQ_K_AT) && r->next + 1u < r->pend) {
            /* no work: the steps after it have their own times (waiting for an at()'s time made a hard step after it
               late); a last at() of its section still holds the run until its time */
            r->res[r->next].ran = 1;
            r->next++;
            continue;
        }
        const bool safe = r->phase == SEQ_PH_SAFE;
        if (safe && r->t0 + st->t < now) r->t0 = now - st->t;   /* as soon as possible: each step when the one before is done */
        const uint64_t due = r->phase == 0u ? 0 : r->t0 + st->t;
        const bool hard = r->phase == 1u && st->level == SEQ_LV_HARD && st->frame != SQ_NONE && r->h.split_exec;
        const bool hard_run = hard && r->hard_ok;   /* else bounded: the sync failed */
        const bool bounded = (r->phase == 1u || safe) && (st->level == SEQ_LV_BOUNDED || hard) && st->frame != SQ_NONE && r->h.split_exec;
        const uint64_t fire = hard_run ? hard_fire_at(r, st) : 0;
        if (hard_run) {   /* the preparation since the previous hard step's status (its checks and this tick) */
            const uint32_t p = (uint32_t)(now_ext(r) - now) + r->h_post;
            r->h_post = 0;
            if (p > r->h_prep_max) r->h_prep_max = p;
        }
        const uint64_t target = hard_run ? fire : safe ? due : bounded ? due - ns_ticks(hard ? st->bcomp_ns : st->comp_ns) : due;
        const uint64_t start = hard_run ? fire - ns_ticks(st->win_ns) : bounded && !safe ? target - GUARD_TICKS : due;
        if (r->c_min <= start && cur_yield(r, start)) continue;   /* tasks: another cursor's item first */
        /* no sample or timer to place and the step close: as pre_item would (the hard steps' path, kept short) */
        const bool near = start <= now + SEQ_SPIN_TICKS;
        const int pi = r->phase != SEQ_PH_BODY ? !near : near && !r->mon_on && (r->md_min & r->c_min) == UINT64_MAX ? 0 : pre_item(r, now, start, true);
        if (pi == 1) {
            if (r->async >= 0) continue;   /* never sleep (or let the worker's other jobs at I2C1) while a transfer runs */
            pump_rest(r, now, start, hard_run);
            return SEQ_PUMP_PENDING;
        }
        if (pi == 2) continue;
        const uint64_t hold_at = now_ext(r);   /* from here the executor is the step's: no sample before it */
        const bool warm = hard_run && r->cold && r->h.warm;   /* bench 7c: an async run's hard step after the worker's loop missed */
        if (hard_run) r->cold = false;
        if ((st->xf & (SEQ_XF_LATCH | SEQ_XF_PRELATCH)) && !r->w_pre && r->phase == 1u) pump_prelatch(r, st, start);   /* a wait follows */
        /* the post operations (several us each) never run into a masked window: a best-effort call needs
           them first (its handler reads the table, it may use the bus a transfer is still on), anything else
           defers them while a window is close */
        /* a check reads the values the post operations give (a bounded adc_read) */
        const bool needs = !bounded && (st->kind == SQ_K_CALL || st->kind == SQ_K_CHECK || st->kind == SQ_K_FSW);
        if (needs) { async_poll(r, true); uart_end_now(r); }
        if (needs || next_window(r, now) > POST_GAP_TICKS) posts(r);
        if (st->xf & SEQ_XF_WAIT) { pump_wait_step(r, st, due); continue; }   /* a wait's step */
        if (bounded) {
            const seq_frame_t *f = frame_at(r, st->frame);
            if (f->flags & SEQ_FF_ASYNC) async_poll(r, true);   /* allow_overlap: the bus must be free */
            if ((f->flags & SEQ_FF_PRE) && !pump_pre(r, f)) continue;   /* an earlier capture read back first */
            int rc;
            if (hard_run) {
                {   /* the lead it has: reaching the step to its edge (bench loop7c: is the step after a sleep reached late?) */
                    const uint64_t n0 = now_ext(r);
                    const uint32_t ld = fire > n0 ? (uint32_t)(fire - n0 > UINT32_MAX ? UINT32_MAX : fire - n0) : 0u;
                    if (ld < r->h_lead_min) { r->h_lead_min = ld; r->h_lead_step = (uint16_t)r->next; }
                }
                /* the hard path back into the cache right before the step, after the posts and the spin (an async
                   run resumes up to SEQ_ASYNC_LOOP_NS ahead: a warm there was gone again by the step, bench 7c) */
                if (warm && start > now_ext(r) + ns_ticks(SEQ_WARM_NS)) {
                    while (now_ext(r) + ns_ticks(SEQ_WARM_NS) < start) { }
                    r->h.warm(r->h.ctx);
                    r->warms++;
                }
                while (now_ext(r) < start) { }
                rc = run_hard(r, r->next, fire);   /* the tick computed before the window: no float math inside it */
            } else {
                rc = run_split(r, st->frame, target, &r->res[r->next]);
                if (hard) r->res[r->next].hard = SEQ_HR_BROKEN | SEQ_HR_FALLBACK;
            }
            if (rc != 0 && (f->flags & SEQ_FF_PRE)) r->h.split_pre(r->h.ctx, f, true);
            if ((f->flags & SEQ_FF_ASYNC) && rc != -2) { r->async = (int16_t)r->next; r->async_dl = now_ext(r) + ns_ticks(SEQ_ASYNC_MAX_NS); }
            if (rc != 0) faultm(r, r->next, rc != -2 ? SEQ_FM_FPGA : f->kind == SEQ_FK_CAN ? SEQ_FM_CAN : SEQ_FM_I2C_BUSY);
            if (r->trig_step == (int16_t)r->next) r->trig_done = true;
            step_done(r, st, r->next, hard_run ? fire + ns_ticks(st->comp_ns) : target + ns_ticks(st->comp_ns), start);
            r->hold += (uint32_t)(now_ext(r) - hold_at);
            r->next++;
            continue;
        }
        while (now < due) now = now_ext(r);
        const int64_t late = (int64_t)(now - (r->phase == 0u ? now : due));
        mark_now(r, r->next);
        r->in_step = true;
        run_step(r, r->next, sto_us(late), now);
        r->in_step = false;
        if (r->phase >= SEQ_PH_BODY) step_done(r, st, r->next, now_ext(r), start);
        r->hold += (uint32_t)(now_ext(r) - hold_at);
        r->next++;
        if (st->kind == SQ_K_RETURN && r->phase >= 1u) pump_return(r, st, now);   /* return ends its section */
    }
}

void seq_run_sync(seq_run_t *r)
{
    while (seq_pump(r) != SEQ_PUMP_DONE) {
        if (r->h.serve) serve_timed(r);   /* pings from other connections, during the run */
        r->h.idle(r->h.ctx);
        clock_sync(r);
    }
}

const char *seq_run_status(const seq_run_t *r) { return r->aborted ? "aborted" : r->failed || r->mon_fault ? "failed" : "done"; }

/* ---- the result ---- */
