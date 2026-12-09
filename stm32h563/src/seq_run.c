/* ============================================================================
 * seq_run.c — the executor and result of timed sequences (seq_run.h). Resident code: the compiler and prepare are in
 * the xip_seq image, this is the small part that has to run while commands are running.
 * ========================================================================== */
#include "seq_run.h"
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

static const char *str_at(const seq_run_t *r, uint16_t off) { return off == SQ_NONE ? "" : (const char *)r->prog + off + 4; }

void seq_run_free(seq_run_t *r)
{
    if (!r->h.release) return;
    r->h.release(r->prog); r->h.release(r->pool); r->h.release(r->steps); r->h.release(r->res); r->h.release(r->reply); r->h.release(r->result);
    r->reply = NULL; r->prog = NULL; r->pool = NULL; r->steps = NULL; r->res = NULL; r->result = NULL;
}

/* ---- executor ---- */

/* Not on the timed path: small before fast. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif
static uint64_t now_ext(seq_run_t *r)
{
    const uint32_t t = r->h.ticks(r->h.ctx);
    if (t < r->last_ticks) r->hi += 1ull << 32;
    r->last_ticks = t;
    return r->hi | t;
}

static int res_cb(void *ctx, unsigned step, double *out)
{
    const seq_run_t *r = ctx;
    if (step >= r->nsteps || r->res[step].ran != 1) return -1;
    *out = r->res[step].value;
    return 0;
}

static void fault(seq_run_t *r, unsigned step, const char *code, const char *msg)
{
    if (r->failed) return;
    r->failed = true;
    r->fault_step = (uint16_t)step;
    snprintf(r->fault_code, sizeof(r->fault_code), "%s", code ? code : "");
    snprintf(r->fault_msg, sizeof(r->fault_msg), "%s", msg ? msg : "");
}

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

static int deval(const seq_run_t *r, uint16_t expr, unsigned depth, double *out)
{
    const uint8_t *rec = r->prog + expr;
    const uint8_t *ip = rec + 4, *end = rec + sq_u16(rec);
    double st[16];
    unsigned sp = 0;
    if (depth > 8u || rec[2] != SQ_REC_EXPR) return SEQ_EV_ERR;
    while (ip < end && *ip != SQ_OP_END) {
        const unsigned op = *ip++;
        if (op == SQ_OP_K || op == SQ_OP_P || op == SQ_OP_L || op == SQ_OP_RES) {
            if (sp >= 16u) return SEQ_EV_ERR;
            double *v = &st[sp++];
            if (op == SQ_OP_K) {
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
                if (deval(r, r->locals[i], depth + 1u, v) != SEQ_EV_OK) return SEQ_EV_ERR;
            } else {
                const unsigned step = sq_u16(ip); ip += 2;
                if (res_cb((void *)r, step, v) != 0) return SEQ_EV_ERR;
            }
            continue;
        }
        if (op == SQ_OP_NEG || op == SQ_OP_NOT || op == SQ_OP_ABS || (op == SQ_OP_ROUND && ip[0] == 1u)) {
            if (op == SQ_OP_ROUND) ip++;
            if (sp < 1u) return SEQ_EV_ERR;
            double *a = &st[sp - 1u];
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
SEQ_HOT static void run_step(seq_run_t *r, unsigned i, int32_t late_us, uint64_t issued)
{
    const seq_pstep_t *st = &r->steps[i];
    seq_sres_t *rs = &r->res[i];
    rs->late_us = late_us;
    rs->issued_us = to_us(issued - r->t0);
    rs->ran = 1;
    if (st->kind == SQ_K_CALL) {
        char *reply = r->reply;
        reply[0] = '\0';
        r->h.exec(r->h.ctx, r->pool + st->req_off, reply, SEQ_REPLY_MAX);
        rs->end_us = to_us(now_ext(r) - r->t0);
        if (!strstr(reply, "\"status\":\"ok\"")) {
            char code[8], msg[96];
            parse_error(reply, code, sizeof(code), msg, sizeof(msg));
            rs->ran = 2;
            snprintf(rs->code, sizeof(rs->code), "%s", code);
            fault(r, i, code, msg[0] ? msg : "the command was refused");
            return;
        }
        if (st->ret == SEQ_RET_VALUE) {
            double d;
            const char *key = r->pool + st->key_off;
            if (reply_number(reply, key, &d)) {
                if (st->vbit) d = (double)((((unsigned long)d) >> (st->pin >= 0 ? st->pin : 0)) & 1ul);
                rs->value = d * strtod(key + strlen(key) + 1u, NULL);
            } else {
                rs->ran = 2;
                fault(r, i, "", "the reply has no value");
            }
        } else if (st->ret == SEQ_RET_REPLY) rs->value = 1.0;
    } else if (st->kind == SQ_K_CHECK) {
        double v = 0;
        int er;
        if (st->flags & SEQ_PF_CK_KNOWN) { er = (st->flags & SEQ_PF_CK_ERR) ? SEQ_EV_ERR : SEQ_EV_OK; v = (st->flags & SEQ_PF_CK_TRUE) ? 1.0 : 0.0; }
        else er = deval(r, st->expr, 0, &v);
        if (er != SEQ_EV_OK) { rs->ran = 2; fault(r, i, "", "a check could not be evaluated"); }
        else if (v == 0.0) {
            rs->ran = 2;
            char m[96];
            snprintf(m, sizeof(m), "check failed: %s", str_at(r, st->id));
            fault(r, i, "", m);
        }
    } else if (st->kind == SQ_K_FAIL) {
        rs->ran = 2;
        fault(r, i, "", str_at(r, st->id));
    }
}

static void finish(seq_run_t *r)
{
    r->phase = 3;
    r->total_ticks = now_ext(r) - r->started_ticks;
    r->res_fn = res_cb;
    if (r->h.alloc && !r->result) {
        r->result = r->h.alloc(SEQ_RESULT_MAX);
        if (r->result && r->h.result) r->result_len = (uint32_t)r->h.result(r->h.ctx, r, r->result, SEQ_RESULT_MAX);
        if (r->result && r->result_len == 0) {   /* the xip_seq image could not run: a result without the steps */
            bp_emit_t e;
            bp_emit_init(&e, r->result, SEQ_RESULT_MAX);
            bp_emit(&e, "{\"ok\":%s,\"run_id\":%lu,\"status\":\"%s\",\"steps\":[],\"steps_unavailable\":true}", r->failed ? "false" : "true",
                    (unsigned long)r->run_id, seq_run_status(r));
            r->result_len = (uint32_t)bp_emit_len(&e);
        }
    }
}

SEQ_HOT int seq_pump(seq_run_t *r)
{
    if (r->phase == 0 && r->next == 0 && r->started_ticks == 0) {
        r->started_ticks = now_ext(r);
        r->t0 = r->started_ticks;
    }
    for (;;) {
        if (r->phase >= 3) return SEQ_PUMP_DONE;
        if (!r->aborted && r->h.aborted && r->h.aborted(r->h.ctx)) {
            r->aborted = true;
            if (!r->failed) fault(r, r->next < r->nsteps ? r->next : 0, "", "aborted");
        }
        if (r->phase == 1u && r->timeout_ticks && !r->failed && now_ext(r) - r->t0 > r->timeout_ticks) {
            r->timed_out = true;
            fault(r, r->next < r->nsteps ? r->next : 0, "", "the run exceeded its timeout");
        }
        while (r->next < r->nsteps && r->steps[r->next].sec < r->phase) r->next++;
        const bool at_end = r->next >= r->nsteps || r->steps[r->next].sec != r->phase;
        if (at_end || ((r->failed || r->aborted) && r->phase < 2u)) {
            /* a failed or aborted setup skips the body; finally still runs (setup may have changed state) */
            if (r->phase == 0u) {
                if (r->uses_la && r->h.before_body && !r->failed && !r->aborted) r->h.before_body(r->h.ctx);
                r->phase = 1;
                r->t0 = now_ext(r);
                continue;
            }
            if (r->phase == 1u) {
                r->phase = 2;
                while (r->next < r->nsteps && r->steps[r->next].sec < 2u) r->next++;
                r->t0 = now_ext(r);
                continue;
            }
            finish(r);
            return SEQ_PUMP_DONE;
        }
        const seq_pstep_t *st = &r->steps[r->next];
        const uint64_t due = r->phase == 0u ? 0 : r->t0 + st->t;
        uint64_t now = now_ext(r);
        if (due > now + SEQ_SPIN_TICKS) return SEQ_PUMP_PENDING;
        while (now < due) now = now_ext(r);
        const int64_t late = (int64_t)(now - (r->phase == 0u ? now : due));
        run_step(r, r->next, (int32_t)(late * 1000000ll / (int64_t)SEQ_TICKS_PER_S), now);
        r->next++;
    }
}

void seq_run_sync(seq_run_t *r)
{
    while (seq_pump(r) != SEQ_PUMP_DONE) r->h.idle(r->h.ctx);
}

const char *seq_run_status(const seq_run_t *r) { return r->aborted ? "aborted" : r->failed ? "failed" : "done"; }

/* ---- the result ---- */
