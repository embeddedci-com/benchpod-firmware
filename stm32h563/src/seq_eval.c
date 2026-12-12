/* ============================================================================
 * seq_eval.c — the expression evaluator of timed sequences (seq_prog.h). Pure C11: no heap, no
 * globals. Doubles only, with the sensor engine's deterministic pow; the build uses
 * -ffp-contract=off so the pod and the WASM agree to the last bit.
 *
 * Used by prepare (internal flash) and by the compiler (constant folding of defaults and list
 * literals), so the two always read an expression the same way.
 * ========================================================================== */
#include "seq_prog.h"
#include "sensor_def_int.h"   /* sd_pow */

#include <string.h>
#include <math.h>

#define EV_STACK 16u
#define EV_DEPTH SQ_CHAIN_MAX   /* the compiler refuses a longer chain of locals (new_local) */

static void seterr(char *err, size_t cap, const char *msg)
{
    if (err && cap) { size_t n = strlen(msg); if (n >= cap) n = cap - 1u; memcpy(err, msg, n); err[n] = '\0'; }
}

static double dfloor(double x)
{
    if (x >= 9.0e15 || x <= -9.0e15) return x;
    double f = (double)(int64_t)x;
    return f > x ? f - 1.0 : f;
}

static double dround_even(double x)
{
    if (x >= 9.0e15 || x <= -9.0e15) return x;
    double r = dfloor(x + 0.5);
    if (r - x == 0.5 && (((int64_t)r) & 1)) r -= 1.0;   /* a tie goes to the even number */
    return r;
}

void seq_const_val(const uint8_t *prog, uint16_t off, seq_val_t *out)
{
    const uint8_t *r = prog + off;
    memset(out, 0, sizeof(*out));
    out->t = SQ_TY_NONE;
    switch (r[2]) {
    case SQ_REC_NUM:   out->t = SQ_TY_NUM; memcpy(&out->num, r + 4, 8); break;
    case SQ_REC_STR:   out->t = SQ_TY_STR; out->p = r + 4; out->n = (uint16_t)strlen((const char *)out->p); break;
    case SQ_REC_BYTES: out->t = SQ_TY_BYTES; out->n = sq_u16(r + 4); out->p = r + 6; break;
    case SQ_REC_LIST:  out->t = SQ_TY_LIST; out->n = sq_u16(r + 4); out->p = r + 8; break;
    default: break;
    }
}

int seq_truthy(const seq_val_t *v)
{
    return v->t == SQ_TY_NUM ? v->num != 0.0 : v->t == SQ_TY_NONE ? 0 : v->n != 0u;
}

static int bad_type(char *err, size_t cap, const char *what)
{
    seterr(err, cap, what);
    return SEQ_EV_ERR;
}

static int eval_at(const seq_env_t *env, uint16_t expr, unsigned depth, seq_val_t *out, char *err, size_t cap)
{
    if (depth > EV_DEPTH) return bad_type(err, cap, "expression nests too deeply");
    const uint8_t *rec = env->prog + expr;
    if (rec[2] != SQ_REC_EXPR) return bad_type(err, cap, "internal error: not an expression");
    const uint8_t *ip = rec + 4;
    const uint8_t *end = rec + sq_u16(rec);
    seq_val_t st[EV_STACK];
    unsigned sp = 0;

    while (ip < end && *ip != SQ_OP_END) {
        const unsigned op = *ip++;
        if (op == SQ_OP_FA || op == SQ_OP_SD) return SEQ_EV_DEFER;   /* a fault set's or a stimulus's state: known only during the run */
        if (op == SQ_OP_K || op == SQ_OP_P || op == SQ_OP_L || op == SQ_OP_RES || op == SQ_OP_I || op == SQ_OP_V) {
            if (sp >= EV_STACK) return bad_type(err, cap, "expression is too complex");
            seq_val_t *v = &st[sp++];
            if (op == SQ_OP_V) {   /* a variable: known while the run goes */
                const unsigned slot = *ip++;
                if (!env->vars || slot >= SQ_VARS_MAX) return SEQ_EV_DEFER;
                if (!((env->vset >> slot) & 1u)) return bad_type(err, cap, "a name used before it was assigned on this path");
                memset(v, 0, sizeof(*v));
                v->t = SQ_TY_NUM; v->num = env->vars[slot];
            } else if (op == SQ_OP_I) {   /* a for loop's variable: known while the run goes */
                const unsigned slot = *ip++;
                if (!env->loop || slot >= SQ_NEST_MAX) return SEQ_EV_DEFER;
                memset(v, 0, sizeof(*v));
                v->t = SQ_TY_NUM; v->num = (double)env->loop[slot];
            } else if (op == SQ_OP_K) {
                seq_const_val(env->prog, sq_u16(ip), v); ip += 2;
            } else if (op == SQ_OP_P) {
                const unsigned i = *ip++;
                if (!env->params || i >= env->prog[12]) return bad_type(err, cap, "unknown parameter");
                *v = env->params[i];
            } else if (op == SQ_OP_L) {
                const unsigned i = *ip++;
                if (i >= env->nlocals || env->locals[i] == SQ_NONE) return bad_type(err, cap, "unknown local");
                int rc = eval_at(env, env->locals[i], depth + 1u, v, err, cap);
                if (rc != SEQ_EV_OK) return rc;
            } else {
                const unsigned step = sq_u16(ip); ip += 2;
                double d;
                if (!env->res) return SEQ_EV_DEFER;
                if (env->res(env->res_ctx, step, &d) != 0) return SEQ_EV_DEFER;
                memset(v, 0, sizeof(*v));
                v->t = SQ_TY_NUM; v->num = d;
            }
            continue;
        }
        if (op == SQ_OP_NEG || op == SQ_OP_NOT || op == SQ_OP_ABS || op == SQ_OP_BINV || (op == SQ_OP_ROUND && ip[0] == 1u)) {
            if (op == SQ_OP_ROUND) ip++;
            if (sp < 1u) return bad_type(err, cap, "internal error: stack underflow");
            seq_val_t *a = &st[sp - 1u];
            if (op == SQ_OP_NOT) { a->num = seq_truthy(a) ? 0.0 : 1.0; a->t = SQ_TY_NUM; continue; }
            if (a->t != SQ_TY_NUM) return bad_type(err, cap, "a number is needed here");
            if (op == SQ_OP_BINV) {
                if (sq_bitop(op, a->num, 0.0, &a->num) != 0) return bad_type(err, cap, "~ needs a whole number");
                continue;
            }
            a->num = op == SQ_OP_NEG ? -a->num : op == SQ_OP_ABS ? (a->num < 0 ? -a->num : a->num) : dround_even(a->num);
            continue;
        }
        if (op == SQ_OP_ROUND || op == SQ_OP_MIN || op == SQ_OP_MAX) {
            const unsigned n = *ip++;
            if (n == 0u || sp < n) return bad_type(err, cap, "internal error: stack underflow");
            seq_val_t *a = &st[sp - n];
            for (unsigned i = 0; i < n; i++) if (a[i].t != SQ_TY_NUM) return bad_type(err, cap, "a number is needed here");
            double r = a[0].num;
            if (op == SQ_OP_ROUND) {
                /* round(x, digits): digits is a small integer; scale by an exact power of ten */
                double digits = a[1].num, scale = 1.0;
                if (digits < -15.0 || digits > 15.0) return bad_type(err, cap, "round: digits must be -15..15");
                for (int d = (int)(digits < 0 ? -digits : digits); d > 0; d--) scale *= 10.0;
                r = digits >= 0 ? dround_even(a[0].num * scale) / scale : dround_even(a[0].num / scale) * scale;
                if (digits >= 0 && !(a[0].num * scale < 9.0e15 && a[0].num * scale > -9.0e15)) r = a[0].num;   /* no digits to drop (Python) */
            } else {
                for (unsigned i = 1; i < n; i++) if (op == SQ_OP_MIN ? a[i].num < r : a[i].num > r) r = a[i].num;
            }
            sp -= n - 1u;
            st[sp - 1u].t = SQ_TY_NUM; st[sp - 1u].num = r;
            continue;
        }
        /* binary */
        if (sp < 2u) return bad_type(err, cap, "internal error: stack underflow");
        seq_val_t *b = &st[--sp];
        seq_val_t *a = &st[sp - 1u];
        if (op == SQ_OP_AND || op == SQ_OP_OR) {
            const int x = seq_truthy(a), y = seq_truthy(b);
            a->t = SQ_TY_NUM; a->num = (op == SQ_OP_AND ? (x && y) : (x || y)) ? 1.0 : 0.0;
            continue;
        }
        if (op == SQ_OP_EQ || op == SQ_OP_NE) {
            int eq = 0;
            if (a->t == SQ_TY_NUM && b->t == SQ_TY_NUM) eq = a->num == b->num;
            else if (a->t == b->t && (a->t == SQ_TY_STR || a->t == SQ_TY_BYTES))
                eq = a->n == b->n && memcmp(a->p, b->p, a->n) == 0;
            a->t = SQ_TY_NUM; a->num = (op == SQ_OP_EQ ? eq : !eq) ? 1.0 : 0.0;
            continue;
        }
        if (a->t != SQ_TY_NUM || b->t != SQ_TY_NUM) return bad_type(err, cap, "a number is needed here");
        const double x = a->num, y = b->num;
        double r = 0;
        switch (op) {
        case SQ_OP_ADD: r = x + y; break;
        case SQ_OP_SUB: r = x - y; break;
        case SQ_OP_MUL: r = x * y; break;
        case SQ_OP_DIV:
            if (y == 0.0) return bad_type(err, cap, "division by zero");
            r = x / y; break;
        case SQ_OP_FDIV:
            if (y == 0.0) return bad_type(err, cap, "division by zero");
            r = dfloor(x / y); break;
        case SQ_OP_MOD:
            if (y == 0.0) return bad_type(err, cap, "modulo by zero");
            r = x - y * dfloor(x / y); break;
        case SQ_OP_POW:
            r = sd_pow(x, y);
            if (r != r) return bad_type(err, cap, "the power has no real value");
            break;
        case SQ_OP_LT: r = x < y; break;
        case SQ_OP_LE: r = x <= y; break;
        case SQ_OP_GT: r = x > y; break;
        case SQ_OP_GE: r = x >= y; break;
        case SQ_OP_BAND: case SQ_OP_BOR: case SQ_OP_BXOR: case SQ_OP_SHL: case SQ_OP_SHR:
            if (sq_bitop(op, x, y, &r) != 0) return bad_type(err, cap, "bit operators need whole numbers (shifts 0..63)");
            break;
        default: return bad_type(err, cap, "internal error: unknown operator");
        }
        if (r != r || r > 1.0e308 || r < -1.0e308) return bad_type(err, cap, "the result is not a finite number");
        a->t = SQ_TY_NUM; a->num = r;
    }
    if (sp != 1u) return bad_type(err, cap, "internal error: unbalanced expression");
    *out = st[0];
    return SEQ_EV_OK;
}

int seq_eval(const seq_env_t *env, uint16_t expr, seq_val_t *out, char *err, size_t err_cap)
{
    return eval_at(env, expr, 0, out, err, err_cap);
}

size_t seq_fmt_num(double v, char *out, size_t cap)
{
    if (!cap) return 0;
    const double a = v < 0 ? -v : v;
    size_t n;
    if (a == floor(a) && a < 1e15) {
        n = sd_fmt_num(v, 0, 0, 0, SDC_DEFAULT, out, cap - 1);
    } else {
        n = sd_fmt_num(v, SDF_PREC, 0, 12, SDC_F, out, cap - 1);
        if (n < cap) {
            while (n > 1 && out[n - 1] == '0') n--;
            if (n > 1 && out[n - 1] == '.') n--;
        }
    }
    if (n >= cap) n = cap - 1;
    out[n] = '\0';
    return n;
}

size_t seq_fmt_us(double us, char *out, size_t cap)
{
    const double a = us < 0 ? -us : us;
    const char *u = " us";
    double v = us;
    if (a >= 999999.5) { v = us / 1e6; u = " s"; }
    else if (a >= 999.5) { v = us / 1e3; u = " ms"; }
    size_t n = seq_fmt_num(round(v * 1000.0) / 1000.0, out, cap);
    for (; *u && n + 1 < cap; u++) out[n++] = *u;
    if (cap) out[n] = '\0';
    return n;
}
