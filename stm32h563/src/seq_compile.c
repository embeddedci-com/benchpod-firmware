/* ============================================================================
 * seq_compile.c — the compiler of timed sequences (seq_prog.h): Python subset in, "SQ" program
 * out. Pure C11 with no heap and no globals; the caller supplies the work memory. Runs from the
 * xip_seq image on the pod (xip_seq_mod.c) and as WASM in the SDK, from this same file.
 *
 * Single pass over the tokens, recursive descent, one record stream (seq_prog.h). Errors stop at the
 * first problem and carry the line and column in the user's file plus a fix text.
 * ========================================================================== */
#include "seq_prog.h"
#include "seq_lex.h"
#include "seq_builtins.h"

#include <string.h>

#define CC_SYMS   40u
#define CC_EX     384u
#define CC_TMP    512u
#define CC_ARGS   12u
#define CC_DEPTH  14u        /* operand stack depth the evaluator accepts is 16 */
#define CC_NEST   24u

/* is_param: 0 a local, 1 a parameter, 2 a for loop's variable (idx = its slot), 3 a variable (SET; idx = its slot). lvl: the block depth it was bound at;
   loops: the loops around it then; gone: bound in a block that has ended (its value after it depends on the path). */
typedef struct { char name[SQ_NAME_MAX]; uint8_t is_param, idx, ty, defer, lvl, loops, gone; } cc_sym_t;
/* A loop or deadline block being compiled: break/continue patch lists (JUMP record offsets). */
#define CC_FLOW   8u
#define CC_PATCH  12u
enum { CF_FOR = 1, CF_WHILE, CF_DEADLINE };
typedef struct { uint8_t kind, slot; uint16_t head; uint8_t nbrk, ncont; uint16_t brk[CC_PATCH], cont[CC_PATCH]; } cc_flow_t;
typedef struct { char name[24]; uint16_t expr; uint8_t ty, defer, edge; uint16_t line, col; } cc_arg_t;
typedef struct { uint8_t ty, defer; } ety_t;

typedef struct {
    seq_lex_t  lx;
    seq_tok_t  tok, nxt;
    uint8_t    have_nxt;
    int32_t    line_offset;
    seq_err_t *err;
    uint8_t   *out;
    uint32_t   cap, len;
    uint16_t   nsteps;
    uint8_t    nparams, nlocals;
    uint16_t   local_expr[SQ_LOCALS_MAX];
    cc_sym_t   syms[CC_SYMS];
    uint8_t    nsyms;
    char       pod[SQ_NAME_MAX];
    uint8_t    ex[CC_EX];
    uint16_t   exn;
    uint8_t    sp, nest;
    uint8_t    tmp[CC_TMP];
    cc_arg_t   args[CC_ARGS];
    uint8_t    nargs;
    uint8_t    sec;
    uint8_t    hoist;           /* a read (bp....) in this expression becomes a step before it (a statement's expression) */
    uint8_t    lvl;             /* block depth */
    uint8_t    loops, dls;      /* loops (for and while) and deadlines around the statement */
    uint8_t    flowed;          /* the section has control flow: at() is refused after it */
    uint8_t    last_bi;         /* the built-in of the last hoisted read (a polled wait's default interval) */
    uint16_t   last_rec;        /* the record offset of the last step */
    cc_flow_t  fl[CC_FLOW];
    uint8_t    nfl;
    uint8_t    nvars;           /* variables (SET slots) so far */
} cc_t;

_Static_assert(sizeof(cc_t) <= SEQ_CC_WORK, "SEQ_CC_WORK is too small for the compiler state");

#define TRY(x) do { if ((x) != 0) return -1; } while (0)

/* ---- errors ---- */

static void cat(char *dst, size_t cap, const char *a, const char *b, const char *c, const char *d)
{
    const char *p[4] = { a, b, c, d };
    size_t n = 0;
    for (int i = 0; i < 4; i++) {
        if (!p[i]) continue;
        size_t l = strlen(p[i]);
        if (n + l >= cap) l = cap - 1u - n;
        memcpy(dst + n, p[i], l);
        n += l;
    }
    dst[n] = '\0';
}

static int fail4(cc_t *cc, int code, uint16_t line, uint16_t col, const char *m1, const char *m2, const char *m3,
                 const char *fix)
{
    if (cc->err->code) return -1;     /* the first error wins */
    cc->err->code = code;
    cc->err->line = (uint16_t)((int32_t)line + cc->line_offset);
    cc->err->col = col;
    cc->err->step = -1;
    cc->err->bp[0] = '\0';
    cat(cc->err->msg, SEQ_MSG_MAX, m1, m2, m3, NULL);
    cat(cc->err->fix, SEQ_FIX_MAX, fix, NULL, NULL, NULL);
    return -1;
}

static int fail_tok(cc_t *cc, int code, const seq_tok_t *t, const char *m1, const char *m2, const char *m3, const char *fix)
{
    return fail4(cc, code, t->line, t->col, m1, m2, m3, fix);
}

static void tok_text(const cc_t *cc, const seq_tok_t *t, char *buf, size_t cap)
{
    size_t n = t->len;
    if (n >= cap) n = cap - 1u;
    memcpy(buf, cc->lx.src + t->pos, n);
    buf[n] = '\0';
}

static int is_kw(const cc_t *cc, const seq_tok_t *t, const char *kw)
{
    size_t n = strlen(kw);
    return t->k == TK_NAME && t->len == n && memcmp(cc->lx.src + t->pos, kw, n) == 0;
}

/* ---- tokens ---- */

static int lex_error(cc_t *cc, const seq_tok_t *t)
{
    return fail4(cc, SEQ_E_SYNTAX, cc->lx.err_line, cc->lx.err_col, cc->lx.err ? cc->lx.err : "syntax error", NULL, NULL,
                 "check the line for a typo");
    (void)t;
}

static int advance(cc_t *cc)
{
    if (cc->have_nxt) { cc->tok = cc->nxt; cc->have_nxt = 0; }
    else seq_lex_next(&cc->lx, &cc->tok);
    if (cc->tok.k == TK_ERR) return lex_error(cc, &cc->tok);
    return 0;
}

static int peek(cc_t *cc, seq_tok_t *out)
{
    if (!cc->have_nxt) {
        seq_lex_next(&cc->lx, &cc->nxt);
        cc->have_nxt = 1;
        if (cc->nxt.k == TK_ERR) return lex_error(cc, &cc->nxt);
    }
    *out = cc->nxt;
    return 0;
}

static int is_op(const cc_t *cc, int op) { return cc->tok.k == TK_OP && cc->tok.op == op; }

static int syntax(cc_t *cc, const char *what)
{
    char t[40];
    if (cc->tok.k == TK_NL) cat(t, sizeof(t), "the end of the line", NULL, NULL, NULL);
    else if (cc->tok.k == TK_EOF) cat(t, sizeof(t), "the end of the code", NULL, NULL, NULL);
    else if (cc->tok.k == TK_INDENT) cat(t, sizeof(t), "an unexpected indent", NULL, NULL, NULL);
    else if (cc->tok.k == TK_DEDENT) cat(t, sizeof(t), "the end of the block", NULL, NULL, NULL);
    else { char x[28]; tok_text(cc, &cc->tok, x, sizeof(x)); cat(t, sizeof(t), "`", x, "`", NULL); }
    return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "expected ", what, ", found ", t) , cc->err->fix[0] ? -1 : -1;
}

static int expect_op(cc_t *cc, int op, const char *what)
{
    if (!is_op(cc, op)) return syntax(cc, what);
    return advance(cc);
}

static int expect_nl(cc_t *cc)
{
    if (cc->tok.k == TK_NL) return advance(cc);
    if (cc->tok.k == TK_EOF || cc->tok.k == TK_DEDENT) return 0;
    return syntax(cc, "the end of the line");
}

/* ---- the program stream ---- */

static int too_big(cc_t *cc, const seq_tok_t *t)
{
    return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, t, "the sequence is too large: a program is at most 16 KB", NULL, NULL,
                    "split it into shorter sequences, or use fewer, simpler steps");
}

static uint8_t *rec_new(cc_t *cc, uint8_t tag, uint8_t info, uint32_t payload, uint16_t *off)
{
    uint32_t total = (4u + payload + 3u) & ~3u;
    if (cc->len + total > cc->cap || cc->len + total > SQ_PROG_MAX) { too_big(cc, &cc->tok); return NULL; }
    uint8_t *r = cc->out + cc->len;
    memset(r, 0, total);
    r[0] = (uint8_t)total; r[1] = (uint8_t)(total >> 8);
    r[2] = tag; r[3] = info;
    *off = (uint16_t)cc->len;
    cc->len += total;
    return r;
}

/* An existing constant record with the same tag and payload, or SQ_NONE. */
static uint16_t find_rec(const cc_t *cc, uint8_t tag, const uint8_t *payload, uint32_t n)
{
    uint32_t off = SQ_HDR_SIZE;
    while (off + 4u <= cc->len) {
        const uint8_t *r = cc->out + off;
        const uint32_t len = sq_u16(r);
        if (len < 4u) break;
        if (r[2] == tag) {
            const uint32_t need = (4u + n + 3u) & ~3u;
            if (len == need && memcmp(r + 4, payload, n) == 0) return (uint16_t)off;
        }
        off += len;
    }
    return SQ_NONE;
}

static int const_num(cc_t *cc, double v, uint16_t *off)
{
    uint8_t b[8];
    memcpy(b, &v, 8);
    *off = find_rec(cc, SQ_REC_NUM, b, 8);
    if (*off != SQ_NONE) return 0;
    uint8_t *r = rec_new(cc, SQ_REC_NUM, 0, 8, off);
    if (!r) return -1;
    memcpy(r + 4, b, 8);
    return 0;
}

static int const_str(cc_t *cc, const uint8_t *s, size_t n, uint16_t *off)
{
    /* the payload includes the NUL; two strings are the same when their records match */
    uint8_t *tmp = cc->tmp + CC_TMP - 1u - n - 1u;   /* never used: n is small (checked by callers) */
    (void)tmp;
    uint32_t off2 = SQ_HDR_SIZE;
    while (off2 + 4u <= cc->len) {
        const uint8_t *r = cc->out + off2;
        const uint32_t len = sq_u16(r);
        if (len < 4u) break;
        if (r[2] == SQ_REC_STR && strlen((const char *)r + 4) == n && memcmp(r + 4, s, n) == 0) { *off = (uint16_t)off2; return 0; }
        off2 += len;
    }
    uint8_t *r = rec_new(cc, SQ_REC_STR, 0, (uint32_t)n + 1u, off);
    if (!r) return -1;
    memcpy(r + 4, s, n);
    return 0;
}

static int const_bytes(cc_t *cc, const uint8_t *s, size_t n, uint16_t *off)
{
    uint8_t *r = rec_new(cc, SQ_REC_BYTES, 0, 2u + (uint32_t)n, off);
    if (!r) return -1;
    r[4] = (uint8_t)n; r[5] = (uint8_t)(n >> 8);
    memcpy(r + 6, s, n);
    return 0;
}

static int const_val(cc_t *cc, const seq_val_t *v, uint16_t *off)
{
    uint8_t *r;
    switch (v->t) {
    case SQ_TY_NUM: return const_num(cc, v->num, off);
    case SQ_TY_STR: return const_str(cc, v->p, v->n, off);
    case SQ_TY_BYTES: return const_bytes(cc, v->p, v->n, off);
    case SQ_TY_LIST:
        r = rec_new(cc, SQ_REC_LIST, 0, 4u + 8u * v->n, off);
        if (!r) return -1;
        r[4] = (uint8_t)v->n; r[5] = (uint8_t)(v->n >> 8);
        memcpy(r + 8, v->p, 8u * v->n);
        return 0;
    default: return -1;
    }
}

/* ---- units and keywords ---- */

typedef struct { const char *name; double v; } unit_t;
static const unit_t k_units[] = {
    { "s", 1.0 }, { "ms", 1e-3 }, { "us", 1e-6 }, { "ns", 1e-9 },
    { "V", 1.0 }, { "mV", 1e-3 }, { "A", 1.0 }, { "mA", 1e-3 }, { "uA", 1e-6 },
    { "Hz", 1.0 }, { "kHz", 1e3 }, { "MHz", 1e6 },
};

typedef struct { const char *kw; const char *why; } unsup_t;
static const unsup_t k_unsup[] = {
    { "import", "`import` is not supported in sequences yet" },
    { "from", "`import` is not supported in sequences yet" },
    { "class", "`class` is not supported in sequences yet" },
    { "lambda", "`lambda` is not supported in sequences yet" },
    { "def", "`def` inside a sequence is not supported yet" },
    { "except", "`except` is not supported in sequences yet" },
    { "raise", "`raise` is not supported in sequences yet" },
    { "assert", "`assert` is not supported in sequences yet" },
    { "del", "`del` is not supported in sequences yet" },
    { "global", "`global` is not supported in sequences yet" },
    { "nonlocal", "`nonlocal` is not supported in sequences yet" },
    { "yield", "`yield` is not supported in sequences yet" },
    { "await", "`await` is not supported in sequences yet" },
    { "async", "`async` is not supported in sequences yet" },
};

/* The fix for a keyword that a later release adds. */
static const char *unsup_fix(const char *kw)
{
    (void)kw;
    return "a sequence is one function of calls on `bp`, sleep(), at(), check(), fail(), assignments, if, for and while";
}

static const unsup_t *find_unsup(const cc_t *cc, const seq_tok_t *t)
{
    if (t->k != TK_NAME) return NULL;
    for (size_t i = 0; i < sizeof(k_unsup) / sizeof(k_unsup[0]); i++) if (is_kw(cc, t, k_unsup[i].kw)) return &k_unsup[i];
    return NULL;
}

static int check_unsup(cc_t *cc)
{
    const unsup_t *u = find_unsup(cc, &cc->tok);
    if (!u) return 0;
    return fail_tok(cc, SEQ_E_NOT_YET, &cc->tok, u->why, NULL, NULL, unsup_fix(u->kw));
}

/* ---- symbols ---- */

static cc_sym_t *sym_find(cc_t *cc, const char *name)
{
    for (int i = (int)cc->nsyms - 1; i >= 0; i--) if (!strcmp(cc->syms[i].name, name)) return &cc->syms[i];
    return NULL;
}

/* ---- expressions ---- */

static int ex_put(cc_t *cc, const seq_tok_t *t, unsigned n, const uint8_t *b)
{
    if (cc->exn + n > CC_EX) return fail_tok(cc, SEQ_E_SYNTAX, t, "the expression is too long", NULL, NULL, "split it into several assignments");
    memcpy(cc->ex + cc->exn, b, n);
    cc->exn = (uint16_t)(cc->exn + n);
    return 0;
}

static int ex_op(cc_t *cc, const seq_tok_t *t, uint8_t op) { return ex_put(cc, t, 1, &op); }

static int ex_push(cc_t *cc, const seq_tok_t *t)
{
    if (++cc->sp > CC_DEPTH) return fail_tok(cc, SEQ_E_SYNTAX, t, "the expression is too complex", NULL, NULL, "split it into several assignments");
    return 0;
}

static int ex_k(cc_t *cc, const seq_tok_t *t, uint16_t off)
{
    uint8_t b[3] = { SQ_OP_K, (uint8_t)off, (uint8_t)(off >> 8) };
    TRY(ex_put(cc, t, 3, b));
    return ex_push(cc, t);
}

static int parse_or(cc_t *cc, ety_t *ty);
static int parse_call(cc_t *cc, uint8_t sec, int result, uint8_t *local);

static int is_arith_ty(uint8_t ty) { return ty == SQ_TY_NUM || ty == SQ_TY_ANY; }

static int need_num(cc_t *cc, const seq_tok_t *t, ety_t a)
{
    if (is_arith_ty(a.ty)) return 0;
    return fail_tok(cc, SEQ_E_SYNTAX, t, "a number is needed here, not ", a.ty == SQ_TY_STR ? "text" : a.ty == SQ_TY_BYTES ? "bytes" : "a list", NULL,
                    "text, bytes and lists can be passed to a command but not used in arithmetic");
}

static int parse_list(cc_t *cc, ety_t *ty);

static int fold_range(cc_t *cc, uint16_t base, seq_val_t *out, const seq_tok_t *t)
{
    /* Evaluate cc->ex[base..exn) as a constant: write it as a temporary EXPR record at the end of the
       stream, run the evaluator, take the record back. */
    const uint32_t saved = cc->len;
    uint16_t off;
    uint8_t *r = rec_new(cc, SQ_REC_EXPR, 0, (uint32_t)(cc->exn - base) + 1u, &off);
    if (!r) return -1;
    memcpy(r + 4, cc->ex + base, cc->exn - base);
    seq_env_t env = { cc->out, NULL, cc->local_expr, 0, NULL, NULL, NULL, NULL, 0 };
    char e[64];
    int rc = seq_eval(&env, off, out, e, sizeof(e));
    /* the value may point into the record we are about to drop: only NUM is safe, others point at
       constants that were emitted before it */
    cc->len = saved;
    if (rc != SEQ_EV_OK)
        return fail_tok(cc, SEQ_E_SYNTAX, t, rc == SEQ_EV_DEFER ? "this value is not known before the run" : "this must be a constant: ",
                        rc == SEQ_EV_DEFER ? NULL : e, NULL, "use numbers, strings and units here, not parameters or results");
    return 0;
}

static int parse_atom(cc_t *cc, ety_t *ty)
{
    const seq_tok_t t = cc->tok;
    uint16_t off;
    if (++cc->nest > CC_NEST) return fail_tok(cc, SEQ_E_SYNTAX, &t, "the expression nests too deeply", NULL, NULL, "simplify it");
    if (t.k == TK_NUM) {
        TRY(advance(cc));
        TRY(const_num(cc, t.num, &off));
        TRY(ex_k(cc, &t, off));
        ty->ty = SQ_TY_NUM; ty->defer = 0;
    } else if (t.k == TK_STR || t.k == TK_BYTES) {
        int n = seq_lex_string(&cc->lx, &t, cc->tmp, CC_TMP - 1u);
        if (n < 0) return fail_tok(cc, SEQ_E_SYNTAX, &t, "this string is too long or has a bad escape", NULL, NULL, "strings are at most 500 bytes; use \\n, \\t, \\\\ or \\xNN");
        TRY(advance(cc));
        if (t.k == TK_STR) { cc->tmp[n] = 0; TRY(const_str(cc, cc->tmp, (size_t)n, &off)); ty->ty = SQ_TY_STR; }
        else { TRY(const_bytes(cc, cc->tmp, (size_t)n, &off)); ty->ty = SQ_TY_BYTES; }
        ty->defer = 0;
        TRY(ex_k(cc, &t, off));
    } else if (t.k == TK_OP && t.op == LX_LB) {
        TRY(parse_list(cc, ty));
    } else if (t.k == TK_OP && t.op == LX_LP) {
        TRY(advance(cc));
        TRY(parse_or(cc, ty));
        TRY(expect_op(cc, LX_RP, "`)`"));
    } else if (t.k == TK_NAME) {
        char name[SQ_NAME_MAX];
        tok_text(cc, &t, name, sizeof(name));
        if (!strcmp(name, "True") || !strcmp(name, "False")) {
            TRY(advance(cc));
            TRY(const_num(cc, name[0] == 'T' ? 1.0 : 0.0, &off));
            TRY(ex_k(cc, &t, off));
            ty->ty = SQ_TY_NUM; ty->defer = 0;
        } else if (!strcmp(name, "None")) {
            return fail_tok(cc, SEQ_E_NOT_YET, &t, "`None` is not supported in sequences yet", NULL, NULL, "leave an optional argument out instead");
        } else if (find_unsup(cc, &t)) {
            return check_unsup(cc);
        } else {
            seq_tok_t nx;
            TRY(peek(cc, &nx));
            const int call = nx.k == TK_OP && nx.op == LX_LP;
            cc_sym_t *s = sym_find(cc, name);
            if (call && !s && (!strcmp(name, "abs") || !strcmp(name, "min") || !strcmp(name, "max") || !strcmp(name, "round"))) {
                const uint8_t fop = name[0] == 'a' ? SQ_OP_ABS : name[0] == 'm' && name[1] == 'i' ? SQ_OP_MIN : name[0] == 'm' ? SQ_OP_MAX : SQ_OP_ROUND;
                unsigned n = 0;
                uint8_t defer = 0;
                TRY(advance(cc)); TRY(advance(cc));
                for (;;) {
                    ety_t a;
                    TRY(parse_or(cc, &a));
                    TRY(need_num(cc, &t, a));
                    defer |= a.defer;
                    n++;
                    if (is_op(cc, LX_COMMA)) { TRY(advance(cc)); if (is_op(cc, LX_RP)) break; continue; }
                    break;
                }
                TRY(expect_op(cc, LX_RP, "`)` or `,`"));
                if ((fop == SQ_OP_ABS && n != 1) || (fop == SQ_OP_ROUND && (n < 1 || n > 2)) || ((fop == SQ_OP_MIN || fop == SQ_OP_MAX) && n < 2))
                    return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is called with the wrong number of arguments",
                                    fop == SQ_OP_ABS ? "abs takes one number" : fop == SQ_OP_ROUND ? "round takes a number and optionally the digits" : "min and max take two or more numbers");
                uint8_t b[2] = { fop, (uint8_t)n };
                TRY(ex_put(cc, &t, fop == SQ_OP_ABS ? 1u : 2u, b));
                cc->sp = (uint8_t)(cc->sp - (n - 1u));
                ty->ty = SQ_TY_NUM; ty->defer = defer;
            } else if (call && !s && (!strcmp(name, "rising") || !strcmp(name, "falling") || !strcmp(name, "edge"))) {
                return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "()` is an argument of bp.wait_for only",
                                "write bp.wait_for(rising(\"READY\"), timeout=10 * ms)");
            } else if (call && !s) {
                return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "()` is not available in sequences",
                                "expressions can use abs, min, max and round; commands are called as bp.<command>(...)");
            } else if (s && s->gone) {
                return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is the variable of a loop that has ended",
                                "assign it to another name inside the loop to keep its last value");
            } else if (s) {
                TRY(advance(cc));
                uint8_t b[2] = { s->is_param == 3 ? SQ_OP_V : s->is_param == 2 ? SQ_OP_I : s->is_param ? SQ_OP_P : SQ_OP_L, s->idx };
                TRY(ex_put(cc, &t, 2, b));
                TRY(ex_push(cc, &t));
                ty->ty = s->ty; ty->defer = s->defer;
            } else if (!strcmp(name, cc->pod) && cc->hoist) {
                /* a read inside a statement's expression: its own step first, then its result as a local */
                uint8_t sv[CC_EX], li;
                const uint16_t n = cc->exn;
                const uint8_t sp = cc->sp, nest = cc->nest;
                memcpy(sv, cc->ex, n);
                cc->hoist = 0;
                TRY(parse_call(cc, cc->sec, 1, &li));
                cc->hoist = 1;
                memcpy(cc->ex, sv, n);
                cc->exn = n; cc->sp = sp; cc->nest = nest;
                uint8_t b[2] = { SQ_OP_L, li };
                TRY(ex_put(cc, &t, 2, b));
                TRY(ex_push(cc, &t));
                ty->ty = SQ_TY_NUM; ty->defer = 1;
            } else if (!strcmp(name, cc->pod)) {
                return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is the pod: call one of its commands, as in bp.gpio(\"WAKE\").high()",
                                "to use a command's result, assign it: v = bp.adc_read(\"ext\")");
            } else if (!strcmp(name, "time")) {
                return fail_tok(cc, SEQ_E_SYNTAX, &t, "`time` is not available in sequences", NULL, NULL, "use sleep(1 * ms) to wait on the pod");
            } else {
                unsigned k = 0;
                for (; k < sizeof(k_units) / sizeof(k_units[0]); k++) if (!strcmp(name, k_units[k].name)) break;
                if (k == sizeof(k_units) / sizeof(k_units[0]))
                    return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is not a parameter or local; pass it as an argument", NULL);
                TRY(advance(cc));
                TRY(const_num(cc, k_units[k].v, &off));
                TRY(ex_k(cc, &t, off));
                ty->ty = SQ_TY_NUM; ty->defer = 0;
            }
        }
    } else {
        cc->nest--;
        return syntax(cc, "a value");
    }
    cc->nest--;
    if (is_op(cc, LX_DOT) || is_op(cc, LX_LB))
        return fail_tok(cc, SEQ_E_NOT_YET, &cc->tok, "attributes and indexing of a value (v.value, v.data[0]) are not supported in sequences yet",
                        NULL, NULL, "return the value or pass it to check() as it is");
    return 0;
}

static int parse_list(cc_t *cc, ety_t *ty)
{
    const seq_tok_t t = cc->tok;
    double vals[64];
    unsigned n = 0;
    TRY(advance(cc));
    while (!is_op(cc, LX_RB)) {
        if (n >= 64u) return fail_tok(cc, SEQ_E_SYNTAX, &t, "a list literal holds at most 64 numbers", NULL, NULL, "pass longer data as an argument");
        const uint16_t base = cc->exn;
        const uint8_t sp = cc->sp;
        ety_t e;
        const seq_tok_t et = cc->tok;
        TRY(parse_or(cc, &e));
        seq_val_t v;
        TRY(fold_range(cc, base, &v, &et));
        if (v.t != SQ_TY_NUM) return fail_tok(cc, SEQ_E_SYNTAX, &et, "a list literal holds numbers", NULL, NULL, "use b\"...\" for bytes");
        cc->exn = base; cc->sp = sp;
        vals[n++] = v.num;
        if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else break;
    }
    TRY(expect_op(cc, LX_RB, "`]` or `,`"));
    uint16_t off;
    seq_val_t lv = { SQ_TY_LIST, (uint16_t)n, 0, (const uint8_t *)vals };
    TRY(const_val(cc, &lv, &off));
    TRY(ex_k(cc, &t, off));
    ty->ty = SQ_TY_LIST; ty->defer = 0;
    return 0;
}

static int parse_unary(cc_t *cc, ety_t *ty)
{
    if (is_op(cc, LX_MINUS) || is_op(cc, LX_PLUS) || is_op(cc, LX_TILDE)) {
        const seq_tok_t t = cc->tok;
        const int neg = t.op == LX_MINUS;
        if (++cc->nest > CC_NEST) return fail_tok(cc, SEQ_E_SYNTAX, &t, "the expression nests too deeply", NULL, NULL, "simplify it");
        TRY(advance(cc));
        TRY(parse_unary(cc, ty));
        TRY(need_num(cc, &t, *ty));
        if (neg) TRY(ex_op(cc, &t, SQ_OP_NEG));
        if (t.op == LX_TILDE) TRY(ex_op(cc, &t, SQ_OP_BINV));
        cc->nest--;
        return 0;
    }
    TRY(parse_atom(cc, ty));
    if (is_op(cc, LX_POW)) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        TRY(need_num(cc, &t, *ty));
        TRY(advance(cc));
        TRY(parse_unary(cc, &r));
        TRY(need_num(cc, &t, r));
        TRY(ex_op(cc, &t, SQ_OP_POW));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
    }
    return 0;
}

static int parse_term(cc_t *cc, ety_t *ty)
{
    TRY(parse_unary(cc, ty));
    while (is_op(cc, LX_STAR) || is_op(cc, LX_SLASH) || is_op(cc, LX_DSLASH) || is_op(cc, LX_PERCENT)) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        TRY(need_num(cc, &t, *ty));
        TRY(advance(cc));
        TRY(parse_unary(cc, &r));
        TRY(need_num(cc, &t, r));
        TRY(ex_op(cc, &t, t.op == LX_STAR ? SQ_OP_MUL : t.op == LX_SLASH ? SQ_OP_DIV : t.op == LX_DSLASH ? SQ_OP_FDIV : SQ_OP_MOD));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
    }
    return 0;
}

static int parse_arith(cc_t *cc, ety_t *ty)
{
    TRY(parse_term(cc, ty));
    while (is_op(cc, LX_PLUS) || is_op(cc, LX_MINUS)) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        TRY(need_num(cc, &t, *ty));
        TRY(advance(cc));
        TRY(parse_term(cc, &r));
        TRY(need_num(cc, &t, r));
        TRY(ex_op(cc, &t, t.op == LX_PLUS ? SQ_OP_ADD : SQ_OP_SUB));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
    }
    return 0;
}

/* Python's levels: | below ^ below & below << >> below + -. */
static int parse_bits(cc_t *cc, ety_t *ty, unsigned lvl)
{
    static const uint8_t tok[4][2] = { { LX_PIPE, 0 }, { LX_CARET, 0 }, { LX_AMP, 0 }, { LX_SHL, LX_SHR } };
    if (lvl == 4u) return parse_arith(cc, ty);
    TRY(parse_bits(cc, ty, lvl + 1u));
    while (is_op(cc, tok[lvl][0]) || (tok[lvl][1] && is_op(cc, tok[lvl][1]))) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        TRY(need_num(cc, &t, *ty));
        TRY(advance(cc));
        TRY(parse_bits(cc, &r, lvl + 1u));
        TRY(need_num(cc, &t, r));
        TRY(ex_op(cc, &t, t.op == LX_PIPE ? SQ_OP_BOR : t.op == LX_CARET ? SQ_OP_BXOR : t.op == LX_AMP ? SQ_OP_BAND : t.op == LX_SHL ? SQ_OP_SHL : SQ_OP_SHR));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
    }
    return 0;
}

static int parse_cmp(cc_t *cc, ety_t *ty)
{
    TRY(parse_bits(cc, ty, 0));
    if (cc->tok.k == TK_OP && cc->tok.op >= LX_EQ && cc->tok.op <= LX_GE) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        const int eq = t.op == LX_EQ || t.op == LX_NE;
        if (!eq) TRY(need_num(cc, &t, *ty));
        TRY(advance(cc));
        TRY(parse_bits(cc, &r, 0));
        if (!eq) TRY(need_num(cc, &t, r));
        static const uint8_t ops[] = { SQ_OP_EQ, SQ_OP_NE, SQ_OP_LT, SQ_OP_LE, SQ_OP_GT, SQ_OP_GE };
        TRY(ex_op(cc, &t, ops[t.op - LX_EQ]));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
        if (cc->tok.k == TK_OP && cc->tok.op >= LX_EQ && cc->tok.op <= LX_GE)
            return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "chained comparisons are not supported", NULL, NULL, "join two comparisons with `and`");
    }
    return 0;
}

static int parse_not(cc_t *cc, ety_t *ty)
{
    if (is_kw(cc, &cc->tok, "not")) {
        const seq_tok_t t = cc->tok;
        TRY(advance(cc));
        TRY(parse_not(cc, ty));
        TRY(ex_op(cc, &t, SQ_OP_NOT));
        ty->ty = SQ_TY_NUM;
        return 0;
    }
    return parse_cmp(cc, ty);
}

static int parse_and(cc_t *cc, ety_t *ty)
{
    TRY(parse_not(cc, ty));
    while (is_kw(cc, &cc->tok, "and")) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        TRY(advance(cc));
        TRY(parse_not(cc, &r));
        TRY(ex_op(cc, &t, SQ_OP_AND));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
    }
    return 0;
}

static int parse_or(cc_t *cc, ety_t *ty)
{
    TRY(parse_and(cc, ty));
    while (is_kw(cc, &cc->tok, "or")) {
        const seq_tok_t t = cc->tok;
        ety_t r;
        TRY(advance(cc));
        TRY(parse_and(cc, &r));
        TRY(ex_op(cc, &t, SQ_OP_OR));
        cc->sp--;
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer;
    }
    return 0;
}

/* A whole expression into an EXPR record; its offset in *off. `post` (not 0): one more operator after it (SQ_OP_NOT). */
static int parse_expr_post(cc_t *cc, ety_t *ty, uint16_t *off, uint8_t post)
{
    cc->exn = 0; cc->sp = 0; cc->nest = 0;
    const seq_tok_t t = cc->tok;
    TRY(parse_or(cc, ty));
    if (post) TRY(ex_op(cc, &t, post));
    uint8_t *r = rec_new(cc, SQ_REC_EXPR, ty->defer ? SQ_EF_DEFER : 0, (uint32_t)cc->exn + 1u, off);
    if (!r) return -1;
    memcpy(r + 4, cc->ex, cc->exn);
    (void)t;
    return 0;
}
static int parse_expr(cc_t *cc, ety_t *ty, uint16_t *off) { return parse_expr_post(cc, ty, off, 0); }

/* A constant expression's value, folded; the temporary record is dropped again. */
static int parse_const(cc_t *cc, ety_t *ty, seq_val_t *v)
{
    cc->exn = 0; cc->sp = 0; cc->nest = 0;
    const seq_tok_t t = cc->tok;
    TRY(parse_or(cc, ty));
    TRY(fold_range(cc, 0, v, &t));
    return 0;
}

/* ---- builtins ---- */

int seq_builtin_find(const char *name)
{
    for (unsigned i = 0; i < SEQ_NBUILTIN; i++) if (!strcmp(k_seq_names[i].name, name)) return (int)i;
    return -1;
}

static unsigned edit_dist(const char *a, const char *b)
{
    unsigned la = (unsigned)strlen(a), lb = (unsigned)strlen(b);
    if (la > 31u || lb > 31u) return 99u;
    unsigned prev[33], cur[33];
    for (unsigned j = 0; j <= lb; j++) prev[j] = j;
    for (unsigned i = 1; i <= la; i++) {
        cur[0] = i;
        for (unsigned j = 1; j <= lb; j++) {
            unsigned c = prev[j - 1u] + (a[i - 1u] != b[j - 1u]);
            if (prev[j] + 1u < c) c = prev[j] + 1u;
            if (cur[j - 1u] + 1u < c) c = cur[j - 1u] + 1u;
            cur[j] = c;
        }
        memcpy(prev, cur, sizeof(unsigned) * (lb + 1u));
    }
    return prev[lb];
}

const char *seq_builtin_closest(const char *name)
{
    const char *best = NULL;
    unsigned bd = 4u;
    for (unsigned i = 0; i < SEQ_NBUILTIN; i++) {
        unsigned d = edit_dist(name, k_seq_names[i].name);
        if (d < bd) { bd = d; best = k_seq_names[i].name; }
    }
    return best;
}

static const char *kind_text(uint8_t kind)
{
    switch (kind) {
    case SEQ_K_PIN: return "a pin (a number 1..14, \"LA5\" or a wiring name)";
    case SEQ_K_INT: return "an integer";
    case SEQ_K_NUM: return "a number";
    case SEQ_K_BOOL: return "True or False";
    case SEQ_K_STR: return "text";
    case SEQ_K_BYTES: return "bytes (b\"...\" or a list of numbers)";
    default: return "a list of numbers";
    }
}

static int kind_ok(uint8_t kind, uint8_t ty)
{
    if (ty == SQ_TY_ANY) return 1;
    switch (kind) {
    case SEQ_K_PIN: return ty == SQ_TY_STR || ty == SQ_TY_NUM;
    case SEQ_K_INT: case SEQ_K_NUM: case SEQ_K_BOOL: return ty == SQ_TY_NUM;
    case SEQ_K_STR: return ty == SQ_TY_STR;
    case SEQ_K_BYTES: return ty == SQ_TY_BYTES || ty == SQ_TY_LIST;
    default: return ty == SQ_TY_LIST;
    }
}

/* ---- statements ---- */

static int emit_step(cc_t *cc, uint8_t sec, uint8_t kind, uint16_t id, uint16_t line, uint16_t col, uint8_t flags,
                     uint16_t expr, unsigned nargs, const uint16_t *args)
{
    if (cc->nsteps >= SQ_STEPS_MAX)
        return fail4(cc, SEQ_E_TOO_MANY_STEPS, line, col, "too many steps: a sequence has at most 512", NULL, NULL,
                     "split it into shorter sequences");
    uint16_t off;
    uint8_t *r = rec_new(cc, SQ_REC_STEP, 0, SQ_STEP_HDR - 4u + 2u * nargs, &off);
    if (!r) return -1;
    r[4] = sec; r[5] = kind;
    r[6] = (uint8_t)id; r[7] = (uint8_t)(id >> 8);
    /* the user's file line, like compile errors: run results and run refusals report it as is */
    const int32_t fl = (int32_t)line + cc->line_offset;
    const uint16_t sl = (uint16_t)(fl < 1 ? 1 : fl > 0xFFFF ? 0xFFFF : fl);
    r[8] = (uint8_t)sl; r[9] = (uint8_t)(sl >> 8);
    r[10] = (uint8_t)col; r[11] = (uint8_t)(col >> 8);
    r[12] = (uint8_t)nargs; r[13] = flags;
    r[14] = (uint8_t)expr; r[15] = (uint8_t)(expr >> 8);
    for (unsigned i = 0; i < nargs; i++) { r[16 + 2u * i] = (uint8_t)args[i]; r[17 + 2u * i] = (uint8_t)(args[i] >> 8); }
    cc->nsteps++;
    cc->last_rec = off;
    return 0;
}

/* A step's id (a jump target) or expr, once known. */
static void set_id(cc_t *cc, uint16_t rec, uint16_t id) { cc->out[rec + 6] = (uint8_t)id; cc->out[rec + 7] = (uint8_t)(id >> 8); }
static void set_expr(cc_t *cc, uint16_t rec, uint16_t e) { cc->out[rec + 14] = (uint8_t)e; cc->out[rec + 15] = (uint8_t)(e >> 8); }

static int new_local(cc_t *cc, uint16_t expr, uint8_t *idx)
{
    if (cc->nlocals >= SQ_LOCALS_MAX)
        return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, &cc->tok, "too many assignments: a sequence has at most 64", NULL, NULL, "reuse variables or shorten the sequence");
    uint16_t off;
    uint8_t *r = rec_new(cc, SQ_REC_LOCAL, 0, 4, &off);
    if (!r) return -1;
    r[4] = (uint8_t)expr; r[5] = (uint8_t)(expr >> 8);
    cc->local_expr[cc->nlocals] = expr;
    *idx = cc->nlocals++;
    return 0;
}

static int bind_name(cc_t *cc, const seq_tok_t *t, const char *name, uint8_t idx, uint8_t ty, uint8_t defer)
{
    cc_sym_t *s = sym_find(cc, name);
    if (!s) {
        if (cc->nsyms >= CC_SYMS) return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, t, "too many different names in a sequence (at most 40)", NULL, NULL, "reuse variables");
        s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), name, NULL, NULL, NULL);
    }
    else if (!s->gone && s->loops < cc->loops)
        return fail_tok(cc, SEQ_E_NOT_YET, t, "`", name, "` is assigned before the loop and again inside it; values do not carry from one iteration to the next yet",
                        "use a new name inside the loop, or compute the value from the loop variable");
    s->is_param = 0; s->idx = idx; s->ty = ty; s->defer = defer;
    s->lvl = cc->lvl; s->loops = cc->loops; s->gone = 0;
    return 0;
}

/* A variable's slot: its own when the name is one, else a new one. */
static int var_slot(cc_t *cc, const seq_tok_t *t, const cc_sym_t *s, uint8_t *slot)
{
    if (s && s->is_param == 3) { *slot = s->idx; return 0; }
    if (cc->nvars >= SQ_VARS_MAX)
        return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, t, "too many names change inside blocks (at most 16)", NULL, NULL, "reuse variables");
    *slot = cc->nvars++;
    return 0;
}

static int bind_var(cc_t *cc, const seq_tok_t *t, const char *name, uint8_t slot)
{
    cc_sym_t *s = sym_find(cc, name);
    if (!s) {
        if (cc->nsyms >= CC_SYMS) return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, t, "too many different names in a sequence (at most 40)", NULL, NULL, "reuse variables");
        s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), name, NULL, NULL, NULL);
    }
    s->is_param = 3; s->idx = slot; s->ty = SQ_TY_NUM; s->defer = 3; s->lvl = 0; s->loops = 0; s->gone = 0;
    return 0;
}

/* Before a block statement (at its keyword): every name it assigns (in any of its arms) that is a number local or
   parameter now becomes a variable first, holding that value, so the block and the code after it see one value
   whatever path ran (a look ahead; the lexer is put back). */
static int prescan_block(cc_t *cc)
{
    const seq_lex_t lx = cc->lx;
    const seq_tok_t tok = cc->tok, nxt = cc->nxt;
    const uint8_t have = cc->have_nxt;
    int depth = 0, opened = 0, rc = 0;
    uint8_t line_start = 0;   /* the keyword's own line is not an assignment */
    seq_tok_t prev = { 0 };
    for (;;) {
        if (advance(cc) != 0) { rc = -1; break; }
        const seq_tok_t *k = &cc->tok;
        if (k->k == TK_EOF || k->k == TK_ERR) break;
        if (k->k == TK_INDENT) { depth++; opened = 1; line_start = 1; continue; }
        if (k->k == TK_DEDENT) {
            depth--; line_start = 1;
            if (depth <= 0 && opened) {   /* the block ended: an elif/else arm goes on, anything else stops */
                if (depth < 0) break;
                seq_tok_t nx;
                if (peek(cc, &nx) != 0) { rc = -1; break; }
                if (nx.k == TK_DEDENT) continue;
                if (!(nx.k == TK_NAME && ((nx.len == 4 && !memcmp(cc->lx.src + nx.pos, "elif", 4)) || (nx.len == 4 && !memcmp(cc->lx.src + nx.pos, "else", 4))))) break;
            }
            continue;
        }
        if (k->k == TK_NL) { line_start = 1; continue; }
        if (line_start && k->k == TK_NAME) prev = *k;
        else if (!(k->k == TK_OP && k->op == LX_ASSIGN && prev.len)) prev.len = 0;
        if (k->k == TK_OP && k->op == LX_ASSIGN && prev.len) {
            char nm[SQ_NAME_MAX];
            tok_text(cc, &prev, nm, sizeof(nm));
            cc_sym_t *s = sym_find(cc, nm);
            if (s && !s->gone && (s->is_param == 0 || s->is_param == 1) && is_arith_ty(s->ty) && cc->nvars < SQ_VARS_MAX) {
                uint16_t e;
                uint8_t *rr = rec_new(cc, SQ_REC_EXPR, s->defer ? SQ_EF_DEFER : 0, 4, &e);
                if (!rr) { rc = -1; break; }
                rr[4] = s->is_param ? SQ_OP_P : SQ_OP_L; rr[5] = s->idx; rr[6] = SQ_OP_END;
                const uint8_t slot = cc->nvars++;
                if (emit_step(cc, cc->sec, SQ_K_SET, slot, prev.line, prev.col, 0, e, 0, NULL) != 0) { rc = -1; break; }
                s->is_param = 3; s->idx = slot; s->ty = SQ_TY_NUM; s->defer = 3; s->lvl = 0; s->loops = 0;
            }
            prev.len = 0;
        }
        line_start = 0;
    }
    cc->lx = lx; cc->tok = tok; cc->nxt = nxt; cc->have_nxt = have;
    return rc;
}

/* At an argument: rising(...) 1, falling(...) 2, edge(...) 3 (a name that is not a variable, then `(`), else 0. */
static int edge_form(cc_t *cc)
{
    if (cc->tok.k != TK_NAME) return 0;
    char nm[SQ_NAME_MAX];
    tok_text(cc, &cc->tok, nm, sizeof(nm));
    const int k = !strcmp(nm, "rising") ? 1 : !strcmp(nm, "falling") ? 2 : !strcmp(nm, "edge") ? 3 : 0;
    if (!k || sym_find(cc, nm)) return 0;
    seq_tok_t nx;
    if (peek(cc, &nx) != 0) return -1;
    return nx.k == TK_OP && nx.op == LX_LP ? k : 0;
}

/* After `pod`: .name(args).name(args)... into a CALL step. result: 0 none, 1 bind to a new local (*local). */
static int parse_call(cc_t *cc, uint8_t sec, int result, uint8_t *local)
{
    const seq_tok_t first = cc->tok;       /* the pod handle */
    char name[48];
    name[0] = '\0';
    cc->nargs = 0;
    TRY(advance(cc));
    if (!is_op(cc, LX_DOT)) return fail_tok(cc, SEQ_E_SYNTAX, &first, "`", cc->pod, "` is the pod: call one of its commands, as in bp.gpio(\"WAKE\").high()", "see the sequence commands list");
    while (is_op(cc, LX_DOT)) {
        TRY(advance(cc));
        if (cc->tok.k != TK_NAME) return syntax(cc, "a command name after `.`");
        char part[32];
        tok_text(cc, &cc->tok, part, sizeof(part));
        const seq_tok_t nt = cc->tok;
        if (strlen(name) + strlen(part) + 2u >= sizeof(name)) return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &nt, "bp has no `", name, "...`; see the sequence commands list", NULL);
        if (name[0]) cat(name, sizeof(name), name, ".", part, NULL);
        else cat(name, sizeof(name), part, NULL, NULL, NULL);
        TRY(advance(cc));
        if (is_op(cc, LX_LP)) {
            TRY(advance(cc));
            int named = 0;
            while (!is_op(cc, LX_RP)) {
                if (cc->nargs >= CC_ARGS) return fail_tok(cc, SEQ_E_BAD_ARG, &nt, "too many arguments", NULL, NULL, "check the command's arguments in the sequence commands list");
                cc_arg_t *a = &cc->args[cc->nargs];
                a->name[0] = '\0';
                a->line = cc->tok.line; a->col = cc->tok.col;
                seq_tok_t nx;
                if (cc->tok.k == TK_NAME) {
                    TRY(peek(cc, &nx));
                    if (nx.k == TK_OP && nx.op == LX_ASSIGN) {
                        tok_text(cc, &cc->tok, a->name, sizeof(a->name));
                        TRY(advance(cc)); TRY(advance(cc));
                        named = 1;
                    }
                }
                if (!a->name[0] && named) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "a positional argument cannot follow a named one", NULL, NULL, "name the remaining arguments too");
                ety_t ty;
                a->edge = 0;
                const int ek = a->name[0] ? 0 : edge_form(cc);
                if (ek < 0) return -1;
                if (ek) {   /* rising(pin), falling(pin), edge(pin): the pin, and the edge as the argument `edge` */
                    if (cc->nargs + 1u >= CC_ARGS) return fail_tok(cc, SEQ_E_BAD_ARG, &nt, "too many arguments", NULL, NULL, "check the command's arguments in the sequence commands list");
                    TRY(advance(cc)); TRY(advance(cc));
                    TRY(parse_expr(cc, &ty, &a->expr));
                    TRY(expect_op(cc, LX_RP, "`)`"));
                    a->ty = ty.ty; a->defer = ty.defer; a->edge = 1;
                    cc_arg_t *b2 = &cc->args[++cc->nargs];
                    memset(b2, 0, sizeof(*b2));
                    cat(b2->name, sizeof(b2->name), "edge", NULL, NULL, NULL);
                    b2->line = a->line; b2->col = a->col; b2->ty = SQ_TY_STR; b2->edge = 1;
                    static const char *const kn[] = { "rising", "falling", "edge" };
                    uint16_t ko;
                    TRY(const_str(cc, (const uint8_t *)kn[ek - 1], strlen(kn[ek - 1]), &ko));
                    uint8_t *er = rec_new(cc, SQ_REC_EXPR, 0, 4, &b2->expr);
                    if (!er) return -1;
                    er[4] = SQ_OP_K; er[5] = (uint8_t)ko; er[6] = (uint8_t)(ko >> 8); er[7] = SQ_OP_END;
                    cc->nargs++;
                    if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else break;
                    continue;
                }
                TRY(parse_expr(cc, &ty, &a->expr));
                a->ty = ty.ty; a->defer = ty.defer;
                cc->nargs++;
                if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else break;
            }
            TRY(expect_op(cc, LX_RP, "`)` or `,`"));
        }
    }
    const seq_tok_t last = first;
    /* resolve */
    int bi = seq_builtin_find(name);
    if (bi < 0) {
        for (unsigned i = 0; i < SEQ_NNOTAVAIL; i++)
            if (!strcmp(k_seq_notavail[i].name, name))
                return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &last, "bp.", name, " is not available in sequences", k_seq_notavail[i].reason);
        size_t nl = strlen(name);
        for (unsigned i = 0; i < SEQ_NBUILTIN; i++)
            if (!strncmp(k_seq_names[i].name, name, nl) && k_seq_names[i].name[nl] == '.')
                return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &last, "bp.", name, "(...) needs a method after it", "for example bp.gpio(\"WAKE\").high(); see the sequence commands list");
        const char *c = seq_builtin_closest(name);
        char fix[SEQ_FIX_MAX];
        if (c) cat(fix, sizeof(fix), "did you mean `", c, "`?", NULL);
        return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &last, "bp has no `", name, "`; see the sequence commands list", c ? fix : NULL);
    }
    const seq_bname_t *b = &k_seq_names[bi];
    for (unsigned i = 0; i < cc->nargs; i++)
        if (cc->args[i].edge && b->cls != SEQ_C_W) {
            seq_tok_t at = { 0 }; at.line = cc->args[i].line; at.col = cc->args[i].col;
            return fail_tok(cc, SEQ_E_SYNTAX, &at, "rising(), falling() and edge() are arguments of bp.wait_for only", NULL, NULL,
                            "write bp.wait_for(rising(\"READY\"), timeout=10 * ms)");
        }
    if (b->cls == SEQ_C_W && sec != SQ_SEC_BODY)
        return fail_tok(cc, SEQ_E_SYNTAX, &last, "bp.", name, " waits in the timed body only, not in setup() or finally", "move it into the try: block");
    uint16_t slot[8];
    uint8_t filled[8];
    memset(filled, 0, sizeof(filled));
    for (unsigned i = 0; i < b->nargs; i++) slot[i] = SQ_NONE;
    unsigned pos = 0;
    for (unsigned i = 0; i < cc->nargs; i++) {
        const cc_arg_t *a = &cc->args[i];
        unsigned k;
        seq_tok_t at = { 0 }; at.line = a->line; at.col = a->col;
        if (a->name[0]) {
            for (k = 0; k < b->nargs; k++) if (!strcmp(k_seq_argc[b->a0 + k].name, a->name)) break;
            if (k == b->nargs) {
                char m[SEQ_MSG_MAX];
                cat(m, sizeof(m), "bp.", name, " has no argument `", a->name);
                return fail_tok(cc, SEQ_E_BAD_ARG, &at, m, "`", NULL, "see the sequence commands list for its arguments");
            }
            if (a->edge) pos = k + 1u;   /* rising(pin): the pin and the edge, then positional again */
        } else {
            k = pos++;
            if (k >= b->nargs) return fail_tok(cc, SEQ_E_BAD_ARG, &at, "bp.", name, " takes at most as many arguments as the SDK method", "see the sequence commands list for its arguments");
        }
        if (filled[k]) return fail_tok(cc, SEQ_E_BAD_ARG, &at, "argument `", k_seq_argc[b->a0 + k].name, "` is given twice", NULL);
        const seq_bargc_t *ac = &k_seq_argc[b->a0 + k];
        if (!kind_ok(ac->kind, a->ty)) {
            char m[SEQ_MSG_MAX];
            cat(m, sizeof(m), "argument `", ac->name, "` of ", name);
            return fail_tok(cc, SEQ_E_BAD_ARG, &at, m, " must be ", kind_text(ac->kind), NULL);
        }
        filled[k] = 1;
        slot[k] = a->expr;
    }
    for (unsigned k = 0; k < b->nargs; k++) {
        const seq_bargc_t *ac = &k_seq_argc[b->a0 + k];
        if (!filled[k] && !(ac->flags & (SEQ_AF_OPT | SEQ_AF_DEF)) && !k_seq_argr[b->a0 + k].wiring) {
            char m[SEQ_MSG_MAX];
            cat(m, sizeof(m), "bp.", name, " needs the argument `", NULL);
            return fail_tok(cc, SEQ_E_BAD_ARG, &last, m, ac->name, "`", "see the sequence commands list for its arguments");
        }
    }
    uint8_t flags = 0, li = 0;
    uint16_t expr = 0;
    if (result) {
        cc->last_bi = (uint8_t)bi;
        /* the reply becomes a local, whose value is the step's result; known after the run */
        flags = SQ_SF_RESULT;
        uint16_t re;
        uint8_t *r = rec_new(cc, SQ_REC_EXPR, SQ_EF_DEFER, 4, &re);
        if (!r) return -1;
        r[4] = SQ_OP_RES; r[5] = (uint8_t)cc->nsteps; r[6] = (uint8_t)(cc->nsteps >> 8); r[7] = SQ_OP_END;
        TRY(new_local(cc, re, &li));
        expr = li;
        *local = li;
    }
    return emit_step(cc, sec, SQ_K_CALL, (uint16_t)bi, last.line, last.col, flags, expr, b->nargs, slot);
}

static int parse_string_literal(cc_t *cc, uint16_t *off)
{
    const seq_tok_t t = cc->tok;
    if (t.k != TK_STR) return syntax(cc, "a message in quotes");
    int n = seq_lex_string(&cc->lx, &t, cc->tmp, CC_TMP - 1u);
    if (n < 0) return fail_tok(cc, SEQ_E_SYNTAX, &t, "this message is too long or has a bad escape", NULL, NULL, "messages are at most 500 bytes");
    TRY(advance(cc));
    cc->tmp[n] = 0;
    return const_str(cc, cc->tmp, (size_t)n, off);
}


/* ---- control flow (version 2) ---- */

static int parse_stmt(cc_t *cc, uint8_t sec);

/* An indented block inside the function (if, for, while, with deadline): names bound in it end with it. */
static int parse_block(cc_t *cc, uint8_t sec)
{
    TRY(expect_op(cc, LX_COLON, "`:`"));
    if (cc->tok.k != TK_NL) return syntax(cc, "a new line after `:`");
    TRY(advance(cc));
    if (cc->tok.k != TK_INDENT) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "the block is empty", NULL, NULL, "indent the statements, or write `pass`");
    TRY(advance(cc));
    cc->lvl++;
    while (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) TRY(parse_stmt(cc, sec));
    if (cc->tok.k == TK_DEDENT) TRY(advance(cc));
    cc->lvl--;
    for (unsigned i = 0; i < cc->nsyms; i++) if (cc->syms[i].lvl > cc->lvl && !cc->syms[i].is_param) { cc->syms[i].gone = 1; cc->syms[i].lvl = cc->lvl; }
    return 0;
}

/* A condition: its reads become steps first; the expression (with `post` after it). */
static int parse_cond(cc_t *cc, uint16_t *e, uint8_t post)
{
    ety_t ty;
    cc->hoist = 1;
    const int rc = parse_expr_post(cc, &ty, e, post);
    cc->hoist = 0;
    return rc;
}

static int flow_push(cc_t *cc, const seq_tok_t *t, uint8_t kind, uint16_t head, uint8_t slot)
{
    if (cc->nfl >= CC_FLOW || cc->loops + cc->dls >= 2u * SQ_NEST_MAX)
        return fail_tok(cc, SEQ_E_SYNTAX, t, "loops and deadlines nest too deeply", NULL, NULL, "at most 4 loops and 4 deadlines inside each other");
    cc_flow_t *f = &cc->fl[cc->nfl++];
    memset(f, 0, sizeof(*f));
    f->kind = kind; f->head = head; f->slot = slot;
    return 0;
}

static void flow_patch(cc_t *cc, const uint16_t *recs, unsigned n, uint16_t target)
{
    for (unsigned i = 0; i < n; i++) set_id(cc, recs[i], target);
}

static int parse_if(cc_t *cc, uint8_t sec)
{
    uint16_t ends[CC_PATCH];
    unsigned nend = 0;
    for (;;) {
        const seq_tok_t t = cc->tok;   /* if / elif */
        TRY(advance(cc));
        uint16_t e;
        TRY(parse_cond(cc, &e, 0));
        TRY(emit_step(cc, sec, SQ_K_BRANCH, 0, t.line, t.col, 0, e, 0, NULL));
        const uint16_t br = cc->last_rec;
        TRY(parse_block(cc, sec));
        const int more = is_kw(cc, &cc->tok, "elif") || is_kw(cc, &cc->tok, "else");
        if (more) {
            if (nend >= CC_PATCH) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "too many elif arms (at most 12)", NULL, NULL, "split the decision");
            TRY(emit_step(cc, sec, SQ_K_JUMP, 0, cc->tok.line, cc->tok.col, 0, SQ_NONE, 0, NULL));
            ends[nend++] = cc->last_rec;
        }
        set_id(cc, br, cc->nsteps);
        if (is_kw(cc, &cc->tok, "elif")) continue;
        if (is_kw(cc, &cc->tok, "else")) { TRY(advance(cc)); TRY(parse_block(cc, sec)); }
        break;
    }
    flow_patch(cc, ends, nend, cc->nsteps);
    return 0;
}

/* for NAME in range(stop) / range(start, stop[, step]): the bounds are known before the run. */
static int parse_for(cc_t *cc, uint8_t sec)
{
    const seq_tok_t t = cc->tok;
    TRY(advance(cc));
    if (cc->tok.k != TK_NAME) return syntax(cc, "a loop variable");
    const seq_tok_t vt = cc->tok;
    char vn[SQ_NAME_MAX];
    tok_text(cc, &vt, vn, sizeof(vn));
    if (!strcmp(vn, cc->pod)) return fail_tok(cc, SEQ_E_SYNTAX, &vt, "`", vn, "` is the pod and cannot be the loop variable", "pick another name");
    TRY(advance(cc));
    if (!is_kw(cc, &cc->tok, "in")) return syntax(cc, "`in`");
    TRY(advance(cc));
    if (!is_kw(cc, &cc->tok, "range"))
        return fail_tok(cc, SEQ_E_NOT_YET, &cc->tok, "a for loop runs over range(...) only", NULL, NULL, "write for i in range(10): or for i in range(start, stop, step):");
    TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    uint16_t a[3];
    unsigned n = 0;
    while (!is_op(cc, LX_RP)) {
        if (n >= 3u) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "range() takes at most 3 arguments", NULL, NULL, "range(stop) or range(start, stop, step)");
        ety_t ty;
        const seq_tok_t at = cc->tok;
        TRY(parse_expr(cc, &ty, &a[n]));
        if (!is_arith_ty(ty.ty)) return fail_tok(cc, SEQ_E_SYNTAX, &at, "range() takes whole numbers", NULL, NULL, "for i in range(10):");
        if (ty.defer) return fail_tok(cc, SEQ_E_NOT_YET, &at, "a loop's bounds must be known before the run", NULL, NULL,
                                      "use numbers and parameters; for a loop that ends on a read, use while inside with deadline(T):");
        n++;
        if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else break;
    }
    TRY(expect_op(cc, LX_RP, "`)`"));
    if (n == 0u) return fail_tok(cc, SEQ_E_SYNTAX, &t, "range() needs the number of iterations", NULL, NULL, "for i in range(10):");
    uint16_t k0, k1, args[3];
    TRY(const_num(cc, 0.0, &k0)); TRY(const_num(cc, 1.0, &k1));
    uint16_t e0 = SQ_NONE, e1 = SQ_NONE;
    if (n < 3u) {   /* the defaults as expressions */
        uint8_t *r;
        if (n == 1u) { r = rec_new(cc, SQ_REC_EXPR, 0, 4, &e0); if (!r) return -1; r[4] = SQ_OP_K; r[5] = (uint8_t)k0; r[6] = (uint8_t)(k0 >> 8); }
        r = rec_new(cc, SQ_REC_EXPR, 0, 4, &e1); if (!r) return -1; r[4] = SQ_OP_K; r[5] = (uint8_t)k1; r[6] = (uint8_t)(k1 >> 8);
    }
    args[0] = n == 1u ? e0 : a[0];
    args[1] = n == 1u ? a[0] : a[1];
    args[2] = n == 3u ? a[2] : e1;
    if (cc->loops >= SQ_NEST_MAX) return fail_tok(cc, SEQ_E_SYNTAX, &t, "loops nest too deeply (at most 4)", NULL, NULL, "flatten the loops");
    const uint8_t slot = cc->loops;
    TRY(emit_step(cc, sec, SQ_K_LOOP, 0, t.line, t.col, (uint8_t)(slot << 4), SQ_NONE, 3, args));
    const uint16_t lrec = cc->last_rec, lidx = (uint16_t)(cc->nsteps - 1u);
    TRY(flow_push(cc, &t, CF_FOR, cc->nsteps, slot));
    /* the variable */
    cc_sym_t *s = sym_find(cc, vn);
    if (s && s->is_param == 1) return fail_tok(cc, SEQ_E_SYNTAX, &vt, "`", vn, "` is a parameter; pick another loop variable", NULL);
    if (!s) {
        if (cc->nsyms >= CC_SYMS) return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, &vt, "too many different names in a sequence (at most 40)", NULL, NULL, "reuse variables");
        s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), vn, NULL, NULL, NULL);
    }
    s->is_param = 2; s->idx = slot; s->ty = SQ_TY_NUM; s->defer = 0; s->gone = 0;
    s->lvl = (uint8_t)(cc->lvl + 1u); s->loops = (uint8_t)(cc->loops + 1u);
    cc->loops++;
    TRY(parse_block(cc, sec));
    cc->loops--;
    cc_flow_t *f = &cc->fl[--cc->nfl];
    flow_patch(cc, f->cont, f->ncont, cc->nsteps);
    TRY(emit_step(cc, sec, SQ_K_LOOP_END, lidx, t.line, t.col, (uint8_t)(slot << 4), SQ_NONE, 0, NULL));
    set_id(cc, lrec, cc->nsteps);
    flow_patch(cc, f->brk, f->nbrk, cc->nsteps);
    s->gone = 1; s->is_param = 0;
    return 0;
}

static int in_deadline(const cc_t *cc)
{
    for (unsigned i = 0; i < cc->nfl; i++) if (cc->fl[i].kind == CF_DEADLINE) return 1;
    return 0;
}

static int parse_while(cc_t *cc, uint8_t sec)
{
    const seq_tok_t t = cc->tok;
    if (!in_deadline(cc))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, "`while` runs only inside `with deadline(T):`: every sequence must end in a known time", NULL, NULL,
                        "wrap it: with deadline(50 * ms): then the while loop indented under it; or use for i in range(n):");
    if (cc->loops >= SQ_NEST_MAX) return fail_tok(cc, SEQ_E_SYNTAX, &t, "loops nest too deeply (at most 4)", NULL, NULL, "flatten the loops");
    TRY(advance(cc));
    /* LOOP (its slot counts the iterations), the condition, BRANCH, the body, LOOP_END (always back) */
    const uint8_t slot = cc->loops;
    TRY(emit_step(cc, sec, SQ_K_LOOP, 0, t.line, t.col, (uint8_t)(SQ_SF_WHILE | (slot << 4)), SQ_NONE, 0, NULL));
    const uint16_t lrec = cc->last_rec, lidx = (uint16_t)(cc->nsteps - 1u);
    uint16_t e;
    TRY(parse_cond(cc, &e, 0));
    TRY(emit_step(cc, sec, SQ_K_BRANCH, 0, t.line, t.col, 0, e, 0, NULL));
    const uint16_t br = cc->last_rec;
    TRY(flow_push(cc, &t, CF_WHILE, lidx, slot));
    cc->loops++;
    TRY(parse_block(cc, sec));
    cc->loops--;
    cc_flow_t *f = &cc->fl[--cc->nfl];
    flow_patch(cc, f->cont, f->ncont, cc->nsteps);
    TRY(emit_step(cc, sec, SQ_K_LOOP_END, lidx, t.line, t.col, (uint8_t)(SQ_SF_WHILE | (slot << 4)), SQ_NONE, 0, NULL));
    set_id(cc, br, cc->nsteps);
    set_id(cc, lrec, cc->nsteps);
    flow_patch(cc, f->brk, f->nbrk, cc->nsteps);
    return 0;
}

/* with deadline(T[, fault=True]): */
static int parse_deadline(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    TRY(expect_op(cc, LX_LP, "`(`"));
    ety_t ty;
    uint16_t e;
    const seq_tok_t at = cc->tok;
    TRY(parse_expr(cc, &ty, &e));
    if (!is_arith_ty(ty.ty) || ty.defer)
        return fail_tok(cc, SEQ_E_SYNTAX, &at, "deadline() takes a time known before the run, for example 50 * ms", NULL, NULL, "use units: s, ms, us");
    uint8_t flags = 0;
    if (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (!is_kw(cc, &cc->tok, "fault")) return syntax(cc, "fault=True or fault=False");
        TRY(advance(cc));
        TRY(expect_op(cc, LX_ASSIGN, "`=`"));
        if (is_kw(cc, &cc->tok, "True")) flags = SQ_SF_FAULT;
        else if (!is_kw(cc, &cc->tok, "False")) return syntax(cc, "True or False");
        TRY(advance(cc));
    }
    TRY(expect_op(cc, LX_RP, "`)`"));
    if (cc->dls >= SQ_NEST_MAX) return fail_tok(cc, SEQ_E_SYNTAX, t, "deadlines nest too deeply (at most 4)", NULL, NULL, "flatten them");
    const uint8_t slot = cc->dls;
    TRY(emit_step(cc, sec, SQ_K_DEADLINE, 0, t->line, t->col, (uint8_t)(flags | (slot << 4)), e, 0, NULL));
    const uint16_t drec = cc->last_rec, didx = (uint16_t)(cc->nsteps - 1u);
    TRY(flow_push(cc, t, CF_DEADLINE, cc->nsteps, slot));
    cc->dls++;
    TRY(parse_block(cc, sec));
    cc->dls--;
    cc->nfl--;
    TRY(emit_step(cc, sec, SQ_K_DEADLINE_END, didx, t->line, t->col, (uint8_t)(slot << 4), SQ_NONE, 0, NULL));
    set_id(cc, drec, (uint16_t)(cc->nsteps - 1u));
    return 0;
}

static int parse_break(cc_t *cc, uint8_t sec, int cont)
{
    const seq_tok_t t = cc->tok;
    TRY(advance(cc));
    int i = (int)cc->nfl - 1;
    for (; i >= 0; i--) {
        if (cc->fl[i].kind == CF_DEADLINE)
            return fail_tok(cc, SEQ_E_NOT_YET, &t, cont ? "`continue`" : "`break`", " cannot leave a `with deadline` block yet", NULL,
                            "put the loop inside the deadline, or end the block with its condition");
        if (cc->fl[i].kind == CF_FOR || cc->fl[i].kind == CF_WHILE) break;
    }
    if (i < 0) return fail_tok(cc, SEQ_E_SYNTAX, &t, cont ? "`continue`" : "`break`", " is only allowed inside a loop", NULL, NULL);
    cc_flow_t *f = &cc->fl[i];
    {
        if ((cont ? f->ncont : f->nbrk) >= CC_PATCH) return fail_tok(cc, SEQ_E_SYNTAX, &t, "too many break and continue statements in one loop (at most 12)", NULL, NULL, "simplify the loop");
        TRY(emit_step(cc, sec, SQ_K_JUMP, 0, t.line, t.col, 0, SQ_NONE, 0, NULL));
        if (cont) f->cont[f->ncont++] = cc->last_rec; else f->brk[f->nbrk++] = cc->last_rec;
    }
    return expect_nl(cc);
}

/* At `pod`: is this bp.wait_for(<a read or a condition>, ...)? (a look ahead; the lexer is put back) */
static int is_poll_wait(cc_t *cc)
{
    const seq_lex_t lx = cc->lx;
    const seq_tok_t tok = cc->tok, nxt = cc->nxt;
    const uint8_t have = cc->have_nxt;
    int poll = 0;
    if (advance(cc) == 0 && is_op(cc, LX_DOT) && advance(cc) == 0 && is_kw(cc, &cc->tok, "wait_for") && advance(cc) == 0 &&
        is_op(cc, LX_LP) && advance(cc) == 0)
        poll = is_kw(cc, &cc->tok, cc->pod) || is_kw(cc, &cc->tok, "not");
    cc->lx = lx; cc->tok = tok; cc->nxt = nxt; cc->have_nxt = have;
    return poll;
}

/* bp.wait_for(<condition with a read>, timeout=T, every=E): a deadline around "while not condition: sleep(every)". */
static int parse_poll_wait(cc_t *cc, uint8_t sec)
{
    const seq_tok_t t = cc->tok;
    if (sec != SQ_SEC_BODY) return fail_tok(cc, SEQ_E_SYNTAX, &t, "bp.wait_for waits in the timed body only, not in setup() or finally", NULL, NULL, "move it into the try: block");
    if (cc->dls >= SQ_NEST_MAX) return fail_tok(cc, SEQ_E_SYNTAX, &t, "deadlines nest too deeply (at most 4)", NULL, NULL, "flatten them");
    TRY(advance(cc)); TRY(advance(cc)); TRY(advance(cc)); TRY(advance(cc));   /* bp . wait_for ( */
    const uint8_t slot = cc->dls;
    TRY(emit_step(cc, sec, SQ_K_DEADLINE, 0, t.line, t.col, (uint8_t)(SQ_SF_WAIT | SQ_SF_FAULT | (slot << 4)), SQ_NONE, 0, NULL));
    const uint16_t drec = cc->last_rec, didx = (uint16_t)(cc->nsteps - 1u);
    const uint16_t head = cc->nsteps;
    cc->last_bi = 0xFF;
    uint16_t e;
    TRY(parse_cond(cc, &e, SQ_OP_NOT));
    if (cc->nsteps == head) return fail_tok(cc, SEQ_E_SYNTAX, &t, "a polled bp.wait_for needs a read in its condition", NULL, NULL,
                                            "bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=50 * ms)");
    TRY(emit_step(cc, sec, SQ_K_BRANCH, 0, t.line, t.col, 0, e, 0, NULL));
    const uint16_t br = cc->last_rec;
    uint16_t to = SQ_NONE, every = SQ_NONE;
    unsigned pos = 1;
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        char an[16] = "";
        seq_tok_t nx;
        if (cc->tok.k == TK_NAME && peek(cc, &nx) == 0 && nx.k == TK_OP && nx.op == LX_ASSIGN) {
            tok_text(cc, &cc->tok, an, sizeof(an));
            TRY(advance(cc)); TRY(advance(cc));
        } else if (pos == 1u) cat(an, sizeof(an), "timeout", NULL, NULL, NULL);
        else if (pos == 2u) cat(an, sizeof(an), "every", NULL, NULL, NULL);
        pos++;
        const seq_tok_t at = cc->tok;
        ety_t ty;
        uint16_t x;
        TRY(parse_expr(cc, &ty, &x));
        if (strcmp(an, "timeout") && strcmp(an, "every"))
            return fail_tok(cc, SEQ_E_BAD_ARG, &at, "a polled bp.wait_for takes timeout= and every=", NULL, NULL, "bp.wait_for(bp.gpio(6).read() == 1, timeout=10 * ms, every=10 * us)");
        if (!is_arith_ty(ty.ty) || ty.defer) return fail_tok(cc, SEQ_E_BAD_ARG, &at, an, " must be a time known before the run", NULL, "use units: ms, us");
        if (an[0] == 't') to = x; else every = x;
    }
    TRY(expect_op(cc, LX_RP, "`)` or `,`"));
    if (to == SQ_NONE) return fail_tok(cc, SEQ_E_BAD_ARG, &t, "a polled bp.wait_for needs timeout=", NULL, NULL, "bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=50 * ms)");
    if (every == SQ_NONE) {   /* ADC 100 us, the rest 10 us */
        const int adc = cc->last_bi < SEQ_NBUILTIN && !strncmp(k_seq_names[cc->last_bi].name, "adc", 3);
        uint16_t k;
        TRY(const_num(cc, adc ? 100e-6 : 10e-6, &k));
        uint8_t *r = rec_new(cc, SQ_REC_EXPR, 0, 4, &every);
        if (!r) return -1;
        r[4] = SQ_OP_K; r[5] = (uint8_t)k; r[6] = (uint8_t)(k >> 8);
    }
    TRY(emit_step(cc, sec, SQ_K_SLEEP, 0, t.line, t.col, SQ_SF_POLL, every, 0, NULL));
    TRY(emit_step(cc, sec, SQ_K_JUMP, head, t.line, t.col, SQ_SF_BACK, SQ_NONE, 0, NULL));
    set_id(cc, br, cc->nsteps);
    TRY(emit_step(cc, sec, SQ_K_DEADLINE_END, didx, t.line, t.col, (uint8_t)(slot << 4), SQ_NONE, 0, NULL));
    set_id(cc, drec, (uint16_t)(cc->nsteps - 1u));
    set_expr(cc, drec, to);
    cc->flowed = 1;
    return expect_nl(cc);
}

static int parse_stmt(cc_t *cc, uint8_t sec)
{
    const seq_tok_t t = cc->tok;
    cc->sec = sec;
    cc->hoist = 0;
    if (t.k == TK_INDENT) return fail_tok(cc, SEQ_E_SYNTAX, &t, "unexpected indent", NULL, NULL, "indent only after a line that ends with `:`");
    if (t.k == TK_STR) {              /* a string statement, like a docstring: nothing to do */
        uint16_t off;
        TRY(parse_string_literal(cc, &off));
        return expect_nl(cc);
    }
    if (t.k != TK_NAME) return syntax(cc, "a statement");
    TRY(check_unsup(cc));
    char name[SQ_NAME_MAX];
    tok_text(cc, &t, name, sizeof(name));

    if (is_kw(cc, &t, "if")) { cc->flowed = 1; TRY(prescan_block(cc)); return parse_if(cc, sec); }
    if (is_kw(cc, &t, "elif") || is_kw(cc, &t, "else"))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` without an `if` before it", "indent it under the same level as its if");
    if (is_kw(cc, &t, "for")) { cc->flowed = 1; TRY(prescan_block(cc)); return parse_for(cc, sec); }
    if (is_kw(cc, &t, "while")) { cc->flowed = 1; TRY(prescan_block(cc)); return parse_while(cc, sec); }
    if (is_kw(cc, &t, "break") || is_kw(cc, &t, "continue")) return parse_break(cc, sec, name[0] == 'c');
    if (is_kw(cc, &t, "with")) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_NAME && nx.len == 8 && !memcmp(cc->lx.src + nx.pos, "deadline", 8)) {
            if (sec != SQ_SEC_BODY) return fail_tok(cc, SEQ_E_SYNTAX, &t, "`with deadline` is for the timed body only", NULL, NULL, "move it into the try: block");
            cc->flowed = 1;
            TRY(prescan_block(cc));
            TRY(advance(cc)); TRY(advance(cc));
            return parse_deadline(cc, sec, &t);
        }
    }
    if (is_kw(cc, &t, "with") || is_kw(cc, &t, "try") || is_kw(cc, &t, "finally"))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is only allowed at the top of the function", "the layout is: with setup(): ... then try: ... finally: ...");
    if (is_kw(cc, &t, "pass")) { TRY(advance(cc)); return expect_nl(cc); }

    if (is_kw(cc, &t, "return")) {
        if (sec == SQ_SEC_SETUP) return fail_tok(cc, SEQ_E_SYNTAX, &t, "`return` is not allowed in setup()", NULL, NULL, "return from the body or from finally");
        TRY(advance(cc));
        uint16_t expr;
        if (cc->tok.k == TK_NL || cc->tok.k == TK_DEDENT || cc->tok.k == TK_EOF) {
            /* a bare return: nothing to return */
            TRY(emit_step(cc, sec, SQ_K_RETURN, 0, t.line, t.col, 0, SQ_NONE, 0, NULL));
        } else if (cc->tok.k == TK_NAME && !strcmp(cc->pod, (char[]){0}) ? 0 : (cc->tok.k == TK_NAME && is_kw(cc, &cc->tok, cc->pod))) {
            uint8_t li;
            TRY(parse_call(cc, sec, 1, &li));
            uint16_t off;
            uint8_t *r = rec_new(cc, SQ_REC_EXPR, SQ_EF_DEFER, 4, &off);
            if (!r) return -1;
            r[4] = SQ_OP_L; r[5] = li; r[6] = SQ_OP_END;
            TRY(emit_step(cc, sec, SQ_K_RETURN, 0, t.line, t.col, 0, off, 0, NULL));
        } else {
            TRY(parse_cond(cc, &expr, 0));
            TRY(emit_step(cc, sec, SQ_K_RETURN, 0, t.line, t.col, 0, expr, 0, NULL));
        }
        if (cc->tok.k != TK_NL && cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) return syntax(cc, "the end of the line");
        TRY(expect_nl(cc));
        if (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF)
            return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "`return` must be the last statement of its block", NULL, NULL, "move the code before the return, or put the return in an if");
        return 0;
    }

    if (!strcmp(name, "time")) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_DOT)
            return fail_tok(cc, SEQ_E_SYNTAX, &t, "time.sleep runs on the PC; use sleep(1 * ms) here", NULL, NULL, "sleep(...) waits on the pod, on the pod's clock");
    }

    /* sleep, at, check, fail */
    if (!sym_find(cc, name) && (!strcmp(name, "sleep") || !strcmp(name, "at") || !strcmp(name, "check") || !strcmp(name, "fail"))) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_LP) {
            TRY(advance(cc)); TRY(advance(cc));
            if (name[0] == 's' || name[0] == 'a') {
                if (sec == SQ_SEC_SETUP)
                    return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` has no effect in setup(): setup steps are not timed", "put timed steps in the body, after setup()");
                if (name[0] == 'a' && (cc->flowed || cc->lvl))
                    return fail_tok(cc, SEQ_E_NOT_YET, &t, "at() cannot follow or sit inside an if, for, while or deadline block yet", NULL, NULL,
                                    "use sleep() for the time after the block");
                ety_t ty;
                uint16_t e;
                const seq_tok_t at = cc->tok;
                TRY(parse_expr(cc, &ty, &e));
                if (!is_arith_ty(ty.ty)) return fail_tok(cc, SEQ_E_SYNTAX, &at, "`", name, "` takes a time in seconds, for example 5 * ms", "use units: s, ms, us, ns");
                if (ty.defer) return fail_tok(cc, SEQ_E_SYNTAX, &at, "`", name, "` needs a time that is known before the run", "a result read during the run cannot set a time yet");
                TRY(expect_op(cc, LX_RP, "`)`"));
                TRY(emit_step(cc, sec, name[0] == 's' ? SQ_K_SLEEP : SQ_K_AT, 0, t.line, t.col, 0, e, 0, NULL));
            } else if (name[0] == 'c') {
                uint16_t e, m = SQ_NONE;
                TRY(parse_cond(cc, &e, 0));
                if (is_op(cc, LX_COMMA)) { TRY(advance(cc)); TRY(parse_string_literal(cc, &m)); }
                else return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "check() needs a message: check(condition, \"what went wrong\")", NULL, NULL, "the message appears in the result and the fault report");
                if (is_op(cc, LX_COMMA)) TRY(advance(cc));
                TRY(expect_op(cc, LX_RP, "`)`"));
                TRY(emit_step(cc, sec, SQ_K_CHECK, m, t.line, t.col, 0, e, 0, NULL));
            } else {
                uint16_t m;
                TRY(parse_string_literal(cc, &m));
                TRY(expect_op(cc, LX_RP, "`)`"));
                TRY(emit_step(cc, sec, SQ_K_FAIL, m, t.line, t.col, 0, SQ_NONE, 0, NULL));
            }
            return expect_nl(cc);
        }
    }

    if (is_kw(cc, &t, cc->pod) && !sym_find(cc, name)) {
        seq_tok_t nx0;
        TRY(peek(cc, &nx0));
        if (nx0.k == TK_OP && nx0.op == LX_ASSIGN)
            return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is the pod and cannot be assigned to", "pick another name for the variable");
        if (is_poll_wait(cc)) return parse_poll_wait(cc, sec);
        TRY(parse_call(cc, sec, 0, NULL));
        return expect_nl(cc);
    }

    /* name = expression */
    {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_ASSIGN) {
            if (!strcmp(name, cc->pod))
                return fail_tok(cc, SEQ_E_SYNTAX, &t, "`", name, "` is the pod and cannot be assigned to", "pick another name for the variable");
            TRY(advance(cc)); TRY(advance(cc));
            uint8_t li;
            ety_t ty;
            uint16_t e = SQ_NONE;
            cc_sym_t *s0 = sym_find(cc, name);
            if (cc->tok.k == TK_NAME && is_kw(cc, &cc->tok, cc->pod) && !sym_find(cc, cc->pod)) {
                TRY(parse_call(cc, sec, 1, &li));
                ty.ty = SQ_TY_NUM; ty.defer = 1;
            } else {
                cc->hoist = 1;
                TRY(parse_expr(cc, &ty, &e));
                cc->hoist = 0;
            }
            /* a variable: assigned in a block, already one, or computed from one (its value at this point) */
            if (cc->lvl > 0u || (s0 && s0->is_param == 3) || (ty.defer & 2u)) {
                if (!is_arith_ty(ty.ty))
                    return fail_tok(cc, SEQ_E_NOT_YET, &t, "`", name, "` is assigned inside a block (or changes in one): only a number can be assigned there yet",
                                    "assign text, bytes and lists before the blocks, once");
                if (e == SQ_NONE) {   /* a read's result */
                    uint8_t *rr = rec_new(cc, SQ_REC_EXPR, SQ_EF_DEFER, 4, &e);
                    if (!rr) return -1;
                    rr[4] = SQ_OP_L; rr[5] = li; rr[6] = SQ_OP_END;
                }
                uint8_t slot = 0;
                TRY(var_slot(cc, &t, s0, &slot));
                TRY(emit_step(cc, sec, SQ_K_SET, slot, t.line, t.col, 0, e, 0, NULL));
                return bind_var(cc, &t, name, slot) || expect_nl(cc) ? -1 : 0;
            }
            if (e != SQ_NONE) TRY(new_local(cc, e, &li));
            TRY(bind_name(cc, &t, name, li, ty.ty, ty.defer));
            return expect_nl(cc);
        }
        if (nx.k == TK_OP && (nx.op == LX_OTHER || nx.op == LX_COLON))
            return fail_tok(cc, SEQ_E_SYNTAX, &t, "this statement is not supported in sequences", NULL, NULL, "use name = value, calls on bp, sleep(), at(), check() and fail()");
    }
    return fail_tok(cc, SEQ_E_SYNTAX, &t, "a statement must be a call on `", cc->pod, "`, sleep(), at(), check(), fail(), a return or an assignment",
                    "for example bp.gpio(\"WAKE\").high() or sleep(1 * ms)");
}

/* An indented block of statements after `:`. */
static int parse_suite(cc_t *cc, uint8_t sec)
{
    TRY(expect_op(cc, LX_COLON, "`:`"));
    if (cc->tok.k != TK_NL) return syntax(cc, "a new line after `:`");
    TRY(advance(cc));
    if (cc->tok.k != TK_INDENT) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "the block is empty", NULL, NULL, "indent the statements, or write `pass`");
    TRY(advance(cc));
    while (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) TRY(parse_stmt(cc, sec));
    if (cc->tok.k == TK_DEDENT) TRY(advance(cc));
    return 0;
}

static int skip_annotation(cc_t *cc)
{
    /* `: name` after a parameter, ignored */
    TRY(advance(cc));
    if (cc->tok.k != TK_NAME) return syntax(cc, "a type name");
    TRY(advance(cc));
    while (is_op(cc, LX_DOT)) { TRY(advance(cc)); if (cc->tok.k != TK_NAME) return syntax(cc, "a name"); TRY(advance(cc)); }
    return 0;
}

static int parse_function(cc_t *cc)
{
    /* blank lines and decorators */
    while (cc->tok.k == TK_NL) TRY(advance(cc));
    while (is_op(cc, LX_AT)) {
        while (cc->tok.k != TK_NL && cc->tok.k != TK_EOF) TRY(advance(cc));
        while (cc->tok.k == TK_NL) TRY(advance(cc));
    }
    if (cc->tok.k == TK_EOF) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "there is no function", NULL, NULL, "write one function: def name(bp, ...):");
    if (!is_kw(cc, &cc->tok, "def")) {
        if (find_unsup(cc, &cc->tok)) return check_unsup(cc);
        return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "a sequence is one function; expected `def`", NULL, NULL, "write def name(bp, ...): and indent the steps under it");
    }
    TRY(advance(cc));
    if (cc->tok.k != TK_NAME) return syntax(cc, "the function's name");
    char fname[SQ_NAME_MAX];
    tok_text(cc, &cc->tok, fname, sizeof(fname));
    TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    /* parameters: the first is the pod */
    if (cc->tok.k != TK_NAME) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "the first parameter must be the pod, for example `bp`", NULL, NULL, "write def name(bp, ...):");
    tok_text(cc, &cc->tok, cc->pod, sizeof(cc->pod));
    TRY(advance(cc));
    if (is_op(cc, LX_COLON)) TRY(skip_annotation(cc));
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        if (is_op(cc, LX_STAR) || is_op(cc, LX_POW))
            return fail_tok(cc, SEQ_E_NOT_YET, &cc->tok, "*args and **kwargs are not supported in sequences yet", NULL, NULL, "list the parameters by name");
        if (cc->tok.k != TK_NAME) return syntax(cc, "a parameter name");
        const seq_tok_t pt = cc->tok;
        char pn[SQ_NAME_MAX];
        tok_text(cc, &pt, pn, sizeof(pn));
        if (cc->nparams >= SQ_PARAMS_MAX) return fail_tok(cc, SEQ_E_TOO_MANY_STEPS, &pt, "too many parameters (at most 16)", NULL, NULL, "pass a list instead");
        if (sym_find(cc, pn) || !strcmp(pn, cc->pod)) return fail_tok(cc, SEQ_E_SYNTAX, &pt, "the parameter `", pn, "` is declared twice", NULL);
        TRY(advance(cc));
        if (is_op(cc, LX_COLON)) TRY(skip_annotation(cc));
        uint16_t dflt = SQ_NONE;
        uint8_t pty = SQ_TY_ANY;
        if (is_op(cc, LX_ASSIGN)) {
            TRY(advance(cc));
            ety_t ty;
            seq_val_t v;
            TRY(parse_const(cc, &ty, &v));
            TRY(const_val(cc, &v, &dflt));
            pty = v.t;
        }
        uint16_t name_off, rec_off;
        TRY(const_str(cc, (const uint8_t *)pn, strlen(pn), &name_off));
        uint8_t *r = rec_new(cc, SQ_REC_PARAM, pty, 4, &rec_off);
        if (!r) return -1;
        r[4] = (uint8_t)name_off; r[5] = (uint8_t)(name_off >> 8);
        r[6] = (uint8_t)dflt; r[7] = (uint8_t)(dflt >> 8);
        cc_sym_t *s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), pn, NULL, NULL, NULL);
        s->is_param = 1; s->idx = cc->nparams++; s->ty = pty;
    }
    TRY(expect_op(cc, LX_RP, "`)`"));
    if (is_op(cc, LX_ARROW)) { TRY(advance(cc)); if (cc->tok.k != TK_NAME) return syntax(cc, "a type name"); TRY(advance(cc)); }
    TRY(expect_op(cc, LX_COLON, "`:`"));
    if (cc->tok.k != TK_NL) return syntax(cc, "a new line after `:`");
    TRY(advance(cc));
    if (cc->tok.k != TK_INDENT) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "the function is empty", NULL, NULL, "indent the steps, or write `pass`");
    TRY(advance(cc));

    uint16_t name_off;
    TRY(const_str(cc, (const uint8_t *)fname, strlen(fname), &name_off));
    cc->out[14] = (uint8_t)name_off; cc->out[15] = (uint8_t)(name_off >> 8);

    /* docstring */
    if (cc->tok.k == TK_STR) { uint16_t off; TRY(parse_string_literal(cc, &off)); TRY(expect_nl(cc)); }
    /* with setup(): (with deadline() is a body statement) */
    seq_tok_t wn = { 0 };
    if (is_kw(cc, &cc->tok, "with")) TRY(peek(cc, &wn));
    if (is_kw(cc, &cc->tok, "with") && !(wn.k == TK_NAME && wn.len == 8 && !memcmp(cc->lx.src + wn.pos, "deadline", 8))) {
        TRY(advance(cc));
        if (!is_kw(cc, &cc->tok, "setup")) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "only `with setup():` is supported", NULL, NULL, "write with setup(): for the untimed part");
        TRY(advance(cc));
        TRY(expect_op(cc, LX_LP, "`(`"));
        TRY(expect_op(cc, LX_RP, "`)`"));
        TRY(parse_suite(cc, SQ_SEC_SETUP));
    }
    if (is_kw(cc, &cc->tok, "try")) {
        TRY(advance(cc));
        TRY(parse_suite(cc, SQ_SEC_BODY));
        if (is_kw(cc, &cc->tok, "except")) return check_unsup(cc);
        if (!is_kw(cc, &cc->tok, "finally")) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "`try:` needs a `finally:` block", NULL, NULL, "the finally block always runs on the pod, also after a failure");
        TRY(advance(cc));
        TRY(parse_suite(cc, SQ_SEC_FINALLY));
        if (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF)
            return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "nothing may follow the finally block", NULL, NULL, "put the code in the try block or before it");
    } else {
        while (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) TRY(parse_stmt(cc, SQ_SEC_BODY));
    }
    if (cc->tok.k == TK_DEDENT) TRY(advance(cc));
    while (cc->tok.k == TK_NL) TRY(advance(cc));
    if (cc->tok.k != TK_EOF) return fail_tok(cc, SEQ_E_SYNTAX, &cc->tok, "only one function per sequence", NULL, NULL, "remove the code after the function");
    return 0;
}

int seq_compile(void *work, size_t work_cap, const char *src, size_t len, int32_t line_offset,
                uint8_t *out, size_t out_cap, size_t *out_len, seq_err_t *err)
{
    memset(err, 0, sizeof(*err));
    err->step = -1;
    if (!work || work_cap < sizeof(cc_t) || (uintptr_t)work % 8u) { cat(err->msg, SEQ_MSG_MAX, "internal error: no compiler memory", NULL, NULL, NULL); err->code = SEQ_E_SYNTAX; return err->code; }
    cc_t *cc = (cc_t *)work;
    memset(cc, 0, sizeof(*cc));
    cc->err = err;
    cc->line_offset = line_offset;
    cc->out = out;
    cc->cap = out_cap < SQ_PROG_MAX ? (uint32_t)out_cap : SQ_PROG_MAX;
    if (len > SQ_SRC_MAX) {
        err->code = SEQ_E_TOO_MANY_STEPS;
        err->line = 1;
        cat(err->msg, SEQ_MSG_MAX, "the source is too long: at most 16 KB", NULL, NULL, NULL);
        cat(err->fix, SEQ_FIX_MAX, "split the sequence into shorter ones", NULL, NULL, NULL);
        return err->code;
    }
    if (cc->cap < SQ_HDR_SIZE) { err->code = SEQ_E_TOO_MANY_STEPS; cat(err->msg, SEQ_MSG_MAX, "no room for a program", NULL, NULL, NULL); return err->code; }
    memset(out, 0, SQ_HDR_SIZE);
    out[0] = 'S'; out[1] = 'Q'; out[2] = SQ_VERSION;
    {
        const uint32_t h = SEQ_TABLE_HASH;
        out[4] = (uint8_t)h; out[5] = (uint8_t)(h >> 8); out[6] = (uint8_t)(h >> 16); out[7] = (uint8_t)(h >> 24);
    }
    cc->len = SQ_HDR_SIZE;
    seq_lex_init(&cc->lx, src, len);
    if (advance(cc) == 0) (void)parse_function(cc);
    if (err->code == 0) {
        out[8] = (uint8_t)cc->len; out[9] = (uint8_t)(cc->len >> 8);
        out[10] = (uint8_t)cc->nsteps; out[11] = (uint8_t)(cc->nsteps >> 8);
        out[12] = cc->nparams; out[13] = cc->nlocals;
        *out_len = cc->len;
        return SEQ_OK;
    }
    *out_len = 0;
    return err->code;
}
