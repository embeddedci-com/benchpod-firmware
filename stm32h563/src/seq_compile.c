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

#include <stdint.h>
#include <string.h>

#define CC_SYMS   40u
#define CC_EX     384u
#define CC_TMP    512u
#define CC_ARGS   12u
#define CC_DEPTH  14u        /* operand stack depth the evaluator accepts is 16 */
/* The compiler recurses on the pod's hw worker stack (12 KB). Every recursion is bounded; the frames are those
   -fstack-usage gives for the release build (build/seq_compile.su, arm-none-eabi-gcc -Os, 2026-12-11):
   - above seq_compile: the worker, the command layer, op_compile and the XIP call, about 3.5 KB;
   - seq_compile 48, parse_function 192, parse_suite 16;
   - blocks and calls, at most CC_BLOCKS inside each other: a for, if or while level is parse_stmt 200 (the for's
     header is in for_head, off the recursion) + parse_if or parse_while 88 to 112 + parse_block 24; a deadline 328;
     a call (at most 3) parse_stmt + call_stmt 32 + inline_call 120 + parse_suite 16, 368. The deepest: 3 calls and
     2 while loops, 1.78 KB;
   - the innermost statement: parse_stmt and parse_call 392 (or aug_expr 200, n += 1), then for a stimulus parse_stimulus 176 and parse_seg
     240 a level (seg_repeat nests at most 4 deep: 5 levels, 1.2 KB);
   - an expression: nest_in counts its frames in units of 28 bytes, at most CC_NEST units (1344 bytes): parse_bin 80
     (CC_W_BIN), parse_unary with the atom inlined 40 (CC_W_ATOM, also for a sign and for **), parse_fn 80 (abs, min,
     max, round), parse_list 120, a comparison 216 (cmp_chain, CC_W_CMP: it keeps the lexer position of a chained
     comparison's middle operand), and a read hoisted out of the expression with its call, 528 (parse_hoist,
     parse_call, parse_expr_post). Eight brackets inside each other fit;
   - at the bottom, constant folding (fold_range, the evaluator, sd_pow: about 750 bytes).
   Worst case: 3.5 + 0.26 + 1.78 + 0.2 + 0.57 + 1.2 + 1.34 + 0.75 = 9.6 KB of 12 KB. A changed frame wants these
   numbers measured again. */
#define CC_NEST    48u
#define CC_W_BIN    3u
#define CC_W_ATOM   2u
#define CC_W_FN     3u
#define CC_W_LIST   6u
#define CC_W_HOIST 19u
#define CC_W_CMP    8u   /* cmp_chain, 216 bytes: a comparison and those chained after it */
#define CC_BLOCKS   5u

/* is_param: 0 a local, 1 a parameter, 2 a for loop's variable (idx = its slot), 3 a variable (SET; idx = its slot). lvl: the block depth it was bound at;
   loops: the loops around it then; gone: bound in a block that has ended (its value after it depends on the path); pl: the
   places parsed later (monitors, safe_state, fault sets) saved before it was last bound (cc_t.npl then). */
typedef struct { char name[SQ_NAME_MAX]; uint8_t is_param, idx, ty, defer, lvl, loops, gone, pl; } cc_sym_t;
/* A loop or deadline block being compiled: break/continue patch lists (JUMP record offsets). */
#define CC_FLOW   8u
#define CC_PATCH  12u
enum { CF_FOR = 1, CF_WHILE, CF_DEADLINE };
typedef struct { uint8_t kind, slot; uint16_t head; uint8_t nbrk, ncont; uint16_t brk[CC_PATCH], cont[CC_PATCH]; } cc_flow_t;
typedef struct { char name[24]; uint16_t expr; uint8_t ty, defer, edge; uint16_t line, col; } cc_arg_t;
/* Functions at the top level of the source (version 4.1, B1): the last is the sequence, the others are inlined where
   it (or another of them) calls them. def: the offset of its `def` (column 1, so the lexer restarts there), name and pod:
   the offsets of its name and its first parameter. */
#define CC_FUNCS  8u
#define CC_INL    3u         /* calls inside each other (each is stack on the pod, like a block: see CC_BLOCKS) */
typedef struct { uint16_t def, line, name, pod; uint8_t nlen, plen; } cc_fn_t;
/* A call's argument, bound before the jump into the function: a local (idx), or a variable's slot (idx | CC_IA_VAR) when
   its value can change (a variable, a loop's variable); kpos/klen: its keyword (klen 0: positional). */
#define CC_IA_VAR 0x80u
typedef struct { uint16_t kpos; uint8_t klen, idx, ty, defer; } cc_iarg_t;
/* An expression's type. bo: its value is 0 or 1 (a comparison, `not`, True/False, `and`/`or` of those), as
   Python's bool. lg: an `and` (1) or `or` (2) at lgl:lgc whose Python value would be one of its operands, not
   True/False: only its truth may be used. mf: it may fail on the pod (a division by a value that is not a constant;
   a bit operator, a shift, ~ or a power that is not whole on a value read during the run). */
typedef struct { uint8_t ty, defer, bo, lg, mf; uint16_t lgl, lgc; } ety_t;
/* A place in the source: the lexer and the tokens it had read (a block parsed later: safe_state, a monitor's condition). */
typedef struct { seq_lex_t lx; seq_tok_t tok, nxt; uint8_t have; } cc_pos_t;
/* The timed sections: the body and the tasks' ranges. */
#define CC_TIMED(sec) ((sec) == SQ_SEC_BODY || (sec) == SQ_SEC_TASK)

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
    uint8_t    lchain[SQ_LOCALS_MAX];   /* each local's chain: 1 + the longest of the locals its expression reads */
    uint8_t    lvtop[SQ_LOCALS_MAX];    /* each local's variables: 1 + the highest slot it reads (through its locals too) */
    cc_sym_t   syms[CC_SYMS];
    uint8_t    nsyms;
    char       pod[SQ_NAME_MAX];
    uint8_t    ex[CC_EX];
    uint16_t   exn;
    uint8_t    sp, nest;
    uint8_t    nest_base;       /* where an expression's nesting count starts: 0, or the level of the hoisted read it is an argument of */
    uint8_t    tmp[CC_TMP];
    uint8_t    ex_save[CC_EX];  /* the expression around a hoisted read (one at a time: no read inside a read's arguments) */
    double     list_vals[64];   /* the list literal being parsed (one at a time: a list in a list is refused) */
    uint8_t    in_list;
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
    /* version 3: safe_state and monitors are parsed where they are written but emitted after the body (program order:
       setup, body, the monitors' reads, safe_state, finally), from their saved places */
    cc_pos_t   safe_at;         /* with safe_state(): at its `:` */
    cc_pos_t   chain_at;        /* a chained comparison's operator while its middle operand compiles again (cmp_chain) */
    uint8_t    has_safe, safe_nsyms, nsafe;
    /* those places in the order written (0, 1, ...): a name bound again after its place (sym pl above the place's number)
       is refused in it, it would take the later value; cur_pl: the place being parsed (0xFF none) */
    uint8_t    npl, cur_pl, safe_pl, mon_pl[SQ_MON_MAX], fs_pl[SQ_FSET_MAX];
    cc_pos_t   mon_at[SQ_MON_MAX];   /* each monitor's condition */
    uint16_t   mon_rec[SQ_MON_MAX];  /* its MON record */
    uint8_t    nmon, mon_depth;
    uint8_t    body_steps;      /* a body step other than MON was emitted: monitor() statements come first */
    /* tasks (5b): parsed after the body, from their saved places, with the names as they were there */
    cc_pos_t   task_at[SQ_TASK_MAX];
    uint16_t   task_rec[SQ_TASK_MAX];
    uint16_t   task_line[SQ_TASK_MAX], task_col[SQ_TASK_MAX];
    uint8_t    ntask, task_nsyms[SQ_TASK_MAX];
    uint8_t    task_sym[SQ_TASK_MAX][CC_SYMS][5];   /* is_param, idx, ty, defer, gone of each name */
    /* fault sets (version 4): declared before the body, their blocks parsed after safe_state from their saved places */
    cc_pos_t   fs_at[SQ_FSET_MAX];
    char       fs_name[SQ_FSET_MAX][SQ_FSET_NAME + 1u];
    uint16_t   fs_name_off[SQ_FSET_MAX], fs_line[SQ_FSET_MAX];
    uint16_t   fs_rec[SQ_FSET_ACTS];   /* the set being parsed: its actions' records (their restores follow) */
    uint8_t    nfs, fs_nsyms[SQ_FSET_MAX], fs_n, fs_all, fs_in;
    uint16_t   fs_dur[SQ_FSET_MAX];    /* duration= (an expression, SQ_NONE none) */
    uint16_t   fs_epin[SQ_FSET_MAX][2];   /* when= and until= on an edge: the pin (an expression, SQ_NONE none) */
    uint8_t    fs_eflags[SQ_FSET_MAX];    /* their edges (FSET flags) */
    /* the sets' when= and until= monitors: their MON steps go first in the body */
    uint8_t    fsm_n, fsm_k[SQ_MON_MAX], fsm_flags[SQ_MON_MAX];
    uint16_t   fsm_args[SQ_MON_MAX][3], fsm_line[SQ_MON_MAX], fsm_col[SQ_MON_MAX];
    /* stimuli (version 5): their targets (STR records); a stimulus's entries wait at the end of the output (sg) until
       its SEGS record is written */
    uint16_t   stim_tgt[SQ_STIM_MAX];
    uint8_t    nstim, sg_n, stim_dac;   /* stim_dac: a stimulus on a DAC output was compiled (one per program) */
    uint8_t    ncap;                    /* bp.capture steps (one per program) */
    uint8_t    nprint;                  /* print() steps were compiled (format 7) */
    uint8_t   *sg;
    /* functions (B1): the table, the one being parsed, the ones on the call stack (bits) and the ones called */
    cc_fn_t    fn[CC_FUNCS];
    uint8_t    nfn, cur_fn, fn_act, fn_used;
    uint8_t    inl;             /* calls being inlined (0: the sequence's own body) */
    uint8_t    inl_lvl, inl_fl; /* the block depth and the flow stack where the innermost call's body starts */
    uint8_t    sym_base;        /* names before it are the callers': hidden in a called function */
    uint16_t   iret;            /* the innermost call's return value (an EXPR record), SQ_NONE none */
    ety_t      irty;
    cc_iarg_t  iarg[SQ_PARAMS_MAX];
    cc_pos_t   ret_at[CC_INL];  /* where each call goes on after the called body */
} cc_t;

_Static_assert(sizeof(cc_t) <= SEQ_CC_WORK, "SEQ_CC_WORK is too small for the compiler state");

/* Off the recursion: a helper inlined into a recursive parser function would add its locals to every level. */
#if defined(__GNUC__)
#define CC_NOINLINE __attribute__((noinline))
#else
#define CC_NOINLINE
#endif

#define TRY(x) do { if ((x) != 0) return -1; } while (0)

/* ---- errors ---- */

/* F("text"): a refusal's text. In the pod's compiler image it lives in the slot's strings part (W25Q only,
   never loaded into RAM: seq_far_copy reads it at the refusal), elsewhere it is the literal. */
#if defined(SEQ_FAR_STR)
#define F(s) ({ static const char f_[] __attribute__((section(".xip_seqs.str"))) = s; (const char *)f_; })
size_t seq_far_copy(char *dst, size_t cap, const char *p);   /* seq_port.c, internal flash: SIZE_MAX when p is not far */
#else
#define F(s) (s)
#endif

static void cat(char *dst, size_t cap, const char *a, const char *b, const char *c, const char *d)
{
    const char *p[4] = { a, b, c, d };
    size_t n = 0;
    for (int i = 0; i < 4; i++) {
        if (!p[i]) continue;
#if defined(SEQ_FAR_STR)
        const size_t fl = seq_far_copy(dst + n, cap - n, p[i]);
        if (fl != SIZE_MAX) { n += fl; continue; }
#endif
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

/* fail_tok with one message part (most refusals): fewer arguments at each of its many call sites. */
CC_NOINLINE static int fail_m(cc_t *cc, int code, const seq_tok_t *t, const char *m, const char *fix)
{
    return fail_tok(cc, code, t, m, NULL, NULL, fix);
}

/* fail_m for a syntax error (the most common): all four arguments in registers. */
CC_NOINLINE static int fail_s(cc_t *cc, const seq_tok_t *t, const char *m, const char *fix)
{
    return fail_m(cc, SEQ_E_SYNTAX, t, m, fix);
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
    return fail4(cc, SEQ_E_SYNTAX, cc->lx.err_line, cc->lx.err_col, cc->lx.err ? cc->lx.err : F("syntax error"), NULL, NULL,
                 F("check the line for a typo"));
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
    char m[SEQ_MSG_MAX];
    cat(m, sizeof(m), "expected ", what, ", found ", t);
    return fail_s(cc, &cc->tok, m, is_kw(cc, &cc->tok, "if") ? F("use an if/else statement") : F("check the line for a typo or a missing bracket"));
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
    return fail_m(cc, SEQ_E_TOO_MANY_STEPS, t, F("the sequence is too large: a program is at most 16 KB"),
                    F("split it into shorter sequences, or use fewer, simpler steps"));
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

/* Python keywords a later release may add. */
static const char *const k_unsup[] = { "import", "from", "class", "lambda", "def", "except", "raise", "del", "global",
                                       "nonlocal", "yield", "await", "async" };

/* The fix for a keyword that a later release adds. */
static const char *unsup_fix(const char *kw)
{
    if (!strcmp(kw, "def")) return "define it at the top level, before the sequence, and call it: name(bp, ...)";
    return "a sequence is one function of calls on `bp`, sleep(), at(), check(), fail(), assignments, if, for and while";
}

static const char *find_unsup(const cc_t *cc, const seq_tok_t *t)
{
    if (t->k != TK_NAME) return NULL;
    for (size_t i = 0; i < sizeof(k_unsup) / sizeof(k_unsup[0]); i++) if (is_kw(cc, t, k_unsup[i])) return k_unsup[i];
    return NULL;
}

static int check_unsup(cc_t *cc)
{
    const char *u = find_unsup(cc, &cc->tok);
    if (!u) return 0;
    return fail_tok(cc, SEQ_E_NOT_YET, &cc->tok, F("`"), u, strcmp(u, "def") ? F("` is not supported in sequences yet") : F("` inside a sequence is not supported yet"),
                    unsup_fix(u));
}

/* ---- symbols ---- */

static cc_sym_t *sym_find(cc_t *cc, const char *name)
{
    for (int i = (int)cc->nsyms - 1; i >= (int)cc->sym_base; i--) if (!strcmp(cc->syms[i].name, name)) return &cc->syms[i];
    return NULL;
}

/* ---- expressions ---- */

static int ex_put(cc_t *cc, const seq_tok_t *t, unsigned n, const uint8_t *b)
{
    if (cc->exn + n > CC_EX) return fail_s(cc, t, F("the expression is too long"), F("split it into several assignments"));
    memcpy(cc->ex + cc->exn, b, n);
    cc->exn = (uint16_t)(cc->exn + n);
    return 0;
}

static int ex_op(cc_t *cc, const seq_tok_t *t, uint8_t op) { return ex_put(cc, t, 1, &op); }

static int ex_push(cc_t *cc, const seq_tok_t *t)
{
    if (++cc->sp > CC_DEPTH) return fail_s(cc, t, F("the expression is too complex"), F("split it into several assignments"));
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
static int parse_capture(cc_t *cc, uint8_t sec, const seq_tok_t *t);
static int stim_ref(cc_t *cc, unsigned *k);
static int fn_find(cc_t *cc, const seq_tok_t *t);
static int fs_ref(cc_t *cc, unsigned *k);

static int is_arith_ty(uint8_t ty) { return ty == SQ_TY_NUM || ty == SQ_TY_ANY; }

/* An `and`/`or` whose value (not only its truth) is used: Python gives one of its operands, sequences give 0 or 1. */
static int no_lg(cc_t *cc, const ety_t *a)
{
    if (!a->lg) return 0;
    return fail4(cc, SEQ_E_NOT_YET, a->lgl, a->lgc, a->lg == 1 ? F("the value of `and` is used here: ") : F("the value of `or` is used here: "),
                 F("in Python it is one of its operands, in sequences only True or False"), NULL,
                 F("use it only as a condition (if, while, check, not), or pick the value with an if statement"));
}

static int need_num(cc_t *cc, const seq_tok_t *t, ety_t a)
{
    TRY(no_lg(cc, &a));
    if (is_arith_ty(a.ty)) return 0;
    return fail_tok(cc, SEQ_E_SYNTAX, t, F("a number is needed here, not "), a.ty == SQ_TY_STR ? F("text") : a.ty == SQ_TY_BYTES ? F("bytes") : F("a list"), NULL,
                    F("text, bytes and lists can be passed to a command but not used in arithmetic"));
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
    seq_env_t env = { cc->out, NULL, cc->local_expr, cc->nlocals, NULL, NULL, NULL, NULL, 0 };   /* a local known before the run folds too */
    char e[64];
    int rc = seq_eval(&env, off, out, e, sizeof(e));
    /* the value may point into the record we are about to drop: only NUM is safe, others point at
       constants that were emitted before it */
    cc->len = saved;
    if (rc != SEQ_EV_OK)
        return fail_tok(cc, SEQ_E_SYNTAX, t, rc == SEQ_EV_DEFER ? F("this value is not known before the run") : F("this must be a constant: "),
                        rc == SEQ_EV_DEFER ? NULL : e, NULL, F("use numbers, strings and units here, not parameters or results"));
    return 0;
}

/* ---- the expression parser ----
   It recurses (a bracket is an expression inside an expression), on the hw worker's stack on the pod. Its frames
   stay small: parse_bin climbs the binary precedences with one frame per pending operator, and what needs more
   locals (names, calls, lists, strings) sits in helpers off the bracket path. Every recursive call adds its frames'
   weight to cc->nest (nest_in), bounded by CC_NEST: the same limit on the pod and in the WASM (the numbers: CC_NEST). */

static int nest_in(cc_t *cc, unsigned w)
{
    cc->nest = (uint8_t)(cc->nest + w);
    if (cc->nest > CC_NEST)
        return fail_s(cc, &cc->tok, F("the expression nests too deeply for the pod"),
                        F("split it into several assignments, with fewer brackets inside each other"));
    return 0;
}

/* Error locations travel as line and column (not a 32-byte token copy in every frame). */
CC_NOINLINE static int op_at(cc_t *cc, uint16_t line, uint16_t col, uint8_t op)
{
    seq_tok_t t = { 0 };
    t.line = line; t.col = col;
    return ex_op(cc, &t, op);
}

CC_NOINLINE static int num_at(cc_t *cc, uint16_t line, uint16_t col, const ety_t *a)
{
    seq_tok_t t = { 0 };
    t.line = line; t.col = col;
    return need_num(cc, &t, *a);
}

/* cc->ex[base..exn) is one constant other than 0 (a divisor that cannot be 0); whole: a whole number (an exponent). */
CC_NOINLINE static int nonzero_k(const cc_t *cc, uint16_t base, int whole)
{
    if (cc->exn != base + 3u || cc->ex[base] != SQ_OP_K) return 0;
    seq_val_t v;
    seq_const_val(cc->out, (uint16_t)(cc->ex[base + 1] | cc->ex[base + 2] << 8), &v);
    return v.t == SQ_TY_NUM && (whole ? v.num > -1e9 && v.num < 1e9 && v.num == (double)(int32_t)v.num : v.num != 0.0);
}

/* The binary operators by precedence, Python's order (low to high); `not` (P_NOT) is a prefix between them. */
enum { P_OR = 1, P_AND, P_NOT, P_CMP, P_BOR, P_BXOR, P_BAND, P_SHIFT, P_ADD, P_MUL };

CC_NOINLINE static unsigned bin_op(const cc_t *cc, uint8_t *op)
{
    const seq_tok_t *t = &cc->tok;
    if (t->k == TK_NAME) {
        if (is_kw(cc, t, "or")) { *op = SQ_OP_OR; return P_OR; }
        if (is_kw(cc, t, "and")) { *op = SQ_OP_AND; return P_AND; }
        return 0;
    }
    if (t->k != TK_OP) return 0;
    switch (t->op) {
    case LX_EQ: *op = SQ_OP_EQ; return P_CMP;
    case LX_NE: *op = SQ_OP_NE; return P_CMP;
    case LX_LT: *op = SQ_OP_LT; return P_CMP;
    case LX_LE: *op = SQ_OP_LE; return P_CMP;
    case LX_GT: *op = SQ_OP_GT; return P_CMP;
    case LX_GE: *op = SQ_OP_GE; return P_CMP;
    case LX_PIPE: *op = SQ_OP_BOR; return P_BOR;
    case LX_CARET: *op = SQ_OP_BXOR; return P_BXOR;
    case LX_AMP: *op = SQ_OP_BAND; return P_BAND;
    case LX_SHL: *op = SQ_OP_SHL; return P_SHIFT;
    case LX_SHR: *op = SQ_OP_SHR; return P_SHIFT;
    case LX_PLUS: *op = SQ_OP_ADD; return P_ADD;
    case LX_MINUS: *op = SQ_OP_SUB; return P_ADD;
    case LX_STAR: *op = SQ_OP_MUL; return P_MUL;
    case LX_SLASH: *op = SQ_OP_DIV; return P_MUL;
    case LX_DSLASH: *op = SQ_OP_FDIV; return P_MUL;
    case LX_PERCENT: *op = SQ_OP_MOD; return P_MUL;
    default: return 0;
    }
}

/* An operand of a binary operator other than and/or: a number (== and != also take text and bytes), and not the
   value of an `and`/`or`. */
CC_NOINLINE static int operand_ok(cc_t *cc, uint16_t line, uint16_t col, const ety_t *a, uint8_t op)
{
    if (op == SQ_OP_EQ || op == SQ_OP_NE) return no_lg(cc, a);
    return num_at(cc, line, col, a);
}

/* `a and b` / `a or b` on the pod: both sides are evaluated (no short circuit), and the value is 0 or 1. The right
   side must not be able to fail where Python would not evaluate it (`n != 0 and 10 / n > 1`). */
CC_NOINLINE static int eager_ok(cc_t *cc, uint16_t line, uint16_t col, const ety_t *r, uint8_t op)
{
    if (!r->mf) return 0;
    return fail4(cc, SEQ_E_NOT_YET, line, col, op == SQ_OP_AND ? F("the right side of `and`") : F("the right side of `or`"),
                 F(" is evaluated even when the left side decides (no short circuit), and a division, bit operator or ** there can fail"),
                 NULL, F("test it first with an if: if n != 0: check(10 / n > 1, \"...\")"));
}

/* The type of `a and b` / `a or b`, in *a. Python gives one of the operands; ours is 0 or 1. They agree when `a and b`
   has b in 0/1 and a number a (a falsy number is 0), and when `a or b` has both in 0/1. Otherwise only its truth may
   be used (lg, with the place of the operator for the error). */
CC_NOINLINE static void logic(ety_t *a, const ety_t *r, uint16_t line, uint16_t col, uint8_t op)
{
    const uint8_t bo = op == SQ_OP_AND ? (uint8_t)(r->bo && is_arith_ty(a->ty)) : (uint8_t)(a->bo && r->bo);
    a->ty = SQ_TY_NUM; a->defer |= r->defer; a->mf |= r->mf;
    a->bo = bo;
    a->lg = bo ? 0u : op == SQ_OP_AND ? 1u : 2u;
    a->lgl = line; a->lgc = col;
}

static int parse_unary(cc_t *cc, ety_t *ty);

static void pos_save(const cc_t *cc, cc_pos_t *p) { p->lx = cc->lx; p->tok = cc->tok; p->nxt = cc->nxt; p->have = cc->have_nxt; }
static void pos_load(cc_t *cc, const cc_pos_t *p) { cc->lx = p->lx; cc->tok = p->tok; cc->nxt = p->nxt; cc->have_nxt = p->have; }

static int parse_bin(cc_t *cc, ety_t *ty, unsigned minp);

/* A comparison and the ones chained after it: a < b < c is a < b and b < c (both sides evaluated). The middle
   operand is compiled twice, so it must be a name, a number or an attribute, without a call or brackets (a read
   would run twice). Off parse_bin: its lexer copies take stack only while a comparison is parsed (CC_W_CMP). */
CC_NOINLINE static int cmp_chain(cc_t *cc, ety_t *ty, uint8_t op, uint16_t l, uint16_t c)
{
    TRY(nest_in(cc, CC_W_CMP));
    cc_pos_t mid;
    ety_t lt = *ty;
    for (unsigned n = 0;; n++) {
        TRY(operand_ok(cc, l, c, &lt, op));
        TRY(advance(cc));
        ety_t r;
        pos_save(cc, &mid);
        TRY(parse_bin(cc, &r, P_CMP + 1u));
        TRY(operand_ok(cc, l, c, &r, op));
        TRY(op_at(cc, l, c, op));
        cc->sp--;
        if (n) { TRY(op_at(cc, l, c, SQ_OP_AND)); cc->sp--; }   /* the earlier comparison and this one */
        ty->defer |= lt.defer | r.defer; ty->mf |= lt.mf | r.mf;
        uint8_t op2 = 0;
        if (bin_op(cc, &op2) != P_CMP) break;
        const char *ms = cc->lx.src + mid.tok.pos, *me = cc->lx.src + cc->tok.pos;
        if (memchr(ms, '(', (size_t)(me - ms)) || memchr(ms, '[', (size_t)(me - ms)))
            return fail4(cc, SEQ_E_SYNTAX, mid.tok.line, mid.tok.col, F("a chained comparison needs a name or a number in the middle"), NULL, NULL,
                         F("assign the value to a variable first, then compare it"));
        op = op2; l = cc->tok.line; c = cc->tok.col;
        pos_save(cc, &cc->chain_at);   /* one at a time: the middle holds no brackets, so no chain */
        pos_load(cc, &mid);
        TRY(parse_bin(cc, &lt, P_CMP + 1u));   /* the middle again, the left side of the next comparison */
        pos_load(cc, &cc->chain_at);
    }
    ty->ty = SQ_TY_NUM; ty->bo = 1; ty->lg = 0;
    cc->nest = (uint8_t)(cc->nest - CC_W_CMP);
    return 0;
}

/* Operators of precedence minp and higher, with `not` when minp allows it (Python's not_test). */
static int parse_bin(cc_t *cc, ety_t *ty, unsigned minp)
{
    TRY(nest_in(cc, CC_W_BIN));
    if (minp <= P_NOT && is_kw(cc, &cc->tok, "not")) {
        const uint16_t l = cc->tok.line, c = cc->tok.col;
        TRY(advance(cc));
        TRY(parse_bin(cc, ty, P_NOT));
        TRY(op_at(cc, l, c, SQ_OP_NOT));
        ty->ty = SQ_TY_NUM; ty->bo = 1; ty->lg = 0;   /* only its operand's truth is used */
    } else {
        TRY(parse_unary(cc, ty));
    }
    for (;;) {
        uint8_t op = 0;
        const unsigned p = bin_op(cc, &op);
        if (p == 0u || p < minp) break;
        const uint16_t l = cc->tok.line, c = cc->tok.col;
        if (p == P_CMP) { TRY(cmp_chain(cc, ty, op, l, c)); continue; }
        if (p > P_AND) TRY(operand_ok(cc, l, c, ty, op));
        TRY(advance(cc));
        const uint16_t rb = cc->exn;
        ety_t r;
        TRY(parse_bin(cc, &r, p + 1u));   /* left-associative */
        if (p > P_AND) TRY(operand_ok(cc, l, c, &r, op));
        else TRY(eager_ok(cc, l, c, &r, op));
        if ((op == SQ_OP_DIV || op == SQ_OP_FDIV || op == SQ_OP_MOD) && !nonzero_k(cc, rb, 0)) r.mf = 1;   /* by a value that can be 0 */
        if (op >= SQ_OP_BAND && op <= SQ_OP_SHR && (ty->defer | r.defer)) r.mf = 1;   /* on a value read during the run */
        TRY(op_at(cc, l, c, op));
        cc->sp--;
        if (p <= P_AND) {
            logic(ty, &r, l, c, op);
        } else {
            ty->ty = SQ_TY_NUM; ty->defer |= r.defer; ty->mf |= r.mf; ty->bo = 0; ty->lg = 0;
        }
    }
    cc->nest = (uint8_t)(cc->nest - CC_W_BIN);
    return 0;
}

static int parse_or(cc_t *cc, ety_t *ty) { return parse_bin(cc, ty, P_OR); }

/* At a name: abs, min, max or round called (not a name of the sequence's own), as its operator; else 0. */
CC_NOINLINE static uint8_t fn_op(cc_t *cc)
{
    const uint8_t op = is_kw(cc, &cc->tok, "abs") ? SQ_OP_ABS : is_kw(cc, &cc->tok, "min") ? SQ_OP_MIN :
                       is_kw(cc, &cc->tok, "max") ? SQ_OP_MAX : is_kw(cc, &cc->tok, "round") ? SQ_OP_ROUND : 0;
    if (!op) return 0;
    char name[8];
    tok_text(cc, &cc->tok, name, sizeof(name));
    seq_tok_t nx;
    if (peek(cc, &nx) != 0 || !(nx.k == TK_OP && nx.op == LX_LP) || sym_find(cc, name)) return 0;
    return op;
}

/* abs, min, max, round (fop): the arguments (each an expression), then the operator. On the bracket path of nested
   calls, so its frame stays small. */
CC_NOINLINE static int parse_fn(cc_t *cc, ety_t *ty, uint8_t fop)
{
    const uint16_t l = cc->tok.line, c = cc->tok.col;
    unsigned n = 0;
    uint8_t defer = 0, mf = 0;
    TRY(advance(cc)); TRY(advance(cc));
    for (;;) {
        ety_t a;
        TRY(parse_or(cc, &a));
        TRY(num_at(cc, l, c, &a));
        defer |= a.defer; mf |= a.mf;
        n++;
        if (is_op(cc, LX_COMMA)) { TRY(advance(cc)); if (is_op(cc, LX_RP)) break; continue; }
        break;
    }
    TRY(expect_op(cc, LX_RP, "`)` or `,`"));
    if ((fop == SQ_OP_ABS && n != 1) || (fop == SQ_OP_ROUND && (n < 1 || n > 2)) || ((fop == SQ_OP_MIN || fop == SQ_OP_MAX) && n < 2))
        return fail4(cc, SEQ_E_SYNTAX, l, c, fop == SQ_OP_ABS ? F("`abs`") : fop == SQ_OP_ROUND ? F("`round`") : fop == SQ_OP_MIN ? F("`min`") : F("`max`"),
                     F(" is called with the wrong number of arguments"), NULL,
                     fop == SQ_OP_ABS ? F("abs takes one number") : fop == SQ_OP_ROUND ? F("round takes a number and optionally the digits") : F("min and max take two or more numbers"));
    TRY(op_at(cc, l, c, fop));
    if (fop != SQ_OP_ABS) TRY(op_at(cc, l, c, (uint8_t)n));   /* the count */
    cc->sp = (uint8_t)(cc->sp - (n - 1u));
    ty->ty = SQ_TY_NUM; ty->defer = defer; ty->mf = mf;
    return 0;
}

/* A read inside a statement's expression: its own step first, then its result as a local. The expression so far
   waits in ex_save (work memory: one at a time, a read's arguments hold no read). */
CC_NOINLINE static int parse_hoist(cc_t *cc, ety_t *ty)
{
    const seq_tok_t t = cc->tok;
    if (cc->in_list)
        return fail_s(cc, &t, F("a list literal holds numbers known before the run, not reads"),
                        F("assign the read to a name first, or pass the list as an argument"));
    uint8_t li;
    const uint16_t n = cc->exn;
    const uint8_t sp = cc->sp, nest = cc->nest;
    TRY(nest_in(cc, CC_W_HOIST));   /* the call's frames; its arguments' expressions count on from here */
    memcpy(cc->ex_save, cc->ex, n);
    cc->hoist = 0;
    cc->nest_base = cc->nest;
    TRY(parse_call(cc, cc->sec, 1, &li));
    cc->nest_base = 0;
    cc->hoist = 1;
    memcpy(cc->ex, cc->ex_save, n);
    cc->exn = n; cc->sp = sp; cc->nest = nest;
    uint8_t b[2] = { SQ_OP_L, li };
    TRY(ex_put(cc, &t, 2, b));
    TRY(ex_push(cc, &t));
    ty->ty = SQ_TY_NUM; ty->defer = 1;
    return 0;
}

/* A number, a string or a name (True/False, a unit, a parameter or variable). Off the bracket path: its frame holds
   the name and a token. */
CC_NOINLINE static int parse_leaf(cc_t *cc, ety_t *ty)
{
    const seq_tok_t t = cc->tok;
    uint16_t off;
    if (t.k == TK_NUM) {
        TRY(advance(cc));
        TRY(const_num(cc, t.num, &off));
        TRY(ex_k(cc, &t, off));
        ty->ty = SQ_TY_NUM;
        return 0;
    }
    if (t.k == TK_STR || t.k == TK_BYTES) {
        int n = seq_lex_string(&cc->lx, &t, cc->tmp, CC_TMP - 1u);
        if (n < 0) return fail_s(cc, &t, F("this string is too long or has a bad escape"), F("strings are at most 500 bytes; use \\n, \\t, \\\\ or \\xNN"));
        TRY(advance(cc));
        if (t.k == TK_STR) { cc->tmp[n] = 0; TRY(const_str(cc, cc->tmp, (size_t)n, &off)); ty->ty = SQ_TY_STR; }
        else { TRY(const_bytes(cc, cc->tmp, (size_t)n, &off)); ty->ty = SQ_TY_BYTES; }
        return ex_k(cc, &t, off);
    }
    if (t.k != TK_NAME) return syntax(cc, "a value");
    char name[SQ_NAME_MAX];
    tok_text(cc, &t, name, sizeof(name));
    if (!strcmp(name, "True") || !strcmp(name, "False")) {
        TRY(advance(cc));
        TRY(const_num(cc, name[0] == 'T' ? 1.0 : 0.0, &off));
        TRY(ex_k(cc, &t, off));
        ty->ty = SQ_TY_NUM; ty->bo = 1;
        return 0;
    }
    if (!strcmp(name, "None"))
        return fail_m(cc, SEQ_E_NOT_YET, &t, F("`None` is not supported in sequences yet"), F("leave an optional argument out instead"));
    if (find_unsup(cc, &t)) return check_unsup(cc);
    seq_tok_t nx;
    TRY(peek(cc, &nx));
    const int call = nx.k == TK_OP && nx.op == LX_LP;
    cc_sym_t *s = sym_find(cc, name);
    if (call && !s && !strcmp(name, "fault_active")) {   /* 1 while the set is on: known only during the run */
        TRY(advance(cc)); TRY(advance(cc));
        unsigned k;
        TRY(fs_ref(cc, &k));
        TRY(expect_op(cc, LX_RP, "`)`"));
        const uint8_t b[2] = { SQ_OP_FA, (uint8_t)k };
        TRY(ex_put(cc, &t, 2, b));
        TRY(ex_push(cc, &t));
        ty->ty = SQ_TY_NUM; ty->bo = 1; ty->defer = 1;
        return 0;
    }
    if (call && !s && !strcmp(name, "stimulus_done")) {   /* 1 once the target's stimulus ended: known only during the run */
        TRY(advance(cc)); TRY(advance(cc));
        unsigned k;
        TRY(stim_ref(cc, &k));
        TRY(expect_op(cc, LX_RP, "`)`"));
        const uint8_t b[2] = { SQ_OP_SD, (uint8_t)k };
        TRY(ex_put(cc, &t, 2, b));
        TRY(ex_push(cc, &t));
        ty->ty = SQ_TY_NUM; ty->bo = 1; ty->defer = 1;
        return 0;
    }
    if (call && !s && (!strcmp(name, "rising") || !strcmp(name, "falling") || !strcmp(name, "edge")))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("()` is an argument of bp.wait_for only"),
                        F("write bp.wait_for(rising(\"READY\"), timeout=10 * ms)"));
    if (call && !s && fn_find(cc, &t) >= 0)
        return fail_tok(cc, SEQ_E_NOT_YET, &t, F("`"), name, F("()` inside an expression is not supported yet"),
                        F("call it on its own line and assign its result: v = f(bp, ...)"));
    if (call && !s)
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("()` is not available in sequences"),
                        F("expressions can use abs, min, max and round; commands are called as bp.<command>(...)"));
    if (s && s->gone)
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` is the variable of a loop that has ended"),
                        F("assign it to another name inside the loop to keep its last value"));
    if (s && s->pl > cc->cur_pl && s->pl != 0xFFu)
        return fail_tok(cc, SEQ_E_NOT_YET, &t, F("`"), name, F("` is assigned after this monitor, safe_state or fault_set: it would use the later value"),
                        F("give the later value another name"));
    if (s) {
        TRY(advance(cc));
        uint8_t b[2] = { s->is_param == 3 ? SQ_OP_V : s->is_param == 2 ? SQ_OP_I : s->is_param ? SQ_OP_P : SQ_OP_L, s->idx };
        TRY(ex_put(cc, &t, 2, b));
        TRY(ex_push(cc, &t));
        ty->ty = s->ty; ty->defer = s->defer;
        return 0;
    }
    if (!strcmp(name, cc->pod))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` is the pod: call one of its commands, as in bp.gpio(\"WAKE\").high()"),
                        F("to use a command's result, assign it: v = bp.adc_read(\"ext\")"));
    if (!strcmp(name, "time"))
        return fail_s(cc, &t, F("`time` is not available in sequences"), F("use sleep(1 * ms) to wait on the pod"));
    unsigned k = 0;
    for (; k < sizeof(k_units) / sizeof(k_units[0]); k++) if (!strcmp(name, k_units[k].name)) break;
    if (k == sizeof(k_units) / sizeof(k_units[0]))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` is not a parameter or local; pass it as an argument"), NULL);
    TRY(advance(cc));
    TRY(const_num(cc, k_units[k].v, &off));
    TRY(ex_k(cc, &t, off));
    ty->ty = SQ_TY_NUM;
    return 0;
}

/* A list literal of numbers known before the run, folded into one constant. The values wait in the work memory
   (512 bytes; one list at a time: a list in a list is refused). */
CC_NOINLINE static int parse_list(cc_t *cc, ety_t *ty)
{
    const seq_tok_t t = cc->tok;
    double *const vals = cc->list_vals;
    unsigned n = 0;
    if (cc->in_list) return fail_s(cc, &t, F("a list literal holds numbers"), F("use b\"...\" for bytes"));
    cc->in_list = 1;
    TRY(nest_in(cc, CC_W_LIST));
    TRY(advance(cc));
    while (!is_op(cc, LX_RB)) {
        if (n >= 64u) return fail_s(cc, &t, F("a list literal holds at most 64 numbers"), F("pass longer data as an argument"));
        const uint16_t base = cc->exn;
        const uint8_t sp = cc->sp;
        ety_t e;
        const seq_tok_t et = cc->tok;
        TRY(parse_or(cc, &e));
        TRY(no_lg(cc, &e));
        seq_val_t v;
        TRY(fold_range(cc, base, &v, &et));
        if (v.t != SQ_TY_NUM) return fail_s(cc, &et, F("a list literal holds numbers"), F("use b\"...\" for bytes"));
        cc->exn = base; cc->sp = sp;
        vals[n++] = v.num;
        if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else break;
    }
    TRY(expect_op(cc, LX_RB, "`]` or `,`"));
    cc->in_list = 0;
    cc->nest = (uint8_t)(cc->nest - CC_W_LIST);
    uint16_t off;
    seq_val_t lv = { .t = SQ_TY_LIST, .n = (uint16_t)n, .p = (const uint8_t *)vals };
    TRY(const_val(cc, &lv, &off));
    TRY(ex_k(cc, &t, off));
    ty->ty = SQ_TY_LIST;
    return 0;
}

/* A value: a bracket, a list or a leaf. One nesting level. */
static int parse_atom(cc_t *cc, ety_t *ty)
{
    uint8_t fop;
    memset(ty, 0, sizeof(*ty));
    TRY(nest_in(cc, CC_W_ATOM));
    if (is_op(cc, LX_LP)) {
        TRY(advance(cc));
        TRY(parse_or(cc, ty));
        TRY(expect_op(cc, LX_RP, "`)`"));
    } else if (is_op(cc, LX_LB)) {
        TRY(parse_list(cc, ty));
    } else if (cc->tok.k == TK_NAME && (fop = fn_op(cc)) != 0) {
        TRY(nest_in(cc, CC_W_FN));
        TRY(parse_fn(cc, ty, fop));
        cc->nest = (uint8_t)(cc->nest - CC_W_FN);
    } else if (cc->tok.k == TK_NAME && cc->hoist && is_kw(cc, &cc->tok, cc->pod)) {
        TRY(parse_hoist(cc, ty));
    } else {
        TRY(parse_leaf(cc, ty));
    }
    cc->nest = (uint8_t)(cc->nest - CC_W_ATOM);
    while (is_op(cc, LX_DOT) && ty->ty == SQ_TY_NUM) {   /* v.voltage, v.value: a read is the number itself here */
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (!(nx.k == TK_NAME && ((nx.len == 7 && !memcmp(cc->lx.src + nx.pos, "voltage", 7)) ||
                                  (nx.len == 5 && !memcmp(cc->lx.src + nx.pos, "value", 5))))) break;
        TRY(advance(cc)); TRY(advance(cc));
    }
    if (is_op(cc, LX_DOT) || is_op(cc, LX_LB))
        return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("attributes and indexing of a value (v.data[0]) are not supported in sequences yet; a number's .voltage and .value are the number"), F("return the value or pass it to check() as it is"));
    return 0;
}

/* - + ~ before a value, and ** (right-associative, above the signs on its left: -2 ** 2 is -4). */
static int parse_unary(cc_t *cc, ety_t *ty)
{
    if (is_op(cc, LX_MINUS) || is_op(cc, LX_PLUS) || is_op(cc, LX_TILDE)) {
        const uint16_t l = cc->tok.line, c = cc->tok.col;
        const uint8_t op = cc->tok.op;
        TRY(nest_in(cc, CC_W_ATOM));
        TRY(advance(cc));
        TRY(parse_unary(cc, ty));
        TRY(num_at(cc, l, c, ty));
        if (op == LX_MINUS) TRY(op_at(cc, l, c, SQ_OP_NEG));
        if (op == LX_TILDE) { ty->mf |= ty->defer ? 1u : 0u; TRY(op_at(cc, l, c, SQ_OP_BINV)); }
        ty->bo = 0;
        cc->nest = (uint8_t)(cc->nest - CC_W_ATOM);
        return 0;
    }
    TRY(parse_atom(cc, ty));
    if (is_op(cc, LX_POW)) {
        const uint16_t l = cc->tok.line, c = cc->tok.col;
        ety_t r;
        TRY(num_at(cc, l, c, ty));
        TRY(nest_in(cc, CC_W_ATOM));
        TRY(advance(cc));
        const uint16_t pb = cc->exn;
        TRY(parse_unary(cc, &r));
        TRY(num_at(cc, l, c, &r));
        if ((ty->defer | r.defer) && !nonzero_k(cc, pb, 1)) ty->mf = 1;   /* a negative base and a fraction: no real value */
        TRY(op_at(cc, l, c, SQ_OP_POW));
        cc->sp--;
        cc->nest = (uint8_t)(cc->nest - CC_W_ATOM);
        ty->ty = SQ_TY_NUM; ty->defer |= r.defer; ty->mf |= r.mf; ty->bo = 0;
    }
    return 0;
}

/* A whole expression into an EXPR record; its offset in *off. `post` (not 0): one more operator after it (SQ_OP_NOT).
   truth: only its truth is used (a condition), so an `and`/`or` may have any operands. */
static int parse_expr_post(cc_t *cc, ety_t *ty, uint16_t *off, uint8_t post, int truth)
{
    cc->exn = 0; cc->sp = 0; cc->nest = cc->nest_base;
    const seq_tok_t t = cc->tok;
    TRY(parse_bin(cc, ty, truth > 1 ? (unsigned)P_NOT : (unsigned)P_OR));   /* 2: one operand of an if's `and` chain */
    if (!truth) TRY(no_lg(cc, ty));
    if (post) TRY(ex_op(cc, &t, post));
    uint8_t *r = rec_new(cc, SQ_REC_EXPR, ty->defer ? SQ_EF_DEFER : 0, (uint32_t)cc->exn + 1u, off);
    if (!r) return -1;
    memcpy(r + 4, cc->ex, cc->exn);
    (void)t;
    return 0;
}
static int parse_expr(cc_t *cc, ety_t *ty, uint16_t *off) { return parse_expr_post(cc, ty, off, 0, 0); }

/* A constant expression's value, folded; the temporary record is dropped again. */
static int parse_const(cc_t *cc, ety_t *ty, seq_val_t *v)
{
    cc->exn = 0; cc->sp = 0; cc->nest = 0;
    const seq_tok_t t = cc->tok;
    TRY(parse_or(cc, ty));
    TRY(no_lg(cc, ty));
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

/* A bad argument of a bp command (m, then "`" unless bad is NULL): the fix names the argument closest to bad, else the
   arguments the command takes, in order. */
CC_NOINLINE static int arg_fail(cc_t *cc, const seq_bname_t *b, const seq_tok_t *at, const char *m, const char *bad)
{
    if (cc->err->code) return -1;
    fail4(cc, SEQ_E_BAD_ARG, at->line, at->col, m, bad ? F("`") : NULL, NULL, F("its arguments:"));
    char *f = cc->err->fix;
    unsigned bd = 3u;
    for (unsigned k = 0; bad && *bad && k < b->nargs; k++) {
        const char *n = k_seq_argc[b->a0 + k].name;
        const unsigned d = edit_dist(bad, n);
        if (d < bd && d < strlen(n)) { bd = d; cat(f, SEQ_FIX_MAX, "did you mean `", n, "`?", NULL); }
    }
    for (unsigned k = 0; bd == 3u && k < b->nargs; k++) {
        const size_t l = strlen(f);
        cat(f + l, SEQ_FIX_MAX - l, k ? ", " : " ", k_seq_argc[b->a0 + k].name, NULL, NULL);
    }
    return -1;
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
    case SEQ_K_SEQ: return "a time in seconds, for example 20 * ms";
    default: return "a list of numbers";
    }
}

static int kind_ok(uint8_t kind, uint8_t ty)
{
    if (ty == SQ_TY_ANY) return 1;
    switch (kind) {
    case SEQ_K_PIN: return ty == SQ_TY_STR || ty == SQ_TY_NUM;
    case SEQ_K_INT: case SEQ_K_NUM: case SEQ_K_BOOL: case SEQ_K_SEQ: return ty == SQ_TY_NUM;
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
        return fail4(cc, SEQ_E_TOO_MANY_STEPS, line, col, F("too many steps: a sequence has at most 512"), NULL, NULL,
                     F("split it into shorter sequences"));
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
    if (sec == SQ_SEC_BODY && kind != SQ_K_MON) cc->body_steps = 1;
    if (sec == SQ_SEC_FSET && kind == SQ_K_CALL && cc->fs_in) {
        if (cc->fs_n >= SQ_FSET_ACTS || cc->fs_all >= SQ_FSET_ACTS_ALL) {
            fail4(cc, SEQ_E_FSET, line, col, F("a fault set has at most 8 actions, and the sets 16 together"), NULL, NULL, F("split the faults over fewer sets, or test them in separate runs"));
            cat(cc->err->bp, sizeof(cc->err->bp), "too_many", NULL, NULL, NULL);
            return -1;
        }
        cc->fs_rec[cc->fs_n++] = off;
        cc->fs_all++;
    }
    if (sec == SQ_SEC_SAFE && ++cc->nsafe > SQ_SAFE_STEPS_MAX)
        return fail4(cc, SEQ_E_SYNTAX, line, col, F("safe_state has at most 16 steps"), NULL, NULL, F("keep only what makes the bench safe"));
    return 0;
}

/* A step's id (a jump target) or expr, once known. */
static void set_id(cc_t *cc, uint16_t rec, uint16_t id) { cc->out[rec + 6] = (uint8_t)id; cc->out[rec + 7] = (uint8_t)(id >> 8); }
static void set_expr(cc_t *cc, uint16_t rec, uint16_t e) { cc->out[rec + 14] = (uint8_t)e; cc->out[rec + 15] = (uint8_t)(e >> 8); }

/* A local for an expression. One with the same record already is that local (a local's value is its expression's,
   evaluated where it is read: a helper called again with the same arguments takes none). Prepare and the executor
   follow a local's expression into the locals it reads at most SQ_CHAIN_MAX deep: a longer chain is refused here. */
/* Expression `expr`: the longest chain of locals it reads (*d) and 1 + the highest variable slot it reads, through its
   locals too (the return value). */
CC_NOINLINE static unsigned ex_scan(const cc_t *cc, uint16_t expr, unsigned *d)
{
    const uint8_t *x = cc->out + expr, *ip = x + 4, *end = x + sq_u16(x);
    unsigned vt = 0;
    *d = 0;
    while (ip < end && *ip) {
        const unsigned op = *ip++, a = *ip;
        if (op == SQ_OP_L) { if (cc->lchain[a] > *d) *d = cc->lchain[a]; if (cc->lvtop[a] > vt) vt = cc->lvtop[a]; }
        if (op == SQ_OP_V && a + 1u > vt) vt = a + 1u;
        ip += op == SQ_OP_K || op == SQ_OP_RES ? 2u : op <= SQ_OP_L || op == SQ_OP_V || op >= SQ_OP_FA || (op >= SQ_OP_ROUND && op <= SQ_OP_I) ? 1u : 0u;
    }
    return vt;
}

CC_NOINLINE static int new_local(cc_t *cc, uint16_t expr, uint8_t *idx)
{
    const uint8_t *x = cc->out + expr;
    for (unsigned i = 0; i < cc->nlocals; i++)
        if (!memcmp(cc->out + cc->local_expr[i], x, sq_u16(x))) { *idx = (uint8_t)i; return 0; }
    unsigned d;
    const unsigned vt = ex_scan(cc, expr, &d);
    if (d >= SQ_CHAIN_MAX)
        return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("a value computed from more than 8 assignments in a chain is not supported yet"),
                      F("compute it in one expression, or from fewer names"));
    if (cc->nlocals >= SQ_LOCALS_MAX)
        return fail_m(cc, SEQ_E_TOO_MANY_STEPS, &cc->tok, F("too many assignments: a sequence has at most 64"), F("reuse variables or shorten the sequence"));
    uint16_t off;
    uint8_t *r = rec_new(cc, SQ_REC_LOCAL, 0, 4, &off);
    if (!r) return -1;
    r[4] = (uint8_t)expr; r[5] = (uint8_t)(expr >> 8);
    cc->local_expr[cc->nlocals] = expr;
    cc->lchain[cc->nlocals] = (uint8_t)(d + 1u);
    cc->lvtop[cc->nlocals] = (uint8_t)vt;
    *idx = cc->nlocals++;
    return 0;
}

static int bind_name(cc_t *cc, const seq_tok_t *t, const char *name, uint8_t idx, uint8_t ty, uint8_t defer)
{
    cc_sym_t *s = sym_find(cc, name);
    if (!s) {
        if (cc->nsyms >= CC_SYMS) return fail_m(cc, SEQ_E_TOO_MANY_STEPS, t, F("too many different names in a sequence (at most 40)"), F("reuse variables"));
        s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), name, NULL, NULL, NULL);
    }
    else if (!s->gone && s->loops < cc->loops)
        return fail_tok(cc, SEQ_E_NOT_YET, t, F("`"), name, F("` is assigned before the loop and again inside it; values do not carry from one iteration to the next yet"),
                        F("use a new name inside the loop, or compute the value from the loop variable"));
    s->is_param = 0; s->idx = idx; s->ty = ty; s->defer = defer;
    s->lvl = cc->lvl; s->loops = cc->loops; s->gone = 0; s->pl = cc->npl;
    return 0;
}

/* A variable's slot: its own when the name is one, else a new one. */
static int var_slot(cc_t *cc, const seq_tok_t *t, const cc_sym_t *s, uint8_t *slot)
{
    if (s && s->is_param == 3) { *slot = s->idx; return 0; }
    if (cc->nvars >= SQ_VARS_MAX)
        return fail_m(cc, SEQ_E_TOO_MANY_STEPS, t, F("too many names change inside blocks (at most 16)"), F("reuse variables"));
    *slot = cc->nvars++;
    return 0;
}

static int bind_var(cc_t *cc, const seq_tok_t *t, const char *name, uint8_t slot)
{
    cc_sym_t *s = sym_find(cc, name);
    if (!s) {
        if (cc->nsyms >= CC_SYMS) return fail_m(cc, SEQ_E_TOO_MANY_STEPS, t, F("too many different names in a sequence (at most 40)"), F("reuse variables"));
        s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), name, NULL, NULL, NULL);
    }
    s->is_param = 3; s->idx = slot; s->ty = SQ_TY_NUM; s->defer = 3; s->lvl = 0; s->loops = 0; s->gone = 0; s->pl = cc->npl;
    return 0;
}

/* Before a block statement (at its keyword): every name it assigns (in any of its arms) that is a number local or
   parameter now becomes a variable first, holding that value, so the block and the code after it see one value
   whatever path ran (a look ahead; the lexer is put back). */
CC_NOINLINE static uint8_t aug_op(const cc_t *cc, const seq_tok_t *nx);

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
        const int as = k->k == TK_OP && (k->op == LX_ASSIGN || aug_op(cc, k));   /* = or += -= *= /= */
        if (line_start && k->k == TK_NAME) prev = *k;
        else if (!(as && prev.len)) prev.len = 0;
        if (as && prev.len) {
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
    if (!is_op(cc, LX_DOT)) return fail_tok(cc, SEQ_E_SYNTAX, &first, F("`"), cc->pod, F("` is the pod: call one of its commands, as in bp.gpio(\"WAKE\").high()"), F("see the sequence commands list"));
    while (is_op(cc, LX_DOT)) {
        TRY(advance(cc));
        if (cc->tok.k != TK_NAME) return syntax(cc, "a command name after `.`");
        char part[32];
        tok_text(cc, &cc->tok, part, sizeof(part));
        const seq_tok_t nt = cc->tok;
        if (strlen(name) + strlen(part) + 2u >= sizeof(name)) return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &nt, F("bp has no `"), name, F("...`; see the sequence commands list"), NULL);
        if (name[0]) cat(name, sizeof(name), name, ".", part, NULL);
        else cat(name, sizeof(name), part, NULL, NULL, NULL);
        TRY(advance(cc));
        if (is_op(cc, LX_LP) && !result && !strcmp(name, "capture") && !sym_find(cc, "capture")) return parse_capture(cc, sec, &first);
        if (is_op(cc, LX_LP)) {
            TRY(advance(cc));
            int named = 0;
            while (!is_op(cc, LX_RP)) {
                if (cc->nargs >= CC_ARGS) return fail_m(cc, SEQ_E_BAD_ARG, &nt, F("too many arguments"), F("check the command's arguments in the sequence commands list"));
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
                if (!a->name[0] && named) return fail_s(cc, &cc->tok, F("a positional argument cannot follow a named one"), F("name the remaining arguments too"));
                ety_t ty;
                a->edge = 0;
                const int ek = a->name[0] ? 0 : edge_form(cc);
                if (ek < 0) return -1;
                if (ek) {   /* rising(pin), falling(pin), edge(pin): the pin, and the edge as the argument `edge` */
                    if (cc->nargs + 1u >= CC_ARGS) return fail_m(cc, SEQ_E_BAD_ARG, &nt, F("too many arguments"), F("check the command's arguments in the sequence commands list"));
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
                return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &last, F("bp."), name, F(" is not available in sequences"), k_seq_notavail[i].reason);
        size_t nl = strlen(name);
        for (unsigned i = 0; i < SEQ_NBUILTIN; i++)
            if (!strncmp(k_seq_names[i].name, name, nl) && k_seq_names[i].name[nl] == '.')
                return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &last, F("bp."), name, F("(...) needs a method after it"), F("for example bp.gpio(\"WAKE\").high(); see the sequence commands list"));
        const char *c = seq_builtin_closest(name);
        char fix[SEQ_FIX_MAX];
        if (c) cat(fix, sizeof(fix), "did you mean `", c, "`?", NULL);
        return fail_tok(cc, SEQ_E_UNKNOWN_BUILTIN, &last, F("bp has no `"), name, F("`; see the sequence commands list"), c ? fix : NULL);
    }
    const seq_bname_t *b = &k_seq_names[bi];
    for (unsigned i = 0; i < cc->nargs; i++)
        if (cc->args[i].edge && b->cls != SEQ_C_W) {
            seq_tok_t at = { 0 }; at.line = cc->args[i].line; at.col = cc->args[i].col;
            return fail_s(cc, &at, F("rising(), falling() and edge() are arguments of bp.wait_for only"),
                            F("write bp.wait_for(rising(\"READY\"), timeout=10 * ms)"));
        }
    if (b->cls == SEQ_C_W && !CC_TIMED(sec))
        return fail_tok(cc, SEQ_E_SYNTAX, &last, F("bp."), name, F(" waits in the timed body only, not in prepare() or finally"), F("move it into the try: block"));
    if (sec == SQ_SEC_MON && strcmp(name, "gpio.read") && strcmp(name, "adc_read")) {
        fail_tok(cc, SEQ_E_MONITOR, &last, F("a monitor's condition can read bp.gpio(pin).read() and bp.adc_read(source) only, not bp."), name, NULL,
                 F("read a GPIO pin or the ADC in the condition"));
        cat(cc->err->bp, sizeof(cc->err->bp), "kind", NULL, NULL, NULL);
        return -1;
    }
    if (sec == SQ_SEC_FSET) {
        static const char *const fa[] = { "gpio.high", "gpio.low", "gpio.set", "gpio.open_drain", "gpio.input", "gpio.release", "sensor.fault",
                                          "can.fault", 0 };
        int found = 0;
        for (const char *const *o = fa; *o; o++) if (!strcmp(*o, name)) found = 1;
        if (!found || result) {
            fail_tok(cc, SEQ_E_FSET, &last, F("bp."), name, F(" is not a fault action"),
                     F("a fault set holds bp.gpio(pin) high, low, set, open_drain, input and release, bp.sensor.fault and bp.can.fault"));
            cat(cc->err->bp, sizeof(cc->err->bp), "action", NULL, NULL, NULL);
            return -1;
        }
    }
    if (sec == SQ_SEC_SAFE) {
        static const char *const ok[] = { "gpio.high", "gpio.low", "gpio.set", "gpio.open_drain", "gpio.input", "gpio.release", "trigger_out",
                                          "dac_output", "dac_stop", "power_off", "current_out", "set_reset", "can.write", "sensor.fault",
                                          "sensor.fault_clear", "sensor.stop", 0 };
        int found = 0;
        for (const char *const *o = ok; *o; o++) if (!strcmp(*o, name)) found = 1;
        if (!found || result)
            return fail_tok(cc, SEQ_E_SYNTAX, &last, F("bp."), name, F(" is not allowed in safe_state()"),
                            F("safe_state holds outputs that make the bench safe: gpio, dac_output with a level, dac_stop, power_off, current_out, set_reset, can.write, sensor faults"));
    }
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
            const char *an = strcmp(a->name, "supply") ? a->name : "rail";   /* the SDK's and the wiring profile's word */
            for (k = 0; k < b->nargs; k++) if (!strcmp(k_seq_argc[b->a0 + k].name, an)) break;
            if (k == b->nargs) {
                char m[SEQ_MSG_MAX];
                cat(m, sizeof(m), "bp.", name, " has no argument `", a->name);
                return arg_fail(cc, b, &at, m, a->name);
            }
            if (a->edge) pos = k + 1u;   /* rising(pin): the pin and the edge, then positional again */
        } else {
            k = pos++;
            if (k >= b->nargs) {
                char m[SEQ_MSG_MAX];
                cat(m, sizeof(m), "bp.", name, " has too many arguments", NULL);
                return arg_fail(cc, b, &at, m, NULL);
            }
        }
        if (filled[k]) return fail_tok(cc, SEQ_E_BAD_ARG, &at, F("argument `"), k_seq_argc[b->a0 + k].name, F("` is given twice"), NULL);
        const seq_bargc_t *ac = &k_seq_argc[b->a0 + k];
        if (!kind_ok(ac->kind, a->ty)) {
            char m[SEQ_MSG_MAX];
            cat(m, sizeof(m), "argument `", ac->name, "` of ", name);
            return fail_tok(cc, SEQ_E_BAD_ARG, &at, m, F(" must be "), kind_text(ac->kind), NULL);
        }
        filled[k] = 1;
        slot[k] = a->expr;
    }
    for (unsigned k = 0; k < b->nargs; k++) {
        const seq_bargc_t *ac = &k_seq_argc[b->a0 + k];
        if (ac->kind == SEQ_K_SEQ && filled[k]) {   /* max_duration: the executor's, known before the run, in the body only */
            unsigned ai = 0;
            while (ai < cc->nargs && cc->args[ai].expr != slot[k]) ai++;
            seq_tok_t at = { 0 };
            at.line = ai < cc->nargs ? cc->args[ai].line : last.line; at.col = ai < cc->nargs ? cc->args[ai].col : last.col;
            if (!CC_TIMED(sec))
                return fail_tok(cc, SEQ_E_SYNTAX, &at, ac->name, F("= is for the timed body only, not prepare(), safe_state() or finally"), NULL,
                                F("set the output without it there"));
            if (ai < cc->nargs && cc->args[ai].defer)
                return fail_tok(cc, SEQ_E_SYNTAX, &at, ac->name, F(" must be a time known before the run"), NULL, F("use units: max_duration=20 * ms"));
        }
        if (sec == SQ_SEC_SAFE && !strcmp(name, "dac_output") && !strcmp(ac->name, "volts") && !filled[k])
            return fail_s(cc, &last, F("bp.dac_output in safe_state() needs a level"), F("bp.dac_output(\"cal1\", 0)"));
        if (!filled[k] && !(ac->flags & (SEQ_AF_OPT | SEQ_AF_DEF | SEQ_AF_WIRE))) {
            char m[SEQ_MSG_MAX];
            cat(m, sizeof(m), "bp.", name, " needs the argument `", ac->name);
            return arg_fail(cc, b, &last, m, "");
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
    seq_tok_t nx;
    TRY(peek(cc, &nx));
    if (nx.k == TK_NL || nx.k == TK_DEDENT || nx.k == TK_EOF) {   /* a string statement, a docstring: no message, not decoded or kept */
        *off = SQ_NONE;
        return advance(cc);
    }
    int n = seq_lex_string(&cc->lx, &t, cc->tmp, CC_TMP - 1u);
    if (n < 0) return fail_s(cc, &t, F("this message is too long or has a bad escape"), F("messages are at most 500 bytes"));
    TRY(advance(cc));
    cc->tmp[n] = 0;
    return const_str(cc, cc->tmp, (size_t)n, off);
}


/* ---- control flow (version 2) ---- */

static int parse_stmt(cc_t *cc, uint8_t sec);

/* An indented block inside the function (if, for, while, with deadline): names bound in it end with it. */
static int parse_block(cc_t *cc, uint8_t sec)
{
    if (cc->lvl + cc->inl >= CC_BLOCKS)   /* each level is stack on the pod (CC_NEST); a called function's body counts as one */
        return fail_s(cc, &cc->tok, F("blocks nest too deeply: at most 5 if, for, while and deadline blocks and calls inside each other"),
                        F("move the inner part into its own sequence, or join conditions with `and`"));
    TRY(expect_op(cc, LX_COLON, "`:`"));
    if (cc->tok.k != TK_NL) return syntax(cc, "a new line after `:`");
    TRY(advance(cc));
    if (cc->tok.k != TK_INDENT) return fail_s(cc, &cc->tok, F("the block is empty"), F("indent the statements, or write `pass`"));
    TRY(advance(cc));
    cc->lvl++;
    while (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) TRY(parse_stmt(cc, sec));
    if (cc->tok.k == TK_DEDENT) TRY(advance(cc));
    cc->lvl--;
    for (unsigned i = 0; i < cc->nsyms; i++) if (cc->syms[i].lvl > cc->lvl && !cc->syms[i].is_param) { cc->syms[i].gone = 1; cc->syms[i].lvl = cc->lvl; }
    return 0;
}

/* An expression whose reads become steps first (with `post` after it). truth: only its truth is used (a condition). */
static int parse_hoisted(cc_t *cc, uint16_t *e, uint8_t post, int truth)
{
    ety_t ty;
    cc->hoist = 1;
    const int rc = parse_expr_post(cc, &ty, e, post, truth);
    cc->hoist = 0;
    return rc;
}

/* A condition: its reads become steps first; the expression (with `post` after it). */
static int parse_cond(cc_t *cc, uint16_t *e, uint8_t post) { return parse_hoisted(cc, e, post, 1); }

static int flow_push(cc_t *cc, const seq_tok_t *t, uint8_t kind, uint16_t head, uint8_t slot)
{
    if (cc->nfl >= CC_FLOW || cc->loops + cc->dls >= 2u * SQ_NEST_MAX)
        return fail_s(cc, t, F("loops and deadlines nest too deeply"), F("at most 4 loops and 4 deadlines inside each other"));
    cc_flow_t *f = &cc->fl[cc->nfl++];
    memset(f, 0, sizeof(*f));
    f->kind = kind; f->head = head; f->slot = slot;
    return 0;
}

static void flow_patch(cc_t *cc, const uint16_t *recs, unsigned n, uint16_t target)
{
    for (unsigned i = 0; i < n; i++) set_id(cc, recs[i], target);
}

/* An if/elif condition that is a chain of `and` at its top level (no `or` outside brackets): its operands (2 to 8),
   else 0. Read ahead on a copy of the lexer, up to the `:`. */
CC_NOINLINE static unsigned and_chain(const cc_t *cc)
{
    if (cc->have_nxt) return 0;
    seq_lex_t lx = cc->lx;
    seq_tok_t t;
    unsigned n = 1;
    for (;;) {
        seq_lex_next(&lx, &t);
        if (t.k == TK_ERR || t.k == TK_NL || t.k == TK_EOF || is_kw(cc, &t, "or") || is_kw(cc, &t, "lambda")) return 0;
        if (lx.paren) continue;
        if (t.k == TK_OP && t.op == LX_COLON) break;
        if (is_kw(cc, &t, "and") && ++n > 8u) return 0;
    }
    return n > 1u ? n : 0;
}

static int parse_if(cc_t *cc, uint8_t sec)
{
    uint16_t ends[CC_PATCH];
    unsigned nend = 0;
    for (;;) {
        const seq_tok_t t = cc->tok;   /* if / elif */
        TRY(advance(cc));
        /* `a and b and c` at the top: a branch for each, in order, so b's reads run only when a holds (Python's
           short circuit); any other condition is one expression, evaluated whole */
        uint16_t brs[8];
        unsigned n = and_chain(cc), nb = 0;
        if (!n) n = 1;
        for (;;) {
            uint16_t e;
            TRY(n > 1u ? parse_hoisted(cc, &e, 0, 2) : parse_cond(cc, &e, 0));
            TRY(emit_step(cc, sec, SQ_K_BRANCH, 0, t.line, t.col, 0, e, 0, NULL));
            brs[nb++] = cc->last_rec;
            if (nb >= n) break;
            if (!is_kw(cc, &cc->tok, "and")) return syntax(cc, "`and`");
            TRY(advance(cc));
        }
        TRY(parse_block(cc, sec));
        const int more = is_kw(cc, &cc->tok, "elif") || is_kw(cc, &cc->tok, "else");
        if (more) {
            if (nend >= CC_PATCH) return fail_s(cc, &cc->tok, F("too many elif arms (at most 12)"), F("split the decision"));
            TRY(emit_step(cc, sec, SQ_K_JUMP, 0, cc->tok.line, cc->tok.col, 0, SQ_NONE, 0, NULL));
            ends[nend++] = cc->last_rec;
        }
        flow_patch(cc, brs, nb, cc->nsteps);
        if (is_kw(cc, &cc->tok, "elif")) continue;
        if (is_kw(cc, &cc->tok, "else")) { TRY(advance(cc)); TRY(parse_block(cc, sec)); }
        break;
    }
    flow_patch(cc, ends, nend, cc->nsteps);
    return 0;
}

/* for NAME in range(stop) / range(start, stop[, step]): the bounds are known before the run. The header, up to the
   LOOP step and the variable, off parse_for's frame (each loop level holds that one). */
CC_NOINLINE static int for_head(cc_t *cc, uint8_t sec, cc_sym_t **sym)
{
    const seq_tok_t t = cc->tok;
    TRY(advance(cc));
    if (cc->tok.k != TK_NAME) return syntax(cc, "a loop variable");
    const seq_tok_t vt = cc->tok;
    char vn[SQ_NAME_MAX];
    tok_text(cc, &vt, vn, sizeof(vn));
    if (!strcmp(vn, cc->pod)) return fail_tok(cc, SEQ_E_SYNTAX, &vt, F("`"), vn, F("` is the pod and cannot be the loop variable"), F("pick another name"));
    TRY(advance(cc));
    if (!is_kw(cc, &cc->tok, "in")) return syntax(cc, "`in`");
    TRY(advance(cc));
    if (!is_kw(cc, &cc->tok, "range"))
        return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("a for loop runs over range(...) only"), F("write for i in range(10): or for i in range(start, stop, step):"));
    TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    uint16_t a[3];
    unsigned n = 0;
    while (!is_op(cc, LX_RP)) {
        if (n >= 3u) return fail_s(cc, &cc->tok, F("range() takes at most 3 arguments"), F("range(stop) or range(start, stop, step)"));
        ety_t ty;
        const seq_tok_t at = cc->tok;
        TRY(parse_expr(cc, &ty, &a[n]));
        if (!is_arith_ty(ty.ty)) return fail_s(cc, &at, F("range() takes whole numbers"), F("for i in range(10):"));
        if (ty.defer) return fail_m(cc, SEQ_E_NOT_YET, &at, F("a loop's bounds must be known before the run"),
                                      F("use numbers and parameters; for a loop that ends on a read, use while inside with deadline(T):"));
        n++;
        if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else break;
    }
    TRY(expect_op(cc, LX_RP, "`)`"));
    if (n == 0u) return fail_s(cc, &t, F("range() needs the number of iterations"), F("for i in range(10):"));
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
    if (cc->loops >= SQ_NEST_MAX) return fail_s(cc, &t, F("loops nest too deeply (at most 4)"), F("flatten the loops"));
    const uint8_t slot = cc->loops;
    TRY(emit_step(cc, sec, SQ_K_LOOP, 0, t.line, t.col, (uint8_t)(slot << 4), SQ_NONE, 3, args));
    TRY(flow_push(cc, &t, CF_FOR, cc->nsteps, slot));
    /* the variable */
    cc_sym_t *s = sym_find(cc, vn);
    if (s && s->is_param == 1) return fail_tok(cc, SEQ_E_SYNTAX, &vt, F("`"), vn, F("` is a parameter; pick another loop variable"), NULL);
    if (!s) {
        if (cc->nsyms >= CC_SYMS) return fail_m(cc, SEQ_E_TOO_MANY_STEPS, &vt, F("too many different names in a sequence (at most 40)"), F("reuse variables"));
        s = &cc->syms[cc->nsyms++];
        memset(s, 0, sizeof(*s));
        cat(s->name, sizeof(s->name), vn, NULL, NULL, NULL);
    }
    s->is_param = 2; s->idx = slot; s->ty = SQ_TY_NUM; s->defer = 0; s->gone = 0; s->pl = cc->npl;
    s->lvl = (uint8_t)(cc->lvl + 1u); s->loops = (uint8_t)(cc->loops + 1u);
    *sym = s;
    return 0;
}

static int parse_for(cc_t *cc, uint8_t sec)
{
    const uint16_t line = cc->tok.line, col = cc->tok.col;
    cc_sym_t *s;
    TRY(for_head(cc, sec, &s));
    const uint8_t slot = cc->loops;
    const uint16_t lrec = cc->last_rec, lidx = (uint16_t)(cc->nsteps - 1u);
    cc->loops++;
    TRY(parse_block(cc, sec));
    cc->loops--;
    cc_flow_t *f = &cc->fl[--cc->nfl];
    flow_patch(cc, f->cont, f->ncont, cc->nsteps);
    TRY(emit_step(cc, sec, SQ_K_LOOP_END, lidx, line, col, (uint8_t)(slot << 4), SQ_NONE, 0, NULL));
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
        return fail_s(cc, &t, F("`while` runs only inside `with deadline(T):`: every sequence must end in a known time"),
                        F("wrap it: with deadline(50 * ms): then the while loop indented under it; or use for i in range(n):"));
    if (cc->loops >= SQ_NEST_MAX) return fail_s(cc, &t, F("loops nest too deeply (at most 4)"), F("flatten the loops"));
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
        return fail_s(cc, &at, F("deadline() takes a time known before the run, for example 50 * ms"), F("use units: s, ms, us"));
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
    if (cc->dls >= SQ_NEST_MAX) return fail_s(cc, t, F("deadlines nest too deeply (at most 4)"), F("flatten them"));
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
    for (; i >= (int)cc->inl_fl; i--) {
        if (cc->fl[i].kind == CF_DEADLINE)
            return fail_tok(cc, SEQ_E_NOT_YET, &t, cont ? F("`continue`") : F("`break`"), F(" cannot leave a `with deadline` block yet"), NULL,
                            F("put the loop inside the deadline, or end the block with its condition"));
        if (cc->fl[i].kind == CF_FOR || cc->fl[i].kind == CF_WHILE) break;
    }
    if (i < (int)cc->inl_fl) return fail_tok(cc, SEQ_E_SYNTAX, &t, cont ? F("`continue`") : F("`break`"), F(" is only allowed inside a loop"), NULL, NULL);
    cc_flow_t *f = &cc->fl[i];
    {
        if ((cont ? f->ncont : f->nbrk) >= CC_PATCH) return fail_s(cc, &t, F("too many break and continue statements in one loop (at most 12)"), F("simplify the loop"));
        TRY(emit_step(cc, sec, SQ_K_JUMP, 0, t.line, t.col, 0, SQ_NONE, 0, NULL));
        if (cont) f->cont[f->ncont++] = cc->last_rec; else f->brk[f->nbrk++] = cc->last_rec;
    }
    return expect_nl(cc);
}

/* At a call on the pod: 1 when the call is all of the statement (`v = bp.adc_read("ext")`), 0 when an operator
   follows it (`v = bp.adc_read("ext") * 2`: an expression, its read hoisted). Looks ahead without consuming. */
CC_NOINLINE static int read_alone(cc_t *cc)
{
    const seq_lex_t lx = cc->lx;
    const seq_tok_t tok = cc->tok, nxt = cc->nxt;
    const uint8_t have = cc->have_nxt;
    unsigned depth = 0;
    int alone = 1, after_dot = 1;   /* the pod's name counts as the name after a dot */
    while (advance(cc) == 0) {
        const seq_tok_t *k = &cc->tok;
        if (k->k == TK_EOF || (depth == 0u && (k->k == TK_NL || k->k == TK_DEDENT))) break;
        if (k->k == TK_OP && (k->op == LX_LP || k->op == LX_LB)) { depth++; after_dot = 0; continue; }
        if (k->k == TK_OP && (k->op == LX_RP || k->op == LX_RB)) { if (depth) depth--; after_dot = 0; continue; }
        if (depth) continue;
        if (k->k == TK_OP && k->op == LX_DOT) { after_dot = 1; continue; }
        if (k->k == TK_NAME && after_dot) { after_dot = 0; continue; }
        alone = 0;
        break;
    }
    cc->lx = lx; cc->tok = tok; cc->nxt = nxt; cc->have_nxt = have;
    if (cc->err->code) { memset(cc->err, 0, sizeof(*cc->err)); cc->err->step = -1; }   /* the real parse finds it again */
    return alone;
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
    if (!CC_TIMED(sec)) return fail_s(cc, &t, F("bp.wait_for waits in the timed body only, not in prepare() or finally"), F("move it into the try: block"));
    if (cc->dls >= SQ_NEST_MAX) return fail_s(cc, &t, F("deadlines nest too deeply (at most 4)"), F("flatten them"));
    TRY(advance(cc)); TRY(advance(cc)); TRY(advance(cc)); TRY(advance(cc));   /* bp . wait_for ( */
    const uint8_t slot = cc->dls;
    TRY(emit_step(cc, sec, SQ_K_DEADLINE, 0, t.line, t.col, (uint8_t)(SQ_SF_WAIT | SQ_SF_FAULT | (slot << 4)), SQ_NONE, 0, NULL));
    const uint16_t drec = cc->last_rec, didx = (uint16_t)(cc->nsteps - 1u);
    const uint16_t head = cc->nsteps;
    cc->last_bi = 0xFF;
    uint16_t e;
    TRY(parse_cond(cc, &e, SQ_OP_NOT));
    if (cc->nsteps == head) return fail_s(cc, &t, F("a polled bp.wait_for needs a read in its condition"),
                                            F("bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=50 * ms)"));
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
            return fail_m(cc, SEQ_E_BAD_ARG, &at, F("a polled bp.wait_for takes timeout= and every="), F("bp.wait_for(bp.gpio(6).read() == 1, timeout=10 * ms, every=10 * us)"));
        if (!is_arith_ty(ty.ty) || ty.defer) return fail_tok(cc, SEQ_E_BAD_ARG, &at, an, F(" must be a time known before the run"), NULL, F("use units: ms, us"));
        if (an[0] == 't') to = x; else every = x;
    }
    TRY(expect_op(cc, LX_RP, "`)` or `,`"));
    if (to == SQ_NONE) return fail_m(cc, SEQ_E_BAD_ARG, &t, F("a polled bp.wait_for needs timeout="), F("bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=50 * ms)"));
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


/* ---- safety (version 3): safe_state and monitors ---- */

static int parse_suite(cc_t *cc, uint8_t sec);


/* At `:`: past the indented block after it (parsed later from its saved place). */
static int skip_suite(cc_t *cc)
{
    TRY(expect_op(cc, LX_COLON, "`:`"));
    if (cc->tok.k != TK_NL) return syntax(cc, "a new line after `:`");
    TRY(advance(cc));
    if (cc->tok.k != TK_INDENT) return fail_s(cc, &cc->tok, F("the block is empty"), F("indent the statements, or write `pass`"));
    int depth = 0;
    for (;;) {
        if (cc->tok.k == TK_INDENT) depth++;
        else if (cc->tok.k == TK_DEDENT && --depth == 0) return advance(cc);
        else if (cc->tok.k == TK_EOF) return 0;
        TRY(advance(cc));
    }
}

/* Past an argument (a monitor's condition): to the `,` or `)` after it, at bracket depth 0. */
static int skip_arg(cc_t *cc)
{
    int depth = 0;
    const seq_tok_t t = cc->tok;
    for (;;) {
        if (cc->tok.k == TK_EOF || (cc->tok.k == TK_NL && depth == 0)) return syntax(cc, "`)`");
        if (cc->tok.k == TK_OP && (cc->tok.op == LX_LP || cc->tok.op == LX_LB)) depth++;
        else if (cc->tok.k == TK_OP && (cc->tok.op == LX_RP || cc->tok.op == LX_RB)) { if (depth == 0) break; depth--; }
        else if (cc->tok.k == TK_OP && cc->tok.op == LX_COMMA && depth == 0) break;
        TRY(advance(cc));
    }
    if (cc->tok.pos == t.pos) return fail_s(cc, &t, F("monitor() needs a condition first"),
                                              F("monitor(bp.gpio(\"ESTOP\").read() == 1, every=100 * us)"));
    return 0;
}

static int mon_fail(cc_t *cc, const seq_tok_t *t, const char *reason, const char *m1, const char *m2, const char *fix)
{
    fail_tok(cc, SEQ_E_MONITOR, t, m1, m2, NULL, fix);
    cat(cc->err->bp, sizeof(cc->err->bp), reason, NULL, NULL, NULL);
    return -1;
}

/* At `monitor`: monitor(cond, every=, on_fail=, confirm=, name=), its MON step (the condition is emitted after the body). */
static int parse_monitor(cc_t *cc, uint8_t sec, const seq_tok_t *t, int whole)
{
    if (sec == SQ_SEC_TASK)
        return fail_m(cc, SEQ_E_NOT_YET, t, F("a monitor inside a task is not supported yet"), F("put the monitor in the body: it watches while the tasks run"));
    if (sec != SQ_SEC_BODY)
        return fail_s(cc, t, F("monitor() watches the timed body only, not prepare(), safe_state() or finally"), F("move it into the try: block"));
    if (cc->nmon >= SQ_MON_MAX) return mon_fail(cc, t, "count", "a sequence has at most 4 monitors", NULL, "combine conditions with and/or");
    TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    const unsigned k = cc->nmon;
    pos_save(cc, &cc->mon_at[k]);
    cc->mon_pl[k] = cc->npl++;
    TRY(skip_arg(cc));
    uint16_t args[3] = { SQ_NONE, SQ_NONE, SQ_NONE };   /* every, confirm, name */
    uint8_t onf = SQ_MON_FAULT;
    unsigned pos = 1;
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        char an[16] = "";
        seq_tok_t nx;
        if (cc->tok.k == TK_NAME && peek(cc, &nx) == 0 && nx.k == TK_OP && nx.op == LX_ASSIGN) {
            tok_text(cc, &cc->tok, an, sizeof(an));
            TRY(advance(cc)); TRY(advance(cc));
        } else {
            static const char *const pn[] = { "", "every", "on_fail", "confirm", "name" };
            if (pos > 4u) return fail_s(cc, &cc->tok, F("monitor() takes cond, every, on_fail, confirm and name"), NULL);
            cat(an, sizeof(an), pn[pos], NULL, NULL, NULL);
        }
        pos++;
        const seq_tok_t at = cc->tok;
        if (!strcmp(an, "on_fail") || !strcmp(an, "name")) {
            if (at.k != TK_STR) return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F(" takes a string"), NULL, an[0] == 'o' ? F("on_fail=\"fault\", \"abort\" or \"safe_state\"") : F("name=\"estop\""));
            const int n = seq_lex_string(&cc->lx, &at, cc->tmp, CC_TMP - 1u);
            if (n < 0 || n > 31) return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F(" is too long"), NULL, NULL);
            cc->tmp[n] = 0;
            TRY(advance(cc));
            if (an[0] == 'n') { TRY(const_str(cc, cc->tmp, (size_t)n, &args[2])); continue; }
            if (!strcmp((const char *)cc->tmp, "fault")) onf = SQ_MON_FAULT;
            else if (!strcmp((const char *)cc->tmp, "abort")) onf = SQ_MON_ABORT;
            else if (!strcmp((const char *)cc->tmp, "safe_state")) onf = SQ_MON_SAFE;
            else return fail_s(cc, &at, F("on_fail must be \"fault\", \"abort\" or \"safe_state\""), NULL);
            continue;
        }
        if (strcmp(an, "every") && strcmp(an, "confirm"))
            return fail_tok(cc, SEQ_E_SYNTAX, &at, F("monitor() has no argument `"), an, F("`"), F("monitor(cond, every=100 * us, on_fail=\"fault\", confirm=1, name=None)"));
        ety_t ty;
        uint16_t x;
        TRY(parse_expr(cc, &ty, &x));
        if (!is_arith_ty(ty.ty) || ty.defer)
            return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F(" must be a number known before the run"), NULL, an[0] == 'e' ? F("use units: every=100 * us") : F("confirm=2"));
        args[an[0] == 'e' ? 0 : 1] = x;
    }
    TRY(expect_op(cc, LX_RP, "`)` or `,`"));
    if (onf == SQ_MON_SAFE && !cc->has_safe)
        return fail_s(cc, t, F("on_fail=\"safe_state\" needs a with safe_state(): block"),
                        F("declare it after with prepare(): and before try:"));
    TRY(emit_step(cc, sec, SQ_K_MON, (uint16_t)k, t->line, t->col, (uint8_t)(onf | (whole ? SQ_SF_WHOLE : 0u)), SQ_NONE, 3, args));
    cc->mon_rec[k] = cc->last_rec;
    cc->nmon++;
    return 0;
}

/* At `with task(name=..., join=...):`, at the top level of the body: its TASK step. The block is parsed after the body
   (emit_deferred), with the names as they are here; a name it assigns that exists here becomes a variable first (shared). */
static int parse_task(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    if (sec != SQ_SEC_BODY || cc->lvl || cc->nfl || cc->mon_depth)
        return fail_s(cc, t, F("a task goes at the top level of the body, not in prepare(), finally, safe_state(), a block or another task"), F("move the task to the top level of the body"));
    if (cc->ntask >= SQ_TASK_MAX) return fail_s(cc, t, F("a sequence has at most 3 tasks"), F("combine two tasks into one"));
    TRY(prescan_block(cc));
    TRY(advance(cc)); TRY(advance(cc));   /* with task */
    TRY(expect_op(cc, LX_LP, "`(`"));
    uint16_t name = SQ_NONE;
    uint8_t join = 0;
    for (unsigned pos = 0; !is_op(cc, LX_RP); pos++) {
        if (pos) { TRY(expect_op(cc, LX_COMMA, "`,` or `)`")); if (is_op(cc, LX_RP)) break; }
        char an[16] = "";
        seq_tok_t nx;
        if (cc->tok.k == TK_NAME && peek(cc, &nx) == 0 && nx.k == TK_OP && nx.op == LX_ASSIGN) {
            tok_text(cc, &cc->tok, an, sizeof(an));
            TRY(advance(cc)); TRY(advance(cc));
        } else cat(an, sizeof(an), pos ? "join" : "name", NULL, NULL, NULL);
        const seq_tok_t at = cc->tok;
        if (!strcmp(an, "name") && at.k == TK_STR) {
            const int n = seq_lex_string(&cc->lx, &at, cc->tmp, CC_TMP - 1u);
            if (n < 1 || n > 23) return fail_s(cc, &at, F("a task's name has 1 to 23 characters"), NULL);
            TRY(const_str(cc, cc->tmp, (size_t)n, &name));
        } else if (!strcmp(an, "join") && (is_kw(cc, &at, "True") || is_kw(cc, &at, "False"))) join = is_kw(cc, &at, "True");
        else if (!strcmp(an, "cancel_at_end") && (is_kw(cc, &at, "True") || is_kw(cc, &at, "False"))) join = is_kw(cc, &at, "False");
        else return fail_s(cc, &at, F("task() takes name=\"...\" and join=True or False (or cancel_at_end=)"), F("with task(name=\"heartbeat\", join=False):"));
        TRY(advance(cc));
    }
    TRY(advance(cc));
    TRY(emit_step(cc, sec, SQ_K_TASK, 0, t->line, t->col, join ? SQ_SF_JOIN : 0u, name, 0, NULL));
    const unsigned k = cc->ntask++;
    cc->task_rec[k] = cc->last_rec;
    cc->task_line[k] = t->line; cc->task_col[k] = t->col;
    cc->task_nsyms[k] = cc->nsyms;
    for (unsigned i = 0; i < cc->nsyms; i++) memcpy(cc->task_sym[k][i], &cc->syms[i].is_param, 4), cc->task_sym[k][i][4] = cc->syms[i].gone;
    pos_save(cc, &cc->task_at[k]);
    return skip_suite(cc);
}

/* ---- stimulus (version 5) ---- */

static int stim_fail(cc_t *cc, const seq_tok_t *t, const char *reason, const char *m1, const char *m2, const char *fix)
{
    fail_tok(cc, SEQ_E_STIM, t, m1, m2, NULL, fix);
    cat(cc->err->bp, sizeof(cc->err->bp), reason, NULL, NULL, NULL);
    return -1;
}

/* bp.capture(la=, adc=, rate_hz=, adc_rate_hz=, pre=, post=, trigger=, timeout=, require_trigger=) as a step (5c-3), at
   `(`: its CAP record and step. One per program, in the body, before any control flow (prepare checks the waits). */
static int cap_fail(cc_t *cc, const seq_tok_t *t, const char *reason, const char *m1, const char *fix)
{
    fail_m(cc, SEQ_E_CAPTURE, t, m1, fix);
    cat(cc->err->bp, sizeof(cc->err->bp), reason, NULL, NULL, NULL);
    return -1;
}

static int parse_capture(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    static const char *const k_num[] = { "rate_hz", "adc_rate_hz", "pre", "post", "timeout" };
    if (sec != SQ_SEC_BODY)
        return fail_m(cc, CC_TIMED(sec) ? SEQ_E_NOT_YET : SEQ_E_SYNTAX, t, CC_TIMED(sec) ? F("bp.capture() in a task comes in a later firmware") : F("bp.capture() is a step of the body"), F("put it in the try: block"));
    if (cc->lvl || cc->flowed)
        return fail_m(cc, SEQ_E_NOT_YET, t, F("bp.capture() cannot follow or sit inside an if, for, while or deadline block yet"),
                        F("put it before the block (its window may reach into it)"));
    if (cc->ncap) return cap_fail(cc, t, "one_capture", "a sequence has one capture: one bp.capture() step", "capture once with a window that covers both");
    uint16_t x[6] = { SQ_NONE, SQ_NONE, SQ_NONE, SQ_NONE, SQ_NONE, SQ_NONE }, la = SQ_NONE, adc = SQ_NONE;
    uint8_t flags = 0;
    TRY(advance(cc));   /* past `(` */
    while (!is_op(cc, LX_RP)) {
        seq_tok_t nx;
        const seq_tok_t at = cc->tok;
        if (at.k != TK_NAME || peek(cc, &nx) != 0 || nx.k != TK_OP || nx.op != LX_ASSIGN)
            return fail_s(cc, &at, F("bp.capture() takes keywords: la=, adc=, rate_hz=, adc_rate_hz=, pre=, post=, trigger=, timeout=, require_trigger="), F("bp.capture(la=[\"LA5\"], post=2 * ms)"));
        char an[20] = "";
        tok_text(cc, &at, an, sizeof(an));
        TRY(advance(cc)); TRY(advance(cc));
        const seq_tok_t vt = cc->tok;
        unsigned k = 0;
        while (k < 5u && strcmp(an, k_num[k])) k++;
        if (k < 5u) {
            if (x[k] != SQ_NONE) return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F("= is given twice"), NULL, NULL);
            ety_t ty;
            TRY(parse_expr(cc, &ty, &x[k]));
            if (ty.defer || !is_arith_ty(ty.ty))
                return cap_fail(cc, &vt, "args", "bp.capture()'s numbers are known before the run (times in seconds, rates in Hz)", "post=2 * ms");
        } else if (!strcmp(an, "la")) {
            /* a list of channels or wiring names, as written: the pod resolves them */
            size_t n = 0;
            const int list = is_op(cc, LX_LB);
            if (list) TRY(advance(cc));
            while (list ? !is_op(cc, LX_RB) : n == 0) {
                const seq_tok_t ct = cc->tok;
                char w[24] = "";
                if (ct.k == TK_STR) {
                    const int m = seq_lex_string(&cc->lx, &ct, (uint8_t *)w, sizeof(w) - 1u);
                    if (m < 1 || m > 22 || memchr(w, ',', (size_t)m)) return cap_fail(cc, &ct, "args", "la: a channel is 1..14, \"LA5\" or a wiring name", NULL);
                    w[m] = 0;
                } else if (ct.k == TK_NUM) tok_text(cc, &ct, w, sizeof(w));
                else return cap_fail(cc, &ct, "args", "la: a list of channels, as la=[\"ALARM\", \"LA6\", 3]", NULL);
                if (n + strlen(w) + 2u >= CC_TMP) return cap_fail(cc, &ct, "args", "la: too many channels", NULL);
                if (n) cc->tmp[n++] = ',';
                memcpy(cc->tmp + n, w, strlen(w));
                n += strlen(w);
                TRY(advance(cc));
                if (list && is_op(cc, LX_COMMA)) TRY(advance(cc)); else if (list && !is_op(cc, LX_RB)) return syntax(cc, "`,` or `]`");
            }
            if (list) TRY(advance(cc));
            if (n) TRY(const_str(cc, cc->tmp, n, &la));
        } else if (!strcmp(an, "adc")) {
            if (is_kw(cc, &vt, "True")) { flags |= SQ_CP_ADC; TRY(const_str(cc, (const uint8_t *)"", 0, &adc)); TRY(advance(cc)); }
            else if (is_kw(cc, &vt, "None") || is_kw(cc, &vt, "False")) TRY(advance(cc));
            else if (vt.k == TK_STR) {
                const int m = seq_lex_string(&cc->lx, &vt, cc->tmp, CC_TMP - 1u);
                cc->tmp[m < 0 ? 0 : m] = 0;
                if (m < 1 || (strcmp((char *)cc->tmp, "ext") && strcmp((char *)cc->tmp, "cal1") && strcmp((char *)cc->tmp, "cal2") && strcmp((char *)cc->tmp, "current_in")))
                    return cap_fail(cc, &vt, "args", "adc= is True (as routed) or a source: \"ext\", \"cal1\", \"cal2\" or \"current_in\"", NULL);
                flags |= SQ_CP_ADC;
                TRY(const_str(cc, cc->tmp, (size_t)m, &adc));
                TRY(advance(cc));
            } else return cap_fail(cc, &vt, "args", "adc= is True (as routed) or a source: \"ext\", \"cal1\", \"cal2\" or \"current_in\"", NULL);
        } else if (!strcmp(an, "require_trigger") && (is_kw(cc, &vt, "True") || is_kw(cc, &vt, "False"))) {
            if (is_kw(cc, &vt, "True")) flags |= SQ_CP_REQUIRE;
            TRY(advance(cc));
        } else if (!strcmp(an, "trigger")) {
            const int ek = edge_form(cc);
            if (ek < 0) return -1;
            if (!ek) return fail_m(cc, SEQ_E_NOT_YET, &vt, F("a capture's trigger is an edge for now: rising(pin), falling(pin) or edge(pin)"),
                                     F("trigger=rising(\"ALARM\")"));
            TRY(advance(cc)); TRY(advance(cc));
            ety_t pty;
            TRY(parse_expr(cc, &pty, &x[5]));
            TRY(expect_op(cc, LX_RP, "`)`"));
            if (pty.defer) return cap_fail(cc, &vt, "args", "the trigger's pin must be known before the run", "trigger=rising(\"LA13\")");
            flags |= (uint8_t)ek;
        } else return fail_tok(cc, SEQ_E_SYNTAX, &at, F("bp.capture() has no keyword `"), an, F("`"), F("use la=, adc=, rate_hz=, adc_rate_hz=, pre=, post=, trigger=, timeout=, require_trigger="));
        if (is_op(cc, LX_COMMA)) TRY(advance(cc)); else if (!is_op(cc, LX_RP)) return syntax(cc, "`,` or `)`");
    }
    TRY(advance(cc));   /* past `)` */
    if (la == SQ_NONE && !(flags & SQ_CP_ADC)) return cap_fail(cc, t, "args", "bp.capture() needs the LA channels (la=) or the ADC (adc=)", "bp.capture(la=[\"LA5\"], post=2 * ms)");
    if (!(flags & 3u) && (x[4] != SQ_NONE || (flags & SQ_CP_REQUIRE)))
        return cap_fail(cc, t, "args", "timeout= and require_trigger= go with trigger=", "trigger=rising(\"LA13\"), timeout=50 * ms");
    if ((flags & 3u) && x[4] == SQ_NONE) return cap_fail(cc, t, "args", "a capture with a trigger needs timeout= (how long it waits for the edge)", "timeout=50 * ms");
    if (cc->len + SQ_CAP_REC_SIZE > cc->cap || cc->len + SQ_CAP_REC_SIZE > SQ_PROG_MAX) return too_big(cc, t);
    uint8_t *r = cc->out + cc->len;
    memset(r, 0, SQ_CAP_REC_SIZE);
    r[0] = SQ_CAP_REC_SIZE; r[2] = SQ_REC_CAP; r[3] = flags;
    r[4] = (uint8_t)la; r[5] = (uint8_t)(la >> 8); r[6] = (uint8_t)adc; r[7] = (uint8_t)(adc >> 8);
    for (unsigned k = 0; k < 6u; k++) { r[8 + 2 * k] = (uint8_t)x[k]; r[9 + 2 * k] = (uint8_t)(x[k] >> 8); }
    const uint16_t off = (uint16_t)cc->len;
    cc->len += SQ_CAP_REC_SIZE;
    cc->ncap = 1;
    return emit_step(cc, sec, SQ_K_CAP, 0, t->line, t->col, 0, off, 0, NULL);
}

/* At a stimulus's target in quotes (stimulus_stop, stimulus_done): the first stimulus on it. */
static int stim_ref(cc_t *cc, unsigned *k)
{
    const seq_tok_t t = cc->tok;
    if (t.k != TK_STR) return syntax(cc, "a stimulus's target in quotes");
    const int n = seq_lex_string(&cc->lx, &t, cc->tmp, CC_TMP - 1u);
    cc->tmp[n < 0 ? 0 : n] = 0;
    for (unsigned i = 0; i < cc->nstim; i++)
        if (n >= 0 && !strcmp((const char *)cc->out + cc->stim_tgt[i] + 4, (const char *)cc->tmp)) { *k = i; return advance(cc); }
    return fail_tok(cc, SEQ_E_SYNTAX, &t, F("there is no stimulus on \""), (const char *)cc->tmp, F("\" before this line"),
                    F("start it first: stimulus(\"env.temperature_c\", ramp(20, 80, 1.0))"));
}

/* The segment constructors: their arguments by position (the entry's slot each fills; 6: interpolate), and the
   slots they need. */
static const char *const k_sg_name[] = { "", "hold", "step", "ramp", "sine", "saw", "pulse", "noise", "data", "seg_repeat" };
static const char *const k_sg_args[] = { "", "value duration", "value", "start end duration", "offset amplitude period phase_deg duration",
                                         "low high period duration", "low high period duty duration", "mean sigma duration seed",
                                         "times values interpolate", "count" };
static const uint8_t k_sg_slot[][5] = { { 0 }, { 0, 4 }, { 0 }, { 0, 1, 4 }, { 0, 1, 2, 3, 4 }, { 0, 1, 2, 4 }, { 0, 1, 2, 3, 4 },
                                        { 0, 1, 4, 5 }, { 0, 1, 6 }, { 5 } };
static const uint8_t k_sg_req[] = { 0, 0x11, 0x01, 0x12, 0x17, 0x17, 0x17, 0x12, 0x03, 0x20 };

/* The position of `an` in the shape's argument names, -1 none. */
static int sg_arg(unsigned shape, const char *an)
{
    const char *p = k_sg_args[shape];
    const size_t n = strlen(an);
    for (int i = 0; *p; i++) {
        const char *e = strchr(p, ' ');
        const size_t l = e ? (size_t)(e - p) : strlen(p);
        if (l == n && !memcmp(p, an, n)) return i;
        if (!e) break;
        p = e + 1;
    }
    return -1;
}

/* At a segment constructor: its entry (and a seg_repeat's body after it). Recursive only through seg_repeat (at most 4
   deep). */
CC_NOINLINE static int parse_seg(cc_t *cc, unsigned depth)
{
    const seq_tok_t t = cc->tok;
    char nm[16] = "";
    if (t.k == TK_NAME) tok_text(cc, &t, nm, sizeof(nm));
    unsigned shape = 0;
    for (unsigned i = 1; i < sizeof(k_sg_name) / sizeof(k_sg_name[0]); i++) if (!strcmp(nm, k_sg_name[i])) shape = i;
    if (!shape || sym_find(cc, nm))
        return fail_s(cc, &t, F("a stimulus takes segments: hold, step, ramp, sine, saw, pulse, noise, data and seg_repeat"), F("stimulus(\"env.temperature_c\", hold(25, 10 * ms), ramp(25, 85, 1.0))"));
    if (depth > 4u) return stim_fail(cc, &t, "segments", "seg_repeat nests at most 4 deep", NULL, NULL);
    if (cc->sg_n >= SQ_STIM_SEGS) return stim_fail(cc, &t, "segments", "a stimulus has at most 64 segments (a seg_repeat and the segments in it each count)", NULL, "repeat a shorter list with seg_repeat or repeat=True");
    uint8_t *en = cc->sg + SQ_SEG_SIZE * cc->sg_n++;
    memset(en, 0, SQ_SEG_SIZE);
    en[0] = (uint8_t)shape;
    for (unsigned i = 0; i < 6u; i++) { en[4 + 2u * i] = 0xFF; en[5 + 2u * i] = 0xFF; }
    TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    unsigned have = 0, pos = 0, npos = 0, items = 0, nwords = 1;
    for (const char *p = k_sg_args[shape]; *p; p++) nwords += *p == ' ';
    while (!is_op(cc, LX_RP)) {
        if (pos++) { TRY(expect_op(cc, LX_COMMA, "`,` or `)`")); if (is_op(cc, LX_RP)) break; }
        char an[16] = "";
        seq_tok_t nx;
        int ai;
        const seq_tok_t at0 = cc->tok;
        if (cc->tok.k == TK_NAME && peek(cc, &nx) == 0 && nx.k == TK_OP && nx.op == LX_ASSIGN) {
            tok_text(cc, &cc->tok, an, sizeof(an));
            if ((ai = sg_arg(shape, an)) < 0)
                return fail_tok(cc, SEQ_E_SYNTAX, &at0, k_sg_name[shape], F("() has no argument "), an, k_sg_args[shape]);
            TRY(advance(cc)); TRY(advance(cc));
        } else if (shape == SQ_SH_REPEAT && (have & 0x20u)) {   /* seg_repeat(count, *segments) */
            TRY(parse_seg(cc, depth + 1u));
            items++;
            continue;
        } else if ((ai = (int)npos++) >= (int)nwords) {
            return fail_tok(cc, SEQ_E_SYNTAX, &at0, k_sg_name[shape], F("() takes: "), k_sg_args[shape], NULL);
        }
        const unsigned slot = k_sg_slot[shape][ai];
        const seq_tok_t at = cc->tok;
        if (have & (1u << slot)) return fail_tok(cc, SEQ_E_SYNTAX, &at, k_sg_name[shape], F("() got an argument twice"), NULL, NULL);
        have |= 1u << slot;
        if (slot == 6u) {   /* interpolate="linear" or "step" */
            const int n = at.k == TK_STR ? seq_lex_string(&cc->lx, &at, cc->tmp, CC_TMP - 1u) : -1;
            if (n >= 0) cc->tmp[n] = 0;
            if (n < 0 || (strcmp((const char *)cc->tmp, "linear") && strcmp((const char *)cc->tmp, "step")))
                return fail_s(cc, &at, F("interpolate is \"linear\" or \"step\""), NULL);
            if (cc->tmp[0] == 's') en[1] |= SQ_SG_STEP;
            TRY(advance(cc));
            continue;
        }
        if (slot == 0u && is_kw(cc, &at, "None") && (shape == SQ_SH_RAMP || shape == SQ_SH_NOISE)) { TRY(advance(cc)); continue; }   /* from the value before */
        ety_t ty;
        uint16_t x;
        TRY(parse_expr(cc, &ty, &x));
        const int list = shape == SQ_SH_DATA;
        if (ty.defer || (list ? ty.ty != SQ_TY_LIST && ty.ty != SQ_TY_ANY : !is_arith_ty(ty.ty)))
            return stim_fail(cc, &at, "segments", list ? "data() takes two lists of numbers known before the run: the times and the values" :
                             "a segment's arguments are numbers known before the run, not reads or loop variables", NULL,
                             list ? "data([0, 0.5, 1.0], [20, 30, 25])" : "use numbers, constants and the function's parameters");
        en[4 + 2u * slot] = (uint8_t)x; en[5 + 2u * slot] = (uint8_t)(x >> 8);
        if (slot == 0u) en[1] |= SQ_SG_START;
    }
    TRY(advance(cc));
    if (shape == SQ_SH_RAMP || shape == SQ_SH_NOISE) have |= 1u;   /* start / mean: the value before when left out */
    if ((have & k_sg_req[shape]) != k_sg_req[shape] || (shape == SQ_SH_REPEAT && !items))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, k_sg_name[shape], shape == SQ_SH_REPEAT ? F("() takes a count, then the segments it repeats") : F("() needs "),
                        shape == SQ_SH_REPEAT ? NULL : k_sg_args[shape], NULL);
    if (items > 255u) return stim_fail(cc, &t, "segments", "a seg_repeat holds at most 255 segments", NULL, NULL);
    en[2] = (uint8_t)items;
    return 0;
}

/* At `stimulus`: stimulus(target, *segments, repeat=False, name=None, rate=None), its SEGS record and STIM step. The target is
   "instance.param" (an emulated sensor) or a DAC output (rate= only there). */
static int parse_stimulus(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    if (cc->nstim >= SQ_STIM_MAX) return stim_fail(cc, t, "too_many", "a sequence has at most 4 stimuli", NULL, "use one stimulus with more segments");
    TRY(advance(cc)); TRY(advance(cc));
    const seq_tok_t tt = cc->tok;
    if (tt.k != TK_STR) return syntax(cc, "the stimulus's target in quotes, as \"env.temperature_c\"");
    const int n = seq_lex_string(&cc->lx, &tt, cc->tmp, CC_TMP - 1u);
    if (n < 1 || n > 65) return stim_fail(cc, &tt, "target", "a stimulus's target is \"instance.param\"", NULL, NULL);
    cc->tmp[n] = 0;
    uint8_t flags = 0;
    if (!memchr(cc->tmp, '.', (size_t)n)) {   /* a DAC output: the DAC's waveform memory holds one program */
        static const char *const k_dac[] = { "3v3", "5v", "12v", "cal1" };
        unsigned d = 0;
        while (d < 4u && strcmp((const char *)cc->tmp, k_dac[d])) d++;
        if (d == 4u) return stim_fail(cc, &tt, "target", "a stimulus's target is a DAC output (\"3v3\", \"5v\", \"12v\", \"cal1\") or \"instance.param\"", NULL, NULL);
        if (cc->stim_dac) return stim_fail(cc, &tt, "engine_busy", "a sequence has one stimulus on a DAC output (the DAC plays one program)", NULL,
                                           "put both parts in one stimulus: its segments play in order");
        flags |= SQ_SG_DAC;
    }
    uint16_t tgt;
    TRY(const_str(cc, cc->tmp, (size_t)n, &tgt));
    TRY(advance(cc));
    /* the entries wait at the end of the output, out of the records' way */
    const uint32_t cap0 = cc->cap, room = SQ_STIM_SEGS * SQ_SEG_SIZE;
    if (cap0 < cc->len + room + 16u) return too_big(cc, t);
    cc->cap = cap0 - room;
    cc->sg = cc->out + cc->cap;
    cc->sg_n = 0;
    uint16_t name = SQ_NONE, rate = SQ_NONE;
    unsigned items = 0;
    int rc = 0;
    while (rc == 0 && is_op(cc, LX_COMMA)) {
        if ((rc = advance(cc)) != 0 || is_op(cc, LX_RP)) break;
        seq_tok_t nx;
        if (cc->tok.k == TK_NAME && peek(cc, &nx) == 0 && nx.k == TK_OP && nx.op == LX_ASSIGN) {
            char an[8] = "";
            tok_text(cc, &cc->tok, an, sizeof(an));
            if ((rc = advance(cc)) != 0 || (rc = advance(cc)) != 0) break;
            const seq_tok_t at = cc->tok;
            if (!strcmp(an, "repeat") && (is_kw(cc, &at, "True") || is_kw(cc, &at, "False"))) {
                if (is_kw(cc, &at, "True")) flags |= SQ_SG_REPEAT;
                rc = advance(cc);
            } else if (!strcmp(an, "rate") && (flags & SQ_SG_DAC) && rate == SQ_NONE) {   /* the DAC's sample rate (S/s): its highest */
                ety_t ty;
                if ((rc = parse_expr(cc, &ty, &rate)) != 0) break;
                if (ty.defer || !is_arith_ty(ty.ty))
                    rc = stim_fail(cc, &at, "segments", "rate= is a number known before the run (samples per second)", NULL, "rate=20_000");
            } else if (!strcmp(an, "name") && at.k == TK_STR) {
                const int m = seq_lex_string(&cc->lx, &at, cc->tmp, CC_TMP - 1u);
                if (m < 1 || m > 31) { rc = fail_s(cc, &at, F("a stimulus's name has 1 to 31 characters"), NULL); break; }
                if ((rc = const_str(cc, cc->tmp, (size_t)m, &name)) == 0) rc = advance(cc);
            } else rc = fail_s(cc, &at, F("stimulus() takes the target, the segments, then repeat=True or False, name=\"...\" and (a DAC output) rate="), F("stimulus(\"env.temperature_c\", ramp(20, 80, 1.0), repeat=True)"));
            continue;
        }
        if ((flags & SQ_SG_REPEAT) || name != SQ_NONE || rate != SQ_NONE) { rc = fail_s(cc, &cc->tok, F("the segments go before repeat= and name="), NULL); break; }
        rc = parse_seg(cc, 0);
        items++;
    }
    cc->cap = cap0;
    if (rc) return -1;
    TRY(expect_op(cc, LX_RP, "`)` or `,`"));
    if (!items) return fail_s(cc, t, F("stimulus() needs at least one segment"), F("stimulus(\"env.temperature_c\", ramp(20, 80, 1.0))"));
    /* the SEGS record: the entries move down from their waiting place (the two may overlap) */
    const uint32_t total = (4u + 8u + SQ_SEG_SIZE * cc->sg_n + 3u) & ~3u;
    if (cc->len + total > cap0 || cc->len + total > SQ_PROG_MAX) return too_big(cc, t);
    uint8_t *r = cc->out + cc->len;
    memmove(r + 12, cc->sg, SQ_SEG_SIZE * cc->sg_n);
    r[0] = (uint8_t)total; r[1] = (uint8_t)(total >> 8); r[2] = SQ_REC_SEGS; r[3] = 0;
    r[4] = (uint8_t)tgt; r[5] = (uint8_t)(tgt >> 8); r[6] = (uint8_t)name; r[7] = (uint8_t)(name >> 8);
    r[8] = flags; r[9] = cc->sg_n; r[10] = (uint8_t)rate; r[11] = (uint8_t)(rate >> 8);
    const uint16_t off = (uint16_t)cc->len;
    cc->len += total;
    const unsigned k = cc->nstim++;
    cc->stim_tgt[k] = tgt;
    if (flags & SQ_SG_DAC) cc->stim_dac = 1;
    return emit_step(cc, sec, SQ_K_STIM, (uint16_t)k, t->line, t->col, 0, off, 0, NULL);
}

/* At a fault set's name in quotes (fault_on, fault_off, fault_active): its index. */
static int fs_ref(cc_t *cc, unsigned *k)
{
    const seq_tok_t t = cc->tok;
    if (t.k != TK_STR) return syntax(cc, "a fault set's name in quotes");
    const int n = seq_lex_string(&cc->lx, &t, cc->tmp, CC_TMP - 1u);
    cc->tmp[n < 0 ? 0 : n] = 0;
    for (unsigned i = 0; i < cc->nfs; i++)
        if (n >= 0 && !strcmp(cc->fs_name[i], (const char *)cc->tmp)) { *k = i; return advance(cc); }
    return fail_tok(cc, SEQ_E_SYNTAX, &t, F("there is no fault set named \""), (const char *)cc->tmp, F("\""),
                    F("declare it before the body: with fault_set(\"name\"): ..."));
}

/* fault_set(name, when=, until=, duration=, every=, confirm=): a when= or until= is a monitor (SQ_MON_SWITCH) on a GPIO
   or ADC read, sampled every `every`; its MON step goes first in the body (fs_mon_steps), its condition after the body. */
static int fs_kwargs(cc_t *cc, unsigned k)
{
    uint16_t every = SQ_NONE, confirm = SQ_NONE;
    uint8_t m0 = cc->fsm_n, cond = 0, ecnd = 0;
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        seq_tok_t nx;
        if (cc->tok.k != TK_NAME || peek(cc, &nx) != 0 || nx.k != TK_OP || nx.op != LX_ASSIGN)
            return fail_s(cc, &cc->tok, F("fault_set() takes its name, then when=, until=, duration=, every= and confirm="),
                            F("with fault_set(\"x\", when=bp.gpio(\"LA13\").read() == 1, duration=5 * ms):"));
        char an[16] = "";
        const seq_tok_t at = cc->tok;
        tok_text(cc, &at, an, sizeof(an));
        TRY(advance(cc)); TRY(advance(cc));
        const int when = !strcmp(an, "when");
        if (when || !strcmp(an, "until")) {
            if ((cond | ecnd) & (when ? 1u : 2u)) return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F("= is given twice"), NULL, NULL);
            const int ek = edge_form(cc);
            if (ek < 0) return -1;
            if (ek) {   /* rising(pin), falling(pin), edge(pin): the gateware's edge latch (prepare checks the rules) */
                for (unsigned i = 0; i < cc->nfs; i++)
                    if (i != k && cc->fs_eflags[i]) {
                        fail_m(cc, SEQ_E_FSET, &at, F("only one fault set of a sequence can be switched by an edge (the pod has one edge latch)"),
                                 F("switch the other set with a sampled condition, for example when=bp.gpio(\"LA13\").read() == 1"));
                        cat(cc->err->bp, sizeof(cc->err->bp), "latch_in_use", NULL, NULL, NULL);
                        return -1;
                    }
                TRY(advance(cc)); TRY(advance(cc));
                ety_t pty;
                TRY(parse_expr(cc, &pty, &cc->fs_epin[k][when ? 0 : 1]));
                TRY(expect_op(cc, LX_RP, "`)`"));
                if (pty.defer) return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F("='s pin must be known before the run"), NULL, F("rising(\"LA13\")"));
                cc->fs_eflags[k] |= (uint8_t)(ek << (when ? 0 : 2));
                ecnd |= when ? 1u : 2u;
                continue;
            }
            if (is_kw(cc, &cc->tok, "can_frame"))
                return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("a fault set switched by can_frame() comes in a later firmware"), F("use bp.can.wait_for(...) then fault_on(...)"));
            if (cc->nmon >= SQ_MON_MAX)
                return mon_fail(cc, &at, "count", "a sequence has at most 4 monitors (a fault set's when= and until= count)", NULL, "use fewer monitors or conditions");
            cond |= when ? 1u : 2u;
            const unsigned km = cc->nmon++, j = cc->fsm_n++;
            pos_save(cc, &cc->mon_at[km]);
            cc->mon_pl[km] = cc->npl++;
            TRY(skip_arg(cc));
            cc->fsm_k[j] = (uint8_t)km;
            cc->fsm_flags[j] = (uint8_t)(SQ_MON_SWITCH | SQ_SF_WHOLE | (when ? SQ_SF_WHEN : 0u) | (k << 4));
            cc->fsm_args[j][2] = cc->fs_name_off[k];
            cc->fsm_line[j] = at.line;
            cc->fsm_col[j] = at.col;
            continue;
        }
        if (!strcmp(an, "repeat"))
            return fail_m(cc, SEQ_E_NOT_YET, &at, F("fault_set(repeat=True) comes in a later firmware"), F("switch the set again with fault_on() from the body"));
        if (strcmp(an, "duration") && strcmp(an, "every") && strcmp(an, "confirm"))
            return fail_tok(cc, SEQ_E_SYNTAX, &at, F("fault_set() has no argument `"), an, F("`"), F("fault_set(name, when=, until=, duration=, every=, confirm=)"));
        ety_t ty;
        uint16_t x;
        TRY(parse_expr(cc, &ty, &x));
        if (!is_arith_ty(ty.ty) || ty.defer)
            return fail_tok(cc, SEQ_E_SYNTAX, &at, an, F(" must be a number known before the run"), NULL, an[0] == 'c' ? F("confirm=2") : F("use units: duration=5 * ms"));
        if (an[0] == 'd') cc->fs_dur[k] = x;
        else if (an[0] == 'e') every = x;
        else confirm = x;
    }
    if ((every != SQ_NONE || confirm != SQ_NONE) && !cond)
        return fail_s(cc, &cc->tok, F("every= and confirm= go with a sampled when= or until="), NULL);
    for (unsigned j = m0; j < cc->fsm_n; j++) { cc->fsm_args[j][0] = every; cc->fsm_args[j][1] = confirm; }
    return 0;
}

/* The sets' when= and until= monitors: their MON steps, first in the body. */
static int fs_mon_steps(cc_t *cc)
{
    for (unsigned j = 0; j < cc->fsm_n; j++) {
        const unsigned km = cc->fsm_k[j];
        TRY(emit_step(cc, SQ_SEC_BODY, SQ_K_MON, (uint16_t)km, cc->fsm_line[j], cc->fsm_col[j], cc->fsm_flags[j], SQ_NONE, 3, cc->fsm_args[j]));
        cc->mon_rec[km] = cc->last_rec;
    }
    return 0;
}

/* At `with fault_set`: its name (when=, until=, duration= and repeat= come later), the block saved for emit_deferred. */
static int parse_fset_decl(cc_t *cc)
{
    const seq_tok_t t = cc->tok;
    TRY(advance(cc)); TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    const seq_tok_t nt = cc->tok;
    if (nt.k != TK_STR) return syntax(cc, "the fault set's name in quotes");
    const int n = seq_lex_string(&cc->lx, &nt, cc->tmp, CC_TMP - 1u);
    if (n < 1 || n > (int)SQ_FSET_NAME) return fail_s(cc, &nt, F("a fault set's name has 1 to 15 characters"), NULL);
    cc->tmp[n] = 0;
    if (cc->nfs >= SQ_FSET_MAX) {
        fail_m(cc, SEQ_E_FSET, &t, F("a sequence has at most 4 fault sets"), F("join faults that switch together into one set"));
        cat(cc->err->bp, sizeof(cc->err->bp), "too_many", NULL, NULL, NULL);
        return -1;
    }
    for (unsigned i = 0; i < cc->nfs; i++)
        if (!strcmp(cc->fs_name[i], (const char *)cc->tmp)) return fail_tok(cc, SEQ_E_SYNTAX, &nt, F("the fault set \""), (const char *)cc->tmp, F("\" is declared twice"), F("give each set its own name"));
    const unsigned k = cc->nfs++;
    memcpy(cc->fs_name[k], cc->tmp, (size_t)n + 1u);
    TRY(const_str(cc, cc->tmp, (size_t)n, &cc->fs_name_off[k]));
    TRY(advance(cc));
    cc->fs_dur[k] = SQ_NONE;
    cc->fs_epin[k][0] = cc->fs_epin[k][1] = SQ_NONE;
    cc->fs_eflags[k] = 0;
    TRY(fs_kwargs(cc, k));
    TRY(expect_op(cc, LX_RP, "`)`"));
    cc->fs_line[k] = t.line;
    cc->fs_nsyms[k] = cc->nsyms;
    cc->fs_pl[k] = cc->npl++;
    pos_save(cc, &cc->fs_at[k]);
    return skip_suite(cc);
}

/* A set's restores, in reverse order of its actions: a pin back to its state before the switch-on (gpio.release marked
   RESTORE: prepare writes that state), a sensor's faults cleared, a CAN rule removed. */
static int fs_restores(cc_t *cc, uint16_t line, uint16_t col)
{
    static const char *const kn[] = { "gpio.release", "sensor.fault_clear", "can.fault_remove" };
    for (unsigned j = cc->fs_n; j-- > 0;) {
        const uint8_t *a = cc->out + cc->fs_rec[j];
        const char *on = k_seq_names[sq_u16(a + 6)].name;
        const unsigned w = on[0] == 'g' ? 0u : on[0] == 's' ? 1u : 2u;
        const uint16_t sl[3] = { sq_u16(a + 16), w == 2u ? sq_u16(a + 18) : 0u, w == 2u ? sq_u16(a + 28) : 0u };   /* pin, instance or id; action; ext */
        TRY(emit_step(cc, SQ_SEC_FSET, SQ_K_CALL, (uint16_t)seq_builtin_find(kn[w]), line, col, w ? 0u : SQ_SF_RESTORE, 0, w == 2u ? 3u : 1u, sl));
    }
    return 0;
}

/* After the body: each task's block (section task, ended by TASK_END), each monitor's condition (its reads in section mon,
   then the MON step's expr), then safe_state. */
static int emit_deferred(cc_t *cc)
{
    cc_pos_t here;
    pos_save(cc, &here);
    const uint8_t ns = cc->nsyms, flowed = cc->flowed;
    cc->npl = 0xFFu;   /* names bound from here on (in the tasks, calls' parameters) are the blocks' own */
    for (unsigned k = 0; k < cc->ntask; k++) {
        /* the names as they were at the task: the ones bound later are hidden (their first letter kept aside) */
        uint8_t keep[CC_SYMS][5], first[CC_SYMS];
        for (unsigned i = 0; i < ns; i++) {
            memcpy(keep[i], &cc->syms[i].is_param, 4); keep[i][4] = cc->syms[i].gone;
            first[i] = (uint8_t)cc->syms[i].name[0];
            if (i < cc->task_nsyms[k]) { memcpy(&cc->syms[i].is_param, cc->task_sym[k][i], 4); cc->syms[i].gone = cc->task_sym[k][i][4]; }
            else cc->syms[i].name[0] = '\0';
        }
        pos_load(cc, &cc->task_at[k]);
        set_id(cc, cc->task_rec[k], cc->nsteps);
        cc->flowed = 0;
        TRY(parse_suite(cc, SQ_SEC_TASK));
        TRY(emit_step(cc, SQ_SEC_TASK, SQ_K_TASK_END, (uint16_t)k, cc->task_line[k], cc->task_col[k], 0, SQ_NONE, 0, NULL));
        cc->nsyms = ns;
        for (unsigned i = 0; i < ns; i++) { memcpy(&cc->syms[i].is_param, keep[i], 4); cc->syms[i].gone = keep[i][4]; cc->syms[i].name[0] = (char)first[i]; }
    }
    cc->flowed = flowed;
    for (unsigned k = 0; k < cc->nmon; k++) {
        pos_load(cc, &cc->mon_at[k]);
        cc->cur_pl = cc->mon_pl[k];
        const seq_tok_t t = cc->tok;
        if (is_kw(cc, &cc->tok, "lambda")) { TRY(advance(cc)); TRY(expect_op(cc, LX_COLON, "`:` after lambda")); }
        const uint16_t s0 = cc->nsteps;
        cc->sec = SQ_SEC_MON;
        uint16_t e;
        TRY(parse_cond(cc, &e, 0));
        if (!is_op(cc, LX_COMMA) && !is_op(cc, LX_RP)) return syntax(cc, "`,` or `)` after the condition");
        if (cc->nsteps == s0) return mon_fail(cc, &t, "kind", "a monitor's condition needs a read", NULL, "monitor(bp.gpio(\"ESTOP\").read() == 1, every=100 * us)");
        if ((unsigned)(cc->nsteps - s0) > SQ_MON_READS) return mon_fail(cc, &t, "kind", "a monitor's condition reads at most two values", NULL, "split it into two monitors");
        set_expr(cc, cc->mon_rec[k], e);
    }
    if (cc->has_safe) {
        pos_load(cc, &cc->safe_at);
        const uint8_t ns = cc->nsyms, lvl = cc->lvl;
        cc->nsyms = cc->safe_nsyms;   /* the names known where it is written */
        cc->cur_pl = cc->safe_pl;
        TRY(parse_suite(cc, SQ_SEC_SAFE));
        cc->nsyms = ns;
        cc->lvl = lvl;
    }
    for (unsigned k = 0; k < cc->nfs; k++) {   /* section 6: FSET, its actions, FSET_OFF, its restores */
        pos_load(cc, &cc->fs_at[k]);
        const uint8_t ns = cc->nsyms;
        cc->nsyms = cc->fs_nsyms[k];
        cc->cur_pl = cc->fs_pl[k];
        const uint16_t fa[3] = { cc->fs_dur[k], cc->fs_epin[k][0], cc->fs_epin[k][1] };
        TRY(emit_step(cc, SQ_SEC_FSET, SQ_K_FSET, (uint16_t)k, cc->fs_line[k], 1, cc->fs_eflags[k], cc->fs_name_off[k],
                      cc->fs_eflags[k] ? 3u : cc->fs_dur[k] != SQ_NONE ? 1u : 0u, fa));
        cc->fs_n = 0;
        cc->fs_in = 1;
        TRY(parse_suite(cc, SQ_SEC_FSET));
        cc->fs_in = 0;
        cc->nsyms = ns;
        if (!cc->fs_n) {
            fail4(cc, SEQ_E_FSET, cc->fs_line[k], 1, F("the fault set \""), cc->fs_name[k], F("\" has no action"), F("put the faults it switches in its block"));
            cat(cc->err->bp, sizeof(cc->err->bp), "action", NULL, NULL, NULL);
            return -1;
        }
        TRY(emit_step(cc, SQ_SEC_FSET, SQ_K_FSET_OFF, (uint16_t)k, cc->fs_line[k], 1, 0, SQ_NONE, 0, NULL));
        TRY(fs_restores(cc, cc->fs_line[k], 1));
    }
    pos_load(cc, &here);
    cc->cur_pl = 0xFFu;
    return 0;
}

/* ---- functions the sequence calls (B1): each call is a copy of the function's body, at the call ---- */

static int skip_annotation(cc_t *cc);

/* Every function at the top level of the source, with a lexer of its own (a look ahead): the last is the sequence, the
   others are functions it may call. A lexer error ends the scan (the parse reports it where it reaches it). */
CC_NOINLINE static int scan_fns(cc_t *cc)
{
    seq_lex_t lx;
    seq_tok_t t;
    seq_lex_init(&lx, cc->lx.src, cc->lx.len);
    int depth = 0, start = 1;
    for (;;) {
        seq_lex_next(&lx, &t);
        if (t.k == TK_EOF || t.k == TK_ERR) return 0;
        if (t.k == TK_INDENT || t.k == TK_DEDENT) { depth += t.k == TK_INDENT ? 1 : -1; continue; }
        if (t.k == TK_NL) { start = 1; continue; }
        const int top = start && depth == 0;
        start = 0;
        if (!top || !is_kw(cc, &t, "def")) continue;
        cc_fn_t fn = { (uint16_t)t.pos, t.line, 0, 0, 0, 0 };
        seq_lex_next(&lx, &t);
        if (t.k != TK_NAME) return 0;
        fn.name = (uint16_t)t.pos; fn.nlen = (uint8_t)t.len;
        const seq_tok_t nt = t;
        seq_lex_next(&lx, &t);
        if (t.k == TK_OP && t.op == LX_LP) {
            seq_lex_next(&lx, &t);
            if (t.k == TK_NAME) { fn.pod = (uint16_t)t.pos; fn.plen = (uint8_t)t.len; }
        }
        for (unsigned f = 0; f < cc->nfn; f++)
            if (cc->fn[f].nlen == fn.nlen && !memcmp(cc->lx.src + cc->fn[f].name, cc->lx.src + fn.name, fn.nlen)) {
                char nm[SQ_NAME_MAX];
                tok_text(cc, &nt, nm, sizeof(nm));
                return fail_tok(cc, SEQ_E_SYNTAX, &nt, F("the function `"), nm, F("` is defined twice"), F("rename one of them"));
            }
        if (cc->nfn >= CC_FUNCS)
            return fail_m(cc, SEQ_E_TOO_MANY_STEPS, &nt, F("too many functions: at most 8 in one source"),
                            F("join small functions, or split the sequence"));
        cc->fn[cc->nfn++] = fn;
        if (t.k == TK_EOF || t.k == TK_ERR) return 0;
        if (t.k == TK_NL) start = 1;
    }
}

/* The lexer at function f's `def` (column 1 of its line: nothing of the lexer's state carries over). */
static int fn_goto(cc_t *cc, unsigned f)
{
    seq_lex_init(&cc->lx, cc->lx.src, cc->lx.len);
    cc->lx.pos = cc->fn[f].def;
    cc->lx.line = cc->fn[f].line;
    cc->have_nxt = 0;
    return advance(cc);
}

/* The pod's name in function f (its first parameter). */
static void pod_load(cc_t *cc, unsigned f)
{
    const unsigned n = cc->fn[f].plen < SQ_NAME_MAX ? cc->fn[f].plen : SQ_NAME_MAX - 1u;
    memcpy(cc->pod, cc->lx.src + cc->fn[f].pod, n);
    cc->pod[n] = '\0';
}

/* The function named by token t (a name that is not a local, parameter or variable here): its index, else -1. */
static int fn_find(cc_t *cc, const seq_tok_t *t)
{
    if (t->k != TK_NAME) return -1;
    for (unsigned f = 0; f < cc->nfn; f++)
        if (cc->fn[f].nlen == t->len && !memcmp(cc->lx.src + cc->fn[f].name, cc->lx.src + t->pos, t->len)) {
            char nm[SQ_NAME_MAX];
            tok_text(cc, t, nm, sizeof(nm));
            return sym_find(cc, nm) ? -1 : (int)f;
        }
    return -1;
}

/* At cc->tok: a call of a function of the source (its name, then `(`)? *f its index, else -1. */
static int fn_call_at(cc_t *cc, int *f)
{
    *f = fn_find(cc, &cc->tok);
    if (*f < 0) return 0;
    seq_tok_t nx;
    TRY(peek(cc, &nx));
    if (!(nx.k == TK_OP && nx.op == LX_LP)) *f = -1;
    return 0;
}

/* A call's refusal: why (CF_*) picks the message, s (sl bytes of the source, or a string when sl is 0, NULL: the called
   function's name) the name in it. */
enum { CF_SELF, CF_POD, CF_LACKS, CF_TWICE, CF_MANY, CF_NOPARAM, CF_NOVALUE, CF_UNUSED };
static const struct { uint8_t code; const char *pre, *post, *fix; } k_cf[] = {
    { SEQ_E_NOT_YET, "`", "` calls itself: recursion is not supported in sequences", "repeat with a for or while loop" },
    { SEQ_E_SYNTAX, "pass the pod first: `", "(bp, ...)`", NULL },
    { SEQ_E_SYNTAX, "the call lacks the argument `", "`", "pass it by position or by name" },
    { SEQ_E_SYNTAX, "the argument `", "` is given twice (by position and by name)", NULL },
    { SEQ_E_SYNTAX, "too many arguments for `", "`", NULL },
    { SEQ_E_SYNTAX, "no parameter `", "` in the called function", NULL },
    { SEQ_E_SYNTAX, "`", "` returns no value", "end the function with return <value>" },
    { SEQ_E_SYNTAX, "`", "` is never called: the sequence is the source's last function", "call it from the sequence, or remove it" },
};
CC_NOINLINE static int call_fail(cc_t *cc, const seq_tok_t *at, unsigned f, unsigned why, const char *s, unsigned sl)
{
    char nm[SQ_NAME_MAX];
    if (!s) { s = cc->lx.src + cc->fn[f].name; sl = cc->fn[f].nlen; }
    if (!sl) sl = (unsigned)strlen(s);
    if (sl >= SQ_NAME_MAX) sl = SQ_NAME_MAX - 1u;
    memcpy(nm, s, sl);
    nm[sl] = '\0';
    return fail_tok(cc, k_cf[why].code, at, k_cf[why].pre, nm, k_cf[why].post, k_cf[why].fix);
}

/* A call's arguments, after the pod up to `)`: each bound to a new local, where the call is (a read in one is a step
   before the call). The caller's names cannot change while the called body runs (it cannot see them), so a local holds
   the value of a variable too. *na: how many, *npos: how many by position (they come first). */
CC_NOINLINE static int call_args(cc_t *cc, unsigned *na, unsigned *npos)
{
    *na = 0; *npos = 0;
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        if (*na >= SQ_PARAMS_MAX - 1u)
            return fail_m(cc, SEQ_E_TOO_MANY_STEPS, &cc->tok, F("too many arguments (at most 15 after the pod)"), F("pass a list instead"));
        cc_iarg_t *a = &cc->iarg[*na];
        memset(a, 0, sizeof(*a));
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (cc->tok.k == TK_NAME && nx.k == TK_OP && nx.op == LX_ASSIGN) {
            a->kpos = (uint16_t)cc->tok.pos; a->klen = (uint8_t)cc->tok.len;
            TRY(advance(cc)); TRY(advance(cc));
        } else if (*na > *npos) return fail_s(cc, &cc->tok, F("a positional argument after a keyword argument"), F("put the positional arguments first"));
        else (*npos)++;
        ety_t ty;
        uint16_t e;
        cc->hoist = 1;
        TRY(parse_expr(cc, &ty, &e));
        cc->hoist = 0;
        if (cc->exn == 2u && cc->ex[0] == SQ_OP_L) a->idx = cc->ex[1];   /* a local as it is: no link more in its chain */
        else TRY(new_local(cc, e, &a->idx));
        a->ty = ty.ty; a->defer = ty.defer;
        (*na)++;
    }
    return expect_op(cc, LX_RP, "`)`");
}

/* Function f's def line, at its `(` after the pod: each parameter bound to its argument (cc->iarg) or its default.
   t: the call, for the errors. */
CC_NOINLINE static int call_params(cc_t *cc, const seq_tok_t *t, unsigned f, unsigned na, unsigned npos)
{
    uint16_t seen = 0;
    unsigned np = 0;
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        if (is_op(cc, LX_STAR) || is_op(cc, LX_POW))
            return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("*args and **kwargs are not supported in sequences yet"), F("list the parameters by name"));
        if (cc->tok.k != TK_NAME) return syntax(cc, "a parameter name");
        const seq_tok_t pt = cc->tok;
        char pn[SQ_NAME_MAX];
        tok_text(cc, &pt, pn, sizeof(pn));
        if (sym_find(cc, pn) || !strcmp(pn, cc->pod)) return fail_tok(cc, SEQ_E_SYNTAX, &pt, F("the parameter `"), pn, F("` is declared twice"), NULL);
        TRY(advance(cc));
        if (is_op(cc, LX_COLON)) TRY(skip_annotation(cc));
        int kw = -1;
        for (unsigned k = npos; kw < 0 && k < na; k++)
            if (cc->iarg[k].klen == pt.len && !memcmp(cc->lx.src + cc->iarg[k].kpos, pn, pt.len)) kw = (int)k;
        if (np < npos && kw >= 0) return call_fail(cc, t, f, CF_TWICE, pn, 0);
        const int ai = np < npos ? (int)np : kw;
        uint8_t li = ai >= 0 ? cc->iarg[ai].idx : 0, pty = ai >= 0 ? cc->iarg[ai].ty : SQ_TY_ANY, pdef = ai >= 0 ? cc->iarg[ai].defer : 0;
        if (is_op(cc, LX_ASSIGN)) {
            TRY(advance(cc));
            ety_t dty;
            seq_val_t v;
            TRY(parse_const(cc, &dty, &v));
            if (ai < 0) {   /* the default */
                uint16_t k, e;
                TRY(const_val(cc, &v, &k));
                uint8_t *r = rec_new(cc, SQ_REC_EXPR, 0, 4, &e);
                if (!r) return -1;
                r[4] = SQ_OP_K; r[5] = (uint8_t)k; r[6] = (uint8_t)(k >> 8); r[7] = SQ_OP_END;
                TRY(new_local(cc, e, &li));
                pty = v.t;
            }
        } else if (ai < 0) return call_fail(cc, t, f, CF_LACKS, pn, 0);
        if (ai >= 0) seen |= (uint16_t)(1u << ai);
        TRY(bind_name(cc, &pt, pn, li, pty, pdef));
        np++;
    }
    TRY(expect_op(cc, LX_RP, "`)`"));
    if (is_op(cc, LX_ARROW)) { TRY(advance(cc)); if (cc->tok.k != TK_NAME) return syntax(cc, "a type name"); TRY(advance(cc)); }
    for (unsigned k = 0; k < na; k++)
        if (!((seen >> k) & 1u))
            return k < npos ? call_fail(cc, t, f, CF_MANY, NULL, 0) : call_fail(cc, t, f, CF_NOPARAM, cc->lx.src + cc->iarg[k].kpos, cc->iarg[k].klen);
    return 0;
}

/* The call of function f at cc->tok (a statement, `v = f(bp, ...)` or `return f(bp, ...)`). The arguments are bound
   first, where the call is; then the function's body is parsed here, with its parameters bound to them and the caller's
   names hidden, and the parse goes on after the call. *ret: what its `return` gives (an EXPR record), SQ_NONE when it
   returns nothing; *rty its type. Each call level holds this frame, parse_stmt's and parse_suite's on the pod's stack
   (about 100 bytes more than a block level): keep it small (the caller's place is in cc->ret_at). */
CC_NOINLINE static int inline_call(cc_t *cc, uint8_t sec, unsigned f, uint16_t *ret, ety_t *rty)
{
    const seq_tok_t t = cc->tok;
    if ((cc->fn_act >> f) & 1u) return call_fail(cc, &t, f, CF_SELF, NULL, 0);
    if (cc->inl >= CC_INL || cc->lvl + cc->inl >= CC_BLOCKS)
        return fail_s(cc, &t, F("calls nest too deeply: at most 3, and 5 with the blocks around them"),
                        F("call the inner function from the sequence itself"));
    TRY(advance(cc));
    TRY(advance(cc));   /* the name and `(` */
    if (!is_kw(cc, &cc->tok, cc->pod) || sym_find(cc, cc->pod)) return call_fail(cc, &cc->tok, f, CF_POD, NULL, 0);
    TRY(advance(cc));
    unsigned na, npos;
    TRY(call_args(cc, &na, &npos));
    pos_save(cc, &cc->ret_at[cc->inl]);
    const uint8_t caller = cc->cur_fn, base = cc->sym_base, ns = cc->nsyms, il = cc->inl_lvl, ifl = cc->inl_fl, nv = cc->nvars;
    const uint16_t pret = cc->iret;
    const ety_t prty = cc->irty;
    TRY(fn_goto(cc, f));
    TRY(advance(cc));
    TRY(advance(cc));   /* `def` and the name */
    TRY(expect_op(cc, LX_LP, "`(`"));
    if (cc->tok.k != TK_NAME) return fail_s(cc, &cc->tok, F("the first parameter must be the pod, for example `bp`"), F("write def name(bp, ...):"));
    TRY(advance(cc));
    if (is_op(cc, LX_COLON)) TRY(skip_annotation(cc));
    cc->sym_base = cc->nsyms;
    cc->cur_fn = (uint8_t)f;
    pod_load(cc, f);
    cc->fn_act |= (uint8_t)(1u << f);
    cc->fn_used |= (uint8_t)(1u << f);
    TRY(call_params(cc, &t, f, na, npos));
    cc->inl++;
    cc->inl_lvl = cc->lvl;
    cc->inl_fl = cc->nfl;
    cc->iret = SQ_NONE;
    memset(&cc->irty, 0, sizeof(cc->irty));
    TRY(parse_suite(cc, sec));
    *ret = cc->iret;
    /* the variables of the function's blocks are free again after the call, but those its value reads (rty NULL: the
       value is dropped) */
    unsigned d, vt = !rty || *ret == SQ_NONE ? 0u : ex_scan(cc, *ret, &d);
    if (rty) *rty = cc->irty;
    cc->nvars = (uint8_t)(vt > nv ? vt : nv);
    cc->inl--;
    cc->inl_lvl = il; cc->inl_fl = ifl;
    cc->iret = pret; cc->irty = prty;
    cc->fn_act &= (uint8_t)~(1u << f);
    cc->nsyms = ns;
    cc->sym_base = base;
    cc->cur_fn = caller;
    pod_load(cc, caller);
    pos_load(cc, &cc->ret_at[cc->inl]);
    return 0;
}

/* `f(bp, ...)` as a value (`v = f(...)`, `return f(...)`): the call must be all of it. need: it must return a value. Off
   parse_stmt's frame (each block level holds one). */
CC_NOINLINE static int inline_value(cc_t *cc, uint8_t sec, unsigned f, uint16_t *e, ety_t *ty, int need)
{
    const seq_tok_t ft = cc->tok;
    TRY(inline_call(cc, sec, f, e, ty));
    if (cc->tok.k != TK_NL && cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF)
        return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("a function's result is used on its own here"),
                        F("assign it first (v = f(bp, ...)), then compute with v"));
    if (need && *e == SQ_NONE) return call_fail(cc, &ft, f, CF_NOVALUE, NULL, 0);
    return 0;
}

/* `f(bp, ...)` as a statement (what it returns is dropped). */
CC_NOINLINE static int call_stmt(cc_t *cc, uint8_t sec, unsigned f)
{
    uint16_t re;
    TRY(inline_call(cc, sec, f, &re, NULL));
    return expect_nl(cc);
}

/* `return`: the section's end (a RETURN step), or in a called function its value for the caller (then it must be the
   function's last statement, at its top level). Off parse_stmt's frame. */
CC_NOINLINE static int parse_return(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    if (cc->inl && cc->lvl != cc->inl_lvl)
        return fail_m(cc, SEQ_E_NOT_YET, t, F("`return` inside a block of a called function is not supported yet"),
                        F("assign it in the block, return it at the end"));
    if (!cc->inl && sec == SQ_SEC_SETUP) return fail_s(cc, t, F("`return` is not allowed in prepare()"), F("return from the body or from finally"));
    TRY(advance(cc));
    const int bare = cc->tok.k == TK_NL || cc->tok.k == TK_DEDENT || cc->tok.k == TK_EOF;
    if (!cc->inl && sec == SQ_SEC_TASK && !bare)
        return fail_s(cc, t, F("`return` in a task ends the task; it has no value"), F("write a bare return, or return the value from the body"));
    uint16_t e = SQ_NONE;
    ety_t ty;
    memset(&ty, 0, sizeof(ty));
    int f = -1;
    if (!bare) TRY(fn_call_at(cc, &f));
    if (bare) {
        /* nothing to return */
    } else if (f >= 0) {   /* return f(bp, ...): its value (none: as a bare return) */
        TRY(inline_value(cc, sec, (unsigned)f, &e, &ty, 0));
    } else if (cc->tok.k == TK_NAME && is_kw(cc, &cc->tok, cc->pod) && !sym_find(cc, cc->pod) && read_alone(cc)) {
        uint8_t li;
        TRY(parse_call(cc, sec, 1, &li));
        uint8_t *r = rec_new(cc, SQ_REC_EXPR, SQ_EF_DEFER, 4, &e);
        if (!r) return -1;
        r[4] = SQ_OP_L; r[5] = li; r[6] = SQ_OP_END;
        ty.ty = SQ_TY_NUM; ty.defer = 1;
    } else {
        cc->hoist = 1;
        TRY(parse_expr(cc, &ty, &e));
        cc->hoist = 0;
    }
    if (cc->inl) { cc->iret = e; cc->irty = ty; }
    else TRY(emit_step(cc, sec, SQ_K_RETURN, 0, t->line, t->col, 0, e, 0, NULL));
    if (cc->tok.k != TK_NL && cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) return syntax(cc, "the end of the line");
    TRY(expect_nl(cc));
    if (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF)
        return fail_s(cc, &cc->tok, F("`return` must be the last statement of its block"),
                        F("move the code before the return"));
    return 0;
}

/* print(...) and log(...) (B2): a PRINT step with up to 8 values (EXPR records); the executor keeps the numbers as they
   are then (at most 4), the result writer formats the rest. Not in safe_state or a fault set (parse_stmt refuses it
   there). Off parse_stmt's frame. */
/* The operator of `name op= value` (+, -, *, /), 0 for another token. */
CC_NOINLINE static uint8_t aug_op(const cc_t *cc, const seq_tok_t *nx)
{
    if (nx->k != TK_OP || nx->op != LX_OTHER || nx->len != 2 || cc->lx.src[nx->pos + 1] != '=') return 0;
    switch (cc->lx.src[nx->pos]) {
    case '+': return SQ_OP_ADD;
    case '-': return SQ_OP_SUB;
    case '*': return SQ_OP_MUL;
    case '/': return SQ_OP_DIV;
    default: return 0;
    }
}

/* name op= value: the expression name op (value), the name compiled from its place before the operator. */
CC_NOINLINE static int aug_expr(cc_t *cc, const cc_pos_t *at_name, uint8_t op, ety_t *ty, uint16_t *off)
{
    cc->exn = 0; cc->sp = 0; cc->nest = cc->nest_base;
    const seq_tok_t vt = cc->tok;
    cc_pos_t here;
    pos_save(cc, &here);
    pos_load(cc, at_name);
    ety_t lt;
    memset(&lt, 0, sizeof(lt));
    TRY(parse_leaf(cc, &lt));
    pos_load(cc, &here);
    TRY(num_at(cc, at_name->tok.line, at_name->tok.col, &lt));
    const uint16_t rb = cc->exn;
    cc->hoist = 1;
    TRY(parse_bin(cc, ty, P_OR));
    cc->hoist = 0;
    TRY(no_lg(cc, ty));
    TRY(num_at(cc, vt.line, vt.col, ty));
    if (op == SQ_OP_DIV && !nonzero_k(cc, rb, 0)) ty->mf = 1;   /* by a value that can be 0 */
    TRY(op_at(cc, vt.line, vt.col, op));
    cc->sp--;
    ty->ty = SQ_TY_NUM; ty->defer |= lt.defer; ty->mf |= lt.mf; ty->bo = 0; ty->lg = 0;
    uint8_t *r = rec_new(cc, SQ_REC_EXPR, ty->defer ? SQ_EF_DEFER : 0, (uint32_t)cc->exn + 1u, off);
    if (!r) return -1;
    memcpy(r + 4, cc->ex, cc->exn);
    return 0;
}

/* assert cond, "message" is check(cond, "message"); without a message the condition's text is the message. */
CC_NOINLINE static int parse_assert(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    TRY(advance(cc));
    const seq_tok_t ct = cc->tok;
    uint16_t e, m;
    TRY(parse_cond(cc, &e, 0));
    if (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (cc->tok.k != TK_STR) return fail_s(cc, &cc->tok, F("the message of an assert in a sequence must be a plain string"), F("write assert cond, \"what went wrong\""));
        TRY(parse_string_literal(cc, &m));
    } else {   /* the condition's own text (up to the line's end outside brackets), its blanks folded */
        const char *a = cc->lx.src + ct.pos, *const end = cc->lx.src + cc->lx.len;
        size_t n = 0;
        int depth = 0;
        char q = 0;
        for (; a < end && n < CC_TMP - 1u; a++) {
            if (q) { if (*a == q) q = 0; }
            else if (*a == '"' || *a == '\'') q = *a;
            else if (*a == '(' || *a == '[') depth++;
            else if (*a == ')' || *a == ']') depth--;
            else if (depth <= 0 && (*a == '\n' || *a == '#')) break;
            const char ch = *a == '\n' || *a == '\t' || *a == '\r' || *a == '\\' ? ' ' : *a;
            if (ch == ' ' && (!n || cc->tmp[n - 1] == ' ')) continue;
            cc->tmp[n++] = (uint8_t)ch;
        }
        while (n && cc->tmp[n - 1] == ' ') n--;
        TRY(const_str(cc, cc->tmp, n, &m));
    }
    TRY(emit_step(cc, sec, SQ_K_CHECK, m, t->line, t->col, 0, e, 0, NULL));
    return expect_nl(cc);
}

CC_NOINLINE static int parse_print(cc_t *cc, uint8_t sec, const seq_tok_t *t)
{
    uint16_t a[8];
    unsigned n = 0, nn = 0;
    while (!is_op(cc, LX_RP)) {
        ety_t ty;
        uint16_t e;
        const seq_tok_t at = cc->tok;
        cc->hoist = 1;
        TRY(parse_expr(cc, &ty, &e));
        cc->hoist = 0;
        if ((is_arith_ty(ty.ty) && ++nn > 4u) || n >= 8u)
            return fail_s(cc, &at, F("print() takes at most 8 values, 4 of them numbers"), F("split it into two prints"));
        a[n++] = e;
        if (!is_op(cc, LX_COMMA)) break;
        TRY(advance(cc));
    }
    TRY(expect_op(cc, LX_RP, "`)`"));
    cc->nprint = 1;
    return emit_step(cc, sec, SQ_K_PRINT, 0, t->line, t->col, 0, SQ_NONE, n, a);
}

static int parse_stmt(cc_t *cc, uint8_t sec)
{
    const seq_tok_t t = cc->tok;
    cc->sec = sec;
    cc->hoist = 0;
    if (t.k == TK_INDENT) return fail_s(cc, &t, F("unexpected indent"), F("indent only after a line that ends with `:`"));
    if (t.k == TK_STR) {              /* a string statement, like a docstring: nothing to do */
        uint16_t off;
        TRY(parse_string_literal(cc, &off));
        return expect_nl(cc);
    }
    if (t.k != TK_NAME) return syntax(cc, "a statement");
    TRY(check_unsup(cc));
    char name[SQ_NAME_MAX];
    tok_text(cc, &t, name, sizeof(name));
    if (!strcmp(name, "assert") && sec != SQ_SEC_FSET && sec != SQ_SEC_SAFE && !sym_find(cc, name)) return parse_assert(cc, sec, &t);
    if (sec == SQ_SEC_FSET && !is_kw(cc, &t, "pass") && !(is_kw(cc, &t, cc->pod) && !sym_find(cc, name))) {
        fail_tok(cc, SEQ_E_FSET, &t, F("a fault set's block holds only fault actions on `"), cc->pod, F("`"),
                 F("no waits, conditions or assignments: the set switches its actions on and off together"));
        cat(cc->err->bp, sizeof(cc->err->bp), "action", NULL, NULL, NULL);
        return -1;
    }
    {   /* a call of another function of the source: its body here (not in a fault set: refused above) */
        int f;
        TRY(fn_call_at(cc, &f));
        if (f >= 0) return call_stmt(cc, sec, (unsigned)f);
    }
    if (sec == SQ_SEC_SAFE && !is_kw(cc, &t, "pass") && !(is_kw(cc, &t, "sleep") && !sym_find(cc, name)) && !(is_kw(cc, &t, cc->pod) && !sym_find(cc, name)) &&
        !((is_kw(cc, &t, "fault_off") || is_kw(cc, &t, "fault_on") || is_kw(cc, &t, "stimulus_stop")) && !sym_find(cc, name)))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("safe_state() holds only calls on `"), cc->pod, F("` and sleep()"),
                        F("no conditions, loops, waits, checks or assignments: it runs straight through on a trip"));
    if (is_kw(cc, &t, "monitor") && !sym_find(cc, name)) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_LP) {
            if (cc->inl) return fail_m(cc, SEQ_E_NOT_YET, &t, F("monitor() in a called function is not supported yet"), F("put the monitor in the sequence's own body"));
            if (sec == SQ_SEC_BODY && (cc->lvl != 0u || cc->body_steps))
                return fail_s(cc, &t, F("monitor() as a statement must come first in the body (it watches the whole body)"),
                                F("move it to the top of the try: block, or use with monitor(...): around the steps it watches"));
            TRY(parse_monitor(cc, sec, &t, 1));
            return expect_nl(cc);
        }
    }

    if (is_kw(cc, &t, "if")) { cc->flowed = 1; TRY(prescan_block(cc)); return parse_if(cc, sec); }
    if (is_kw(cc, &t, "elif") || is_kw(cc, &t, "else"))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` without an `if` before it"), F("indent it under the same level as its if"));
    if (is_kw(cc, &t, "for")) { cc->flowed = 1; TRY(prescan_block(cc)); return parse_for(cc, sec); }
    if (is_kw(cc, &t, "while")) { cc->flowed = 1; TRY(prescan_block(cc)); return parse_while(cc, sec); }
    if (is_kw(cc, &t, "break") || is_kw(cc, &t, "continue")) return parse_break(cc, sec, name[0] == 'c');
    if (is_kw(cc, &t, "with")) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_NAME && nx.len == 8 && !memcmp(cc->lx.src + nx.pos, "deadline", 8)) {
            if (!CC_TIMED(sec)) return fail_s(cc, &t, F("`with deadline` is for the timed body only"), F("move it into the try: block"));
            cc->flowed = 1;
            TRY(prescan_block(cc));
            TRY(advance(cc)); TRY(advance(cc));
            return parse_deadline(cc, sec, &t);
        }
        if (cc->inl && nx.k == TK_NAME && ((nx.len == 4 && !memcmp(cc->lx.src + nx.pos, "task", 4)) || (nx.len == 7 && !memcmp(cc->lx.src + nx.pos, "monitor", 7))))
            return fail_m(cc, SEQ_E_NOT_YET, &t, F("with task() and with monitor() in a called function are not supported yet"),
                            F("put the block in the sequence's own body; it may call the function"));
        if (nx.k == TK_NAME && nx.len == 4 && !memcmp(cc->lx.src + nx.pos, "task", 4) && !sym_find(cc, "task")) return parse_task(cc, sec, &t);
        if (nx.k == TK_NAME && nx.len == 7 && !memcmp(cc->lx.src + nx.pos, "monitor", 7) && !sym_find(cc, "monitor")) {
            TRY(advance(cc));
            const seq_tok_t mt = cc->tok;
            if (sec == SQ_SEC_BODY && (cc->lvl != cc->mon_depth || cc->nfl))
                return fail_s(cc, &t, F("`with monitor` goes at the top level of the body (not in a loop, an if or a deadline)"),
                                F("put the loop inside the monitor block"));
            TRY(parse_monitor(cc, sec, &mt, 0));
            const uint16_t k = (uint16_t)(cc->nmon - 1u);
            cc->mon_depth++;
            TRY(parse_block(cc, sec));
            cc->mon_depth--;
            return emit_step(cc, sec, SQ_K_MON_END, k, t.line, t.col, 0, SQ_NONE, 0, NULL);
        }
    }
    if (is_kw(cc, &t, "with") || is_kw(cc, &t, "try") || is_kw(cc, &t, "finally"))
        return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` is only allowed at the top of the function"),
                        F("the layout is: with prepare(): ... with safe_state(): ... then try: ... finally: ... (with deadline(), with monitor() and with task() go in the body)"));
    if (is_kw(cc, &t, "pass")) { TRY(advance(cc)); return expect_nl(cc); }

    if (is_kw(cc, &t, "return")) return parse_return(cc, sec, &t);

    if (!strcmp(name, "time")) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_DOT)
            return fail_s(cc, &t, F("time.sleep runs on the PC; use sleep(1 * ms) here"), F("sleep(...) waits on the pod, on the pod's clock"));
    }

    /* fault_on(name), fault_off(name): a step that switches a fault set */
    if (!sym_find(cc, name) && (!strcmp(name, "fault_on") || !strcmp(name, "fault_off"))) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_LP) {
            const int on = name[7] == 'n';
            if (sec == SQ_SEC_SETUP || sec == SQ_SEC_MON || (sec == SQ_SEC_SAFE && on))
                return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, sec == SQ_SEC_SAFE ? F("` is not allowed in safe_state(): it must not inject faults") : F("` is not allowed in prepare()"),
                                F("switch sets in the body, a task or finally (safe_state may switch them off)"));
            TRY(advance(cc)); TRY(advance(cc));
            unsigned k;
            TRY(fs_ref(cc, &k));
            TRY(expect_op(cc, LX_RP, "`)`"));
            TRY(emit_step(cc, sec, SQ_K_FSW, (uint16_t)k, t.line, t.col, on ? SQ_SF_ON : 0u, SQ_NONE, 0, NULL));
            return expect_nl(cc);
        }
    }

    /* stimulus(target, *segments, repeat=, name=), stimulus_stop(target) */
    if (!sym_find(cc, name) && (!strcmp(name, "stimulus") || !strcmp(name, "stimulus_stop"))) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_LP) {
            if (name[8] == '_') {
                if (sec == SQ_SEC_SETUP || sec == SQ_SEC_MON || sec == SQ_SEC_FSET)
                    return fail_s(cc, &t, F("stimulus_stop() goes in the body, a task, finally or safe_state()"), NULL);
                TRY(advance(cc)); TRY(advance(cc));
                unsigned k;
                TRY(stim_ref(cc, &k));
                TRY(expect_op(cc, LX_RP, "`)`"));
                TRY(emit_step(cc, sec, SQ_K_STIM_STOP, (uint16_t)k, t.line, t.col, 0, SQ_NONE, 0, NULL));
                return expect_nl(cc);
            }
            if (!CC_TIMED(sec))
                return fail_s(cc, &t, F("stimulus() starts in the body or a task"), F("move it into the try: block (finally may stop it)"));
            TRY(parse_stimulus(cc, sec, &t));
            return expect_nl(cc);
        }
    }

    /* sleep, at, check, fail, print, log */
    if (!sym_find(cc, name) && (!strcmp(name, "sleep") || !strcmp(name, "at") || !strcmp(name, "check") || !strcmp(name, "fail") ||
                                !strcmp(name, "print") || !strcmp(name, "log"))) {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        if (nx.k == TK_OP && nx.op == LX_LP) {
            TRY(advance(cc)); TRY(advance(cc));
            if (name[0] == 'p' || name[0] == 'l') TRY(parse_print(cc, sec, &t));
            else if (name[0] == 's' || name[0] == 'a') {
                if (sec == SQ_SEC_SETUP)
                    return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` has no effect in prepare(): prepare steps are not timed"), F("put timed steps in the body, after prepare()"));
                if (name[0] == 'a' && (cc->flowed || cc->lvl))
                    return fail_m(cc, SEQ_E_NOT_YET, &t, F("at() cannot follow or sit inside an if, for, while or deadline block yet"),
                                    F("use sleep() for the time after the block"));
                ety_t ty;
                uint16_t e;
                const seq_tok_t at = cc->tok;
                TRY(parse_expr(cc, &ty, &e));
                if (!is_arith_ty(ty.ty)) return fail_tok(cc, SEQ_E_SYNTAX, &at, F("`"), name, F("` takes a time in seconds, for example 5 * ms"), F("use units: s, ms, us, ns"));
                if (ty.defer) return fail_tok(cc, SEQ_E_SYNTAX, &at, F("`"), name, F("` needs a time that is known before the run"), F("a result read during the run cannot set a time yet"));
                TRY(expect_op(cc, LX_RP, "`)`"));
                TRY(emit_step(cc, sec, name[0] == 's' ? SQ_K_SLEEP : SQ_K_AT, 0, t.line, t.col, 0, e, 0, NULL));
            } else if (name[0] == 'c') {
                uint16_t e, m = SQ_NONE;
                TRY(parse_cond(cc, &e, 0));
                if (is_op(cc, LX_COMMA)) { TRY(advance(cc)); TRY(parse_string_literal(cc, &m)); }
                else return fail_s(cc, &cc->tok, F("check() needs a message: check(condition, \"what went wrong\")"), F("the message appears in the result and the fault report"));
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
            return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` is the pod and cannot be assigned to"), F("pick another name for the variable"));
        if (is_poll_wait(cc)) return parse_poll_wait(cc, sec);
        TRY(parse_call(cc, sec, 0, NULL));
        return expect_nl(cc);
    }

    /* name = expression; name += expression (-=, *=, /=) is name = name + (expression) */
    {
        seq_tok_t nx;
        TRY(peek(cc, &nx));
        const uint8_t aug = aug_op(cc, &nx);
        if ((nx.k == TK_OP && nx.op == LX_ASSIGN) || aug) {
            if (!strcmp(name, cc->pod))
                return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` is the pod and cannot be assigned to"), F("pick another name for the variable"));
            cc_pos_t at_name;
            pos_save(cc, &at_name);
            TRY(advance(cc)); TRY(advance(cc));
            uint8_t li;
            ety_t ty;
            uint16_t e = SQ_NONE;
            cc_sym_t *s0 = sym_find(cc, name);
            if (aug && !s0) return fail_tok(cc, SEQ_E_SYNTAX, &t, F("`"), name, F("` has no value yet"), F("assign it first: n = 0"));
            int af = -1;
            if (!aug) TRY(fn_call_at(cc, &af));
            if (aug) {
                TRY(aug_expr(cc, &at_name, aug, &ty, &e));
            } else if (af >= 0) {   /* v = f(bp, ...): what it returns */
                TRY(inline_value(cc, sec, (unsigned)af, &e, &ty, 1));
            } else if (cc->tok.k == TK_NAME && is_kw(cc, &cc->tok, cc->pod) && !sym_find(cc, cc->pod) && read_alone(cc)) {
                TRY(parse_call(cc, sec, 1, &li));
                ty.ty = SQ_TY_NUM; ty.defer = 1;
            } else {
                cc->hoist = 1;
                TRY(parse_expr(cc, &ty, &e));
                cc->hoist = 0;
            }
            /* a variable: assigned in a block, already one, or computed from one (its value at this point) */
            if (cc->lvl > cc->inl_lvl || (s0 && s0->is_param == 3) || (ty.defer & 2u)) {
                if (!is_arith_ty(ty.ty))
                    return fail_tok(cc, SEQ_E_NOT_YET, &t, F("`"), name, F("` is assigned inside a block (or changes in one): only a number can be assigned there yet"),
                                    F("assign text, bytes and lists before the blocks, once"));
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
            return fail_s(cc, &t, F("this statement is not supported in sequences"), F("use name = value, calls on bp, sleep(), at(), check() and fail()"));
    }
    return fail_tok(cc, SEQ_E_SYNTAX, &t, F("a statement must be a call on `"), cc->pod, F("`, sleep(), at(), check(), fail(), a return or an assignment"),
                    F("for example bp.gpio(\"WAKE\").high() or sleep(1 * ms)"));
}

/* An indented block of statements after `:`. */
static int parse_suite(cc_t *cc, uint8_t sec)
{
    TRY(expect_op(cc, LX_COLON, "`:`"));
    if (cc->tok.k != TK_NL) return syntax(cc, "a new line after `:`");
    TRY(advance(cc));
    if (cc->tok.k != TK_INDENT) return fail_s(cc, &cc->tok, F("the block is empty"), F("indent the statements, or write `pass`"));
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
    /* blank lines and decorators; the functions before the last (the sequence) are parsed where they are called */
    for (;;) {
        while (cc->tok.k == TK_NL) TRY(advance(cc));
        while (is_op(cc, LX_AT)) {
            while (cc->tok.k != TK_NL && cc->tok.k != TK_EOF) TRY(advance(cc));
            while (cc->tok.k == TK_NL) TRY(advance(cc));
        }
        if (cc->tok.k == TK_EOF) return fail_s(cc, &cc->tok, F("there is no function"), F("write one function: def name(bp, ...):"));
        if (!is_kw(cc, &cc->tok, "def")) {
            if (find_unsup(cc, &cc->tok)) return check_unsup(cc);
            return fail_s(cc, &cc->tok, F("a sequence is one function (and the functions it calls); expected `def`"),
                            F("write def name(bp, ...): and indent the steps under it"));
        }
        if (cc->nfn < 2u || cc->tok.pos == cc->fn[cc->nfn - 1u].def) break;
        int depth = 0;   /* a called function: past its def line and its body */
        while (!(depth == 0 && is_op(cc, LX_COLON))) {
            if (cc->tok.k == TK_NL || cc->tok.k == TK_EOF) return syntax(cc, "`:`");
            if (is_op(cc, LX_LP) || is_op(cc, LX_LB)) depth++;
            else if (is_op(cc, LX_RP) || is_op(cc, LX_RB)) depth--;
            TRY(advance(cc));
        }
        TRY(skip_suite(cc));
    }
    if (cc->nfn) { cc->cur_fn = (uint8_t)(cc->nfn - 1u); cc->fn_act = (uint8_t)(1u << cc->cur_fn); }
    TRY(advance(cc));
    if (cc->tok.k != TK_NAME) return syntax(cc, "the function's name");
    char fname[SQ_NAME_MAX];
    tok_text(cc, &cc->tok, fname, sizeof(fname));
    TRY(advance(cc));
    TRY(expect_op(cc, LX_LP, "`(`"));
    /* parameters: the first is the pod */
    if (cc->tok.k != TK_NAME) return fail_s(cc, &cc->tok, F("the first parameter must be the pod, for example `bp`"), F("write def name(bp, ...):"));
    tok_text(cc, &cc->tok, cc->pod, sizeof(cc->pod));
    TRY(advance(cc));
    if (is_op(cc, LX_COLON)) TRY(skip_annotation(cc));
    while (is_op(cc, LX_COMMA)) {
        TRY(advance(cc));
        if (is_op(cc, LX_RP)) break;
        if (is_op(cc, LX_STAR) || is_op(cc, LX_POW))
            return fail_m(cc, SEQ_E_NOT_YET, &cc->tok, F("*args and **kwargs are not supported in sequences yet"), F("list the parameters by name"));
        if (cc->tok.k != TK_NAME) return syntax(cc, "a parameter name");
        const seq_tok_t pt = cc->tok;
        char pn[SQ_NAME_MAX];
        tok_text(cc, &pt, pn, sizeof(pn));
        if (cc->nparams >= SQ_PARAMS_MAX) return fail_m(cc, SEQ_E_TOO_MANY_STEPS, &pt, F("too many parameters (at most 16)"), F("pass a list instead"));
        if (sym_find(cc, pn) || !strcmp(pn, cc->pod)) return fail_tok(cc, SEQ_E_SYNTAX, &pt, F("the parameter `"), pn, F("` is declared twice"), NULL);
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
    if (cc->tok.k != TK_INDENT) return fail_s(cc, &cc->tok, F("the function is empty"), F("indent the steps, or write `pass`"));
    TRY(advance(cc));

    uint16_t name_off;
    TRY(const_str(cc, (const uint8_t *)fname, strlen(fname), &name_off));
    cc->out[14] = (uint8_t)name_off; cc->out[15] = (uint8_t)(name_off >> 8);

    /* docstring */
    if (cc->tok.k == TK_STR) { uint16_t off; TRY(parse_string_literal(cc, &off)); TRY(expect_nl(cc)); }
    /* with setup(): then with safe_state(): (with deadline() and with monitor() are body statements) */
    seq_tok_t wn = { 0 };
    if (is_kw(cc, &cc->tok, "with")) TRY(peek(cc, &wn));
    if (is_kw(cc, &cc->tok, "with") && wn.k == TK_NAME && ((wn.len == 5 && !memcmp(cc->lx.src + wn.pos, "setup", 5)) ||
                                                          (wn.len == 7 && !memcmp(cc->lx.src + wn.pos, "prepare", 7)))) {
        TRY(advance(cc));
        TRY(advance(cc));
        TRY(expect_op(cc, LX_LP, "`(`"));
        TRY(expect_op(cc, LX_RP, "`)`"));
        TRY(parse_suite(cc, SQ_SEC_SETUP));
    }
    wn.k = 0;
    if (is_kw(cc, &cc->tok, "with")) TRY(peek(cc, &wn));
    if (is_kw(cc, &cc->tok, "with") && wn.k == TK_NAME && wn.len == 10 && !memcmp(cc->lx.src + wn.pos, "safe_state", 10)) {
        TRY(advance(cc));
        TRY(advance(cc));
        TRY(expect_op(cc, LX_LP, "`(`"));
        TRY(expect_op(cc, LX_RP, "`)`"));
        pos_save(cc, &cc->safe_at);   /* parsed after the body (emit_deferred) */
        cc->has_safe = 1;
        cc->safe_nsyms = cc->nsyms;
        cc->safe_pl = cc->npl++;
        TRY(skip_suite(cc));
    }
    for (;;) {   /* with fault_set(...): blocks */
        wn.k = 0;
        if (is_kw(cc, &cc->tok, "with")) TRY(peek(cc, &wn));
        if (!(wn.k == TK_NAME && wn.len == 9 && !memcmp(cc->lx.src + wn.pos, "fault_set", 9))) break;
        TRY(parse_fset_decl(cc));
    }
    if (is_kw(cc, &cc->tok, "with")) {
        TRY(peek(cc, &wn));
        if (wn.k == TK_NAME && ((wn.len == 5 && !memcmp(cc->lx.src + wn.pos, "setup", 5)) || (wn.len == 7 && !memcmp(cc->lx.src + wn.pos, "prepare", 7)) ||
                                (wn.len == 10 && !memcmp(cc->lx.src + wn.pos, "safe_state", 10))))
            return fail_s(cc, &cc->tok, F("with prepare(): comes first, then with safe_state():, each once, then the fault sets"),
                            F("the layout is: with prepare(): ... with safe_state(): ... with fault_set(...): ... then try: ... finally: ..."));
    }
    TRY(fs_mon_steps(cc));
    if (is_kw(cc, &cc->tok, "try")) {
        TRY(advance(cc));
        TRY(parse_suite(cc, SQ_SEC_BODY));
        TRY(emit_deferred(cc));
        if (is_kw(cc, &cc->tok, "except")) return check_unsup(cc);
        if (!is_kw(cc, &cc->tok, "finally")) return fail_s(cc, &cc->tok, F("`try:` needs a `finally:` block"), F("the finally block always runs on the pod, also after a failure"));
        TRY(advance(cc));
        TRY(parse_suite(cc, SQ_SEC_FINALLY));
        if (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF)
            return fail_s(cc, &cc->tok, F("nothing may follow the finally block"), F("put the code in the try block or before it"));
    } else {
        while (cc->tok.k != TK_DEDENT && cc->tok.k != TK_EOF) TRY(parse_stmt(cc, SQ_SEC_BODY));
        TRY(emit_deferred(cc));
    }
    if (cc->tok.k == TK_DEDENT) TRY(advance(cc));
    while (cc->tok.k == TK_NL) TRY(advance(cc));
    if (cc->tok.k != TK_EOF) return fail_s(cc, &cc->tok, F("code after the sequence's function (the last of the source)"), F("remove it"));
    for (unsigned f = 0; f + 1u < cc->nfn; f++) {   /* a function the sequence never calls: likely the wrong one is last */
        if ((cc->fn_used >> f) & 1u) continue;
        seq_tok_t at;
        memset(&at, 0, sizeof(at));
        at.line = cc->fn[f].line; at.col = 1;
        return call_fail(cc, &at, f, CF_UNUSED, NULL, 0);
    }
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
    cc->cur_pl = 0xFFu;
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
    if (scan_fns(cc) == 0 && advance(cc) == 0) (void)parse_function(cc);
    if (err->code == 0) {
        out[8] = (uint8_t)cc->len; out[9] = (uint8_t)(cc->len >> 8);
        out[10] = (uint8_t)cc->nsteps; out[11] = (uint8_t)(cc->nsteps >> 8);
        out[12] = cc->nparams; out[13] = cc->nlocals;
        out[2] = cc->nprint ? SQ_VERSION : cc->ncap ? 6u : cc->nstim ? 5u : cc->nfs ? 4u : SQ_VERSION_MIN;   /* an older pod still takes what it knows */
        *out_len = cc->len;
        return SEQ_OK;
    }
    *out_len = 0;
    return err->code;
}
