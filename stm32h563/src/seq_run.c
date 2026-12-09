/* ============================================================================
 * seq_run.c — prepare and executor of timed sequences (seq_run.h). Resident code: the compiler is in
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

/* ---- helpers ---- */

static int perr(seq_err_t *e, int code, const seq_pstep_t *st, int step, const char *m1, const char *m2, const char *m3,
                const char *fix)
{
    if (e->code) return code;
    e->code = code;
    e->step = (int16_t)step;
    if (st) { e->line = st->line; e->col = st->col; }
    snprintf(e->msg, sizeof(e->msg), "%s%s%s", m1 ? m1 : "", m2 ? m2 : "", m3 ? m3 : "");
    snprintf(e->fix, sizeof(e->fix), "%s", fix ? fix : "");
    return code;
}

static uint64_t secs_to_ticks(double s) { return (uint64_t)(s * (double)SEQ_TICKS_PER_S + 0.5); }

static const uint8_t *rec_at(const seq_run_t *r, uint32_t off) { return r->prog + off; }

static const char *str_at(const seq_run_t *r, uint16_t off) { return off == SQ_NONE ? "" : (const char *)r->prog + off + 4; }

/* Text into the pool; NULL when full. */
static char *pool_put(seq_run_t *r, const char *s, size_t n)
{
    if (r->pool_len + n + 1u > r->pool_cap) return NULL;
    char *p = r->pool + r->pool_len;
    memcpy(p, s, n);
    p[n] = '\0';
    r->pool_len += (uint32_t)n + 1u;
    return p;
}

/* ---- binding the run's arguments ---- */

static int bind_params(seq_run_t *r, const char *args, seq_err_t *e)
{
    const uint8_t *p = r->prog;
    uint32_t off = SQ_HDR_SIZE;
    unsigned pi = 0;
    while (off + 4u <= r->prog_len) {
        const uint8_t *rec = p + off;
        if (rec[2] == SQ_REC_PARAM && pi < SQ_PARAMS_MAX) {
            const char *name = str_at(r, sq_u16(rec + 4));
            const uint16_t dflt = sq_u16(rec + 6);
            seq_val_t *v = &r->params[pi];
            memset(v, 0, sizeof(*v));
            v->t = SQ_TY_NONE;
            char txt[200];
            int fit = args ? bp_json_get_fit(args, name, txt, sizeof(txt)) : 0;
            uint8_t arr[128];
            int alen = 0;
            char obj[300];
            if (args && bp_json_object(args, name, obj, sizeof(obj))) {
                char b[260];
                size_t bl = 0;
                if (bp_json_get(obj, "b64", b, sizeof(b)) && seq_b64_decode(b, strlen(b), arr, sizeof(arr), &bl) == 0 && bl > 0) {
                    char *q = pool_put(r, (const char *)arr, bl);
                    if (!q) return perr(e, SEQ_E_BAD_ARG, NULL, -1, "the arguments are too large", NULL, NULL, "pass less data");
                    v->t = SQ_TY_BYTES; v->n = (uint16_t)bl; v->p = (const uint8_t *)q;
                    pi++;
                    off += sq_u16(rec);
                    continue;
                }
            }
            const int is_arr = args && bp_json_byte_array(args, name, arr, (int)sizeof(arr), &alen) && alen >= 0 &&
                               (fit == 0 || txt[0] == '[' || fit < 0 || !fit);
            if (is_arr && alen > 0) {
                char *q = pool_put(r, (const char *)arr, (size_t)alen);
                if (!q) return perr(e, SEQ_E_BAD_ARG, NULL, -1, "the arguments are too large", NULL, NULL, "pass less data");
                v->t = SQ_TY_BYTES; v->n = (uint16_t)alen; v->p = (const uint8_t *)q;
            } else if (fit > 0) {
                const uint8_t want = rec[3];     /* declared type from the default */
                size_t used = 0;
                double d = sd_parse_number(txt, strlen(txt), &used);
                const int numeric = used == strlen(txt) && used > 0;
                if (want == SQ_TY_NUM || (want == SQ_TY_ANY && numeric)) {
                    if (!numeric) return perr(e, SEQ_E_BAD_ARG, NULL, -1, "argument `", name, "` must be a number", "pass a number");
                    v->t = SQ_TY_NUM; v->num = d;
                } else {
                    char *q = pool_put(r, txt, strlen(txt));
                    if (!q) return perr(e, SEQ_E_BAD_ARG, NULL, -1, "the arguments are too large", NULL, NULL, "pass less data");
                    v->t = SQ_TY_STR; v->n = (uint16_t)strlen(txt); v->p = (const uint8_t *)q;
                }
            } else if (dflt != SQ_NONE) {
                seq_const_val(r->prog, dflt, v);
            } else {
                return perr(e, SEQ_E_BAD_ARG, NULL, -1, "the sequence needs the argument `", name, "`", "pass it in the run request's args");
            }
            pi++;
        }
        off += sq_u16(rec);
        if (sq_u16(rec) < 4u) break;
    }
    return 0;
}

/* ---- one call into its JSON command ---- */

static bool wiring_pin(seq_run_t *r, const char *name, long *out)
{
    char buf[40];
    if (!r->h.wire || r->h.wire(r->h.ctx, name, buf, sizeof(buf)) != 0) return false;
    const char *s = buf;
    if ((s[0] == 'L' || s[0] == 'l') && (s[1] == 'A' || s[1] == 'a')) s += 2;
    char *end;
    long v = strtol(s, &end, 10);
    if (end == s || *end) return false;
    *out = v;
    return true;
}

static int pin_value(seq_run_t *r, const seq_val_t *v, long *out)
{
    if (v->t == SQ_TY_NUM) { *out = (long)v->num; return v->num == (double)*out && *out >= 1 && *out <= 14 ? 0 : -1; }
    if (v->t != SQ_TY_STR) return -1;
    char nm[40];
    size_t n = v->n < sizeof(nm) - 1u ? v->n : sizeof(nm) - 1u;
    memcpy(nm, v->p, n); nm[n] = '\0';
    const char *s = nm;
    if ((s[0] == 'L' || s[0] == 'l') && (s[1] == 'A' || s[1] == 'a')) s += 2;
    char *end;
    long x = strtol(s, &end, 10);
    if (end != s && !*end) { *out = x; return x >= 1 && x <= 14 ? 0 : -1; }
    if (wiring_pin(r, nm, &x)) { *out = x; return x >= 1 && x <= 14 ? 0 : -1; }
    return -2;     /* an unknown name */
}

static int build_call(seq_run_t *r, const seq_env_t *env, const uint8_t *rec, seq_pstep_t *st, unsigned idx, seq_err_t *e)
{
    const unsigned bi = sq_u16(rec + 6);
    if (bi >= SEQ_NBUILTIN) return perr(e, SEQ_E_TABLE, st, (int)idx, "the sequence refers to a command this pod does not have", NULL, NULL, "compile it again");
    const seq_bname_t *bn = &k_seq_names[bi];
    const seq_bdef_t *bd = &k_seq_def[bi];
    const unsigned nargs = rec[12];
    char step_txt[24];
    snprintf(step_txt, sizeof(step_txt), "bp.%s", bn->name);

    seq_val_t av[8];
    uint8_t have[8];
    long pin0 = -1;
    for (unsigned k = 0; k < bn->nargs && k < 8u; k++) {
        const seq_bargc_t *ac = &k_seq_argc[bn->a0 + k];
        const seq_bargr_t *ar = &k_seq_argr[bn->a0 + k];
        have[k] = 0;
        memset(&av[k], 0, sizeof(av[k]));
        const uint16_t ex = k < nargs ? sq_u16(rec + 16 + 2u * k) : SQ_NONE;
        if (ex != SQ_NONE) {
            char et[96];
            int rc = seq_eval(env, ex, &av[k], et, sizeof(et));
            if (rc == SEQ_EV_DEFER)
                return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": an argument cannot use a result read during the run yet", NULL, "decide the value on the PC and pass it as an argument");
            if (rc != SEQ_EV_OK) return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": ", et, "check the argument's expression");
            have[k] = 1;
        } else if (ac->flags & SEQ_AF_DEF) {
            if (ac->kind == SEQ_K_STR) { av[k].t = SQ_TY_STR; av[k].p = (const uint8_t *)ac->str; av[k].n = (uint16_t)strlen(ac->str); }
            else { av[k].t = SQ_TY_NUM; av[k].num = ac->num; }
            have[k] = 1;
        } else if (ar->wiring) {
            char w[40];
            if (r->h.wire && r->h.wire(r->h.ctx, ar->wiring, w, sizeof(w)) == 0) {
                char *q = pool_put(r, w, strlen(w));
                if (!q) return perr(e, SEQ_E_BAD_ARG, st, (int)idx, "the sequence is too large", NULL, NULL, "use fewer or shorter arguments");
                av[k].t = SQ_TY_STR; av[k].p = (const uint8_t *)q; av[k].n = (uint16_t)strlen(w);
                have[k] = 1;
            } else {
                return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": give the argument `", ac->name,
                            "` or set the wiring entry it comes from");
            }
        } else if (!(ac->flags & SEQ_AF_OPT)) {
            return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, " needs the argument `", ac->name, "` (see the sequence commands list)");
        }
        if (!have[k]) continue;
        /* checks by kind */
        char m[SEQ_MSG_MAX];
        switch (ac->kind) {
        case SEQ_K_PIN: {
            long pv;
            int rc = pin_value(r, &av[k], &pv);
            if (rc == -2) {
                char nm[40]; size_t n = av[k].n < sizeof(nm) - 1u ? av[k].n : sizeof(nm) - 1u;
                memcpy(nm, av[k].p, n); nm[n] = '\0';
                snprintf(m, sizeof(m), "%s: `%s` is not a pin and the wiring has no entry of that name", step_txt, nm);
                return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use 1..14, \"LA5\" or a name from the wiring profile");
            }
            if (rc) { snprintf(m, sizeof(m), "%s: `%s` must be an LA channel 1..14", step_txt, ac->name); return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use 1..14 or \"LA5\""); }
            av[k].t = SQ_TY_NUM; av[k].num = (double)pv;
            if (k == 0) pin0 = pv;
            break;
        }
        case SEQ_K_INT: case SEQ_K_BOOL:
            if (av[k].t != SQ_TY_NUM || av[k].num != floor(av[k].num)) {
                if (!(ac->kind == SEQ_K_INT && ar->scale && av[k].t == SQ_TY_NUM)) {
                    snprintf(m, sizeof(m), "%s: `%s` must be %s", step_txt, ac->name, ac->kind == SEQ_K_BOOL ? "True or False" : "a whole number");
                    return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "see the sequence commands list");
                }
            }
            break;
        case SEQ_K_NUM:
            if (av[k].t != SQ_TY_NUM) { snprintf(m, sizeof(m), "%s: `%s` must be a number", step_txt, ac->name); return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "see the sequence commands list"); }
            break;
        case SEQ_K_STR:
            if (av[k].t != SQ_TY_STR) { snprintf(m, sizeof(m), "%s: `%s` must be text", step_txt, ac->name); return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "see the sequence commands list"); }
            if (ar->vals) {
                bool ok = false;
                for (const char *const *v = ar->vals; *v; v++) if (strlen(*v) == av[k].n && !memcmp(*v, av[k].p, av[k].n)) ok = true;
                if (!ok) {
                    char list[100] = "";
                    for (const char *const *v = ar->vals; *v; v++) { size_t l = strlen(list); snprintf(list + l, sizeof(list) - l, "%s%s", l ? ", " : "", *v); }
                    snprintf(m, sizeof(m), "%s: `%s` must be one of %s", step_txt, ac->name, list);
                    return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "see the sequence commands list");
                }
            }
            break;
        default:   /* bytes, list */
            if (av[k].t != SQ_TY_BYTES && av[k].t != SQ_TY_LIST) { snprintf(m, sizeof(m), "%s: `%s` must be bytes or a list of numbers", step_txt, ac->name); return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use b\"...\" or [1, 2, 3]"); }
            if (av[k].t == SQ_TY_LIST)
                for (unsigned q = 0; q < av[k].n; q++) {
                    double d; memcpy(&d, av[k].p + 8u * q, 8);
                    if (ac->kind == SEQ_K_BYTES && (d < 0 || d > 255 || d != floor(d))) {
                        snprintf(m, sizeof(m), "%s: `%s` holds bytes 0..255", step_txt, ac->name);
                        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "each value must be a whole number 0..255");
                    }
                }
            break;
        }
    }

    /* the command: {"cmd":"verb", pairs...} */
    char *buf = r->pool + r->pool_len;
    bp_emit_t em;
    bp_emit_init(&em, buf, r->pool_cap - r->pool_len);
    bp_emit_raw(&em, "{\"cmd\":");
    bp_emit_jstr(&em, bd->verb);
    for (unsigned q = 0; q < bd->npairs; q++) {
        const seq_bpair_t *pr = &k_seq_pairs[bd->p0 + q];
        if (pr->t == SEQ_PT_ARG && !have[pr->arg]) continue;
        bp_emit_raw(&em, ",");
        bp_emit_jstr(&em, pr->key);
        bp_emit_raw(&em, ":");
        if (pr->t == SEQ_PT_INT) bp_emit(&em, "%ld", (long)pr->i);
        else if (pr->t == SEQ_PT_BOOL) bp_emit_raw(&em, pr->i ? "true" : "false");
        else if (pr->t == SEQ_PT_STR) bp_emit_jstr(&em, pr->s);
        else {
            const seq_bargc_t *ac = &k_seq_argc[bn->a0 + pr->arg];
            const seq_bargr_t *ar = &k_seq_argr[bn->a0 + pr->arg];
            const seq_val_t *v = &av[pr->arg];
            if (ac->kind == SEQ_K_STR) {
                char tmp[96]; size_t n = v->n < sizeof(tmp) - 1u ? v->n : sizeof(tmp) - 1u;
                memcpy(tmp, v->p, n); tmp[n] = '\0';
                bp_emit_jstr(&em, tmp);
            } else if (ac->kind == SEQ_K_BOOL) {
                if (ac->flags & SEQ_AF_BOOL01) bp_emit(&em, "%d", v->num != 0.0 ? 1 : 0);
                else bp_emit_raw(&em, v->num != 0.0 ? "true" : "false");
            } else if (ac->kind == SEQ_K_BYTES || ac->kind == SEQ_K_LIST) {
                uint8_t bytes[320];
                unsigned n = 0;
                if (v->t == SQ_TY_BYTES) { n = v->n < sizeof(bytes) ? v->n : (unsigned)sizeof(bytes); memcpy(bytes, v->p, n); }
                if ((ac->flags & SEQ_AF_B64) && v->t == SQ_TY_LIST) {
                    for (; n < v->n && n < sizeof(bytes); n++) { double d; memcpy(&d, v->p + 8u * n, 8); bytes[n] = (uint8_t)d; }
                }
                if (ac->flags & SEQ_AF_B64) {
                    char enc[480];
                    size_t el = b64url_encode(bytes, n, enc, sizeof(enc));
                    enc[el] = '\0';
                    bp_emit_jstr(&em, enc);
                } else {
                    bp_emit_raw(&em, "[");
                    if (v->t == SQ_TY_BYTES) for (unsigned i = 0; i < n; i++) bp_emit(&em, "%s%u", i ? "," : "", bytes[i]);
                    else for (unsigned i = 0; i < v->n; i++) { double d; memcpy(&d, v->p + 8u * i, 8); bp_emit(&em, "%s%.12g", i ? "," : "", d); }
                    bp_emit_raw(&em, "]");
                }
            } else {
                double d = v->num;
                if (ar->scale) bp_emit(&em, "%.0f", d * (double)ar->scale >= 0 ? floor(d * (double)ar->scale + 0.5) : ceil(d * (double)ar->scale - 0.5));
                else if (ac->kind == SEQ_K_NUM) bp_emit(&em, "%.12g", d);
                else bp_emit(&em, "%.0f", d);
            }
        }
    }
    bp_emit_raw(&em, "}");
    if (!bp_emit_ok(&em)) return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": the command does not fit", NULL, "use shorter data");
    st->req_off = (uint16_t)r->pool_len;
    st->req_len = (uint16_t)em.len;
    st->pin = (int8_t)(bd->value_bit >= 0 ? pin0 : -1);
    r->pool_len += (uint32_t)em.len + 1u;
    return 0;
}

/* ---- prepare ---- */

int seq_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json, seq_err_t *e)
{
    memset(r, 0, sizeof(*r));
    memset(e, 0, sizeof(*e));
    e->step = -1;
    r->h = *h;
    if (!sq_valid(prog, len)) return perr(e, SEQ_E_TABLE, NULL, -1, "the program is not valid", NULL, NULL, "compile the sequence again");
    if (sq_hash(prog) != SEQ_TABLE_HASH) return perr(e, SEQ_E_TABLE, NULL, -1, "the program was built for a different command table", NULL, NULL, "compile it again");
    r->prog = h->alloc(len);
    r->pool_cap = 4096u + (uint32_t)sq_nsteps(prog) * 192u;
    if (r->pool_cap > SEQ_POOL_MAX) r->pool_cap = SEQ_POOL_MAX;
    r->pool = h->alloc(r->pool_cap);
    r->steps = h->alloc(sizeof(seq_pstep_t) * (sq_nsteps(prog) + 1u));
    r->res = h->alloc(sizeof(seq_sres_t) * (sq_nsteps(prog) + 1u));
    r->reply = h->alloc(SEQ_REPLY_MAX);
    if (!r->prog || !r->pool || !r->steps || !r->res || !r->reply) { seq_run_free(r); return perr(e, SEQ_E_TOO_MANY_STEPS, NULL, -1, "the pod is out of memory", NULL, NULL, "try again"); }
    memcpy(r->prog, prog, len);
    r->prog_len = (uint32_t)len;
    memset(r->res, 0, sizeof(seq_sres_t) * (sq_nsteps(prog) + 1u));
    for (unsigned i = 0; i < SQ_LOCALS_MAX; i++) r->locals[i] = SQ_NONE;

    int rc = bind_params(r, args_json, e);
    if (rc) { seq_run_free(r); return rc; }

    /* locals first: an expression only refers to earlier records */
    {
        uint32_t off = SQ_HDR_SIZE;
        unsigned li = 0;
        while (off + 4u <= r->prog_len) {
            const uint8_t *rec = rec_at(r, off);
            if (rec[2] == SQ_REC_LOCAL && li < SQ_LOCALS_MAX) r->locals[li++] = sq_u16(rec + 4);
            if (sq_u16(rec) < 4u) break;
            off += sq_u16(rec);
        }
        r->nlocals = (uint8_t)li;
    }
    const seq_env_t env = { r->prog, r->params, r->locals, r->nlocals, NULL, NULL };

    uint64_t cursor[3] = { 0, 0, 0 };
    uint32_t off = SQ_HDR_SIZE;
    unsigned idx = 0;
    while (off + 4u <= r->prog_len && idx <= sq_nsteps(prog)) {
        const uint8_t *rec = rec_at(r, off);
        const uint32_t rl = sq_u16(rec);
        if (rl < 4u) break;
        if (rec[2] == SQ_REC_STEP) {
            seq_pstep_t *st = &r->steps[idx];
            memset(st, 0, sizeof(*st));
            st->sec = rec[4]; st->kind = rec[5]; st->id = sq_u16(rec + 6);
            st->line = sq_u16(rec + 8); st->col = sq_u16(rec + 10);
            st->flags = rec[13]; st->expr = sq_u16(rec + 14);
            st->pin = -1;
            const unsigned s = st->sec < 3u ? st->sec : 2u;
            st->t = cursor[s];
            char et[96];
            if (st->kind == SQ_K_CALL) {
                st->bi = (uint8_t)st->id;
                rc = build_call(r, &env, rec, st, idx, e);
                if (rc) { seq_run_free(r); return rc; }
                const seq_bname_t *bn = &k_seq_names[st->bi];
                if (bn->cls == SEQ_C_S && st->sec != SQ_SEC_SETUP) {
                    char m[SEQ_MSG_MAX];
                    snprintf(m, sizeof(m), "step %u: bp.%s cannot run in the timed part of a sequence", idx, bn->name);
                    rc = perr(e, SEQ_E_NOT_TIMED, st, (int)idx, m, NULL, NULL, "move it into setup(), or run it before the sequence");
                    seq_run_free(r); return rc;
                }
                char code[8] = "", why[SEQ_MSG_MAX] = "";
                if (r->h.gate && !r->h.gate(r->h.ctx, k_seq_def[st->bi].verb, r->pool + st->req_off, code, sizeof(code), why, sizeof(why))) {
                    char m[SEQ_MSG_MAX];
                    snprintf(m, sizeof(m), "step %u (bp.%s) would be refused: %s", idx, bn->name, why);
                    rc = perr(e, SEQ_E_STEP, st, (int)idx, m, NULL, NULL, "fix the cause or run the sequence another way; nothing ran");
                    snprintf(e->bp, sizeof(e->bp), "%s", code);
                    seq_run_free(r); return rc;
                }
            } else if (st->kind == SQ_K_SLEEP || st->kind == SQ_K_AT) {
                seq_val_t v;
                int er = seq_eval(&env, st->expr, &v, et, sizeof(et));
                if (er != SEQ_EV_OK || v.t != SQ_TY_NUM) {
                    rc = perr(e, SEQ_E_BAD_ARG, st, (int)idx, st->kind == SQ_K_SLEEP ? "sleep: " : "at: ", er == SEQ_EV_ERR ? et : "a time in seconds is needed", NULL, "use units: sleep(5 * ms)");
                    seq_run_free(r); return rc;
                }
                if (v.num < 0 || v.num > (double)SEQ_MAX_RUN_S) {
                    char m[SEQ_MSG_MAX];
                    snprintf(m, sizeof(m), "step %u: %s", idx, v.num < 0 ? "a negative time" : "a wait longer than an hour");
                    rc = perr(e, v.num < 0 ? SEQ_E_BAD_ARG : SEQ_E_TOO_LONG, st, (int)idx, m, NULL, NULL, "waits are 0 to 3600 seconds");
                    seq_run_free(r); return rc;
                }
                const uint64_t tk = secs_to_ticks(v.num);
                if (st->kind == SQ_K_AT) {
                    if (tk < cursor[s]) {
                        char m[SEQ_MSG_MAX];
                        snprintf(m, sizeof(m), "step %u: at(%.6g s) is before the %.6g s the earlier steps already reach", idx, v.num,
                                 (double)cursor[s] / (double)SEQ_TICKS_PER_S);
                        rc = perr(e, SEQ_E_TIME_BACKWARDS, st, (int)idx, m, NULL, NULL, "use increasing times for at(), or sleep() for relative waits");
                        seq_run_free(r); return rc;
                    }
                    st->t = tk;
                    cursor[s] = tk;
                } else cursor[s] += tk;
                if (cursor[s] > (uint64_t)SEQ_MAX_RUN_S * SEQ_TICKS_PER_S) {
                    rc = perr(e, SEQ_E_TOO_LONG, st, (int)idx, "the timed part is longer than an hour", NULL, NULL, "split the sequence into shorter ones");
                    seq_run_free(r); return rc;
                }
            }
            idx++;
        }
        off += rl;
    }
    r->nsteps = (uint16_t)idx;
    r->run_id = 0;
    return 0;
}

void seq_run_free(seq_run_t *r)
{
    if (!r->h.release) return;
    r->h.release(r->prog); r->h.release(r->pool); r->h.release(r->steps); r->h.release(r->res); r->h.release(r->reply); r->h.release(r->result);
    r->reply = NULL; r->prog = NULL; r->pool = NULL; r->steps = NULL; r->res = NULL; r->result = NULL;
}

/* ---- executor ---- */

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

static void run_step(seq_run_t *r, unsigned i, int32_t late_us, uint64_t issued)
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
        const seq_bdef_t *bd = &k_seq_def[st->bi];
        if (bd->ret == SEQ_RET_VALUE) {
            double d;
            if (reply_number(reply, bd->value_key, &d)) {
                if (bd->value_bit >= 0) d = (double)((((unsigned long)d) >> (st->pin >= 0 ? st->pin : 0)) & 1ul);
                rs->value = d * bd->value_scale;
            } else {
                rs->ran = 2;
                fault(r, i, "", "the reply has no value");
            }
        } else if (bd->ret == SEQ_RET_REPLY) rs->value = 1.0;
    } else if (st->kind == SQ_K_CHECK) {
        const seq_env_t env = { r->prog, r->params, r->locals, r->nlocals, res_cb, r };
        seq_val_t v;
        char et[64];
        int er = seq_eval(&env, st->expr, &v, et, sizeof(et));
        if (er != SEQ_EV_OK) { rs->ran = 2; fault(r, i, "", "a check could not be evaluated"); }
        else if (!seq_truthy(&v)) {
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
    if (r->h.alloc && !r->result) {
        r->result = r->h.alloc(SEQ_RESULT_MAX);
        if (r->result) r->result_len = (uint32_t)seq_result_json(r, r->result, SEQ_RESULT_MAX);
    }
}

int seq_pump(seq_run_t *r)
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
            if (r->phase == 0u && (r->failed || r->aborted)) { finish(r); return SEQ_PUMP_DONE; }   /* setup failed: the try block never began */
            if (r->phase == 0u) { r->phase = 1; r->t0 = now_ext(r); continue; }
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

size_t seq_result_json(const seq_run_t *r, char *out, size_t cap)
{
    bp_emit_t e;
    bp_emit_init(&e, out, cap);
    static const char *const sec[] = { "setup", "body", "finally" };
    bp_emit(&e, "{\"ok\":%s,\"run_id\":%lu,\"status\":\"%s\",\"t0_clock\":\"tim5\"", r->failed ? "false" : "true", (unsigned long)r->run_id,
            seq_run_status(r));
    int ret = -1;
    for (unsigned i = 0; i < r->nsteps; i++) if (r->steps[i].kind == SQ_K_RETURN && r->res[i].ran) ret = (int)i;
    bp_emit_raw(&e, ",\"value\":");
    if (ret >= 0 && r->steps[ret].expr != SQ_NONE) {
        const seq_env_t env = { r->prog, r->params, r->locals, r->nlocals, res_cb, (void *)r };
        seq_val_t v;
        char et[48];
        if (seq_eval(&env, r->steps[ret].expr, &v, et, sizeof(et)) == SEQ_EV_OK && v.t == SQ_TY_NUM) bp_emit(&e, "%.12g", v.num);
        else bp_emit_raw(&e, "null");
    } else bp_emit_raw(&e, "null");

    bp_emit_raw(&e, ",\"steps\":[");
    bool first = true;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        const seq_sres_t *rs = &r->res[i];
        if (st->kind != SQ_K_CALL) continue;
        const size_t mark = bp_emit_len(&e);
        bp_emit(&e, "%s{\"i\":%u,\"line\":%u,\"cmd\":", first ? "" : ",", i, st->line);
        bp_emit_jstr(&e, k_seq_def[st->bi].verb);
        bp_emit(&e, ",\"sec\":\"%s\"", sec[st->sec < 3 ? st->sec : 2]);
        if (st->sec != SQ_SEC_SETUP) bp_emit(&e, ",\"planned_us\":%ld", (long)to_us(st->t));
        if (rs->ran) {
            if (st->sec != SQ_SEC_SETUP) bp_emit(&e, ",\"issued_us\":%ld,\"end_us\":%ld,\"late_us\":%ld", (long)rs->issued_us, (long)rs->end_us, (long)rs->late_us);
            bp_emit(&e, ",\"ok\":%s", rs->ran == 1 ? "true" : "false");
            if (st->flags & SQ_SF_RESULT && rs->ran == 1) bp_emit(&e, ",\"data\":{\"value\":%.12g}", rs->value);
        } else bp_emit_raw(&e, ",\"ok\":false,\"ran\":false");
        bp_emit_raw(&e, ",\"unsplit\":true}");
        if (!bp_emit_ok(&e)) { bp_emit_rewind(&e, mark); break; }
        first = false;
    }
    bp_emit_raw(&e, "],\"faults\":[");
    if (r->failed) {
        const seq_pstep_t *fs = &r->steps[r->fault_step < r->nsteps ? r->fault_step : 0];
        const char *cat = r->aborted ? "abort" : r->timed_out ? "timeout" : r->fault_code[0] ? "step_error" : (r->nsteps && fs->kind == SQ_K_CHECK) ? "check" : "fail";
        bp_emit(&e, "{\"cat\":\"%s\",\"step\":%u,\"line\":%u,\"code\":", cat, r->fault_step, r->nsteps ? fs->line : 0);
        bp_emit_jstr(&e, r->fault_code);
        bp_emit_raw(&e, ",\"message\":");
        bp_emit_jstr(&e, r->fault_msg);
        bp_emit_raw(&e, "}");
    }
    bp_emit_raw(&e, "],\"checks\":[");
    first = true;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->kind != SQ_K_CHECK || !r->res[i].ran) continue;
        const size_t mark = bp_emit_len(&e);
        bp_emit(&e, "%s{\"line\":%u,\"ok\":%s,\"message\":", first ? "" : ",", st->line, r->res[i].ran == 1 ? "true" : "false");
        bp_emit_jstr(&e, str_at(r, st->id));
        bp_emit_raw(&e, "}");
        if (!bp_emit_ok(&e)) { bp_emit_rewind(&e, mark); break; }
        first = false;
    }
    bp_emit_raw(&e, "]}");
    return bp_emit_ok(&e) ? e.len : 0;
}
