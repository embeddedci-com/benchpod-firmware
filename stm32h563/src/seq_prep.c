/* ============================================================================
 * seq_prep.c — prepare of timed sequences (seq_run.h): bind arguments, evaluate, build every call's
 * JSON command, check the gates, plan the times. It runs before t0 only, so it lives in the xip_seq image
 * (xip_seq_mod.c) with the compiler; the executor (seq_run.c) stays in internal flash.
 * No static state: the host tests link it like any other file.
 * ========================================================================== */
#include "seq_run.h"
#include "seq_builtins.h"
#include "bp_json.h"
#include "b64url.h"
#include "sensor_def_int.h"   /* sd_parse_number */

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>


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

/* A wiring name: the run's map (h.wire), else the pod's profile (h.wire_profile). 0 found. */
static int wire(seq_run_t *r, const char *name, char *out, size_t cap)
{
    if (r->h.wire && r->h.wire(r->h.ctx, name, out, cap) == 0) return 0;
    return r->h.wire_profile ? r->h.wire_profile(name, out, cap) : -1;
}

static bool wiring_pin(seq_run_t *r, const char *name, long *out)
{
    char buf[40];
    if (wire(r, name, buf, sizeof(buf)) != 0) return false;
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

static int build_call(seq_run_t *r, const seq_env_t *env, const uint8_t *rec, seq_pstep_t *st, unsigned idx, seq_err_t *e,
                      uint16_t *pins)
{
    *pins = 0;
    const unsigned bi = sq_u16(rec + 6);
    if (bi >= SEQ_NBUILTIN) return perr(e, SEQ_E_TABLE, st, (int)idx, "the sequence refers to a command this pod does not have", NULL, NULL, "compile it again");
    const seq_bname_t *bn = &k_seq_names[bi];
    const seq_bdef_t *bd = &k_seq_def[bi];
    const unsigned nargs = rec[12];
    char step_txt[24];
    snprintf(step_txt, sizeof(step_txt), "bp.%s", bn->name);

    seq_val_t av[8];
    uint8_t have[8], dyn[8];
    unsigned ndyn = 0;
    seq_dyn_t dv[SEQ_DYN_MAX];
    long pin0 = -1;
    for (unsigned k = 0; k < bn->nargs && k < 8u; k++) {
        const seq_bargc_t *ac = &k_seq_argc[bn->a0 + k];
        const seq_bargr_t *ar = &k_seq_argr[bn->a0 + k];
        have[k] = 0; dyn[k] = 0;
        memset(&av[k], 0, sizeof(av[k]));
        const uint16_t ex = k < nargs ? sq_u16(rec + 16 + 2u * k) : SQ_NONE;
        if (ac->kind == SEQ_K_SEQ) {   /* max_duration: the executor's (seconds, known before the run), not in the request */
            if (ex == SQ_NONE) continue;
            char et[96];
            seq_val_t md;
            if (seq_eval(env, ex, &md, et, sizeof(et)) != SEQ_EV_OK || md.t != SQ_TY_NUM || !(md.num > 0.0 && md.num <= (double)SEQ_MAX_RUN_S))
                return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": max_duration must be a time above 0, known before the run", NULL,
                            "use units: max_duration=20 * ms");
            const double us = md.num * 1e6 + 0.5;
            st->md_us = us < 1.0 ? 1u : (uint32_t)us;
            continue;
        }
        if (ex != SQ_NONE) {
            char et[96];
            int rc = seq_eval(env, ex, &av[k], et, sizeof(et));
            if (rc == SEQ_EV_DEFER) {   /* known only during the run: a number written into the request then */
                if ((ac->kind != SEQ_K_NUM && ac->kind != SEQ_K_INT && ac->kind != SEQ_K_BOOL) || ndyn >= SEQ_DYN_MAX)
                    return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": only a number argument can use a value read or computed during the run", NULL,
                                "branch on the value instead: if v > 1.5: bp.gpio(5).high() else: ...");
                dyn[k] = 1;
                memset(&dv[ndyn], 0, sizeof(dv[ndyn]));
                dv[ndyn].expr = ex;
                dv[ndyn].scale = ar->scale;
                dv[ndyn].fmt = ac->kind == SEQ_K_BOOL ? ((ac->flags & SEQ_AF_BOOL01) ? SEQ_DYN_BOOL01 : SEQ_DYN_BOOL)
                             : (ac->kind == SEQ_K_NUM && !ar->scale) ? SEQ_DYN_NUM : SEQ_DYN_INT;
                ndyn++;
                av[k].t = SQ_TY_NUM;   /* the checks below see 0 */
                rc = SEQ_EV_OK;
            }
            if (rc != SEQ_EV_OK) return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": ", et, "check the argument's expression");
            have[k] = 1;
        } else if (ac->flags & SEQ_AF_DEF) {
            const char *ds = ac->def && k_seq_argd[ac->def - 1u].str ? k_seq_argd[ac->def - 1u].str : "";
            if (ac->kind == SEQ_K_STR) { av[k].t = SQ_TY_STR; av[k].p = (const uint8_t *)ds; av[k].n = (uint16_t)strlen(ds); }
            else { av[k].t = SQ_TY_NUM; av[k].num = ac->def ? k_seq_argd[ac->def - 1u].num : 0.0; }
            have[k] = 1;
        } else if (ar->wiring) {
            char w[40];
            char *we = w;
            const bool found = wire(r, ar->wiring, w, sizeof(w)) == 0;
            const double wn = found && (ac->kind == SEQ_K_INT || ac->kind == SEQ_K_NUM) ? strtod(w, &we) : 0.0;
            if (found && we != w && !*we) {   /* a number (a JSON profile may give 115200.0): the kind's checks below */
                av[k].t = SQ_TY_NUM; av[k].num = wn;
                have[k] = 1;
            } else if (found) {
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
                return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use 1..14, \"LA5\", a name from the pod's default wiring profile, or send a wiring map with the run");
            }
            if (rc) { snprintf(m, sizeof(m), "%s: `%s` must be an LA channel 1..14", step_txt, ac->name); return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use 1..14 or \"LA5\""); }
            av[k].t = SQ_TY_NUM; av[k].num = (double)pv;
            *pins |= (uint16_t)(1u << (pv - 1));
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
        if (pr->t == SEQ_PT_INT) bp_emit(&em, "%ld", (long)pr->v.i);
        else if (pr->t == SEQ_PT_BOOL) bp_emit_raw(&em, pr->v.i ? "true" : "false");
        else if (pr->t == SEQ_PT_STR) bp_emit_jstr(&em, pr->v.s);
        else {
            const seq_bargc_t *ac = &k_seq_argc[bn->a0 + pr->arg];
            const seq_bargr_t *ar = &k_seq_argr[bn->a0 + pr->arg];
            const seq_val_t *v = &av[pr->arg];
            if (dyn[pr->arg]) {   /* its place in the template */
                for (unsigned q2 = 0; q2 < ndyn; q2++)
                    if (dv[q2].expr == sq_u16(rec + 16 + 2u * pr->arg) && dv[q2].pos == 0u) { dv[q2].pos = (uint16_t)em.len; break; }
                bp_emit_raw(&em, "0");
            } else if (ac->kind == SEQ_K_STR) {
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
                    else for (unsigned i = 0; i < v->n; i++) { double d; char nb[40]; memcpy(&d, v->p + 8u * i, 8); seq_fmt_num(d, nb, sizeof(nb)); bp_emit(&em, "%s%s", i ? "," : "", nb); }
                    bp_emit_raw(&em, "]");
                }
            } else {
                double d = v->num;
                char nb[40];
                if (ar->scale) seq_fmt_num(d * (double)ar->scale >= 0 ? floor(d * (double)ar->scale + 0.5) : ceil(d * (double)ar->scale - 0.5), nb, sizeof(nb));
                else if (ac->kind == SEQ_K_NUM) seq_fmt_num(d, nb, sizeof(nb));
                else seq_fmt_num(d >= 0 ? floor(d + 0.5) : ceil(d - 0.5), nb, sizeof(nb));
                bp_emit_raw(&em, nb);
            }
        }
    }
    bp_emit_raw(&em, "}");
    if (!bp_emit_ok(&em)) return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": the command does not fit", NULL, "use shorter data");
    st->req_off = (uint16_t)r->pool_len;
    st->req_len = (uint16_t)em.len;
    st->pin = (int8_t)(bd->value_bit >= 0 ? pin0 : -1);
    st->ret = bd->ret;
    st->vbit = bd->value_bit >= 0;
    st->key_off = 0xFFFFu;
    if (bd->ret == SEQ_RET_VALUE) {
        /* the reply key and its scale ride in the pool, after the request: the executor has no table */
        char *q = r->pool + r->pool_len + (uint32_t)em.len + 1u;
        const size_t room = r->pool_cap - (r->pool_len + (uint32_t)em.len + 1u);
        char sb[40];
        seq_fmt_num(bd->milli ? 0.001 : 1.0, sb, sizeof(sb));
        const int kn = snprintf(q, room, "%s%c%s", bd->value_key, '\0', sb);
        if (kn < 0 || (size_t)kn + 1u >= room) return perr(e, SEQ_E_TOO_LONG, st, (int)idx, step_txt, ": the program is too large", NULL, "use fewer or shorter commands");
        st->key_off = (uint16_t)(r->pool_len + (uint32_t)em.len + 1u);
        r->pool_len += (uint32_t)strlen(bd->value_key) + 1u + (uint32_t)strlen(q + strlen(bd->value_key) + 1u) + 1u;
    }
    r->pool_len += (uint32_t)em.len + 1u;
    st->dyn = 0;
    if (ndyn) {   /* after the request (and its reply key): a count, then the arguments */
        const uint32_t at = (r->pool_len + 3u) & ~3u;
        if (at + 4u + ndyn * sizeof(seq_dyn_t) > r->pool_cap || at + 1u > 0xFFFFu)
            return perr(e, SEQ_E_TOO_LONG, st, (int)idx, step_txt, ": the program is too large", NULL, "use fewer or shorter commands");
        for (unsigned q = 0; q < ndyn; q++)
            if (dv[q].pos == 0u) return perr(e, SEQ_E_BAD_ARG, st, (int)idx, step_txt, ": this argument cannot be computed during the run", NULL, "use a value known before the run");
        memset(r->pool + r->pool_len, 0, at + 4u - r->pool_len);
        r->pool[at] = (char)ndyn;
        memcpy(r->pool + at + 4u, dv, ndyn * sizeof(seq_dyn_t));
        r->pool_len = at + 4u + ndyn * (uint32_t)sizeof(seq_dyn_t);
        st->dyn = (uint16_t)(at + 1u);
    }
    return 0;
}


/* ---- split steps (phase 2) ---- */

typedef struct {
    uint16_t unknown;          /* pins whose state prepare cannot follow (an unsplit step changed them), SQ_UNK_* */
    bool     body_seen;        /* the mark pin's start and the trigger are planned */
    uint8_t  mark_level;
    uint32_t bit_ns;
    uint16_t body_pins;        /* pins a body step names (phase 5b: a safe_state step on another pin runs bounded) */
    uint16_t body_mode;        /* pins a body step does more to than write an output level */
    uint16_t out_ok;           /* pins that are outputs when the body starts (before the run or set in setup) */
    bool     out_init;
} seq_sp_t;

/* A gpio write of an output level (its frame is the same whatever level the pin had: a safe_state step on such a pin) */
static bool out_write(const seq_pstep_t *st, const char *req)
{
    return !st->dyn && !strncmp(req, "{\"cmd\":\"gpio\",\"la\":", 19) && strstr(req, "\"mode\":\"output\"") != NULL;
}

static void req_verb(const seq_run_t *r, const seq_pstep_t *st, char *out, size_t cap)
{
    const char *v = r->pool + st->req_off + 8;   /* the request begins {"cmd":"<verb>" */
    size_t n = 0;
    while (v[n] && v[n] != '"' && n + 1u < cap) { out[n] = v[n]; n++; }
    out[n] = '\0';
}

/* The pins an unsplit step may change the state of: its own, or all of them when it releases pins it
   does not name (a bus or sensor stop) or changes what every pin does (the I/O voltage, the image). */
/* Beyond the 14 pins: the analog state (the path, the DAC's channel, a stream) that dac_out's split relies
   on. dac_out itself is followed by the pod's split (seq_split_pod.c). */
#define SQ_UNK_ANALOG 0x4000u
/* The sensor manager's state (instances, their faults) that the sensor_fault split relies on: any other sensor
   step, or one that runs best effort, or a new image, and the pod's split stops following it. */
#define SQ_UNK_SENSOR 0x8000u

static uint16_t touches(const char *verb, uint16_t pins)
{
    static const char *const all[] = { "spi_stop", "i2c_stop", "sensor_stop", "fpga_image", "la_voltage", 0 };
    static const char *const own[] = { "la_pull", "la_dir", "spi_start", "i2c_start", "la_step", "gpio", 0 };
    static const char *const ana[] = { "analog_path", "dac_stop", "current_out", "adc_read", "adc_range", "calibrate", "fpga_image", 0 };
    uint16_t m = 0;
    for (const char *const *v = ana; *v; v++) if (!strcmp(*v, verb)) m = SQ_UNK_ANALOG;
    if (!strncmp(verb, "sensor_", 7) || !strcmp(verb, "fpga_image")) m |= SQ_UNK_SENSOR;
    for (const char *const *v = all; *v; v++) if (!strcmp(*v, verb)) return (uint16_t)(m | 0x3FFFu);
    for (const char *const *v = own; *v; v++) if (!strcmp(*v, verb)) return pins;
    return m;
}

/* What a split verb's prepare relies on: its pins, for dac_out and adc_read the analog state, for the sensor faults
   the sensor manager's. */
static uint16_t relies(const char *verb, uint16_t pins)
{
    return (uint16_t)(pins | ((!strcmp(verb, "dac_out") || !strcmp(verb, "adc_read")) ? SQ_UNK_ANALOG : 0u) |
                      (!strncmp(verb, "sensor_fault", 12) ? SQ_UNK_SENSOR : 0u));
}

static uint16_t frame_store(seq_run_t *r, const seq_frame_t *f)
{
    r->pool_len = (r->pool_len + 3u) & ~3u;
    const size_t n = offsetof(seq_frame_t, b) + f->len + f->plen;
    if (r->pool_len + n > r->pool_cap || r->pool_len + n >= SQ_NONE - 1u) return SQ_NONE;
    const uint16_t off = (uint16_t)r->pool_len;
    memcpy(r->pool + off, f, n);
    r->pool_len += (uint32_t)n;
    return off;
}

/* The static split, then the pod's checks. */
static int split_try(seq_run_t *r, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t cc,
                     char *why, size_t wc)
{
    code[0] = why[0] = '\0';
    if (!seq_split_static(json, f, 0)) {
        /* a dac_out that only routes, a delayed target_power, a long or CS-holding spi.xfer: they still change
           what the pod follows */
        if (r->h.split_prep && (!strncmp(json, "{\"cmd\":\"dac_out\"", 16) || !strncmp(json, "{\"cmd\":\"target_power\"", 21) ||
                                !strncmp(json + 8, "spi_xfer\"", 9) || !strncmp(json + 8, "i2c_xfer\"", 9))) {
            memset(f, 0, sizeof(*f));
            (void)r->h.split_prep(r->h.ctx, json, sec, t, f, code, cc, why, wc);
        }
        return SEQ_SPLIT_BEST;
    }
    /* no pod checks: the planner (no executor either) reports the static level; a pod without the split
       hooks runs everything best effort, as in phase 1 */
    if (!r->h.split_prep) return r->h.exec ? SEQ_SPLIT_BEST : SEQ_SPLIT_BOUNDED;
    return r->h.split_prep(r->h.ctx, json, sec, t, f, code, cc, why, wc);
}

/* One more GPIO_SET of the mark pin (and its post) on f. */
static bool mark_add(seq_frame_t *f, unsigned la, unsigned level)
{
    const uint8_t fr[3] = { 0x40u /* CMD_GPIO_SET */, (uint8_t)(la - 1u), (uint8_t)level };
    const uint8_t po[3] = { SEQ_PO_LEVEL, (uint8_t)la, (uint8_t)level };
    uint8_t keep[SEQ_FRAME_MAX];
    const unsigned np = f->plen;
    memcpy(keep, f->b + f->len, np);           /* the frames go before the post ops */
    f->plen = 0;
    if (!seq_frame_add(f, fr, 3)) { memcpy(f->b + f->len, keep, np); f->plen = (uint8_t)np; return false; }
    return seq_frame_post(f, keep, np) && seq_frame_post(f, po, 3);
}

/* a's frames and posts, then b's; the effect stays b's. */
static bool frame_merge(seq_frame_t *out, const seq_frame_t *a, const seq_frame_t *b)
{
    *out = *b;
    out->len = out->plen = 0;
    unsigned na = 0;
    for (unsigned o = 0; o < a->len; o += 1u + a->b[o], na++) if (!seq_frame_add(out, a->b + o + 1, a->b[o])) return false;
    for (unsigned o = 0; o < b->len; o += 1u + b->b[o]) if (!seq_frame_add(out, b->b + o + 1, b->b[o])) return false;
    out->eff = (uint8_t)(na + b->eff);
    return seq_frame_post(out, a->b + a->len, a->plen) && seq_frame_post(out, b->b + b->len, b->plen);
}

static void set_timing(seq_pstep_t *st, const seq_frame_t *f, uint32_t bit_ns)
{
    uint32_t lat, ex;
    seq_frame_cost(f, bit_ns, &lat, &ex);
    st->comp_ns = lat;
    const uint32_t w = ex + SEQ_GUARD_NS;
    st->win_ns = (uint16_t)(w > 0xFFFFu ? 0xFFFFu : w);
}

/* ---- waits (phase 4): wait_for steps and start_on ---- */

static int wait_refuse(seq_err_t *e, const seq_pstep_t *st, int step, const char *reason, const char *m, const char *fix)
{
    perr(e, SEQ_E_WAIT, st, step, m, NULL, NULL, fix);
    snprintf(e->bp, sizeof(e->bp), "%s", reason);
    return e->code;
}

/* The pin a wait watches: not the pod's own output here (mark_steps, trigger_out, a step before it that drives it). */
static int wait_pin_check(seq_run_t *r, const seq_sp_t *sp, const seq_pstep_t *st, int step, int la, const char *what, seq_err_t *e)
{
    char m[SEQ_MSG_MAX];
    if (la == r->mark_la || la == r->trig_la) {
        snprintf(m, sizeof(m), "%s: LA%d is the %s pin", what, la, la == r->mark_la ? "mark_steps" : "trigger_out");
        return wait_refuse(e, st, step, "pin", m, "wait on a pin the pod does not drive");
    }
    if (!(sp->unknown & (1u << (la - 1))) && r->h.wait_pin && r->h.wait_pin(r->h.ctx, (unsigned)la) == 1) {
        snprintf(m, sizeof(m), "%s: the pod drives LA%d here (an output, a bus or an emulation on it)", what, la);
        return wait_refuse(e, st, step, "pin", m, "make the pin an input first, for example bp.gpio(5).input() in setup()");
    }
    return 0;
}

/* The gateware's edge latch (v70): the pod's hooks, or the planner's hard_plan option. */
static bool wait_avail(const seq_run_t *r)
{
    return r->h.hard_avail ? (r->h.hard_edge && r->h.hard_status && r->hard_ok) : r->opts.hard_plan;
}

static int start_on_check(seq_run_t *r, const seq_sp_t *sp, seq_err_t *e)
{
    if (r->start_la <= 0) return 0;
    if (!wait_avail(r))
        return wait_refuse(e, NULL, -1, "gateware", "start_on: the gateware has no edge latch (version 70 or later)", "update the pod's firmware, or start the run without start_on");
    if (r->trig_la > 0)
        return wait_refuse(e, NULL, -1, "trigger_out", "start_on: trigger_out at t0 cannot run with start_on (t0 is the external edge)",
                           "drop trigger_out, or pulse a pin with bp.trigger_out(...) as the first step");
    if (r->opts.capture && r->opts.capture[0])
        return wait_refuse(e, NULL, -1, "capture", "start_on: a run's capture cannot run with start_on yet", "capture without start_on, or use bp.wait_for in the body");
    return wait_pin_check(r, sp, NULL, -1, r->start_la, "start_on", e);
}

/* Before the first timed step: the mark pin's start (driven low, before t0) and the trigger at t0. */
static int body_start(seq_run_t *r, seq_sp_t *sp, seq_err_t *e)
{
    sp->body_seen = true;
    { const int rc = start_on_check(r, sp, e); if (rc) return rc; }
    char code[8], why[SEQ_MSG_MAX], req[96];
    seq_frame_t f;
    if (r->mark_la > 0) {
        snprintf(req, sizeof(req), "{\"cmd\":\"gpio\",\"la\":%d,\"mode\":\"output\",\"level\":0}", r->mark_la);
        const int rc = split_try(r, req, SQ_SEC_SETUP, 0, &f, code, sizeof(code), why, sizeof(why));
        if (rc != SEQ_SPLIT_BOUNDED || (r->pre_frame = frame_store(r, &f)) == SQ_NONE) {
            char m[SEQ_MSG_MAX];
            snprintf(m, sizeof(m), "mark_steps: LA%d cannot be driven: %.100s", r->mark_la, why[0] ? why : "the pod is out of memory");
            perr(e, rc == SEQ_SPLIT_REFUSE ? SEQ_E_STEP : SEQ_E_BAD_ARG, NULL, -1, m, NULL, NULL, "pick a free pin for mark_steps");
            snprintf(e->bp, sizeof(e->bp), "%s", code);
            return e->code;
        }
        sp->mark_level = 0;
    }
    if (r->trig_la > 0) {
        snprintf(req, sizeof(req), "{\"cmd\":\"la_step\",\"la\":%d,\"steps\":1,\"delay_us\":1,\"trigger\":true}", r->trig_la);
        const int rc = split_try(r, req, SQ_SEC_BODY, 0, &f, code, sizeof(code), why, sizeof(why));
        if (rc != SEQ_SPLIT_BOUNDED || (r->trig_frame = frame_store(r, &f)) == SQ_NONE) {
            char m[SEQ_MSG_MAX];
            snprintf(m, sizeof(m), "trigger_out: LA%d cannot pulse at t0: %.100s", r->trig_la, why[0] ? why : "the pod is out of memory");
            perr(e, rc == SEQ_SPLIT_REFUSE ? SEQ_E_STEP : SEQ_E_BAD_ARG, NULL, -1, m, NULL, NULL, "pick a free pin for trigger_out");
            snprintf(e->bp, sizeof(e->bp), "%s", code);
            return e->code;
        }
        seq_pstep_t tmp;
        memset(&tmp, 0, sizeof(tmp));
        set_timing(&tmp, &f, sp->bit_ns);
        r->trig_comp_ns = tmp.comp_ns;
        r->trig_win_ns = tmp.win_ns;
    }
    return 0;
}

/* After build_call and the gate: the step's level, frame, resource; the mark toggle. */
static int split_step(seq_run_t *r, seq_sp_t *sp, seq_pstep_t *st, unsigned idx, uint16_t pins, seq_err_t *e)
{
    char verb[24], code[8], why[SEQ_MSG_MAX];
    req_verb(r, st, verb, sizeof(verb));
    const char *req = r->pool + st->req_off;
    const bool trig = strstr(req, "\"trigger\":true") != NULL;
    const bool timed = SEQ_TIMED(st->sec);
    const uint8_t psec = timed ? (uint8_t)SQ_SEC_BODY : st->sec;   /* the pod's split knows the body (a task's steps are timed too) */
    st->conflict = -1;
    st->frame = SQ_NONE;
    if (trig) st->xf |= SEQ_XF_TRIGGER;
    if (!sp->out_init) {   /* the outputs before the run (the pod's table, through the planner image) */
        sp->out_init = true;
        for (unsigned la = 1; la <= 14u && r->h.pin_before; la++) if (r->h.pin_before(r->h.ctx, la) >= 0) sp->out_ok |= (uint16_t)(1u << (la - 1u));
    }
    if (st->sec == SQ_SEC_SETUP) { if (out_write(st, req)) sp->out_ok |= pins; else sp->out_ok &= (uint16_t)~touches(verb, pins); }
    if (timed) { sp->body_pins |= pins; if (!out_write(st, req)) sp->body_mode |= pins; }
    if (timed && !sp->body_seen) { int rc = body_start(r, sp, e); if (rc) return rc; }
    if (timed && r->mark_la > 0 && (pins & (1u << (r->mark_la - 1)))) {
        char m[SEQ_MSG_MAX];
        snprintf(m, sizeof(m), "step %u (bp.%.20s) uses LA%d, the mark_steps pin", idx, k_seq_names[st->bi].name, r->mark_la);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use another pin for mark_steps");
    }
    seq_frame_t f;
    const seq_split_def_t *d = st->dyn ? NULL : seq_split_def(verb);   /* run-time arguments: the whole handler */
    int lv = SEQ_SPLIT_BEST;
    why[0] = '\0';
    if (!d && r->h.split_prep) {   /* the bus sessions the pod follows for spi.xfer and i2c.write */
        static const char *const sess[] = { "spi_start", "i2c_start", "spi_stop", "i2c_stop", "fpga_image", 0 };
        for (const char *const *v = sess; *v; v++)
            if (!strcmp(*v, verb)) { memset(&f, 0, sizeof(f)); (void)r->h.split_prep(r->h.ctx, req, psec, st->t, &f, code, sizeof(code), why, sizeof(why)); }
        why[0] = '\0';
    }
    const bool rd = !strcmp(req, "{\"cmd\":\"gpio\"}");   /* gpio.read: relies on no pin's state */
    if (d && st->sec != SQ_SEC_FINALLY && (rd || !(relies(verb, pins) & sp->unknown))) {
        /* chained (no sleep/at since the previous body call): schedule() moves it after what it waits for */
        bool chained = false;
        for (unsigned j = idx; timed && j-- > 0 && r->steps[j].sec == st->sec;) {
            if (r->steps[j].kind == SQ_K_SLEEP || r->steps[j].kind == SQ_K_AT || (r->steps[j].xf & SEQ_XF_WAIT)) break;
            if (r->steps[j].kind == SQ_K_CALL) { chained = true; break; }
        }
        lv = split_try(r, req, (uint8_t)(psec | (chained ? SEQ_SEC_CHAINED : 0u)), st->t, &f, code, sizeof(code), why, sizeof(why));
        if (lv == SEQ_SPLIT_REFUSE && timed) {
            char m[SEQ_MSG_MAX];
            snprintf(m, sizeof(m), "step %u (bp.%.20s) would be refused: %.80s", idx, k_seq_names[st->bi].name, why);
            perr(e, SEQ_E_STEP, st, (int)idx, m, NULL, NULL, "fix the cause or run the sequence another way; nothing ran");
            snprintf(e->bp, sizeof(e->bp), "%s", code);
            return e->code;
        }
        if (lv == SEQ_SPLIT_BOUNDED) {
            /* the step train's engine is its own resource; the link is shared by every FPGA step */
            st->res = !strcmp(verb, "la_step") ? (uint8_t)SEQ_RES_STEPPER : f.res;
            st->dur_us = (f.dur_ns + 999u) / 1000u;
        }
    }
    if (d && lv != SEQ_SPLIT_BOUNDED) {   /* best effort: still on its resource (a step train, the power expander) */
        seq_frame_t g;
        if (seq_split_static(req, &g, 0) && g.res != SEQ_RES_FPGA) {
            st->res = !strcmp(verb, "la_step") ? (uint8_t)SEQ_RES_STEPPER : g.res;
            st->dur_us = (g.dur_ns + 999u) / 1000u;
        }
    }
    if (lv != SEQ_SPLIT_BOUNDED) sp->unknown |= touches(verb, pins);
    if (trig && (lv != SEQ_SPLIT_BOUNDED || !timed)) {
        char m[SEQ_MSG_MAX];
        snprintf(m, sizeof(m), "step %u: trigger_out runs only bounded, in the timed body: %.80s", idx,
                 why[0] ? why : (timed ? "the pin's state is not known before the run" : "it is not in the body"));
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use a pin no other step changes, in the body");
    }
    if (!timed) return 0;
    if (lv == SEQ_SPLIT_BOUNDED) {
        st->level = SEQ_LV_BOUNDED;
        st->late_max_100ns = (uint8_t)(d->late_max_ns / 100u);
    }
    if (r->mark_la > 0) {
        sp->mark_level ^= 1u;
        if (lv != SEQ_SPLIT_BOUNDED) { memset(&f, 0, sizeof(f)); f.kind = SEQ_FK_FPGA; f.res = SEQ_RES_FPGA; }
        if (!mark_add(&f, (unsigned)r->mark_la, sp->mark_level))
            return perr(e, SEQ_E_BAD_ARG, st, (int)idx, "mark_steps: the step's write is too long", NULL, NULL, "drop mark_steps");
        st->xf |= SEQ_XF_MARK;
        lv = SEQ_SPLIT_BOUNDED;   /* a frame to store (a best-effort step runs it as it starts) */
    }
    if (lv != SEQ_SPLIT_BOUNDED) return 0;
    /* the trigger at t0 rides in the same write as a bounded FPGA step that comes too soon after it */
    if (r->trig_frame != SQ_NONE && r->trig_step < 0 && st->level == SEQ_LV_BOUNDED && f.kind == SEQ_FK_FPGA && !(f.flags & (SEQ_FF_PRE | SEQ_FF_READ)) &&
        st->t * 1000000000ull / SEQ_TICKS_PER_S < (uint64_t)r->trig_win_ns + SEQ_GUARD_NS) {
        seq_frame_t m;
        if (frame_merge(&m, (const seq_frame_t *)(const void *)(r->pool + r->trig_frame), &f)) {
            f = m;
            r->trig_step = (int16_t)idx;
        }
    }
    if (st->level == SEQ_LV_BOUNDED) set_timing(st, &f, sp->bit_ns);
    if ((st->frame = frame_store(r, &f)) == SQ_NONE)
        return perr(e, SEQ_E_TOO_LONG, st, (int)idx, "the program is too large", NULL, NULL, "use fewer commands");
    return 0;
}

/* The schedulability check over a section: bounded FPGA windows may not overlap, nor two step trains;
   a masked window stays under SEQ_WINDOW_MAX_NS. Step -1 is the trigger_out pulse. */
static int conflict(seq_run_t *r, seq_err_t *e, int i, int j, unsigned res, const char *detail)
{
    if (r->opts.allow_overlap && i >= 0 && i != j) {
        if (r->steps[i].conflict < 0) r->steps[i].conflict = (int16_t)j;
        return 0;
    }
    const seq_pstep_t *st = i >= 0 ? &r->steps[i] : NULL;
    perr(e, SEQ_E_SCHEDULE, st, i, detail, NULL, NULL, "leave more time between them, use another resource, or allow_overlap=True");
    e->other = (int16_t)j;
    e->res = (uint8_t)res;
    snprintf(e->bp, sizeof(e->bp), "%.11s", seq_res_name(res));   /* the resource's name, for the error's args */
    return e->code;
}

static int64_t ns_of(uint64_t ticks) { return (int64_t)(ticks * 1000000000ull / SEQ_TICKS_PER_S); }

/* After a step train ends: the guard and the loop's margin before the next train's write. */
#define STEP_GAP_NS ((int64_t)SEQ_GUARD_NS + (int64_t)SEQ_CHAIN_MARGIN_NS)

static uint64_t ticks_of(int64_t ns) { return ns <= 0 ? 0 : (uint64_t)((ns * (int64_t)SEQ_TICKS_PER_S + 999999999) / 1000000000); }

/* The pre-window work of a bounded step (SEQ_FF_PRE), in ns; 0 for other steps. */
static int64_t pre_ns(const seq_run_t *r, const seq_pstep_t *st)
{
    if (st->level != SEQ_LV_BOUNDED || st->frame == SQ_NONE) return 0;
    const seq_frame_t *f = (const seq_frame_t *)(const void *)(r->pool + st->frame);
    return !(f->flags & SEQ_FF_PRE) ? 0 : f->res == SEQ_RES_ADC ? (int64_t)SEQ_PRE_ADC_NS : (int64_t)SEQ_PRE_BUS_NS;
}


/* A wait's detection and reaction after its time. A UART or CAN wait's time is when the executor saw the bytes (no
   edge before it to catch up with, slow polls or not): the executor's few us, then the fast reaction. */
static int64_t wait_det(const seq_pstep_t *st, uint32_t bit_ns)
{
    return st->wedge >= SEQ_EDGE_UART ? (int64_t)SEQ_WAIT_CPU_NS : (int64_t)seq_wait_detect_ns(st->dur_us, bit_ns);
}
static int64_t wait_react(const seq_pstep_t *st)
{
    return st->wedge >= SEQ_EDGE_UART ? (int64_t)SEQ_WAIT_REACT_NS : (int64_t)seq_wait_react_ns(st->dur_us);
}

/* A for loop over a range known to be non-empty: its entry is no decision (it never jumps), so the first iteration is
   planned like straight-line code, as its unrolled form. */
static bool loop_enters(const seq_pstep_t *st)
{
    return st->kind == SQ_K_LOOP && !(st->flags & SQ_SF_WHILE) && (st->inc > 0 ? st->lo < st->hi : st->lo > st->hi);
}

/* Every jump: t0 moves so that its target runs at the jump's own (logical) time, plus what the decision needs (the
   target's first call at least SEQ_DECIDE_NS after the jump's decision time). Runs after the linear plan. */
static void flow_edges(seq_run_t *r)
{
    for (unsigned i = 0; i < r->nsteps; i++) {
        seq_pstep_t *st = &r->steps[i];
        if (!SEQ_TIMED(st->sec) || !SQ_K_FLOW(st->kind) || st->kind == SQ_K_DEADLINE || st->kind == SQ_K_DEADLINE_END) continue;
        if (loop_enters(st)) { st->dj = 0; continue; }
        const unsigned k = st->tgt;
        const bool in = k < r->nsteps && r->steps[k].sec == st->sec;   /* a task's jumps end at its TASK_END at the latest */
        const uint64_t tk = in ? r->steps[k].t : r->end_t[SQ_SEC_BODY];
        int64_t dj = (int64_t)(st->t - tk);
        unsigned c = k;
        while (in && c < r->nsteps && r->steps[c].sec == st->sec && r->steps[c].kind != SQ_K_CALL && !SQ_K_FLOW(r->steps[c].kind)) c++;
        if (in && c < r->nsteps && r->steps[c].sec == st->sec && r->steps[c].kind == SQ_K_CALL) {
            seq_pstep_t *cs = &r->steps[c];
            const bool bnd = cs->level == SEQ_LV_BOUNDED;
            const int64_t at = ns_of(st->t) + ns_of(cs->t) - ns_of(tk);   /* on this path */
            int64_t need = ns_of(st->dec) + SEQ_DECIDE_NS;
            const int64_t own = ns_of(st->dec) + (bnd ? (int64_t)cs->comp_ns + SEQ_GUARD_NS + pre_ns(r, cs) : 0);
            if (own > need) need = own;
            if (at < need) { dj += (int64_t)ticks_of(need - at); cs->flags |= SEQ_PF_DECIDE; }
            const int64_t at2 = at > need ? at : need;
            const uint64_t g = ticks_of(at2 - ns_of(st->dec)) + 1u;
            if (cs->dec == 0u || g < cs->dec) cs->dec = g;   /* the least time the executor is free before it, on any path */
        }
        st->dj = dj;
    }
}

/* A body step with no sleep/at since the previous call chains: it moves to run right after the previous
   step on its resource is free (its write's end + the guard, or the train's end + the guard), and every
   later step moves with it until the next at(). Only an explicit gap (a sleep or at) that is too short
   is a conflict. */
/* What a task's range starts with: the body's pending reaction at its TASK step (an edge or a decision just before it). */
typedef struct { int64_t react_at, det_at; bool decide; } sched_in_t;
static int schedule_sec(seq_run_t *r, seq_err_t *e, uint8_t sec, uint64_t shift0, sched_in_t *in)
{
    int64_t fpga_end = INT64_MIN, step_end = INT64_MIN;
    int fpga_who = -2, step_who = -2;
    int64_t res_end[SEQ_RES__N];   /* the other resources (power expander, CAN): busy until, after the effect */
    int res_who[SEQ_RES__N];
    for (unsigned k = 0; k < SEQ_RES__N; k++) { res_end[k] = INT64_MIN; res_who[k] = -2; }
    uint64_t shift = shift0;     /* ticks every later step moves by (a task: its TASK step's move) */
    bool gap = true;             /* a sleep or at since the last call (the first call is never chained) */
    char m[SEQ_MSG_MAX];
    /* after an edge (start_on's at t0, a wait's at its time): the first call comes at least the reaction later, and
       its own work (the window, the pre-window work) starts after the executor has seen the edge */
    int64_t react_at = INT64_MIN, det_at = INT64_MIN;
    int64_t done = 0;            /* the executor is done with the steps so far (ns): a decision's time */
    bool decide = false;         /* the pending reaction is a decision's (if, loop, deadline), not an edge's */
    if (sec != SQ_SEC_BODY) { react_at = in->react_at; det_at = in->det_at; decide = in->decide; done = det_at > 0 ? det_at : 0; }
    else if (r->start_la > 0) { react_at = seq_wait_react_ns(r->start_to_us); det_at = seq_wait_detect_ns(r->start_to_us, r->h.link_bit_ns ? r->h.link_bit_ns(r->h.ctx) : 0u); }
    if (sec == SQ_SEC_BODY && r->trig_frame != SQ_NONE && r->trig_step < 0) {
        fpga_end = -(int64_t)r->trig_comp_ns + (int64_t)r->trig_win_ns - SEQ_GUARD_NS;
        fpga_who = -1;
        step_end = 2000;   /* 1 us high, 1 us low */
        step_who = -1;
    }
    for (unsigned i = 0; i < r->nsteps; i++) {
        seq_pstep_t *st = &r->steps[i];
        if (st->sec != sec) continue;
        if (st->kind == SQ_K_AT) { shift = shift0; st->t += shift0; gap = true; continue; }   /* a task's at() is from its start */
        st->t += shift;
        if (st->kind == SQ_K_TASK && r->tk) {   /* the task's range starts with the reaction still pending here */
            unsigned k = 0;
            while (r->tk->task_step[k] != i) k++;
            in[k].react_at = react_at; in[k].det_at = det_at; in[k].decide = decide;
            continue;
        }
        if (st->kind == SQ_K_SLEEP) { gap = true; continue; }
        if (loop_enters(st)) continue;
        if (SQ_K_FLOW(st->kind)) {
            /* a decision: once the steps before it are done (it takes no time on the plan); the next step comes at least
               SEQ_DECIDE_NS later, and nothing before it can collide with what comes after (another arm, the next iteration) */
            int64_t d = done;
            if (det_at != INT64_MIN && det_at > d) d = det_at;
            if (fpga_end > d) d = fpga_end;
            if (step_end > d) d = step_end;
            for (unsigned k = 0; k < SEQ_RES__N; k++) if (res_end[k] > d) d = res_end[k];
            if (d < 0) d = 0;
            st->dec = ticks_of(d);
            done = d;
            react_at = d + SEQ_DECIDE_NS;
            det_at = d;
            decide = true;
            gap = true;
            fpga_end = step_end = INT64_MIN;
            fpga_who = step_who = -2;
            for (unsigned k = 0; k < SEQ_RES__N; k++) { res_end[k] = INT64_MIN; res_who[k] = -2; }
            continue;
        }
        if (st->kind != SQ_K_CALL) continue;
        if (st->xf & SEQ_XF_WAIT) {
            react_at = ns_of(st->t) + wait_react(st);
            det_at = ns_of(st->t) + wait_det(st, r->h.link_bit_ns ? r->h.link_bit_ns(r->h.ctx) : 0u);
            if (det_at > done) done = det_at;
            decide = false;
            gap = true;
            continue;
        }
        const bool chained = !gap;
        gap = false;
        const seq_frame_t *f = st->frame != SQ_NONE ? (const seq_frame_t *)(const void *)(r->pool + st->frame) : NULL;
        const bool bnd = st->level == SEQ_LV_BOUNDED;
        if (react_at != INT64_MIN) {   /* the first call after an edge */
            int64_t need = react_at;
            const int64_t own = det_at + (bnd ? (int64_t)st->comp_ns + SEQ_GUARD_NS + pre_ns(r, st) : 0);
            if (own > need) need = own;
            if (ns_of(st->t) < need) {
                const uint64_t d = ticks_of(need - ns_of(st->t));
                st->t += d;
                shift += d;
                if (decide) st->flags |= SEQ_PF_DECIDE; else st->xf |= SEQ_XF_REACT;
            }
            if (decide) st->dec = ticks_of(ns_of(st->t) - det_at) + 1u;   /* the executor is free this long before it */
            react_at = INT64_MIN;
            decide = false;
        }
        const int64_t back = bnd && f ? (int64_t)f->extra_us * 1000 : 0;
        if (bnd && st->win_ns > SEQ_WINDOW_MAX_NS) {
            snprintf(m, sizeof(m), "step %u masks interrupts for %u us, at most %u us", i, (unsigned)(st->win_ns / 1000u), SEQ_WINDOW_MAX_NS / 1000u);
            const bool ov = r->opts.allow_overlap; r->opts.allow_overlap = false;
            const int rc = conflict(r, e, (int)i, (int)i, SEQ_RES_FPGA, m);
            r->opts.allow_overlap = ov;
            return rc;
        }
        if (chained) {   /* move it after whatever it waits for */
            int64_t t = ns_of(st->t), need = 0;
            if (bnd && fpga_who != -2) {
                const int64_t w0 = t - st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st);
                if (fpga_end + SEQ_CHAIN_MARGIN_NS - w0 > need) need = fpga_end + SEQ_CHAIN_MARGIN_NS - w0;
            }
            if (st->res == SEQ_RES_STEPPER && step_who != -2) {
                const int64_t s0 = bnd ? t - back : t;
                if (step_end + STEP_GAP_NS - s0 > need) need = step_end + STEP_GAP_NS - s0;
            }
            if (st->res > SEQ_RES_STEPPER && st->res < SEQ_RES__N && res_who[st->res] != -2 && res_end[st->res] - t > need)
                need = res_end[st->res] - t;
            if (need > 0) {
                const uint64_t d = ticks_of(need);
                st->t += d;
                shift += d;
                st->xf |= SEQ_XF_CHAIN;
            }
        }
        const int64_t t = ns_of(st->t);
        if (bnd) {
            const int64_t w1 = t - st->comp_ns - SEQ_GUARD_NS + st->win_ns, w0 = w1 - st->win_ns - pre_ns(r, st);
            if (w0 < fpga_end + (fpga_who >= 0 ? (int64_t)SEQ_CHAIN_MARGIN_NS : 0)) {   /* the chain's spacing is the minimum gap */
                if (fpga_who >= 0) snprintf(m, sizeof(m), "step %u comes %ld us after step %d; the masked writes need %ld us", i,
                                            (long)((t - ns_of(r->steps[fpga_who].t)) / 1000), fpga_who,
                                            (long)((fpga_end + SEQ_CHAIN_MARGIN_NS - w0 + t - ns_of(r->steps[fpga_who].t) + 999) / 1000));
                else snprintf(m, sizeof(m), "step %u comes too soon after the trigger_out pulse at t0 on the FPGA link", i);
                if (conflict(r, e, (int)i, fpga_who, SEQ_RES_FPGA, m)) return e->code;
            }
            if (w1 > fpga_end) { fpga_end = w1; fpga_who = (int)i; }
        }
        if (st->res == SEQ_RES_STEPPER) {
            const int64_t s0 = bnd ? t - back : t;
            const int64_t s1 = s0 + (int64_t)st->dur_us * 1000 + (bnd ? 0 : (int64_t)SEQ_BE_SLACK_NS);
            if (s0 < step_end + (step_who >= 0 ? (int64_t)STEP_GAP_NS : 0)) {
                snprintf(m, sizeof(m), "step %u starts a step train while %s still runs", i, step_who >= 0 ? "an earlier one" : "the trigger_out pulse");
                if (conflict(r, e, (int)i, step_who, SEQ_RES_STEPPER, m)) return e->code;
            }
            if (s1 > step_end) { step_end = s1; step_who = (int)i; }
        }
        if (st->res > SEQ_RES_STEPPER && st->res < SEQ_RES__N) {
            const int w = res_who[st->res];
            if (w != -2 && t < res_end[st->res]) {
                snprintf(m, sizeof(m), "step %u comes %ld us after step %d; %s needs %ld us", i, (long)((t - ns_of(r->steps[w].t)) / 1000), w,
                         seq_res_name(st->res), (long)((res_end[st->res] - ns_of(r->steps[w].t) + 999) / 1000));
                if (conflict(r, e, (int)i, w, st->res, m)) return e->code;
            }
            if (t + (int64_t)st->dur_us * 1000 > res_end[st->res]) { res_end[st->res] = t + (int64_t)st->dur_us * 1000; res_who[st->res] = (int)i; }
        }
        {   /* when the executor is done with it */
            /* a best-effort call: when it starts (its handler's time is not known; a step after a decision on it may run late) */
            const int64_t de = bnd ? t - st->comp_ns - SEQ_GUARD_NS + st->win_ns + SEQ_CHAIN_MARGIN_NS : t;
            if (de > done) done = de;
        }
    }
    if (r->flow && sec == SQ_SEC_BODY) r->end_t[SQ_SEC_BODY] += shift;
    return 0;
}

/* The body, then each task's range (moved with its TASK step); then the jumps. */
static int schedule(seq_run_t *r, seq_err_t *e)
{
    sched_in_t in[SQ_TASK_MAX];
    uint64_t t0[SQ_TASK_MAX];
    const unsigned nt = r->tk ? r->tk->ntask : 0u;
    for (unsigned k = 0; k < nt; k++) t0[k] = r->steps[r->tk->task_step[k]].t;
    int rc = schedule_sec(r, e, SQ_SEC_BODY, 0, in);
    for (unsigned k = 0; k < nt && !rc; k++) rc = schedule_sec(r, e, (uint8_t)(SEQ_SEC_T0 + k), r->steps[r->tk->task_step[k]].t - t0[k], &in[k]);
    if (!rc && r->flow) flow_edges(r);
    return rc;
}

static bool cross_busy(const seq_run_t *r, unsigned i, int64_t a, int64_t b);
static bool busy_of(const seq_run_t *r, const seq_pstep_t *st, int64_t *a, int64_t *b);
/* require="bounded" (before schedule) / "hard" (after hard_pass): the first body step below the level.
   SEQ_E_LEVEL: e->other is the step's level (SEQ_LV_*), e->res the required one (SEQ_REQ_*). */
static int require_check(seq_run_t *r, seq_err_t *e, bool after)
{
    if (r->opts.require != (after ? SEQ_REQ_HARD : SEQ_REQ_BOUNDED)) return 0;
    const bool hard = after;
    const uint8_t need = hard ? SEQ_LV_HARD : SEQ_LV_BOUNDED;
    bool any = false;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (!SEQ_TIMED(st->sec) || st->kind != SQ_K_CALL || (st->xf & SEQ_XF_WAIT)) continue;
        any = true;
        if (st->level >= need) continue;
        char m[SEQ_MSG_MAX];
        const char *fix = "use a command that runs bounded, or drop require";
        if (!hard) snprintf(m, sizeof(m), "step %u (bp.%.20s) would run best effort", i, k_seq_names[st->bi].name);
        else if (!r->hard_ok) { snprintf(m, sizeof(m), "step %u (bp.%.20s): the gateware has no hard timing (version 70 or later)", i, k_seq_names[st->bi].name); fix = "update the gateware, or use require=\"bounded\""; }
        else if (st->level == SEQ_LV_BOUNDED && st->frame != SQ_NONE && !seq_hard_fits((const seq_frame_t *)(const void *)(r->pool + st->frame))) {
            snprintf(m, sizeof(m), "step %u (bp.%.20s) writes no FPGA frame that can be armed", i, k_seq_names[st->bi].name);
            fix = "use require=\"bounded\"";
        } else if (st->level == SEQ_LV_BOUNDED) {
            int64_t a, b;
            const bool x = r->tk && busy_of(r, st, &a, &b) && cross_busy(r, i, a - 45000, b + 15000);   /* as its hard window */
            snprintf(m, sizeof(m), "step %u (bp.%.20s) is too close to the step before or after it%s to be armed in between", i, k_seq_names[st->bi].name,
                     x ? " (or another task's)" : "");
            fix = "leave more time around it (the arm takes about 40 us), or use require=\"bounded\"";
        } else snprintf(m, sizeof(m), "step %u (bp.%.20s) would run best effort", i, k_seq_names[st->bi].name);
        perr(e, SEQ_E_LEVEL, st, (int)i, m, NULL, NULL, fix);
        e->other = (int16_t)st->level;
        e->res = r->opts.require;
        return e->code;
    }
    if (hard && !any) {
        perr(e, SEQ_E_LEVEL, NULL, -1, "the body has no step to run hard", NULL, NULL, "use require=\"bounded\"");
        e->other = SEQ_LV_BEST_EFFORT;
        e->res = SEQ_REQ_HARD;
        return e->code;
    }
    return 0;
}

/* require="bounded" or "hard": no step may come too soon after a decision on some path (it would run later than planned). */
static int require_decide(seq_run_t *r, seq_err_t *e)
{
    if (r->opts.require == SEQ_REQ_NONE || !r->flow) return 0;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (!SEQ_TIMED(st->sec) || st->kind != SQ_K_CALL || !(st->flags & SEQ_PF_DECIDE)) continue;
        char m[SEQ_MSG_MAX];
        snprintf(m, sizeof(m), "step %u (bp.%.20s) comes less than %u us after a decision (if, a loop, a deadline) on some path",
                 i, k_seq_names[st->bi].name, SEQ_DECIDE_NS / 1000u);
        perr(e, SEQ_E_LEVEL, st, (int)i, m, NULL, NULL, "leave 20 us after the decision (a sleep before the step), or drop require");
        e->other = (int16_t)st->level;
        e->res = r->opts.require;
        return e->code;
    }
    return 0;
}

/* Phase 4: a bounded FPGA step becomes hard when the gateware has the apply pulse, its frames fit the arm buffer,
   and its arm (before the strobe edge) and status read (after the replay) fit between the steps around it: the
   executor runs one step at a time, so the previous step must be done before the arm starts, and the status read
   done before the next step's own link work. Runs after schedule() (the bounded plan is the fallback). */
static int64_t hard_start(const seq_run_t *r, const seq_pstep_t *st)
{
    const int64_t t = ns_of(st->t);
    if (st->level == SEQ_LV_HARD) return t - st->comp_ns - st->win_ns - SEQ_HARD_PREP_NS;   /* the executor's prep first */
    if (st->level == SEQ_LV_BOUNDED && st->frame != SQ_NONE) return t - st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st);
    return t;
}
static void hard_sec(seq_run_t *r, uint32_t bit_ns, uint8_t sec)
{
    int64_t prev_end = INT64_MIN;
    if (sec == SQ_SEC_BODY && r->trig_frame != SQ_NONE && r->trig_step < 0) prev_end = -(int64_t)r->trig_comp_ns + (int64_t)r->trig_win_ns;
    if (sec == SQ_SEC_BODY && r->cap.state) { const int64_t c = -(int64_t)r->cap.back_ns + r->cap.win_ns + SEQ_CHAIN_MARGIN_NS; if (c > prev_end) prev_end = c; }
    const uint32_t stat_ns = seq_hard_status_ns(bit_ns);
    if (r->start_la > 0) prev_end = seq_wait_detect_ns(r->start_to_us, bit_ns);   /* t0 is the edge: seen this much later */
    for (unsigned i = 0; i < r->nsteps; i++) {
        seq_pstep_t *st = &r->steps[i];
        if (st->sec == sec && SQ_K_FLOW(st->kind)) { if (!loop_enters(st) && ns_of(st->dec) > prev_end) prev_end = ns_of(st->dec); continue; }
        if (st->sec != sec || st->kind != SQ_K_CALL) continue;
        const int64_t t = ns_of(st->t);
        const int64_t pe = st->dec && t - ns_of(st->dec - 1u) > prev_end ? t - ns_of(st->dec - 1u) : prev_end;   /* every path to it */
        if (st->xf & SEQ_XF_WAIT) {   /* the steps after it start once its edge is seen */
            const int64_t d = t + wait_det(st, bit_ns);
            /* a UART or CAN wait starts after the steps before it are done (a transfer too): its match is the time */
            if (d > prev_end || st->wedge >= SEQ_EDGE_UART) prev_end = d;
            continue;
        }
        const seq_frame_t *f = st->frame != SQ_NONE ? (const seq_frame_t *)(const void *)(r->pool + st->frame) : NULL;
        /* not a write that sets a wait's latch: the edge would overwrite its apply's timestamp before the status read */
        if (st->level == SEQ_LV_BOUNDED && f && seq_hard_fits(f) && !(f->flags & SEQ_FF_ASYNC) && !(st->xf & (SEQ_XF_LATCH | SEQ_XF_PRELATCH))) {
            const uint32_t hclk = seq_hard_lat_hclk(f);
            const uint32_t lat = (uint32_t)(((uint64_t)hclk * 1000000000ull + SEQ_HARD_CLK_HZ) / (2ull * SEQ_HARD_CLK_HZ));
            const uint32_t arm = seq_hard_arm_ns(f, bit_ns) + (uint32_t)pre_ns(r, st);
            const int64_t start = t - lat - arm;
            const int64_t end = t + stat_ns;
            int64_t next = INT64_MAX;
            for (unsigned j = i + 1u; j < r->nsteps && r->steps[j].sec == sec; j++) {
                if (loop_enters(&r->steps[j])) continue;
                if (SQ_K_FLOW(r->steps[j].kind)) { next = ns_of(r->steps[j].dec) + SEQ_DECIDE_NS; break; }
                if (r->steps[j].kind == SQ_K_CALL) {   /* a wait sets its latch at its time: the status read is done by then */
                    next = (r->steps[j].xf & SEQ_XF_WAIT) ? ns_of(r->steps[j].t) : hard_start(r, &r->steps[j]);
                    break;
                }
            }
            /* tasks: not where another cursor's step is planned (the body's steps keep theirs: a task's runs bounded) */
            if (hclk < 65536u && start - SEQ_HARD_PREP_NS >= pe && end <= next && (!r->tk || !cross_busy(r, i, start - SEQ_HARD_PREP_NS, end))) {
                st->lat_hclk = (uint16_t)hclk;
                st->bcomp_ns = st->comp_ns;
                st->comp_ns = lat;
                st->win_ns = arm;
                st->level = SEQ_LV_HARD;
                r->nhard++;
            }
        }
        int64_t e;
        if (st->level == SEQ_LV_HARD) e = t + stat_ns;
        else if (st->level == SEQ_LV_BOUNDED && f) e = t - st->comp_ns - SEQ_GUARD_NS + st->win_ns + SEQ_CHAIN_MARGIN_NS + (int64_t)((f->flags & SEQ_FF_ASYNC) ? SEQ_ASYNC_MAX_NS : 0u);
        else e = t + SEQ_BE_SLACK_NS;
        if (e > prev_end) prev_end = e;
    }
}
static void hard_pass(seq_run_t *r, uint32_t bit_ns)
{
    if (!r->hard_ok) return;
    hard_sec(r, bit_ns, SQ_SEC_BODY);
    for (unsigned k = 0; r->tk && k < r->tk->ntask; k++) hard_sec(r, bit_ns, (uint8_t)(SEQ_SEC_T0 + k));
}

/* The ticks between a section's start and its t0: room for the first masked window. */
static void leads(seq_run_t *r)
{
    int64_t need = r->trig_frame != SQ_NONE && r->trig_step < 0 ? (int64_t)r->trig_comp_ns + SEQ_GUARD_NS : 0;
    bool tk = false;
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        tk |= st->kind == SQ_K_TASK;
        if (!SEQ_TIMED(st->sec) || st->level == SEQ_LV_BEST_EFFORT) continue;
        /* after a TASK step (its start and two switches, cold code on the pod: bench 6138bb8d 4a/5a, the first hard
           step at t0 reached after its edge) */
        const int64_t n = (st->level == SEQ_LV_HARD ? (int64_t)st->comp_ns + st->win_ns + SEQ_HARD_PREP_NS - ns_of(st->t)
                                                    : (int64_t)st->comp_ns + SEQ_GUARD_NS + pre_ns(r, st) - ns_of(st->t)) + (tk ? SEQ_TASK_START_NS : 0);
        if (n > need) need = n;
    }
    if (r->cap.state == SEQ_CAPS_PLANNED) {   /* the capture's start window, before the others */
        const int64_t n = (int64_t)r->cap.comp_ns + SEQ_GUARD_NS - r->cap.start_ns;
        if (n > need) need = n;
    }
    r->lead[1] = need > 0 && r->start_la <= 0 ? (uint32_t)((need + 2000) * (int64_t)SEQ_TICKS_PER_S / 1000000000) : 0u;
}

static int pin_opt(seq_run_t *r, const char *txt, const char *what, int8_t *out, seq_err_t *e)
{
    *out = 0;
    if (!txt[0]) return 0;
    seq_val_t v;
    memset(&v, 0, sizeof(v));
    v.t = SQ_TY_STR; v.p = (const uint8_t *)txt; v.n = (uint16_t)strlen(txt);
    long pv;
    if (pin_value(r, &v, &pv) != 0)
        return perr(e, SEQ_E_BAD_ARG, NULL, -1, what, ": not a pin and not a wiring name: ", txt, "use 1..14, \"LA5\" or a name from the wiring");
    *out = (int8_t)pv;
    return 0;
}

/* ---- the run's capture (phase 3, seq_cap.c) ---- */

static int cap_refuse(seq_err_t *e, const seq_pstep_t *st, int step, const char *reason, const char *m, const char *fix)
{
    perr(e, SEQ_E_CAPTURE, st, step, m, NULL, NULL, fix);
    snprintf(e->bp, sizeof(e->bp), "%s", reason);
    return e->code;
}

/* The body's longest path beyond its first pass (ns): every for loop's further iterations (nested ones multiplied),
   a deadline block at most its timeout, a while loop (its passes unknown) up to its deadline's. 0 without flow. */
#define SPAN_INF (INT64_MAX / 8)
#define SPAN_MAX ((int64_t)SEQ_MAX_RUN_S * 1000000000 * 4)   /* past the longest run: the capture is truncated anyway */
static int64_t flow_span(const seq_run_t *r, uint8_t sec)
{
    struct { uint16_t at; uint8_t inf; int64_t ex; } fr[2u * SQ_NEST_MAX + 1u];
    unsigned n = 1;
    fr[0].ex = 0; fr[0].inf = 0; fr[0].at = 0;
    for (unsigned i = 0; r->flow && i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->sec != sec) continue;
        if ((st->kind == SQ_K_LOOP || st->kind == SQ_K_DEADLINE) && n < sizeof(fr) / sizeof(fr[0])) {
            fr[n].at = (uint16_t)i;
            fr[n].inf = st->kind == SQ_K_LOOP && (st->flags & SQ_SF_WHILE);
            fr[n++].ex = 0;
        } else if ((st->kind == SQ_K_LOOP_END || st->kind == SQ_K_DEADLINE_END) && n > 1u) {
            n--;
            const seq_pstep_t *o = &r->steps[fr[n].at];
            const int64_t lin = ns_of(st->t) - ns_of(o->t);   /* one pass, as planned */
            int64_t all;
            if (fr[n].inf) all = SPAN_INF;
            else if (st->kind == SQ_K_LOOP_END) {
                const int64_t span = o->inc > 0 ? (int64_t)o->hi - o->lo : (int64_t)o->lo - o->hi;
                const int64_t stp = o->inc > 0 ? o->inc : -(int64_t)o->inc;
                const int64_t cnt = span <= 0 ? 0 : (span + stp - 1) / stp;
                const int64_t it = (st->dj > 0 ? ns_of((uint64_t)st->dj) : lin) + fr[n].ex;   /* one iteration with its jump */
                all = fr[n].ex >= SPAN_INF ? SPAN_INF : (it > 0 && cnt > SPAN_MAX / it) ? SPAN_MAX : cnt * it;
            } else {
                const int64_t t = ns_of((uint64_t)o->dj) + SEQ_DECIDE_NS;   /* the block ends at its timeout at the latest */
                all = fr[n].ex >= SPAN_INF ? t : (lin + fr[n].ex < t ? lin + fr[n].ex : t);
            }
            const int64_t ex = all >= SPAN_INF ? SPAN_INF : (all > lin ? all - lin : 0);
            fr[n - 1u].ex = ex >= SPAN_INF || fr[n - 1u].ex >= SPAN_INF ? SPAN_INF
                          : fr[n - 1u].ex + ex > SPAN_MAX ? SPAN_MAX : fr[n - 1u].ex + ex;
        }
    }
    return fr[0].ex >= SPAN_INF ? 0 : fr[0].ex;   /* SPAN_INF only for a while outside a deadline: refused earlier */
}

/* After schedule(): the window (pre_us before t0 to post_us after the body's longest path), the rates and sample
   counts, the start frame. Steps that use the capture engine themselves are refused. */
static int cap_plan(seq_run_t *r, uint32_t bit_ns, seq_err_t *e)
{
    seq_cap_t *c = &r->cap;
    int64_t first = INT64_MAX / 4, end = 0, waits = 0;   /* waits: the steps after a wait come up to its timeout later */
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->sec == SQ_SEC_SETUP || st->kind != SQ_K_CALL) continue;
        char verb[24];
        req_verb(r, st, verb, sizeof(verb));
        if (!strcmp(verb, "adc_read") || !strcmp(verb, "adc_range")) {
            char m[SEQ_MSG_MAX];
            if (st->sec == SQ_SEC_MON) {   /* an ADC monitor samples on the same engine: it cannot share the run with a capture */
                snprintf(m, sizeof(m), "capture: the monitor's bp.%.20s (step %u) needs the capture engine the run's capture holds, an LA-only capture too", k_seq_names[st->bi].name, i);
                return cap_refuse(e, st, (int)i, "engine", m, "run the ADC monitor without the run's capture (its result has the samples' stats and the reaction), or monitor a GPIO");
            }
            snprintf(m, sizeof(m), "capture: step %u (bp.%.20s) needs the capture engine the run's capture holds", i, k_seq_names[st->bi].name);
            return cap_refuse(e, st, (int)i, "engine", m, "read the ADC from the capture's samples, or move the step into setup()");
        }
        if (!SEQ_TIMED(st->sec)) continue;
        if (st->xf & SEQ_XF_WAIT) { waits += (int64_t)st->dur_us * 1000; continue; }
        const int64_t t = ns_of(st->t);
        const int64_t w = st->level == SEQ_LV_BOUNDED ? t - (int64_t)st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st) : t;
        if (w < first) first = w;
        if (t + (int64_t)st->dur_us * 1000 > end) end = t + (int64_t)st->dur_us * 1000;
    }
    if (r->trig_frame != SQ_NONE && r->trig_step < 0 && -(int64_t)r->trig_comp_ns - SEQ_GUARD_NS < first)
        first = -(int64_t)r->trig_comp_ns - SEQ_GUARD_NS;
    int64_t span = flow_span(r, SQ_SEC_BODY);
    for (unsigned k = 0; r->tk && k < r->tk->ntask; k++) { const int64_t ts = flow_span(r, (uint8_t)(SEQ_SEC_T0 + k)); if (ts > span) span = ts; }
    end += waits + span;
    c->body_end_ns = end;
    /* the window holds the waits' timeouts and the loops' and deadlines' longest path, while the run usually ends
       early: keep the rate useful (the capture then ends early, the result's capture.error says when) rather than
       slow enough for the longest path */
    if (waits || r->flow) c->auto_div_max = SEQ_CAP_WAIT_DIV_MAX;
    seq_cap_facts_t f = { 0, true, 0 };
    char why[SEQ_MSG_MAX] = "";
    if (r->h.cap_facts && r->h.cap_facts(r->h.ctx, &f, why, sizeof(why)) != 0)
        return cap_refuse(e, NULL, -1, "engine", why, "stop the capture, DAC stream or loop that uses the capture engine, then run again");
    if (r->h.exec && !r->h.cap)
        return cap_refuse(e, NULL, -1, "board", "capture: this pod cannot capture during a run", "run without capture");
    /* the plan itself: seq_cap_prep (seq_cap_plan.c; the seqx image on the pod) */
    c->x_first = first;
    c->x_bit = bit_ns;
    c->x_f = f;
    return 0;
}

/* A bp.wait_for step (class W): its pin, edge and timeout from the request; the latch it needs; set by the step
   before it when that is a bounded FPGA write at the same time (the latch is then set before that step's change, so
   a reply to it is never missed). */
/* bp.uart.wait_for (class W, op uart_wait): its pattern into the pool, the UART's pins and rate. */
static int uart_wait_step(seq_run_t *r, seq_sp_t *sp, seq_pstep_t *st, unsigned idx, seq_err_t *e)
{
    const char *req = r->pool + st->req_off;
    char v[64], m[SEQ_MSG_MAX];
    uint8_t pat[SEQ_UART_PAT_MAX];
    size_t pn = 0;
    st->xf |= SEQ_XF_WAIT;
    st->wedge = SEQ_EDGE_UART;
    st->pin = (int8_t)(bp_json_get(req, "la", v, sizeof(v)) ? strtol(v, NULL, 10) : 0);
    st->lo = bp_json_get(req, "tx", v, sizeof(v)) ? (int32_t)strtol(v, NULL, 10) : 0;
    st->hi = bp_json_get(req, "baud", v, sizeof(v)) ? (int32_t)strtol(v, NULL, 10) : 0;
    st->dur_us = bp_json_get(req, "timeout_us", v, sizeof(v)) ? (uint32_t)strtoul(v, NULL, 10) : 0u;
    if (!bp_json_get(req, "data", v, sizeof(v)) || seq_b64_decode(v, strlen(v), pat, sizeof(pat), &pn) != 0 || pn == 0u) {
        snprintf(m, sizeof(m), "step %u: bp.uart.wait_for takes 1 to %u bytes to wait for", idx, SEQ_UART_PAT_MAX);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for example bp.uart.wait_for(b\"APP_OK\", timeout=2 * s)");
    }
    if (st->pin < 1 || st->pin > 14 || st->lo < 1 || st->lo > 14 || st->lo == st->pin || st->hi < 300 || st->hi > 3000000) {
        snprintf(m, sizeof(m), "step %u: bp.uart.wait_for needs two LA pins (rx, tx) and a baud rate of 300 to 3000000", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "set uart_rx and uart_tx in the wiring profile, or pass rx=, tx=, baud=");
    }
    if (st->dur_us == 0u || st->dur_us > SEQ_WAIT_TIMEOUT_MAX_US) {
        snprintf(m, sizeof(m), "step %u: bp.uart.wait_for needs a timeout above 0 s and at most 600 s", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for example timeout=2 * s");
    }
    if (r->h.exec && (!r->h.uart || r->h.uart(r->h.ctx, SEQ_UART_CHECK, (unsigned)st->pin, (unsigned)st->lo, (uint32_t)st->hi, NULL, 0) != 0)) {   /* not the WASM planner */
        snprintf(m, sizeof(m), "step %u: bp.uart.wait_for needs the pod's UART, which a UART session holds", idx);
        return wait_refuse(e, st, (int)idx, "uart", m, "close the UART session (uart_proxy_stop), then run again");
    }
    char lp[SEQ_UART_PAT_MAX + 1u];
    lp[0] = (char)pn;
    memcpy(lp + 1, pat, pn);
    char *q = pool_put(r, lp, pn + 1u);   /* a length byte, then the bytes */
    if (!q) return perr(e, SEQ_E_TOO_LONG, st, (int)idx, "the program is too large", NULL, NULL, "use fewer or shorter commands");
    if (!sp->body_seen) { const int rc = body_start(r, sp, e); if (rc) return rc; }
    snprintf(m, sizeof(m), "step %u (bp.uart.wait_for)", idx);
    { const int rc = wait_pin_check(r, sp, st, (int)idx, st->pin, m, e); if (rc) return rc; }
    st->key_off = (uint16_t)(q - r->pool);
    st->comp_ns = SEQ_UART_DETECT_NS;
    r->uses_la = true;
    return 0;
}

/* bp.can.wait_for (class W, op can_wait): its id, ext and leading data into the pool. */
static int can_wait_step(seq_run_t *r, seq_sp_t *sp, seq_pstep_t *st, unsigned idx, seq_err_t *e)
{
    const char *req = r->pool + st->req_off;
    char v[100], m[SEQ_MSG_MAX];
    uint8_t p[70];
    size_t dn = 0;
    st->xf |= SEQ_XF_WAIT;
    st->wedge = SEQ_EDGE_CAN;
    const bool ext = bp_json_get(req, "ext", v, sizeof(v)) && !strcmp(v, "true");
    const long id = bp_json_get(req, "id", v, sizeof(v)) ? strtol(v, NULL, 10) : -1;
    st->dur_us = bp_json_get(req, "timeout_us", v, sizeof(v)) ? (uint32_t)strtoul(v, NULL, 10) : 0u;
    if (bp_json_get(req, "data", v, sizeof(v)) && strcmp(v, "null") && seq_b64_decode(v, strlen(v), p + 6, 64, &dn) != 0) dn = 65;
    if (id < 0 || id > (ext ? 0x1FFFFFFFL : 0x7FFL) || dn > 64u) {
        snprintf(m, sizeof(m), "step %u: bp.can.wait_for needs an id (11 bits, or 29 with ext=True) and at most 64 data bytes", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for example bp.can.wait_for(0x123, data=b\"\\x01\", timeout=50 * ms)");
    }
    if (st->dur_us == 0u || st->dur_us > SEQ_WAIT_TIMEOUT_MAX_US) {
        snprintf(m, sizeof(m), "step %u: bp.can.wait_for needs a timeout above 0 s and at most 600 s", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for example timeout=50 * ms");
    }
    p[0] = (uint8_t)(5u + dn);   /* a length byte, the id (little endian), ext, the data */
    p[1] = (uint8_t)id; p[2] = (uint8_t)(id >> 8); p[3] = (uint8_t)(id >> 16); p[4] = (uint8_t)(id >> 24);
    p[5] = ext ? 1u : 0u;
    char *q = pool_put(r, (const char *)p, 6u + dn);
    if (!q) return perr(e, SEQ_E_TOO_LONG, st, (int)idx, "the program is too large", NULL, NULL, "use fewer or shorter commands");
    if (!sp->body_seen) { const int rc = body_start(r, sp, e); if (rc) return rc; }
    st->key_off = (uint16_t)(q - r->pool);
    st->comp_ns = SEQ_UART_DETECT_NS;
    return 0;
}

static int wait_step(seq_run_t *r, seq_sp_t *sp, seq_pstep_t *st, unsigned idx, seq_err_t *e)
{
    const char *req = r->pool + st->req_off;
    char v[24];
    if (strstr(req, "\"op\":\"uart_wait\"")) return uart_wait_step(r, sp, st, idx, e);
    if (strstr(req, "\"op\":\"can_wait\"")) return can_wait_step(r, sp, st, idx, e);
    long la = bp_json_get(req, "la", v, sizeof(v)) ? strtol(v, NULL, 10) : 0;
    const uint32_t to = bp_json_get(req, "timeout_us", v, sizeof(v)) ? (uint32_t)strtoul(v, NULL, 10) : 0u;
    char ed[12] = "";
    (void)bp_json_get(req, "edge", ed, sizeof(ed));
    st->xf |= SEQ_XF_WAIT;
    st->pin = (int8_t)la;
    st->wedge = !strcmp(ed, "falling") ? SEQ_EDGE_FALLING : !strcmp(ed, "edge") ? SEQ_EDGE_EITHER : !strcmp(ed, "rising") ? SEQ_EDGE_RISING : 0u;
    st->dur_us = to;
    r->uses_la = true;
    if (!sp->body_seen) { const int rc = body_start(r, sp, e); if (rc) return rc; }
    char m[SEQ_MSG_MAX];
    if (!st->wedge) {
        snprintf(m, sizeof(m), "step %u: bp.wait_for's edge must be \"rising\", \"falling\" or \"edge\"", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for example bp.wait_for(falling(\"READY\"), timeout=10 * ms)");
    }
    if (la < 1 || la > 14) {
        snprintf(m, sizeof(m), "step %u: bp.wait_for needs an LA pin (1 to 14)", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "name the pin in the wiring profile, or pass its LA number");
    }
    if (to == 0u || to > SEQ_WAIT_TIMEOUT_MAX_US) {
        snprintf(m, sizeof(m), "step %u: bp.wait_for needs a timeout above 0 s and at most 600 s", idx);
        return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for example timeout=10 * ms");
    }
    if (!wait_avail(r)) {
        snprintf(m, sizeof(m), "step %u: bp.wait_for needs the gateware's edge latch (version 70 or later)", idx);
        return wait_refuse(e, st, (int)idx, "gateware", m, "update the pod's firmware");
    }
    snprintf(m, sizeof(m), "step %u (bp.wait_for)", idx);
    { const int rc = wait_pin_check(r, sp, st, (int)idx, (int)la, m, e); if (rc) return rc; }
    r->nwait++;
    st->comp_ns = seq_wait_detect_ns(to, sp->bit_ns);
    /* the step right before it at the same time may cause the edge: the latch is set before it runs. A bounded write
       on the FPGA link carries it in front of its own frames; any other step has the executor set it first. */
    if (idx > 0) {
        seq_pstep_t *p = &r->steps[idx - 1u];
        if (p->sec == st->sec && p->kind == SQ_K_CALL && !(p->xf & SEQ_XF_WAIT) && p->t == st->t) {
            p->xf |= SEQ_XF_PRELATCH;
            st->xf |= SEQ_XF_ARMED;
        }
        if ((p->xf & SEQ_XF_PRELATCH) && p->level == SEQ_LV_BOUNDED && p->frame != SQ_NONE) {
            const seq_frame_t *f = (const seq_frame_t *)(const void *)(r->pool + p->frame);
            seq_frame_t a, mg;
            memset(&a, 0, sizeof(a));
            a.kind = SEQ_FK_FPGA; a.res = SEQ_RES_FPGA;
            const uint8_t fr[2] = { 0x48u /* CMD_STROBE_EDGE */, (uint8_t)((la - 1) | (st->wedge << 4)) };
            if (f->kind == SEQ_FK_FPGA && !(f->flags & SEQ_FF_PRE) && seq_frame_add(&a, fr, 2) && frame_merge(&mg, &a, f)) {
                const uint16_t off = frame_store(r, &mg);
                if (off != SQ_NONE) {
                    p->frame = off;
                    set_timing(p, &mg, sp->bit_ns);
                    p->xf = (uint8_t)((p->xf & ~SEQ_XF_PRELATCH) | SEQ_XF_LATCH);
                }
            }
        }
    }
    return 0;
}

/* ---- prepare ---- */



/* ---- safety (phase 5b) ---- */

static int opt_bad(seq_err_t *e, const char *msg);
static int flow_bad(seq_err_t *e, const seq_pstep_t *st, unsigned idx);

/* safe_state's steps and the monitors' reads: off the body's timeline. A monitor's read runs bounded (its frame at each
   sample; t: its scope's start, what an ADC read's routing is checked against). A safe_state gpio step runs bounded when no
   body step names its pin and nothing made it unknown (its frame is then the same wherever the trip comes); the rest
   best effort (the handler at its turn). */
static int split_aux(seq_run_t *r, seq_sp_t *sp, seq_pstep_t *st, unsigned idx, uint16_t pins, uint64_t t, seq_err_t *e)
{
    char verb[24], code[8], why[SEQ_MSG_MAX];
    req_verb(r, st, verb, sizeof(verb));
    const char *req = r->pool + st->req_off;
    const bool rd = !strcmp(req, "{\"cmd\":\"gpio\"}");
    const bool mon = st->sec == SQ_SEC_MON;
    const seq_split_def_t *d = st->dyn ? NULL : seq_split_def(verb);
    /* a safe gpio step: on a pin the body leaves alone, or one that stays an output the body only writes levels to */
    const bool level_only = out_write(st, req) && !(pins & sp->body_mode) && (pins & sp->out_ok) == pins;
    if (!mon && (strcmp(verb, "gpio") || rd || (pins & sp->unknown) || ((pins & sp->body_pins) && !level_only))) d = NULL;
    if (mon && !rd && (relies(verb, pins) & sp->unknown)) d = NULL;
    st->conflict = -1;
    st->frame = SQ_NONE;
    seq_frame_t f;
    int lv = SEQ_SPLIT_BEST;
    why[0] = code[0] = '\0';
    if (d) lv = split_try(r, req, (uint8_t)(st->sec | SEQ_SEC_ALONE), t, &f, code, sizeof(code), why, sizeof(why));
    if (lv == SEQ_SPLIT_REFUSE) {
        char m[SEQ_MSG_MAX];
        snprintf(m, sizeof(m), "step %u (bp.%.20s) would be refused: %.80s", idx, k_seq_names[st->bi].name, why);
        perr(e, SEQ_E_STEP, st, (int)idx, m, NULL, NULL, "fix the cause or run the sequence another way; nothing ran");
        snprintf(e->bp, sizeof(e->bp), "%s", code);
        return e->code;
    }
    if (lv != SEQ_SPLIT_BOUNDED && !d && !mon && seq_split_def(verb)) sp->unknown |= touches(verb, pins);
    if (lv != SEQ_SPLIT_BOUNDED) {
        if (!mon) return 0;
        const seq_pstep_t *ms = NULL;
        for (unsigned k = 0; k < r->nmon; k++) for (unsigned j = 0; j < r->mon[k].nrd; j++) if (r->mon[k].rd[j] == idx) ms = &r->steps[r->mon[k].step];
        char m[SEQ_MSG_MAX];
        snprintf(m, sizeof(m), "its read bp.%.20s cannot run bounded: %.90s", k_seq_names[st->bi].name, why[0] ? why : "the pod cannot follow its state");
        perr(e, SEQ_E_MONITOR, ms, ms ? (int)(ms - r->steps) : (int)idx, m, NULL, NULL,
             rd ? "update the gateware (GPIO_GET)" : "route the ADC source in setup(), at least 20 ms before the monitor starts");
        snprintf(e->bp, sizeof(e->bp), "%s", rd ? "kind" : "adc_route");
        return e->code;
    }
    st->level = SEQ_LV_BOUNDED;
    st->late_max_100ns = (uint8_t)(d->late_max_ns / 100u);
    st->res = f.res;
    st->dur_us = (f.dur_ns + 999u) / 1000u;
    set_timing(st, &f, sp->bit_ns);
    if ((st->frame = frame_store(r, &f)) == SQ_NONE)
        return perr(e, SEQ_E_TOO_LONG, st, (int)idx, "the program is too large", NULL, NULL, "use fewer commands");
    return 0;
}

/* A fault set's pin restore (gpio.release marked RESTORE): the pin's state before the switch-on. The set owns the pin
   (no body or task step writes it), so that is the last setup step's gpio write on it, else the state before the run. */
static int fs_restore(seq_run_t *r, seq_pstep_t *st, unsigned idx)
{
    char a[8], b[8], v[24];
    if (!bp_json_get(r->pool + st->req_off, "la", a, sizeof(a))) return 0;
    const int la = (int)strtol(a, NULL, 10);
    for (unsigned i = idx; i-- > 0;) {
        const seq_pstep_t *p = &r->steps[i];
        if (p->sec != SQ_SEC_SETUP || p->kind != SQ_K_CALL || p->dyn) continue;
        const char *pq = r->pool + p->req_off;
        req_verb(r, p, v, sizeof(v));
        if (strcmp(v, "gpio") || !bp_json_get(pq, "la", b, sizeof(b)) || (int)strtol(b, NULL, 10) != la || !bp_json_get(pq, "mode", b, sizeof(b))) continue;
        st->req_off = p->req_off;
        st->req_len = p->req_len;
        return 0;
    }
    const int pre = r->h.pin_before ? r->h.pin_before(r->h.ctx, (unsigned)la) : -1;
    if (pre < 0) return 0;   /* released before the run: the release it is */
    char tq[64];
    const int n = snprintf(tq, sizeof(tq), "{\"cmd\":\"gpio\",\"la\":%d,\"mode\":\"output\",\"level\":%d}", la, pre);
    const char *q = pool_put(r, tq, (size_t)n);
    if (!q) return -1;
    st->req_off = (uint16_t)(q - r->pool);
    st->req_len = (uint16_t)n;
    return 0;
}

static int lane_of(const seq_pstep_t *st);
static void lane_name(const seq_run_t *r, int l, char *out, size_t cap);

/* BP0114: a body or task step (w) drives a pin a fault set's action (idx) owns. */
static int fs_owned(seq_run_t *r, seq_err_t *e, unsigned w, unsigned idx, unsigned la)
{
    char m[SEQ_MSG_MAX];
    snprintf(m, sizeof(m), "step %u (line %u) drives LA%u, which a fault set owns (step %u, line %u)", w, r->steps[w].line, la, idx, r->steps[idx].line);
    perr(e, SEQ_E_RESOURCE, &r->steps[w], (int)w, m, NULL, NULL, "drive the pin through the set only (fault_on, fault_off), or only read it in the body");
    snprintf(e->bp, sizeof(e->bp), "LA%u", la);
    lane_name(r, lane_of(&r->steps[w]), e->task, sizeof(e->task));
    snprintf(e->otask, sizeof(e->otask), "fault_set");
    e->other = (int16_t)idx;
    e->oline = r->steps[idx].line;
    return e->code;
}

/* The steps an expression reads (OP_RES, through its locals), into out (at most max). Their count, -1 malformed. */
static int expr_reads(const seq_run_t *r, uint16_t expr, uint16_t *out, unsigned n, unsigned max, unsigned depth)
{
    if (expr == SQ_NONE || depth > 8u || expr + 4u > r->prog_len) return -1;
    const uint8_t *rec = r->prog + expr;
    if (rec[2] != SQ_REC_EXPR) return -1;
    const uint8_t *ip = rec + 4, *end = rec + sq_u16(rec);
    while (ip < end && *ip != SQ_OP_END) {
        const unsigned op = *ip++;
        if (op == SQ_OP_K) ip += 2;
        else if (op == SQ_OP_RES) {
            const uint16_t s = sq_u16(ip);
            ip += 2;
            unsigned j = 0;
            while (j < n && out[j] != s) j++;
            if (j == n) { if (n >= max) return -1; out[n++] = s; }
        } else if (op == SQ_OP_L) {
            const unsigned li = *ip++;
            if (li >= r->nlocals) return -1;
            const int k = expr_reads(r, r->locals[li], out, n, max, depth + 1u);
            if (k < 0) return -1;
            n = (unsigned)k;
        } else if (op == SQ_OP_P || op == SQ_OP_I || op == SQ_OP_V || op == SQ_OP_FA || op == SQ_OP_ROUND || op == SQ_OP_MIN || op == SQ_OP_MAX) ip++;
    }
    return (int)n;
}

static int mon_bad(seq_run_t *r, seq_err_t *e, const seq_mon_t *m, const char *reason, const char *m1, const char *fix)
{
    const seq_pstep_t *st = &r->steps[m->step];
    perr(e, SEQ_E_MONITOR, st, (int)m->step, m1, NULL, NULL, fix);
    snprintf(e->bp, sizeof(e->bp), "%s", reason);
    return e->code;
}

/* A MON step: the monitor's entry (its reads, confirm, on_fail, name); every is settled once its reads are known. */
static int mon_prep(seq_run_t *r, const seq_env_t *env, const uint8_t *rec, seq_pstep_t *st, unsigned idx, double *every, seq_err_t *e)
{
    if (st->id != r->nmon || r->nmon >= SEQ_MON_MAX || rec[12] < 3u) return flow_bad(e, st, idx);
    seq_mon_t *m = &r->mon[r->nmon++];
    memset(m, 0, sizeof(*m));
    m->step = (uint16_t)idx;
    m->on_fail = (uint8_t)SQ_SF_ON_FAIL(st->flags);
    m->whole = (st->flags & SQ_SF_WHOLE) != 0;
    m->first_viol = -1;
    m->name = sq_u16(rec + 20);
    *every = -1.0;
    m->confirm = 1;
    seq_val_t v;
    char et[64];
    const uint16_t ev = sq_u16(rec + 16), cf = sq_u16(rec + 18);
    if (ev != SQ_NONE) {
        if (seq_eval(env, ev, &v, et, sizeof(et)) != SEQ_EV_OK || v.t != SQ_TY_NUM) return mon_bad(r, e, m, "period", "every must be a time", "every=100 * us");
        *every = v.num;
    }
    if (cf != SQ_NONE) {
        if (seq_eval(env, cf, &v, et, sizeof(et)) != SEQ_EV_OK || v.t != SQ_TY_NUM || v.num != floor(v.num) || v.num < 1.0 || v.num > 16.0)
            return perr(e, SEQ_E_BAD_ARG, st, (int)idx, "monitor: confirm must be a whole number 1 to 16", NULL, NULL, "confirm=2");
        m->confirm = (uint8_t)v.num;
    }
    const int n = expr_reads(r, st->expr, m->rd, 0, SQ_MON_READS, 0);
    if (n <= 0) return n < 0 ? flow_bad(e, st, idx) : mon_bad(r, e, m, "kind", "a monitor's condition needs a read", "monitor(bp.gpio(\"ESTOP\").read() == 1, every=100 * us)");
    m->nrd = (uint8_t)n;
    return 0;
}

/* After the steps: each monitor's kind, every, cost; the ADC source; the load. */
static int mon_check(seq_run_t *r, const double *every, seq_err_t *e)
{
    uint64_t load_ppm = 0;
    const char *src = NULL;
    for (unsigned k = 0; k < r->nmon; k++) {
        seq_mon_t *m = &r->mon[k];
        for (unsigned j = 0; j < m->nrd; j++) {
            const seq_pstep_t *rs = &r->steps[m->rd[j]];
            if (m->rd[j] >= r->nsteps || rs->sec != SQ_SEC_MON || rs->kind != SQ_K_CALL) return flow_bad(e, &r->steps[m->step], m->step);
            const char *q = r->pool + rs->req_off;
            static const char k_adc[] = "{\"cmd\":\"adc_read\"";
            if (strncmp(q, k_adc, sizeof(k_adc) - 1u)) continue;   /* was 18 bytes, the NUL too: never an ADC monitor */
            m->adc = 1;
            if (src && strcmp(src, q))
                return mon_bad(r, e, m, "adc_source", "the monitors read two ADC sources (the ADC reads one at a time)", "read one source in every monitor");
            src = q;
        }
        const double mn = m->adc ? 500e-6 : 50e-6, df = m->adc ? 1e-3 : 100e-6;
        const double ev = every[k] < 0 ? df : every[k];
        if (ev < mn - 1e-12 || ev > 10.0) {
            char d[SEQ_MSG_MAX];
            snprintf(d, sizeof(d), "every must be %s to 10 s for %s read", m->adc ? "500 us" : "50 us", m->adc ? "an ADC" : "a GPIO");
            return mon_bad(r, e, m, "period", d, m->adc ? "every=1 * ms" : "every=100 * us");
        }
        m->every = (uint32_t)secs_to_ticks(ev);
        m->cost_ns = m->adc ? SEQ_MON_ADC_NS : SEQ_MON_GPIO_NS;
        load_ppm += (uint64_t)m->cost_ns * 1000000ull / (uint64_t)(ev * 1e9);
    }
    if (load_ppm > SEQ_MON_LOAD_PCT * 10000ull) {
        char d[SEQ_MSG_MAX];
        snprintf(d, sizeof(d), "the monitors would take %lu %% of the executor (at most %u %%)", (unsigned long)(load_ppm / 10000u), SEQ_MON_LOAD_PCT);
        return mon_bad(r, e, &r->mon[0], "load", d, "sample less often (a longer every) or use fewer monitors");
    }
    return 0;
}

/* The output a body CALL writes (max_duration): its kind and id, whether the request puts it at its default, and the
   request that does (reset, cap bytes). 0 none. */
static int md_output(seq_run_t *r, const seq_pstep_t *st, uint8_t *kind, uint8_t *id, bool *dflt, char *reset, size_t cap)
{
    const char *q = r->pool + st->req_off;
    char verb[24], a[16], b[16];
    req_verb(r, st, verb, sizeof(verb));
    if (!strcmp(verb, "gpio")) {
        if (!bp_json_get(q, "la", a, sizeof(a)) || !bp_json_get(q, "mode", b, sizeof(b))) return 0;
        const int la = (int)strtol(a, NULL, 10);
        if (la < 1 || la > 14) return 0;
        const int pre = r->h.pin_before ? r->h.pin_before(r->h.ctx, (unsigned)la) : -1;
        char lv[8] = "";
        (void)bp_json_get(q, "level", lv, sizeof(lv));
        *kind = SEQ_MDK_GPIO; *id = (uint8_t)la;
        if (!strcmp(b, "output")) *dflt = pre >= 0 && lv[0] && (int)strtol(lv, NULL, 10) == pre;
        else if (!strcmp(b, "off") || !strcmp(b, "input")) *dflt = pre < 0;
        else *dflt = false;   /* open_drain */
        if (pre >= 0) snprintf(reset, cap, "{\"cmd\":\"gpio\",\"la\":%d,\"mode\":\"output\",\"level\":%d}", la, pre);
        else snprintf(reset, cap, "{\"cmd\":\"gpio\",\"la\":%d,\"mode\":\"off\"}", la);
        return 1;
    }
    if (!strcmp(verb, "dac_out")) {
        static const char *const paths[] = { "3v3", "5v", "12v", "cal1", 0 };
        if (!bp_json_get(q, "path", a, sizeof(a))) return 0;
        unsigned k = 0;
        while (paths[k] && strcmp(paths[k], a)) k++;
        if (!paths[k] || !bp_json_get(q, "v", b, sizeof(b))) return 0;
        *kind = SEQ_MDK_DAC; *id = (uint8_t)k;
        *dflt = strtod(b, NULL) == 0.0;
        snprintf(reset, cap, "{\"cmd\":\"dac_out\",\"path\":\"%s\",\"v\":0}", a);
        return 1;
    }
    if (!strcmp(verb, "target_power")) {
        static const char *const rails[] = { "5v", "external", "3v3", "1v8", 0 };
        if (!bp_json_get(q, "supply", a, sizeof(a)) || !bp_json_get(q, "enabled", b, sizeof(b))) return 0;
        unsigned k = 0;
        while (rails[k] && strcmp(rails[k], a)) k++;
        if (!rails[k]) return 0;
        *kind = SEQ_MDK_RAIL; *id = (uint8_t)k;
        *dflt = !strcmp(b, "false");
        snprintf(reset, cap, "{\"cmd\":\"target_power\",\"supply\":\"%s\",\"enabled\":false}", a);
        return 1;
    }
    if (!strcmp(verb, "current_out")) {
        if (!bp_json_get(q, "ua", a, sizeof(a))) return 0;
        *kind = SEQ_MDK_CURRENT; *id = 0;
        *dflt = strtod(a, NULL) == 0.0;
        snprintf(reset, cap, "{\"cmd\":\"current_out\",\"ua\":0}");
        return 1;
    }
    return 0;
}

/* A DAC's max_duration reset runs bounded when no body step moves the analog path elsewhere: every body step on the
   path (a dac_out, an ADC or current step, a waveform) is a dac_out to the same path. */
static bool md_dac_alone(const seq_run_t *r, const char *path)
{
    for (unsigned i = 0; i < r->nsteps; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (!SEQ_TIMED(st->sec) || st->kind != SQ_K_CALL) continue;
        char v[24], p[16];
        req_verb(r, st, v, sizeof(v));
        if (!strcmp(v, "dac_out")) {
            if (!bp_json_get(r->pool + st->req_off, "path", p, sizeof(p)) || strcmp(p, path)) return false;
        } else if (!strncmp(v, "dac_", 4) || !strncmp(v, "adc_", 4) || !strcmp(v, "current_out") || !strcmp(v, "analog_path") ||
                   !strcmp(v, "generate") || !strcmp(v, "measure") || !strncmp(v, "capture", 7)) return false;
    }
    return true;
}

/* max_duration: an entry per output a step with max_duration writes; every body step that writes one of them starts its timer
   (with max_duration) or stops it (back at the default). A write with a run-time value only starts one. */
static int md_prep(seq_run_t *r, const seq_sp_t *sp, seq_err_t *e)
{
    for (int pass = 0; pass < 2; pass++)
        for (unsigned i = 0; i < r->nsteps; i++) {
            seq_pstep_t *st = &r->steps[i];
            if (pass == 0) st->md = -1;
            if (!SEQ_TIMED(st->sec) || st->kind != SQ_K_CALL || (pass == 0 && !st->md_us)) continue;
            uint8_t kind = 0, id = 0;
            bool dflt = false;
            char reset[96];
            if (!md_output(r, st, &kind, &id, &dflt, reset, sizeof(reset))) {
                if (pass == 0) return perr(e, SEQ_E_BAD_ARG, st, (int)i, "max_duration: the step sets no output it can put back", NULL, NULL,
                                           "use it on gpio high/low/set/open_drain, dac_output with a level, power_on or current_out");
                continue;
            }
            unsigned k = 0;
            while (k < r->nmd && !(r->md[k].kind == kind && r->md[k].id == id)) k++;
            if (k == r->nmd) {
                if (pass == 1) continue;
                if (r->nmd >= SEQ_MD_MAX) return perr(e, SEQ_E_BAD_ARG, st, (int)i, "max_duration: at most 8 outputs have a limit", NULL, NULL, "limit fewer outputs");
                char *p = pool_put(r, reset, strlen(reset));
                if (!p) return perr(e, SEQ_E_TOO_LONG, st, (int)i, "the program is too large", NULL, NULL, "use fewer commands");
                memset(&r->md[k], 0, sizeof(r->md[k]));
                r->md[k].kind = kind; r->md[k].id = id; r->md[k].reset = (uint16_t)(p - r->pool);
                r->md[k].frame = SQ_NONE;
                /* a GPIO back to its output level, on a pin the body only writes levels to: the same frame wherever the
                   timer runs out, bounded (the request through the handler was 123 us late on the bench) */
                const uint16_t pin = kind == SEQ_MDK_GPIO ? (uint16_t)(1u << (id - 1u)) : 0u;
                /* a DAC level back to 0 V the same way, on a path no body step moves (the handler was 745 us late) */
                char dp[16];
                const bool dac = kind == SEQ_MDK_DAC && bp_json_get(reset, "path", dp, sizeof(dp)) && md_dac_alone(r, dp);
                if ((pin && strstr(reset, "\"level\"") && !(pin & sp->body_mode) && (pin & sp->out_ok)) || dac) {
                    seq_frame_t f;
                    char code[8], why[SEQ_MSG_MAX];
                    const uint8_t sec = (uint8_t)(SQ_SEC_BODY | SEQ_SEC_ALONE | (dac ? SEQ_SEC_MD : 0u));
                    if (split_try(r, reset, sec, 0, &f, code, sizeof(code), why, sizeof(why)) == SEQ_SPLIT_BOUNDED)
                        r->md[k].frame = frame_store(r, &f);
                }
                r->nmd++;
            }
            if (pass == 0) { st->md = (int8_t)k; st->sf |= SEQ_S5_MD_START; }
            else if (!st->md_us && dflt && !st->dyn) { st->md = (int8_t)k; st->sf |= SEQ_S5_MD_CLEAR; }
        }
    r->md_min = UINT64_MAX;
    return 0;
}

/* miss_ignore: [i, ...] (static step indices) */
static int miss_prep(seq_run_t *r, const char *txt, seq_err_t *e)
{
    if (!txt) return 0;
    const char *p = strchr(txt, ':') + 1;
    while (*p == ' ') p++;
    if (!strncmp(p, "null", 4)) return 0;
    if (*p++ != '[') { opt_bad(e, "miss_ignore must be a list of step indices"); return SEQ_E_OPTS; }
    for (;;) {
        while (*p == ' ' || *p == ',') p++;
        if (*p == ']') return 0;
        char *end;
        const long i = strtol(p, &end, 10);
        if (end == p || i < 0 || i >= (long)r->nsteps) { opt_bad(e, "miss_ignore: every entry is a step index of the program"); return SEQ_E_OPTS; }
        r->steps[i].sf |= SEQ_S5_MISS_IGNORE;
        p = end;
    }
}

/* ---- control flow (phase 5) ---- */

typedef struct {
    uint8_t  n;                       /* loops open */
    uint16_t loop[SQ_NEST_MAX];       /* their LOOP steps */
    uint8_t  nd;                      /* deadlines open */
    uint16_t dl[SQ_NEST_MAX];
    uint64_t iters;                   /* the iterations of the loops open, multiplied */
    uint64_t total;                   /* every loop's iterations over the run */
} flow_st_t;

static int flow_bad(seq_err_t *e, const seq_pstep_t *st, unsigned idx)
{
    return perr(e, SEQ_E_TABLE, st, (int)idx, "the program's control flow is not valid", NULL, NULL, "compile the sequence again");
}

static int whole(const seq_env_t *env, uint16_t expr, int32_t *out)
{
    seq_val_t v;
    char et[64];
    if (expr == SQ_NONE || seq_eval(env, expr, &v, et, sizeof(et)) != SEQ_EV_OK || v.t != SQ_TY_NUM) return -1;
    if (!(v.num >= -2147483647.0 && v.num <= 2147483647.0) || (double)(int32_t)v.num != v.num) return -1;
    *out = (int32_t)v.num;
    return 0;
}

/* A flow step's targets, a loop's range, a deadline's length; nesting and the run's loop iterations. */
static int flow_prep(seq_run_t *r, const seq_env_t *env, const uint8_t *rec, seq_pstep_t *st, unsigned idx, flow_st_t *fs, seq_err_t *e)
{
    const unsigned n = sq_nsteps(r->prog);
    r->flow = true;
    st->tgt = st->id;
    st->slot = (uint8_t)SQ_SF_SLOT(st->flags);
    char m[SEQ_MSG_MAX];
    switch (st->kind) {
    case SQ_K_JUMP:
    case SQ_K_BRANCH:
        if (st->tgt > n || (st->tgt <= idx && !(st->kind == SQ_K_JUMP && (st->flags & SQ_SF_BACK) && fs->nd > 0u && st->tgt > fs->dl[fs->nd - 1u])))
            return flow_bad(e, st, idx);
        if (st->kind == SQ_K_BRANCH && st->expr == SQ_NONE) return flow_bad(e, st, idx);
        break;
    case SQ_K_LOOP: {
        if (rec[12] != ((st->flags & SQ_SF_WHILE) ? 0u : 3u) || st->tgt <= idx + 1u || st->tgt > n || fs->n >= SQ_NEST_MAX || st->slot != fs->n)
            return flow_bad(e, st, idx);
        if (st->flags & SQ_SF_WHILE) {   /* a while loop: inside a deadline (the compiler's rule), its iterations unknown */
            if (fs->nd == 0u) return flow_bad(e, st, idx);
            fs->loop[fs->n++] = (uint16_t)idx;
            st->dj = 1;
            break;
        }
        if (whole(env, sq_u16(rec + 16), &st->lo) || whole(env, sq_u16(rec + 18), &st->hi) || whole(env, sq_u16(rec + 20), &st->inc) || st->inc == 0) {
            snprintf(m, sizeof(m), "step %u: range() needs whole numbers known before the run, and a step other than 0", idx);
            return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "for i in range(10): or range(start, stop, step)");
        }
        const int64_t span = st->inc > 0 ? (int64_t)st->hi - st->lo : (int64_t)st->lo - st->hi;
        const int64_t step = st->inc > 0 ? st->inc : -(int64_t)st->inc;
        const uint64_t cnt = span <= 0 ? 0u : (uint64_t)((span + step - 1) / step);
        fs->loop[fs->n++] = (uint16_t)idx;
        fs->iters *= cnt ? cnt : 1u;
        if (cnt) fs->total += fs->iters;
        if (fs->iters > SQ_LOOP_MAX || fs->total > SQ_LOOP_MAX) {
            snprintf(m, sizeof(m), "step %u: the loops run more than %u iterations in all", idx, SQ_LOOP_MAX);
            return perr(e, SEQ_E_TOO_LONG, st, (int)idx, m, NULL, NULL, "use fewer iterations, or split the sequence");
        }
        st->dj = (int64_t)cnt;   /* until flow_check: the iterations */
        break;
    }
    case SQ_K_LOOP_END: {
        if (fs->n == 0u || fs->loop[fs->n - 1u] != st->id || st->slot != fs->n - 1u ||
            (st->flags & SQ_SF_WHILE) != (r->steps[st->id].flags & SQ_SF_WHILE)) return flow_bad(e, st, idx);
        const seq_pstep_t *l = &r->steps[st->id];
        if (l->tgt != idx + 1u) return flow_bad(e, st, idx);
        fs->n--;
        fs->iters /= l->dj ? (uint64_t)l->dj : 1u;
        st->tgt = (uint16_t)(st->id + 1u);
        st->nest = (uint8_t)(fs->n + 1u);   /* its iteration is the loop's */
        break;
    }
    case SQ_K_DEADLINE: {
        seq_val_t v;
        char et[64];
        if (st->tgt <= idx || st->tgt >= n || fs->nd >= SQ_NEST_MAX || st->slot != fs->nd || !SEQ_TIMED(st->sec)) return flow_bad(e, st, idx);
        if (seq_eval(env, st->expr, &v, et, sizeof(et)) != SEQ_EV_OK || v.t != SQ_TY_NUM || !(v.num > 0) || v.num > (double)SEQ_MAX_RUN_S) {
            snprintf(m, sizeof(m), "step %u: a deadline or a wait's timeout is 0 to 3600 seconds", idx);
            return perr(e, SEQ_E_BAD_ARG, st, (int)idx, m, NULL, NULL, "use units: with deadline(50 * ms):");
        }
        st->dj = (int64_t)secs_to_ticks(v.num);
        fs->dl[fs->nd++] = (uint16_t)idx;
        break;
    }
    case SQ_K_DEADLINE_END:
        if (fs->nd == 0u || fs->dl[fs->nd - 1u] != st->id || r->steps[st->id].tgt != idx) return flow_bad(e, st, idx);
        fs->nd--;
        break;
    default:
        return flow_bad(e, st, idx);
    }
    return 0;
}

static int flow_check(seq_run_t *r, const flow_st_t *fs, const uint64_t *cursor, seq_err_t *e)
{
    if (fs->n || fs->nd) return flow_bad(e, NULL, 0);
    for (unsigned i = 0; i < r->nsteps; i++) {   /* a jump stays in its section */
        const seq_pstep_t *st = &r->steps[i];
        if (!SQ_K_FLOW(st->kind) || st->kind == SQ_K_DEADLINE_END) continue;
        if (st->tgt < r->nsteps && r->steps[st->tgt].sec != st->sec) {
            /* the section's end is allowed: the first step of the next one */
            if (st->tgt == 0u || r->steps[st->tgt - 1u].sec != st->sec) return flow_bad(e, st, i);
        }
        if (st->tgt >= r->nsteps && st->tgt > r->nsteps) return flow_bad(e, st, i);
    }
    r->ostat = r->h.alloc(sizeof(seq_ostat_t) * (r->nsteps + 1u));
    r->occ = r->h.alloc(sizeof(seq_occ_t) * SEQ_OCC_MAX);
    if (!r->ostat || !r->occ) return perr(e, SEQ_E_TOO_MANY_STEPS, NULL, -1, "the pod is out of memory", NULL, NULL, "try again");
    memset(r->ostat, 0, sizeof(seq_ostat_t) * (r->nsteps + 1u));
    for (unsigned s = 0; s < 4u; s++) r->end_t[s] = cursor[s];
    return 0;
}

/* ---- tasks (phase 5b): each task's range is its own section (SEQ_SEC_T0 + k) and cursor ---- */

/* Before the steps are read: the TASK steps (in the body), the cursors' memory. mark_steps toggles one pin per step in
   program order: with several cursors the order on the pin would not be the plan's. */
static int tasks_alloc(seq_run_t *r, seq_err_t *e)
{
    uint16_t ts[SQ_TASK_MAX];
    unsigned n = 0, idx = 0;
    for (uint32_t off = SQ_HDR_SIZE; off + 4u <= r->prog_len;) {
        const uint8_t *rec = rec_at(r, off);
        const uint32_t rl = sq_u16(rec);
        if (rl < 4u) break;
        if (rec[2] == SQ_REC_STEP) {
            if (rec[5] == SQ_K_TASK) { if (n >= SQ_TASK_MAX) return flow_bad(e, NULL, idx); ts[n++] = (uint16_t)idx; }
            idx++;
        }
        off += rl;
    }
    if (!n) return 0;
    if (r->mark_la > 0)
        return perr(e, SEQ_E_BAD_ARG, NULL, -1, "mark_steps cannot run with tasks yet: the cursors' steps interleave on its pin", NULL, NULL,
                    "run without mark_steps (the run's capture shows the pins)");
    const size_t sz = sizeof(seq_tasks_t) + sizeof(uint16_t) * (idx + 1u);
    if ((r->tk = r->h.alloc(sz)) == NULL) return perr(e, SEQ_E_TOO_MANY_STEPS, NULL, -1, "the pod is out of memory", NULL, NULL, "try again");
    memset(r->tk, 0, sz);
    r->tk->ntask = (uint8_t)n;
    r->tk->c[0].state = SEQ_CS_RUN;   /* the body */
    memcpy(r->tk->task_step, ts, sizeof(uint16_t) * n);
    return 0;
}

/* The cursor of a step: 0 the body, k task k, -1 none (setup, finally, safe_state; a monitor's read: -2) */
static int lane_of(const seq_pstep_t *st)
{
    return st->sec == SQ_SEC_BODY ? 0 : st->sec >= SEQ_SEC_T0 ? (int)(st->sec - SEQ_SEC_T0) + 1 : st->sec == SQ_SEC_MON ? -2 : -1;
}

static void lane_name(const seq_run_t *r, int l, char *out, size_t cap)
{
    const uint16_t nm = l > 0 ? r->steps[r->tk->task_step[l - 1]].expr : SQ_NONE;
    if (l <= 0) snprintf(out, cap, "body");
    else if (nm != SQ_NONE) snprintf(out, cap, "%s", str_at(r, nm));
    else snprintf(out, cap, "task %d", l);
}

/* Two steps can run at the same time: different cursors, and a task's against the body's after its TASK step (a monitor
   watches the whole body). */
static bool concurrent(const seq_run_t *r, unsigned i, unsigned j)
{
    int a = lane_of(&r->steps[i]), b = lane_of(&r->steps[j]);
    if (a == -2) a = 0, i = r->nsteps;
    if (b == -2) b = 0, j = r->nsteps;
    if (a < 0 || b < 0 || a == b) return false;
    if (a && b) return true;
    return (a ? j : i) > r->tk->task_step[(a ? a : b) - 1];
}

/* What a step holds that only one cursor may use (BP0114): the LA pins it drives (wr) or waits on (wt), and up to three
   other resources, each kind << 8 | an id (0: all of that kind). */
enum { RK_STEPPER = 1, RK_LATCH, RK_UART, RK_CANWAIT, RK_DAC, RK_ROUTE, RK_ADC, RK_RAIL, RK_CURRENT, RK_NRST, RK_SPI, RK_I2C, RK_CAN, RK_SENSOR };
typedef struct { uint16_t wr, wt, k[3]; uint8_t n; } rk_t;

static uint8_t rk_id(const char *q, const char *key)
{
    char v[16];
    uint8_t h = 0;
    if (!bp_json_get(q, key, v, sizeof(v))) return 0;
    for (const char *c = v; *c; c++) h = (uint8_t)(h * 31u + (uint8_t)*c);
    return h ? h : 1u;
}

static void res_keys(const seq_run_t *r, unsigned i, rk_t *o)
{
    static const char *const vb[] = { "la_step", "dac_stop", "analog_path", "adc_range", "current_out", "nrst", "spi_", "i2c_", "can_", "sensor_", 0 };
    static const uint8_t kd[] = { RK_STEPPER, RK_DAC, RK_ROUTE, RK_ROUTE, RK_CURRENT, RK_NRST, RK_SPI, RK_I2C, RK_CAN, RK_SENSOR };
    const seq_pstep_t *st = &r->steps[i];
    memset(o, 0, sizeof(*o));
    if (st->kind != SQ_K_CALL) return;
    const char *q = r->pool + st->req_off;
    const uint16_t pins = r->tk->coll[i];
    if (st->xf & SEQ_XF_WAIT) {
        const bool u = st->wedge == SEQ_EDGE_UART;
        o->k[o->n++] = (uint16_t)((u ? RK_UART : st->wedge == SEQ_EDGE_CAN ? RK_CANWAIT : RK_LATCH) << 8);
        if (u) o->wr = pins; else o->wt = pins;
        return;
    }
    if (strcmp(q, "{\"cmd\":\"gpio\"}")) o->wr = pins;   /* a gpio read only reads */
    char v[24];
    req_verb(r, st, v, sizeof(v));
    if (!strcmp(v, "dac_out")) {
        o->k[o->n++] = (uint16_t)(RK_DAC << 8 | rk_id(q, "path"));
        if (!strstr(q, "\"v\":")) o->k[o->n++] = RK_ROUTE << 8;   /* routing only */
    } else if (!strcmp(v, "adc_read")) o->k[o->n++] = (uint16_t)(RK_ADC << 8 | rk_id(q, "source"));
    else if (!strcmp(v, "target_power")) o->k[o->n++] = (uint16_t)(RK_RAIL << 8 | rk_id(q, "supply"));
    else if (strcmp(v, "can_write") && strcmp(v, "can_read") && strcmp(v, "can_status"))
        for (unsigned k = 0; vb[k]; k++) if (!strncmp(v, vb[k], strlen(vb[k]))) { o->k[o->n++] = (uint16_t)(kd[k] << 8); break; }
}

/* Two keys of concurrent steps that may not meet: the same resource (an id 0 is all of its kind), but reads of one ADC
   source; routing against any ADC read. */
static bool rk_clash(uint16_t a, uint16_t b)
{
    const unsigned ka = a >> 8, kb = b >> 8;
    if ((ka == RK_ROUTE && kb == RK_ADC) || (ka == RK_ADC && kb == RK_ROUTE)) return true;
    if (ka != kb) return false;
    if (ka == RK_ADC) return (a & 0xFFu) != (b & 0xFFu);
    return !(a & 0xFFu) || !(b & 0xFFu) || a == b;
}

static const char *rk_text(uint16_t k)
{
    static const char *const t[] = { "", "stepper", "edge_latch", "soft_uart", "can_receive", "dac_path", "routing", "adc", "power_rail",
                                     "current_out", "nrst", "spi", "i2c", "can", "sensor" };
    return (k >> 8) < sizeof(t) / sizeof(t[0]) ? t[k >> 8] : "";
}

static int res_refuse(seq_run_t *r, seq_err_t *e, unsigned i, unsigned j, const char *what)
{
    char t[24], o[24], m[SEQ_MSG_MAX];
    lane_name(r, lane_of(&r->steps[i]), t, sizeof(t));
    lane_name(r, lane_of(&r->steps[j]) < 0 ? 0 : lane_of(&r->steps[j]), o, sizeof(o));
    snprintf(m, sizeof(m), "step %u (line %u) of %s uses %s, which %s also uses (step %u, line %u)", i, r->steps[i].line, t, what, o, j, r->steps[j].line);
    perr(e, SEQ_E_RESOURCE, &r->steps[i], (int)i, m, NULL, NULL,
         "move both steps into one task (or into the body), or end the task before the other uses it");
    snprintf(e->bp, sizeof(e->bp), "%.11s", what);
    snprintf(e->task, sizeof(e->task), "%s", t);
    snprintf(e->otask, sizeof(e->otask), "%s", o);
    e->other = (int16_t)j;
    e->oline = r->steps[j].line;
    return e->code;
}

/* BP0114: the cursors that run at once share no resource. The pins were kept in tk->coll (cleared here). */
static int tasks_check(seq_run_t *r, seq_err_t *e)
{
    int rc = 0;
    for (unsigned j = 0; j < r->nsteps && !rc; j++) {
        if (lane_of(&r->steps[j]) < 1 || r->steps[j].kind != SQ_K_CALL) continue;   /* each pair once: j is a task's */
        rk_t b;
        res_keys(r, j, &b);
        for (unsigned i = 0; i < r->nsteps && !rc; i++) {
            if (i == j || r->steps[i].kind != SQ_K_CALL || (lane_of(&r->steps[i]) > 0 && i > j) || !concurrent(r, i, j)) continue;
            rk_t a;
            res_keys(r, i, &a);
            char m[SEQ_MSG_MAX];
            const uint16_t pw = (uint16_t)(a.wr & b.wr), pt = (uint16_t)((a.wt & b.wr) | (a.wr & b.wt));
            if (pt) {
                const unsigned w = (a.wt & b.wr) ? i : j, d = w == i ? j : i;
                snprintf(m, sizeof(m), "step %u (bp.wait_for) waits on LA%d, which step %u of another task drives", w, __builtin_ctz(pt) + 1, d);
                perr(e, SEQ_E_WAIT, &r->steps[w], (int)w, m, NULL, NULL, "wait on a pin no other task drives");
                snprintf(e->bp, sizeof(e->bp), "pin");
                rc = e->code;
                break;
            }
            if (pw) { snprintf(m, sizeof(m), "LA%d", __builtin_ctz(pw) + 1); rc = res_refuse(r, e, j, i, m); break; }
            for (unsigned x = 0; x < a.n && !rc; x++)
                for (unsigned y = 0; y < b.n && !rc; y++)
                    if (rk_clash(a.k[x], b.k[y])) rc = res_refuse(r, e, j, i, rk_text(b.k[y]));
        }
    }
    memset(r->tk->coll, 0, sizeof(uint16_t) * (r->nsteps + 1u));
    return rc;
}

/* Where a step keeps the executor (ns from t0): a bounded window, a hard step's arm to its status read. */
static bool busy_of(const seq_run_t *r, const seq_pstep_t *st, int64_t *a, int64_t *b)
{
    if (st->kind != SQ_K_CALL || (st->xf & SEQ_XF_WAIT) || st->frame == SQ_NONE || st->level == SEQ_LV_BEST_EFFORT) return false;
    const int64_t t = ns_of(st->t);
    if (st->level == SEQ_LV_HARD) {
        *a = t - st->comp_ns - st->win_ns - SEQ_HARD_PREP_NS;
        *b = t + seq_hard_status_ns(r->h.link_bit_ns ? r->h.link_bit_ns(r->h.ctx) : 0u);
    } else {
        *a = t - st->comp_ns - SEQ_GUARD_NS - pre_ns(r, st);
        *b = t - st->comp_ns - SEQ_GUARD_NS + st->win_ns + SEQ_CHAIN_MARGIN_NS;
    }
    *b += SEQ_TASK_SWITCH_NS;   /* the switch to the other cursor after it (bench 6138bb8d 6: 4 us apart, 8.8 us late) */
    return true;
}

/* A step's passes: n, p ns apart (the for loop around it; loops around that one widen its last pass by w). */
typedef struct { int64_t p, w; uint32_t n; } pass_t;
static __attribute__((noinline)) pass_t passes(const seq_run_t *r, unsigned i)
{
    pass_t ps = { 0, 0, 1 };
    for (unsigned j = i; j-- > 0;) {
        const seq_pstep_t *s = &r->steps[j];
        if (s->kind == SQ_K_LOOP_END) { j = s->id; continue; }   /* a loop before the step: skipped */
        if (s->kind != SQ_K_LOOP || s->tgt <= i || (s->flags & SQ_SF_WHILE)) continue;
        /* range() is known to run (lo < hi, or > for a negative step) and to stay under SQ_LOOP_MAX: 32 bits */
        const uint32_t span = s->inc > 0 ? (uint32_t)s->hi - (uint32_t)s->lo : (uint32_t)s->lo - (uint32_t)s->hi, st = s->inc > 0 ? (uint32_t)s->inc : 0u - (uint32_t)s->inc;
        const int64_t cnt = span ? (span - 1u) / st + 1u : 1u, per = r->steps[s->tgt - 1u].dj * (int64_t)(1000000000u / SEQ_TICKS_PER_S);
        if (ps.n > 1u || ps.w) { ps.w += (int64_t)(ps.n - 1u) * ps.p + (cnt - 1) * per; ps.n = 1; ps.p = 0; }
        else { ps.n = (uint32_t)cnt; ps.p = per; }
    }
    return ps;
}

/* Two steps' windows [a, b) and [x, y) over all their passes: one pass of each meets */
static __attribute__((noinline)) bool meet(int64_t a, int64_t b, pass_t u, int64_t x, int64_t y, pass_t v)
{
    const int64_t q = v.p > 0 ? v.p : 1;
    b += u.w; y += v.w;
    for (uint32_t k = 0; k < u.n; k++, a += u.p, b += u.p) {
        const int64_t lo = a < y ? 0 : (a - y) / q + 1;   /* the first pass of v that ends after a */
        if (lo < (int64_t)v.n && x + lo * q < b) return true;
    }
    return false;
}

/* An anchored step i (on the body's t0) and [a, b): another cursor's anchored step is planned there, in any pass of a
   loop around either (bench 59b9eef0 6: a task's 45 us loop and a body step 2 ms in, both promoted, 5 misses) */
static bool cross_busy(const seq_run_t *r, unsigned i, int64_t a, int64_t b)
{
    if (r->steps[i].sf & SEQ_S5_FLOAT) return false;
    const pass_t u = passes(r, i);
    for (unsigned j = 0; j < r->nsteps; j++) {
        int64_t x, y;
        if (r->steps[j].sf & SEQ_S5_FLOAT || !concurrent(r, i, j) || !busy_of(r, &r->steps[j], &x, &y)) continue;
        if (meet(a, b, u, x, y, passes(r, j))) return true;
    }
    return false;
}

/* BP0110 across cursors: two anchored bounded steps whose masked writes meet (after schedule). allow_overlap runs them. */
static int tasks_cross(seq_run_t *r, seq_err_t *e)
{
    for (unsigned i = 0; i < r->nsteps; i++) {
        int64_t a, b;
        if (lane_of(&r->steps[i]) < 1 || (r->steps[i].sf & SEQ_S5_FLOAT) || !busy_of(r, &r->steps[i], &a, &b)) continue;
        for (unsigned j = 0; j < r->nsteps; j++) {
            int64_t x, y;
            if ((lane_of(&r->steps[j]) > 0 && j > i) || (r->steps[j].sf & SEQ_S5_FLOAT) || !concurrent(r, i, j) || !busy_of(r, &r->steps[j], &x, &y) ||
                !(x < b && a < y)) continue;
            char m[SEQ_MSG_MAX], n1[24], n2[24];
            lane_name(r, lane_of(&r->steps[i]), n1, sizeof(n1));
            lane_name(r, lane_of(&r->steps[j]), n2, sizeof(n2));
            snprintf(m, sizeof(m), "step %u of %s and step %u of %s are %ld us apart; their masked writes need %ld us", i, n1, j, n2,
                     (long)((ns_of(r->steps[i].t) > ns_of(r->steps[j].t) ? ns_of(r->steps[i].t) - ns_of(r->steps[j].t) : ns_of(r->steps[j].t) - ns_of(r->steps[i].t)) / 1000),
                     (long)(((a < x ? y - a : b - x) + 999) / 1000));
            if (conflict(r, e, (int)i, (int)j, SEQ_RES_FPGA, m)) return e->code;
        }
    }
    return 0;
}

/* After hard_pass: pairs of steps of two cursors that may meet at run time (one of them floats: its earliest time is its
   plan, its latest unknown). require refuses the first (BP0111); the plan lists them (conflicts_possible). */
static int tasks_possible(seq_run_t *r, seq_err_t *e)
{
    seq_tasks_t *tk = r->tk;
    for (unsigned i = 0; i < r->nsteps; i++) {
        int64_t a, b;
        if (lane_of(&r->steps[i]) < 1 || !busy_of(r, &r->steps[i], &a, &b)) continue;
        for (unsigned j = 0; j < r->nsteps; j++) {
            int64_t x, y;
            const seq_pstep_t *si = &r->steps[i], *sj = &r->steps[j];
            if ((lane_of(sj) > 0 && j > i) || !concurrent(r, i, j) || !busy_of(r, sj, &x, &y)) continue;
            if (!((si->sf | sj->sf) & SEQ_S5_FLOAT)) {   /* both anchored: a later pass of a loop (the first: tasks_cross) */
                if ((x < b && a < y) || !meet(a, b, passes(r, i), x, y, passes(r, j))) continue;
            } else if (!(x < ((si->sf & SEQ_S5_FLOAT) ? INT64_MAX : b) && a < ((sj->sf & SEQ_S5_FLOAT) ? INT64_MAX : y))) continue;
            if (r->opts.require != SEQ_REQ_NONE) {
                char m[SEQ_MSG_MAX], n[24];
                lane_name(r, lane_of(sj), n, sizeof(n));
                snprintf(m, sizeof(m), "step %u may meet step %u of %s at run time", i, j, n);
                perr(e, SEQ_E_LEVEL, si, (int)i, m, NULL, NULL, "fix both on one anchor (no wait or decision before them), or drop require");
                e->other = (int16_t)si->level;
                e->res = r->opts.require;
                return e->code;
            }
            if (tk->ncp < SEQ_CP_MAX) { tk->cp[tk->ncp][0] = (uint16_t)j; tk->cp[tk->ncp][1] = (uint16_t)i; tk->ncp++; }
        }
    }
    return 0;
}

static int prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json, seq_err_t *e)
{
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
    seq_sp_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.bit_ns = r->h.link_bit_ns ? r->h.link_bit_ns(r->h.ctx) : 0u;
    if ((rc = pin_opt(r, r->opts.trigger_out, "trigger_out", &r->trig_la, e)) != 0 ||
        (rc = pin_opt(r, r->opts.mark_steps, "mark_steps", &r->mark_la, e)) != 0) { seq_run_free(r); return rc; }
    {   /* start_on: the pin, the edge, the timeout (checked with the body's first step: the pin's state then) */
        int8_t la = 0;
        if ((rc = pin_opt(r, r->opts.start_on, "start_on", &la, e)) != 0) { seq_run_free(r); return rc; }
        r->start_la = la;
        r->start_edge = r->opts.start_edge ? r->opts.start_edge : SEQ_EDGE_RISING;
        const uint32_t ms = r->opts.start_timeout_ms ? r->opts.start_timeout_ms : 10000u;
        r->start_to_us = ms > SEQ_WAIT_TIMEOUT_MAX_US / 1000u ? SEQ_WAIT_TIMEOUT_MAX_US : ms * 1000u;
        r->start_det_ns = seq_wait_detect_ns(r->start_to_us, h->link_bit_ns ? h->link_bit_ns(h->ctx) : 0u);
    }
    /* the apply pulse and the edge latch (gateware v70): the hooks, or the planner's option */
    r->hard_ok = h->hard_avail ? (h->hard_arm && h->hard_fire && h->hard_wait && h->hard_status && h->hard_avail(h->ctx)) : r->opts.hard_plan;
    if (r->trig_la > 0 && r->trig_la == r->mark_la) {
        rc = perr(e, SEQ_E_BAD_ARG, NULL, -1, "trigger_out and mark_steps name the same pin", NULL, NULL, "use two pins");
        seq_run_free(r); return rc;
    }
    if (r->opts.capture && r->opts.capture[0]) {
        char m[SEQ_MSG_MAX], names[14][SEQ_CAP_NAME_MAX];
        unsigned nn = 0;
        if (seq_cap_parse(r->opts.capture, &r->cap, names, &nn, m, sizeof(m)) != 0) {
            rc = perr(e, SEQ_E_BAD_ARG, NULL, -1, m, NULL, NULL, "see capture in the run options (docs/API.md)");
            seq_run_free(r); return rc;
        }
        for (unsigned i = 0; i < nn; i++) {   /* wiring names */
            int8_t la;
            if ((rc = pin_opt(r, names[i], "capture la", &la, e)) != 0) { seq_run_free(r); return rc; }
            r->cap.la_mask |= (uint16_t)(1u << (la - 1));
        }
    }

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
    const seq_env_t env = { r->prog, r->params, r->locals, r->nlocals, NULL, NULL, NULL, NULL, 0 };

    /* anchor: where at() counts from (the last wait); [3] safe_state, [4 + k] task k's range (from its start) */
    uint64_t cursor[4u + SQ_TASK_MAX], anchor[4u + SQ_TASK_MAX];
    memset(cursor, 0, sizeof(cursor));
    memset(anchor, 0, sizeof(anchor));
    /* tasks: their ranges come after the body (lane: the range being read); per cursor (bit s), flow so far (at() is
       refused after it) and a wait or decision so far (its later steps float: SEQ_S5_FLOAT) */
    unsigned lane = 0, lane_in = 0;
    uint8_t lflow = 0, lfloat = 0, tfloat = 0;
    if ((rc = tasks_alloc(r, e)) != 0) { seq_run_free(r); return rc; }
    double every[SEQ_MON_MAX];
    r->safe0 = r->fin0 = SQ_NONE;
    flow_st_t fs;
    memset(&fs, 0, sizeof(fs));
    fs.iters = 1;
    uint32_t off = SQ_HDR_SIZE;
    unsigned idx = 0;
    uint16_t fs_wr[14];   /* fault sets: each pin's first body or task step that drives it (+1), 0 none */
    memset(fs_wr, 0, sizeof(fs_wr));
    bool fsets = false;
    while (off + 4u <= r->prog_len && idx <= sq_nsteps(prog)) {
        const uint8_t *rec = rec_at(r, off);
        const uint32_t rl = sq_u16(rec);
        if (rl < 4u) break;
        if (rec[2] == SQ_REC_STEP) {
            seq_pstep_t *st = &r->steps[idx];
            memset(st, 0, sizeof(*st));
            st->sec = rec[4]; st->kind = rec[5]; st->id = sq_u16(rec + 6);
            if (st->sec > SQ_SEC_FSET || (st->sec == SQ_SEC_FSET && prog[2] < 4u)) { rc = flow_bad(e, st, idx); seq_run_free(r); return rc; }
            if (st->kind == SQ_K_FSET) fsets = true;
            if (st->sec == SQ_SEC_TASK) {   /* a task's range: its own section and cursor, from its TASK step's time */
                const seq_tasks_t *tk = r->tk;
                if (!tk || lane >= tk->ntask || (!lane_in && r->steps[tk->task_step[lane]].id != idx)) { rc = flow_bad(e, st, idx); seq_run_free(r); return rc; }
                if (!lane_in) {
                    lane_in = 1;
                    cursor[4u + lane] = anchor[4u + lane] = r->steps[tk->task_step[lane]].t;
                    if (tfloat & (1u << lane)) lfloat |= (uint8_t)(1u << (4u + lane));
                }
                st->sec = (uint8_t)(SEQ_SEC_T0 + lane);
            }
            st->line = sq_u16(rec + 8); st->col = sq_u16(rec + 10);
            st->flags = rec[13]; st->expr = sq_u16(rec + 14);
            st->pin = -1;
            st->nest = fs.n;
            st->frame = SQ_NONE;   /* split_step sets it for a call */
            st->conflict = -1;
            /* a monitor's reads: no time of their own */
            const unsigned s = st->sec >= SEQ_SEC_T0 ? 4u + st->sec - SEQ_SEC_T0 : st->sec <= SQ_SEC_SAFE ? st->sec : st->sec == SQ_SEC_FSET ? 0u : SQ_SEC_BODY;
            st->t = cursor[s];
            if (lfloat & (1u << s)) st->sf |= SEQ_S5_FLOAT;
            st->md = -1;
            if (st->sec == SQ_SEC_SAFE && r->safe0 == SQ_NONE) r->safe0 = (uint16_t)idx;
            if (st->sec == SQ_SEC_FINALLY && r->fin0 == SQ_NONE) r->fin0 = (uint16_t)idx;
            char et[96];
            if (st->kind == SQ_K_CALL) {
                st->bi = (uint8_t)st->id;
                uint16_t pins;
                rc = build_call(r, &env, rec, st, idx, e, &pins);
                if (rc) { seq_run_free(r); return rc; }
                if (r->tk) r->tk->coll[idx] = pins;   /* for the resource check (tasks_check), cleared after it */
                const seq_bname_t *bn = &k_seq_names[st->bi];
                if (SEQ_TIMED(st->sec) && bn->cls != SEQ_C_R && bn->cls != SEQ_C_W)
                    for (unsigned b = 0; b < 14u; b++) if (((pins >> b) & 1u) && !fs_wr[b]) fs_wr[b] = (uint16_t)(idx + 1u);
                if (st->sec == SQ_SEC_FSET) {   /* a fault set's action or restore: its pins are the set's */
                    for (unsigned b = 0; b < 14u; b++)
                        if (((pins >> b) & 1u) && fs_wr[b]) { rc = fs_owned(r, e, fs_wr[b] - 1u, idx, b + 1u); seq_run_free(r); return rc; }
                    if ((st->flags & SQ_SF_RESTORE) && fs_restore(r, st, idx) != 0) {
                        rc = perr(e, SEQ_E_TOO_LONG, st, (int)idx, "the program is too large", NULL, NULL, "use fewer commands");
                        seq_run_free(r); return rc;
                    }
                }
                if (st->dyn && (bn->cls == SEQ_C_W || strstr(r->pool + st->req_off, "\"trigger\":true"))) {
                    rc = perr(e, SEQ_E_BAD_ARG, st, (int)idx, "bp.", bn->name, "'s arguments must be known before the run", "use numbers and parameters");
                    seq_run_free(r); return rc;
                }
                if (strstr(r->pool + st->req_off, "\"trigger\":true")) {   /* trigger_out: the request it runs as */
                    char tq[SEQ_PLAN_REQ_MAX], why[SEQ_MSG_MAX];
                    char *q = NULL;
                    if (seq_trigger_rewrite(r->pool + st->req_off, tq, sizeof(tq), why, sizeof(why)) != 0 ||
                        (q = pool_put(r, tq, strlen(tq))) == NULL) {
                        rc = perr(e, SEQ_E_BAD_ARG, st, (int)idx, q ? why : "trigger_out: ", q ? NULL : why, NULL, "see trigger_out in the sequence commands list");
                        seq_run_free(r); return rc;
                    }
                    st->req_off = (uint16_t)(q - r->pool);
                    st->req_len = (uint16_t)strlen(tq);
                }
                if (bn->cls == SEQ_C_W) {   /* bp.wait_for: the executor's own, no command */
                    if ((rc = wait_step(r, &sp, st, idx, e)) != 0) { seq_run_free(r); return rc; }
                    anchor[s] = st->t;   /* at() after it counts from the edge */
                    lfloat |= (uint8_t)(1u << s);
                    idx++;
                    off += rl;
                    continue;
                }
                char verb[24];
                req_verb(r, st, verb, sizeof(verb));
                if (bn->cls == SEQ_C_F || bn->cls == SEQ_C_B) r->uses_la = true;
                if (bn->cls == SEQ_C_S && st->sec != SQ_SEC_SETUP) {
                    char m[SEQ_MSG_MAX];
                    snprintf(m, sizeof(m), "step %u: bp.%s cannot run in the timed part of a sequence", idx, bn->name);
                    rc = perr(e, SEQ_E_NOT_TIMED, st, (int)idx, m, NULL, NULL, "move it into setup(), or run it before the sequence");
                    seq_run_free(r); return rc;
                }
                char code[8] = "", why[SEQ_MSG_MAX] = "";
                if (r->h.gate && !r->h.gate(r->h.ctx, verb, r->pool + st->req_off, code, sizeof(code), why, sizeof(why))) {
                    char m[SEQ_MSG_MAX];
                    /* bounded so the message always fits SEQ_MSG_MAX (the full reason is in the gate's own code) */
                    snprintf(m, sizeof(m), "step %u (bp.%.20s) would be refused: %.80s", idx, bn->name, why);
                    rc = perr(e, SEQ_E_STEP, st, (int)idx, m, NULL, NULL, "fix the cause or run the sequence another way; nothing ran");
                    snprintf(e->bp, sizeof(e->bp), "%s", code);
                    seq_run_free(r); return rc;
                }
                if (st->sec == SQ_SEC_SAFE || st->sec == SQ_SEC_MON || st->sec == SQ_SEC_FSET) {
                    uint64_t at = st->t;
                    for (unsigned k = 0; k < r->nmon; k++) for (unsigned j = 0; j < r->mon[k].nrd; j++) if (r->mon[k].rd[j] == idx) at = r->steps[r->mon[k].step].t;
                    if ((rc = split_aux(r, &sp, st, idx, pins, at, e)) != 0) { seq_run_free(r); return rc; }
                } else if ((rc = split_step(r, &sp, st, idx, pins, e)) != 0) { seq_run_free(r); return rc; }
            } else if (st->kind == SQ_K_MON) {
                if ((rc = mon_prep(r, &env, rec, st, idx, &every[r->nmon], e)) != 0) { seq_run_free(r); return rc; }
            } else if (st->kind == SQ_K_MON_END) {
                if (st->id >= r->nmon) { rc = flow_bad(e, st, idx); seq_run_free(r); return rc; }
            } else if (st->kind == SQ_K_TASK || st->kind == SQ_K_TASK_END) {   /* checked by tasks_alloc; the float at its start */
                if (fs.n || fs.nd || (st->kind == SQ_K_TASK ? st->sec != SQ_SEC_BODY : st->sec != SEQ_SEC_T0 + lane || st->id != lane)) {
                    rc = flow_bad(e, st, idx); seq_run_free(r); return rc;
                }
                if (st->kind == SQ_K_TASK_END) { r->tk->end_step[lane++] = (uint16_t)idx; lane_in = 0; }
                else {
                    unsigned k = 0;
                    while (r->tk->task_step[k] != idx) k++;
                    if (lfloat & 2u) tfloat |= (uint8_t)(1u << k);
                }
            } else if (SQ_K_FLOW(st->kind)) {
                if ((rc = flow_prep(r, &env, rec, st, idx, &fs, e)) != 0) { seq_run_free(r); return rc; }
                lflow |= (uint8_t)(1u << s);
                /* a decision or a wait: the steps after it float. A for loop's passes are on its plan (the static
                   cross-cursor checks see its first pass; later ones are serialized at run time) */
                if (st->kind == SQ_K_BRANCH || st->kind == SQ_K_DEADLINE || (st->kind == SQ_K_LOOP && (st->flags & SQ_SF_WHILE))) lfloat |= (uint8_t)(1u << s);
            } else if (st->kind == SQ_K_SET) {   /* a variable: set during the run (its value is checked then) */
                if (st->id >= SQ_VARS_MAX || st->expr == SQ_NONE) { rc = flow_bad(e, st, idx); seq_run_free(r); return rc; }
                r->flow = true;
                lflow |= (uint8_t)(1u << s);
            } else if (st->kind == SQ_K_CHECK) {
                seq_val_t v;
                const int er = seq_eval(&env, st->expr, &v, et, sizeof(et));
                if (er == SEQ_EV_OK) st->flags |= SEQ_PF_CK_KNOWN | (seq_truthy(&v) ? SEQ_PF_CK_TRUE : 0u);
                else if (er == SEQ_EV_ERR) st->flags |= SEQ_PF_CK_KNOWN | SEQ_PF_CK_ERR;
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
                const uint64_t tk = secs_to_ticks(v.num) + (st->kind == SQ_K_AT ? anchor[s] : 0u);
                if (st->kind == SQ_K_AT && (lflow & (1u << s))) {
                    rc = perr(e, SEQ_E_BAD_ARG, st, (int)idx, "at() after control flow is not supported yet", NULL, NULL, "use sleep()");
                    seq_run_free(r); return rc;
                }
                if (st->kind == SQ_K_AT) {
                    if (tk < cursor[s]) {
                        char m[SEQ_MSG_MAX];
                        char na[40], nc[40];
                        seq_fmt_num(v.num, na, sizeof(na));
                        seq_fmt_num((double)cursor[s] / (double)SEQ_TICKS_PER_S, nc, sizeof(nc));
                        snprintf(m, sizeof(m), "step %u: at(%.20s s) is before the %.20s s the earlier steps already reach", idx, na, nc);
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
    if (r->tk && lane != r->tk->ntask) { rc = flow_bad(e, NULL, (int)idx); seq_run_free(r); return rc; }
    if (r->tk) r->flow = true;   /* the occurrence log, the cursors' ends held */
    if (r->safe0 == SQ_NONE) r->safe0 = r->nsteps;
    if (r->fin0 == SQ_NONE) r->fin0 = r->nsteps;
    r->end_t[SQ_SEC_SAFE] = cursor[SQ_SEC_SAFE];   /* safe_state holds until its last sleep ends */
    r->end_t[SQ_SEC_BODY] = cursor[SQ_SEC_BODY];   /* the body too (a last sleep holds it: power_on(max_duration=...) then a sleep) */
    if (cursor[3] > secs_to_ticks(SEQ_SAFE_SLEEP_MAX_MS / 1000.0)) {
        rc = perr(e, SEQ_E_BAD_ARG, &r->steps[r->safe0], (int)r->safe0, "safe_state sleeps at most 100 ms in total", NULL, NULL, "shorten its sleeps");
        seq_run_free(r); return rc;
    }
    if ((rc = mon_check(r, every, e)) != 0 || (rc = md_prep(r, &sp, e)) != 0 || (rc = miss_prep(r, r->opts.miss_ignore, e)) != 0) { seq_run_free(r); return rc; }
    r->opts.miss_ignore = NULL;   /* the caller's text */
    if (r->flow && (rc = flow_check(r, &fs, cursor, e)) != 0) { seq_run_free(r); return rc; }
    if (!sp.body_seen && (rc = body_start(r, &sp, e)) != 0) { seq_run_free(r); return rc; }
    if (r->tk && (rc = tasks_check(r, e)) != 0) { seq_run_free(r); return rc; }
    if ((rc = require_check(r, e, false)) != 0 || (rc = schedule(r, e)) != 0 || (rc = require_decide(r, e)) != 0) { seq_run_free(r); return rc; }
    if (r->tk && (rc = tasks_cross(r, e)) != 0) { seq_run_free(r); return rc; }
    if (r->cap.state && (rc = cap_plan(r, sp.bit_ns, e)) != 0) { seq_run_free(r); return rc; }
    r->prep_bit_ns = sp.bit_ns;
    if (r->cap.state || fsets) {   /* the capture's plan, the fault sets' table: the seqx image on the pod (seq_run.h SEQ_PREP_MORE) */
#if defined(SEQ_PREP_XIP)
        return SEQ_PREP_MORE;
#else
        if (r->opts.cap_split) return SEQ_PREP_MORE;
        if ((rc = seq_prep_x(r, e)) != 0) { seq_run_free(r); return rc; }
#endif
    }
    return seq_prepare_finish(r, e);
}

/* Prepare's last part: after the capture's plan, which moves the body's first windows (hard_sec, leads). */
int seq_prepare_finish(seq_run_t *r, seq_err_t *e)
{
    int rc;
    hard_pass(r, r->prep_bit_ns);
    if ((rc = require_check(r, e, true)) != 0) { seq_run_free(r); return rc; }
    if (r->tk && (rc = tasks_possible(r, e)) != 0) { seq_run_free(r); return rc; }
    r->hard_ok = r->nhard != 0 || r->nwait != 0 || r->start_la > 0;   /* the executor's: the sync edges have not run yet */
    leads(r);
    return 0;
}

/* The run request's options (seq_opts_t.run_json) into o, args and capture. 0, or -1 with msg. */
static int opt_bad(seq_err_t *e, const char *msg)
{
    e->code = SEQ_E_OPTS;
    snprintf(e->msg, sizeof(e->msg), "%s", msg);
    return -1;
}
static int run_opts(const char *json, seq_opts_t *o, char *args, size_t acap, bool *has_args, char *capture, size_t ccap,
                    uint64_t *timeout_ticks, seq_err_t *e)
{
    char v[24];
    *has_args = bp_json_object(json, "args", args, acap);
    /* Present but not copied means too large (or not an object): refuse, never fall back to the
       defaults (args) or the pod's profile (wiring), which could move other pins. */
    if (!*has_args && strstr(json, "\"args\":")) return opt_bad(e, "args must be an object of at most 511 bytes");
    if (o->wiring && !bp_json_object(json, "wiring", o->wiring, o->wiring_cap)) {
        o->wiring[0] = '\0';
        if (strstr(json, "\"wiring\":")) return opt_bad(e, "wiring must be an object of at most 511 bytes: send only the names the sequence uses");
    }
    if (bp_json_get_fit(json, "trigger_out", o->trigger_out, sizeof(o->trigger_out)) < 0 ||
        bp_json_get_fit(json, "mark_steps", o->mark_steps, sizeof(o->mark_steps)) < 0) return opt_bad(e, "trigger_out and mark_steps take a pin");
    if (!strcmp(o->trigger_out, "null")) o->trigger_out[0] = '\0';
    if (!strcmp(o->mark_steps, "null")) o->mark_steps[0] = '\0';
    if (bp_json_get(json, "require", v, sizeof(v)) && strcmp(v, "null")) {
        if (!strcmp(v, "bounded")) o->require = SEQ_REQ_BOUNDED;
        else if (!strcmp(v, "hard")) o->require = SEQ_REQ_HARD;
        else if (strcmp(v, "best_effort")) return opt_bad(e, "require must be \"bounded\" (or \"hard\", from phase 4)");
    }
    o->allow_overlap = bp_json_flag(json, "allow_overlap");
    {   /* start_on {"la": n, "edge": "rising"|"falling"|"edge"}, start_timeout_ms */
        char so[64];
        if (bp_json_object(json, "start_on", so, sizeof(so))) {
            if (bp_json_get_fit(so, "la", o->start_on, sizeof(o->start_on)) != 1) return opt_bad(e, "start_on needs a pin: {\"la\": 6, \"edge\": \"rising\"}");
            char ev[12];
            if (!bp_json_get(so, "edge", ev, sizeof(ev)) || !strcmp(ev, "null")) snprintf(ev, sizeof(ev), "rising");   /* the default */
            if (!strcmp(ev, "rising")) o->start_edge = SEQ_EDGE_RISING;
            else if (!strcmp(ev, "falling")) o->start_edge = SEQ_EDGE_FALLING;
            else if (!strcmp(ev, "edge")) o->start_edge = SEQ_EDGE_EITHER;
            else return opt_bad(e, "start_on's edge must be \"rising\", \"falling\" or \"edge\"");
        } else if (bp_json_get(json, "start_on", v, sizeof(v)) ? strcmp(v, "null") != 0 : strstr(json, "\"start_on\":") != NULL)
            return opt_bad(e, "start_on must be an object: {\"la\": 6, \"edge\": \"rising\"}");
        if (bp_json_get(json, "start_timeout_ms", v, sizeof(v)) && strcmp(v, "null")) {
            const double ms = strtod(v, NULL);
            if (!(ms >= 1.0 && ms <= 600000.0)) return opt_bad(e, "start_timeout_ms must be 1 to 600000");
            o->start_timeout_ms = (uint32_t)ms;
        }
    }
    if (bp_json_object(json, "capture", capture, ccap)) o->capture = capture;
    else if (bp_json_get(json, "capture", v, sizeof(v)) ? strcmp(v, "null") != 0 : strstr(json, "\"capture\":") != NULL)
        return opt_bad(e, "capture must be an object of at most 191 bytes");
    /* phase 5b: the link's heartbeat, max_misses, miss_ignore (read by prepare), safe_state_on */
    if (bp_json_get(json, "link_timeout_ms", v, sizeof(v)) && strcmp(v, "null")) {
        const double ms = strtod(v, NULL);
        if (!(ms == 0.0 || (ms >= SEQ_LINK_TIMEOUT_MIN_MS && ms <= SEQ_LINK_TIMEOUT_MAX_MS)) || ms != floor(ms))
            return opt_bad(e, "link_timeout_ms must be 0 (off) or 200 to 600000");
        o->link_timeout_ms = (uint32_t)ms;
    }
    if (bp_json_get(json, "max_misses", v, sizeof(v)) && strcmp(v, "null")) {
        const double n = strtod(v, NULL);
        if (!(n >= 0.0 && n <= 65535.0) || n != floor(n)) return opt_bad(e, "max_misses must be 0 to 65535");
        o->max_misses1 = (uint32_t)n + 1u;
    }
    o->miss_ignore = strstr(json, "\"miss_ignore\":");
    if (bp_json_get(json, "safe_state_on", v, sizeof(v)) && strcmp(v, "null")) {
        if (!strcmp(v, "any_fault")) o->safe_any = true;
        else if (strcmp(v, "emergency")) return opt_bad(e, "safe_state_on must be \"emergency\" or \"any_fault\"");
    }
    double to = 60.0;
    if (bp_json_get(json, "timeout_s", v, sizeof(v))) to = strtod(v, NULL);
    if (to <= 0.0 || to > 600.0) to = 60.0;
    *timeout_ticks = (uint64_t)(to * (double)SEQ_TICKS_PER_S);
    return 0;
}

int seq_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                const seq_opts_t *opts, seq_err_t *e)
{
    memset(r, 0, sizeof(*r));
    memset(e, 0, sizeof(*e));
    e->step = -1;
    e->other = -1;
    r->pre_frame = r->trig_frame = SQ_NONE;
    r->trig_step = -1;
    r->async = -1;
    if (opts) r->opts = *opts;
    char args[512], capture[SEQ_CAP_OPT_MAX];
    if (opts && opts->run_json) {
        bool has_args = false;
        if (run_opts(opts->run_json, &r->opts, args, sizeof(args), &has_args, capture, sizeof(capture), &r->timeout_ticks, e) != 0)
            return SEQ_E_OPTS;
        args_json = has_args ? args : NULL;
    }
    r->opts.run_json = NULL;   /* the caller's memory */
    r->opts.wiring = NULL;
    if (h->split_session) h->split_session(h->ctx, true);
    const int rc = prepare(r, h, prog, len, args_json, e);
    r->opts.capture = NULL;   /* the caller's text (or this frame's): parsed into r->cap */
    if (h->split_session) h->split_session(h->ctx, false);
    return rc;
}
