/* ============================================================================
 * sensor_stim_cc.c — the stimulus compiler (sensor_stim.c has the format and the player): sd_stim_compile()
 * checks the JSON and lays it out flat in a program buffer (segments in pre-order, a repeat followed by its
 * body). On the pod it runs from the prog XIP image (sensor_port_stim_compile, xip_prog_mod.c), like the
 * definition compiler; the EMC test build and the host tests link it as is. No static state.
 * ========================================================================== */
#include "sensor_def_int.h"
#include "sensor_stim_int.h"

#include <math.h>

/* ---- compile ---- */
typedef struct {
    sdj_t    j;
    uint32_t root;
    uint8_t *p;
    uint32_t len, cap;
    uint16_t nseg;
    sd_err_t *err;
    bool     failed;
    uint16_t segoff[SD_STIM_SEGMENTS];   /* where each segment record went */
} st_cc_t;

static void sfail(st_cc_t *c, int code, uint32_t off, const char *msg) {
    if (c->failed) return;
    c->failed = true;
    c->err->code = code;
    c->err->json_off = sdj_ws(&c->j, off);
    c->err->expr_off = -1;
    size_t l = strlen(msg);
    if (l >= sizeof(c->err->msg)) l = sizeof(c->err->msg) - 1;
    memcpy(c->err->msg, msg, l);
    c->err->msg[l] = '\0';
}

static uint32_t salloc(st_cc_t *c, size_t n) {
    uint32_t at = (c->len + 7u) & ~7u;
    if (c->failed) return 0;
    if ((size_t)at + n > c->cap || at + n > 0xFFFF) { sfail(c, SD_E_LIMIT, c->root, "compiled stimulus larger than 8 KB"); return 0; }
    memset(c->p + c->len, 0, at + n - c->len);
    c->len = at + (uint32_t)n;
    return at;
}

static bool keys_ok(st_cc_t *c, uint32_t obj, const char *const *allowed) {
    if (sdj_type(&c->j, obj) != '{') { sfail(c, SD_E_SCHEMA, obj, "expected an object"); return false; }
    uint32_t it = obj, k, v;
    while (sdj_obj_next(&c->j, &it, &k, &v)) {
        bool ok = false;
        for (const char *const *a = allowed; *a && !ok; a++) ok = sdj_key_is(&c->j, k, *a);
        if (!ok) { sfail(c, SD_E_SCHEMA, k, "unknown key"); return false; }
    }
    return true;
}

static bool num_field(st_cc_t *c, uint32_t obj, const char *key, bool required, double lo, double hi, double *out) {
    uint32_t v;
    if (!sdj_find(&c->j, obj, key, &v)) {
        if (required) {
            char m[48] = "missing '";
            size_t l = strlen(m), k = strlen(key);
            if (k > 30) k = 30;
            memcpy(m + l, key, k); m[l + k] = '\''; m[l + k + 1] = '\0';
            sfail(c, SD_E_SCHEMA, obj, m);
        }
        return false;
    }
    double d;
    if (!sdj_num(&c->j, v, &d)) { sfail(c, SD_E_SCHEMA, v, "expected a number"); return false; }
    if (!(d >= lo && d <= hi)) { sfail(c, SD_E_SCHEMA, v, "number out of range"); return false; }
    *out = d;
    return true;
}

static int compile_segs(st_cc_t *c, uint32_t arr, int depth, double *dur_out, uint16_t *items_out);

static bool compile_seg(st_cc_t *c, uint32_t obj, int depth, double *dur) {
    static const char *const names[] = { "", "hold", "step", "ramp", "sine", "saw", "pulse", "noise", "data", "repeat", NULL };
    static const char *const keys[][8] = {
        { NULL }, { "shape", "value", "duration_s", NULL }, { "shape", "value", NULL },
        { "shape", "start", "end", "duration_s", NULL },
        { "shape", "offset", "amplitude", "period_s", "phase_deg", "duration_s", NULL },
        { "shape", "low", "high", "period_s", "duration_s", NULL },
        { "shape", "low", "high", "period_s", "duty", "duration_s", NULL },
        { "shape", "mean", "sigma", "seed", "duration_s", NULL },
        { "shape", "points", "file", "interpolate", NULL },
        { "shape", "count", "segments", NULL } };
    if (sdj_type(&c->j, obj) != '{') { sfail(c, SD_E_SCHEMA, obj, "a segment is an object"); return false; }
    char sh[16];
    uint32_t shv;
    if (!sd_stim_word_field(&c->j, obj, "shape", sh, sizeof(sh), &shv)) { sfail(c, SD_E_SCHEMA, obj, "missing 'shape'"); return false; }
    int shape = 0;
    for (int k = 1; names[k]; k++) if (strcmp(names[k], sh) == 0) shape = k;
    if (!shape) { sfail(c, SD_E_SCHEMA, shv, "unknown shape"); return false; }
    if (!keys_ok(c, obj, keys[shape])) return false;
    if (c->nseg >= SD_STIM_SEGMENTS) { sfail(c, SD_E_LIMIT, obj, "more than 256 segments"); return false; }
    uint32_t at = salloc(c, sizeof(st_seg_t));
    if (!at) return false;
    uint16_t my = c->nseg++;
    c->segoff[my] = (uint16_t)at;
    st_seg_t s;
    memset(&s, 0, sizeof(s));
    s.shape = (uint8_t)shape;
    s.span = 1;
    const double BIG = 1e12;
    bool ok = true;
    switch (shape) {
    case SH_HOLD:
        ok = num_field(c, obj, "value", true, -BIG, BIG, &s.a) && num_field(c, obj, "duration_s", true, 0, BIG, &s.dur);
        break;
    case SH_STEP:
        ok = num_field(c, obj, "value", true, -BIG, BIG, &s.a);
        s.dur = 0;
        break;
    case SH_RAMP:
        s.has_start = num_field(c, obj, "start", false, -BIG, BIG, &s.a);
        ok = !c->failed && num_field(c, obj, "end", true, -BIG, BIG, &s.b) && num_field(c, obj, "duration_s", true, 0, BIG, &s.dur);
        break;
    case SH_SINE:
        ok = num_field(c, obj, "offset", true, -BIG, BIG, &s.a) && num_field(c, obj, "amplitude", true, -BIG, BIG, &s.b) &&
             num_field(c, obj, "period_s", true, 1e-6, BIG, &s.c) && num_field(c, obj, "duration_s", true, 0, BIG, &s.dur);
        if (ok) { s.d = 0; (void)num_field(c, obj, "phase_deg", false, -1e6, 1e6, &s.d); ok = !c->failed; }
        break;
    case SH_SAW: case SH_PULSE:
        ok = num_field(c, obj, "low", true, -BIG, BIG, &s.a) && num_field(c, obj, "high", true, -BIG, BIG, &s.b) &&
             num_field(c, obj, "period_s", true, 1e-6, BIG, &s.c) && num_field(c, obj, "duration_s", true, 0, BIG, &s.dur);
        if (ok && shape == SH_PULSE) ok = num_field(c, obj, "duty", true, 0, 1, &s.d);
        break;
    case SH_NOISE: {
        s.has_start = num_field(c, obj, "mean", false, -BIG, BIG, &s.a);
        ok = !c->failed && num_field(c, obj, "sigma", true, 0, BIG, &s.b) && num_field(c, obj, "duration_s", true, 0, BIG, &s.dur);
        double seed = 0;
        if (ok) { (void)num_field(c, obj, "seed", false, -9e15, 9e15, &seed); ok = !c->failed; }
        s.seed = (uint64_t)(int64_t)seed;
        break;
    }
    case SH_DATA: {
        uint32_t v;
        if (sdj_find(&c->j, obj, "file", &v)) { sfail(c, SD_E_SCHEMA, v, "file: the pod takes inline points (tools/yaml2json.py inlines the CSV)"); return false; }
        char ip[16];
        uint32_t iv;
        if (sd_stim_word_field(&c->j, obj, "interpolate", ip, sizeof(ip), &iv)) {
            if (strcmp(ip, "step") == 0) s.interp_step = 1;
            else if (strcmp(ip, "linear") != 0) { sfail(c, SD_E_SCHEMA, iv, "interpolate: linear or step"); return false; }
        } else if (sdj_find(&c->j, obj, "interpolate", &iv)) { sfail(c, SD_E_SCHEMA, iv, "interpolate: linear or step"); return false; }
        if (!sdj_find(&c->j, obj, "points", &v) || sdj_type(&c->j, v) != '[') { sfail(c, SD_E_SCHEMA, obj, "data needs 'points': [[t, value], ...]"); return false; }
        uint32_t n = sdj_count(&c->j, v);
        if (n == 0 || n > STIM_POINTS_MAX) { sfail(c, SD_E_LIMIT, v, "1 to 1024 points"); return false; }
        uint32_t pts = salloc(c, 16u * n);
        if (!pts) return false;
        uint32_t it = v, pv, k = 0;
        double last_t = -1e300;
        while (sdj_arr_next(&c->j, &it, &pv)) {
            uint32_t pi = pv, a, b;
            double tv, vv;
            if (sdj_type(&c->j, pv) != '[' || sdj_count(&c->j, pv) != 2 || !sdj_arr_next(&c->j, &pi, &a) ||
                !sdj_arr_next(&c->j, &pi, &b) || !sdj_num(&c->j, a, &tv) || !sdj_num(&c->j, b, &vv)) {
                sfail(c, SD_E_SCHEMA, pv, "a point is [seconds, value]"); return false;
            }
            if (tv < 0 || tv > BIG || tv < last_t || !(vv >= -BIG && vv <= BIG)) { sfail(c, SD_E_SCHEMA, pv, "point times start at 0 or later and never go back"); return false; }
            last_t = tv;
            memcpy(c->p + pts + 16u * k, &tv, 8);
            memcpy(c->p + pts + 16u * k + 8u, &vv, 8);
            k++;
        }
        s.points = (uint16_t)pts;
        s.npoints = (uint16_t)n;
        s.dur = last_t;
        break;
    }
    case SH_REPEAT: {
        double cnt;
        uint32_t v;
        if (depth >= (int)SD_STIM_DEPTH) { sfail(c, SD_E_LIMIT, obj, "repeats nested more than 4 deep"); return false; }
        if (!num_field(c, obj, "count", true, 1, 1e6, &cnt)) return false;
        if (cnt != floor(cnt)) { sfail(c, SD_E_SCHEMA, obj, "count: a whole number"); return false; }
        if (!sdj_find(&c->j, obj, "segments", &v)) { sfail(c, SD_E_SCHEMA, obj, "repeat needs 'segments'"); return false; }
        s.count = (uint32_t)cnt;
        double bd;
        uint16_t items;
        int span = compile_segs(c, v, depth + 1, &bd, &items);
        if (span < 0) return false;
        s.span = (uint16_t)(1 + span);
        s.items = items;
        s.body_dur = bd;
        s.dur = bd * cnt;
        break;
    }
    default: break;
    }
    if (!ok || c->failed) { if (!c->failed) sfail(c, SD_E_SCHEMA, obj, "bad segment"); return false; }
    memcpy(c->p + at, &s, sizeof(s));
    *dur = s.dur;
    return true;
}

/* Returns the records the list used, -1 on failure. */
static int compile_segs(st_cc_t *c, uint32_t arr, int depth, double *dur_out, uint16_t *items_out) {
    if (sdj_type(&c->j, arr) != '[') { sfail(c, SD_E_SCHEMA, arr, "expected a list of segments"); return -1; }
    uint16_t start = c->nseg;
    uint32_t it = arr, v;
    double total = 0;
    uint16_t items = 0;
    while (sdj_arr_next(&c->j, &it, &v)) {
        double d;
        if (!compile_seg(c, v, depth, &d)) return -1;
        total += d;
        items++;
    }
    if (!items) { sfail(c, SD_E_SCHEMA, arr, "empty segment list"); return -1; }
    *dur_out = total;
    *items_out = items;
    return c->nseg - start;
}

int sd_stim_compile(const char *json, size_t json_len, void *prog, size_t prog_cap, size_t *prog_len, sd_err_t *err) {
    sd_err_t dummy;
    if (!err) err = &dummy;
    memset(err, 0, sizeof(*err));
    err->expr_off = -1;
    if (prog_len) *prog_len = 0;
    if (!json || !prog || ((uintptr_t)prog & 7u)) { err->code = SD_E_ARG; return SD_E_ARG; }
    const char *why = NULL;
    uint32_t off = 0;
    int rc = sdj_validate(json, json_len, &off, &why);
    if (rc) {
        err->code = rc;
        err->json_off = off;
        size_t l = strlen(why);
        memcpy(err->msg, why, l < sizeof(err->msg) - 1 ? l : sizeof(err->msg) - 1);
        return rc;
    }
    st_cc_t cc;
    memset(&cc, 0, sizeof(cc));
    cc.j.s = json;
    cc.j.n = (uint32_t)json_len;
    cc.p = (uint8_t *)prog;
    cc.cap = (uint32_t)(prog_cap < SD_STIM_MAX ? prog_cap : SD_STIM_MAX);
    cc.err = err;
    st_cc_t *c = &cc;
    c->root = sdj_ws(&c->j, 0);
    static const char *const keys[] = { "format", "kind", "name", "label", "description", "repeat", "rate_hz", "signals", "faults", NULL };
    uint32_t v, hdr_at = 0;
    st_hdr_t h;
    memset(&h, 0, sizeof(h));
    if (!keys_ok(c, c->root, keys)) goto out;
    {
        double f;
        char k[16];
        uint32_t kv;
        if (!num_field(c, c->root, "format", true, 1, 1, &f)) { if (!c->failed) sfail(c, SD_E_SCHEMA, c->root, "format: 1"); goto out; }
        if (!sd_stim_word_field(&c->j, c->root, "kind", k, sizeof(k), &kv) || strcmp(k, "stimulus") != 0) { sfail(c, SD_E_SCHEMA, c->root, "kind: stimulus"); goto out; }
    }
    hdr_at = salloc(c, sizeof(st_hdr_t));   /* at 0 */
    if (c->failed) goto out;
    (void)hdr_at;
    h.magic = STP_MAGIC;
    h.version = 1;
    h.rate_hz = 50;
    if (sdj_find(&c->j, c->root, "rate_hz", &v)) { if (!num_field(c, c->root, "rate_hz", true, 1, 100, &h.rate_hz)) goto out; }
    if (sdj_find(&c->j, c->root, "repeat", &v)) {
        char t = sdj_type(&c->j, v);
        if (t != 't' && t != 'f') { sfail(c, SD_E_SCHEMA, v, "repeat: true or false"); goto out; }
        h.repeat = t == 't';
    }
    if (sdj_find(&c->j, c->root, "signals", &v)) {
        if (sdj_type(&c->j, v) != '{') { sfail(c, SD_E_SCHEMA, v, "signals: { name: [segments] }"); goto out; }
        uint32_t n = sdj_count(&c->j, v);
        if (n > SD_STIM_SIGNALS) { sfail(c, SD_E_LIMIT, v, "more than 16 signals"); goto out; }
        uint32_t tab = salloc(c, n * sizeof(st_sig_t));
        if (!tab && n) goto out;
        h.signals = (uint16_t)tab;
        h.n_signals = (uint8_t)n;
        /* names first (the segment records follow contiguously after) */
        uint32_t it = v, k, sv, q = 0;
        st_sig_t sig[SD_STIM_SIGNALS];
        memset(sig, 0, sizeof(sig));
        while (sdj_obj_next(&c->j, &it, &k, &sv)) {
            char nb[72];
            size_t nl;
            if (!sdj_str(&c->j, k, nb, sizeof(nb), &nl)) { sfail(c, SD_E_SCHEMA, k, "signal name too long"); goto out; }
            const char *dot = memchr(nb, '.', nl);
            bool ok = dot ? (sd_stim_name_ok(nb, (size_t)(dot - nb)) && sd_stim_name_ok(dot + 1, nl - (size_t)(dot - nb) - 1)) : sd_stim_name_ok(nb, nl);
            if (!ok) { sfail(c, SD_E_SCHEMA, k, "a signal is 'param' or 'instance.param'"); goto out; }
            for (uint32_t r = 0; r < q; r++) {
                uint8_t ol = c->p[sig[r].name];
                if (ol == nl && memcmp(c->p + sig[r].name + 1, nb, nl) == 0) { sfail(c, SD_E_NAME, k, "duplicate signal"); goto out; }
            }
            uint32_t at = c->len;
            if (at + 1 + nl > c->cap) { sfail(c, SD_E_LIMIT, k, "compiled stimulus larger than 8 KB"); goto out; }
            c->p[at] = (uint8_t)nl;
            memcpy(c->p + at + 1, nb, nl);
            c->len += 1u + (uint32_t)nl;
            sig[q].name = (uint16_t)at;
            q++;
        }
        it = v;
        q = 0;
        while (sdj_obj_next(&c->j, &it, &k, &sv)) {
            sig[q].first = c->nseg;
            if (compile_segs(c, sv, 0, &sig[q].dur, &sig[q].items) < 0) goto out;
            if (sig[q].dur > h.duration) h.duration = sig[q].dur;
            q++;
        }
        memcpy(c->p + tab, sig, n * sizeof(st_sig_t));
        h.n_segs = c->nseg;
    }
    if (sdj_find(&c->j, c->root, "faults", &v)) {
        if (sdj_type(&c->j, v) != '[') { sfail(c, SD_E_SCHEMA, v, "faults: a list"); goto out; }
        uint32_t n = sdj_count(&c->j, v);
        if (n > SD_STIM_FAULTS) { sfail(c, SD_E_LIMIT, v, "more than 32 faults"); goto out; }
        uint32_t tab = salloc(c, n * sizeof(sd_fault_t));
        if (!tab && n) goto out;
        h.faults = (uint16_t)tab;
        h.n_faults = (uint8_t)n;
        uint32_t it = v, fv, q = 0;
        while (sdj_arr_next(&c->j, &it, &fv)) {
            sd_fault_t f;
            uint32_t bad;
            const char *w = NULL;
            int r = sd_stim_parse_fault(&c->j, fv, &f, &bad, &w);
            if (r) { sfail(c, r, bad, w); goto out; }
            memcpy(c->p + tab + q * sizeof(sd_fault_t), &f, sizeof(f));
            q++;
        }
    }
    /* where each segment record is (data points sit between them) */
    if (c->nseg) {
        uint32_t idx = salloc(c, 2u * c->nseg);
        if (!idx) goto out;
        memcpy(c->p + idx, c->segoff, 2u * c->nseg);
        h.segs = (uint16_t)idx;
    }
    c->len = (c->len + 7u) & ~7u;
    h.size = c->len;
    memcpy(c->p, &h, sizeof(h));
    if (prog_len) *prog_len = c->len;
    return SD_OK;
out:
    if (!err->code) err->code = SD_E_SCHEMA;
    sdj_path_at(&c->j, c->root, err->json_off, err->path, sizeof(err->path));
    return err->code;
}

