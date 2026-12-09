/* ============================================================================
 * seq_cmd.c — see seq_cmd.h.
 * ========================================================================== */
#include "seq_cmd.h"
#include "b64url.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHUNK_B64_MAX   1240u
#define RESULT_CHUNK    600u      /* bytes of result JSON text per reply (escaping can double it) */

static struct {
    char      *src;               /* the source being uploaded */
    uint32_t   src_total, src_got;
    uint8_t   *prog;              /* the last accepted program */
    size_t     prog_len;
    seq_run_t  run;
    bool       have_run;          /* run holds a prepared or finished run */
    bool       active;            /* an async run is in progress */
    int        conn;
    uint32_t   next_id;
    uint32_t   result_id;         /* the run whose result is kept */
    char       wiring[512];
    const seq_ports_t *ports;
    volatile bool abort;
} s;

static void src_drop(void)
{
    if (s.src && s.ports) s.ports->release(s.src);
    s.src = NULL; s.src_total = s.src_got = 0;
}

static void run_drop(void)
{
    if (s.have_run) seq_run_free(&s.run);
    s.have_run = false; s.active = false;
}

bool seq_cmd_running(void) { return s.active; }

/* ---- hooks of the run ---- */
static void h_exec(void *c, const char *json, char *reply, size_t cap) { (void)c; s.ports->exec(s.conn, json, reply, cap); }
static bool h_gate(void *c, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ (void)c; return s.ports->gate(s.conn, verb, json, code, cc, why, wc); }
static uint32_t h_ticks(void *c) { (void)c; return s.ports->ticks(); }
static void h_idle(void *c) { (void)c; s.ports->idle(); }
static bool h_aborted(void *c) { (void)c; return s.abort; }
static void h_before_body(void *c) { (void)c; if (s.ports->before_body) s.ports->before_body(); }
static int h_wire(void *c, const char *name, char *out, size_t cap)
{
    (void)c;
    if (s.wiring[0] && bp_json_get(s.wiring, name, out, cap) && out[0]) return 0;
    return s.ports->wire ? s.ports->wire(name, out, cap) : -1;
}
static void *h_alloc(size_t n) { return s.ports->alloc(n); }
static void h_release(void *p) { if (p) s.ports->release(p); }
static size_t h_result(void *ctx, const seq_run_t *r, char *out, size_t cap) { (void)ctx; return s.ports->result(r, out, cap); }

static void begin_ok(bp_emit_t *e) { bp_emit_raw(e, "{\"status\":\"ok\",\"data\":{"); }
static void end_ok(bp_emit_t *e) { bp_emit_raw(e, "}}\n"); }

static bool get_u32(const char *json, const char *key, uint32_t *out, bool *present)
{
    char v[24];
    *present = bp_json_get(json, key, v, sizeof(v));
    if (!*present) return true;
    char *end = NULL;
    unsigned long x = strtoul(v, &end, 0);
    if (end == v || *end) return false;
    *out = (uint32_t)x;
    return true;
}

static int bad(seq_fail_t *f, const char *msg)
{
    f->kind = SEQ_X_BAD;
    snprintf(f->msg, sizeof(f->msg), "%s", msg);
    return -1;
}

/* ---- compile ---- */

static int op_compile(const char *json, bp_emit_t *e, seq_fail_t *f)
{
    if (s.active) { f->kind = SEQ_X_BUSY; return -1; }
    uint32_t off = 0, total = 0, lo = 0;
    bool p;
    if (!get_u32(json, "offset", &off, &p) || !p) return bad(f, "offset required (a byte offset)");
    if (!get_u32(json, "total", &total, &p) || !p) return bad(f, "total required (bytes of source)");
    if (!get_u32(json, "line_offset", &lo, &p)) return bad(f, "line_offset must be a number");
    if (total == 0 || total > SQ_SRC_MAX) {
        f->kind = SEQ_X_ERR;
        memset(&f->err, 0, sizeof(f->err));
        f->err.code = SEQ_E_TOO_MANY_STEPS; f->err.step = -1; f->err.line = 1;
        snprintf(f->err.msg, sizeof(f->err.msg), "the source is %s: at most %u bytes", total ? "too long" : "empty", (unsigned)SQ_SRC_MAX);
        snprintf(f->err.fix, sizeof(f->err.fix), "split the sequence into shorter ones");
        return -1;
    }
    char b64[CHUNK_B64_MAX + 4];
    int fit = bp_json_get_fit(json, "data_b64", b64, sizeof(b64));
    if (fit == 0) return bad(f, "data_b64 required");
    if (fit < 0) return bad(f, "data_b64 too long: at most 1240 characters per chunk");
    uint8_t raw[CHUNK_B64_MAX];
    size_t n = 0;
    if (seq_b64_decode(b64, strlen(b64), raw, sizeof(raw), &n) != 0) return bad(f, "data_b64 is not base64");
    if (off == 0) {
        src_drop();
        s.src = s.ports->alloc(total + 1u);
        if (!s.src) return bad(f, "out of memory");
        s.src_total = total;
    } else if (!s.src || off != s.src_got || total != s.src_total) {
        return bad(f, "chunks must arrive in order, starting at offset 0, with the same total");
    }
    if (s.src_got + n > s.src_total) return bad(f, "more data than total");
    memcpy(s.src + s.src_got, raw, n);
    s.src_got += (uint32_t)n;
    const bool dry = bp_json_flag(json, "dry_run");
    begin_ok(e);
    if (s.src_got < s.src_total) {
        bp_emit(e, "\"received\":%lu,\"compiled\":false", (unsigned long)s.src_got);
        end_ok(e);
        return 0;
    }
    s.src[s.src_total] = '\0';
    uint8_t *out = s.ports->alloc(SQ_PROG_MAX);
    if (!out) { src_drop(); return bad(f, "out of memory"); }
    size_t plen = 0;
    seq_err_t err;
    int rc = s.ports->compile(s.src, s.src_total, (int32_t)lo, out, SQ_PROG_MAX, &plen, &err);
    src_drop();
    if (rc == SEQ_PORT_NO_BLOB) { s.ports->release(out); f->kind = SEQ_X_BLOB; snprintf(f->msg, sizeof(f->msg), "%s", err.msg); return -1; }
    if (rc != 0) { s.ports->release(out); f->kind = SEQ_X_ERR; f->err = err; return -1; }
    bp_emit(e, "\"received\":%lu,\"compiled\":true,\"prog_bytes\":%u,\"steps\":%u,\"params\":[", (unsigned long)s.src_got, (unsigned)plen, sq_nsteps(out));
    {
        uint32_t o = SQ_HDR_SIZE;
        bool first = true;
        while (o + 4u <= plen) {
            const uint8_t *r = out + o;
            if (sq_u16(r) < 4u) break;
            if (r[2] == SQ_REC_PARAM) {
                bp_emit_raw(e, first ? "{\"name\":" : ",{\"name\":");
                bp_emit_jstr(e, (const char *)out + sq_u16(r + 4) + 4);
                bp_emit(e, ",\"required\":%s}", sq_u16(r + 6) == SQ_NONE ? "true" : "false");
                first = false;
            }
            o += sq_u16(r);
        }
    }
    bp_emit_raw(e, "]");
    end_ok(e);
    if (dry) { s.ports->release(out); return 0; }
    if (s.prog) s.ports->release(s.prog);
    s.prog = out; s.prog_len = plen;
    run_drop();
    return 0;
}

/* ---- run ---- */

/* A slice of the result JSON text: offset and total are byte offsets into that text. */
static void emit_chunk(bp_emit_t *e, uint32_t off)
{
    const seq_run_t *r = &s.run;
    const uint32_t total = r->result_len;
    uint32_t n = off < total ? total - off : 0;
    if (n > RESULT_CHUNK) n = RESULT_CHUNK;
    char tmp[RESULT_CHUNK + 1];
    if (n) memcpy(tmp, r->result + off, n);
    tmp[n] = '\0';
    bp_emit(e, "\"total\":%lu,\"offset\":%lu,\"data\":", (unsigned long)total, (unsigned long)off);
    bp_emit_jstr(e, tmp);
}

static int op_run(int conn, const char *json, bp_emit_t *e, seq_fail_t *f)
{
    if (s.active) { f->kind = SEQ_X_BUSY; return -1; }
    if (!s.prog) { f->kind = SEQ_X_NO_PROGRAM; return -1; }
    run_drop();
    char args[512];
    const bool has_args = bp_json_object(json, "args", args, sizeof(args));
    /* Present but not copied means too large (or not an object): refuse, never fall back to the
       defaults (args) or the pod's profile (wiring), which could move other pins. */
    if (!has_args && strstr(json, "\"args\":")) return bad(f, "args must be an object of at most 511 bytes");
    s.wiring[0] = '\0';
    if (!bp_json_object(json, "wiring", s.wiring, sizeof(s.wiring)) && strstr(json, "\"wiring\":"))
        return bad(f, "wiring must be an object of at most 511 bytes: send only the names the sequence uses");
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    char capture[SEQ_CAP_OPT_MAX];
    {
        char v[24];
        if (bp_json_get_fit(json, "trigger_out", o.trigger_out, sizeof(o.trigger_out)) < 0 ||
            bp_json_get_fit(json, "mark_steps", o.mark_steps, sizeof(o.mark_steps)) < 0) return bad(f, "trigger_out and mark_steps take a pin");
        if (!strcmp(o.trigger_out, "null")) o.trigger_out[0] = '\0';
        if (!strcmp(o.mark_steps, "null")) o.mark_steps[0] = '\0';
        if (bp_json_get(json, "require", v, sizeof(v)) && strcmp(v, "null")) {
            if (!strcmp(v, "bounded")) o.require = SEQ_REQ_BOUNDED;
            else if (!strcmp(v, "hard")) o.require = SEQ_REQ_HARD;
            else if (strcmp(v, "best_effort")) return bad(f, "require must be \"bounded\" (or \"hard\", from phase 4)");
        }
        o.allow_overlap = bp_json_flag(json, "allow_overlap");
        {   /* start_on {"la": n, "edge": "rising"|"falling"|"edge"}, start_timeout_ms */
            char so[64];
            if (bp_json_object(json, "start_on", so, sizeof(so))) {
                if (bp_json_get_fit(so, "la", o.start_on, sizeof(o.start_on)) != 1) return bad(f, "start_on needs a pin: {\"la\": 6, \"edge\": \"rising\"}");
                char ev[12];
                if (!bp_json_get(so, "edge", ev, sizeof(ev)) || !strcmp(ev, "null")) snprintf(ev, sizeof(ev), "rising");   /* the default */
                if (!strcmp(ev, "rising")) o.start_edge = SEQ_EDGE_RISING;
                else if (!strcmp(ev, "falling")) o.start_edge = SEQ_EDGE_FALLING;
                else if (!strcmp(ev, "edge")) o.start_edge = SEQ_EDGE_EITHER;
                else return bad(f, "start_on's edge must be \"rising\", \"falling\" or \"edge\"");
            } else if (bp_json_get(json, "start_on", v, sizeof(v)) ? strcmp(v, "null") != 0 : strstr(json, "\"start_on\":") != NULL)
                return bad(f, "start_on must be an object: {\"la\": 6, \"edge\": \"rising\"}");
            if (bp_json_get(json, "start_timeout_ms", v, sizeof(v)) && strcmp(v, "null")) {
                const double ms = strtod(v, NULL);
                if (!(ms >= 1.0 && ms <= 600000.0)) return bad(f, "start_timeout_ms must be 1 to 600000");
                o.start_timeout_ms = (uint32_t)ms;
            }
        }
        if (bp_json_object(json, "capture", capture, sizeof(capture))) o.capture = capture;
        else {
            if (bp_json_get(json, "capture", v, sizeof(v)) ? strcmp(v, "null") != 0 : strstr(json, "\"capture\":") != NULL)
                return bad(f, "capture must be an object of at most 191 bytes");
        }
    }
    if (s.ports->clock_acquire && !s.ports->clock_acquire()) { f->kind = SEQ_X_BUSY; return -1; }
    s.conn = conn;
    s.abort = false;
    const seq_ports_t *p = s.ports;
    const seq_hooks_t h = { .exec = h_exec, .gate = h_gate, .ticks = h_ticks, .idle = h_idle, .aborted = h_aborted, .wire = h_wire,
                            .alloc = h_alloc, .release = h_release, .result = h_result, .before_body = h_before_body,
                            .split_prep = p->split_prep, .split_session = p->split_session, .link_bit_ns = p->link_bit_ns,
                            .mask = p->mask, .unmask = p->unmask, .split_exec = p->split_exec, .split_post = p->split_post,
                            .split_poll = p->split_poll, .split_pre = p->split_pre, .cap_facts = p->cap_facts, .cap = p->cap,
                            .hard_avail = p->hard_avail, .hard_arm = p->hard_arm, .hard_fire = p->hard_fire, .hard_wait = p->hard_wait,
                            .hard_status = p->hard_status, .hard_edge = p->hard_edge, .wait_pin = p->wait_pin };
    seq_err_t err;
    const int prc = s.ports->prepare(&s.run, &h, s.prog, s.prog_len, has_args ? args : NULL, &o, &err);
    if (prc != 0) {
        s.wiring[0] = '\0';
        if (s.ports->clock_release) s.ports->clock_release();
        if (prc == SEQ_PORT_NO_BLOB) { f->kind = SEQ_X_BLOB; snprintf(f->msg, sizeof(f->msg), "%s", err.msg); return -1; }
        f->kind = SEQ_X_ERR; f->err = err;
        return -1;
    }
    s.have_run = true;
    {
        char tv[24];
        double to = 60.0;
        if (bp_json_get(json, "timeout_s", tv, sizeof(tv))) to = strtod(tv, NULL);
        if (to <= 0.0 || to > 600.0) to = 60.0;
        s.run.timeout_ticks = (uint64_t)(to * (double)SEQ_TICKS_PER_S);
    }
    s.run.run_id = ++s.next_id;
    s.result_id = s.run.run_id;
    const bool async = bp_json_flag(json, "async");
    begin_ok(e);
    if (async) {
        s.active = true;
        bp_emit(e, "\"started\":true,\"run_id\":%lu,\"status\":\"running\"", (unsigned long)s.run.run_id);
        end_ok(e);
        return 0;
    }
    seq_run_sync(&s.run);
    if (s.ports->clock_release) s.ports->clock_release();
    bp_emit(e, "\"run_id\":%lu,\"status\":\"%s\",", (unsigned long)s.run.run_id, seq_run_status(&s.run));
    if (!s.run.result) { bp_emit_raw(e, "\"total\":0,\"offset\":0,\"data\":\"\""); }
    else emit_chunk(e, 0);
    end_ok(e);
    return 0;
}

static int op_status(bp_emit_t *e)
{
    begin_ok(e);
    bp_emit(e, "\"program\":%s,\"running\":%s,\"done\":%s", s.prog ? "true" : "false", s.active ? "true" : "false",
            s.have_run && !s.active ? "true" : "false");
    if (s.have_run) {
        const uint64_t el = s.active ? (uint64_t)0 : s.run.total_ticks;
        bp_emit(e, ",\"run_id\":%lu,\"steps\":%u,\"step\":%u,\"status\":\"%s\",\"elapsed_us\":%lu", (unsigned long)s.run.run_id, s.run.nsteps,
                s.run.next, s.active ? "running" : seq_run_status(&s.run), (unsigned long)(el / (SEQ_TICKS_PER_S / 1000000ull)));   /* newlib-nano has no %llu; runs stop at 600 s */
    }
    end_ok(e);
    return 0;
}

static int op_result(const char *json, bp_emit_t *e, seq_fail_t *f)
{
    uint32_t id = 0, off = 0;
    bool p;
    if (!get_u32(json, "run_id", &id, &p) || !p) return bad(f, "run_id required");
    if (!get_u32(json, "offset", &off, &p)) return bad(f, "offset must be a number");
    if (!s.have_run || s.active || id != s.run.run_id || !s.run.result) { f->kind = SEQ_X_GONE; f->run_id = id; return -1; }
    begin_ok(e);
    bp_emit(e, "\"run_id\":%lu,\"status\":\"%s\",", (unsigned long)id, seq_run_status(&s.run));
    emit_chunk(e, off);
    end_ok(e);
    return 0;
}

static int op_abort(bp_emit_t *e)
{
    const bool was = s.active;
    s.abort = true;
    begin_ok(e);
    bp_emit(e, "\"aborted\":%s", was ? "true" : "false");
    end_ok(e);
    return 0;
}

int seq_cmd(const seq_ports_t *ports, int conn, const char *json, bp_emit_t *e, seq_fail_t *fail)
{
    memset(fail, 0, sizeof(*fail));
    s.ports = ports;
    char op[16];
    if (!bp_json_get(json, "op", op, sizeof(op))) return bad(fail, "op required: compile, run, status, result or abort");
    if (!strcmp(op, "compile")) return op_compile(json, e, fail);
    if (!strcmp(op, "run")) return op_run(conn, json, e, fail);
    if (!strcmp(op, "status")) return op_status(e);
    if (!strcmp(op, "result")) return op_result(json, e, fail);
    if (!strcmp(op, "abort")) return op_abort(e);
    return bad(fail, "op must be compile, run, status, result or abort");
}

void seq_cmd_poll(const seq_ports_t *ports)
{
    if (!s.active) return;
    s.ports = ports;
    if (seq_pump(&s.run) == SEQ_PUMP_DONE) { s.active = false; if (ports->clock_release) ports->clock_release(); }
}

void seq_cmd_conn_closed(int conn)
{
    if (s.active && s.conn == conn) s.abort = true;
}

void seq_cmd_reset(const seq_ports_t *ports)
{
    s.ports = ports;
    src_drop();
    run_drop();
    if (s.prog) ports->release(s.prog);
    s.prog = NULL; s.prog_len = 0;
    s.abort = false;
}
