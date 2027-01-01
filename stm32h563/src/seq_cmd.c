/* ============================================================================
 * seq_cmd.c — see seq_cmd.h.
 * ========================================================================== */
#include "seq_cmd.h"
#include "seq_tl.h"
#include "b64url.h"
#include "seq_clock.h"   /* SEQ_PATH_TEXT */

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
    char       hash[17];          /* prog's: its table hash and the CRC-32 of its bytes, hex (run's prog_hash) */
    uint32_t   next_id;
    uint32_t   result_id;         /* the run whose result is kept */
    char       wiring[512];
    const seq_ports_t *ports;
    volatile bool abort;
    volatile bool live;           /* a run (sync or async) is between prepare and its end: the link flags count */
    volatile bool lost;           /* its connection closed */
    volatile uint32_t seen;       /* commands received on it */
} s;

static void src_drop(void)
{
    if (s.src && s.ports) s.ports->release(s.src);
    s.src = NULL; s.src_total = s.src_got = 0;
}

static void run_drop(void)
{
    if (s.have_run) seq_run_free(&s.run);
    s.have_run = false; s.active = false; s.live = false;
}

bool seq_cmd_running(void) { return s.active; }
uint32_t seq_cmd_live_run(void) { return s.live ? s.run.run_id : 0; }

/* ---- hooks of the run ---- */
static void h_exec(void *c, const char *json, char *reply, size_t cap) { (void)c; s.ports->exec(s.conn, json, reply, cap); }
static bool h_gate(void *c, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ (void)c; return s.ports->gate(s.conn, verb, json, code, cc, why, wc); }
SEQ_PATH_TEXT static uint32_t h_ticks(void *c) { (void)c; return s.ports->ticks(); }
/* The executor also yields while waiting for the capture's post window.
   Stay out of setup, calibration, safe state, pending writes and cleanup. */
static bool bus_free(void)
{
    const seq_run_t *r = &s.run;
    return r->async < 0 && !r->aborted &&
           (r->phase == SEQ_PH_BODY ||
            (r->phase == SEQ_PH_FINALLY && r->next >= r->pend && r->cap.state == SEQ_CAPS_STARTED));
}
static bool poll_power(void)
{
    return s.run.cap.power && bus_free() && s.ports->power_poll();
}

static void h_idle(void *c)
{
    (void)c;
    /* A sync pump yielded a whole worker tick. Substitute one bounded read for
       the delay, never add it to the delay. No sampling during clock calibration. */
    if (s.ports->supply_poll && bus_free() && s.ports->supply_poll()) return;   /* the heat limit first: it is rare */
    if (!poll_power()) s.ports->idle();
}

static void end_power(void)
{
    if (s.run.cap.power)
        s.ports->power_end(s.ports->epoch_us() + s.run.t0b / (SEQ_TICKS_PER_S / 1000000u));
}
SEQ_PATH_TEXT static bool h_aborted(void *c) { (void)c; return s.abort; }
static void h_before_body(void *c) { (void)c; if (s.ports->before_body) s.ports->before_body(); }
static void h_warm(void *c) { (void)c; s.ports->warm(); }
SEQ_PATH_TEXT static int h_link(void *c, uint32_t *seen) { (void)c; *seen = s.seen; return s.lost ? 1 : 0; }
static void h_sleep_until(void *c, uint32_t at) { (void)c; s.ports->sleep_until(at); }
/* A sync run's own connection waits for the run's reply (nothing of it is answered before); an async run's client polls
   its status on it (bench 9: busy_kind 14, every ping behind the polls) */
static int h_serve(void *c)
{
    (void)c;
    if (!s.live) return 2;
    const int rc = s.ports->serve(s.active ? -1 : s.conn);
    if ((rc & 3) == 1 && s.ports->serve_parts) {   /* the slowest answer's parts */
        uint32_t p[3];
        s.ports->serve_parts(p);
        uint32_t *q = s.run.y_parts;
        if (p[0] + p[1] + p[2] > q[0] + q[1] + q[2]) memcpy(q, p, sizeof(p));
    }
    if ((rc & 3) == 2 && s.ports->busy_head) {
        const char *hd = s.ports->busy_head();
        if (hd && hd[0]) snprintf(s.run.y_head, sizeof(s.run.y_head), "%s", hd);
    }
    return rc;
}
static size_t h_head_len(void *c) { (void)c; return s.ports->head_len(); }
#ifdef SEQ_CMD_TEST
int (*seq_cmd_serve_hook(void))(void *) { return h_serve; }
#endif
SEQ_PATH_TEXT static uint32_t h_misses(void *c, bool clear) { (void)c; return s.ports->misses(clear); }

void seq_link_lost(int conn) { if (s.live && s.conn == conn) s.lost = true; }
void seq_link_seen(int conn) { if (s.live && s.conn == conn) s.seen++; }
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

/* The program's identity: the built-in table it was built for and a CRC-32 of its bytes. A run that names it runs
   only that program (another client may have compiled another one meanwhile). */
static void prog_hash(const uint8_t *p, size_t n, char out[17])
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    snprintf(out, 17, "%08lx%08lx", (unsigned long)sq_hash(p), (unsigned long)~c);
}

/* One chunk of source into s.src: its 2.4 KB of buffers in a frame of its own, gone before the compiler (deep on the
   worker's stack) runs. NULL, or what is wrong. */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static const char *take_chunk(const char *json, uint32_t off, uint32_t total)
{
    char b64[CHUNK_B64_MAX + 4];
    const int fit = bp_json_get_fit(json, "data_b64", b64, sizeof(b64));
    if (fit == 0) return "data_b64 required";
    if (fit < 0) return "data_b64 too long: at most 1240 characters per chunk";
    uint8_t raw[CHUNK_B64_MAX];
    size_t n = 0;
    if (seq_b64_decode(b64, strlen(b64), raw, sizeof(raw), &n) != 0) return "data_b64 is not base64";
    if (off == 0) {
        src_drop();
        s.src = s.ports->alloc(total + 1u);
        if (!s.src) return "out of memory";
        s.src_total = total;
    } else if (!s.src || off != s.src_got || total != s.src_total) {
        return "chunks must arrive in order, starting at offset 0, with the same total";
    }
    if (s.src_got + n > s.src_total) return "more data than total";
    memcpy(s.src + s.src_got, raw, n);
    s.src_got += (uint32_t)n;
    return NULL;
}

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
    const char *why = take_chunk(json, off, total);
    if (why) return bad(f, why);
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
    if (rc >= SEQ_PORT_NO_BLOB) { s.ports->release(out); f->kind = rc == SEQ_PORT_BUSY ? SEQ_X_BUS : SEQ_X_BLOB; snprintf(f->msg, sizeof(f->msg), "%s", err.msg); return -1; }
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
    char h[17];
    prog_hash(out, plen, h);
    bp_emit(e, "],\"prog_hash\":\"%s\"", h);
    end_ok(e);
    if (dry) { s.ports->release(out); return 0; }
    if (s.prog) s.ports->release(s.prog);
    s.prog = out; s.prog_len = plen;
    memcpy(s.hash, h, sizeof(h));
    run_drop();
    return 0;
}

/* ---- run ---- */

static int tl_call(int op, const char *json, bp_emit_t *e, seq_fail_t *f);

/* A slice of the result JSON text: offset and total are byte offsets into that text. */
static void emit_chunk(bp_emit_t *e, uint32_t off)
{
    const seq_run_t *r = &s.run;
    const uint32_t total = r->result_len;
    uint32_t n = off < total ? total - off : 0;
    if (n > RESULT_CHUNK) {   /* the cut on a character's start: a UTF-8 character split over two replies is not JSON text */
        n = RESULT_CHUNK;
        while (n > RESULT_CHUNK - 4u && ((uint8_t)r->result[off + n] & 0xC0u) == 0x80u) n--;
    }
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
    {   /* prog_hash: the program the client compiled, else seq_no_program (it compiles again) */
        char h[24];
        const int hf = bp_json_get_fit(json, "prog_hash", h, sizeof(h));
        if (hf < 0 || (hf > 0 && strcmp(h, s.hash) != 0)) { f->kind = SEQ_X_NO_PROGRAM; return -1; }
    }
    run_drop();
    seq_opts_t o;   /* prepare parses the request's options (seq_prep.c: in the seqp image on the pod) */
    memset(&o, 0, sizeof(o));
    o.run_json = json;
    o.wiring = s.wiring;
    o.wiring_cap = sizeof(s.wiring);
    s.wiring[0] = '\0';
    if (s.ports->clock_acquire && !s.ports->clock_acquire()) { f->kind = SEQ_X_BUSY; return -1; }
    s.conn = conn;
    s.abort = false;
    s.lost = false;
    s.seen = 0;
    const seq_ports_t *p = s.ports;
    const seq_hooks_t h = { .exec = h_exec, .gate = h_gate, .ticks = h_ticks, .us = p->us, .idle = h_idle, .aborted = h_aborted, .wire = h_wire,
                            .alloc = h_alloc, .release = h_release, .result = h_result, .before_body = h_before_body, .warm = p->warm ? h_warm : NULL,
                            .split_prep = p->split_prep, .split_session = p->split_session, .link_bit_ns = p->link_bit_ns,
                            .mask = p->mask, .unmask = p->unmask, .split_exec = p->split_exec, .split_post = p->split_post,
                            .split_poll = p->split_poll, .split_pre = p->split_pre, .cap_facts = p->cap_facts, .cap = p->cap,
                            .hard_avail = p->hard_avail, .hard_arm = p->hard_arm, .hard_fire = p->hard_fire, .hard_wait = p->hard_wait,
                            .hard_status = p->hard_status, .hard_edge = p->hard_edge, .wait_pin = p->wait_pin, .uart = p->uart, .can = p->can,
                            .fs_edge_avail = p->fs_edge_avail, .fs_edge_hit = p->fs_edge_hit,
                            .sensor_param = p->sensor_param, .sensor_tick = p->sensor_tick, .sensor_cost = p->sensor_cost,
                            .dac_plan = p->dac_plan, .dac_code = p->dac_code, .dac_load = p->dac_load,
                            .link = h_link, .sleep_until = p->sleep_until ? h_sleep_until : NULL,
                            .serve = p->serve ? h_serve : NULL, .head_len = p->head_len ? h_head_len : NULL,
                            .misses = p->misses ? h_misses : NULL };
    seq_err_t err;
    const int prc = s.ports->prepare(&s.run, &h, s.prog, s.prog_len, NULL, &o, &err);
    if (prc != 0) {
        s.wiring[0] = '\0';
        if (s.ports->clock_release) s.ports->clock_release();
        if (prc >= SEQ_PORT_NO_BLOB) { f->kind = prc == SEQ_PORT_BUSY ? SEQ_X_BUS : SEQ_X_BLOB; snprintf(f->msg, sizeof(f->msg), "%s", err.msg); return -1; }
        if (prc == SEQ_E_OPTS) { f->kind = SEQ_X_BAD; snprintf(f->msg, sizeof(f->msg), "%s", err.msg); return -1; }
        f->kind = SEQ_X_ERR; f->err = err;
        return -1;
    }
    s.have_run = true;
    s.live = true;
    s.run.run_id = ++s.next_id;
    s.result_id = s.run.run_id;
    const bool async = bp_json_flag(json, "async");
    char tb[128];
    tb[0] = '\0';
    char tv[2];
    if (bp_json_get(json, "timeline", tv, sizeof(tv)) && tv[0] != 'n') {   /* a top-level timeline (not null): its ring (the seqt image, loaded here before t0) */
        bp_emit_t te;
        bp_emit_init(&te, tb, sizeof(tb));
        if (tl_call(SEQ_TL_OP_OPEN, json, &te, f) != 0) {
            run_drop();
            if (p->clock_release) p->clock_release();
            return -1;
        }
    }
    if (s.run.cap.power) {
        /* Setup can allocate or wait for the bus. Do it before any step runs. */
        if (!p->power_start || !p->power_poll || !p->power_end || !p->epoch_us || s.run.tl ||
            p->power_start(s.run.cap.power, s.run.run_id, f->msg, sizeof(f->msg))) {
            run_drop();
            if (p->clock_release) p->clock_release();
            f->kind = SEQ_X_BAD;
            if (!f->msg[0]) snprintf(f->msg, sizeof(f->msg), "power capture unavailable for this run");
            return -1;
        }
    }
    begin_ok(e);
    if (async) {
        s.active = true;
        s.run.bg = true;
        bp_emit(e, "\"started\":true,\"run_id\":%lu,\"status\":\"running\"", (unsigned long)s.run.run_id);
        bp_emit_raw(e, tb);
        end_ok(e);
        return 0;
    }
    seq_run_sync(&s.run);
    end_power();
    s.live = false;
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
    bp_emit(e, "\"program\":%s,\"running\":%s,\"done\":%s", s.prog ? "true" : "false", s.live ? "true" : "false",   /* live: a sync run too */
            s.have_run && !s.live ? "true" : "false");
    if (s.have_run) {
        const uint64_t el = s.live ? (uint64_t)0 : s.run.total_ticks;
        bp_emit(e, ",\"run_id\":%lu,\"steps\":%u,\"step\":%u,\"status\":\"%s\",\"elapsed_us\":%lu", (unsigned long)s.run.run_id, s.run.nsteps,
                s.run.next, s.live ? "running" : seq_run_status(&s.run), (unsigned long)(el / (SEQ_TICKS_PER_S / 1000000ull)));   /* newlib-nano has no %llu; runs stop at 600 s */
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
    if (!s.have_run || s.live || id != s.run.run_id || !s.run.result) { f->kind = SEQ_X_GONE; f->run_id = id; return -1; }
    begin_ok(e);
    bp_emit(e, "\"run_id\":%lu,\"status\":\"%s\",", (unsigned long)id, seq_run_status(&s.run));
    emit_chunk(e, off);
    end_ok(e);
    return 0;
}

static int op_abort(const char *json, bp_emit_t *e, seq_fail_t *f)
{
    uint32_t id = 0;
    bool p;
    if (!get_u32(json, "run_id", &id, &p)) return bad(f, "run_id must be a number");
    if (p && id != seq_cmd_live_run()) {   /* another run's (an ended one): this one goes on */
        begin_ok(e);
        bp_emit_raw(e, "\"aborted\":false");
        end_ok(e);
        return 0;
    }
    const bool was = s.live;
    s.abort = true;
    begin_ok(e);
    bp_emit(e, "\"aborted\":%s", was ? "true" : "false");
    end_ok(e);
    return 0;
}

/* ---- timelines (seq_tl.h): clock, tl_push, tl_poll, tl_close ---- */

/* A timeline op in the seqt image (seq_tl_op; op SEQ_TL_OP_NAMED: tl_push, tl_poll or tl_close by the json's op),
   its refusal into f. */
static int tl_call(int op, const char *json, bp_emit_t *e, seq_fail_t *f)
{
    seq_tl_args_t a;
    memset(&a, 0, sizeof(a));
    a.r = &s.run; a.op = op; a.json = json; a.e = e;
    a.now_us = s.ports->now_us ? s.ports->now_us() : 0u;
    a.epoch_us = s.ports->epoch_us ? s.ports->epoch_us() : 0u;
    a.heap_free = s.ports->heap_free ? s.ports->heap_free() : 0u;
    a.fail = f;   /* the op writes its refusal there (seq_tl.c) */
    if (!s.ports->tl) return bad(f, "this firmware has no timelines");
    const int rc = s.ports->tl(&a);
    if (rc == 0) {
        if (a.rc == 1) s.abort = true;   /* tl_close without drain: the queue is dropped, then finally */
        return 0;
    }
    if (rc >= SEQ_PORT_NO_BLOB) { f->kind = rc == SEQ_PORT_BUSY ? SEQ_X_BUS : SEQ_X_BLOB; snprintf(f->msg, sizeof(f->msg), "%s", a.msg); snprintf(f->err.msg, sizeof(f->err.msg), "%s", a.msg); }
    return -1;
}

static int op_tl(const char *json, bool clock, bp_emit_t *e, seq_fail_t *f)
{
    uint32_t id = 0;
    bool p;
    begin_ok(e);
    if (clock) {   /* the uptime clock (the host's clock samples): any time, between a run's steps too */
        const uint64_t us = s.ports->now_us ? s.ports->now_us() : 0u;
        const unsigned long hi = (unsigned long)(us / 1000000u), lo = (unsigned long)(us % 1000000u);   /* no %llu */
        if (hi) bp_emit(e, "\"now_us\":%lu%06lu", hi, lo);
        else bp_emit(e, "\"now_us\":%lu", lo);
        bp_emit(e, ",\"run_id\":%lu", (unsigned long)seq_cmd_live_run());
    } else {
        if (!get_u32(json, "run_id", &id, &p) || !p) return bad(f, "run_id required");
        if (!s.have_run || id != s.run.run_id || !s.run.tl) { f->kind = SEQ_X_NO_PROGRAM; return -1; }
        if (tl_call(SEQ_TL_OP_NAMED, json, e, f) != 0) return -1;
    }
    end_ok(e);
    return 0;
}

int seq_cmd(const seq_ports_t *ports, int conn, const char *json, bp_emit_t *e, seq_fail_t *fail)
{
    memset(fail, 0, sizeof(*fail));
    s.ports = ports;
    char op[16];
    if (!bp_json_get(json, "op", op, sizeof(op))) return bad(fail, "op required: compile, run, status, result, abort, clock or tl_*");
    if (!strcmp(op, "compile")) return op_compile(json, e, fail);
    if (!strcmp(op, "run")) return op_run(conn, json, e, fail);
    if (!strcmp(op, "status")) return op_status(e);
    if (!strcmp(op, "result")) return op_result(json, e, fail);
    if (!strcmp(op, "abort")) return op_abort(json, e, fail);
    if (!strcmp(op, "clock") || !strncmp(op, "tl_", 3)) return op_tl(json, op[0] == 'c', e, fail);
    return bad(fail, "op must be compile, run, status, result, abort, clock, tl_push, tl_poll or tl_close");
}

void seq_cmd_abort_live(void) { if (s.live) s.abort = true; }

bool seq_cmd_poll(const seq_ports_t *ports)
{
    if (!s.active) return false;
    s.ports = ports;
    if (seq_pump(&s.run) != SEQ_PUMP_DONE) return poll_power();
    end_power();
    s.active = false;
    s.live = false;
    if (ports->clock_release) ports->clock_release();
    return false;
}

void seq_cmd_conn_closed(int conn)
{
    if (s.active && s.conn == conn) s.lost = true;   /* the run trips (link: safe_state, then finally) */
}

void seq_cmd_reset(const seq_ports_t *ports)
{
    s.ports = ports;
    if (s.active) end_power();
    src_drop();
    run_drop();
    if (s.prog) ports->release(s.prog);
    s.prog = NULL; s.prog_len = 0;
    s.abort = false;
}
