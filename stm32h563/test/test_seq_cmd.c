/*
 * test_seq_cmd.c — the `sequence` command end to end against fake ports: chunked compile, dry run,
 * run (sync and async), status, abort, result chunks, and every failure kind.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "seq_cmd.h"
#include "seq_tl.h"
#include "b64url.h"
#include "cmd_gate.h"
#include "bp_json.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static uint64_t g_clock;
static unsigned g_ncalls;
static int g_last_conn;
static bool g_no_blob, g_bus_busy;
static unsigned g_live;

static int p_compile(const char *src, size_t len, int32_t lo, uint8_t *out, size_t cap, size_t *ol, seq_err_t *err)
{
    static _Alignas(8) uint8_t work[SEQ_CC_WORK + 64];
    if (g_bus_busy) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "a capture is running"); return SEQ_PORT_BUSY; }
    if (g_no_blob) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "the xip_seq blob is missing"); return SEQ_PORT_NO_BLOB; }
    return seq_compile(work, sizeof(work), src, len, lo, out, cap, ol, err);
}
static void p_exec(int conn, const char *json, char *reply, size_t cap)
{
    (void)json; g_last_conn = conn; g_ncalls++; g_clock += 2500;
    snprintf(reply, cap, strstr(json, "adc_read") ? "{\"status\":\"ok\",\"data\":{\"mv\":1500}}\n" : "{\"status\":\"ok\"}\n");
}
static unsigned g_gates;
static bool p_gate(int conn, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ (void)conn; (void)json; g_gates++; if (!strcmp(verb, "dac_out")) { snprintf(code, cc, "BP0031"); snprintf(why, wc, "limits"); return false; } return true; }
static uint32_t p_ticks(void) { g_clock += 1000; return (uint32_t)g_clock; }
static int g_close_after, g_close_conn;   /* the net task's close, during a sync run's idle calls */
static void p_idle(void) { g_clock += SEQ_TICKS_PER_S / 1000; if (g_close_after > 0 && --g_close_after == 0) seq_link_lost(g_close_conn); }
static int p_wire(const char *n, char *o, size_t c) { if (!strcmp(n, "WAKE")) { snprintf(o, c, "3"); return 0; } return -1; }
static bool g_refuse_deep_pool;
static void *p_alloc(size_t n) {
    if (g_refuse_deep_pool && n >= 12288u) return NULL;
    void *p = calloc(1, n);
    if (p) g_live++;
    return p;
}
static void p_free(void *p) { if (p) g_live--; free(p); }
static size_t p_result(const seq_run_t *r, char *out, size_t cap) { return seq_result_json(r, out, cap); }
int (*seq_cmd_serve_hook(void))(void *);   /* seq_cmd.c, built with SEQ_CMD_TEST */
static unsigned g_serves; static int g_serve_skip = -1;
static int p_serve(int skip) { g_serves++; g_serve_skip = skip; return 0; }
/* timelines: the uptime clock is the fake tick count (the sequence clock's zero is 0 us) */
static uint64_t p_now_us(void) { return (uint32_t)g_clock / (uint32_t)(SEQ_TICKS_PER_S / 1000000u); }
static uint64_t p_epoch_us(void) { return 0; }
static uint32_t g_heap = 65536;
static uint32_t p_heap(void) { return g_heap; }
static int p_tl(seq_tl_args_t *a) { return seq_tl_op(a); }
static const seq_ports_t k_ports = { .compile = p_compile, .prepare = seq_prepare, .result = p_result, .exec = p_exec, .gate = p_gate, .ticks = p_ticks,
                                     .idle = p_idle, .serve = p_serve, .wire = p_wire, .alloc = p_alloc, .release = p_free,
                                     .now_us = p_now_us, .epoch_us = p_epoch_us, .heap_free = p_heap, .tl = p_tl };

static char g_reply[2048];
static seq_fail_t g_fail;

static int cmd(int conn, const char *json)
{
    bp_emit_t e;
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    return seq_cmd(&k_ports, conn, json, &e, &g_fail);
}

static void upload(const char *src, bool dry, int *rc)
{
    char json[2200], b64[1700];
    size_t n = strlen(src), off = 0;
    do {
        size_t k = n - off > 600 ? 600 : n - off;
        size_t el = b64url_encode((const uint8_t *)src + off, k, b64, sizeof(b64));
        b64[el] = '\0';
        snprintf(json, sizeof(json), "{\"cmd\":\"sequence\",\"op\":\"compile\",\"offset\":%zu,\"total\":%zu,\"data_b64\":\"%s\"%s}", off, n, b64,
                 dry ? ",\"dry_run\":true" : "");
        *rc = cmd(1, json);
        off += k;
    } while (off < n && *rc == 0);
}

static const char *k_src =
    "def f(bp, hold=1 * ms):\n"
    "    try:\n"
    "        bp.gpio(\"WAKE\").high()\n"
    "        sleep(hold)\n"
    "        v = bp.adc_read(\"ext\")\n"
    "        return v\n"
    "    finally:\n"
    "        bp.gpio(\"WAKE\").low()\n";

static void test_flow(void)
{
    int rc;
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\"}") < 0 && g_fail.kind == SEQ_X_NO_PROGRAM, "no program");
    upload(k_src, true, &rc);
    CHECK(rc == 0 && strstr(g_reply, "\"compiled\":true") && strstr(g_reply, "\"name\":\"hold\""), "dry: %s", g_reply);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\"}") < 0 && g_fail.kind == SEQ_X_NO_PROGRAM, "dry run keeps nothing");
    upload(k_src, false, &rc);
    CHECK(rc == 0 && strstr(g_reply, "\"steps\":5"), "compile: %s", g_reply);

    rc = cmd(7, "{\"cmd\":\"sequence\",\"op\":\"run\",\"args\":{\"hold\":0.002}}");
    CHECK(rc == 0 && strstr(g_reply, "\"status\":\"done\"") && strstr(g_reply, "\"run_id\":1"), "run: %s", g_reply);
    CHECK(g_last_conn == 7 && g_ncalls == 3, "steps ran as the caller's connection: %d / %u", g_last_conn, g_ncalls);
    /* the first chunk and the rest reassemble to the result JSON */
    char all[8192]; size_t have = 0;
    for (unsigned off = 0;; ) {
        char q[128];
        snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"result\",\"run_id\":1,\"offset\":%u}", off);
        rc = cmd(1, q);
        CHECK(rc == 0, "result: %s", g_reply);
        char txt[1800], dat[1800], tot[16];
        CHECK(bp_json_object(g_reply, "data", dat, sizeof(dat)) && bp_json_get(dat, "data", txt, sizeof(txt)) && bp_json_get(dat, "total", tot, sizeof(tot)), "data");
        size_t n = strlen(txt);
        memcpy(all + have, txt, n);
        have += n; off += (unsigned)n;
        if (have >= (size_t)atoi(tot) || n == 0) break;
    }
    all[have] = '\0';
    CHECK(strstr(all, "\"value\":1.5") && strstr(all, "\"status\":\"done\""), "result json: %s", all);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"result\",\"run_id\":9}") < 0 && g_fail.kind == SEQ_X_GONE, "gone");

    rc = cmd(1, "{\"cmd\":\"sequence\",\"op\":\"status\"}");
    CHECK(rc == 0 && strstr(g_reply, "\"done\":true") && strstr(g_reply, "\"program\":true"), "status: %s", g_reply);

    /* a missing argument */
    upload("def f(bp, x):\n    bp.gpio(1).set(x)\n", false, &rc);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\"}") < 0 && g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_BAD_ARG, "bad arg");
    rc = cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"args\":{\"x\":1}}");
    CHECK(rc == 0, "run with arg: %s", g_reply);
    /* an args or wiring object too large to copy is refused, never dropped (other pins could move) */
    {
        static char big[1400];
        int n = snprintf(big, sizeof(big), "{\"cmd\":\"sequence\",\"op\":\"run\",\"args\":{\"x\":1},\"wiring\":{");
        for (int i = 0; i < 40; i++) n += snprintf(big + n, sizeof(big) - (size_t)n, "%s\"SIGNAL_%02d\":\"LA%d\"", i ? "," : "", i, i % 14 + 1);
        snprintf(big + n, sizeof(big) - (size_t)n, "}}");
        CHECK(cmd(1, big) < 0 && g_fail.kind == SEQ_X_BAD && strstr(g_fail.msg, "wiring"), "big wiring: kind %d %s", g_fail.kind, g_fail.msg);
        n = snprintf(big, sizeof(big), "{\"cmd\":\"sequence\",\"op\":\"run\",\"args\":{\"x\":1,\"pad\":\"");
        for (int i = 0; i < 600; i++) big[n++] = 'a';
        snprintf(big + n, sizeof(big) - (size_t)n, "\"}}");
        CHECK(cmd(1, big) < 0 && g_fail.kind == SEQ_X_BAD && strstr(g_fail.msg, "args"), "big args: kind %d %s", g_fail.kind, g_fail.msg);
    }
    /* a gate refusal at prepare names the BP code */
    upload("def f(bp):\n    bp.dac_output(\"3v3\", 1.0)\n", false, &rc);
    CHECK(rc == 0, "compile dac: %s", g_fail.err.msg);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\"}") < 0 && g_fail.err.code == SEQ_E_STEP && !strcmp(g_fail.err.bp, "BP0031"), "gate");

    /* the run options (phase 2) */
    upload("def f(bp):\n    bp.gpio(1).high()\n", false, &rc);
    CHECK(rc == 0, "compile gpio: %s", g_fail.err.msg);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"require\":\"hard\"}") < 0 && g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_LEVEL &&
          g_fail.err.res == SEQ_REQ_HARD && strstr(g_fail.err.msg, "hard timing") && g_fail.err.line == 2,
          "require hard: %d %d", g_fail.kind, g_fail.err.code);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"require\":\"soon\"}") < 0 && g_fail.kind == SEQ_X_BAD, "require bad");
    /* no split hooks here (as a pod before phase 2): every step is best effort */
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"require\":\"bounded\"}") < 0 && g_fail.err.code == SEQ_E_LEVEL && g_fail.err.line == 2,
          "require bounded: %d", g_fail.err.code);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"trigger_out\":\"NOPE\"}") < 0 && g_fail.err.code == SEQ_E_BAD_ARG && strstr(g_fail.err.msg, "trigger_out"),
          "trigger_out name: %s", g_fail.err.msg);
    rc = cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"require\":null,\"trigger_out\":null,\"allow_overlap\":false}");
    CHECK(rc == 0 && strstr(g_reply, "\"status\":\"done\""), "null options: %s", g_reply);
    /* capture (phase 3): an object; this port has no capture hooks, so it is refused as the board's */
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"capture\":{\"la\":[1]}}") < 0 && g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_CAPTURE &&
          !strcmp(g_fail.err.bp, "board"), "capture without hooks: %d %s", g_fail.err.code, g_fail.err.msg);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"capture\":[1]}") < 0 && g_fail.kind == SEQ_X_BAD && strstr(g_fail.msg, "capture"), "capture not an object");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"capture\":{\"la\":[1],\"pre\":1}}") < 0 && g_fail.err.code == SEQ_E_BAD_ARG &&
          strstr(g_fail.err.msg, "unknown member"), "capture member: %s", g_fail.err.msg);
    {
        char big[400];
        int n = snprintf(big, sizeof(big), "{\"cmd\":\"sequence\",\"op\":\"run\",\"capture\":{\"la\":[1],\"pad\":\"");
        for (int i = 0; i < 200; i++) big[n++] = 'a';
        snprintf(big + n, sizeof(big) - (size_t)n, "\"}}");
        CHECK(cmd(1, big) < 0 && g_fail.kind == SEQ_X_BAD && strstr(g_fail.msg, "191"), "big capture: %s", g_fail.msg);
    }
    rc = cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"capture\":null}");
    CHECK(rc == 0 && strstr(g_reply, "\"status\":\"done\""), "capture null: %s", g_reply);
    /* start_on (phase 4): this port has no edge latch, so it is refused as the gateware's */
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\":{\"la\":6,\"edge\":\"falling\"},\"start_timeout_ms\":200}") < 0 &&
          g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_WAIT && !strcmp(g_fail.err.bp, "gateware") && g_fail.err.step == -1,
          "start_on without a latch: %d %s", g_fail.err.code, g_fail.err.msg);
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\":6}") < 0 && g_fail.kind == SEQ_X_BAD && strstr(g_fail.msg, "start_on"), "start_on not an object");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\":{\"edge\":\"rising\"}}") < 0 && g_fail.kind == SEQ_X_BAD, "start_on without a pin");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\":{\"la\":6,\"edge\":\"up\"}}") < 0 && g_fail.kind == SEQ_X_BAD, "start_on edge");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\":{\"la\":6},\"start_timeout_ms\":0}") < 0 && g_fail.kind == SEQ_X_BAD &&
          strstr(g_fail.msg, "start_timeout_ms"), "start_timeout_ms 0: %s", g_fail.msg);
    /* no edge: rising (the SDK sends {"la": 6} with a space) */
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\": {\"la\": 6}}") < 0 && g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_WAIT,
          "start_on without an edge: kind %d %s %s", g_fail.kind, g_fail.msg, g_fail.err.msg);
    rc = cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\",\"start_on\":null,\"start_timeout_ms\":null}");
    CHECK(rc == 0 && strstr(g_reply, "\"status\":\"done\""), "start_on null: %s", g_reply);
}

static void test_errors(void)
{
    int rc;
    upload("def f(bp):\n    import x\n", false, &rc);
    CHECK(rc < 0 && g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_NOT_YET && g_fail.err.line == 2, "compile error");
    g_no_blob = true;
    upload(k_src, false, &rc);
    CHECK(rc < 0 && g_fail.kind == SEQ_X_BLOB, "no blob");
    g_no_blob = false;
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"compile\",\"offset\":5,\"total\":10,\"data_b64\":\"AAAA\"}") < 0 && g_fail.kind == SEQ_X_BAD, "out of order chunk");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"nope\"}") < 0 && g_fail.kind == SEQ_X_BAD, "bad op");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"compile\",\"offset\":0,\"total\":99999,\"data_b64\":\"AAAA\"}") < 0 && g_fail.err.code == SEQ_E_TOO_MANY_STEPS, "too big");
}


/* The last run's result JSON (its chunks reassembled); run_id from the run's reply (g_run_id). */
static unsigned g_run_id;
static int run_async(int conn, const char *json)
{
    const int rc = cmd(conn, json);
    const char *p = strstr(g_reply, "\"run_id\":");
    if (p) g_run_id = (unsigned)atoi(p + 9);
    return rc;
}
static const char *last_result(void)
{
    static char all[8192];
    size_t have = 0;
    for (unsigned off = 0;;) {
        char q[128], txt[1800], dat[1800], tot[16];
        snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"result\",\"run_id\":%u,\"offset\":%u}", g_run_id, off);
        if (cmd(1, q) != 0 || !bp_json_object(g_reply, "data", dat, sizeof(dat)) || !bp_json_get(dat, "data", txt, sizeof(txt)) ||
            !bp_json_get(dat, "total", tot, sizeof(tot))) break;
        const size_t n = strlen(txt);
        if (have + n >= sizeof(all)) break;
        memcpy(all + have, txt, n);
        have += n; off += (unsigned)n;
        if (have >= (size_t)atoi(tot) || n == 0) break;
    }
    all[have] = '\0';
    return all;
}

static void test_async(void)
{
    int rc;
    upload("def f(bp):\n    bp.gpio(1).high()\n    sleep(50 * ms)\n    bp.gpio(1).low()\n", false, &rc);
    g_ncalls = 0;
    rc = cmd(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true}");
    CHECK(rc == 0 && strstr(g_reply, "\"status\":\"running\""), "async: %s", g_reply);
    CHECK(seq_cmd_running(), "running");
    CHECK(cmd(3, "{\"cmd\":\"sequence\",\"op\":\"run\"}") < 0 && g_fail.kind == SEQ_X_BUSY, "busy");
    CHECK(cmd(3, "{\"cmd\":\"sequence\",\"op\":\"result\",\"run_id\":5}") < 0, "no result while running");
    for (int i = 0; i < 100 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running() && g_ncalls == 2, "finished: %u calls", g_ncalls);

    /* abort an async run: the second command still runs only if it is in finally */
    upload("def f(bp):\n    try:\n        bp.gpio(1).high()\n        sleep(5)\n        bp.ping()\n    finally:\n        bp.gpio(1).low()\n", false, &rc);
    g_ncalls = 0;
    CHECK(cmd(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true}") == 0, "start");
    for (int i = 0; i < 20; i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(cmd(3, "{\"cmd\":\"sequence\",\"op\":\"abort\"}") == 0 && strstr(g_reply, "\"aborted\":true"), "abort");
    for (int i = 0; i < 20 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running() && g_ncalls == 2, "high and low ran, ping did not: %u", g_ncalls);
    /* the heat shutdown stops it the same way, and does nothing without a run */
    g_ncalls = 0;
    seq_cmd_abort_live();
    CHECK(run_async(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true}") == 0, "start hot");
    for (int i = 0; i < 20; i++) { seq_cmd_poll(&k_ports); p_idle(); }
    seq_cmd_abort_live();
    for (int i = 0; i < 20 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running() && g_ncalls == 2, "heat: high and low ran, ping did not: %u", g_ncalls);
    /* a lost connection aborts too */
    CHECK(run_async(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true}") == 0, "start 2");
    seq_cmd_conn_closed(3);
    for (int i = 0; i < 20 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running(), "connection lost ends the run");
    const char *res = last_result();
    CHECK(strstr(res, "\"lost\":\"closed\"") && strstr(res, "\"cat\":\"connection\""), "closed: %s", res);
}

/* The worker's calls (hw_worker.c): a close on the run's connection trips it at once, another connection's does not;
   every command received on it is the heartbeat link_timeout_ms watches. */
static void test_link(void)
{
    int rc;
    upload("def f(bp):\n    bp.gpio(1).high()\n    sleep(1)\n    bp.gpio(1).low()\n", false, &rc);
    g_ncalls = 0;
    CHECK(run_async(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true,\"link_timeout_ms\":200}") == 0, "start: %s", g_reply);
    seq_link_lost(4);
    for (int i = 0; i < 3000 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); if (i % 50 == 0) seq_link_seen(3); }
    CHECK(!seq_cmd_running() && g_ncalls == 2, "heartbeat: the body ran to its end: %u", g_ncalls);
    const char *res = last_result();
    CHECK(strstr(res, "\"status\":\"done\"") && strstr(res, "\"lost\":null"), "heartbeat result: %s", res);
    /* no heartbeat: lost after 200 ms */
    g_ncalls = 0;
    CHECK(run_async(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true,\"link_timeout_ms\":200}") == 0, "start 2");
    for (int i = 0; i < 3000 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running() && g_ncalls == 1, "timeout: %u calls", g_ncalls);
    res = last_result();
    CHECK(strstr(res, "\"lost\":\"timeout\"") && strstr(res, "\"cat\":\"connection\""), "timeout result: %s", res);
    /* the worker's close (seq_link_lost) */
    g_ncalls = 0;
    CHECK(cmd(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true}") == 0, "start 3");
    for (int i = 0; i < 5; i++) { seq_cmd_poll(&k_ports); p_idle(); }
    /* an async run: its own connection's status polls are served too (bench 9: busy_kind 14) */
    g_serves = 0; g_serve_skip = 99;
    CHECK(seq_cmd_running() && seq_cmd_serve_hook() && seq_cmd_serve_hook()(NULL) == 0 && g_serve_skip == -1,
          "async: the run's own connection skipped (%u, skip %d)", g_serves, g_serve_skip);
    seq_link_lost(3);
    for (int i = 0; i < 20 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running() && g_ncalls == 1, "closed: %u calls", g_ncalls);
    /* a sync run (bench 4c): the close comes while the worker runs it (the net task, between its idle calls) */
    g_ncalls = 0;
    g_close_after = 300; g_close_conn = 3; g_serves = 0;
    CHECK(run_async(3, "{\"cmd\":\"sequence\",\"op\":\"run\"}") == 0, "sync run: %s", g_reply);
    g_close_after = 0;
    res = last_result();
    CHECK(g_ncalls == 1 && strstr(res, "\"lost\":\"closed\"") && strstr(res, "\"cat\":\"connection\""), "sync closed (%u calls): %s", g_ncalls, res);
    const char *lu = strstr(res, "\"lost_us\":");
    CHECK(lu && atof(lu + 10) > 250e3 && atof(lu + 10) < 350e3, "sync: lost at once: %s", lu ? lu : res);
    CHECK(g_serves >= 250 && g_serve_skip == 3, "sync: pings from other connections served between pumps (%u, skip %d)", g_serves, g_serve_skip);
}

static bool utf8_whole(const char *t)
{
    const size_t n = strlen(t);
    if (n && ((uint8_t)t[0] & 0xC0u) == 0x80u) return false;   /* starts inside a character */
    size_t i = n;
    while (i > 0 && ((uint8_t)t[i - 1] & 0xC0u) == 0x80u) i--;   /* the last character's start */
    if (i == 0) return n == 0;
    const uint8_t b = (uint8_t)t[i - 1];
    const size_t want = b < 0x80u ? 1u : b >= 0xF0u ? 4u : b >= 0xE0u ? 3u : 2u;
    return n - (i - 1) == want;
}

/* review C6: a result slice never splits a UTF-8 character; and the program hash (review 3) */
static void test_utf8_and_hash(void)
{
    int rc;
    unsigned split = 0, chunks = 0;
    for (unsigned k = 0; k < 4; k++) {
        static char src[1600];
        size_t o = (size_t)snprintf(src, sizeof(src), "def f(bp):\n    bp.ping()\n");
        for (unsigned c = 0; c < 10; c++) {   /* checks' messages: 10 x 60 bytes of two-byte characters, shifted by k */
            o += (size_t)snprintf(src + o, sizeof(src) - o, "    check(1 == 1, \"%.*s", (int)k, "xxx");
            for (unsigned j = 0; j < 30; j++) o += (size_t)snprintf(src + o, sizeof(src) - o, "\xc3\xa9");
            o += (size_t)snprintf(src + o, sizeof(src) - o, "\")\n");
        }
        upload(src, false, &rc);
        CHECK(rc == 0, "utf8 compile: %s", g_reply);
        rc = cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\"}");
        const char *p = strstr(g_reply, "\"run_id\":");
        const unsigned id = p ? (unsigned)atoi(p + 9) : 0;
        for (unsigned off = 0;;) {
            char q[128], txt[1800], dat[1800], tot[16];
            snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"result\",\"run_id\":%u,\"offset\":%u}", id, off);
            if (cmd(1, q) != 0 || !bp_json_object(g_reply, "data", dat, sizeof(dat)) || !bp_json_get(dat, "data", txt, sizeof(txt)) ||
                !bp_json_get(dat, "total", tot, sizeof(tot))) { CHECK(0, "utf8 result: %s", g_reply); break; }
            chunks++;
            if (!utf8_whole(txt)) split++;
            const size_t n = strlen(txt);
            off += (unsigned)n;
            if (off >= (unsigned)atoi(tot) || n == 0) break;
        }
    }
    CHECK(chunks >= 8 && split == 0, "utf8: %u of %u chunks split a character", split, chunks);

    /* the hash: compile answers it, a run naming it runs, another one (another client's program meanwhile) does not */
    upload("def f(bp):\n    bp.ping()\n", false, &rc);
    char h[24] = "", dat[1800];
    CHECK(rc == 0 && bp_json_object(g_reply, "data", dat, sizeof(dat)) && bp_json_get(dat, "prog_hash", h, sizeof(h)) && strlen(h) == 16,
          "prog_hash: %s", g_reply);
    char q[160];
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"run\",\"prog_hash\":\"%s\"}", h);
    CHECK(cmd(1, q) == 0, "run with its hash: %s", g_reply);
    upload("def f(bp):\n    bp.gpio(1).high()\n", false, &rc);
    CHECK(cmd(1, q) < 0 && g_fail.kind == SEQ_X_NO_PROGRAM, "run with an older program's hash: seq_no_program");
    CHECK(cmd(1, "{\"cmd\":\"sequence\",\"op\":\"run\"}") == 0, "run without a hash: %s", g_reply);
    upload("def f(bp):\n    bp.ping()\n", true, &rc);
    char h2[24] = "";
    CHECK(rc == 0 && bp_json_object(g_reply, "data", dat, sizeof(dat)) && bp_json_get(dat, "prog_hash", h2, sizeof(h2)) && !strcmp(h, h2),
          "same source, same hash: %s / %s", h, h2);
}

/* The origin's connection drops mid-run (bench 2026-12-10): the steps then run as a connection that is gone, which on the
   LAN looks unpaired (BP0081), so safe_state and finally were refused and pins stayed driven. These ports gate each step
   the way dispatch_gate does (cmd_gate_check with the live connection's state); a step of a running sequence is a
   seq_step, checked as its origin at prepare only. */
static struct { bool alive, usb, paired; int tunnel_tier; } g_oc;   /* the origin connection, as net_server sees it */
static bool g_step_flag;          /* what command_handler_seq_exec sets (false = the old firmware) */
static char g_ran[1024];          /* the steps that ran, in order */
static unsigned g_refused;
static cmd_gate_ctx_t origin_ctx(bool seq_step)
{
    cmd_gate_ctx_t c = { .src = g_oc.tunnel_tier >= 0 ? POLICY_SRC_CLOUD : POLICY_SRC_LAN, .lan_policy = POD_LAN_OPEN,
                         .usb_link = g_oc.alive && g_oc.usb, .lan_pairing = true, .lan_paired = g_oc.alive && g_oc.paired,
                         .tunnel_max_tier = g_oc.tunnel_tier, .has_analog = true, .seq_step = seq_step };
    return c;
}
static const char *gate_line(const char *json, bool seq_step, char *why, size_t wc)
{
    char verb[32] = "";
    bp_json_get(json, "cmd", verb, sizeof(verb));
    const cmd_desc_t *d = cmd_find(verb);
    const cmd_gate_ctx_t c = origin_ctx(seq_step);
    return cmd_gate_check(d, verb, json, cmd_tier_of(d, json), &c, why, wc);
}
static void g_exec(int conn, const char *json, char *reply, size_t cap)
{
    (void)conn; g_clock += 2500;
    char why[160];
    const char *no = gate_line(json, g_step_flag, why, sizeof(why));
    if (no) { g_refused++; snprintf(reply, cap, "{\"status\":\"error\",\"message\":\"%s\"}\n", no); return; }
    strncat(g_ran, json, sizeof(g_ran) - strlen(g_ran) - 2); strcat(g_ran, "|");
    snprintf(reply, cap, "{\"status\":\"ok\"}\n");
}
static bool g_gate(int conn, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{
    (void)conn; (void)verb;
    const char *no = gate_line(json, false, why, wc);   /* prepare: the full check, as the live origin */
    if (no) { snprintf(code, cc, "%.6s", no); return false; }
    return true;
}
static int g_drop_after;
static void g_idle(void) { g_clock += SEQ_TICKS_PER_S / 1000; if (g_drop_after > 0 && --g_drop_after == 0) { g_oc.alive = false; seq_link_lost(3); } }
static const seq_ports_t k_gports = { .compile = p_compile, .prepare = seq_prepare, .result = p_result, .exec = g_exec, .gate = g_gate, .ticks = p_ticks,
                                      .idle = g_idle, .serve = p_serve, .wire = p_wire, .alloc = p_alloc, .release = p_free };
static const char *k_drop_src =
    "def f(bp):\n"
    "    with safe_state():\n"
    "        bp.gpio(3).low()\n"
    "    try:\n"
    "        bp.gpio(13).high()\n"
    "        sleep(1)\n"
    "        bp.gpio(2).high()\n"
    "    finally:\n"
    "        bp.gpio(13).low()\n";

/* One sync run whose origin drops after 300 ms: what ran, and how many steps were refused. */
static void drop_run(const char *what, bool usb, bool paired, int tunnel_tier, bool fixed)
{
    int rc;
    upload(k_drop_src, false, &rc);
    CHECK(rc == 0, "%s: compile: %s", what, g_reply);
    g_oc.alive = true; g_oc.usb = usb; g_oc.paired = paired; g_oc.tunnel_tier = tunnel_tier;
    g_step_flag = fixed; g_ran[0] = '\0'; g_refused = 0; g_drop_after = 300;
    bp_emit_t e;
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    rc = seq_cmd(&k_gports, 3, "{\"cmd\":\"sequence\",\"op\":\"run\"}", &e, &g_fail);
    const char *p = strstr(g_reply, "\"run_id\":");
    if (p) g_run_id = (unsigned)atoi(p + 9);
    g_drop_after = 0;
    CHECK(rc == 0, "%s: run: %s", what, g_reply);
}

static void test_origin_drop(void)
{
    const struct { const char *what; bool usb, paired; int tunnel; } k[] = {
        { "usb net", true, false, -1 }, { "paired LAN", false, true, -1 }, { "cloud tunnel", false, false, 3 },
    };
    for (unsigned i = 0; i < 2; i++) {   /* the bug as it was on the USB link: safe_state and finally refused */
        drop_run(k[i].what, k[i].usb, k[i].paired, k[i].tunnel, false);
        CHECK(g_refused >= 2 && strstr(g_ran, "\"la\":13") && !strstr(g_ran, "\"la\":3"), "%s, old: %u refused, ran %s", k[i].what, g_refused, g_ran);
    }
    for (unsigned i = 0; i < 3; i++) {
        drop_run(k[i].what, k[i].usb, k[i].paired, k[i].tunnel, true);
        const char *res = last_result();
        CHECK(g_refused == 0, "%s: %u steps refused (ran %s)", k[i].what, g_refused, g_ran);
        const char *a = strstr(g_ran, "\"la\":13"), *b = strstr(g_ran, "\"la\":3,"), *c = a ? strstr(a + 1, "\"la\":13") : NULL;
        CHECK(a && b && c && a < b && b < c, "%s: high, safe_state, then finally: %s", k[i].what, g_ran);
        CHECK(!strstr(g_ran, "\"la\":2,"), "%s: the body stopped at the drop: %s", k[i].what, g_ran);
        CHECK(strstr(res, "\"lost\":\"closed\"") && strstr(res, "\"safe_state\":{\"reason\":\"link\""), "%s: result %s", k[i].what, res);
    }
    /* prepare still checks the live origin: an unpaired LAN computer cannot start the run */
    {
        int rc;
        upload(k_drop_src, false, &rc);
        g_oc.alive = true; g_oc.usb = false; g_oc.paired = false; g_oc.tunnel_tier = -1; g_step_flag = true; g_ran[0] = '\0';
        bp_emit_t e;
        bp_emit_init(&e, g_reply, sizeof(g_reply));
        rc = seq_cmd(&k_gports, 3, "{\"cmd\":\"sequence\",\"op\":\"run\"}", &e, &g_fail);
        CHECK(rc < 0 && !strcmp(g_fail.err.bp, "BP0081") && !g_ran[0], "unpaired: refused at prepare, nothing ran: %s %s", g_fail.err.bp, g_fail.err.msg);
    }
}

/* ---- timelines (seq_tl.h) ---- */

static char g_tl_ran[512];   /* the commands the timeline's items ran, in order */
static void tl_exec(int conn, const char *json, char *reply, size_t cap)
{
    (void)conn; g_ncalls++; g_clock += 2500;
    if (strlen(g_tl_ran) + strlen(json) + 2 < sizeof(g_tl_ran)) { strcat(g_tl_ran, json); strcat(g_tl_ran, "\n"); }
    if (strstr(json, "\"cmd\":\"ping\"")) snprintf(reply, cap, "{\"status\":\"error\",\"code\":\"BP0031\",\"message\":\"refused here\"}\n");
    else snprintf(reply, cap, strstr(json, "adc_read") ? "{\"status\":\"ok\",\"data\":{\"source\":\"ext\",\"mv\":1500,\"uv\":1500123}}\n" : "{\"status\":\"ok\"}\n");
}
static const seq_ports_t k_tports = { .compile = p_compile, .prepare = seq_prepare, .result = p_result, .exec = tl_exec, .gate = p_gate, .ticks = p_ticks,
                                      .idle = p_idle, .serve = p_serve, .wire = p_wire, .alloc = p_alloc, .release = p_free,
                                      .now_us = p_now_us, .epoch_us = p_epoch_us, .heap_free = p_heap, .tl = p_tl };
static int tcmd(const char *json)
{
    bp_emit_t e;
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    seq_link_seen(3);
    return seq_cmd(&k_tports, 3, json, &e, &g_fail);
}
/* the pod's time (us) and ns after the epoch, plus ms */
static uint64_t tl_at(double ms) { return (uint64_t)((int64_t)p_now_us() * 1000 + (int64_t)(ms * 1e6)) / 4u * 4u; }
static void tl_pump(int loops)
{
    for (int i = 0; i < loops && seq_cmd_running(); i++) { seq_link_seen(3); seq_cmd_poll(&k_tports); p_idle(); }
}
static int tl_push(const char *items)
{
    char q[1600];
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_push\",\"run_id\":%u,\"items\":[%s]}", g_run_id, items);
    return tcmd(q);
}
static int tl_poll(unsigned ack)
{
    char q[128];
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_poll\",\"run_id\":%u,\"ack\":%u}", g_run_id, ack);
    return tcmd(q);
}
static int tl_open_opts(const char *report, const char *extra, const char *hint)
{
    char q[400];
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true,\"timeout_s\":600,\"link_timeout_ms\":2000,"
             "\"timeline\":{\"lead_us\":50000,\"report\":\"%s\"%s}%s}", report, hint, extra);
    bp_emit_t e;
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    const int rc = seq_cmd(&k_tports, 3, q, &e, &g_fail);
    const char *p = strstr(g_reply, "\"run_id\":");
    if (rc == 0 && p) g_run_id = (unsigned)atoi(p + 9);
    return rc;
}
static int tl_open_r(const char *report, const char *extra) { return tl_open_opts(report, extra, ""); }
static int tl_open(const char *extra) { return tl_open_r("faults", extra); }
static char g_item[4][220];
static const char *item(int k, unsigned n, uint64_t t_ns, const char *bi, const char *req)
{
    snprintf(g_item[k], sizeof(g_item[k]), "{\"n\": %u, \"t_ns\": %llu, \"bi\": \"%s\", \"req\": %s}", n, (unsigned long long)t_ns, bi, req);
    return g_item[k];
}

static void check_late_ring(unsigned base, unsigned count)
{
    char done[32];
    snprintf(done, sizeof(done), "\"done\":%u", base + count);
    unsigned seen_late = 0;
    for (unsigned page = 0; page < count; page++) {
        CHECK(tl_poll(2 * seen_late) == 0 && strstr(g_reply, done) && strstr(g_reply, "\"lost\":0"),
              "upper slot poll: %s", g_reply);
        const char *key = "\"cat\":\"timing\",\"n\":";
        for (const char *f = strstr(g_reply, key); f; f = strstr(f + 1, key)) {
            unsigned number = (unsigned)atoi(f + strlen(key));
            seen_late++;
            CHECK(number == base + seen_late, "late number %u, record %u", number, seen_late);
        }
        if (!strstr(g_reply, "\"more\":true")) break;
    }
    CHECK(seen_late == count, "retained %u late records", seen_late);
}

static void test_timeline(void)
{
    int rc;
    g_clock = 0x1000;
    /* the clock op: any time */
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"clock\"}") == 0 && strstr(g_reply, "\"now_us\":") && strstr(g_reply, "\"run_id\":0"), "clock: %s", g_reply);
    seq_cmd_reset(&k_tports);
    /* the SDK's wrapper: finally around an open body */
    upload("@on_pod\ndef timeline_block(bp):\n    try:\n        pass\n    finally:\n        bp.gpio(1).low()\n", false, &rc);
    CHECK(rc == 0, "compile: %s", g_reply);
    /* refusals at open */
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"run\",\"timeline\":{},\"link_timeout_ms\":2000}") < 0 && g_fail.kind == SEQ_X_TL_OPT &&
          !strcmp(g_fail.err.bp, "async"), "sync timeline: %d %s", g_fail.kind, g_fail.msg);
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true,\"timeline\":{}}") < 0 && g_fail.kind == SEQ_X_TL_OPT &&
          !strcmp(g_fail.err.bp, "link_timeout_ms"), "no link timeout: %s %s", g_fail.err.bp, g_fail.msg);
    /* "timeline" is the request's own key (L3): the name elsewhere, or null, runs a plain sequence */
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"run\",\"meta\":{\"timeline\":1}}") == 0 && strstr(g_reply, "\"status\":\"done\""), "nested timeline: %d %s",
          g_fail.kind, g_fail.msg);
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"run\",\"timeline\":null}") == 0 && strstr(g_reply, "\"status\":\"done\""), "null timeline: %d %s",
          g_fail.kind, g_fail.msg);
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true,\"link_timeout_ms\":2000,\"timeline\":1}") < 0 && g_fail.kind == SEQ_X_TL_OPT &&
          !strcmp(g_fail.err.bp, "timeline"), "timeline 1: %d %s", g_fail.kind, g_fail.err.bp);
    g_heap = 20000;
    CHECK(tl_open("") < 0 && g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_TOO_LONG, "short heap: %d", g_fail.kind);
    CHECK(!seq_cmd_running(), "not running after a refused open");
    g_heap = 65536;
    /* open */
    CHECK(tl_open(",\"stop_on\":[\"step_error\"]") == 0 && strstr(g_reply, "\"timeline\":{\"epoch_us\":0,") && strstr(g_reply, "\"depth\":32") &&
          strstr(g_reply, "\"batch_max\":5") && seq_cmd_running(), "open: %s", g_reply);
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"clock\"}") == 0 && strstr(g_reply, "\"run_id\":") && !strstr(g_reply, "\"run_id\":0"), "clock in a run: %s", g_reply);
    tl_pump(3);
    /* three items, blanks as json.dumps writes them, cmd not first in one */
    g_tl_ran[0] = 0;
    char items[1200];
    snprintf(items, sizeof(items), "%s, %s,%s", item(0, 1, tl_at(10), "gpio.high", "{\"cmd\": \"gpio\", \"la\": 2, \"mode\": \"output\", \"level\": 1}"),
             item(1, 2, tl_at(20), "adc_read", "{\"source\": \"ext\", \"cmd\": \"adc_read\"}"),
             item(2, 3, tl_at(30), "gpio.low", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}"));
    CHECK(tl_push(items) == 0 && strstr(g_reply, "\"refused\":[]") && strstr(g_reply, "\"acc\":3") && strstr(g_reply, "\"free\":29") &&
          strstr(g_reply, "\"state\":\"open\""), "push: %s", g_reply);
    /* resent: ignored; a gap: refused whole */
    CHECK(tl_push(items) == 0 && strstr(g_reply, "\"acc\":3") && strstr(g_reply, "\"free\":29"), "dup: %s", g_reply);
    CHECK(tl_push(item(0, 5, tl_at(40), "gpio.high", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}")) < 0 &&
          g_fail.kind == SEQ_X_ERR && g_fail.err.code == SEQ_E_TL_GAP && g_fail.err.step == 5 && g_fail.err.other == 4, "gap: %d", g_fail.err.code);
    CHECK(tl_push(item(0, 4, 4, "gpio.high", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}")) < 0 &&
          g_fail.err.code == SEQ_E_TIME_BACKWARDS, "backwards: %d", g_fail.err.code);
    CHECK(tl_push(item(0, 4, 6, "gpio.high", "{}")) < 0 && strstr(g_fail.msg, "multiple of 4"), "t_ns: %s", g_fail.msg);
    tl_pump(60);
    CHECK(!strcmp(g_tl_ran, "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}\n{\"cmd\":\"adc_read\",\"source\":\"ext\"}\n"
                            "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}\n"), "ran: %s", g_tl_ran);
    CHECK(tl_poll(0) == 0 && strstr(g_reply, "\"done\":3") && strstr(g_reply, "\"faults\":[]") && strstr(g_reply, "\"state\":\"open\"") &&
          strstr(g_reply, "\"n\":2,\"ok\":true") && strstr(g_reply, "\"data\":{\"source\":\"ext\",\"mv\":1500,\"uv\":1500123}") &&
          strstr(g_reply, "\"level\":\"best_effort\"") && !strstr(g_reply, "\"n\":1,"), "poll: %s", g_reply);
    {   /* the read ran at its time: issued_ns from the epoch, late_ns small */
        const char *is = strstr(g_reply, "\"issued_ns\":"), *ln = strstr(g_reply, "\"late_ns\":");
        CHECK(is && ln && atof(ln + 10) >= 0 && atof(ln + 10) < 100e3, "late: %s", g_reply);
    }
    CHECK(tl_poll(3) == 0 && strstr(g_reply, "\"out\":[]"), "acked: %s", g_reply);   /* an out's o: 2 * record + 1 */
    /* late arrival: queued, runs at once, a timing fault with late_arrival */
    g_tl_ran[0] = 0;
    CHECK(tl_push(item(0, 4, tl_at(-5), "gpio.high", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}")) == 0 && strstr(g_reply, "\"acc\":4"),
          "late push: %s", g_reply);
    tl_pump(5);
    CHECK(tl_poll(1) == 0 && strstr(g_reply, "\"cat\":\"timing\",\"n\":4") && strstr(g_reply, "\"late_arrival\":true") && strstr(g_reply, "\"late_us\":") &&
          strstr(g_reply, "\"done\":4"), "late arrival: %s", g_reply);
    CHECK(strlen(g_tl_ran) > 0, "the late item ran");
    /* a setup-only command and an unknown built-in: refused (step_error), and stop_on step_error stops the timeline */
    snprintf(items, sizeof(items), "%s,%s", item(0, 5, tl_at(10), "set_la_voltage", "{\"cmd\":\"la_voltage\",\"mv\":3300}"),
             item(1, 6, tl_at(20), "gpio.high", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}"));
    CHECK(tl_push(items) == 0 && strstr(g_reply, "{\"n\":5,\"code\":\"BP0101\",\"name\":\"seq_step_not_timed\"") &&
          strstr(g_reply, "{\"n\":6,\"code\":\"BP0100\"") && strstr(g_reply, "\"state\":\"stopped\"") && strstr(g_reply, "\"reason\":\"fault step_error\""),
          "refused: %s", g_reply);
    CHECK(tl_push(item(0, 7, tl_at(30), "gpio.low", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}")) < 0 &&
          g_fail.err.code == SEQ_E_TL_STOPPED && !strcmp(g_fail.err.msg, "fault step_error"), "stopped: %d %s", g_fail.err.code, g_fail.err.msg);
    g_tl_ran[0] = 0;
    tl_pump(50);
    CHECK(!seq_cmd_running() && !strcmp(g_tl_ran, "{\"cmd\":\"gpio\",\"la\":1,\"mode\":\"output\",\"level\":0}\n"), "finally ran: %s", g_tl_ran);
    CHECK(tl_poll(0) == 0 && strstr(g_reply, "\"state\":\"stopped\""), "poll after the end: %s", g_reply);
    const char *res = last_result();
    CHECK(strstr(res, "\"status\":\"failed\"") && strstr(res, "\"sec\":\"finally\""), "result: %s", res);

    /* report all, a failing item that does not stop it, then close with drain */
    CHECK(tl_open(",\"stop_on\":[\"timing\"]") == 0, "open 2: %s", g_reply);
    tl_pump(3);
    g_tl_ran[0] = 0;
    snprintf(items, sizeof(items), "%s,%s,%s", item(0, 1, tl_at(10), "gpio.high", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}"),
             item(1, 2, tl_at(15), "ping", "{\"cmd\":\"ping\"}"),
             item(2, 3, tl_at(20), "gpio.low", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}"));
    rc = tl_push(items);
    CHECK(rc == 0 && strstr(g_reply, "\"refused\":[]") && strstr(g_reply, "\"acc\":3"), "push 2: %s", g_reply);
    CHECK(tcmd("{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":0,\"drain\":true}") < 0 && g_fail.kind == SEQ_X_NO_PROGRAM, "close: wrong run");
    char q[128];
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":%u,\"drain\":true}", g_run_id);
    CHECK(tcmd(q) == 0 && strstr(g_reply, "\"closing\":true"), "close drain: %s", g_reply);
    CHECK(tl_push(item(0, 4, tl_at(30), "gpio.low", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}")) < 0 &&
          g_fail.err.code == SEQ_E_TL_STOPPED && !strcmp(g_fail.err.msg, "closed"), "push after close: %s", g_fail.err.msg);
    tl_pump(100);
    CHECK(!seq_cmd_running(), "drained and ended");
    CHECK(tl_poll(0) == 0 && strstr(g_reply, "\"done\":3") && strstr(g_reply, "\"cat\":\"step_error\",\"n\":2,\"code\":\"BP0031\",\"message\":\"refused here\"") &&
          strstr(g_reply, "\"n\":2,\"ok\":false") && strstr(g_reply, "\"state\":\"done\"") && strstr(g_reply, "\"reason\":\"closed\""), "drained: %s", g_reply);
    res = last_result();
    CHECK(strstr(res, "\"status\":\"done\""), "result 2: %s", res);

    /* close without drain: the queue is dropped, finally runs, aborted */
    CHECK(tl_open("") == 0, "open 3: %s", g_reply);
    tl_pump(3);
    snprintf(items, sizeof(items), "%s", item(0, 1, tl_at(500), "gpio.high", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}"));
    CHECK(tl_push(items) == 0, "push 3");
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":%u,\"drain\":false}", g_run_id);
    g_tl_ran[0] = 0;
    CHECK(tcmd(q) == 0, "close now");
    tl_pump(50);
    CHECK(!seq_cmd_running() && !strstr(g_tl_ran, "\"level\":1"), "dropped: %s", g_tl_ran);
    CHECK(tl_poll(0) == 0 && strstr(g_reply, "\"state\":\"stopped\"") && strstr(g_reply, "\"reason\":\"abort\"") && strstr(g_reply, "\"skipped\":1"),
          "aborted: %s", g_reply);

    /* the link: silent past link_timeout_ms trips it */
    CHECK(tl_open("") == 0, "open 4");
    for (int i = 0; i < 3000 && seq_cmd_running(); i++) { seq_cmd_poll(&k_tports); p_idle(); }
    CHECK(!seq_cmd_running() && tl_poll(0) == 0 && strstr(g_reply, "\"reason\":\"link\""), "link: %s", g_reply);

    /* depth 16 on a short heap, a full ring, the outbox with report all */
    g_heap = 30000;
    CHECK(tl_open_r("all", "") == 0 && strstr(g_reply, "\"depth\":16"), "open 5: %s", g_reply);
    g_heap = 65536;
    tl_pump(3);
    unsigned n = 0;
    for (int b = 0; b < 2; b++) {
        char *o = items;
        for (int k = 0; k < 8; k++) {
            n++;
            o += snprintf(o, (size_t)(items + sizeof(items) - o), "%s{\"n\":%u,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}}",
                         k ? "," : "", n, (unsigned long long)tl_at(100 + n));
        }
        g_gates = 0;
        CHECK(tl_push(items) == 0 && strstr(g_reply, b ? "\"free\":0" : "\"free\":8"), "fill %d: %s", b, g_reply);
        /* eight times the same request: read and gated once (the pod's planning time is mostly that) */
        CHECK(g_gates == 1 && strstr(g_reply, "\"gate_us\":") && strstr(g_reply, "\"split_us\":"), "fill %d: %u gate calls, %s", b, g_gates, g_reply);
    }
    CHECK(tl_push(item(0, 17, tl_at(200), "gpio.low", "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":0}")) < 0 &&
          g_fail.err.code == SEQ_E_TL_FULL && g_fail.err.step == 0, "full: %d", g_fail.err.code);
    tl_pump(300);
    {   /* paged: the reply's room cuts both lists at one o; ack the highest seen, poll again */
        unsigned ack = 0, seen = 0;
        for (int k = 0; k < 10; k++) {
            CHECK(tl_poll(ack) == 0 && strstr(g_reply, "\"done\":16"), "report all: %s", g_reply);
            for (const char *o = strstr(g_reply, "{\"o\":"); o; o = strstr(o + 1, "{\"o\":")) { const unsigned v = (unsigned)atoi(o + 5); if (v > ack) ack = v; seen++; }
            if (!strstr(g_reply, "\"more\":true")) break;
        }
        CHECK(ack == 33 && seen == 16, "paged: ack %u seen %u", ack, seen);   /* 16 outs, records 1..16: o 3..33 */
    }
    /* more than the outbox holds, never read: counted as lost, the run goes on */
    for (int b = 0; b < 6; b++) {
        char *o = items;
        for (int k = 0; k < 8; k++) {
            n++;
            o += snprintf(o, (size_t)(items + sizeof(items) - o), "%s{\"n\":%u,\"t_ns\":%llu,\"bi\":\"gpio.high\",\"req\":{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}}",
                         k ? "," : "", n, (unsigned long long)tl_at(5 + k));
        }
        CHECK(tl_push(items) == 0, "more %d: %s", b, g_reply);
        tl_pump(30);
    }
    CHECK(seq_cmd_running() && tl_poll(0) == 0 && strstr(g_reply, "\"lost\":") && !strstr(g_reply, "\"lost\":0") && strstr(g_reply, "\"more\":true"),
          "lost: %s", g_reply);
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":%u,\"drain\":true}", g_run_id);
    CHECK(tcmd(q) == 0, "close 5");
    tl_pump(100);
    CHECK(!seq_cmd_running(), "ended 5");

    /* A faults-only timeline can buffer a long USB round trip. Fill the
       upper half, exercise slot 63 on a late arrival, then reuse slot zero. */
    const char *long_hint = ",\"depth\":256";
    g_heap = 98304;
    CHECK(tl_open_opts("faults", "", long_hint) == 0 && strstr(g_reply, "\"depth\":64"), "deep open: %s", g_reply);
    tl_pump(3);
    const char *high = "{\"cmd\":\"gpio\",\"la\":2,\"mode\":\"output\",\"level\":1}";
    for (unsigned j = 1; j <= 64; j++)
        CHECK(tl_push(item(0, j, tl_at(50 + j), "gpio.high", high)) == 0 && strstr(g_reply, "\"refused\":[]"),
              "deep slot %u: %s", j, g_reply);
    CHECK(strstr(g_reply, "\"free\":0"), "deep full: %s", g_reply);
    CHECK(tl_push(item(0, 65, tl_at(120), "gpio.high", high)) < 0 && g_fail.err.code == SEQ_E_TL_FULL, "deep overflow");
    tl_pump(250);
    CHECK(tl_poll(0) == 0 && strstr(g_reply, "\"done\":64"), "deep drain: %s", g_reply);
    /* One full ring of late items must survive until the next poll,
       including the upper 32 slots. Drain all the pages in order. */
    for (unsigned j = 65; j <= 128; j++)
        CHECK(tl_push(item(0, j, tl_at(-1), "gpio.high", high)) == 0 && strstr(g_reply, "\"refused\":[]"),
              "late slot %u: %s", j, g_reply);
    tl_pump(100);
    check_late_ring(64, 64);
    CHECK(tl_push(item(0, 129, tl_at(5), "gpio.high", high)) == 0, "reuse slot zero");
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":%u,\"drain\":true}", g_run_id);
    CHECK(tcmd(q) == 0, "close deep");
    tl_pump(50);
    CHECK(!seq_cmd_running(), "ended deep");
    g_heap = 262144;
    CHECK(tl_open_opts("faults", "", long_hint) == 0 && strstr(g_reply, "\"depth\":256") &&
          strstr(g_reply, "\"batch_max\":8"), "long open: %s", g_reply);
    tl_pump(5);
    for (unsigned j = 1; j <= 256; j++)
        CHECK(tl_push(item(0, j, tl_at(-1), "gpio.high", high)) == 0 && strstr(g_reply, "\"refused\":[]"),
              "long slot %u: %s", j, g_reply);
    CHECK(strstr(g_reply, "\"free\":0"), "long full: %s", g_reply);
    tl_pump(300);
    check_late_ring(0, 256);
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":%u,\"drain\":true}", g_run_id);
    CHECK(tcmd(q) == 0, "close long");
    tl_pump(50);
    CHECK(!seq_cmd_running(), "ended long");
    g_refuse_deep_pool = true;
    CHECK(tl_open("") == 0 && strstr(g_reply, "\"depth\":32"), "fragmented heap fallback: %s", g_reply);
    g_refuse_deep_pool = false;
    snprintf(q, sizeof(q), "{\"cmd\":\"sequence\",\"op\":\"tl_close\",\"run_id\":%u,\"drain\":true}", g_run_id);
    CHECK(tcmd(q) == 0, "close fallback");
    tl_pump(50);
    CHECK(tl_open_opts("all", "", long_hint) == 0 && strstr(g_reply, "\"depth\":32"), "all stays at 32: %s", g_reply);
    g_heap = 65536;
    seq_cmd_reset(&k_tports);
}

/* The 4.1.0 review: a sync run is live for status and result (M4), abort with another run's id (M15), a busy bus is
   not a missing blob (M16). */
static char g_st_reply[512];
static unsigned g_st_n;
static int st_serve(int skip)   /* another connection asks status during the sync run */
{
    (void)skip;
    if (g_st_n++) return 0;
    bp_emit_t e;
    seq_fail_t f;
    bp_emit_init(&e, g_st_reply, sizeof(g_st_reply));
    seq_cmd(&k_ports, 5, "{\"cmd\":\"sequence\",\"op\":\"status\"}", &e, &f);
    return 0;
}
static void test_review(void)
{
    int rc;
    seq_ports_t sp = k_ports;
    sp.serve = st_serve;
    upload("def f(bp):\n    bp.gpio(1).high()\n    sleep(50 * ms)\n    bp.gpio(1).low()\n", false, &rc);
    g_st_n = 0; g_st_reply[0] = '\0';
    bp_emit_t e;
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    rc = seq_cmd(&sp, 3, "{\"cmd\":\"sequence\",\"op\":\"run\"}", &e, &g_fail);
    CHECK(rc == 0 && g_st_n > 0 && strstr(g_st_reply, "\"running\":true,\"done\":false") && strstr(g_st_reply, "\"status\":\"running\""),
          "status during a sync run: %u %s", g_st_n, g_st_reply);
    CHECK(cmd(3, "{\"cmd\":\"sequence\",\"op\":\"status\"}") == 0 && strstr(g_reply, "\"running\":false,\"done\":true"), "after: %s", g_reply);
    /* abort names a run: another one's id leaves this one running */
    CHECK(run_async(3, "{\"cmd\":\"sequence\",\"op\":\"run\",\"async\":true}") == 0, "start");
    char a[96];
    snprintf(a, sizeof(a), "{\"cmd\":\"sequence\",\"op\":\"abort\",\"run_id\":%u}", g_run_id - 1u);
    CHECK(cmd(3, a) == 0 && strstr(g_reply, "\"aborted\":false") && seq_cmd_running(), "abort of an ended run: %s", g_reply);
    snprintf(a, sizeof(a), "{\"cmd\":\"sequence\",\"op\":\"abort\",\"run_id\":%u}", g_run_id);
    CHECK(cmd(3, a) == 0 && strstr(g_reply, "\"aborted\":true"), "abort of the live run: %s", g_reply);
    for (int i = 0; i < 100 && seq_cmd_running(); i++) { seq_cmd_poll(&k_ports); p_idle(); }
    CHECK(!seq_cmd_running() && strstr(last_result(), "\"status\":\"aborted\""), "aborted: %s", last_result());
    /* the storage bus in use: busy, not a missing blob */
    g_bus_busy = true;
    upload("def f(bp):\n    bp.gpio(1).high()\n", false, &rc);
    CHECK(rc < 0 && g_fail.kind == SEQ_X_BUS && strstr(g_fail.msg, "a capture is running"), "bus busy: %d %d %s", rc, g_fail.kind, g_fail.msg);
    g_bus_busy = false;
}

static unsigned samples, starts, stops;
static uint64_t first_t0;
static int trace_cap(void *ctx, int op, seq_cap_t *c) {
    (void)ctx;
    if (op == SEQ_CAP_POLL) c->la_got = c->la_n;
    return 0;
}
static int trace_exec(void *ctx, const seq_frame_t *frame) { (void)ctx; (void)frame; return 0; }
static int trace_start(int rail, uint32_t id, char *why, size_t cap) {
    (void)why; (void)cap;
    CHECK(rail == 1 && id != 0, "power rail and run id");
    starts++;
    return 0;
}
static void trace_stop(uint64_t t0) { first_t0 = t0; stops++; }
static bool trace_poll(void) {
    samples++;
    g_clock += SEQ_TICKS_PER_S * 750 / 1000000;
    return true;
}
static void test_trace(void) {
    int rc;
    g_clock = 10000;
    upload("def f(bp):\n    sleep(20 * ms)\n    bp.ping()\n", false, &rc);
    CHECK(!rc, "trace compile");
    seq_ports_t ports = k_ports;
    ports.cap = trace_cap;
    ports.split_exec = trace_exec;
    ports.power_start = trace_start;
    ports.power_poll = trace_poll;
    ports.power_end = trace_stop;
    for (int async = 0; async <= 1; async++) {
        char req[180];
        snprintf(req, sizeof(req), "{\"op\":\"run\",\"cmd\":\"sequence\",\"async\":%s,\"capture\":{\"la\":[1],\"power\":\"5v\"}}", async ? "true" : "false");
        bp_emit_t e;
        bp_emit_init(&e, g_reply, sizeof(g_reply));
        samples = 0;
        rc = seq_cmd(&ports, 1, req, &e, &g_fail);
        CHECK(!rc, "trace refused: %s %s", g_fail.msg, g_fail.err.msg);
        for (int i = 0; i < 80 && seq_cmd_running(); i++) if (!seq_cmd_poll(&ports)) p_idle();
        CHECK(!seq_cmd_running() && starts == (unsigned)async + 1 && starts == stops, "balanced trace");
        CHECK(samples && first_t0 && first_t0 < p_now_us(), "trace anchored at body t0");
    }
    /* A dense run never grants the sampler a slot, even when a reading is due. */
    upload("def f(bp):\n    bp.ping()\n    sleep(50 * us)\n    bp.ping()\n", false, &rc);
    samples = 0;
    bp_emit_t e;
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    rc = seq_cmd(&ports, 1, "{\"op\":\"run\",\"capture\":{\"la\":[1],\"power\":\"5v\"}}", &e, &g_fail);
    CHECK(!rc && starts == 3 && stops == 3 && samples == 0, "no reads inside a dense stretch");
    bp_emit_init(&e, g_reply, sizeof(g_reply));
    rc = seq_cmd(&ports, 1, "{\"op\":\"run\",\"capture\":{\"la\":[1],\"power\":\"3v3\"}}", &e, &g_fail);
    CHECK(rc < 0 && starts == 3, "refuse unmetered rail before sampler start");
}

int main(void)
{
    g_clock = 0x1000;
    test_flow();
    test_errors();
    test_async();
    test_link();
    test_origin_drop();
    test_utf8_and_hash();
    test_timeline();
    test_review();
    test_trace();
    seq_cmd_reset(&k_ports);
    CHECK(g_live == 0, "leak %u", g_live);
    if (fails) { printf("test_seq_cmd: %d FAILED\n", fails); return 1; }
    printf("test_seq_cmd: all checks passed\n");
    return 0;
}
