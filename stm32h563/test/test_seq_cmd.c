/*
 * test_seq_cmd.c — the `sequence` command end to end against fake ports: chunked compile, dry run,
 * run (sync and async), status, abort, result chunks, and every failure kind.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "seq_cmd.h"
#include "b64url.h"
#include "cmd_gate.h"
#include "bp_json.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static uint64_t g_clock;
static unsigned g_ncalls;
static int g_last_conn;
static bool g_no_blob;
static unsigned g_live;

static int p_compile(const char *src, size_t len, int32_t lo, uint8_t *out, size_t cap, size_t *ol, seq_err_t *err)
{
    static _Alignas(8) uint8_t work[SEQ_CC_WORK + 64];
    if (g_no_blob) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "the xip_seq blob is missing"); return SEQ_PORT_NO_BLOB; }
    return seq_compile(work, sizeof(work), src, len, lo, out, cap, ol, err);
}
static void p_exec(int conn, const char *json, char *reply, size_t cap)
{
    (void)json; g_last_conn = conn; g_ncalls++; g_clock += 2500;
    snprintf(reply, cap, strstr(json, "adc_read") ? "{\"status\":\"ok\",\"data\":{\"mv\":1500}}\n" : "{\"status\":\"ok\"}\n");
}
static bool p_gate(int conn, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{ (void)conn; (void)json; if (!strcmp(verb, "dac_out")) { snprintf(code, cc, "BP0031"); snprintf(why, wc, "limits"); return false; } return true; }
static uint32_t p_ticks(void) { g_clock += 1000; return (uint32_t)g_clock; }
static int g_close_after, g_close_conn;   /* the net task's close, during a sync run's idle calls */
static void p_idle(void) { g_clock += SEQ_TICKS_PER_S / 1000; if (g_close_after > 0 && --g_close_after == 0) seq_link_lost(g_close_conn); }
static int p_wire(const char *n, char *o, size_t c) { if (!strcmp(n, "WAKE")) { snprintf(o, c, "3"); return 0; } return -1; }
static void *p_alloc(size_t n) { g_live++; return calloc(1, n); }
static void p_free(void *p) { if (p) g_live--; free(p); }
static size_t p_result(const seq_run_t *r, char *out, size_t cap) { return seq_result_json(r, out, cap); }
int (*seq_cmd_serve_hook(void))(void *);   /* seq_cmd.c, built with SEQ_CMD_TEST */
static unsigned g_serves; static int g_serve_skip = -1;
static int p_serve(int skip) { g_serves++; g_serve_skip = skip; return 0; }
static const seq_ports_t k_ports = { .compile = p_compile, .prepare = seq_prepare, .result = p_result, .exec = p_exec, .gate = p_gate, .ticks = p_ticks,
                                     .idle = p_idle, .serve = p_serve, .wire = p_wire, .alloc = p_alloc, .release = p_free };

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

int main(void)
{
    g_clock = 0x1000;
    test_flow();
    test_errors();
    test_async();
    test_link();
    test_origin_drop();
    test_utf8_and_hash();
    seq_cmd_reset(&k_ports);
    CHECK(g_live == 0, "leak %u", g_live);
    if (fails) { printf("test_seq_cmd: %d FAILED\n", fails); return 1; }
    printf("test_seq_cmd: all checks passed\n");
    return 0;
}
