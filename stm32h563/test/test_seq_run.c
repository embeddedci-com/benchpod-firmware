/*
 * test_seq_run.c — prepare and executor of timed sequences against a fake clock and a fake command
 * table: argument binding and wiring names, the JSON each call becomes, gate refusals before anything
 * moves, step times, a fault in the body (finally still runs), abort, long runs across counter wraps.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "seq_run.h"
#include "seq_builtins.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---- fakes ---- */
typedef struct { char json[400]; uint64_t at; } call_t;
static call_t g_calls[64];
static unsigned g_ncalls;
static uint64_t g_clock;               /* ticks, 64 bits; the hook returns the low 32 */
static const char *g_fail_verb;        /* exec answers with an error for this verb */
static const char *g_gate_refuse;      /* the gate refuses this verb */
static int g_abort_after;              /* abort once this many calls ran (0 = never) */
static unsigned g_alloc_live;

static void f_exec(void *c, const char *json, char *reply, size_t cap)
{
    (void)c;
    g_clock += 2500;
    CHECK(g_ncalls < 64, "too many calls");
    snprintf(g_calls[g_ncalls].json, sizeof(g_calls[0].json), "%s", json);
    g_calls[g_ncalls++].at = g_clock;
    if (g_fail_verb && strstr(json, g_fail_verb)) snprintf(reply, cap, "{\"status\":\"error\",\"code\":\"BP0012\",\"message\":\"nope\"}\n");
    else if (strstr(json, "\"adc_read\"")) snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"mv\":3300.0}}\n");
    else if (strstr(json, "\"mode\":\"input\"")) snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"levels\":4}}\n");
    else snprintf(reply, cap, "{\"status\":\"ok\"}\n");
}
static bool f_gate(void *c, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{
    (void)c; (void)json;
    if (g_gate_refuse && !strcmp(verb, g_gate_refuse)) { snprintf(code, cc, "BP0025"); snprintf(why, wc, "needs the lease"); return false; }
    return true;
}
static uint32_t f_ticks(void *c) { (void)c; g_clock += 1000; return (uint32_t)g_clock; }
static void f_idle(void *c) { (void)c; g_clock += SEQ_TICKS_PER_S / 1000; }
static bool f_aborted(void *c) { (void)c; return g_abort_after && g_ncalls >= (unsigned)g_abort_after; }
static int f_wire(void *c, const char *name, char *out, size_t cap)
{
    (void)c;
    if (!strcmp(name, "WAKE")) { snprintf(out, cap, "LA5"); return 0; }
    if (!strcmp(name, "supply")) { snprintf(out, cap, "3v3"); return 0; }
    return -1;
}
static void *f_alloc(size_t n) { g_alloc_live++; return calloc(1, n); }
static void f_free(void *p) { if (p) g_alloc_live--; free(p); }

static const seq_hooks_t k_hooks = { NULL, f_exec, f_gate, f_ticks, f_idle, f_aborted, f_wire, f_alloc, f_free };

static _Alignas(8) uint8_t g_work[SEQ_CC_WORK + 64];
static uint8_t g_prog[SQ_PROG_MAX];
static size_t g_plen;

static void reset(void)
{
    g_ncalls = 0; g_clock = 0x1000; g_fail_verb = NULL; g_gate_refuse = NULL; g_abort_after = 0;
}

static void compile(const char *src)
{
    seq_err_t e;
    int rc = seq_compile(g_work, sizeof(g_work), src, strlen(src), 0, g_prog, sizeof(g_prog), &g_plen, &e);
    CHECK(rc == 0, "compile: %s", e.msg);
}

static double us(uint64_t t0, uint64_t t1) { return (double)(t1 - t0) * 1e6 / (double)SEQ_TICKS_PER_S; }

static const char *k_boot =
    "def boot(bp, pin=\"WAKE\", hold=5 * ms, n=2):\n"
    "    with setup():\n"
    "        bp.power_on()\n"
    "    try:\n"
    "        bp.gpio(pin).high()\n"
    "        sleep(hold)\n"
    "        v = bp.adc_read(\"ext\")\n"
    "        check(v > 3.0, \"low rail\")\n"
    "        at(20 * ms)\n"
    "        bp.gpio(pin).pulse(100 * us, n)\n"
    "        return v\n"
    "    finally:\n"
    "        bp.gpio(pin).low()\n"
    "        sleep(1 * ms)\n"
    "        bp.power_off()\n";

static void test_run_ok(void)
{
    reset();
    compile(k_boot);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{\"hold\":0.002}", &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    CHECK(g_ncalls == 0, "prepare must not run anything");
    seq_run_sync(&r);
    CHECK(g_ncalls == 6, "calls %u", g_ncalls);
    CHECK(strstr(g_calls[0].json, "\"target_power\"") && strstr(g_calls[0].json, "\"supply\":\"3v3\"") &&
          strstr(g_calls[0].json, "\"enabled\":true"), "power_on: %s", g_calls[0].json);
    CHECK(strstr(g_calls[1].json, "\"la\":5") && strstr(g_calls[1].json, "\"level\":1"), "gpio high: %s", g_calls[1].json);
    CHECK(strstr(g_calls[3].json, "\"la_step\"") && strstr(g_calls[3].json, "\"delay_us\":100") && strstr(g_calls[3].json, "\"steps\":2"),
          "pulse: %s", g_calls[3].json);
    /* the body's t0 is its first call; the adc read is at +2 ms (the run args), the pulse at +20 ms */
    CHECK(us(g_calls[1].at, g_calls[2].at) > 1990 && us(g_calls[1].at, g_calls[2].at) < 2100, "adc at %.1f us", us(g_calls[1].at, g_calls[2].at));
    CHECK(us(g_calls[1].at, g_calls[3].at) > 19990 && us(g_calls[1].at, g_calls[3].at) < 20100, "pulse at %.1f us", us(g_calls[1].at, g_calls[3].at));
    /* finally: low at its start, power off 1 ms later */
    CHECK(us(g_calls[4].at, g_calls[5].at) > 990 && us(g_calls[4].at, g_calls[5].at) < 1100, "finally spacing %.1f", us(g_calls[4].at, g_calls[5].at));
    CHECK(strcmp(seq_run_status(&r), "done") == 0, "status %s", seq_run_status(&r));
    CHECK(r.result && strstr(r.result, "\"value\":3.3"), "result: %s", r.result ? r.result : "(none)");
    CHECK(r.result && strstr(r.result, "\"faults\":[]"), "fault");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_fault(void)
{
    reset();
    compile(k_boot);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "prepare: %s", e.msg);
    g_fail_verb = "adc_read";
    seq_run_sync(&r);
    /* body stops at the failed read, finally runs (low + power off) */
    CHECK(g_ncalls == 5, "calls %u", g_ncalls);
    CHECK(strcmp(seq_run_status(&r), "failed") == 0, "status");
    CHECK(strstr(r.result, "\"cat\":\"step_error\"") && strstr(r.result, "BP0012"), "code in result: %s", r.result);
    seq_run_free(&r);

    /* a failed check is a fault too, and the finally still runs */
    reset();
    compile("def f(bp):\n    try:\n        check(1 > 2, \"never\")\n        bp.ping()\n    finally:\n        bp.gpio(1).low()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "prepare");
    seq_run_sync(&r);
    CHECK(g_ncalls == 1 && strstr(g_calls[0].json, "\"level\":0"), "finally after check: %u", g_ncalls);
    CHECK(strstr(r.result, "check failed: never"), "message: %s", r.result);
    seq_run_free(&r);

    /* a failed setup: the body and the finally do not run */
    reset();
    compile("def f(bp):\n    with setup():\n        bp.ping()\n    try:\n        bp.gpio(1).high()\n    finally:\n        bp.gpio(1).low()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "prepare");
    g_fail_verb = "ping";
    seq_run_sync(&r);
    CHECK(g_ncalls == 1, "setup failure ran %u calls", g_ncalls);
    seq_run_free(&r);
}

static void test_abort(void)
{
    reset();
    compile(k_boot);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "prepare");
    g_abort_after = 3;      /* after power_on, gpio high, adc read */
    seq_run_sync(&r);
    CHECK(strcmp(seq_run_status(&r), "aborted") == 0, "status %s", seq_run_status(&r));
    CHECK(g_ncalls == 5, "finally ran after abort: %u calls", g_ncalls);
    CHECK(strstr(g_calls[3].json, "\"level\":0") && strstr(g_calls[4].json, "\"enabled\":false"), "finally commands");
    seq_run_free(&r);
}

static void test_prepare_errors(void)
{
    seq_run_t r; seq_err_t e;
    reset();
    compile(k_boot);
    g_gate_refuse = "la_step";
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_STEP, "gate: %d", e.code);
    CHECK(strcmp(e.bp, "BP0025") == 0 && e.step >= 0 && e.line == 10, "bp %s step %d line %d", e.bp, e.step, e.line);
    CHECK(g_ncalls == 0 && g_alloc_live == 0, "nothing ran, nothing leaked (%u)", g_alloc_live);

    g_gate_refuse = NULL;
    compile("def f(bp):\n    bp.set_la_voltage(3.3)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_NOT_TIMED, "S step: %d %s", e.code, e.msg);
    compile("def f(bp):\n    with setup():\n        bp.set_la_voltage(3.3)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "S in setup: %s", e.msg);
    seq_run_free(&r);

    compile("def f(bp):\n    sleep(10 * ms)\n    at(5 * ms)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_TIME_BACKWARDS, "backwards: %d", e.code);
    compile("def f(bp):\n    sleep(7200)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_TOO_LONG, "too long: %d", e.code);
    compile("def f(bp):\n    sleep(1800)\n    sleep(1800)\n    sleep(1800)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_TOO_LONG, "sum too long: %d", e.code);
    compile("def f(bp):\n    sleep(-1)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_BAD_ARG, "negative: %d", e.code);
    compile("def f(bp):\n    bp.gpio(\"NOPE\").high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "NOPE"), "unknown pin: %s", e.msg);
    compile("def f(bp):\n    bp.gpio(99).high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_BAD_ARG, "pin range: %s", e.msg);
    compile("def f(bp):\n    bp.adc_read(\"nope\")\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "one of"), "values: %s", e.msg);
    compile("def f(bp, x):\n    bp.gpio(1).set(x)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "needs the argument"), "missing param: %s", e.msg);
    compile("def f(bp):\n    v = bp.adc_read(\"ext\")\n    bp.gpio(1).set(v)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "result"), "deferred: %s", e.msg);
    /* a program for another table */
    compile("def f(bp):\n    pass\n");
    g_prog[4] ^= 0xff;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == SEQ_E_TABLE, "hash: %d", e.code);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_requests(void)
{
    seq_run_t r; seq_err_t e;
    reset();
    compile("def f(bp):\n    bp.spi.xfer(b\"\\x01\\xff\")\n    bp.can.write(0x123, [1, 2, 3])\n    bp.gpio(\"LA7\").high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_ncalls == 3, "calls %u", g_ncalls);
    CHECK(strstr(g_calls[0].json, "\"spi_xfer\"") && strstr(g_calls[0].json, "\"tx\":\"Af8\"") && strstr(g_calls[0].json, "\"cs\":\"release\""), "spi: %s", g_calls[0].json);
    CHECK(strstr(g_calls[1].json, "\"id\":291"), "can: %s", g_calls[1].json);
    CHECK(strstr(g_calls[2].json, "\"la\":7"), "LA7: %s", g_calls[2].json);
    seq_run_free(&r);
}

/* A run longer than the 32-bit counter's 17 s wrap. */
static void test_long(void)
{
    seq_run_t r; seq_err_t e;
    reset();
    g_clock = 0xFFFF0000ull;      /* the counter wraps soon after the start */
    compile("def f(bp):\n    bp.gpio(1).high()\n    sleep(30)\n    bp.gpio(1).low()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &e) == 0, "prepare");
    seq_run_sync(&r);
    CHECK(g_ncalls == 2, "calls");
    double d = us(g_calls[0].at, g_calls[1].at);
    CHECK(d > 29999000 && d < 30010000, "30 s run measured %.0f us", d);
    seq_run_free(&r);
}

int main(void)
{
    test_run_ok();
    test_fault();
    test_abort();
    test_prepare_errors();
    test_requests();
    test_long();
    if (fails) { printf("test_seq_run: %d FAILED\n", fails); return 1; }
    printf("test_seq_run: all checks passed\n");
    return 0;
}
