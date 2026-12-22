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
#include "dut_supply.h"
#include "board_caps.h"
#include "board_rev.h"
#include "stm32h5xx_hal.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---- fakes ---- */
typedef struct { char json[400]; uint64_t at; } call_t;
static call_t g_calls[512];
static unsigned g_ncalls;
static uint64_t g_clock;               /* ticks, 64 bits; the hook returns the low 32 */
static const char *g_fail_verb;        /* exec answers with an error for this verb */
static const char *g_gate_refuse;      /* the gate refuses this verb */
static int g_abort_after;              /* abort once this many calls ran (0 = never) */
static unsigned g_alloc_live;
static uint64_t g_read_cost;           /* extra ticks a gpio read takes (the unsplit handler: about 370 us) */
static uint64_t g_adc_cost;            /* extra ticks an adc_read takes (the handler settling a path it routed) */
static uint64_t g_adc_at;              /* nonzero: the ADC reads 500 mV before this tick, 2000 mV from it (else 3300) */

/* The J1 supplies: with g_j1 set, target_power 3v3 and 1v8 switch the real dut_supply.c on fake pins, with the
   handler's refusal (BP0122). */
static bool g_j1;
GPIO_TypeDef shim_gpiob, shim_gpioc, shim_gpioe;
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint32_t pin, GPIO_PinState s) { (void)port; (void)pin; (void)s; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) { (void)port; (void)init; }
uint32_t HAL_GetTick(void) { return (uint32_t)(g_clock / (SEQ_TICKS_PER_S / 1000)); }
static bool j1_exec(const char *json, char *reply, size_t cap)
{
    const bool v3 = strstr(json, "\"supply\":\"3v3\"") != NULL;
    if (!g_j1 || !strstr(json, "\"target_power\"") || (!v3 && !strstr(json, "\"supply\":\"1v8\""))) return false;
    const char *d = strstr(json, "\"delay_ms\":");
    const int rc = dut_supply_schedule(v3 ? DUT_SUPPLY_3V3 : DUT_SUPPLY_1V8, strstr(json, "\"enabled\":true") != NULL,
                                       d ? (uint32_t)strtoul(d + 11, NULL, 10) : 0u);
    if (rc == DUT_SUPPLY_BLOCKED) snprintf(reply, cap, "{\"status\":\"error\",\"code\":\"BP0122\",\"message\":\"interlock\"}\n");
    else snprintf(reply, cap, "{\"status\":\"ok\"}\n");
    return true;
}

static void f_exec(void *c, const char *json, char *reply, size_t cap)
{
    (void)c;
    g_clock += 2500;
    if (!strcmp(json, "{\"cmd\":\"gpio\"}")) g_clock += g_read_cost;
    if (strstr(json, "\"adc_read\"")) g_clock += g_adc_cost;
    CHECK(g_ncalls < 512, "too many calls");
    if (g_ncalls >= 512) return;
    snprintf(g_calls[g_ncalls].json, sizeof(g_calls[0].json), "%s", json);
    g_calls[g_ncalls++].at = g_clock;
    if (j1_exec(json, reply, cap)) return;
    if (g_fail_verb && strstr(json, g_fail_verb)) snprintf(reply, cap, "{\"status\":\"error\",\"code\":\"BP0012\",\"message\":\"nope\"}\n");
    else if (strstr(json, "\"adc_read\"")) snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"mv\":%s}}\n", !g_adc_at ? "3300.0" : g_clock < g_adc_at ? "500.0" : "2000.0");
    else if (strstr(json, "\"mode\":\"input\"") || !strcmp(json, "{\"cmd\":\"gpio\"}")) snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"levels\":4}}\n");
    else if (strstr(json, "\"power_status\"")) snprintf(reply, cap, "{\"status\":\"ok\",\"data\":{\"internal\":{\"ok\":true,\"bus_mv\":4902,\"current_ua\":%u},\"note\":\"a}b\"}}\n", 100u + g_ncalls);
    else snprintf(reply, cap, "{\"status\":\"ok\"}\n");
}
static bool f_gate(void *c, const char *verb, const char *json, char *code, size_t cc, char *why, size_t wc)
{
    (void)c; (void)json;
    if (g_gate_refuse && !strcmp(verb, g_gate_refuse)) { snprintf(code, cc, "BP0025"); snprintf(why, wc, "needs the lease"); return false; }
    return true;
}
static uint32_t f_ticks(void *c) { (void)c; g_clock += 1000; return (uint32_t)g_clock; }
static unsigned g_idles;
static void f_idle(void *c) { (void)c; g_idles++; g_clock += SEQ_TICKS_PER_S / 1000; }
static bool f_aborted(void *c) { (void)c; return g_abort_after && g_ncalls >= (unsigned)g_abort_after; }
static int f_wire(void *c, const char *name, char *out, size_t cap)
{
    (void)c;
    if (!strcmp(name, "WAKE")) { snprintf(out, cap, "LA5"); return 0; }
    if (!strcmp(name, "supply")) { snprintf(out, cap, "3v3"); return 0; }
    /* as a profile sent by the SDK: numbers as JSON gives them */
    if (!strcmp(name, "uart_rx")) { snprintf(out, cap, "LA3"); return 0; }
    if (!strcmp(name, "uart_tx")) { snprintf(out, cap, "4"); return 0; }
    if (!strcmp(name, "uart_baud")) { snprintf(out, cap, "115200.0"); return 0; }
    return -1;
}
static void *f_alloc(size_t n) { g_alloc_live++; return calloc(1, n); }
static void f_free(void *p) { if (p) g_alloc_live--; free(p); }

/* The soft UART: g_uart_rx comes in g_uart_chunk bytes a read; busy: a session holds it. */
static const char *g_uart_rx;
static size_t g_uart_at, g_uart_chunk = 3;
static int g_uart_busy, g_uart_armed, g_uart_ends;
static int f_uart(void *c, int op, unsigned rx, unsigned tx, uint32_t baud, uint8_t *buf, size_t cap)
{
    (void)c; (void)rx; (void)tx; (void)baud;
    if (op == SEQ_UART_CHECK) return g_uart_busy ? -1 : 0;
    if (op == SEQ_UART_BEGIN) { g_uart_armed = 1; g_uart_at = 0; return 0; }
    if (op == SEQ_UART_END) { g_uart_armed = 0; g_uart_ends++; return 0; }
    g_clock += 500;
    size_t n = g_uart_rx ? strlen(g_uart_rx + g_uart_at) : 0;
    if (n > g_uart_chunk) n = g_uart_chunk;
    if (n > cap) n = cap;
    memcpy(buf, g_uart_rx + g_uart_at, n);
    g_uart_at += n;
    return (int)n;
}

/* The CAN receive ring: frames that arrive g_can_dt[k] ticks after the wait begins (a frame "before" is in the ring
   already at BEGIN and is dropped); off: CAN not started. */
typedef struct { uint32_t id; uint8_t ext, n; uint8_t d[8]; int64_t dt; } can_t;
static can_t g_can[4];
static unsigned g_ncan, g_can_next;
static int g_can_off;
static uint64_t g_can_t0;
static int f_can(void *c, int op, uint8_t *buf, size_t cap)
{
    (void)c;
    if (op == SEQ_UART_BEGIN) {
        if (g_can_off) return -1;
        g_can_t0 = g_clock;
        g_can_next = 0;
        while (g_can_next < g_ncan && g_can[g_can_next].dt < 0) g_can_next++;   /* received before: dropped */
        return 0;
    }
    g_clock += 300;
    if (op != SEQ_UART_READ || g_can_next >= g_ncan || g_clock < g_can_t0 + (uint64_t)g_can[g_can_next].dt || cap < 14u) return 0;
    const can_t *f = &g_can[g_can_next++];
    memcpy(buf, &f->id, 4);
    buf[4] = f->ext; buf[5] = f->n;
    memcpy(buf + 6, f->d, f->n);
    return 6 + f->n;
}

static size_t f_result(void *ctx, const seq_run_t *r, char *out, size_t cap) { (void)ctx; return seq_result_json(r, out, cap); }
static const seq_hooks_t k_hooks = { .exec = f_exec, .gate = f_gate, .ticks = f_ticks, .idle = f_idle, .aborted = f_aborted, .wire = f_wire, .uart = f_uart,
                                     .can = f_can, .alloc = f_alloc, .release = f_free, .result = f_result };

static _Alignas(8) uint8_t g_work[SEQ_CC_WORK + 64];
static uint8_t g_prog[SQ_PROG_MAX];
static size_t g_plen;

static void reset(void)
{
    g_ncalls = 0; g_idles = 0; g_clock = 0x1000; g_fail_verb = NULL; g_gate_refuse = NULL; g_abort_after = 0;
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
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{\"hold\":0.002}", NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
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

/* The pod's profile (h.wire_profile, the seqp image's seq_pod_wire) answers what the run's map (h.wire) does not. */
static int f_wire_map(void *c, const char *name, char *out, size_t cap)
{
    (void)c;
    if (!strcmp(name, "supply")) { snprintf(out, cap, "3v3"); return 0; }
    return -1;
}
static unsigned g_profile_asks;
static int f_wire_profile(const char *name, char *out, size_t cap)
{
    g_profile_asks++;
    if (!strcmp(name, "WAKE")) { snprintf(out, cap, "LA7"); return 0; }
    if (!strcmp(name, "supply")) { snprintf(out, cap, "5v"); return 0; }
    return -1;
}

static void test_wire_profile(void)
{
    reset();
    compile(k_boot);
    seq_hooks_t h = k_hooks;
    h.wire = f_wire_map;
    h.wire_profile = f_wire_profile;
    g_profile_asks = 0;
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    CHECK(g_profile_asks > 0, "the profile was never asked");
    CHECK(strstr(g_calls[0].json, "\"supply\":\"3v3\""), "the run's map wins: %s", g_calls[0].json);
    CHECK(strstr(g_calls[1].json, "\"la\":7"), "WAKE from the profile: %s", g_calls[1].json);
    seq_run_free(&r);
    /* neither knows the name: refused at prepare */
    reset();
    compile("def f(bp, pin=\"NOPE\"):\n    bp.gpio(pin).high()\n");
    CHECK(seq_prepare(&r, &h, g_prog, g_plen, NULL, NULL, &e) != 0, "an unknown name must be refused");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* bp.power_on of the second J1 supply: the step fails, the first stays on until finally. */
static void test_j1_interlock(void)
{
    static const char k_both[] = "def f(bp):\n    try:\n        bp.power_on(\"3v3\")\n        bp.power_on(\"1v8\")\n        bp.ping()\n"
                                 "    finally:\n        bp.power_status()\n";
    static const char k_delay[] = "def f(bp):\n    try:\n        bp.power_on(\"3v3\", delay=0.5)\n        bp.power_on(\"1v8\")\n        bp.ping()\n"
                                  "    finally:\n        bp.power_off(\"3v3\")\n";
    static const char k_swap[] = "def f(bp):\n    try:\n        bp.power_on(\"3v3\")\n        bp.power_off(\"3v3\")\n        bp.power_on(\"1v8\")\n"
                                 "    finally:\n        bp.power_status()\n";
    seq_run_t r; seq_err_t e;
    board_caps_init(BOARD_REV_V4);
    dut_supply_init();
    g_j1 = true;

    reset(); compile(k_both);
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(!strcmp(seq_run_status(&r), "failed") && strstr(r.result, "\"cat\":\"step_error\"") && strstr(r.result, "BP0122"), "both: %s", r.result);
    CHECK(dut_supply_get(DUT_SUPPLY_3V3) && !dut_supply_get(DUT_SUPPLY_1V8), "only the first one is on");
    CHECK(g_ncalls == 3 && !strstr(g_calls[2].json, "ping"), "the body stopped: %u", g_ncalls);
    seq_run_free(&r);
    dut_supply_set(DUT_SUPPLY_3V3, false);

    reset(); compile(k_delay);
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(strstr(r.result, "BP0122") && !dut_supply_get(DUT_SUPPLY_1V8), "delayed first: %s", r.result);
    seq_run_free(&r);

    reset(); compile(k_swap);
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(!strcmp(seq_run_status(&r), "done") && !dut_supply_get(DUT_SUPPLY_3V3) && dut_supply_get(DUT_SUPPLY_1V8), "one after the other: %s", r.result);
    seq_run_free(&r);
    dut_supply_set(DUT_SUPPLY_1V8, false);

    dut_supply_allow_both(true);   /* as j1_apply.c does for a profile that enables both */
    reset(); compile(k_both);
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(!strcmp(seq_run_status(&r), "done") && dut_supply_get(DUT_SUPPLY_3V3) && dut_supply_get(DUT_SUPPLY_1V8), "override: %s", r.result);
    seq_run_free(&r);
    g_j1 = false;
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_fault(void)
{
    reset();
    compile(k_boot);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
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
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare");
    seq_run_sync(&r);
    CHECK(g_ncalls == 1 && strstr(g_calls[0].json, "\"level\":0"), "finally after check: %u", g_ncalls);
    CHECK(strstr(r.result, "check failed: never"), "message: %s", r.result);
    seq_run_free(&r);

    /* a failed setup: the body does not run; finally does (setup may have changed state) */
    reset();
    compile("def f(bp):\n    with setup():\n        bp.ping()\n    try:\n        bp.gpio(1).high()\n    finally:\n        bp.gpio(1).low()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare");
    g_fail_verb = "ping";
    seq_run_sync(&r);
    CHECK(g_ncalls == 2, "setup failure ran %u calls (setup + finally)", g_ncalls);
    seq_run_free(&r);
}

static void test_abort(void)
{
    reset();
    compile(k_boot);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare");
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
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_STEP, "gate: %d", e.code);
    CHECK(strcmp(e.bp, "BP0025") == 0 && e.step >= 0 && e.line == 10, "bp %s step %d line %d", e.bp, e.step, e.line);
    CHECK(g_ncalls == 0 && g_alloc_live == 0, "nothing ran, nothing leaked (%u)", g_alloc_live);

    g_gate_refuse = NULL;
    compile("def f(bp):\n    bp.set_la_voltage(3.3)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_NOT_TIMED, "S step: %d %s", e.code, e.msg);
    compile("def f(bp):\n    with setup():\n        bp.set_la_voltage(3.3)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "S in setup: %s", e.msg);
    seq_run_free(&r);

    compile("def f(bp):\n    sleep(10 * ms)\n    at(5 * ms)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_TIME_BACKWARDS, "backwards: %d", e.code);
    compile("def f(bp):\n    sleep(7200)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_TOO_LONG, "too long: %d", e.code);
    compile("def f(bp):\n    sleep(1800)\n    sleep(1800)\n    sleep(1800)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_TOO_LONG, "sum too long: %d", e.code);
    compile("def f(bp):\n    sleep(-1)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG, "negative: %d", e.code);
    compile("def f(bp):\n    bp.gpio(\"NOPE\").high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "NOPE"), "unknown pin: %s", e.msg);
    compile("def f(bp):\n    bp.gpio(99).high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG, "pin range: %s", e.msg);
    compile("def f(bp):\n    bp.adc_read(\"nope\")\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "one of"), "values: %s", e.msg);
    compile("def f(bp, x):\n    bp.gpio(1).set(x)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "needs the argument"), "missing param: %s", e.msg);
    compile("def f(bp):\n    v = bp.adc_read(\"ext\")\n    bp.gpio(v).high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "only a number"), "deferred pin: %s", e.msg);
    /* timeout_s out of range or not a number is refused, not replaced by 60 s */
    static const char *const k_bad_to[] = { "{\"timeout_s\":900}", "{\"timeout_s\":0}", "{\"timeout_s\":-1}", "{\"timeout_s\":NaN}", "{\"timeout_s\":\"x\"}" };
    for (unsigned i = 0; i < sizeof(k_bad_to) / sizeof(k_bad_to[0]); i++) {
        seq_opts_t o;
        memset(&o, 0, sizeof(o));
        o.run_json = k_bad_to[i];
        compile("def f(bp):\n    bp.ping()\n");
        CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &o, &e) == SEQ_E_OPTS && strstr(e.msg, "timeout_s"), "%s: %d %s", k_bad_to[i], e.code, e.msg);
    }
    {
        seq_opts_t o;
        memset(&o, 0, sizeof(o));
        o.run_json = "{\"timeout_s\":600}";
        CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &o, &e) == 0 && r.timeout_ticks == 600ull * SEQ_TICKS_PER_S, "timeout_s 600: %s", e.msg);
        seq_run_free(&r);
        o.run_json = "{\"timeout_s\":null}";
        CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, &o, &e) == 0 && r.timeout_ticks == 60ull * SEQ_TICKS_PER_S, "timeout_s null: %s", e.msg);
        seq_run_free(&r);
    }
    /* a program for another table */
    compile("def f(bp):\n    pass\n");
    g_prog[4] ^= 0xff;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_TABLE, "hash: %d", e.code);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_requests(void)
{
    seq_run_t r; seq_err_t e;
    reset();
    compile("def f(bp):\n    bp.spi.xfer(b\"\\x01\\xff\")\n    bp.can.write(0x123, [1, 2, 3])\n    bp.gpio(\"LA7\").high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare: %s", e.msg);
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
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare");
    seq_run_sync(&r);
    CHECK(g_ncalls == 2, "calls");
    double d = us(g_calls[0].at, g_calls[1].at);
    CHECK(d > 29999000 && d < 30010000, "30 s run measured %.0f us", d);
    seq_run_free(&r);
}

static int test_res(void *c, unsigned step, double *out)
{
    const seq_run_t *r = (const seq_run_t *)c;
    if (step >= r->nsteps || r->res[step].ran != 1) return -1;
    *out = r->res[step].value;
    return 0;
}

/* A check that depends on a read is evaluated by the executor's own small evaluator: it must agree with
   seq_eval.c (which prepare and the result use) on every operator. */
static void test_deferred_checks(void)
{
    static const char *const ex[] = {
        "v > 3.0", "v * 2 == 6.6", "round(v, 1) == 3.3", "abs(v - 5) < 2", "max(v, 4) > 3.9 and min(v, 1) < 2", "not v < 3",
        "v ** 2 // 3 % 5 >= 3", "(v + 1) / 2 < 2.1", "-v < 0", "round(v) == 3", "v % 2 > 1.2", "v == 3.3 or v > 100",
        "round(v * 100, -1) == 330", "v != 3.3", "v <= 3.3 and v >= 3.3", "min(1, 2, v) == 1", "v > 3 and v < 2",
    };
    for (unsigned i = 0; i < sizeof(ex) / sizeof(ex[0]); i++) {
        char src[200];
        snprintf(src, sizeof(src), "def f(bp):\n    v = bp.adc_read(\"ext\")\n    check(%s, \"m\")\n", ex[i]);
        reset();
        compile(src);
        seq_run_t r; seq_err_t e;
        CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare %s: %s", ex[i], e.msg);
        seq_run_sync(&r);
        int ck = -1;
        for (unsigned k = 0; k < r.nsteps; k++) if (r.steps[k].kind == SQ_K_CHECK) ck = (int)k;
        CHECK(ck >= 0, "no check step");
        if (ck >= 0) {
            const seq_env_t env = { r.prog, r.params, r.locals, r.nlocals, test_res, &r, NULL, NULL, 0 };
            seq_val_t v; char et[64];
            CHECK(seq_eval(&env, r.steps[ck].expr, &v, et, sizeof(et)) == SEQ_EV_OK, "seq_eval %s: %s", ex[i], et);
            CHECK((seq_truthy(&v) != 0) == !r.failed, "%s: seq_eval says %d, the executor %s", ex[i], seq_truthy(&v), r.failed ? "failed it" : "passed it");
        }
        seq_run_free(&r);
    }
    /* a check that does not depend on a read is settled in prepare (strings work there) */
    reset();
    compile("def f(bp, name=\"x\"):\n    check(name == \"x\", \"same\")\n    check(1 > 2, \"never\")\n");
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "prepare");
    CHECK((r.steps[0].flags & SEQ_PF_CK_KNOWN) && (r.steps[0].flags & SEQ_PF_CK_TRUE), "string check not settled");
    seq_run_sync(&r);
    CHECK(r.failed && strstr(r.result, "check failed: never"), "constant false check: %s", r.result ? r.result : "");
    seq_run_free(&r);
}

/* before_body: once, before t0, only for a run with LA-bank steps; never when setup failed. */
static unsigned g_before, g_before_calls_seen;
static void f_before(void *c) { (void)c; g_before++; g_before_calls_seen = g_ncalls; }
static void test_before_body(void)
{
    seq_hooks_t h = k_hooks;
    h.before_body = f_before;
    seq_run_t r; seq_err_t e;
    reset(); g_before = 0;
    compile(k_boot);
    CHECK(seq_prepare(&r, &h, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_before == 1, "before_body ran %u times", g_before);
    CHECK(g_before_calls_seen == 1, "before_body after %u calls (want after setup's power_on, before the body)", g_before_calls_seen);
    seq_run_free(&r);
    reset(); g_before = 0;
    compile("def f(bp):\n    bp.power_on()\n    sleep(1 * ms)\n    bp.power_off()\n");
    CHECK(seq_prepare(&r, &h, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_before == 0, "before_body ran for a program without LA steps");
    seq_run_free(&r);
    reset(); g_before = 0; g_fail_verb = "target_power";
    compile(k_boot);
    CHECK(seq_prepare(&r, &h, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_before == 0, "before_body ran after a failed setup");
    seq_run_free(&r);
}

static void test_bytes_args(void)
{
    reset();
    compile("def f(bp, d):\n    bp.i2c.write(0x50, d)\n    bp.i2c.write(0x51, b\"\\x01\\x02\\xff\")\n    bp.i2c.write(0x52, [1, 2, 3])\n");
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{\"d\":{\"b64\":\"AQID\"}}", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    CHECK(g_ncalls == 3, "calls %u", g_ncalls);
    CHECK(strstr(g_calls[0].json, "\"write\":\"AQID\""), "b64 arg: %s", g_calls[0].json);
    CHECK(strstr(g_calls[1].json, "\"write\":\"AQL_\""), "literal: %s", g_calls[1].json);
    CHECK(strstr(g_calls[2].json, "\"write\":\"AQID\""), "list: %s", g_calls[2].json);
    seq_run_free(&r);
    /* an array works for the same argument, and a bad b64 is refused */
    reset();
    compile("def f(bp, d):\n    bp.i2c.write(0x50, d)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{\"d\":[1,2,3]}", NULL, &e) == 0, "array arg: %s", e.msg);
    seq_run_free(&r);
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{\"d\":{\"b64\":\"!!\"}}", NULL, &e) != 0, "bad b64 accepted");
}

/* ---- phase 5: control flow ---- */

static int run_src(const char *src, seq_run_t *r)
{
    seq_err_t e;
    reset();
    compile(src);
    const int rc = seq_prepare(r, &k_hooks, g_prog, g_plen, NULL, NULL, &e);
    CHECK(rc == 0, "prepare: %s | %s", e.msg, e.fix);
    if (rc == 0) seq_run_sync(r);
    return rc;
}

/* A called function's block variables are free again after the call, but those its kept value reads (a value that is
   dropped frees them too) */
static void test_call_vars(void)
{
    seq_run_t r;
    char b[2400];
    size_t n = (size_t)snprintf(b, sizeof(b), "def cap(bp, v):\n    r = v\n    if v > 3:\n        r = 3\n    return r\n\n"
                                "def seq(bp, x=5, y=2):\n    a = cap(bp, x)\n    c = cap(bp, y)\n");
    for (int i = 0; i < 20; i++) n += (size_t)snprintf(b + n, sizeof(b) - n, "    cap(bp, %d)\n", i);
    snprintf(b + n, sizeof(b) - n, "    check(a == 3 and c == 2, \"values\")\n    bp.gpio(1).high()\n");
    if (run_src(b, &r) == 0) {
        CHECK(!r.failed && g_ncalls == 1, "call vars: failed %d calls %u %.300s", r.failed, g_ncalls, r.result);
        seq_run_free(&r);
    }
    /* round() of a number with no digits to drop is the number (Python), not infinity */
    if (run_src("def f(bp, n=1e300):\n    check(round(n, 15) == n and round(-n, 3) == -n and round(2.5) == 2, \"round\")\n    bp.gpio(1).high()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 1, "round: failed %d %.200s", r.failed, r.result);
        seq_run_free(&r);
    }
    /* no value: 30 calls of a function with a block variable */
    n = (size_t)snprintf(b, sizeof(b), "def pick(bp, v):\n    p = 1\n    if v > 3:\n        p = 2\n    bp.gpio(p).high()\n\ndef seq(bp, x=5):\n");
    for (int i = 0; i < 30; i++) n += (size_t)snprintf(b + n, sizeof(b) - n, "    pick(bp, x)\n");
    reset();
    compile(b);
}

static void test_flow_loop(void)
{
    seq_run_t r;
    /* 20 pulses 10 ms apart: the loop's back edge keeps the period, no drift */
    if (run_src("def f(bp):\n    for i in range(20):\n        bp.gpio(13).high()\n        sleep(10 * ms)\n    bp.ping()\n", &r) == 0) {
        CHECK(g_ncalls == 21, "calls %u", g_ncalls);
        /* the loop's entry is no decision (the first iteration as straight-line code): the first, best-effort call is
           as late as in the unrolled form (this clock charges 4 us a read), the back edges keep the plan */
        for (unsigned k = 1; k < 20 && k < g_ncalls; k++) {
            const double d = us(g_calls[k - 1].at, g_calls[k].at);
            CHECK(d > (k == 1 ? 9980 : 9995) && d < 10005, "period %u: %.2f us", k, d);
        }
        const double tot = us(g_calls[1].at, g_calls[19].at);
        CHECK(tot > 179995 && tot < 180005, "18 periods: %.2f us", tot);
        /* the last sleep is held: the ping comes 10 ms after the last pulse */
        const double d = us(g_calls[19].at, g_calls[20].at);
        CHECK(d > 9990 && d < 10100, "after the loop: %.2f us", d);
        CHECK(!r.failed && strstr(r.result, "\"iter\":[19]") && strstr(r.result, "\"iter\":[0]"), "occurrences: %.300s", r.result);
        seq_run_free(&r);
    }
    /* the loop variable in a check, continue and break */
    if (run_src("def f(bp):\n    for i in range(10):\n        if i == 2:\n            continue\n        if i == 5:\n            break\n"
                "        check(i != 2 and i < 5 and (i & 8) == 0, \"skip\")\n        bp.gpio(1).high()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 4, "calls %u failed %d: %s", g_ncalls, r.failed, r.result);
        seq_run_free(&r);
    }
    /* nested loops: iter has both */
    if (run_src("def f(bp):\n    for i in range(2, 8, 3):\n        for j in range(3, 0, -1):\n            check(j > 0, \"j\")\n            bp.gpio(1).high()\n", &r) == 0) {
        CHECK(g_ncalls == 6 && strstr(r.result, "\"iter\":[1,2]"), "nested: %u %.400s", g_ncalls, r.result);
        seq_run_free(&r);
    }
    /* an empty range skips the body */
    if (run_src("def f(bp, n=0):\n    for i in range(n):\n        bp.gpio(1).high()\n    bp.ping()\n", &r) == 0) {
        CHECK(g_ncalls == 1, "empty range: %u", g_ncalls);
        seq_run_free(&r);
    }
    /* past SEQ_OCC_MAX occurrences: the counts remain */
    if (run_src("def f(bp):\n    for i in range(200):\n        bp.gpio(1).high()\n        sleep(20 * us)\n", &r) == 0) {
        CHECK(g_ncalls == 200, "calls %u", g_ncalls);
        CHECK(strstr(r.result, "\"steps_truncated\":{\"dropped\":71") && strstr(r.result, "\"count\":200"), "truncated: %s", strstr(r.result, "steps_truncated") ? strstr(r.result, "steps_truncated") : r.result);
        seq_run_free(&r);
    }
    seq_err_t e;
    compile("def f(bp):\n    for i in range(200):\n        for j in range(100):\n            pass\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_TOO_LONG, "iterations: %d %s", e.code, e.msg);
    compile("def f(bp):\n    for i in range(3):\n        bp.gpio(i + 1).high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "only a number"), "loop var pin: %s", e.msg);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_flow_branch(void)
{
    seq_run_t r;
    /* the read (3.3 V) decides; the arm not taken leaves no step */
    if (run_src("def f(bp):\n    if bp.adc_read(\"ext\") > 3.0:\n        bp.gpio(1).high()\n    else:\n        bp.gpio(2).high()\n    bp.ping()\n", &r) == 0) {
        CHECK(g_ncalls == 3 && strstr(g_calls[1].json, "\"la\":1"), "then arm: %u %s", g_ncalls, g_calls[1].json);
        CHECK(!strstr(r.result, "\"i\":4,"), "the else arm's step is not in the result: %s", r.result);
        CHECK(strstr(r.result, "\"after_decision\":true"), "the then arm comes after the decision: %s", r.result);
        seq_run_free(&r);
    }
    if (run_src("def f(bp):\n    v = bp.adc_read(\"ext\")\n    if v > 5:\n        bp.gpio(1).high()\n    elif v > 3:\n        sleep(2 * ms)\n        bp.gpio(2).high()\n    else:\n        bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.ping()\n    return v\n", &r) == 0) {
        CHECK(g_ncalls == 3 && strstr(g_calls[1].json, "\"la\":2"), "elif arm: %u %s", g_ncalls, g_calls[1].json);
        const double d = us(g_calls[0].at, g_calls[1].at), d2 = us(g_calls[1].at, g_calls[2].at);
        CHECK(d > 1990 && d < 2100, "elif sleep %.1f", d);
        CHECK(d2 > 990 && d2 < 1100, "after the if %.1f", d2);
        CHECK(strstr(r.result, "\"value\":3.3"), "return: %s", r.result);
        seq_run_free(&r);
    }
    /* return inside an if ends the body; finally still runs */
    if (run_src("def f(bp, x=1):\n    try:\n        if x:\n            return 7\n        bp.gpio(1).high()\n    finally:\n        bp.gpio(2).low()\n", &r) == 0) {
        CHECK(g_ncalls == 1 && strstr(g_calls[0].json, "\"la\":2") && strstr(r.result, "\"value\":7"), "return: %u %s", g_ncalls, r.result);
        seq_run_free(&r);
    }
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_flow_wait(void)
{
    seq_run_t r;
    /* while in a deadline: LA1 reads 0 (levels 4 is LA3); the deadline ends the loop, no fault */
    if (run_src("def f(bp):\n    with deadline(2 * ms):\n        while bp.gpio(1).read() == 0:\n            sleep(100 * us)\n    bp.ping()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls >= 15 && g_ncalls <= 23 && strstr(g_calls[g_ncalls - 1].json, "ping"), "deadline: %u calls failed %d", g_ncalls, r.failed);
        CHECK(strstr(r.result, "\"cmd\":\"deadline\"") && strstr(r.result, "\"expired\":true"), "deadline result: %s", r.result);
        seq_run_free(&r);
    }
    if (run_src("def f(bp):\n    with deadline(1 * ms, fault=True):\n        while True:\n            sleep(100 * us)\n    bp.ping()\n", &r) == 0) {
        CHECK(r.failed && g_ncalls == 0 && strstr(r.result, "\"cat\":\"deadline\""), "deadline fault: %u %s", g_ncalls, r.result);
        seq_run_free(&r);
    }
    /* a polled wait that is met at once, one that times out */
    if (run_src("def f(bp):\n    bp.wait_for(bp.gpio(3).read() == 1, timeout=1 * ms)\n    bp.gpio(1).high()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 2 && strstr(r.result, "\"cmd\":\"wait_for\"") && strstr(r.result, "\"expired\":false"), "poll met: %u %s", g_ncalls, r.result);
        CHECK(strstr(r.result, "\"expired\":false,\"measured_us\":"), "poll met: measured_us: %s", r.result);
        seq_run_free(&r);
    }
    if (run_src("def f(bp):\n    bp.wait_for(bp.gpio(1).read() == 1, timeout=1 * ms, every=200 * us)\n    bp.gpio(1).high()\n", &r) == 0) {
        CHECK(r.failed && g_ncalls >= 4 && g_ncalls <= 7 && strstr(r.result, "\"cat\":\"wait_timeout\""), "poll timeout: %u %s", g_ncalls, r.result);
        seq_run_free(&r);
    }
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* The late of every occurrence in a result: the largest (us) and how many. */
static long max_late(const char *res, unsigned *n)
{
    long m = 0;
    *n = 0;
    for (const char *p = res; (p = strstr(p, "\"late_us\":")) != NULL; p++) { const long v = strtol(p + 10, NULL, 10); if (v > m) m = v; (*n)++; }
    return m;
}

/* A while loop's occurrences: their iteration numbers, each one's own planned time and lateness, the anchor. */
static void test_flow_times(void)
{
    seq_run_t r;
    const char *src = "def f(bp):\n    with deadline(5 * ms):\n        while bp.gpio(1).read() == 0:\n            sleep(100 * us)\n    bp.ping()\n";
    /* a fast read: a read every 100 us (from its start) for 5 ms, none late */
    if (run_src(src, &r) == 0) {
        unsigned n;
        const long ml = max_late(r.result, &n);
        CHECK(!r.failed && g_ncalls >= 45 && g_ncalls <= 55, "reads %u", g_ncalls);
        CHECK(strstr(r.result, "\"iter\":[0]") && strstr(r.result, "\"iter\":[30]"), "iterations: %.400s", r.result);
        CHECK(ml < 30 && n >= 35, "late %ld us over %u occurrences", ml, n);
        CHECK(strstr(r.result, "\"anchor_us\":"), "anchor: %.300s", r.result);
        seq_run_free(&r);
    }
    /* a slow (unsplit) read, 370 us: each occurrence is on time against its own planned time; t0 moved at each
       decision (timing.late_decisions); the planned times grow with the real ones */
    g_read_cost = 370ull * (SEQ_TICKS_PER_S / 1000000u);
    if (run_src(src, &r) == 0) {
        unsigned n;
        const long ml = max_late(r.result, &n);
        CHECK(!r.failed && g_ncalls >= 8 && g_ncalls <= 14, "slow reads %u", g_ncalls);
        CHECK(ml < 30, "late %ld us over %u occurrences: %.600s", ml, n, r.result);
        CHECK(strstr(r.result, "\"late_decisions\":"), "timing: %s", strstr(r.result, "\"timing\"") ? strstr(r.result, "\"timing\"") : r.result);
        const char *p = strstr(r.result, "\"iter\":[3]");
        const char *pl = p ? strstr(p, "\"planned_us\":") : NULL;
        CHECK(pl && strtol(pl + 13, NULL, 10) > 1000, "iteration 3 planned from the first t0: %.200s", p ? p : r.result);
        seq_run_free(&r);
    }
    g_read_cost = 0;
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* The capture window holds the body's longest path: a for loop's iterations, a deadline's timeout (a while loop
   inside runs up to it); a body with flow keeps the automatic rate at 1 MS/s or faster. */
static int f_cap(void *ctx, int op, seq_cap_t *c) { (void)ctx; (void)op; (void)c; return 0; }

/* Plans past 73.8 s (ticks * 1e9 passed 2^64 there): step times, a capture step after sleep(80), the decision bound after a
   branch (over 36.9 s) stay right. */
static void test_long_plan(void)
{
    seq_run_t r; seq_err_t e; seq_opts_t o;
    seq_hooks_t h = k_hooks;
    h.cap = f_cap;
    const double s = (double)SEQ_TICKS_PER_S;
    memset(&o, 0, sizeof(o));
    o.hard_plan = true;
    reset();
    compile("def f(bp):\n    bp.gpio(1).high()\n    sleep(60)\n    bp.gpio(2).high()\n    sleep(60)\n    bp.gpio(3).high()\n"
            "    sleep(100)\n    bp.gpio(4).high()\n    bp.gpio(5).high()\n");
    if (seq_prepare(&r, &h, g_prog, g_plen, NULL, &o, &e) == 0) {
        double last = 0;
        for (unsigned i = 0; i < r.nsteps; i++) if (r.steps[i].kind == SQ_K_CALL) last = (double)r.steps[i].t / s;
        CHECK(last > 219.999 && last < 220.001, "the last step at %.6f s", last);
        seq_run_free(&r);
    } else CHECK(0, "steps 60 s apart: %s | %s", e.msg, e.fix);
    reset();
    compile("def f(bp):\n    bp.gpio(2).high()\n    sleep(80)\n    bp.capture(la=[1, 2], rate_hz=1_000_000, pre=1 * ms, post=2 * ms)\n"
            "    sleep(1 * ms)\n    bp.gpio(2).low()\n");
    if (seq_prepare(&r, &h, g_prog, g_plen, NULL, &o, &e) == 0) {
        CHECK(r.cap.org_ns == 80000000000ll, "capture at %lld ns", (long long)r.cap.org_ns);
        CHECK((double)r.cap.st_tk / s > 79.99 && (double)r.cap.st_tk / s < 80.0, "capture start written at %.6f s", (double)r.cap.st_tk / s);
        seq_run_free(&r);
    } else CHECK(0, "capture after sleep(80): %s | %s", e.msg, e.fix);
    reset();
    compile("def f(bp):\n    v = bp.gpio(5).read()\n    if v == 1:\n        bp.gpio(2).high()\n    sleep(40)\n    bp.gpio(3).high()\n");
    if (seq_prepare(&r, &h, g_prog, g_plen, NULL, &o, &e) == 0) {
        const seq_pstep_t *st = &r.steps[r.nsteps - 1u];
        CHECK((double)st->dec / s > 39.9 && (double)st->dec / s < 40.1, "the step's bound after the branch: %.6f s", (double)st->dec / s);
        seq_run_free(&r);
    } else CHECK(0, "sleep(40) after a branch: %s | %s", e.msg, e.fix);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}
static int64_t cap_end_ms(const char *src)
{
    seq_run_t r;
    seq_err_t e;
    seq_hooks_t h = k_hooks;
    h.cap = f_cap;
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    o.run_json = "{\"capture\":{\"la\":[1]}}";
    reset();
    compile(src);
    if (seq_prepare(&r, &h, g_prog, g_plen, NULL, &o, &e) != 0) { CHECK(0, "prepare: %s | %s", e.msg, e.fix); return -1; }
    const int64_t end = r.cap.body_end_ns / 1000000;
    CHECK(r.cap.auto_div_max == SEQ_CAP_WAIT_DIV_MAX, "rate floor %u", r.cap.auto_div_max);
    seq_run_free(&r);
    return end;
}

static void test_flow_capture(void)
{
    int64_t ms = cap_end_ms("def f(bp):\n    for i in range(20):\n        bp.gpio(13).high()\n        sleep(10 * ms)\n    bp.ping()\n");
    CHECK(ms >= 199 && ms <= 202, "for: %lld ms", (long long)ms);
    ms = cap_end_ms("def f(bp):\n    for i in range(5):\n        for j in range(4):\n            bp.gpio(13).high()\n            sleep(1 * ms)\n"
                    "        sleep(2 * ms)\n    bp.ping()\n");
    CHECK(ms >= 29 && ms <= 31, "nested: %lld ms", (long long)ms);
    ms = cap_end_ms("def f(bp):\n    with deadline(50 * ms):\n        while bp.gpio(1).read() == 0:\n            sleep(100 * us)\n"
                    "    sleep(5 * ms)\n    bp.ping()\n");
    CHECK(ms >= 54 && ms <= 56, "while in a deadline: %lld ms", (long long)ms);
    ms = cap_end_ms("def f(bp):\n    with deadline(500 * ms):\n        for i in range(3):\n            bp.gpio(13).high()\n            sleep(1 * ms)\n"
                    "    bp.ping()\n");
    CHECK(ms >= 2 && ms <= 4, "a deadline longer than its block: %lld ms", (long long)ms);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* Prepare in parts, as on the pod (seq_run.h SEQ_PREP_MORE: seqp up to the schedule, then the rest in seqx): the
   same plan as in one call, and a refusal of the plan frees everything. */
static int prep_parts(seq_run_t *r, const seq_hooks_t *h, seq_opts_t *o, seq_err_t *e)
{
    o->cap_split = true;
    int rc = seq_prepare(r, h, g_prog, g_plen, NULL, o, e);
    if (rc != SEQ_PREP_MORE) return rc;
    if ((rc = seq_prep_x(r, e)) != 0) seq_run_free(r);
    return rc;
}

static void test_cap_parts(void)
{
    static const char src[] = "def f(bp):\n    bp.gpio(13).high()\n    sleep(1 * ms)\n    bp.gpio(13).low()\n    sleep(2 * ms)\n    bp.ping()\n";
    seq_hooks_t h = k_hooks;
    h.cap = f_cap;
    seq_run_t a, b;
    seq_err_t e;
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    o.run_json = "{\"capture\":{\"la\":[1,2],\"pre_us\":50}}";
    reset();
    compile(src);
    memset(&a, 0, sizeof(a));
    memset(&b, 0, sizeof(b));
    CHECK(seq_prepare(&a, &h, g_prog, g_plen, NULL, &o, &e) == 0, "one call: %s", e.msg);
    seq_opts_t o2 = o;
    o2.run_json = "{\"capture\":{\"la\":[1,2],\"pre_us\":50,\"power\":\"external\"}}";
    memset(&e, 0, sizeof(e));
    CHECK(prep_parts(&b, &h, &o2, &e) == 0, "in parts: %s", e.msg);
    CHECK(!a.cap.power && b.cap.power == 2, "optional external supply");
    CHECK(a.cap.state == SEQ_CAPS_PLANNED && b.cap.state == SEQ_CAPS_PLANNED, "planned %u %u", a.cap.state, b.cap.state);
    CHECK(a.cap.start_ns == b.cap.start_ns && a.cap.pre_ns == b.cap.pre_ns && a.cap.la_div == b.cap.la_div &&
          a.cap.la_n == b.cap.la_n && a.cap.back_ns == b.cap.back_ns && a.cap.comp_ns == b.cap.comp_ns && a.cap.frame == b.cap.frame,
          "the plans differ: start %lld/%lld n %u/%u", (long long)a.cap.start_ns, (long long)b.cap.start_ns, a.cap.la_n, b.cap.la_n);
    CHECK(a.nsteps == b.nsteps && !memcmp(a.steps, b.steps, a.nsteps * sizeof(a.steps[0])), "the steps differ (hard pass, leads)");
    CHECK(a.pool_len == b.pool_len && !memcmp(a.pool, b.pool, a.pool_len), "the pools differ (the start frame)");
    seq_run_free(&a);
    seq_run_free(&b);
    /* the plan refuses (the LA faster than it runs): the error of the middle part, nothing left */
    o.run_json = "{\"capture\":{\"la\":[1],\"rate_hz\":900000000}}";
    seq_opts_t o3 = o;
    memset(&e, 0, sizeof(e));
    CHECK(prep_parts(&b, &h, &o3, &e) == SEQ_E_CAPTURE && !strcmp(e.bp, "rate"), "refusal: %d %s (%s)", e.code, e.bp, e.msg);
    /* no capture: still two parts (the checks after the schedule are in seqx) */
    seq_opts_t o4;
    memset(&o4, 0, sizeof(o4));
    o4.cap_split = true;
    memset(&e, 0, sizeof(e));
    CHECK(seq_prepare(&b, &h, g_prog, g_plen, NULL, &o4, &e) == SEQ_PREP_MORE && seq_prep_x(&b, &e) == 0, "no capture: %s", e.msg);
    seq_run_free(&b);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* Names that change in blocks (variables) and call arguments computed during the run. */
static void test_vars(void)
{
    seq_run_t r;
    /* a counter carried across iterations, used after the loop; an argument from the loop variable */
    if (run_src("def f(bp):\n    n = 0\n    for i in range(4):\n        n = n + i\n        bp.gpio(13).pulse(i * us + 1 * us)\n"
                "    bp.dac_output(\"3v3\", volts=n / 4)\n    return n\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 5, "calls %u: %.300s", g_ncalls, r.result);
        CHECK(g_ncalls == 5 && strstr(g_calls[0].json, "\"delay_us\":1}") && strstr(g_calls[3].json, "\"delay_us\":4}"), "pulse args: %s | %s",
              g_calls[0].json, g_calls[3].json);
        CHECK(g_ncalls == 5 && strstr(g_calls[4].json, "\"v\":1.5}"), "dac arg: %s", g_calls[4].json);
        CHECK(strstr(r.result, "\"value\":6,") != NULL, "return: %.400s", r.result);
        seq_run_free(&r);
    }
    /* assigned in one arm only, used after the if: the value from before it on the other path */
    if (run_src("def f(bp):\n    x = 1\n    v = bp.gpio(3).read()\n    if v == 1:\n        x = 2\n    bp.dac_output(\"3v3\", volts=x)\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 2 && strstr(g_calls[1].json, "\"v\":2}"), "arm taken: %s", g_ncalls > 1 ? g_calls[1].json : r.result);
        seq_run_free(&r);
    }
    if (run_src("def f(bp):\n    x = 1\n    v = bp.gpio(1).read()\n    if v == 1:\n        x = 2\n    bp.dac_output(\"3v3\", volts=x)\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 2 && strstr(g_calls[1].json, "\"v\":1}"), "arm not taken: %s", g_ncalls > 1 ? g_calls[1].json : r.result);
        seq_run_free(&r);
    }
    /* a name first assigned in an arm that did not run: the step that uses it faults */
    if (run_src("def f(bp):\n    v = bp.gpio(1).read()\n    if v == 1:\n        y = 2\n    bp.dac_output(\"3v3\", volts=y)\n", &r) == 0) {
        CHECK(r.failed && g_ncalls == 1 && strstr(r.result, "an argument could not be evaluated"), "unset: %s", strstr(r.result, "\"faults\"") ? strstr(r.result, "\"faults\"") : r.result);
        seq_run_free(&r);
    }
    /* a read's result kept after the loop */
    if (run_src("def f(bp):\n    for i in range(3):\n        m = bp.adc_read(\"ext\")\n    check(m > 3, \"read\")\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 3, "read kept: %.300s", r.result);
        seq_run_free(&r);
    }
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* bp.uart.wait_for: the bytes across reads, the steps after it from when the pod saw them; a timeout; a held UART. */
static void test_uart_wait(void)
{
    seq_run_t r;
    const char *src = "def f(bp):\n    bp.uart.wait_for(b\"APP_OK\", timeout=50 * ms, rx=3, tx=4, baud=115200)\n    sleep(1 * ms)\n    bp.gpio(1).high()\n";
    g_uart_rx = "boot...APAPP_OK\r\n";
    g_uart_ends = 0;
    if (run_src(src, &r) == 0) {
        CHECK(!r.failed && g_ncalls == 1 && !g_uart_armed && g_uart_ends == 1, "uart met: %u %s", g_ncalls, r.result);
        CHECK(strstr(r.result, "\"cmd\":\"uart.wait_for\"") && strstr(r.result, "\"measured_us\":") && strstr(r.result, "\"edge\":\"uart\""),
              "uart result: %s", r.result);
        const char *g = strstr(r.result, "\"cmd\":\"gpio\"");
        const char *pl = g ? strstr(g, "\"late_us\":") : NULL;
        CHECK(pl && strtol(pl + 10, NULL, 10) < 30, "after it on time: %s", g ? g : r.result);
        seq_run_free(&r);
    }
    /* rx, tx and baud from the wiring (uart_baud 115200.0: a whole number) */
    g_uart_rx = "APP_OK";
    if (run_src("def f(bp):\n    bp.uart.wait_for(b\"APP_OK\", timeout=50 * ms)\n    bp.gpio(1).high()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 1, "uart from the wiring: %s", r.result);
        seq_run_free(&r);
    }
    g_uart_rx = "nothing here";
    if (run_src(src, &r) == 0) {
        CHECK(r.failed && g_ncalls == 0 && !g_uart_armed && strstr(r.result, "\"cat\":\"wait_timeout\"") && strstr(r.result, "did not come"),
              "uart timeout: %s", r.result);
        seq_run_free(&r);
    }
    g_uart_rx = NULL;
    g_uart_busy = 1;
    seq_err_t e;
    compile(src);
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_WAIT && !strcmp(e.bp, "uart"), "uart held: %d %s", e.code, e.msg);
    g_uart_busy = 0;
    compile("def f(bp):\n    bp.uart.wait_for(b\"\", timeout=50 * ms, rx=3, tx=4, baud=115200)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG, "empty pattern: %d %s", e.code, e.msg);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* A condition wait and a while loop on a changing ADC value: every read is an occurrence, the condition sees each. */
static void test_adc_wait(void)
{
    seq_run_t r;
    static const char *src =
        "def f(bp):\n"
        "    sleep(5 * ms)\n"
        "    with deadline(3 * ms):\n"
        "        while bp.adc_read(\"ext\") < 1.2:\n"
        "            sleep(200 * us)\n"
        "    bp.ping()\n"
        "    bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=20 * ms)\n"
        "    bp.gpio(13).high()\n";
    reset();
    g_adc_at = 1;   /* below until set */
    compile(src);
    seq_err_t e;
    if (seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) != 0) { CHECK(0, "adc wait prepare: %s", e.msg); return; }
    g_adc_at = g_clock + (uint64_t)SEQ_TICKS_PER_S / 1000u * 12u;   /* 2 V from 12 ms on: after the deadline, inside the wait */
    seq_run_sync(&r);
    unsigned reads = 0, before = 0;
    for (unsigned i = 0; i < g_ncalls; i++) if (strstr(g_calls[i].json, "adc_read")) { reads++; if (g_calls[i].at < g_adc_at) before++; }
    CHECK(!r.failed && strstr(g_calls[g_ncalls - 1].json, "\"la\":13"), "the wait met, the pulse ran: %s", r.result);
    CHECK(before >= 10 && reads > before, "reads: %u, %u before the step", reads, before);
    const char *res = r.result ? r.result : "";
    unsigned occ = 0;
    for (const char *p = strstr(res, "\"cmd\":\"adc_read\""); p; p = strstr(p + 1, "\"cmd\":\"adc_read\"")) occ++;
    CHECK(occ == reads, "adc_read occurrences %u, reads %u: %s", occ, reads, res);
    seq_run_free(&r);
    /* each read takes 4 ms (more than the deadline), the wait's 25 ms (more than its timeout): the first read of the
       loop is listed (the deadline ran out after it), and the wait's read that met the condition counts */
    reset();
    g_adc_at = 1;
    compile(src);
    if (seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) != 0) { CHECK(0, "slow adc prepare: %s", e.msg); return; }
    g_adc_cost = (uint64_t)SEQ_TICKS_PER_S / 1000u * 4u;
    g_adc_at = g_clock + (uint64_t)SEQ_TICKS_PER_S / 1000u * 10u;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    reads = 0;
    for (unsigned i = 0; i < g_ncalls; i++) if (strstr(g_calls[i].json, "adc_read")) reads++;
    occ = 0;
    for (const char *p = strstr(res, "\"cmd\":\"adc_read\""); p; p = strstr(p + 1, "\"cmd\":\"adc_read\"")) occ++;
    CHECK(reads == 2 && occ == 2, "slow reads: %u calls, %u listed: %s", reads, occ, res);
    CHECK(!r.failed && strstr(g_calls[g_ncalls - 1].json, "\"la\":13") && strstr(res, "\"expired\":true"), "slow: the wait met: %s", res);
    g_adc_cost = (uint64_t)SEQ_TICKS_PER_S / 1000u * 25u;
    seq_run_free(&r);
    reset();
    g_adc_at = 1;
    compile(src);
    if (seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) != 0) { CHECK(0, "slower adc prepare: %s", e.msg); return; }
    g_adc_at = g_clock + (uint64_t)SEQ_TICKS_PER_S / 1000u * 10u;
    seq_run_sync(&r);
    res = r.result ? r.result : "";
    CHECK(!r.failed && strstr(g_calls[g_ncalls - 1].json, "\"la\":13"), "a 25 ms read that met the condition: %s", res);
    {   /* the step after the met wait: on time from the decision (the timeline moved), not 25 ms late */
        const char *g = strstr(res, "\"cmd\":\"gpio\"");
        const char *pl = g ? strstr(g, "\"late_us\":") : NULL;
        CHECK(pl && strtol(pl + 10, NULL, 10) < 100 && strstr(res, "\"late_decisions\":"), "after the wait: %s", g ? g : res);
    }
    seq_run_free(&r);
    g_adc_cost = 0;
    g_adc_at = 0;
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* bp.can.wait_for: a frame from before is dropped, one with another id or other data is not it, the matching one is;
   the steps after it count from when the pod saw it; a timeout; CAN not started. */
/* A step that returns a reply (power_status): its data object in the result, every occurrence its own. */
static void test_reply_data(void)
{
    seq_run_t r;
    const char *src = "def f(bp):\n    bp.power_status()\n    for i in range(2):\n        p = bp.power_status()\n        sleep(1 * ms)\n";
    if (run_src(src, &r) == 0) {
        CHECK(!r.failed && strstr(r.result, "\"data\":{\"internal\":{\"ok\":true,\"bus_mv\":4902,\"current_ua\":101},\"note\":\"a}b\"}"),
              "reply data: %s", r.result);
        CHECK(strstr(r.result, "\"current_ua\":102}") && strstr(r.result, "\"current_ua\":103}"), "each pass its own: %s", r.result);
        seq_run_free(&r);
    }
}

static void test_can_wait(void)
{
    seq_run_t r;
    const char *src = "def f(bp):\n    bp.can.wait_for(0x123, data=b\"\\x01\\x02\", timeout=20 * ms)\n    sleep(1 * ms)\n    bp.gpio(1).high()\n";
    const uint64_t ms = SEQ_TICKS_PER_S / 1000u;
    g_ncan = 4;
    g_can[0] = (can_t){ 0x123, 0, 2, { 1, 2 }, -1 };                 /* before the wait: dropped */
    g_can[1] = (can_t){ 0x124, 0, 2, { 1, 2 }, (int64_t)(1 * ms) };  /* another id */
    g_can[2] = (can_t){ 0x123, 0, 2, { 1, 3 }, (int64_t)(2 * ms) };  /* other data */
    g_can[3] = (can_t){ 0x123, 0, 3, { 1, 2, 9 }, (int64_t)(5 * ms) };
    if (run_src(src, &r) == 0) {
        CHECK(!r.failed && g_ncalls == 1 && g_can_next == 4, "can met: %u %u %s", g_ncalls, g_can_next, r.result);
        CHECK(strstr(r.result, "\"cmd\":\"can.wait_for\"") && strstr(r.result, "\"edge\":\"can\"") && strstr(r.result, "\"measured_us\":"),
              "can result: %s", r.result);
        const double w = us(g_can_t0, g_calls[0].at);
        CHECK(w > 5900 && w < 6400, "the step after it 1 ms after the frame: %.1f us", w);
        seq_run_free(&r);
    }
    g_ncan = 2;   /* only the wrong ones */
    if (run_src(src, &r) == 0) {
        CHECK(r.failed && g_ncalls == 0 && strstr(r.result, "\"cat\":\"wait_timeout\"") && strstr(r.result, "did not come"), "can timeout: %s", r.result);
        seq_run_free(&r);
    }
    g_can_off = 1;
    if (run_src(src, &r) == 0) {
        CHECK(r.failed && g_ncalls == 0 && strstr(r.result, "CAN is not started"), "can off: %s", r.result);
        seq_run_free(&r);
    }
    g_can_off = 0;
    g_ncan = 0;
    seq_err_t e;
    compile("def f(bp):\n    bp.can.wait_for(0x800, timeout=5 * ms)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_BAD_ARG && strstr(e.msg, "11 bits"), "id range: %d %s", e.code, e.msg);
    compile("def f(bp):\n    bp.can.wait_for(0x800, timeout=5 * ms, ext=True)\n    bp.gpio(1).high()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "ext id: %s", e.msg);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}


/* ---- safety (phase 5b) ---- */
static unsigned g_link_close_after;    /* the link closes once this many calls ran (0 = never) */
static uint32_t g_link_seen;
static bool g_link_beat;               /* a command comes every 100 ms */
static int f_link(void *c, uint32_t *seen)
{
    (void)c;
    *seen = g_link_beat ? (uint32_t)(g_clock / (SEQ_TICKS_PER_S / 10u)) : g_link_seen;
    return g_link_close_after && g_ncalls >= g_link_close_after;
}
static int f_pin_before(void *c, unsigned la) { (void)c; return la == 2u ? 0 : -1; }   /* LA2 was low before the run */

static unsigned find_call(const char *needle, unsigned from)
{
    for (unsigned i = from; i < g_ncalls; i++) if (strstr(g_calls[i].json, needle)) return i;
    return UINT32_MAX;
}

static int prep_run(seq_run_t *r, const seq_hooks_t *h, const char *src, const char *run_json, seq_err_t *e)
{
    seq_opts_t o;
    memset(&o, 0, sizeof(o));
    o.run_json = run_json;
    compile(src);
    const int rc = seq_prepare(r, h, g_prog, g_plen, NULL, run_json ? &o : NULL, e);
    if (rc == 0) seq_run_sync(r);
    return rc;
}

static const char *k_safe =
    "def f(bp):\n"
    "    with safe_state():\n"
    "        bp.gpio(3).high()\n"
    "        bp.power_off()\n"
    "    try:\n"
    "        bp.gpio(1).high()\n"
    "        sleep(2 * ms)\n"
    "        bp.gpio(1).low()\n"
    "        sleep(20 * ms)\n"
    "        check(1 > 2, \"late\")\n"
    "    finally:\n"
    "        bp.gpio(4).low()\n";

static void test_safety(void)
{
    seq_run_t r; seq_err_t e;
    seq_hooks_t h = k_hooks;
    h.link = f_link;
    g_link_close_after = 0; g_link_seen = 0;

    /* abort: the body stops, safe_state runs (both steps, in order), then finally */
    reset();
    g_abort_after = 2;
    CHECK(prep_run(&r, &h, k_safe, NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(!strcmp(seq_run_status(&r), "aborted"), "status %s", seq_run_status(&r));
    unsigned a = find_call("\"la\":3", 0), b = find_call("\"target_power\"", 0), c = find_call("\"la\":4", 0);
    CHECK(a == 2 && b == 3 && c == 4 && g_ncalls == 5, "safe then finally: %u %u %u of %u", a, b, c, g_ncalls);
    CHECK(r.result && strstr(r.result, "\"safe_state\":{\"reason\":\"abort\""), "safe_state reason: %s", r.result);
    CHECK(r.result && strstr(r.result, "\"ok\":true,\"failed_steps\":0"), "safe ok: %s", r.result);
    seq_run_free(&r);

    /* a failed check: no safe_state (emergencies only), finally runs */
    reset();
    CHECK(prep_run(&r, &h, k_safe, NULL, &e) == 0, "prepare");
    CHECK(!strcmp(seq_run_status(&r), "failed"), "status %s", seq_run_status(&r));
    CHECK(find_call("\"la\":3", 0) == UINT32_MAX && find_call("\"la\":4", 0) != UINT32_MAX, "safe_state ran on a check");
    CHECK(r.result && strstr(r.result, "\"safe_state\":null"), "safe_state null: %s", r.result);
    seq_run_free(&r);

    /* safe_state_on any_fault: the failed check trips */
    reset();
    CHECK(prep_run(&r, &h, k_safe, "{\"safe_state_on\":\"any_fault\"}", &e) == 0, "prepare: %s", e.msg);
    CHECK(find_call("\"la\":3", 0) != UINT32_MAX, "any_fault: safe_state did not run");
    CHECK(r.result && strstr(r.result, "\"reason\":\"fault\""), "reason fault: %s", r.result);
    seq_run_free(&r);

    /* timeout: a trip */
    reset();
    CHECK(prep_run(&r, &h, k_safe, "{\"timeout_s\":0.005}", &e) == 0, "prepare: %s", e.msg);
    CHECK(find_call("\"la\":3", 0) != UINT32_MAX, "timeout: safe_state did not run");
    CHECK(r.result && strstr(r.result, "\"reason\":\"timeout\""), "reason timeout: %s", r.result);
    seq_run_free(&r);

    /* the link closes after the first call: connection fault, safe_state, the link object */
    reset();
    g_link_close_after = 1;
    CHECK(prep_run(&r, &h, k_safe, NULL, &e) == 0, "prepare");
    g_link_close_after = 0;
    CHECK(find_call("\"la\":3", 0) == 1, "link: safe_state at %u", find_call("\"la\":3", 0));
    CHECK(r.result && strstr(r.result, "\"cat\":\"connection\"") && strstr(r.result, "\"lost\":\"closed\"") && strstr(r.result, "\"reason\":\"link\""),
          "link result: %s", r.result);
    seq_run_free(&r);

    /* link_timeout_ms: no command for 200 ms in a 1 s body */
    reset();
    CHECK(prep_run(&r, &h, "def f(bp):\n    with safe_state():\n        bp.gpio(3).high()\n    bp.gpio(1).high()\n    sleep(1)\n    bp.gpio(1).low()\n",
                   "{\"link_timeout_ms\":200}", &e) == 0, "prepare: %s", e.msg);
    CHECK(r.result && strstr(r.result, "\"lost\":\"timeout\"") && strstr(r.result, "\"reason\":\"link\""), "link timeout: %s", r.result);
    CHECK(find_call("\"level\":0", 0) == UINT32_MAX, "the body went on after the link timed out");
    seq_run_free(&r);
    /* ... and a heartbeat keeps it alive */
    reset();
    g_link_beat = true;
    CHECK(prep_run(&r, &h, "def f(bp):\n    bp.gpio(1).high()\n    sleep(1)\n    bp.gpio(1).low()\n", "{\"link_timeout_ms\":200}", &e) == 0, "prepare");
    g_link_beat = false;
    CHECK(!strcmp(seq_run_status(&r), "done") && g_ncalls == 2, "heartbeat: %s", r.result);
    CHECK(r.result && strstr(r.result, "\"lost\":null"), "heartbeat link: %s", r.result);
    seq_run_free(&r);

    /* a second emergency during safe_state is counted, not acted on; a failed safe step: the others still run */
    reset();
    g_abort_after = 1;
    g_fail_verb = "target_power";
    CHECK(prep_run(&r, &h, k_safe, NULL, &e) == 0, "prepare");
    CHECK(find_call("\"la\":3", 0) != UINT32_MAX && find_call("\"la\":4", 0) != UINT32_MAX, "safe + finally after a failed safe step");
    CHECK(r.result && strstr(r.result, "\"ok\":false,\"failed_steps\":1"), "safe failure counted: %s", r.result);
    seq_run_free(&r);

    /* max_duration: expiry resets the pin (released before the run: off), faults and trips */
    reset();
    CHECK(prep_run(&r, &h, "def f(bp):\n    with safe_state():\n        bp.gpio(3).high()\n    bp.gpio(1).high(max_duration=2 * ms)\n    sleep(10 * ms)\n    bp.gpio(1).low()\n",
                   NULL, &e) == 0, "prepare: %s", e.msg);
    a = find_call("\"la\":1,\"mode\":\"off\"", 0);
    CHECK(a == 1, "reset at %u", a);
    if (a == 1) CHECK(us(g_calls[0].at, g_calls[1].at) > 1990 && us(g_calls[0].at, g_calls[1].at) < 2300, "reset after %.1f us", us(g_calls[0].at, g_calls[1].at));
    CHECK(r.result && strstr(r.result, "\"cat\":\"max_duration\"") && strstr(r.result, "\"expired\":true") && strstr(r.result, "\"reason\":\"max_duration\""),
          "max_duration result: %s", r.result);
    seq_run_free(&r);
    /* cleared in time by a write of the pin's state before the run (pin_before) */
    reset();
    h.pin_before = f_pin_before;
    CHECK(prep_run(&r, &h, "def f(bp):\n    bp.gpio(2).high(max_duration=2 * ms)\n    sleep(1 * ms)\n    bp.gpio(2).low()\n    sleep(5 * ms)\n    bp.ping()\n",
                   NULL, &e) == 0, "prepare: %s", e.msg);
    h.pin_before = NULL;
    CHECK(!strcmp(seq_run_status(&r), "done") && g_ncalls == 3, "cleared: %s, %u calls", seq_run_status(&r), g_ncalls);
    CHECK(r.result && strstr(r.result, "\"expired\":false,\"at_run_end\":false"), "cleared result: %s", r.result);
    seq_run_free(&r);
    /* refreshed by a second write with max_duration; then the run's end resets it */
    reset();
    CHECK(prep_run(&r, &h, "def f(bp):\n    bp.gpio(1).high(max_duration=3 * ms)\n    sleep(2 * ms)\n    bp.gpio(1).high(max_duration=3 * ms)\n    sleep(2 * ms)\n",
                   NULL, &e) == 0, "prepare: %s", e.msg);
    CHECK(!strcmp(seq_run_status(&r), "done"), "refresh: %s", r.result);
    CHECK(g_ncalls == 3 && strstr(g_calls[2].json, "\"mode\":\"off\""), "run end reset: %u", g_ncalls);
    CHECK(r.result && strstr(r.result, "\"at_run_end\":true"), "at_run_end: %s", r.result);
    seq_run_free(&r);

    /* prepare refusals */
    reset();
    CHECK(prep_run(&r, &h, k_safe, "{\"link_timeout_ms\":100}", &e) == SEQ_E_OPTS && strstr(e.msg, "link_timeout_ms"), "link_timeout_ms 100: %s", e.msg);
    seq_run_free(&r);
    CHECK(prep_run(&r, &h, k_safe, "{\"max_misses\":-1}", &e) == SEQ_E_OPTS, "max_misses -1");
    seq_run_free(&r);
    CHECK(prep_run(&r, &h, k_safe, "{\"safe_state_on\":\"always\"}", &e) == SEQ_E_OPTS, "safe_state_on");
    seq_run_free(&r);
    CHECK(prep_run(&r, &h, k_safe, "{\"miss_ignore\":[99]}", &e) == SEQ_E_OPTS, "miss_ignore index");
    seq_run_free(&r);
    CHECK(prep_run(&r, &h, k_safe, "{\"miss_ignore\":[1, 2]}", &e) == 0, "miss_ignore ok: %s", e.msg);
    seq_run_free(&r);
    CHECK(prep_run(&r, &h, "def f(bp):\n    with safe_state():\n        sleep(200 * ms)\n    bp.ping()\n", NULL, &e) != 0, "a long safe_state sleep must be refused");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* review finding 1: a dense stretch (a loop with 1 ms periods, a polled wait every 100 us) gives the CPU away every
   20 ms (the network task and the watchdog run), wherever no timed step is close */
static void test_yield(void)
{
    seq_run_t r;
    if (run_src("def f(bp):\n    for i in range(400):\n        bp.ping()\n        sleep(1 * ms)\n", &r) == 0) {
        const double span = g_ncalls ? us(g_calls[0].at, g_calls[g_ncalls - 1].at) : 0;
        CHECK(g_ncalls == 400 && !r.failed, "loop: %u calls", g_ncalls);
        CHECK(g_idles >= 15 && r.yields >= 15, "loop: %u idle calls, %u yields over %.0f us", g_idles, (unsigned)r.yields, span);
        CHECK(strstr(r.result, "\"yields\":"), "loop: yields in timing: %s", r.result);
        seq_run_free(&r);
    }
    if (run_src("def f(bp):\n    bp.wait_for(bp.gpio(3).read() == 0, timeout=300 * ms, every=1 * ms)\n    bp.ping()\n", &r) == 0) {
        CHECK(g_idles >= 8, "polled wait: %u idle calls in 300 ms", g_idles);
        seq_run_free(&r);
    }
}

/* review finding 2: leaving the body inside a deadline (return, a failed check, an abort) must not leave it armed: it
   expired in finally and jumped back, finally ran twice */
static void test_leave_body(void)
{
    static const char *const srcs[] = {
        "def f(bp):\n    try:\n        with deadline(5 * ms):\n            bp.ping()\n            return\n    finally:\n"
        "        bp.gpio(1).low()\n        sleep(10 * ms)\n        bp.gpio(2).low()\n",
        "def f(bp):\n    try:\n        with deadline(5 * ms):\n            bp.ping()\n            check(False, \"no\")\n    finally:\n"
        "        bp.gpio(1).low()\n        sleep(10 * ms)\n        bp.gpio(2).low()\n",
        "def f(bp):\n    try:\n        with deadline(5 * ms):\n            bp.ping()\n            bp.ping()\n            sleep(1 * ms)\n    finally:\n"
        "        bp.gpio(1).low()\n        sleep(10 * ms)\n        bp.gpio(2).low()\n",
    };
    for (unsigned k = 0; k < 3; k++) {
        seq_run_t r;
        reset();
        if (k == 2) g_abort_after = 1;
        seq_err_t e;
        compile(srcs[k]);
        if (seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) != 0) { CHECK(0, "leave %u: %s", k, e.msg); continue; }
        g_abort_after = k == 2 ? 1 : 0;
        seq_run_sync(&r);
        unsigned lows = 0;
        for (unsigned i = 0; i < g_ncalls; i++) if (strstr(g_calls[i].json, "\"gpio\"") && strstr(g_calls[i].json, "\"la\":1,")) lows++;
        if (lows != 1) for (unsigned i = 0; i < g_ncalls; i++) printf("  %u %s\n", i, g_calls[i].json);
        CHECK(lows == 1, "leave %u: finally's first step ran %u times", k, lows);
        CHECK(!strstr(r.result, "\"category\":\"deadline\""), "leave %u: no deadline category: %s", k, r.result);
        seq_run_free(&r);
    }
}

/* review 11: a best-effort step that takes 3 s: the next step's lateness saturates, never wraps negative */
static void test_late_saturates(void)
{
    seq_run_t r;
    reset();
    g_read_cost = 3ull * SEQ_TICKS_PER_S;
    if (run_src("def f(bp):\n    v = bp.gpio(3).read()\n    sleep(1 * ms)\n    bp.gpio(1).high()\n    sleep(1 * ms)\n    bp.ping()\n", &r) == 0) {
        for (unsigned i = 0; i < r.nsteps; i++)
            CHECK(r.res[i].late_ns >= 0, "step %u: late_ns %ld (wrapped)", i, (long)r.res[i].late_ns);
        CHECK(!strstr(r.result, "\"late_us\":-"), "no negative lateness: %s", r.result);
        seq_run_free(&r);
    }
    g_read_cost = 0;
}

/* review 14: a deadline bounds a UART wait inside it: the block ends at 5 ms, no wait_timeout */
static void test_deadline_wait(void)
{
    seq_run_t r;
    g_uart_rx = "nothing here";
    g_uart_ends = 0;
    if (run_src("def f(bp):\n    with deadline(5 * ms):\n        bp.uart.wait_for(b\"OK\", timeout=200 * ms, rx=3, tx=4, baud=115200)\n    bp.gpio(1).high()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 1 && !g_uart_armed && g_uart_ends == 1, "deadline wait: %u calls, ends %u: %s", g_ncalls, g_uart_ends, r.result);
        CHECK(strstr(r.result, "\"expired\":true") && !strstr(r.result, "wait_timeout"), "deadline expired: %s", r.result);
        const char *g = strstr(r.result, "\"cmd\":\"gpio\"");
        const char *is = g ? strstr(g, "\"issued_us\":") : NULL;
        const long at = is ? strtol(is + 12, NULL, 10) : -1;
        CHECK(at >= 5000 && at < 6500, "the step after the block at %ld us", at);
        seq_run_free(&r);
    }
    g_uart_rx = NULL;
}

/* review 10: range() near the int32 limit runs its planned count (one pass), no overflow */
static void test_range_limit(void)
{
    seq_run_t r;
    if (run_src("def f(bp):\n    for i in range(2147483000, 2147483647, 1000):\n        bp.ping()\n", &r) == 0) {
        CHECK(g_ncalls == 1, "range near INT32_MAX: %u passes", g_ncalls);
        seq_run_free(&r);
    }
    if (run_src("def f(bp):\n    for i in range(-2147483000, -2147483647, -1000):\n        bp.ping()\n", &r) == 0) {
        CHECK(g_ncalls == 1, "range near INT32_MIN: %u passes", g_ncalls);
        seq_run_free(&r);
    }
}

/* Tasks (phase 5b): a cursor per task, each on its own times, one executor. */
/* Fault sets (phase 5c): actions on a step's switch, restores in reverse order (a pin back to setup's state), a switch to
   the state it is in counted, fault_active during the run, the sets still on switched off before finally; BP0114 for a
   body step on a set's pin. */
static const char *k_fset =
    "def f(bp):\n"
    "    with setup():\n"
    "        bp.gpio(6).high()\n"
    "    with safe_state():\n"
    "        bp.gpio(3).low()\n"
    "    with fault_set(\"bad\"):\n"
    "        bp.gpio(6).low()\n"
    "        bp.can.fault(256, \"corrupt\", byte=7, xor=1, count=3)\n"
    "        bp.sensor.fault(\"env\", \"no_response\")\n"
    "    with fault_set(\"lost\"):\n"
    "        bp.gpio(7).high()\n"
    "    try:\n"
    "        sleep(1 * ms)\n"
    "        fault_on(\"bad\")\n"
    "        check(fault_active(\"bad\"), \"on\")\n"
    "        sleep(1 * ms)\n"
    "        fault_on(\"bad\")\n"
    "        fault_off(\"bad\")\n"
    "        check(not fault_active(\"bad\"), \"off\")\n"
    "        fault_on(\"lost\")\n"
    "    finally:\n"
    "        bp.gpio(4).low()\n";

static void test_fault_sets(void)
{
    seq_run_t r; seq_err_t e;
    reset();
    CHECK(prep_run(&r, &k_hooks, k_fset, NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    CHECK(g_prog[2] == 4u, "version %u", g_prog[2]);
    CHECK(!strcmp(seq_run_status(&r), "done"), "status %s: %s", seq_run_status(&r), r.result);
    const unsigned a0 = find_call("\"la\":6,\"mode\":\"output\",\"level\":0", 0), a1 = find_call("\"can_fault\"", 0), a2 = find_call("\"sensor_fault\"", 0);
    const unsigned o0 = find_call("\"sensor_fault_clear\"", 0), o1 = find_call("\"remove\":true", 0), o2 = find_call("\"la\":6,\"mode\":\"output\",\"level\":1", 1);
    const unsigned l0 = find_call("\"la\":7,\"mode\":\"output\",\"level\":1", 0), l1 = find_call("\"la\":7,\"mode\":\"off\"", 0), fin = find_call("\"la\":4", 0);
    CHECK(a0 == 1 && a1 == 2 && a2 == 3, "actions in order: %u %u %u", a0, a1, a2);
    CHECK(o0 == 4 && o1 == 5 && o2 == 6, "restores in reverse, the pin back to setup's high: %u %u %u", o0, o1, o2);
    CHECK(l0 == 7 && l1 == 8 && fin == 9 && g_ncalls == 10, "set on at the end: off before finally: %u %u %u of %u", l0, l1, fin, g_ncalls);
    CHECK(a1 < g_ncalls && strstr(g_calls[a1].json, "\"id\":256") && strstr(g_calls[a1].json, "\"byte\":7") && strstr(g_calls[a1].json, "\"xor\":1"),
          "can_fault request: %s", a1 < g_ncalls ? g_calls[a1].json : "");
    CHECK(o1 < g_ncalls && strstr(g_calls[o1].json, "\"id\":256") && strstr(g_calls[o1].json, "\"action\":\"corrupt\""), "remove request: %s",
          o1 < g_ncalls ? g_calls[o1].json : "");
    CHECK(r.result && strstr(r.result, "\"fault_sets\":[{\"name\":\"bad\""), "fault_sets: %s", r.result);
    CHECK(r.result && strstr(r.result, "\"switch_count\":2,\"noop\":1}"), "bad: 2 switches, 1 no-op: %s", r.result);
    CHECK(r.result && strstr(r.result, "{\"on\":false,\"source\":\"end\""), "lost switched off by the run: %s", r.result);
    CHECK(r.result && strstr(r.result, "\"sec\":\"fault_set\""), "set steps listed: %s", r.result);
    seq_run_free(&r);

    /* a trip with a set on: safe_state, then the set off, then finally */
    reset();
    g_abort_after = 3;
    CHECK(prep_run(&r, &k_hooks, k_fset, NULL, &e) == 0, "prepare: %s", e.msg);
    const unsigned s0 = find_call("\"la\":3", 0), r0 = find_call("\"sensor_fault_clear\"", 0), f0 = find_call("\"la\":4", 0);
    CHECK(!strcmp(seq_run_status(&r), "aborted") && s0 < r0 && r0 < f0 && f0 != UINT32_MAX, "trip order: safe %u, off %u, finally %u", s0, r0, f0);
    seq_run_free(&r);

    /* BP0114: the body drives a set's pin */
    reset();
    compile("def f(bp):\n    with fault_set(\"x\"):\n        bp.gpio(6).low()\n    try:\n        bp.gpio(6).high()\n        fault_on(\"x\")\n"
            "    finally:\n        pass\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_RESOURCE && !strcmp(e.bp, "LA6") && e.step == 0, "BP0114: %d %s %s", e.code, e.bp, e.msg);
    /* reading it is fine; a program without sets stays version 3 */
    compile("def f(bp):\n    with fault_set(\"x\"):\n        bp.gpio(6).low()\n    try:\n        v = bp.gpio(6).read()\n        fault_on(\"x\")\n"
            "    finally:\n        pass\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "a read: %s", e.msg);
    seq_run_free(&r);
    compile("def f(bp):\n    bp.gpio(6).low()\n");
    CHECK(g_prog[2] == 3u, "no sets: version %u", g_prog[2]);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

static void test_tasks(void)
{
    seq_run_t r; seq_err_t e;
    const char *src =
        "def f(bp):\n"
        "    bp.gpio(1).high()\n"
        "    with task(name=\"blink\", join=True):\n"
        "        sleep(5 * ms)\n"
        "        bp.gpio(2).high()\n"
        "        sleep(10 * ms)\n"
        "        bp.gpio(2).low()\n"
        "    sleep(10 * ms)\n"
        "    bp.gpio(1).low()\n";
    if (run_src(src, &r) == 0) {
        CHECK(!r.failed && g_ncalls == 4, "join: %u calls failed %d: %s", g_ncalls, r.failed, r.result);
        if (g_ncalls == 4) {
            CHECK(strstr(g_calls[1].json, "\"la\":2") && strstr(g_calls[2].json, "\"la\":1") && strstr(g_calls[3].json, "\"la\":2"), "order");
            CHECK(us(g_calls[0].at, g_calls[1].at) > 4990 && us(g_calls[0].at, g_calls[1].at) < 5100, "task high at %.1f us", us(g_calls[0].at, g_calls[1].at));
            CHECK(us(g_calls[0].at, g_calls[2].at) > 9990 && us(g_calls[0].at, g_calls[2].at) < 10100, "body low at %.1f us", us(g_calls[0].at, g_calls[2].at));
            CHECK(us(g_calls[0].at, g_calls[3].at) > 14990 && us(g_calls[0].at, g_calls[3].at) < 15100, "task low at %.1f us", us(g_calls[0].at, g_calls[3].at));
        }
        if (getenv("PEEK")) printf("%s\n", r.result);
        CHECK(r.tk && r.tk->c[1].state == SEQ_CS_DONE, "task state %d", r.tk ? r.tk->c[1].state : -1);
        CHECK(strstr(r.result, "\"tasks\":[{\"task\":1,\"name\":\"blink\"") && strstr(r.result, "\"end\":\"done\""), "tasks: %s", r.result);
        CHECK(strstr(r.result, "\"task\":1,\"cmd\":\"gpio\"") || strstr(r.result, "\"task\":1,"), "step task: %s", r.result);
        seq_run_free(&r);
    }
    /* not joined: the body's end stops it */
    char buf[512];
    snprintf(buf, sizeof(buf), "%s", src);
    char *j = strstr(buf, ", join=True");
    memmove(j, j + 11, strlen(j + 11) + 1);
    if (run_src(buf, &r) == 0) {
        CHECK(!r.failed && g_ncalls == 3, "cancelled: %u calls: %s", g_ncalls, r.result);
        CHECK(r.tk && r.tk->c[1].state == SEQ_CS_CANCELLED, "task state %d", r.tk ? r.tk->c[1].state : -1);
        CHECK(strstr(r.result, "\"end\":\"cancelled\""), "cancelled: %s", r.result);
        seq_run_free(&r);
    }
    /* a polled wait in a task: its polls between the body's steps, which keep their times */
    if (run_src("def f(bp):\n"
                "    with task(name=\"w\", join=True):\n"
                "        bp.wait_for(bp.gpio(1).read() == 1, timeout=3 * ms, every=500 * us)\n"
                "    for i in range(4):\n"
                "        bp.gpio(2).high()\n"
                "        sleep(1 * ms)\n", &r) == 0) {
        unsigned nb = 0, nr = 0;
        uint64_t t0 = 0;
        for (unsigned k = 0; k < g_ncalls; k++) {
            if (strstr(g_calls[k].json, "\"la\":2")) {
                if (!nb) t0 = g_calls[k].at;
                else { const double d = us(t0, g_calls[k].at); CHECK(d > 1000.0 * nb - 80 && d < 1000.0 * nb + 30, "body step %u at %.1f us", nb, d); }
                nb++;
            } else nr++;
        }
        CHECK(nb == 4 && nr >= 5 && nr <= 8, "body %u reads %u", nb, nr);
        CHECK(r.failed && strstr(r.result, "\"cat\":\"wait_timeout\""), "the task's wait timed out: %s", r.result);
        CHECK(r.tk && r.tk->c[1].state == SEQ_CS_FAILED, "task failed %d", r.tk ? r.tk->c[1].state : -1);
        seq_run_free(&r);
    }
    /* the same time in two cursors: the body first, the task's step waits for it (collided_with) */
    g_read_cost = 25000;   /* 100 us */
    if (run_src("def f(bp):\n    with task(name=\"a\", join=True):\n        sleep(5 * ms)\n        bp.gpio(2).high()\n"
                "    sleep(5 * ms)\n    v = bp.gpio(1).read()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 2 && !strcmp(g_calls[0].json, "{\"cmd\":\"gpio\"}") && strstr(g_calls[1].json, "\"la\":2"), "collision order: %u", g_ncalls);
        CHECK(strstr(r.result, "\"collided_with\":{\"task\":0,\"i\":"), "collided_with: %s", r.result);
        seq_run_free(&r);
    }
    g_read_cost = 0;
    /* return in a task ends the task, not the body */
    if (run_src("def f(bp):\n    with task(name=\"a\", join=True):\n        bp.gpio(2).high()\n        if bp.gpio(2).read() == 0:\n            return\n        bp.gpio(2).low()\n"
                "    sleep(1 * ms)\n    bp.gpio(1).high()\n    return 7\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 3 && !strstr(r.result, "\"line\":6,") && strstr(r.result, "\"value\":7") && strstr(r.result, "\"end\":\"done\""), "return: %u %s", g_ncalls, r.result);
        seq_run_free(&r);
    }
    /* three tasks and the body, each on its period */
    if (run_src("def f(bp):\n"
                "    with task(name=\"t1\"):\n        for i in range(5):\n            bp.gpio(2).high()\n            sleep(2 * ms)\n"
                "    with task(name=\"t2\"):\n        for i in range(3):\n            bp.gpio(3).high()\n            sleep(3 * ms)\n"
                "    with task(name=\"t3\", join=True):\n        sleep(500 * us)\n        bp.gpio(4).high()\n"
                "    for i in range(10):\n        bp.gpio(1).high()\n        sleep(1 * ms)\n", &r) == 0) {
        unsigned n[5] = { 0 };
        for (unsigned k = 0; k < g_ncalls; k++) for (unsigned p = 1; p <= 4; p++) { char q[12]; snprintf(q, sizeof(q), "\"la\":%u,", p); if (strstr(g_calls[k].json, q)) n[p]++; }
        CHECK(!r.failed && n[1] == 10 && n[2] == 5 && n[3] == 3 && n[4] == 1, "counts %u %u %u %u: %s", n[1], n[2], n[3], n[4], r.result);
        seq_run_free(&r);
    }
    /* a task's deadline expires while the body has the executor's next item */
    if (run_src("def f(bp):\n    with task(name=\"d\", join=True):\n        with deadline(2 * ms):\n            sleep(10 * ms)\n            bp.gpio(2).high()\n"
                "        bp.gpio(3).high()\n    sleep(5 * ms)\n    bp.gpio(1).high()\n", &r) == 0) {
        CHECK(!r.failed && g_ncalls == 2 && strstr(g_calls[0].json, "\"la\":3") && strstr(g_calls[1].json, "\"la\":1"), "deadline in a task: %u %s", g_ncalls, r.result);
        if (g_ncalls == 2) CHECK(us(g_calls[0].at, g_calls[1].at) > 2900 && us(g_calls[0].at, g_calls[1].at) < 3100, "the task's step at 2 ms: %.1f us before the body's", us(g_calls[0].at, g_calls[1].at));
        seq_run_free(&r);
    }
    /* BP0114: two cursors drive one pin */
    compile("def f(bp):\n    with task(name=\"a\"):\n        bp.gpio(1).high()\n    bp.gpio(1).low()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_RESOURCE && !strcmp(e.bp, "LA1") && !strcmp(e.task, "a") &&
          !strcmp(e.otask, "body") && e.oline == 4, "shared pin: %d %s | %s %s", e.code, e.msg, e.task, e.otask);
    CHECK(!strcmp(e.msg, "the body (line 4) and task a (line 3) both use LA1: only one of them may while both run"), "shared pin wording: %s", e.msg);
    /* before the task's start the body may use it */
    compile("def f(bp):\n    bp.gpio(1).low()\n    with task(name=\"a\"):\n        bp.gpio(1).high()\n    bp.gpio(2).low()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == 0, "before the task: %s", e.msg);
    seq_run_free(&r);
    compile("def f(bp):\n    with task(name=\"a\"):\n        bp.power_on()\n    with task(name=\"b\"):\n        bp.power_off()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, NULL, NULL, &e) == SEQ_E_RESOURCE && !strcmp(e.task, "b") && !strcmp(e.otask, "a"),
          "shared rail: %d %s", e.code, e.msg);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* B1: called functions run as if written at the call: the loop's variable, defaults, return values, reads. */
static void test_calls(void)
{
    reset();
    compile("def blink(bp, i, w=1 * ms):\n"
            "    bp.gpio(1).set(i % 2)\n"
            "    sleep(w)\n"
            "def rd(bp, src=\"ext\"):\n"
            "    v = bp.adc_read(src)\n"
            "    return v * 2\n"
            "def main(bp, k=1):\n"
            "    for i in range(4):\n"
            "        blink(bp, i + k)\n"
            "    x = rd(bp)\n"
            "    check(x > 6, \"low\")\n"
            "    if x > 1:\n"
            "        y = rd(bp, src=\"cal1\")\n"
            "        check(y == x, \"same\")\n"
            "    return rd(bp)\n");
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    CHECK(strcmp(seq_run_status(&r), "done") == 0, "status %s: %s", seq_run_status(&r), r.result ? r.result : "");
    CHECK(g_ncalls == 7, "calls %u", g_ncalls);
    for (unsigned k = 0; k < 4 && k < g_ncalls; k++) {
        char want[24];
        snprintf(want, sizeof(want), "\"level\":%u", (k + 1u) % 2u);
        CHECK(strstr(g_calls[k].json, want) != NULL, "set %u: %s", k, g_calls[k].json);
        if (k) CHECK(us(g_calls[k - 1].at, g_calls[k].at) > 950 && us(g_calls[k - 1].at, g_calls[k].at) < 1100, "spacing %.1f", us(g_calls[k - 1].at, g_calls[k].at));
    }
    CHECK(g_ncalls >= 6 && strstr(g_calls[5].json, "\"cal1\""), "rd(src=int): %s", g_calls[5].json);
    CHECK(r.result && strstr(r.result, "\"value\":6.6"), "result: %s", r.result ? r.result : "(none)");
    CHECK(r.result && strstr(r.result, "\"faults\":[]"), "faults: %s", r.result ? r.result : "");
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

/* B2: print() keeps each line's time and numbers as they were (a loop's), the result formats them; past 64 dropped. */
static long t_us_at(const char *s, unsigned nth)
{
    for (const char *p = s; (p = strstr(p, "\"t_us\":")) != NULL; p++)
        if (nth-- == 0) return strtol(p + 7, NULL, 10);
    return -1;
}
/* L13: a stretch of 40 s without a clock read (a command that blocks that long) keeps its 40 s: the counter wraps
   every 17.18 s, and with the microsecond clock now_ext counts the wraps it cannot see (without it: 40 s mod 17.18 s) */
static uint32_t f_us(void) { return (uint32_t)(g_clock / (SEQ_TICKS_PER_S / 1000000u)); }
static void test_clock_long_stretch(void)
{
    for (int with_us = 0; with_us < 2; with_us++) {
        seq_hooks_t h = k_hooks;
        if (with_us) h.us = f_us;
        reset();
        compile("def main(bp):\n    bp.adc_read(\"ext\")\n    bp.gpio(1).high()\n");
        g_adc_cost = 40ull * SEQ_TICKS_PER_S;
        seq_run_t r; seq_err_t e;
        CHECK(seq_prepare(&r, &h, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s", e.msg);
        seq_run_sync(&r);
        int64_t end = -1;
        for (unsigned i = 0; i < r.nsteps; i++)
            if (r.steps[i].kind == SQ_K_CALL && r.res[i].ran == 1) end = (int64_t)r.res[i].end_us;
        if (with_us) CHECK(end >= 40000000 && end < 40100000, "40 s stretch: the last step ends at %lld us", (long long)end);
        else CHECK(end >= 0 && end < 17200000, "without the us clock the wraps are lost (as before): %lld us", (long long)end);
        seq_run_free(&r);
        g_adc_cost = 0;
    }
}

/* L12: `a and b` at the top of an if/elif condition short-circuits: b's read runs only when a holds */
static unsigned calls_with(const char *s)
{
    unsigned n = 0;
    for (unsigned i = 0; i < g_ncalls; i++) n += strstr(g_calls[i].json, s) != NULL;
    return n;
}
/* The SDK's words, now the language's own: a < b < c, n += 1, assert, v.voltage, with prepare(), cancel_at_end. */
static void sdk_words_run(const char *src, const char *args, int failed, const char *ran)
{
    reset();
    compile(src);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, args, NULL, &e) == 0, "prepare %s: %s | %s", args, e.msg, e.fix);
    seq_run_sync(&r);
    CHECK((int)r.failed == failed && (!ran || calls_with(ran) == 1), "%s %s: failed %d, %s ran %u times", src, args, (int)r.failed,
          ran ? ran : "-", ran ? calls_with(ran) : 0u);
    seq_run_free(&r);
}

static void test_sdk_words(void)
{
    static const char *const chain = "def seq(bp, v=2):\n    if 1 < v <= 2 < 5:\n        bp.ping()\n    else:\n        bp.power_status()\n";
    sdk_words_run(chain, "{\"v\":2}", 0, "ping");
    sdk_words_run(chain, "{\"v\":1}", 0, "power_status");   /* the first comparison is false */
    sdk_words_run(chain, "{\"v\":3}", 0, "power_status");   /* the second */
    sdk_words_run("def seq(bp):\n    n = 0\n    n += 2\n    n *= 3\n    n -= 1\n    n /= 5\n    if n == 1:\n        bp.ping()\n", "{}", 0, "ping");
    sdk_words_run("def seq(bp):\n    n = 0\n    for i in range(3):\n        n += 1\n    if n == 3:\n        bp.ping()\n", "{}", 0, "ping");
    sdk_words_run("def seq(bp, v=0):\n    assert v > 1\n", "{\"v\":0}", 1, NULL);
    sdk_words_run("def seq(bp, v=0):\n    assert v > 1, \"too low\"\n", "{\"v\":2}", 0, NULL);
    sdk_words_run("def seq(bp):\n    v = bp.adc_read(\"ext\")\n    if v.voltage > 3 and v.value < 4:\n        bp.ping()\n", "{}", 0, "ping");
    sdk_words_run("def seq(bp):\n    with prepare():\n        bp.power_status()\n    try:\n        bp.ping()\n    finally:\n        pass\n", "{}", 0, "ping");
    sdk_words_run("def seq(bp):\n    with task(cancel_at_end=False):\n        bp.power_status()\n    bp.ping()\n", "{}", 0, "ping");
    /* a failed check names its values: the sides of the comparison that are not plain numbers */
    static const struct { const char *src; const char *msg; } ck[] = {
        { "def seq(bp, v=2.5):\n    assert v > 3.0\n", "check failed: v > 3.0 (v = 2.5)" },
        { "def seq(bp, v=2.5, lo=3):\n    check(v >= lo, \"rail low\")\n", "check failed: rail low (2.5 >= 3)" },
        { "def seq(bp, v=2.5, lo=3):\n    assert v * 2 == lo + 1\n", "check failed: v * 2 == lo + 1 (v * 2 = 5, lo + 1 = 4)" },
        { "def seq(bp, v=2.5):\n    assert v > 3 and v < 4\n", "check failed: v > 3 and v < 4" },
        { "def seq(bp):\n    v = bp.adc_read(\"ext\")\n    assert v > 5\n", "check failed: v > 5 (v = 3.3)" },
    };
    for (unsigned i = 0; i < sizeof(ck) / sizeof(ck[0]); i++) {
        reset();
        compile(ck[i].src);
        seq_run_t r; seq_err_t e;
        CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare ck %u: %s", i, e.msg);
        seq_run_sync(&r);
        char m[128];
        CHECK(r.failed && !strcmp(seq_fault_text(&r, m, sizeof(m)), ck[i].msg), "check %u: [%s]", i, r.failed ? seq_fault_text(&r, m, sizeof(m)) : "passed");
        seq_run_free(&r);
    }
    /* without a message, the assert's message is the condition's text, its blanks folded */
    reset();
    compile("def seq(bp, v=0):\n    assert (v  >\n            1)\n");
    CHECK(memmem(g_prog, g_plen, "(v > 1)", 7) != NULL, "the assert's text is its message");
}

static void test_and_short_circuit(void)
{
    static const char *const src =
        "def seq(bp, ready=0, gate=1):\n"
        "    if ready and bp.adc_read(\"ext\") > 1:\n"
        "        bp.ping()\n"
        "    elif gate and not ready and bp.adc_read(\"ext\") > 5:\n"
        "        bp.gpio(1).high()\n"
        "    else:\n"
        "        bp.power_status()\n";
    static const struct { const char *args; unsigned reads; const char *ran; } k[] = {
        { "{\"ready\":0,\"gate\":0}", 0, "power_status" },   /* neither arm reads */
        { "{\"ready\":1,\"gate\":0}", 1, "ping" },           /* the first arm's read, then its block */
        { "{\"ready\":0,\"gate\":1}", 1, "power_status" },   /* only the elif's read (3.3 V, not over 5) */
    };
    for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        reset();
        compile(src);
        seq_run_t r; seq_err_t e;
        CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, k[i].args, NULL, &e) == 0, "prepare %u: %s | %s", i, e.msg, e.fix);
        seq_run_sync(&r);
        CHECK(!r.failed && calls_with("adc_read") == k[i].reads && calls_with(k[i].ran) == 1, "%s: %u reads, %s ran %u times",
              k[i].args, calls_with("adc_read"), k[i].ran, calls_with(k[i].ran));
        seq_run_free(&r);
    }
    /* `or` at the top keeps the whole expression (both sides evaluated, as before) */
    reset();
    compile("def seq(bp, ready=1):\n    if ready or bp.adc_read(\"ext\") > 1000:\n        bp.ping()\n");
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare or: %s", e.msg);
    seq_run_sync(&r);
    CHECK(calls_with("adc_read") == 1 && calls_with("ping") == 1, "or: %u reads", calls_with("adc_read"));
    seq_run_free(&r);
    /* the right side of a split `and` may divide: it runs only when the left holds (refused before) */
    reset();
    compile("def seq(bp, n=0):\n    if n != 0 and 10 / n > 1:\n        bp.ping()\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare n != 0 and 10 / n: %s", e.msg);
    seq_run_sync(&r);
    CHECK(!r.failed && calls_with("ping") == 0, "n = 0: failed %d", r.failed);
    seq_run_free(&r);
}

static void test_prints(void)
{
    reset();
    compile("def main(bp, name=\"pod\"):\n"
            "    print(\"start\", name)\n"
            "    for i in range(3):\n"
            "        v = bp.adc_read(\"ext\")\n"
            "        print(\"i\", i, v * 2, [1, 2.5], b\"\\x01A\")\n"
            "        sleep(1 * ms)\n"
            "    log(\"done\", 1.5)\n");
    CHECK(g_prog[2] == SQ_VERSION, "format %u", g_prog[2]);
    seq_run_t r; seq_err_t e;
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s | %s", e.msg, e.fix);
    seq_run_sync(&r);
    CHECK(strcmp(seq_run_status(&r), "done") == 0, "status %s", seq_run_status(&r));
    const char *j = r.result ? r.result : "";
    CHECK(strstr(j, "\"prints\":[{\"line\":2,\"sec\":\"body\",\"t_us\":") != NULL, "first: %s", j);
    CHECK(strstr(j, "\"text\":\"start pod\"") != NULL, "start: %s", j);
    CHECK(strstr(j, "\"text\":\"i 0 6.6 [1, 2.5] b'\\\\x01\\\\x41'\"") != NULL, "i 0: %s", j);
    CHECK(strstr(j, "\"text\":\"i 2 6.6 [1, 2.5] b'\\\\x01\\\\x41'\"") != NULL, "i 2: %s", j);
    CHECK(strstr(j, "\"text\":\"done 1.5\"}],\"prints_dropped\":0") != NULL, "done: %s", j);
    const long t1 = t_us_at(strstr(j, "\"prints\""), 1), t3 = t_us_at(strstr(j, "\"prints\""), 3);
    CHECK(t1 >= 0 && t3 - t1 > 1900 && t3 - t1 < 2300, "loop prints' times %ld %ld: %s", t1, t3, strstr(j, "\"prints\""));
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);

    reset();
    compile("def main(bp):\n    for i in range(70):\n        print(i)\n");
    CHECK(seq_prepare(&r, &k_hooks, g_prog, g_plen, "{}", NULL, &e) == 0, "prepare: %s", e.msg);
    seq_run_sync(&r);
    j = r.result ? r.result : "";
    CHECK(strstr(j, "\"text\":\"63\"}],\"prints_dropped\":6") != NULL, "dropped: %s", j);
    seq_run_free(&r);
    CHECK(g_alloc_live == 0, "leak %u", g_alloc_live);
}

int main(void)
{
    test_prints();
    test_clock_long_stretch();
    test_and_short_circuit();
    test_sdk_words();
    test_calls();
    test_tasks();
    test_fault_sets();
    test_uart_wait();
    test_adc_wait();
    test_can_wait();
    test_reply_data();
    test_vars();
    test_flow_capture();
    test_cap_parts();
    test_call_vars();
    test_flow_loop();
    test_yield();
    test_leave_body();
    test_late_saturates();
    test_deadline_wait();
    test_range_limit();
    test_flow_branch();
    test_flow_wait();
    test_flow_times();
    test_run_ok();
    test_wire_profile();
    test_fault();
    test_j1_interlock();
    test_abort();
    test_prepare_errors();
    test_requests();
    test_long();
    test_long_plan();
    test_deferred_checks();
    test_bytes_args();
    test_before_body();
    test_safety();
    if (fails) { printf("test_seq_run: %d FAILED\n", fails); return 1; }
    printf("test_seq_run: all checks passed\n");
    return 0;
}
