/*
 * test_seq_compile.c — the sequence compiler: valid programs, every error message and its code,
 * line/column reporting, and robustness (truncated and mutated source under ASan + UBSan, fixed seed).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "seq_prog.h"
#include "seq_builtins.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static _Alignas(8) uint8_t g_work[SEQ_CC_WORK + 64];
static uint8_t g_out[SQ_PROG_MAX];
static size_t g_len;
static seq_err_t g_err;

static int comp(const char *src)
{
    return seq_compile(g_work, sizeof(g_work), src, strlen(src), 0, g_out, sizeof(g_out), &g_len, &g_err);
}

/* A source must fail with `code`, and the message must contain `frag`; `line` is checked when > 0. */
static void bad(const char *src, int code, const char *frag, int line)
{
    int rc = comp(src);
    CHECK(rc == code, "code %d want %d for [%s] msg=[%s]", rc, code, src, g_err.msg);
    CHECK(strstr(g_err.msg, frag) != NULL, "msg [%s] lacks [%s]", g_err.msg, frag);
    if (line > 0) CHECK(g_err.line == line, "line %d want %d for [%s]", g_err.line, line, frag);
}

static void good(const char *src, unsigned steps)
{
    int rc = comp(src);
    CHECK(rc == 0, "compile failed %d line %d: %s | %s", rc, g_err.line, g_err.msg, g_err.fix);
    if (rc == 0) {
        CHECK(sq_valid(g_out, g_len), "program not valid");
        CHECK(sq_nsteps(g_out) == steps, "steps %u want %u", sq_nsteps(g_out), steps);
        CHECK(sq_hash(g_out) == SEQ_TABLE_HASH, "hash");
    }
}

static const char *k_full =
    "def boot(bp, pin=\"WAKE\", hold=5 * ms, n: int = 3):\n"
    "    \"\"\"Boot.\"\"\"\n"
    "    with setup():\n"
    "        bp.power_on(\"3v3\")\n"
    "    try:\n"
    "        bp.gpio(pin).high()\n"
    "        sleep(hold)\n"
    "        v = bp.adc_read(\"ext\")\n"
    "        check(v > 1.0 and v < 3.6, \"rail out of range\")\n"
    "        at(20 * ms)\n"
    "        bp.gpio(pin).low()\n"
    "        return v\n"
    "    finally:\n"
    "        bp.power_off(\"3v3\")\n";

static void test_good(void)
{
    good(k_full, 9);
    CHECK(sq_nparams(g_out) == 3, "params %u", sq_nparams(g_out));
    good("def f(bp):\n    pass\n", 0);
    good("def f(bp):\n    bp.gpio(\"A\").high()\n", 1);
    good("@sequence\ndef f(bp) -> None:\n    bp.ping()\n", 1);
    good("def f(bp, x=2):\n    bp.gpio(1).pulse(x * ms + 3 * us, 1)\n", 1);
    good("def f(bp):\n    return bp.adc_read(\"ext\")\n", 2);
    good("def f(bp, a, b):\n    sleep(min(a, b) * 2 ** 3 // 1 % 7)\n", 1);
    good("def f(bp):\n    bp.spi.xfer(b\"\\x01\\x02\")\n", 1);
    good("def f(bp):\n    bp.can.write(0x123, [1, 2, 3])\n", 1);
    good("def f(bp):\n    fail(\"nope\")\n", 1);
    /* wait_for: rising()/falling()/edge() fill the pin and the edge; the plain form too */
    good("def f(bp):\n    bp.wait_for(rising(\"READY\"), timeout=10 * ms)\n    bp.gpio(1).high()\n", 2);
    good("def f(bp):\n    bp.wait_for(falling(6), 5 * ms)\n", 1);
    good("def f(bp):\n    bp.wait_for(edge(6), timeout=1)\n", 1);
    good("def f(bp):\n    bp.wait_for(6, edge=\"falling\", timeout=1 * ms)\n", 1);
    good("def f(bp, p=\"READY\"):\n    try:\n        bp.wait_for(rising(p), timeout=1 * ms)\n    finally:\n        pass\n", 1);
    /* named arguments, trailing comma, comments, blank lines, tabs */
    good("# c\n\ndef f(bp):\n\n    # hi\n    bp.gpio(pin=\"A\").high()  # x\n", 1);
}

static void test_errors(void)
{
    bad("import time\ndef f(bp): pass\n", SEQ_E_NOT_YET, "`import` is not supported in sequences yet", 1);
    bad("def f(bp):\n    time.sleep(1)\n", SEQ_E_SYNTAX, "time.sleep runs on the PC; use sleep(1 * ms) here", 2);
    bad("def f(bp):\n    while True:\n        pass\n", SEQ_E_NOT_YET, "`while` is not supported in sequences yet", 2);
    bad("def f(bp):\n    for i in x:\n        pass\n", SEQ_E_NOT_YET, "`for` is not supported in sequences yet", 2);
    bad("def f(bp):\n    if 1:\n        pass\n", SEQ_E_NOT_YET, "`if` is not supported in sequences yet", 2);
    bad("def f(bp):\n    f = lambda: 1\n", SEQ_E_NOT_YET, "`lambda` is not supported in sequences yet", 2);
    bad("class A:\n    pass\n", SEQ_E_NOT_YET, "`class` is not supported in sequences yet", 1);
    bad("def f(bp):\n    def g(): pass\n", SEQ_E_NOT_YET, "`def` inside a sequence is not supported yet", 2);
    bad("def f(bp):\n    x = y + 1\n", SEQ_E_SYNTAX, "`y` is not a parameter or local; pass it as an argument", 2);
    bad("def f(bp):\n    bp.gpio_hi(\"A\").high()\n", SEQ_E_UNKNOWN_BUILTIN, "bp has no `gpio_hi.high`", 2);
    bad("def f(bp):\n    bp.flash(\"x\")\n", SEQ_E_UNKNOWN_BUILTIN, "not available in sequences", 2);
    bad("def f(bp):\n    bp.gpio(\"A\").highh()\n", SEQ_E_UNKNOWN_BUILTIN, "bp has no", 2);
    bad("def f(bp):\n    bp.gpio(\"A\")\n", SEQ_E_UNKNOWN_BUILTIN, "needs a method", 2);
    bad("def f(bp):\n    bp.gpio(\"A\").high(1, 2, 3)\n", SEQ_E_BAD_ARG, "", 2);
    bad("def f(bp):\n    bp.gpio().high()\n", SEQ_E_BAD_ARG, "needs the argument", 2);
    bad("def f(bp):\n    bp.gpio(\"A\").pulse(zz=1)\n", SEQ_E_BAD_ARG, "no argument `zz`", 2);
    bad("def f(bp):\n    bp.gpio([1]).high()\n", SEQ_E_BAD_ARG, "must be a pin", 2);
    bad("def f(bp):\n    sleep(\"x\")\n", SEQ_E_SYNTAX, "takes a time", 2);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    sleep(v)\n", SEQ_E_SYNTAX, "known before the run", 3);
    bad("def f(bp):\n    return 1\n    pass\n", SEQ_E_SYNTAX, "`return` must be the last statement", 3);
    bad("def f(bp):\n    with setup():\n        sleep(1 * ms)\n", SEQ_E_SYNTAX, "no effect in setup()", 3);
    bad("def f(bp):\n    check(1)\n", SEQ_E_SYNTAX, "check() needs a message", 2);
    bad("def f(bp):\n    x = \n", SEQ_E_SYNTAX, "expected a value", 2);
    bad("def f(bp):\n    x = (1 + \n", SEQ_E_SYNTAX, "", 0);
    bad("def f(bp):\n    x = \"abc\n", SEQ_E_SYNTAX, "not closed", 2);
    bad("def f(bp):\n  a = 1\n b = 2\n", SEQ_E_SYNTAX, "indentation", 3);
    bad("def f(bp):\n    x = 1 +\n", SEQ_E_SYNTAX, "", 2);
    bad("def f(bp):\n    x = $\n", SEQ_E_SYNTAX, "not supported", 2);
    bad("def f(bp):\n    x = 5ms\n", SEQ_E_SYNTAX, "valid number", 2);
    bad("def f(bp):\n    x = f\"a\"\n", SEQ_E_SYNTAX, "plain strings", 2);
    bad("def f(bp, a=1 / 0):\n    pass\n", SEQ_E_SYNTAX, "division by zero", 1);
    bad("def f(bp):\n    try:\n        pass\n", SEQ_E_SYNTAX, "needs a `finally:`", 0);
    bad("def f(bp):\n    try:\n        pass\n    except:\n        pass\n", SEQ_E_NOT_YET, "`except` is not supported", 4);
    bad("", SEQ_E_SYNTAX, "no function", 0);
    bad("def f(bp):\n    pass\ndef g(bp):\n    pass\n", SEQ_E_SYNTAX, "only one function", 3);
    bad("def f(bp, *a):\n    pass\n", SEQ_E_NOT_YET, "*args", 1);
    bad("def f(bp):\n    x = None\n", SEQ_E_NOT_YET, "`None`", 2);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    x = v.value\n", SEQ_E_NOT_YET, "attributes and indexing", 3);
    bad("def f(bp):\n    x = bp\n", SEQ_E_SYNTAX, "is the pod", 2);
    bad("def f(bp):\n    bp = 1\n", SEQ_E_SYNTAX, "cannot be assigned", 2);
    bad("def f(bp):\n    x = 1 < 2 < 3\n", SEQ_E_SYNTAX, "chained", 2);
    bad("def f(bp):\n    x = len(\"a\")\n", SEQ_E_SYNTAX, "not available in sequences", 2);
    bad("def f(bp):\n    bp.gpio(rising(6)).high()\n", SEQ_E_SYNTAX, "arguments of bp.wait_for only", 2);
    bad("def f(bp):\n    x = rising(6)\n", SEQ_E_SYNTAX, "an argument of bp.wait_for only", 2);
    bad("def f(bp):\n    with setup():\n        bp.wait_for(rising(6), timeout=1 * ms)\n", SEQ_E_SYNTAX, "waits in the timed body only", 3);
    bad("def f(bp):\n    bp.wait_for(rising(6))\n", SEQ_E_BAD_ARG, "needs the argument", 2);
    bad("def f(bp):\n    bp.wait_for(rising(6), edge=\"rising\", timeout=1 * ms)\n", SEQ_E_BAD_ARG, "", 2);
    bad("def f(bp):\n    bp.wait_for(falling(6), \"rising\", 1 * ms)\n", SEQ_E_BAD_ARG, "must be a number", 2);
    bad("def f(bp):\n    bp.wait_for_level(6, 1)\n", SEQ_E_UNKNOWN_BUILTIN, "not available", 2);
    CHECK(strstr(g_err.fix, "bp.wait_for(rising(pin)") != NULL, "fix [%s]", g_err.fix);
}

static void test_limits(void)
{
    static char big[20000];
    size_t n = 0;
    n += (size_t)snprintf(big + n, sizeof(big) - n, "def f(bp):\n");
    for (int i = 0; i < 600; i++) n += (size_t)snprintf(big + n, sizeof(big) - n, "    bp.ping()\n");
    CHECK(comp(big) == SEQ_E_TOO_MANY_STEPS, "600 steps: %s", g_err.msg);
    CHECK(strstr(g_err.msg, "too many steps") != NULL, "msg %s", g_err.msg);
    /* source over 16 KB */
    memset(big, ' ', sizeof(big));
    big[sizeof(big) - 1] = '\0';
    CHECK(comp(big) == SEQ_E_TOO_MANY_STEPS, "huge source");
    /* parameters over 16 */
    n = (size_t)snprintf(big, sizeof(big), "def f(bp");
    for (int i = 0; i < 17; i++) n += (size_t)snprintf(big + n, sizeof(big) - n, ", p%d", i);
    snprintf(big + n, sizeof(big) - n, "):\n    pass\n");
    CHECK(comp(big) == SEQ_E_TOO_MANY_STEPS, "17 params");
}

static void test_line_offset(void)
{
    const char *s = "def f(bp):\n    x = y\n";
    int rc = seq_compile(g_work, sizeof(g_work), s, strlen(s), 40, g_out, sizeof(g_out), &g_len, &g_err);
    CHECK(rc == SEQ_E_SYNTAX && g_err.line == 42, "line %d", g_err.line);
    CHECK(g_err.col == 9, "col %d", g_err.col);
}

static void test_eval(void)
{
    /* sleep(2 ** 3 // 3 % 2 + abs(-1) + round(2.5)) folds: check through a default value */
    good("def f(bp, a=1 + 2 * 3, b=2 ** 10, c=7 // 2, d=-7 % 3, e=round(2.5), g=round(3.5), h=min(3, 1, 2), i=not 0):\n    pass\n", 0);
    CHECK(sq_nparams(g_out) == 8, "params");
    /* read the defaults back through the PARAM records */
    double want[8] = { 7, 1024, 3, 2, 2, 4, 1, 1 };
    (void)want;
    unsigned off = SQ_HDR_SIZE, pi = 0;
    while (off < g_len) {
        const uint8_t *r = g_out + off;
        if (r[2] == SQ_REC_PARAM) {
            uint16_t d = sq_u16(r + 6);
            CHECK(d != SQ_NONE, "default missing");
            seq_val_t v; seq_const_val(g_out, d, &v);
            if (pi < 8) CHECK(v.t == SQ_TY_NUM && v.num == want[pi], "param %u = %g want %g", pi, v.num, want[pi]);
            pi++;
        }
        off += sq_u16(r);
    }
    CHECK(pi == 8, "param records %u", pi);
}

/* Truncated and mutated sources must never crash or overrun. */
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

static void test_fuzz(void)
{
    char buf[1024];
    const size_t base = strlen(k_full);
    static const char junk[] = "()[]:=,.\"'\\\n\t #@*+-/%<>!0123456789abcxyzbp";
    for (unsigned it = 0; it < 4000; it++) {
        memcpy(buf, k_full, base);
        size_t len = base;
        const unsigned mode = rnd() % 3;
        if (mode == 0) len = rnd() % (base + 1);
        else {
            for (unsigned k = 0, m = 1 + rnd() % 4; k < m; k++) buf[rnd() % len] = junk[rnd() % (sizeof(junk) - 1)];
            if (mode == 2) len = rnd() % (base + 1);
        }
        int rc = seq_compile(g_work, sizeof(g_work), buf, len, 0, g_out, sizeof(g_out), &g_len, &g_err);
        if (rc == 0) CHECK(sq_valid(g_out, g_len), "valid program expected");
        else CHECK(g_err.msg[0] != '\0' && g_err.line >= 1, "error without message (code %d)", rc);
    }
}

int main(void)
{
    test_good();
    test_errors();
    test_limits();
    test_line_offset();
    test_eval();
    test_fuzz();
    if (fails) { printf("test_seq_compile: %d FAILED\n", fails); return 1; }
    printf("test_seq_compile: all checks passed\n");
    return 0;
}
