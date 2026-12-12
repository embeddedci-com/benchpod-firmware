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
    bad("def f(bp):\n    while True:\n        pass\n", SEQ_E_SYNTAX, "`while` runs only inside `with deadline(T):`", 2);
    bad("def f(bp):\n    for i in x:\n        pass\n", SEQ_E_NOT_YET, "a for loop runs over range(...) only", 2);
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
    bad("def f(bp):\n    with setup():\n        sleep(1 * ms)\n", SEQ_E_SYNTAX, "no effect in prepare()", 3);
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
    bad("def f(bp):\n    pass\ndef g(bp):\n    pass\n", SEQ_E_SYNTAX, "`f` is never called", 1);
    bad("def f(bp, *a):\n    pass\n", SEQ_E_NOT_YET, "*args", 1);
    bad("def f(bp):\n    x = None\n", SEQ_E_NOT_YET, "`None`", 2);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    x = v.data[0]\n", SEQ_E_NOT_YET, "attributes and indexing", 3);
    bad("def f(bp, v=1):\n    x = 1 < abs(v) < 3\n", SEQ_E_SYNTAX, "chained comparison needs a name", 2);
    bad("def f(bp):\n    m += 1\n", SEQ_E_SYNTAX, "has no value yet", 2);
    bad("def f(bp, v=1):\n    assert v > 0, 5\n", SEQ_E_SYNTAX, "plain string", 2);
    bad("def f(bp):\n    with task(cancel_at_end=1):\n        bp.ping()\n", SEQ_E_SYNTAX, "cancel_at_end", 2);
    bad("def f(bp):\n    x = bp\n", SEQ_E_SYNTAX, "is the pod", 2);
    bad("def f(bp):\n    bp = 1\n", SEQ_E_SYNTAX, "cannot be assigned", 2);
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

/* Findings of the 2026-12-09 review. */
static void test_review(void)
{
    /* C1: the end of the source inside a bracket is an error at the bracket (it looped forever) */
    bad("def f(bp, a=1):\n    if a:\n        x = (1\n", SEQ_E_SYNTAX, "this bracket is never closed", 3);
    CHECK(g_err.col == 13, "col %d", g_err.col);
    bad("@on_pod(", SEQ_E_SYNTAX, "never closed", 1);
    bad("def f(bp):\n    bp.gpio(1).pulse(5 * us,\n", SEQ_E_SYNTAX, "never closed", 2);
    bad("def f(bp):\n    with deadline(5 * ms):\n        while bp.gpio(6).read() == [0:\n            pass\n", SEQ_E_SYNTAX, "", 0);
    bad("def f(bp", SEQ_E_SYNTAX, "never closed", 1);

    /* C2: expressions and blocks nest within what the hw worker's stack holds (CC_NEST, CC_BLOCKS) */
    good("def f(bp, a=1):\n    x = ((((((((a))))))))\n    return x\n", 1);
    bad("def f(bp, a=1):\n    x = (((((((((a)))))))))\n    return x\n", SEQ_E_SYNTAX, "nests too deeply", 2);
    bad("def f(bp):\n    x = ((((((((((((((((((((1))))))))))))))))))))\n", SEQ_E_SYNTAX, "nests too deeply", 2);
    good("def f(bp, a=1):\n    check(not not not not not not not not not not not not a, \"x\")\n", 1);
    bad("def f(bp, a=1):\n    check(not not not not not not not not not not not not not not not not a, \"x\")\n", SEQ_E_SYNTAX, "nests too deeply", 2);
    bad("def f(bp, a=1):\n    x = - - - - - - - - - - - - - - - - - - - - - - a\n", SEQ_E_SYNTAX, "nests too deeply", 2);
    bad("def f(bp):\n    x = 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2 ** 2\n", SEQ_E_SYNTAX, "", 2);
    good("def f(bp, a=1):\n    x = abs(min(a, max(a, round(a, 2))))\n    return x\n", 1);
    good("def f(bp, a=1):\n    x = abs(abs(abs(abs(abs(a)))))\n    return x\n", 1);
    bad("def f(bp, a=1):\n    x = abs(abs(abs(abs(abs(abs(a))))))\n", SEQ_E_SYNTAX, "nests too deeply", 2);
    good("def f(bp, a=1, b=2, c=3, d=4):\n    check(a or b and c == d | a ^ b & c << d + a * -b ** c, \"x\")\n", 1);
    /* a read's arguments count on from where the read is */
    good("def f(bp):\n    x = 2 * (bp.adc_read(\"ext\") + 1)\n    return x\n", 2);
    bad("def f(bp):\n    x = ((bp.gpio((((1)))).read()))\n", SEQ_E_SYNTAX, "nests too deeply", 2);
    /* blocks: 5 inside each other */
    good("def f(bp, a=1):\n    if a:\n        if a:\n            if a:\n                if a:\n                    if a:\n                        bp.ping()\n", 6);
    bad("def f(bp, a=1):\n    if a:\n        if a:\n            if a:\n                if a:\n                    if a:\n                        if a:\n                            bp.ping()\n",
        SEQ_E_SYNTAX, "blocks nest too deeply", 7);
    /* a list in a list, a read in a list */
    bad("def f(bp):\n    bp.can.write(1, [1, [2]])\n", SEQ_E_SYNTAX, "a list literal holds numbers", 2);
    bad("def f(bp):\n    x = [bp.adc_read(\"ext\")]\n", SEQ_E_SYNTAX, "not reads", 2);

    /* C5: and / or give 0 or 1 and evaluate both sides. Where Python's value (an operand) would differ, refused. */
    bad("def f(bp, d=0):\n    sleep(d or 5 * ms)\n", SEQ_E_NOT_YET, "the value of `or` is used here", 2);
    CHECK(g_err.col == 13, "col %d", g_err.col);
    bad("def f(bp, d=0):\n    x = d and 5\n", SEQ_E_NOT_YET, "the value of `and` is used here", 2);
    bad("def f(bp, d=0):\n    return d or 1\n", SEQ_E_NOT_YET, "`or`", 2);
    bad("def f(bp, d=0, e=1):\n    check((d or e) == 1, \"x\")\n", SEQ_E_NOT_YET, "`or`", 2);
    bad("def f(bp, d=0, e=1):\n    x = (d or e) + 1\n", SEQ_E_NOT_YET, "`or`", 2);
    bad("def f(bp, p=0 or 5):\n    pass\n", SEQ_E_NOT_YET, "`or`", 1);
    bad("def f(bp):\n    bp.can.write(1, [0 or 5])\n", SEQ_E_NOT_YET, "`or`", 2);
    bad("def f(bp, d=0, e=1):\n    x = d > 0 or e\n", SEQ_E_NOT_YET, "`or`", 2);
    /* the same as Python: only the truth is used, or every value is 0 or 1 (`a and b` with b in 0/1) */
    good("def f(bp, d=0, e=1):\n    if d or e:\n        bp.ping()\n", 2);
    good("def f(bp, d=0, e=1):\n    check(d and e, \"x\")\n    check(not (d or e) or True, \"y\")\n", 2);
    good("def f(bp, d=0, e=1):\n    x = d > 0 and e < 2\n    y = d > 0 or e < 2 or False\n    z = d and e > 0\n    return x + y + z\n", 1);
    good("def f(bp, d=0, e=1):\n    with deadline(1 * ms):\n        while d or e:\n            sleep(10 * us)\n", 6);
    /* no short circuit: a division on the right of and/or that can fail is refused (by a non-zero constant is fine) */
    bad("def f(bp, n=0):\n    check(n != 0 and 10 / n > 1, \"x\")\n", SEQ_E_NOT_YET, "no short circuit", 2);
    bad("def f(bp, n=0):\n    if n == 0 or 10 % n == 1:\n        pass\n", SEQ_E_NOT_YET, "the right side of `or`", 2);
    bad("def f(bp, n=0, m=1):\n    check(m > 1 or (n > 0 and abs(1 // n) > 0), \"x\")\n", SEQ_E_NOT_YET, "no short circuit", 2);
    /* and a bit operator, a shift, ~ or a power that is not whole on a value read during the run */
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    check(v > 1 and (v & 1) == 0, \"x\")\n", SEQ_E_NOT_YET, "no short circuit", 3);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    check(v > 9 or (1 << v) > 2, \"x\")\n", SEQ_E_NOT_YET, "no short circuit", 3);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    check(v > 0 and ~v < 0, \"x\")\n", SEQ_E_NOT_YET, "no short circuit", 3);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    check(v > 0 and v ** 0.5 > 1, \"x\")\n", SEQ_E_NOT_YET, "no short circuit", 3);
    good("def f(bp, n=2):\n    v = bp.adc_read(\"ext\")\n    check(v > 0 and v ** 2 > 1 and (n & 2) == 2, \"x\")\n    check((v & 1) == 0 and v > 0, \"y\")\n", 3);
    good("def f(bp, n=0):\n    check(n != 0 and n / 2 > 1, \"x\")\n    check(10 / n > 1 and n != 0, \"y\")\n", 2);
    /* a list literal with a local known before the run; a 0 byte ends a text, so only bytes take it */
    good("def f(bp):\n    x = 5\n    bp.i2c.write(0x50, [x, 1])\n    bp.i2c.write(0x50, b\"a\\0b\")\n", 2);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    bp.i2c.write(0x50, [v, 1])\n", SEQ_E_SYNTAX, "not known before the run", 3);
    bad("def f(bp):\n    print(\"a\\0b\")\n", SEQ_E_SYNTAX, "bad escape", 2);
    bad("def f(bp):\n    bp.uart.write(\"a\\x00b\")\n", SEQ_E_SYNTAX, "bad escape", 2);

    /* smaller ones: the found text in the message, numbers cut or infinite, names cut, docstrings, reads with more after them */
    bad("def f(bp):\n    x = 1 +\n", SEQ_E_SYNTAX, "expected a value, found the end of the line", 2);
    CHECK(strstr(g_err.fix, "typo") != NULL, "fix [%s]", g_err.fix);
    bad("def f(bp):\n    x = 1234567890123456789012345678901234567890123456789012\n", SEQ_E_SYNTAX, "too many digits", 2);
    good("def f(bp):\n    x = 1234567890123456789012345678901234567890123456\n    return x\n", 1);
    bad("def f(bp):\n    x = 1e400\n", SEQ_E_SYNTAX, "too large", 2);
    bad("def f(bp):\n    x = 0x" "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff" "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff\n", SEQ_E_SYNTAX, "too large", 2);
    bad("def f(bp, a_very_long_parameter_name_number1=1, a_very_long_parameter_name_number2=2):\n    pass\n", SEQ_E_SYNTAX, "at most 31 characters", 1);
    good("def f(bp, a_parameter_name_of_31_chars_xy=1):\n    return a_parameter_name_of_31_chars_xy\n", 1);
    good("def f(bp):\n    \"\"\"Wait \\d ms, then pulse.\"\"\"\n    \"another \\q string statement\"\n    bp.ping()\n", 1);
    {
        static char doc[1200];
        size_t n = (size_t)snprintf(doc, sizeof(doc), "def f(bp):\n    \"\"\"");
        for (int i = 0; i < 70; i++) n += (size_t)snprintf(doc + n, sizeof(doc) - n, "docstring ");
        snprintf(doc + n, sizeof(doc) - n, "\"\"\"\n    bp.ping()\n");
        good(doc, 1);
    }
    good("def f(bp):\n    v = bp.adc_read(\"ext\") * 2\n    check(v > 1, \"low\")\n    return v\n", 3);
    good("def f(bp):\n    return bp.adc_read(\"ext\") > 1\n", 2);
    good("def f(bp):\n    v = bp.gpio(6).read() == 1\n    return v\n", 2);
    good("def f(bp):\n    v = bp.adc_read(\"ext\")\n    return v\n", 2);
}

/* Truncated and mutated sources must never crash or overrun. */
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

static const char *k_calls =
    "def rd(p, src=\"ext\"):\n"
    "    v = p.adc_read(src)\n"
    "    for i in range(2):\n"
    "        if v > i:\n"
    "            break\n"
    "    return v * 2\n"
    "def pulse(bp, pin, n=2):\n"
    "    bp.gpio(pin).high()\n"
    "    sleep(n * us)\n"
    "    x = rd(bp, src=\"int\")\n"
    "    bp.gpio(pin).low()\n"
    "@on_pod\n"
    "def main(bp, w=3):\n"
    "    pulse(bp, \"A\")\n"
    "    y = rd(bp)\n"
    "    for k in range(w):\n"
    "        pulse(bp, \"B\", n=k)\n"
    "    return rd(bp)\n";

static void fuzz_one(const char *src, unsigned iters)
{
    char buf[1024];
    const size_t base = strlen(src);
    static const char junk[] = "()[]:=,.\"'\\\n\t #@*+-/%<>!0123456789abcxyzbp";
    for (unsigned it = 0; it < iters; it++) {
        memcpy(buf, src, base);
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

static void test_fuzz(void)
{
    good(k_calls, 29);
    fuzz_one(k_full, 4000);
    fuzz_one(k_calls, 4000);
}

/* The same with sources that have blocks, polled waits, reads in expressions and lists (C1: an unclosed bracket in
   a block hung the compiler, and test_fuzz's source had no block). Each source is truncated and mutated. */
static const char *const k_flow[] = {
    "def f(bp, n=3, d=0):\n"
    "    with setup():\n"
    "        bp.power_on(\"3v3\")\n"
    "    try:\n"
    "        for i in range(n):\n"
    "            if i % 2 == 0 and d < 1:\n"
    "                bp.gpio(1).pulse(5 * us, 1)\n"
    "            elif abs(i - n) > 1:\n"
    "                continue\n"
    "            else:\n"
    "                bp.can.write(0x123, [1, 2, 3 * 4])\n"
    "        with deadline(50 * ms, fault=True):\n"
    "            while bp.gpio(6).read() == 0:\n"
    "                sleep(100 * us)\n"
    "        bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=20 * ms)\n"
    "        v = 2 * (bp.adc_read(\"ext\") + 1)\n"
    "        check(not (v > 3.6 or v < 1.0), \"rail\")\n"
    "        return v\n"
    "    finally:\n"
    "        bp.power_off(\"3v3\")\n",
    "@on_pod\n"
    "def g(bp, x=6):\n"
    "    \"\"\"Doc.\"\"\"\n"
    "    if (x & 2) == 2:\n"
    "        if x > 1:\n"
    "            y = min(x, max(1, -x ** 2))\n"
    "            bp.dac_output(\"3v3\", y * mV)\n"
    "    bp.wait_for(rising(\"READY\"), timeout=10 * ms)\n",
};

static void test_fuzz_flow(void)
{
    char buf[1024];
    static const char junk[] = "()[]:=,.\"'\\\n\t #@*+-/%<>!0123456789abcxyzbp";
    for (unsigned si = 0; si < sizeof(k_flow) / sizeof(k_flow[0]); si++) {
        const size_t base = strlen(k_flow[si]);
        good(k_flow[si], si == 0 ? 28u : 5u);   /* the corpus itself compiles (its `if ... and ...`: two branches) */
        for (unsigned it = 0; it < 6000; it++) {
            memcpy(buf, k_flow[si], base);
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
}

/* Step i of the last program: kind, id, flags (and the record offset). */
static const uint8_t *step_rec(unsigned i)
{
    unsigned off = SQ_HDR_SIZE, k = 0;
    while (off < g_len) {
        const uint8_t *r = g_out + off;
        if (r[2] == SQ_REC_STEP && k++ == i) return r;
        off += sq_u16(r);
    }
    return NULL;
}
static void want_step(unsigned i, int kind, int id, int flags)
{
    const uint8_t *r = step_rec(i);
    CHECK(r != NULL, "no step %u", i);
    if (!r) return;
    CHECK(r[5] == kind, "step %u kind %u want %d", i, r[5], kind);
    if (id >= 0) CHECK(sq_u16(r + 6) == id, "step %u id %u want %d", i, sq_u16(r + 6), id);
    if (flags >= 0) CHECK(r[13] == flags, "step %u flags %#x want %#x", i, r[13], flags);
}

static void test_flow(void)
{
    /* if / elif / else: BRANCH to the next arm, JUMP to the end */
    good("def f(bp, x=1):\n    if x > 1:\n        bp.gpio(1).high()\n    elif x > 0:\n        bp.gpio(2).high()\n    else:\n        bp.gpio(3).high()\n    bp.ping()\n", 8);
    want_step(0, SQ_K_BRANCH, 3, 0); want_step(1, SQ_K_CALL, -1, -1); want_step(2, SQ_K_JUMP, 7, 0);
    want_step(3, SQ_K_BRANCH, 6, 0); want_step(5, SQ_K_JUMP, 7, 0); want_step(6, SQ_K_CALL, -1, -1);
    good("def f(bp):\n    if True:\n        pass\n", 1);
    want_step(0, SQ_K_BRANCH, 1, 0);
    /* a read in the condition becomes a step before the branch; a top `and` chain branches on each part, so the
       second read comes after the first branch (it runs only when the first part holds) */
    good("def f(bp):\n    if bp.adc_read(\"ext\") > 1.5 and bp.gpio(6).read() == 1:\n        bp.gpio(1).high()\n", 5);
    want_step(0, SQ_K_CALL, -1, SQ_SF_RESULT); want_step(1, SQ_K_BRANCH, 5, 0); want_step(2, SQ_K_CALL, -1, SQ_SF_RESULT);
    want_step(3, SQ_K_BRANCH, 5, 0);
    /* with `or` at the top it stays one expression: both reads, then one branch */
    good("def f(bp):\n    if bp.adc_read(\"ext\") > 1.5 or bp.gpio(6).read() == 1:\n        bp.gpio(1).high()\n", 4);
    want_step(0, SQ_K_CALL, -1, SQ_SF_RESULT); want_step(1, SQ_K_CALL, -1, SQ_SF_RESULT); want_step(2, SQ_K_BRANCH, 4, 0);
    /* nesting depth 4 */
    good("def f(bp, a=1):\n    if a:\n        if a:\n            if a:\n                if a:\n                    bp.ping()\n", 5);
    /* for: LOOP (slot 0) .. LOOP_END back; the variable in an expression; break and continue */
    good("def f(bp):\n    for i in range(20):\n        bp.gpio(13).pulse(5 * us, 1)\n        sleep(10 * ms)\n", 4);
    want_step(0, SQ_K_LOOP, 4, 0); want_step(3, SQ_K_LOOP_END, 0, 0);
    good("def f(bp):\n    for i in range(2, 10, 2):\n        for j in range(3):\n            check(i * j < 100, \"x\")\n            if j == 1:\n                continue\n            if i == 8:\n                break\n", 9);
    want_step(1, SQ_K_LOOP, 8, 0x10); want_step(4, SQ_K_JUMP, 7, 0); want_step(6, SQ_K_JUMP, 8, 0); want_step(7, SQ_K_LOOP_END, 1, 0x10);
    want_step(8, SQ_K_LOOP_END, 0, 0);
    /* while inside a deadline: LOOP (WHILE, its slot counts), the read, BRANCH out, the body, LOOP_END back */
    good("def f(bp):\n    with deadline(50 * ms, fault=True):\n        while bp.gpio(6).read() == 0:\n            sleep(100 * us)\n    bp.ping()\n", 8);
    want_step(0, SQ_K_DEADLINE, 6, SQ_SF_FAULT); want_step(1, SQ_K_LOOP, 6, SQ_SF_WHILE); want_step(2, SQ_K_CALL, -1, SQ_SF_RESULT);
    want_step(3, SQ_K_BRANCH, 6, 0); want_step(5, SQ_K_LOOP_END, 1, SQ_SF_WHILE); want_step(6, SQ_K_DEADLINE_END, 0, 0);
    /* continue goes to the LOOP_END, break past it */
    good("def f(bp):\n    with deadline(5 * ms):\n        while True:\n            if bp.gpio(1).read():\n                continue\n            break\n", 9);
    want_step(1, SQ_K_LOOP, 8, SQ_SF_WHILE); want_step(5, SQ_K_JUMP, 7, 0); want_step(6, SQ_K_JUMP, 8, 0); want_step(7, SQ_K_LOOP_END, 1, SQ_SF_WHILE);
    /* a polled wait */
    good("def f(bp):\n    bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=20 * ms)\n    bp.gpio(1).high()\n", 7);
    want_step(0, SQ_K_DEADLINE, 5, SQ_SF_WAIT | SQ_SF_FAULT); want_step(2, SQ_K_BRANCH, 5, 0); want_step(3, SQ_K_SLEEP, -1, SQ_SF_POLL);
    want_step(4, SQ_K_JUMP, 1, SQ_SF_BACK);
    good("def f(bp):\n    bp.wait_for(not bp.gpio(6).read(), 5 * ms, 20 * us)\n", 6);
    /* return anywhere */
    good("def f(bp, x=1):\n    if x:\n        return 1\n    return 2\n", 3);
    /* bit operators */
    good("def f(bp, x=6):\n    check((x & 2) == 2 and (x | 1) == 7 and (x ^ 4) == 2 and (x << 2) == 24 and (x >> 1) == 3 and ~x == -7, \"bits\")\n", 1);

    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    for i in range(v):\n        pass\n", SEQ_E_NOT_YET, "known before the run", 3);
    bad("def f(bp):\n    break\n", SEQ_E_SYNTAX, "only allowed inside a loop", 2);
    bad("def f(bp):\n    with deadline(1 * ms):\n        for i in range(3):\n            pass\n    for i in range(3):\n        with deadline(1 * ms):\n            break\n", SEQ_E_NOT_YET, "cannot leave a `with deadline` block", 7);
    bad("def f(bp):\n    else:\n        pass\n", SEQ_E_SYNTAX, "without an `if`", 2);
    bad("def f(bp, x=1):\n    if x:\n        y = \"LA5\"\n    bp.gpio(1).set(y)\n", SEQ_E_NOT_YET, "only a number", 3);
    bad("def f(bp):\n    for i in range(3):\n        pass\n    bp.gpio(1).set(i)\n", SEQ_E_SYNTAX, "a loop that has ended", 4);
    bad("def f(bp, x=1):\n    if x:\n        pass\n    at(5 * ms)\n", SEQ_E_NOT_YET, "at() cannot follow", 4);
    bad("def f(bp):\n    bp.wait_for(bp.gpio(6).read() == 1)\n", SEQ_E_BAD_ARG, "needs timeout=", 2);
    bad("def f(bp):\n    with deadline(1 * ms):\n        with deadline(1 * ms):\n            with deadline(1 * ms):\n                with deadline(1 * ms):\n                    with deadline(1 * ms):\n                        pass\n", SEQ_E_SYNTAX, "nest too deeply", 6);
    bad("def f(bp):\n    with setup():\n        with deadline(1 * ms):\n            pass\n", SEQ_E_SYNTAX, "timed body only", 3);
}


static int step_sec(unsigned i) { const uint8_t *r = step_rec(i); return r ? r[4] : -1; }

static void test_safety(void)
{
    /* safe_state and a whole-body monitor: setup, MON, body, the read (sec mon), safe, finally */
    good("def f(bp):\n    with setup():\n        bp.gpio(\"LA6\").low()\n    with safe_state():\n        bp.gpio(\"LA6\").high()\n        sleep(1 * ms)\n"
         "    try:\n        monitor(bp.gpio(\"LA13\").read() == 0, every=100 * us, on_fail=\"safe_state\", name=\"estop\")\n"
         "        sleep(3 * ms)\n        bp.gpio(\"LA13\").high(max_duration=2 * ms)\n    finally:\n        bp.gpio(\"LA13\").low()\n", 8);
    want_step(0, SQ_K_CALL, -1, -1); CHECK(step_sec(0) == SQ_SEC_SETUP, "sec0");
    want_step(1, SQ_K_MON, 0, SQ_MON_SAFE | SQ_SF_WHOLE); CHECK(step_sec(1) == SQ_SEC_BODY, "sec1");
    want_step(2, SQ_K_SLEEP, -1, -1); want_step(3, SQ_K_CALL, -1, -1);
    want_step(4, SQ_K_CALL, -1, SQ_SF_RESULT); CHECK(step_sec(4) == SQ_SEC_MON, "sec4 %d", step_sec(4));
    CHECK(step_sec(5) == SQ_SEC_SAFE && step_sec(6) == SQ_SEC_SAFE, "safe secs");
    want_step(6, SQ_K_SLEEP, -1, -1);
    CHECK(step_sec(7) == SQ_SEC_FINALLY, "fin sec");
    /* the with form: MON .. MON_END; lambda; two reads; nesting */
    good("def f(bp):\n    with monitor(lambda: bp.gpio(1).read() == 0 and bp.gpio(2).read() == 1, every=50 * us, on_fail=\"abort\", confirm=2):\n"
         "        with monitor(bp.adc_read(\"cal1\") < 1.5, every=1 * ms):\n            sleep(1 * ms)\n    bp.ping()\n", 9);
    want_step(0, SQ_K_MON, 0, SQ_MON_ABORT); want_step(1, SQ_K_MON, 1, SQ_MON_FAULT); want_step(3, SQ_K_MON_END, 1, 0);
    want_step(4, SQ_K_MON_END, 0, 0);
    CHECK(step_sec(6) == SQ_SEC_MON && step_sec(7) == SQ_SEC_MON && step_sec(8) == SQ_SEC_MON, "mon reads");
    /* without try: the deferred parts follow the body */
    good("def f(bp):\n    with safe_state():\n        bp.power_off(\"5v\")\n    monitor(bp.gpio(1).read() == 0)\n    sleep(1 * ms)\n", 4);
    CHECK(step_sec(3) == SQ_SEC_SAFE, "safe last");
    /* a safe_state block sees the params and setup's names, not the body's */
    good("def f(bp, p=\"LA6\"):\n    with safe_state():\n        bp.gpio(p).high()\n        pass\n    bp.ping()\n", 2);
    bad("def f(bp):\n    with safe_state():\n        bp.gpio(x).high()\n    x = 3\n    bp.ping()\n", SEQ_E_SYNTAX, "x", 3);
    /* a name these blocks use and the body binds again would take its later value: refused where it is used */
    bad("def f(bp, level=0):\n    with safe_state():\n        bp.dac_output(\"cal1\", level)\n    try:\n        level = 3.3\n        bp.dac_output(\"cal1\", level)\n"
        "    finally:\n        bp.dac_stop()\n", SEQ_E_NOT_YET, "`level` is assigned after this monitor, safe_state or fault_set", 3);
    bad("def f(bp):\n    limit = 1.0\n    with monitor(bp.adc_read(\"ext\") < limit, every=1 * ms):\n        sleep(1 * ms)\n    limit = 3.0\n"
        "    with monitor(bp.adc_read(\"ext\") < limit, every=1 * ms):\n        sleep(1 * ms)\n", SEQ_E_NOT_YET, "`limit` is assigned after", 3);
    bad("def f(bp):\n    limit = 1.0\n    monitor(bp.adc_read(\"ext\") < limit, every=1 * ms)\n    sleep(1 * ms)\n    limit = bp.adc_read(\"ext\")\n",
        SEQ_E_NOT_YET, "`limit` is assigned after", 3);
    bad("def f(bp):\n    monitor(bp.adc_read(\"ext\") < limit, every=1 * ms)\n    limit = 2\n", SEQ_E_NOT_YET, "`limit` is assigned after", 2);
    bad("def f(bp, thr=1.0):\n    with fault_set(\"f\", when=bp.adc_read(\"ext\") > thr, duration=5 * ms):\n        bp.gpio(5).low()\n    try:\n"
        "        thr = 2.5\n        sleep(10 * ms)\n    finally:\n        bp.gpio(5).release()\n", SEQ_E_NOT_YET, "`thr` is assigned after", 2);
    bad("def f(bp, lvl=1):\n    with fault_set(\"f\"):\n        bp.gpio(5).set(lvl)\n    for i in range(2):\n        lvl = i\n        sleep(1 * ms)\n",
        SEQ_E_NOT_YET, "`lvl` is assigned after", 3);
    /* names bound before and not again, a name bound again before the block, or one the block does not use, are fine */
    good("def f(bp, level=0):\n    with safe_state():\n        bp.dac_output(\"cal1\", level)\n    limit = 2.0\n    limit = 2.5\n"
         "    monitor(bp.adc_read(\"ext\") < limit, every=1 * ms)\n    other = 3.0\n    other = 4.0\n    bp.dac_output(\"cal1\", other)\n", 4);

    /* errors */
    bad("def f(bp):\n    with safe_state():\n        v = bp.adc_read(\"ext\")\n", SEQ_E_SYNTAX, "safe_state() holds only calls", 3);
    bad("def f(bp):\n    with safe_state():\n        if True:\n            pass\n", SEQ_E_SYNTAX, "safe_state() holds only calls", 3);
    bad("def f(bp):\n    with safe_state():\n        bp.ping()\n", SEQ_E_SYNTAX, "not allowed in safe_state()", 3);
    bad("def f(bp):\n    with safe_state():\n        bp.dac_output(\"cal1\")\n", SEQ_E_SYNTAX, "needs a level", 3);
    bad("def f(bp):\n    with safe_state():\n        bp.gpio(1).high(max_duration=1 * ms)\n", SEQ_E_SYNTAX, "timed body only", 3);
    bad("def f(bp):\n    with safe_state():\n        pass\n    with setup():\n        pass\n", SEQ_E_SYNTAX, "comes first", 4);
    bad("def f(bp):\n    with safe_state():\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n"
        "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n"
        "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n"
        "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n" "        bp.gpio(1).high()\n", SEQ_E_SYNTAX, "at most 16 steps", 19);
    bad("def f(bp):\n    monitor(bp.gpio(1).read() == 0, on_fail=\"safe_state\")\n", SEQ_E_SYNTAX, "needs a with safe_state()", 2);
    bad("def f(bp):\n    monitor(bp.power_status() == 0)\n", SEQ_E_MONITOR, "can read bp.gpio", 2);
    CHECK(!strcmp(g_err.bp, "kind"), "reason kind: %s", g_err.bp);
    bad("def f(bp):\n    monitor(1 == 1)\n", SEQ_E_MONITOR, "needs a read", 2);
    bad("def f(bp):\n    monitor(bp.gpio(1).read() + bp.gpio(2).read() + bp.gpio(3).read() > 0)\n", SEQ_E_MONITOR, "at most two", 2);
    bad("def f(bp):\n    monitor(bp.gpio(1).read() == 0)\n    monitor(bp.gpio(1).read() == 0)\n    monitor(bp.gpio(1).read() == 0)\n"
        "    monitor(bp.gpio(1).read() == 0)\n    monitor(bp.gpio(1).read() == 0)\n", SEQ_E_MONITOR, "at most 4 monitors", 6);
    CHECK(!strcmp(g_err.bp, "count"), "reason count");
    bad("def f(bp):\n    sleep(1 * ms)\n    monitor(bp.gpio(1).read() == 0)\n", SEQ_E_SYNTAX, "must come first", 3);
    bad("def f(bp):\n    for i in range(3):\n        with monitor(bp.gpio(1).read() == 0):\n            pass\n", SEQ_E_SYNTAX, "top level of the body", 3);
    bad("def f(bp):\n    with setup():\n        monitor(bp.gpio(1).read() == 0)\n", SEQ_E_SYNTAX, "timed body only", 3);
    bad("def f(bp):\n    monitor(bp.gpio(1).read() == 0, on_fail=\"stop\")\n", SEQ_E_SYNTAX, "on_fail must be", 2);
    bad("def f(bp):\n    monitor(bp.gpio(1).read() == 0, period=1)\n", SEQ_E_SYNTAX, "no argument `period`", 2);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    monitor(bp.gpio(1).read() == 0, every=v)\n", SEQ_E_SYNTAX, "", 3);
    bad("def f(bp):\n    with setup():\n        bp.gpio(1).high(max_duration=1 * ms)\n", SEQ_E_SYNTAX, "timed body only", 3);
    bad("def f(bp):\n    v = bp.adc_read(\"ext\")\n    bp.gpio(1).high(max_duration=v)\n", SEQ_E_SYNTAX, "known before the run", 3);
    bad("def f(bp):\n    bp.gpio(1).high(max_duration=\"x\")\n", SEQ_E_BAD_ARG, "a time in seconds", 2);
}

static unsigned step_id(unsigned i) { const uint8_t *r = step_rec(i); return r ? (unsigned)(r[6] | r[7] << 8) : 0xFFFFu; }

static void test_fault_sets(void)
{
    /* body: FSW on, sleep, FSW off; section 6: FSET, the actions, FSET_OFF, the restores in reverse order */
    good("def f(bp):\n    with fault_set(\"bad\"):\n        bp.gpio(6).low()\n        bp.can.fault(256, \"skip\")\n    try:\n        fault_on(\"bad\")\n"
         "        sleep(1 * ms)\n        if fault_active(\"bad\"):\n            fault_off(\"bad\")\n    finally:\n        fault_off(\"bad\")\n", 11);
    CHECK(g_out[2] == 4u, "version %u", g_out[2]);
    want_step(0, SQ_K_FSW, 0, SQ_SF_ON);
    CHECK(step_sec(4) == SQ_SEC_FSET && step_sec(9) == SQ_SEC_FSET, "secs %d %d", step_sec(4), step_sec(9));
    want_step(4, SQ_K_FSET, 0, 0); want_step(5, SQ_K_CALL, -1, 0); want_step(6, SQ_K_CALL, -1, 0); want_step(7, SQ_K_FSET_OFF, 0, 0);
    want_step(8, SQ_K_CALL, -1, 0); want_step(9, SQ_K_CALL, -1, SQ_SF_RESTORE);
    CHECK(!strcmp(k_seq_names[step_id(8)].name, "can.fault_remove") && !strcmp(k_seq_names[step_id(9)].name, "gpio.release"), "restores %s %s",
          k_seq_names[step_id(8)].name, k_seq_names[step_id(9)].name);
    want_step(10, SQ_K_FSW, 0, 0); CHECK(step_sec(10) == SQ_SEC_FINALLY, "finally");
    /* safe_state may switch a set off; a task may switch one */
    good("def f(bp):\n    with safe_state():\n        fault_off(\"x\")\n    with fault_set(\"x\"):\n        bp.sensor.fault(\"env\", \"no_response\")\n"
         "    with task():\n        fault_on(\"x\")\n    sleep(1 * ms)\n", 9);
    /* errors */
    bad("def f(bp):\n    with fault_set(\"x\"):\n        bp.ping()\n    sleep(1 * ms)\n", SEQ_E_FSET, "not a fault action", 3);
    CHECK(!strcmp(g_err.bp, "action"), "reason %s", g_err.bp);
    bad("def f(bp):\n    with fault_set(\"x\"):\n        sleep(1 * ms)\n", SEQ_E_FSET, "only fault actions", 3);
    bad("def f(bp):\n    with fault_set(\"x\"):\n        pass\n    sleep(1 * ms)\n", SEQ_E_FSET, "has no action", 2);
    bad("def f(bp):\n    with fault_set(\"x\"):\n        bp.gpio(1).low(max_duration=1 * ms)\n", SEQ_E_SYNTAX, "timed body only", 3);
    good("def f(bp):\n    with fault_set(\"x\", when=bp.gpio(1).read() == 1, until=bp.adc_read(\"ext\") < 1.0, duration=5 * ms, every=1 * ms, confirm=2):\n"
         "        bp.gpio(2).low()\n    sleep(1 * ms)\n", 9);
    good("def f(bp):\n    with fault_set(\"x\", when=rising(\"LA13\"), until=falling(13), duration=1 * ms):\n        bp.gpio(6).low()\n    sleep(1 * ms)\n", 5);
    bad("def f(bp):\n    with fault_set(\"x\", when=rising(1)):\n        bp.gpio(2).low()\n    with fault_set(\"y\", when=falling(3)):\n        bp.gpio(4).low()\n",
        SEQ_E_FSET, "one edge latch", 4);
    bad("def f(bp):\n    with fault_set(\"x\", when=can_frame(0x100)):\n        bp.gpio(2).low()\n", SEQ_E_NOT_YET, "can_frame()", 2);
    bad("def f(bp):\n    with fault_set(\"x\", when=bp.gpio(1).read() == 1, repeat=True):\n        bp.gpio(2).low()\n", SEQ_E_NOT_YET, "repeat=True", 2);
    bad("def f(bp):\n    with fault_set(\"x\", every=1 * ms):\n        bp.gpio(2).low()\n", SEQ_E_SYNTAX, "go with a sampled when=", 2);
    bad("def f(bp):\n    with fault_set(\"x\", when=bp.gpio(1).read() == 1, when=bp.gpio(1).read() == 0):\n        bp.gpio(2).low()\n", SEQ_E_SYNTAX, "given twice", 2);
    bad("def f(bp):\n    with fault_set(\"x\", when=bp.gpio(1).read() == 1, until=bp.gpio(1).read() == 0):\n        bp.gpio(2).low()\n"
        "    with fault_set(\"y\", when=bp.gpio(3).read() == 1, until=bp.gpio(3).read() == 0):\n        bp.gpio(4).low()\n"
        "    monitor(bp.gpio(5).read() == 1)\n", SEQ_E_MONITOR, "at most 4 monitors", 6);
    bad("def f(bp):\n    with fault_set(\"x\"):\n        bp.gpio(2).low()\n    with fault_set(\"x\"):\n        bp.gpio(3).low()\n", SEQ_E_SYNTAX, "declared twice", 4);
    bad("def f(bp):\n    with fault_set(\"a_name_too_long_\"):\n        bp.gpio(2).low()\n", SEQ_E_SYNTAX, "1 to 15 characters", 2);
    bad("def f(bp):\n    fault_on(\"y\")\n", SEQ_E_SYNTAX, "no fault set named \"y\"", 2);
    bad("def f(bp):\n    with safe_state():\n        fault_on(\"x\")\n    with fault_set(\"x\"):\n        bp.gpio(2).low()\n", SEQ_E_SYNTAX, "must not inject", 3);
    bad("def f(bp):\n    with fault_set(\"x\"):\n        bp.gpio(2).low()\n    with setup():\n        pass\n", SEQ_E_SYNTAX, "comes first", 4);
    bad("def f(bp):\n    sleep(1 * ms)\n    with fault_set(\"x\"):\n        bp.gpio(2).low()\n", SEQ_E_SYNTAX, "only allowed at the top", 3);
    bad("def f(bp):\n    with fault_set(\"a\"):\n        bp.gpio(1).low()\n    with fault_set(\"b\"):\n        bp.gpio(2).low()\n    with fault_set(\"c\"):\n"
        "        bp.gpio(3).low()\n    with fault_set(\"d\"):\n        bp.gpio(4).low()\n    with fault_set(\"e\"):\n        bp.gpio(5).low()\n", SEQ_E_FSET, "at most 4 fault sets", 10);
    CHECK(!strcmp(g_err.bp, "too_many"), "reason %s", g_err.bp);
    {
        char src[1024] = "def f(bp):\n    with fault_set(\"a\"):\n";
        for (int i = 0; i < 9; i++) snprintf(src + strlen(src), sizeof(src) - strlen(src), "        bp.gpio(%d).low()\n", i + 1);
        bad(src, SEQ_E_FSET, "at most 8 actions", 11);
    }
}

static void test_tasks(void)
{
    /* body: TASK, ping; task range: gpio, sleep, gpio, TASK_END; then a second task */
    good("def f(bp):\n    with task(name=\"hb\", join=True):\n        bp.gpio(1).high()\n        sleep(1 * ms)\n        bp.gpio(1).low()\n"
         "    with task():\n        at(2 * ms)\n        bp.gpio(2).high()\n    bp.ping()\n", 10);
    want_step(0, SQ_K_TASK, -1, SQ_SF_JOIN); CHECK(step_sec(0) == SQ_SEC_BODY && step_id(0) == 3, "task 0 at %u", step_id(0));
    want_step(1, SQ_K_TASK, -1, 0); CHECK(step_id(1) == 7, "task 1 at %u", step_id(1));
    want_step(2, SQ_K_CALL, -1, -1); CHECK(step_sec(2) == SQ_SEC_BODY, "ping in body");
    CHECK(step_sec(3) == SQ_SEC_TASK && step_sec(6) == SQ_SEC_TASK, "task secs");
    want_step(6, SQ_K_TASK_END, 0, 0); want_step(7, SQ_K_AT, -1, -1); want_step(9, SQ_K_TASK_END, 1, 0);
    /* order: body, tasks, monitor reads, safe_state, finally */
    good("def f(bp):\n    with safe_state():\n        bp.gpio(3).low()\n    try:\n        monitor(bp.gpio(5).read() == 0)\n"
         "        with task(\"t\"):\n            bp.wait_for(rising(6), timeout=1 * ms)\n            return\n        sleep(1 * ms)\n    finally:\n        bp.ping()\n", 9);
    CHECK(step_sec(4) == SQ_SEC_TASK && step_sec(5) == SQ_SEC_TASK && step_sec(6) == SQ_SEC_MON && step_sec(7) == SQ_SEC_SAFE &&
          step_sec(8) == SQ_SEC_FINALLY, "order");
    want_step(5, SQ_K_TASK_END, 0, 0);
    /* names: a task sees the names bound before it, not the body's later ones; one it assigns that exists is shared */
    good("def f(bp, p=1):\n    n = 2\n    with task():\n        n = 3\n        bp.gpio(p).set(n)\n    bp.gpio(4).set(n)\n", 6);
    bad("def f(bp):\n    with task():\n        bp.gpio(1).set(x)\n    x = 1\n", SEQ_E_SYNTAX, "x", 3);
    bad("def f(bp):\n    with task():\n        x = 1\n    bp.gpio(1).set(x)\n", SEQ_E_SYNTAX, "x", 4);
    /* flow inside a task; at() after flow refused there too */
    good("def f(bp):\n    with task():\n        for i in range(3):\n            bp.gpio(1).high()\n            sleep(1 * ms)\n    sleep(5 * ms)\n", 7);
    bad("def f(bp):\n    with task():\n        if True:\n            pass\n        at(1 * ms)\n", SEQ_E_NOT_YET, "at() cannot follow", 5);
    /* placement */
    bad("def f(bp):\n    for i in range(2):\n        with task():\n            pass\n", SEQ_E_SYNTAX, "top level of the body", 3);
    CHECK(strstr(g_err.fix, "move the task to the top level of the body") != NULL, "fix: %s", g_err.fix);
    bad("def f(bp):\n    with setup():\n        with task():\n            pass\n", SEQ_E_SYNTAX, "top level of the body", 3);
    bad("def f(bp):\n    with task():\n        with task():\n            pass\n", SEQ_E_SYNTAX, "top level of the body", 3);
    bad("def f(bp):\n    with deadline(1 * ms):\n        with task():\n            pass\n", SEQ_E_SYNTAX, "top level of the body", 3);
    bad("def f(bp):\n    with task():\n        pass\n    with task():\n        pass\n    with task():\n        pass\n    with task():\n        pass\n",
        SEQ_E_SYNTAX, "at most 3 tasks", 8);
    bad("def f(bp):\n    with task():\n        return 1\n", SEQ_E_SYNTAX, "no value", 3);
    bad("def f(bp):\n    with task(join=1):\n        pass\n", SEQ_E_SYNTAX, "task() takes", 2);
    bad("def f(bp):\n    with task():\n        with monitor(bp.gpio(1).read() == 0):\n            pass\n", SEQ_E_NOT_YET, "monitor inside a task", 3);
}

/* 5c-2a: stimulus(target, *segments) on an emulated sensor's param */
static void test_stimulus(void)
{
    const char *H = "def f(bp):\n    try:\n";
    char b[1400];
    snprintf(b, sizeof(b), "%s        stimulus(\"t1.temp\", hold(20, 10 * ms), ramp(None, 30, 90 * ms), sine(25, 2, 20 * ms, 0, 40 * ms),\n"
             "                 saw(0, 1, 5 * ms, 10 * ms), pulse(0, 1, 2 * ms, 0.25, 8 * ms), noise(25, 0.5, 10 * ms, seed=7),\n"
             "                 data([0, 0.5, 1.0], [20, 30, 25], interpolate=\"step\"), seg_repeat(3, step(1), hold(2, 1 * ms)),\n"
             "                 repeat=True, name=\"env\")\n"
             "        sleep(1 * ms)\n        if stimulus_done(\"t1.temp\"):\n            bp.ping()\n        stimulus_stop(\"t1.temp\")\n"
             "    finally:\n        stimulus_stop(\"t1.temp\")\n", H);
    good(b, 6);
    CHECK(g_out[2] == 5u, "a stimulus makes a format %u program", g_out[2]);
    good("def f(bp):\n    try:\n        bp.sensor.set(\"t1\", \"temp\", 21.5)\n        bp.sensor.stimulus_start(at=0.5)\n"
         "        sleep(1 * ms)\n        bp.sensor.stimulus_stop()\n    finally:\n        pass\n", 4);
    CHECK(g_out[2] < SQ_VERSION, "no stimulus: an older format (%u)", g_out[2]);
    bad("def f(bp):\n    with setup():\n        stimulus(\"t1.temp\", step(1))\n", SEQ_E_SYNTAX, "body or a task", 3);
    bad("def f(bp):\n    try:\n        stimulus(\"dac1\", step(1))\n    finally:\n        pass\n", SEQ_E_STIM, "DAC output", 3);
    CHECK(!strcmp(g_err.bp, "target"), "bad DAC target: reason %s", g_err.bp);
    /* 5c-2b: a DAC output, rate= there only, one per sequence */
    good("def f(bp, r=20_000):\n    try:\n        stimulus(\"cal1\", ramp(0, 1, 10 * ms), rate=r)\n        sleep(20 * ms)\n"
         "        stimulus_stop(\"cal1\")\n    finally:\n        stimulus_stop(\"cal1\")\n", 4);
    CHECK(g_out[2] == 5u, "a DAC stimulus: format %u", g_out[2]);
    good("def f(bp):\n    try:\n        stimulus(\"12v\", sine(0, 1, 1 * ms, 0, 1 * ms), repeat=True, name=\"hum\")\n        sleep(5 * ms)\n    finally:\n        pass\n", 2);
    bad("def f(bp):\n    try:\n        stimulus(\"5v\", step(1))\n        stimulus(\"3v3\", step(1))\n    finally:\n        pass\n", SEQ_E_STIM, "one stimulus on a DAC output", 4);
    CHECK(!strcmp(g_err.bp, "engine_busy"), "second DAC stimulus: reason %s", g_err.bp);
    bad("def f(bp):\n    try:\n        stimulus(\"t1.temp\", step(1), rate=1000)\n    finally:\n        pass\n", SEQ_E_SYNTAX, "rate=", 3);
    bad("def f(bp):\n    try:\n        x = bp.gpio(3).read()\n        stimulus(\"cal1\", step(1), rate=x)\n    finally:\n        pass\n", SEQ_E_STIM, "rate= is a number", 4);
    bad("def f(bp):\n    try:\n        stimulus(\"cal1\", step(1), rate=1000, ramp(0, 1, 1 * ms))\n    finally:\n        pass\n", SEQ_E_SYNTAX, "segments go before", 3);
    bad("def f(bp):\n    try:\n        stimulus(\"t1.temp\")\n    finally:\n        pass\n", SEQ_E_SYNTAX, "at least one segment", 3);
    bad("def f(bp):\n    try:\n        stimulus(\"t1.temp\", wobble(1))\n    finally:\n        pass\n", SEQ_E_SYNTAX, "takes segments", 3);
    bad("def f(bp):\n    try:\n        stimulus(\"t1.temp\", ramp(1, 2))\n    finally:\n        pass\n", SEQ_E_SYNTAX, "needs", 3);
    bad("def f(bp):\n    try:\n        x = bp.gpio(3).read()\n        stimulus(\"t1.temp\", hold(x, 1 * ms))\n    finally:\n        pass\n", SEQ_E_STIM, "known before the run", 4);
    bad("def f(bp):\n    try:\n        stimulus_stop(\"t1.temp\")\n    finally:\n        pass\n", SEQ_E_SYNTAX, "no stimulus on", 3);
    bad("def f(bp):\n    try:\n        stimulus(\"t1.temp\", step(1), name=\"\")\n    finally:\n        pass\n", SEQ_E_SYNTAX, "1 to 31", 3);
    /* at most 4 stimuli */
    snprintf(b, sizeof(b), "%s", H);
    for (int i = 0; i < 5; i++) snprintf(b + strlen(b), sizeof(b) - strlen(b), "        stimulus(\"t1.p%d\", step(1))\n", i);
    snprintf(b + strlen(b), sizeof(b) - strlen(b), "    finally:\n        pass\n");
    bad(b, SEQ_E_STIM, "at most 4 stimuli", 7);
    CHECK(!strcmp(g_err.bp, "too_many"), "reason %s", g_err.bp);
    /* at most 64 segments */
    snprintf(b, sizeof(b), "%s        stimulus(\"t1.temp\"", H);
    for (int i = 0; i < 65; i++) snprintf(b + strlen(b), sizeof(b) - strlen(b), ", step(%d)", i);
    snprintf(b + strlen(b), sizeof(b) - strlen(b), ")\n    finally:\n        pass\n");
    bad(b, SEQ_E_STIM, "at most 64 segments", 3);
    CHECK(!strcmp(g_err.bp, "segments"), "reason %s", g_err.bp);
}

/* 5c-3: bp.capture(...) as a step: its CAP record, the compiler's refusals */
static const uint8_t *cap_rec(void)
{
    uint32_t off = SQ_HDR_SIZE;
    while (off < g_len) {
        const uint8_t *r = g_out + off;
        if (r[2] == SQ_REC_CAP) return r;
        off += sq_u16(r);
    }
    return NULL;
}
static void test_capture(void)
{
    good("def f(bp):\n    try:\n        bp.gpio(3).high()\n        sleep(10 * ms)\n"
         "        bp.capture(la=[\"ALARM\", \"LA6\", 3], adc=\"cal1\", rate_hz=1_000_000, pre=1 * ms, post=2 * ms)\n"
         "        sleep(5 * ms)\n    finally:\n        pass\n", 4);
    CHECK(g_out[2] == 6u, "a capture step makes a format %u program", g_out[2]);
    want_step(2, SQ_K_CAP, 0, 0);
    const uint8_t *r = cap_rec();
    CHECK(r && sq_u16(r) == SQ_CAP_REC_SIZE, "CAP record");
    if (r) {
        CHECK((r[3] & 3u) == 0 && (r[3] & SQ_CP_ADC) && !(r[3] & SQ_CP_REQUIRE), "flags %#x", r[3]);
        CHECK(!strcmp((const char *)g_out + sq_u16(r + 4) + 4, "ALARM,LA6,3"), "la [%s]", (const char *)g_out + sq_u16(r + 4) + 4);
        CHECK(!strcmp((const char *)g_out + sq_u16(r + 6) + 4, "cal1"), "adc");
        CHECK(sq_u16(r + 8) != SQ_NONE && sq_u16(r + 10) == SQ_NONE && sq_u16(r + 16) == SQ_NONE && sq_u16(r + 18) == SQ_NONE, "exprs");
    }
    good("def f(bp, t=50 * ms):\n    try:\n        bp.capture(la=[\"LA5\"], trigger=rising(\"LA13\"), pre=1 * ms, post=2 * ms, timeout=t, require_trigger=True)\n"
         "        sleep(30 * ms)\n    finally:\n        pass\n", 2);
    r = cap_rec();
    CHECK(r && (r[3] & 3u) == 1u && (r[3] & SQ_CP_REQUIRE) && sq_u16(r + 16) != SQ_NONE && sq_u16(r + 18) != SQ_NONE, "trigger record");
    good("def f(bp):\n    try:\n        bp.capture(adc=True, trigger=edge(4), timeout=1 * ms)\n    finally:\n        pass\n", 1);
    r = cap_rec();
    CHECK(r && (r[3] & 3u) == 3u && (r[3] & SQ_CP_ADC) && sq_u16(r + 4) == SQ_NONE, "adc=True, edge");
    /* refusals */
    bad("def f(bp):\n    try:\n        bp.capture(la=[5])\n        bp.capture(la=[6])\n    finally:\n        pass\n", SEQ_E_CAPTURE, "one capture", 4);
    CHECK(!strcmp(g_err.bp, "one_capture"), "reason %s", g_err.bp);
    bad("def f(bp):\n    try:\n        bp.capture()\n    finally:\n        pass\n", SEQ_E_CAPTURE, "la=", 3);
    bad("def f(bp):\n    try:\n        bp.capture(la=[5], timeout=1 * ms)\n    finally:\n        pass\n", SEQ_E_CAPTURE, "go with trigger=", 3);
    bad("def f(bp):\n    try:\n        bp.capture(la=[5], trigger=rising(3))\n    finally:\n        pass\n", SEQ_E_CAPTURE, "needs timeout=", 3);
    bad("def f(bp):\n    try:\n        bp.capture(la=[5], trigger=fault_active(\"x\"), timeout=1 * ms)\n    finally:\n        pass\n", SEQ_E_NOT_YET, "an edge for now", 3);
    bad("def f(bp):\n    try:\n        bp.capture(la=[5], adc=\"dac\")\n    finally:\n        pass\n", SEQ_E_CAPTURE, "adc= is True", 3);
    bad("def f(bp):\n    try:\n        x = bp.gpio(3).read()\n        bp.capture(la=[5], post=x)\n    finally:\n        pass\n", SEQ_E_CAPTURE, "known before the run", 4);
    bad("def f(bp):\n    try:\n        bp.capture(5)\n    finally:\n        pass\n", SEQ_E_SYNTAX, "takes keywords", 3);
    bad("def f(bp):\n    try:\n        bp.capture(la=[5], speed=1)\n    finally:\n        pass\n", SEQ_E_SYNTAX, "no keyword", 3);
    bad("def f(bp):\n    with setup():\n        bp.capture(la=[5])\n    try:\n        pass\n    finally:\n        pass\n", SEQ_E_SYNTAX, "step of the body", 3);
    bad("def f(bp):\n    try:\n        pass\n    finally:\n        bp.capture(la=[5])\n", SEQ_E_SYNTAX, "step of the body", 5);
    bad("def f(bp):\n    try:\n        for i in range(3):\n            bp.capture(la=[5])\n    finally:\n        pass\n", SEQ_E_NOT_YET, "inside an if", 4);
    bad("def f(bp, x=1):\n    try:\n        if x:\n            bp.gpio(3).high()\n        bp.capture(la=[5])\n    finally:\n        pass\n", SEQ_E_NOT_YET, "follow or sit", 5);
    bad("def f(bp):\n    try:\n        with task(\"t\"):\n            bp.capture(la=[5])\n    finally:\n        pass\n", SEQ_E_NOT_YET, "in a task", 4);
}

/* B1: functions the sequence calls, inlined at each call (the sequence is the last function of the source). */
static void test_calls(void)
{
    static const char *pulse =
        "def pulse(bp, pin, n=2):\n"
        "    \"\"\"One pulse.\"\"\"\n"
        "    bp.gpio(pin).high()\n"
        "    sleep(n * us)\n"
        "    bp.gpio(pin).low()\n"
        "\n";
    char src[1024];
    snprintf(src, sizeof(src), "%s@on_pod\ndef main(bp, w=3):\n    pulse(bp, \"A\")\n    pulse(bp, \"B\", n=w)\n    pulse(bp, n=1, pin=\"C\")\n", pulse);
    good(src, 9);
    CHECK(sq_nparams(g_out) == 1, "params are the sequence's: %u", sq_nparams(g_out));
    {   /* the program's name is the sequence's */
        const uint16_t no = sq_u16(g_out + 14);
        CHECK(!strcmp((const char *)g_out + no + 4, "main"), "name %s", (const char *)g_out + no + 4);
    }
    /* a value: return at the end; reads in arguments are steps before the call */
    good("def rd(bp, src=\"ext\"):\n    v = bp.adc_read(src)\n    return v * 2\n"
         "def main(bp):\n    x = rd(bp)\n    check(x > 1, \"low\")\n    return rd(bp, \"int\")\n", 4);
    good("def rd(p):\n    return p.adc_read(\"ext\")\ndef main(bp):\n    return rd(bp)\n", 2);
    good("def two(bp, v):\n    return v + bp.adc_read(\"ext\")\ndef main(bp):\n    y = two(bp, bp.adc_read(\"int\"))\n    return y\n", 3);
    /* in a loop, with the loop's variable; nested calls; a function's own loop and break */
    good("def blink(bp, i):\n    bp.gpio(1).set(i % 2)\n    sleep(1 * ms)\n"
         "def main(bp):\n    for i in range(4):\n        blink(bp, i)\n", 4);
    good("def b(bp, x):\n    bp.gpio(1).set(x)\ndef a(bp):\n    b(bp, 1)\n    b(bp, 0)\n"
         "def main(bp):\n    a(bp)\n    a(bp)\n", 4);
    good("def spin(bp):\n    for k in range(3):\n        if k == 2:\n            break\n        bp.gpio(1).high()\n"
         "def main(bp):\n    for i in range(2):\n        spin(bp)\n", 7);
    /* a function's top-level names are its own, also called inside a block (text is fine there) */
    good("def f(bp):\n    m = \"A\"\n    bp.gpio(m).high()\ndef main(bp, c=1):\n    if c:\n        f(bp)\n", 2);
    /* setup, finally, safe_state */
    good("def off(bp):\n    bp.power_off()\ndef main(bp):\n    with setup():\n        off(bp)\n    with safe_state():\n        off(bp)\n"
         "    try:\n        bp.ping()\n    finally:\n        off(bp)\n", 4);
    /* refusals */
    bad("def f(bp):\n    pass\ndef main(bp):\n    pass\n", SEQ_E_SYNTAX, "`f` is never called: the sequence is the source's last function", 1);
    bad("def f(bp):\n    f(bp)\ndef main(bp):\n    f(bp)\n", SEQ_E_NOT_YET, "`f` calls itself", 2);
    bad("def f(bp):\n    g(bp)\ndef g(bp):\n    f(bp)\ndef main(bp):\n    f(bp)\n", SEQ_E_NOT_YET, "`f` calls itself", 4);
    bad("def f(bp):\n    pass\ndef f(bp):\n    pass\n", SEQ_E_SYNTAX, "`f` is defined twice", 3);
    bad("def f(bp, x):\n    pass\ndef main(bp):\n    f(\"A\")\n", SEQ_E_SYNTAX, "pass the pod first: `f(bp, ...)`", 4);
    bad("def f(bp, x):\n    pass\ndef main(bp):\n    f(bp)\n", SEQ_E_SYNTAX, "the call lacks the argument `x`", 4);
    bad("def f(bp, x):\n    pass\ndef main(bp):\n    f(bp, y=1)\n", SEQ_E_SYNTAX, "the call lacks the argument `x`", 4);
    bad("def f(bp, x=1):\n    pass\ndef main(bp):\n    f(bp, y=1)\n", SEQ_E_SYNTAX, "no parameter `y` in the called function", 4);
    bad("def f(bp, x):\n    pass\ndef main(bp):\n    f(bp, 1, 2)\n", SEQ_E_SYNTAX, "too many arguments for `f`", 4);
    bad("def f(bp, x):\n    pass\ndef main(bp):\n    f(bp, 1, x=2)\n", SEQ_E_SYNTAX, "`x` is given twice", 4);
    bad("def f(bp, x):\n    pass\ndef main(bp):\n    f(bp, x=1, 2)\n", SEQ_E_SYNTAX, "a positional argument after a keyword", 4);
    bad("def f(bp):\n    bp.ping()\ndef main(bp):\n    v = f(bp)\n", SEQ_E_SYNTAX, "`f` returns no value", 4);
    bad("def f(bp):\n    return 1\ndef main(bp):\n    v = f(bp) + 1\n", SEQ_E_NOT_YET, "used on its own", 4);
    bad("def f(bp):\n    return 1\ndef main(bp):\n    v = 1 + f(bp)\n", SEQ_E_NOT_YET, "`f()` inside an expression", 4);
    bad("def f(bp, c):\n    if c:\n        return 1\n    return 2\ndef main(bp):\n    v = f(bp, 1)\n", SEQ_E_NOT_YET, "`return` inside a block of a called function", 3);
    bad("def f(bp):\n    return 1\n    bp.ping()\ndef main(bp):\n    f(bp)\n", SEQ_E_SYNTAX, "`return` must be the last statement of its block", 3);
    bad("def f(bp):\n    break\ndef main(bp):\n    for i in range(2):\n        f(bp)\n", SEQ_E_SYNTAX, "`break` is only allowed inside a loop", 2);
    bad("def f(bp):\n    monitor(bp.gpio(1).read() == 1, every=100 * us)\ndef main(bp):\n    f(bp)\n", SEQ_E_NOT_YET, "monitor() in a called function", 2);
    bad("def f(bp):\n    with task():\n        bp.ping()\ndef main(bp):\n    f(bp)\n", SEQ_E_NOT_YET, "with task() and with monitor() in a called function", 2);
    bad("def f(bp):\n    bp.ping(x)\ndef main(bp, x=1):\n    f(bp)\n", SEQ_E_SYNTAX, "`x` is not a parameter or local", 2);
    bad("def f(bp):\n    y = 1\ndef main(bp):\n    f(bp)\n    bp.gpio(1).set(y)\n", SEQ_E_SYNTAX, "`y` is not a parameter or local", 5);
    bad("def f(bp):\n    pass\ndef main(bp):\n    pass\nx = 1\n", SEQ_E_SYNTAX, "code after the sequence's function", 5);
    bad("def f(bp):\n    pass\nimport os\ndef main(bp):\n    f(bp)\n", SEQ_E_NOT_YET, "`import`", 3);
    bad("def d(bp):\n    bp.ping()\ndef c(bp):\n    d(bp)\ndef b(bp):\n    c(bp)\ndef a(bp):\n    b(bp)\ndef main(bp):\n    a(bp)\n",
        SEQ_E_SYNTAX, "calls nest too deeply", 4);
    bad("def f(bp):\n    bp.ping()\ndef main(bp):\n    for i in range(2):\n        for j in range(2):\n            for k in range(2):\n                if i:\n"
        "                    if j:\n                        f(bp)\n", SEQ_E_SYNTAX, "calls nest too deeply", 9);
    bad("def a(bp):\n    pass\ndef b(bp):\n    pass\ndef c(bp):\n    pass\ndef d(bp):\n    pass\ndef e(bp):\n    pass\ndef f(bp):\n    pass\n"
        "def g(bp):\n    pass\ndef h(bp):\n    pass\ndef i(bp):\n    pass\n", SEQ_E_TOO_MANY_STEPS, "too many functions", 17);
    bad("def f(bp):\n    bp.gpio(1).set(\n    1)\n    bp.nope()\ndef main(bp):\n    f(bp)\n", SEQ_E_UNKNOWN_BUILTIN, "", 4);
    /* an error in a called function: its own line, with the line offset */
    {
        const char *s2 = "def f(bp):\n    sleep(\"x\")\ndef main(bp):\n    f(bp)\n";
        int rc = seq_compile(g_work, sizeof(g_work), s2, strlen(s2), 100, g_out, sizeof(g_out), &g_len, &g_err);
        CHECK(rc == SEQ_E_SYNTAX && g_err.line == 102, "rc %d line %u %s", rc, g_err.line, g_err.msg);
    }
    /* the steps carry the function's lines */
    good("def f(bp):\n    bp.ping()\ndef main(bp):\n    f(bp)\n    f(bp)\n", 2);
    {
        unsigned n = 0, lines[2] = { 0, 0 };
        for (uint32_t off = SQ_HDR_SIZE; off + 4u <= g_len && sq_u16(g_out + off) >= 4u; off += sq_u16(g_out + off))
            if (g_out[off + 2] == SQ_REC_STEP && n < 2u) lines[n++] = sq_u16(g_out + off + 8);
        CHECK(n == 2 && lines[0] == 2 && lines[1] == 2, "lines %u %u", lines[0], lines[1]);
    }
}

/* B2: print() and log(): a PRINT step with its values, format 7. */
static void test_prints(void)
{
    good("def f(bp, n=2):\n    print(\"a\", n, 1.5)\n    log()\n    for i in range(n):\n        print(i, bp.adc_read(\"ext\"), [1, 2], b\"\\x01\")\n", 6);
    CHECK(g_out[2] == SQ_VERSION, "a print step makes a format %u program", g_out[2]);
    good("def f(bp):\n    print(\"a\", \"b\", \"c\", \"d\", 1, 2, 3, 4)\n", 1);
    bad("def f(bp):\n    print(1, 2, 3, 4, 5)\n", SEQ_E_SYNTAX, "at most 8 values, 4 of them numbers", 2);
    bad("def f(bp):\n    print(\"a\", \"b\", \"c\", \"d\", \"e\", \"f\", \"g\", \"h\", \"i\")\n", SEQ_E_SYNTAX, "at most 8 values", 2);
    bad("def f(bp):\n    with safe_state():\n        print(\"x\")\n    try:\n        pass\n    finally:\n        pass\n", SEQ_E_SYNTAX, "safe_state() holds only", 3);
    bad("def f(bp):\n    print(\"a\" 1)\n", SEQ_E_SYNTAX, "", 2);
}

/* The wording review (2026-12-10): one sentence in msg, advice in fix. */
static void fix_has(const char *frag)
{
    CHECK(strstr(g_err.fix, frag) != NULL, "fix [%s] lacks [%s] (msg [%s])", g_err.fix, frag, g_err.msg);
}

static void test_wording(void)
{
    bad("def f(bp):\n    bp.gpio(1).pulse(widht=1 * us)\n", SEQ_E_BAD_ARG, "bp.gpio.pulse has no argument `widht`", 2);
    fix_has("did you mean `width`?");
    bad("def f(bp):\n    bp.gpio(1).pulse(1 * us, 2, 3)\n", SEQ_E_BAD_ARG, "bp.gpio.pulse has too many arguments", 2);
    fix_has("its arguments: pin, width, count");
    bad("def f(bp):\n    bp.gpio().high()\n", SEQ_E_BAD_ARG, "bp.gpio.high needs the argument `pin`", 2);
    fix_has("its arguments: pin");
    bad("def f(bp):\n    x = 1 if 2 else 3\n", SEQ_E_SYNTAX, "found `if`", 2);
    fix_has("use an if/else statement");
    good("def f(bp):\n    bp.power_on(supply=\"3v3\")\n    bp.power_off(rail=\"3v3\")\n", 2);
}

/* chains of locals (the evaluator follows at most 8), calls that use few locals, segment nesting */
static void test_chains(void)
{
    char b[2400];
    size_t n = (size_t)snprintf(b, sizeof(b), "def f(bp):\n    a0 = 1 * ms\n");
    for (int i = 1; i < 8; i++) n += (size_t)snprintf(b + n, sizeof(b) - n, "    a%d = a%d + 1 * ms\n", i, i - 1);
    snprintf(b + n, sizeof(b) - n, "    sleep(a7)\n    bp.gpio(5).high()\n");
    good(b, 2);   /* 8 in a chain: the most */
    snprintf(b + n, sizeof(b) - n, "    a8 = a7 + 1 * ms\n    sleep(a8)\n");
    bad(b, SEQ_E_NOT_YET, "more than 8 assignments in a chain", 10);
    /* helpers: an argument that is a local is passed as it is (no link more) */
    good("def h3(bp, w):\n    z = w + 1 * ms\n    sleep(z)\n\ndef h2(bp, y):\n    q = y * 2\n    h3(bp, q)\n\n"
         "def h1(bp, x):\n    p = x + 1 * ms\n    h2(bp, p)\n\n"
         "def seq(bp):\n    a = 1 * ms\n    b = a * 2\n    c = b + a\n    h1(bp, c)\n    bp.gpio(5).high()\n", 2);
    /* the same argument again is the same local: a helper can be called many times */
    n = (size_t)snprintf(b, sizeof(b), "def pulse(bp, pin, width):\n    bp.gpio(pin).high()\n    sleep(width)\n    bp.gpio(pin).low()\n\ndef seq(bp):\n");
    for (int i = 0; i < 40; i++) n += (size_t)snprintf(b + n, sizeof(b) - n, "    pulse(bp, 5, 1 * ms)\n    sleep(1 * ms)\n");
    good(b, 160);
    /* segments 5 deep (the most: 4 seg_repeat around a list) compile; 6 deep do not */
    good("def f(bp):\n    try:\n        stimulus(\"t1.temp\", seg_repeat(2, seg_repeat(2, seg_repeat(2, seg_repeat(2,\n"
         "                 data([0, 1 * ms, 2 * ms], [20, (30 + 1) * 2, 25]))))))\n        sleep(1 * ms)\n    finally:\n        pass\n", 2);
    bad("def f(bp):\n    try:\n        stimulus(\"t1.temp\", seg_repeat(2, seg_repeat(2, seg_repeat(2, seg_repeat(2, seg_repeat(2, seg_repeat(2,\n"
        "                 step(1)))))))\n    finally:\n        pass\n", SEQ_E_STIM, "4 deep", 3);
}

int main(void)
{
    test_chains();
    test_wording();
    test_prints();
    test_capture();
    test_calls();
    test_tasks();
    test_fault_sets();
    test_stimulus();
    test_safety();
    test_flow();
    test_good();
    test_errors();
    test_limits();
    test_line_offset();
    test_eval();
    test_fuzz();
    test_review();
    test_fuzz_flow();
    if (fails) { printf("test_seq_compile: %d FAILED\n", fails); return 1; }
    printf("test_seq_compile: all checks passed\n");
    return 0;
}
