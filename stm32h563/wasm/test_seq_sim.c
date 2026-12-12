/* test_seq_sim.c: seq_simulate (seq_wasm.c, seq_sim.c) built natively: programs run on the virtual clock against
 * scripted inputs, the result JSON checked for what the pod's executor would write. With three file arguments
 * (program, run request, inputs) it prints the call's JSON instead (a debugging aid):
 *
 *   ./build/seq_sim_test prog.py run.json inputs.txt
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sd_wasm.h"

uint32_t seqw_simulate(const char *src, uint32_t len, const char *run, uint32_t rlen, const char *stim, uint32_t slen, int32_t line_offset);

static int fails, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static char g_out[262144];
static const char *sim(const char *src, const char *run, const char *stim)
{
    const uint32_t n = seqw_simulate(src, (uint32_t)strlen(src), run, (uint32_t)strlen(run), stim, (uint32_t)strlen(stim), 0);
    if (n >= sizeof(g_out)) return "(output too long)";
    memcpy(g_out, sdw_out_ptr(), n);
    g_out[n] = '\0';
    return g_out;
}

static char *slurp(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    fseek(f, 0, SEEK_END);
    const long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *b = calloc(1, (size_t)n + 1u);
    if (fread(b, 1, (size_t)n, f) != (size_t)n) exit(2);
    fclose(f);
    return b;
}


#define WIRING "\"wiring\":{\"WAKE\":\"LA3\",\"READY\":\"LA4\",\"ESTOP\":\"LA5\",\"i2c_sda\":\"LA1\",\"i2c_scl\":\"LA2\",\"uart_rx\":\"LA6\",\"uart_tx\":\"LA8\",\"supply\":\"3v3\",\"uart_baud\":\"115200\"}"
#define RUN "{\"args\":{}," WIRING ",\"timeout_s\":60}"

static const char *PULSE =
    "@on_pod\n"
    "def pulse_and_ack(bp, width=1 * ms):\n"
    "    bp.gpio(\"WAKE\").high()\n"
    "    sleep(width)\n"
    "    bp.gpio(\"WAKE\").low()\n"
    "    bp.wait_for(rising(\"READY\"), timeout=10 * ms)\n"
    "    sleep(100 * us)\n"
    "    v = bp.gpio(\"READY\").read()\n"
    "    check(v == 1, \"READY high after the ack\")\n"
    "    return v\n";

static void test_a_wait_sees_its_edge_through_the_latch(void)
{
    const char *o = sim(PULSE, RUN, "P 4 0:0 0.003:1\n");
    CHECK(strstr(o, "\"ok\":true,\"result\":{"), "%s", o);
    CHECK(strstr(o, "\"status\":\"done\""), "%s", o);
    CHECK(strstr(o, "\"edge\":") != NULL, "no edge step: %s", o);
    CHECK(strstr(o, "\"measured_us\":2999.99") || strstr(o, "\"measured_us\":3000"), "the edge at 3 ms: %s", o);
    CHECK(strstr(o, "\"value\":1"), "%s", o);
}

static void test_a_missing_input_is_named(void)
{
    const char *o = sim(PULSE, RUN, "");
    CHECK(strstr(o, "\"code\":\"sim_missing_input\""), "%s", o);
    CHECK(strstr(o, "LA4"), "the pin: %s", o);
}

static void test_a_wait_that_gets_no_edge_times_out(void)
{
    const char *o = sim(PULSE, RUN, "P 4 0:0\n");
    CHECK(strstr(o, "\"cat\":\"wait_timeout\""), "%s", o);
    CHECK(strstr(o, "\"status\":\"failed\""), "%s", o);
}

static void test_a_failed_check_is_in_the_check_list(void)
{
    const char *o = sim(PULSE, RUN, "P 4 0:0 0.003:1 0.00305:0\n");
    CHECK(strstr(o, "\"checks\":[{\"line\":") && strstr(o, "\"ok\":false"), "%s", o);
}

static void test_a_compile_error_is_the_plans(void)
{
    const char *o = sim("def f(bp):\n    nope()\n", RUN, "");
    CHECK(strstr(o, "\"ok\":false") && !strstr(o, "sim_missing_input"), "%s", o);
}

static void test_a_deadline_ends_a_polled_loop(void)
{
    const char *o = sim("def f(bp):\n    with deadline(5 * ms):\n        while bp.gpio(\"READY\").read() == 0:\n            sleep(1 * ms)\n", RUN, "P 4 0:0\n");
    CHECK(strstr(o, "\"status\":\"done\"") && strstr(o, "\"expired\":true"), "%s", o);
}

static void test_replies_fill_a_call(void)
{
    const char *o = sim("def f(bp):\n    bp.i2c.start()\n    r = bp.i2c.read(0x48, 2)\n    bp.i2c.stop()\n", RUN, "R i2c.read {\"data\":[1,2]}\n");
    CHECK(strstr(o, "\"data\":[1,2]"), "%s", o);
}

static void test_odd_times_and_unsorted_frames(void)
{
    /* a NaN and a huge time are clamped, not undefined; a frame listed after a later one is still seen in order */
    const char *o = sim(PULSE, RUN, "P 4 0:0 1e300:1\n");
    CHECK(strstr(o, "sim_bad_input") != NULL, "%s", o);
    o = sim(PULSE, RUN, "U\nu inf 01\n");
    CHECK(strstr(o, "sim_bad_input") != NULL, "%s", o);
    o = sim(PULSE, RUN, "P 4 0:0 0.003:1\r\n");
    CHECK(strstr(o, "\"status\":\"done\"") != NULL, "%s", o);
    o = sim(PULSE, RUN, "P 4 0:inf\n");
    CHECK(strstr(o, "sim_bad_input") != NULL, "%s", o);
    o = sim(PULSE, RUN, "U\nu nope 01\n");
    CHECK(strstr(o, "sim_bad_input") != NULL, "%s", o);
    o = sim(PULSE, RUN, "P 4 nope:1\n");
    CHECK(strstr(o, "sim_bad_input") != NULL, "%s", o);
    o = sim(PULSE, RUN, "C\nc nope nope nope -\n");
    CHECK(strstr(o, "sim_bad_input") != NULL, "%s", o);
    const char *prog = "def f(bp):\n    bp.can.start(500000)\n    bp.can.wait_for(0x101, timeout=50 * ms)\n";
    o = sim(prog, RUN, "C\nc 0.02 257 0 01\nc 0.005 257 0 01\n");
    CHECK(strstr(o, "\"status\":\"done\"") != NULL, "%s", o);
    /* UART bytes due in one poll come out in time order, not the order of the lines */
    const char *uprog = "def f(bp):\n    bp.uart.wait_for(b\"OK\", timeout=50 * ms)\n";
    o = sim(uprog, RUN, "U\nu 0.005001 4b\nu 0.005 4f\n");
    CHECK(strstr(o, "\"status\":\"done\"") != NULL, "%s", o);
}

static void run_all(void)
{
    test_a_wait_sees_its_edge_through_the_latch();
    test_a_missing_input_is_named();
    test_a_wait_that_gets_no_edge_times_out();
    test_a_failed_check_is_in_the_check_list();
    test_a_compile_error_is_the_plans();
    test_a_deadline_ends_a_polled_loop();
    test_replies_fill_a_call();
    test_odd_times_and_unsorted_frames();
}

int main(int argc, char **argv)
{
    if (argc == 4) { puts(sim(slurp(argv[1]), slurp(argv[2]), slurp(argv[3]))); return 0; }
    run_all();
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
