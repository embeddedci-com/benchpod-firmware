/* golden_host.c: runs the ABI calls of sd_wasm.c in a native build and prints one JSON line
 * per call (the call, its arguments and the result).  test_wasm.mjs replays every line
 * against sensor_def.wasm and checks the results are byte for byte the same.
 *
 *   ./build/golden_host ../test/fixtures/sensor_defs > build/golden.jsonl
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sd_wasm.h"
#include "sensor_def.h"

uint32_t seqw_compile(const char *src, uint32_t len, int32_t line_offset);
uint32_t seqw_plan(const char *src, uint32_t len, const char *args, uint32_t alen, const char *wiring, uint32_t wlen, const char *opts, uint32_t olen);

static const char *g_dir;

/* ---- JSON line output ---- */
static void put_str(const char *s, size_t n) {
    putchar('"');
    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c == '"' || c == '\\') { putchar('\\'); putchar(c); }
        else if (c < 0x20) printf("\\u%04x", c);
        else putchar(c);
    }
    putchar('"');
}
static void put_cstr(const char *s) { put_str(s, strlen(s)); }
static void put_bytes(const uint8_t *p, size_t n) {   /* as a JSON array of numbers */
    putchar('[');
    for (size_t i = 0; i < n; i++) printf(i ? ",%u" : "%u", p[i]);
    putchar(']');
}

typedef struct { const char *fixture; const char *text; size_t len; } def_t;

static def_t fixture(const char *name) {
    static char buf[16][SD_JSON_MAX];
    static int k;
    char path[512];
    snprintf(path, sizeof(path), "%s/%s.json", g_dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); exit(1); }
    char *b = buf[k++ % 16];
    size_t n = fread(b, 1, SD_JSON_MAX, f);
    fclose(f);
    return (def_t){ name, b, n };
}
static def_t inline_def(const char *text) { return (def_t){ NULL, text, strlen(text) }; }

static void put_def(const def_t *d) {
    if (d->fixture) { printf("\"fixture\":"); put_cstr(d->fixture); }
    else { printf("\"text\":"); put_str(d->text, d->len); }
}
static void put_out(uint32_t n) {
    printf(",\"out\":");
    put_str(sdw_out_ptr(), n);
    printf("}\n");
}

static void c_validate(const def_t *d) {
    printf("{\"fn\":\"validate\",");
    put_def(d);
    put_out(sdw_validate(d->text, (uint32_t)d->len));
}

static void c_preview(const def_t *d, const char *vals, const uint8_t *live, double t_ms, double input) {
    printf("{\"fn\":\"preview\",");
    put_def(d);
    printf(",\"values\":");
    if (vals) put_cstr(vals); else printf("null");
    printf(",\"live\":");
    if (live) put_bytes(live, 256); else printf("null");
    printf(",\"t_ms\":%.17g,\"input\":%.17g", t_ms, input);
    put_out(sdw_preview(d->text, (uint32_t)d->len, vals, vals ? (uint32_t)strlen(vals) : 0, live, live ? 256 : 0,
                        t_ms, input));
}

static void c_answer(const def_t *d, const char *vals, const char *req, size_t req_len, double t_ms) {
    printf("{\"fn\":\"uart_answer\",");
    put_def(d);
    printf(",\"values\":");
    if (vals) put_cstr(vals); else printf("null");
    printf(",\"request\":");
    put_bytes((const uint8_t *)req, req_len);
    printf(",\"t_ms\":%.17g", t_ms);
    put_out(sdw_uart_answer(d->text, (uint32_t)d->len, vals, vals ? (uint32_t)strlen(vals) : 0,
                            (const uint8_t *)req, (uint32_t)req_len, t_ms));
}

static void c_stim_validate(const char *json) {
    printf("{\"fn\":\"stimulus_validate\",\"text\":");
    put_cstr(json);
    put_out(sdw_stimulus_validate(json, (uint32_t)strlen(json)));
}

static void c_stim_sample(const char *json, double from, double to, double step) {
    printf("{\"fn\":\"stimulus_sample\",\"text\":");
    put_cstr(json);
    printf(",\"from_s\":%.17g,\"to_s\":%.17g,\"step_s\":%.17g", from, to, step);
    put_out(sdw_stimulus_sample(json, (uint32_t)strlen(json), from, to, step));
}

/* {"key": a point inside [min, max]} for every param, from validate's output. */
static const char *mid_values(const def_t *d, double frac) {
    static char out[2048];
    sdw_validate(d->text, (uint32_t)d->len);
    const char *o = sdw_out_ptr();
    size_t n = 0;
    out[n++] = '{';
    const char *p = strstr(o, "\"params\":[");
    bool first = true;
    while (p && (p = strstr(p, "{\"key\":\"")) != NULL) {
        p += 8;
        const char *q = strchr(p, '"');
        char key[40];
        snprintf(key, sizeof(key), "%.*s", (int)(q - p), p);
        double mn = strtod(strstr(q, "\"min\":") + 6, NULL);
        double mx = strtod(strstr(q, "\"max\":") + 6, NULL);
        if (!strcmp(key, "utc_start")) mx = 1900000000;   /* keep the dates readable */
        double v = mn + (mx - mn) * frac;
        n += (size_t)snprintf(out + n, sizeof(out) - n, "%s\"%s\":%.17g", first ? "" : ",", key, v);
        first = false;
    }
    snprintf(out + n, sizeof(out) - n, "}");
    return out;
}

static const char *k_analog =
    "{\"format\":1,\"kind\":\"analog\",\"name\":\"ntc\",\"label\":\"NTC divider\",\"output\":\"voltage\",\"excitation\":\"adc\","
    "\"params\":[{\"key\":\"temperature_c\",\"unit\":\"C\",\"min\":-40,\"max\":150,\"default\":25}],"
    "\"let\":[{\"r_ntc\":\"10000 * exp(3950 * (1 / (temperature_c + 273.15) - 1 / 298.15))\"}],"
    "\"value\":\"input * r_ntc / (r_ntc + 10000)\",\"range\":{\"min\":0,\"max\":3.3}}";

static const char *k_uart_req =
    "{\"format\":1,\"kind\":\"uart\",\"name\":\"probe\",\"label\":\"AT probe\",\"uart\":{\"baud\":115200,\"format\":\"8N1\"},"
    "\"params\":[{\"key\":\"level\",\"min\":-10,\"max\":10,\"default\":-3.14159}],"
    "\"messages\":[{\"every_ms\":250,\"text\":\"$X,{level:.3f},{count}\",\"end\":\"nmea\"}],"
    "\"requests\":[{\"match_line\":\"AT+READ?\",\"text\":\"+READ: {level:.1f}\",\"end\":\"crlf\"},"
    "{\"match\":[0,\"*\",1],\"answer\":[255,134,\"byte(count, 0)\",133],\"delay_ms\":10}]}";

static const char *k_stim =
    "{\"format\":1,\"kind\":\"stimulus\",\"name\":\"hot\",\"rate_hz\":20,\"signals\":{"
    "\"temperature_c\":[{\"shape\":\"hold\",\"value\":22,\"duration_s\":5},{\"shape\":\"ramp\",\"end\":35,\"duration_s\":30},"
    "{\"shape\":\"sine\",\"offset\":35,\"amplitude\":1.5,\"period_s\":10,\"duration_s\":40},"
    "{\"shape\":\"noise\",\"mean\":35,\"sigma\":0.2,\"duration_s\":20,\"seed\":7},{\"shape\":\"step\",\"value\":25}],"
    "\"env.pressure_pa\":[{\"shape\":\"data\",\"points\":[[0,101325],[10,100900],[60,99000]],\"interpolate\":\"linear\"}],"
    "\"x\":[{\"shape\":\"repeat\",\"count\":3,\"segments\":[{\"shape\":\"ramp\",\"start\":0,\"end\":10,\"duration_s\":1},{\"shape\":\"hold\",\"value\":10,\"duration_s\":1}]},"
    "{\"shape\":\"saw\",\"low\":0,\"high\":4,\"period_s\":2,\"duration_s\":4},{\"shape\":\"pulse\",\"low\":1,\"high\":2,\"period_s\":1,\"duty\":0.25,\"duration_s\":2}]},"
    "\"faults\":[{\"at_s\":45,\"duration_s\":5,\"type\":\"stuck\"},{\"at_s\":70,\"duration_s\":2,\"type\":\"no_response\"},"
    "{\"at_s\":1,\"type\":\"corrupt\",\"at\":250,\"mask\":1,\"sensor\":\"env\"}]}";

static const char *k_stim_repeat =
    "{\"format\":1,\"kind\":\"stimulus\",\"repeat\":true,\"signals\":{\"a\":[{\"shape\":\"ramp\",\"start\":0,\"end\":10,\"duration_s\":10}]},"
    "\"faults\":[{\"at_s\":2,\"duration_s\":1,\"type\":\"stuck\"}]}";

/* Timed sequences: the compiler's output for a set of programs and every refusal. */
static void c_seq(const char *src, int lo) {
    printf("{\"fn\":\"seq_compile\",\"text\":");
    put_cstr(src);
    printf(",\"line_offset\":%d", lo);
    put_out(seqw_compile(src, (uint32_t)strlen(src), lo));
}

static void c_plan_o(const char *src, const char *args, const char *wiring, const char *opts) {
    printf("{\"fn\":\"seq_plan\",\"text\":");
    put_cstr(src);
    printf(",\"args\":");
    if (args) put_cstr(args); else printf("null");
    printf(",\"wiring\":");
    if (wiring) put_cstr(wiring); else printf("null");
    if (opts) { printf(",\"opts\":"); put_cstr(opts); }
    put_out(seqw_plan(src, (uint32_t)strlen(src), args, args ? (uint32_t)strlen(args) : 0, wiring, wiring ? (uint32_t)strlen(wiring) : 0,
                      opts, opts ? (uint32_t)strlen(opts) : 0));
}
static void c_plan(const char *src, const char *args, const char *wiring) { c_plan_o(src, args, wiring, NULL); }

static void plan_cases(void) {
    static const char *const boot =
        "@on_pod\ndef boot(bp, pin=\"ENABLE\", hold=5 * ms, n=2):\n"
        "    with setup():\n        bp.power_on(\"3v3\")\n"
        "    try:\n        bp.gpio(pin).high()\n        sleep(2 * ms)\n        v = bp.adc_read(\"ext\")\n"
        "        check(v > 0.5, \"rail low\")\n        at(20 * ms)\n        bp.gpio.pulse(pin, hold, n)\n        return v * 2\n"
        "    finally:\n        bp.gpio(pin).low()\n        sleep(1 * ms)\n        bp.power_off(\"3v3\")\n";
    c_plan(boot, NULL, "{\"ENABLE\":\"LA9\"}");
    c_plan(boot, "{\"hold\":0.002,\"n\":3}", "{\"ENABLE\":\"LA9\"}");
    c_plan(boot, "{\"pin\":\"LA4\"}", NULL);
    c_plan(boot, "{\"hold\":-1}", "{\"ENABLE\":\"LA9\"}");
    c_plan(boot, NULL, NULL);
    c_plan(boot, "{\"hold\":4000}", "{\"ENABLE\":\"LA9\"}");
    c_plan("def f(bp, d):\n    bp.i2c.write(0x50, d)\n    bp.i2c.write(0x51, b\"\\x01\\x02\\xff\")\n    bp.i2c.write(0x52, [1, 2, 3])\n", "{\"d\":{\"b64\":\"AQID\"}}", NULL);
    c_plan("def f(bp, d):\n    bp.i2c.write(0x50, d)\n", NULL, NULL);
    c_plan("def f(bp):\n    bp.set_la_voltage(3.3)\n    bp.gpio(1).high()\n    sleep(0.5)\n    at(0.2)\n", NULL, NULL);
    c_plan("def f(bp):\n    sleep(0.5)\n    bp.set_la_voltage(3.3)\n", NULL, NULL);
    c_plan("def f(bp):\n    bp.gpio(20).high()\n", NULL, NULL);
    c_plan("def f(bp):\n    bp.gpio(\"NOPE\").high()\n", NULL, "{\"OTHER\":5}");
    c_plan("def f(bp):\n    bp.power_on(\"9v\")\n", NULL, NULL);
    c_plan("def f(bp):\n    sleep(4000)\n", NULL, NULL);
    c_plan("def f(bp):\n    import time\n", NULL, NULL);
    c_plan("def f(bp):\n    bp.reset_target(0.25)\n    bp.dac_output(\"3v3\", 1.25)\n    bp.uart.write(b\"AT\\r\\n\")\n", NULL, NULL);
    /* phase 2: timing levels, the schedule check, the run options */
    static const char *const tim =
        "def f(bp):\n    bp.gpio(3).high()\n    sleep(20 * us)\n    bp.gpio(4).low()\n    sleep(1 * ms)\n    bp.la_step(5, 10, 0.0001)\n"
        "    sleep(5 * ms)\n    bp.dac_output(\"3v3\", 1.25)\n";
    c_plan(tim, NULL, NULL);
    c_plan_o(tim, NULL, NULL, "{\"require\":\"bounded\"}");
    c_plan_o(tim, NULL, NULL, "{\"trigger_out\":\"LA1\",\"mark_steps\":\"LA2\"}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    sleep(2 * us)\n    bp.gpio(4).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    sleep(2 * us)\n    bp.gpio(4).high()\n", NULL, NULL, "{\"allow_overlap\":true}");
    c_plan_o("def f(bp):\n    bp.la_step(5, 100, 0.0001)\n    sleep(1 * ms)\n    bp.la_step(6, 1, 0.0001)\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    bp.trigger_out(\"LA7\")\n    sleep(1 * ms)\n    bp.gpio(3).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n", NULL, NULL, "{\"require\":\"hard\"}");
    /* phase 4: hard steps (the gateware's version from the options; left out: it has the apply pulse) */
    c_plan_o(tim, NULL, NULL, "{\"gateware\":68}");
    c_plan_o(tim, NULL, NULL, "{\"require\":\"hard\"}");
    c_plan_o(tim, NULL, NULL, "{\"require\":\"hard\",\"gateware\":69}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", NULL, NULL, "{\"require\":\"hard\"}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    bp.gpio(4).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    bp.gpio.pulse(5, 100 * us, 3)\n    bp.gpio.pulse(5, 100 * us)\n", NULL, NULL, NULL);
    /* phase 5: control flow */
    c_plan_o("def f(bp):\n    for i in range(20):\n        bp.gpio(13).high()\n        sleep(5 * us)\n        bp.gpio(13).low()\n        sleep(10 * ms)\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    if bp.adc_read(\"ext\") > 1.5:\n        bp.gpio(3).high()\n    else:\n        sleep(1 * ms)\n        bp.gpio(4).high()\n    sleep(2 * ms)\n    bp.gpio(5).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    if bp.adc_read(\"ext\") > 1.5:\n        bp.gpio(3).high()\n", NULL, NULL, "{\"require\":\"bounded\"}");
    c_plan_o("def f(bp):\n    with deadline(20 * ms):\n        while bp.gpio(6).read() == 0:\n            sleep(100 * us)\n    bp.gpio(13).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    bp.wait_for(bp.adc_read(\"ext\") > 1.2, timeout=50 * ms)\n    bp.gpio(13).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    for i in range(3):\n        bp.gpio(i + 1).high()\n", NULL, NULL, NULL);
    c_plan_o("def f(bp):\n    bp.dac_output(\"5v\", 1.0)\n    sleep(1 * ms)\n    bp.analog_path(\"3v3\")\n    sleep(1 * ms)\n    bp.dac_output(\"5v\", 2.0)\n    bp.dac_output(\"5v\")\n", NULL, NULL, NULL);
    /* phase 4 waits: wait_for (the reaction time, at() from the edge), start_on, the refusals */
    static const char *const wt =
        "def f(bp):\n    bp.gpio(3).high()\n    bp.wait_for(rising(6), timeout=10 * ms)\n    bp.gpio(3).low()\n    sleep(1 * ms)\n    bp.gpio(4).high()\n"
        "    at(2 * ms)\n    bp.gpio(4).low()\n    bp.wait_for(falling(\"ACK\"), timeout=1)\n    bp.gpio(5).high()\n";
    c_plan_o(wt, NULL, "{\"ACK\":\"LA7\"}", NULL);
    c_plan_o(wt, NULL, "{\"ACK\":\"LA7\"}", "{\"gateware\":69}");
    c_plan_o(wt, NULL, "{\"ACK\":\"LA7\"}", "{\"trigger_out\":\"LA6\"}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", NULL, NULL, "{\"start_on\":{\"la\":6,\"edge\":\"falling\"},\"start_timeout_ms\":500}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n", NULL, NULL, "{\"start_on\":{\"la\":6},\"trigger_out\":\"LA1\"}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n", NULL, NULL, "{\"start_on\":{\"la\":6},\"capture\":{\"la\":[3]}}");
    /* phase 3: the run's capture (its window, rates and sample counts; the refusals) */
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * ms)\n    bp.gpio(3).low()\n", NULL, NULL,
             "{\"capture\":{\"la\":[3,\"LA6\"],\"rate_hz\":12000000,\"pre_us\":100,\"post_us\":1000}}");
    c_plan_o("def f(bp):\n    bp.trigger_out(\"LA7\")\n    bp.gpio(3).high()\n    sleep(20 * ms)\n    bp.gpio(3).low()\n", NULL, "{\"CLK\":\"LA3\"}",
             "{\"capture\":{\"la\":[\"CLK\",7],\"pre_us\":0,\"post_us\":500,\"adc\":{\"source\":\"ext\",\"rate_hz\":400000}}}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    sleep(1 * s)\n    bp.gpio(3).low()\n", NULL, NULL, "{\"capture\":{\"la\":[3],\"rate_hz\":12000000}}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n", NULL, NULL, "{\"capture\":{\"la\":[3],\"rate_hz\":24000000}}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n    bp.adc_read(\"ext\")\n", NULL, NULL, "{\"capture\":{\"adc\":\"ext\"}}");
    c_plan_o("def f(bp):\n    bp.gpio(3).high()\n", NULL, NULL, "{\"capture\":{\"la\":[3],\"pre\":5}}");
    /* power: 5v/external bounded (the I2C write, 0.6 ms spacing), 3v3 and a delay best effort */
    c_plan("def f(bp):\n    bp.power_on(\"5v\")\n    bp.power_on(\"external\")\n    sleep(1 * ms)\n    bp.power_off(\"3v3\")\n    bp.power_off(\"5v\", 0.01)\n", NULL, NULL);
    c_plan("def f(bp):\n    bp.power_on(\"5v\")\n    sleep(300 * us)\n    bp.power_off(\"5v\")\n", NULL, NULL);
    /* adc_read: bounded without a range (0.2 ms apart), with a range best effort */
    c_plan("def f(bp):\n    v = bp.adc_read(\"ext\")\n    w = bp.adc_read(\"cal1\")\n    sleep(1 * ms)\n    x = bp.adc_read(\"ext\", \"low\")\n    return v + w + x\n", NULL, NULL);
    /* bus writes: spi.xfer up to 12 bytes and i2c.write up to 6 bounded (chained after the transfer) */
    c_plan("def f(bp):\n    with setup():\n        bp.spi.start(1, 2, 3, 4)\n    bp.spi.xfer(b\"\\x9f\\x00\\x00\\x00\")\n    bp.spi.xfer(b\"\\x06\")\n"
           "    sleep(1 * ms)\n    bp.spi.xfer(b\"0123456789abc\")\n", NULL, NULL);
    c_plan("def f(bp):\n    bp.i2c.write(0x50, b\"\\x10\\xab\")\n    bp.i2c.write(0x50, b\"\\x10\")\n    sleep(1 * ms)\n    bp.i2c.write_read(0x50, b\"\\x10\", 2)\n", NULL, NULL);
    /* can.write: bounded up to 32 data bytes (the head carries the request, the pod resolves it at the step) */
    c_plan("def f(bp, d):\n    bp.can.write(0x123, b\"\\x01\\x02\")\n    bp.can.write(0x18DAF110, [1, 2, 3], ext=True)\n    sleep(1 * ms)\n"
           "    bp.can.write(0x7FF, d, fd=True, brs=False)\n    bp.can.write(0x100, rtr=True)\n", "{\"d\":{\"b64\":\"AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8gIQ\"}}", NULL);
    /* sensor faults: no_response / bus_stuck and the clear are one config write (bounded candidates), others best effort */
    c_plan("def f(bp):\n    bp.sensor.fault(\"imu\", \"no_response\")\n    sleep(5 * ms)\n    bp.sensor.fault_clear(\"imu\")\n"
           "    sleep(1 * ms)\n    bp.sensor.fault(\"imu\", \"bus_stuck\", 0.5)\n    bp.sensor.fault(\"imu\", \"stuck\")\n", NULL, NULL);
    /* safety (phase 5b): safe_state steps and their levels, a monitor's schedule and load, max_duration outputs */
    c_plan("def f(bp):\n    with setup():\n        bp.power_on(\"3v3\")\n    with safe_state():\n        bp.gpio(6).low()\n        bp.gpio(3).low()\n        bp.power_off(\"3v3\")\n"
           "    try:\n        monitor(bp.gpio(\"ESTOP\").read() == 0, every=100 * us, on_fail=\"safe_state\", name=\"estop\")\n"
           "        bp.gpio(3).high(max_duration=2 * ms)\n        with monitor(bp.adc_read(\"ext\") < 3.6, every=1 * ms, confirm=2):\n            sleep(5 * ms)\n"
           "        bp.gpio(3).low()\n    finally:\n        bp.power_off(\"3v3\")\n", NULL, "{\"ESTOP\":\"LA13\"}");
    c_plan("def f(bp):\n    monitor(bp.gpio(13).read() == 0, every=20 * us)\n    sleep(1 * ms)\n", NULL, NULL);
    c_plan("def f(bp):\n    monitor(bp.gpio(13).read() == 0, every=50 * us)\n    monitor(bp.gpio(12).read() == 0, every=50 * us)\n    sleep(1 * ms)\n", NULL, NULL);
    /* tasks (phase 5b): each step's task, the tasks' starts and ends, the pairs that may meet at run time, BP0114 */
    c_plan("def f(bp):\n    bp.gpio(1).high()\n    with task(name=\"blink\", join=True):\n        for i in range(4):\n            bp.gpio(2).high()\n"
           "            sleep(1 * ms)\n            bp.gpio(2).low()\n            sleep(1 * ms)\n    with task(name=\"ack\"):\n"
           "        bp.wait_for(bp.gpio(5).read() == 1, timeout=20 * ms)\n        bp.gpio(6).high()\n    sleep(3 * ms)\n    bp.gpio(1).low()\n", NULL, NULL);
    c_plan("def f(bp):\n    with task(name=\"a\"):\n        bp.gpio(1).high()\n    bp.gpio(1).low()\n", NULL, NULL);
    c_plan("def f(bp):\n    with task(name=\"a\"):\n        bp.power_on(\"3v3\")\n    with task(name=\"b\"):\n        bp.power_off(\"3v3\")\n", NULL, NULL);
}

static void seq_cases(void) {
    plan_cases();
    static const char *const ok[] = {
        "def f(bp):\n    bp.gpio.write(\"LED\", 1)\n    sleep(10 * ms)\n    bp.gpio.write(\"LED\", 0)\n",
        "@on_pod\ndef f(bp, width=5 * ms, pin=\"BOOT0\"):\n    with setup():\n        bp.power_on(\"3v3\")\n    try:\n        bp.gpio.pulse(pin, width)\n        at(20 * ms)\n        v = bp.adc_read(\"ext\")\n        check(v > 3.0, \"rail low\")\n        return v\n    finally:\n        bp.power_off(\"3v3\")\n",
        "def f(bp, n):\n    x = (n + 2) ** 2 // 3 % 5\n    y = max(abs(x), min(1, 2)) + round(2.5)\n    bp.gpio.write(\"A\", y)\n",
        "def f(bp):\n    d = [1, 2, 3]\n    bp.i2c.write(0x50, d)\n",
    };
    static const char *const bad[] = {
        "import time\n",
        "def f(bp):\n    while True:\n        pass\n",
        "def f(bp):\n    for i in range(3):\n        pass\n",
        "def f(bp):\n    if 1:\n        pass\n",
        "def f(bp):\n    time.sleep(1)\n",
        "def f(bp):\n    bp.gpio.write(y, 1)\n",
        "def f(bp):\n    bp.nosuch()\n",
        "def f(bp):\n    bp.gpioo.write(\"A\", 1)\n",
        "def f(bp):\n    x = lambda: 1\n",
        "class A:\n    pass\n",
        "def f(bp):\n    bp = 1\n",
        "def f(bp):\n    x = 1 +\n",
        "def f(bp):\n    bp.gpio.write(\"A\", 1, 2, 3, 4, 5)\n",
        "def f(bp):\n    check(1 < 2 < 3, \"chain\")\n",
        "def f(bp):\n    with fault_set(\"x\"):\n        bp.ping()\n    sleep(1 * ms)\n",
        "def f(bp):\n    try:\n        stimulus(\"dac1\", step(1))\n    finally:\n        pass\n",
        "def f(bp, level=0):\n    with safe_state():\n        bp.dac_output(\"cal1\", level)\n    try:\n        level = 3.3\n        bp.dac_output(\"cal1\", level)\n"
        "    finally:\n        bp.dac_stop()\n",
        "def f(bp):\n    a0 = 1\n    a1 = a0 + 1\n    a2 = a1 + 1\n    a3 = a2 + 1\n    a4 = a3 + 1\n    a5 = a4 + 1\n    a6 = a5 + 1\n"
        "    a7 = a6 + 1\n    a8 = a7 + 1\n    sleep(a8 * ms)\n",
        "",
    };
    for (unsigned i = 0; i < sizeof(ok) / sizeof(ok[0]); i++) { c_seq(ok[i], 0); c_seq(ok[i], 41); }
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) { c_seq(bad[i], 0); c_seq(bad[i], 100); }
}

int main(int argc, char **argv) {
    g_dir = argc > 1 ? argv[1] : "../test/fixtures/sensor_defs";
    static const char *const names[] = { "bme280", "bmp280", "sht4x", "mpu6050", "gps_nmea", "word_tmp117", "cmap_scd4x" };
    uint8_t live[256];
    for (unsigned i = 0; i < 256; i++) live[i] = (uint8_t)(i * 37u + 11u);
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        def_t d = fixture(names[i]);
        c_validate(&d);
        bool uart = !strcmp(names[i], "gps_nmea");
        static const double ts[] = { 0, 1000, 1500, 10000, 60000 };
        for (unsigned t = 0; t < sizeof(ts) / sizeof(ts[0]); t++) {
            c_preview(&d, NULL, NULL, ts[t], 0);
            c_preview(&d, mid_values(&d, 0.25), NULL, ts[t], 0);
            c_preview(&d, mid_values(&d, 0.8), NULL, ts[t], 0);
        }
        if (!uart) {
            c_preview(&d, mid_values(&d, 0.5), live, 0, 0);
            c_preview(&d, mid_values(&d, 0.5), live, 2500, 0);
        } else {
            c_answer(&d, NULL, "AT\r\n", 4, 0);
        }
        c_preview(&d, "{\"no_such_param\":1}", NULL, 0, 0);
    }
    /* analog, uart requests */
    def_t a = inline_def(k_analog);
    c_validate(&a);
    static const double temps[] = { -40, 0, 25, 99.5, 150 };
    for (unsigned i = 0; i < 5; i++) {
        char v[64];
        snprintf(v, sizeof(v), "{\"temperature_c\":%.17g}", temps[i]);
        c_preview(&a, v, NULL, 0, 3.3);
        c_preview(&a, v, NULL, 0, 5.0);
    }
    c_preview(&a, "{\"temperature_c\":151}", NULL, 0, 3.3);
    def_t u = inline_def(k_uart_req);
    c_validate(&u);
    c_preview(&u, NULL, NULL, 0, 0);
    c_preview(&u, "{\"level\":7.25}", NULL, 1000, 0);
    const char req[] = { 'j', 'u', 'n', 'k', '\r', 'A', 'T', '+', 'R', 'E', 'A', 'D', '?', '\r', '\n', 0, (char)0xFF, 1 };
    c_answer(&u, NULL, req, sizeof(req), 0);
    c_answer(&u, "{\"level\":-9.99}", req, sizeof(req), 4000);
    /* broken definitions: the error and its path */
    def_t b1 = fixture("bme280");
    static char broken[SD_JSON_MAX];
    memcpy(broken, b1.text, b1.len);
    char *hit = strstr(broken, "\"registers\"");
    if (hit) { hit[1] = 'R'; }
    def_t bad1 = { NULL, broken, b1.len };
    c_validate(&bad1);
    def_t bad2 = inline_def("{\"format\":1,\"kind\":\"analog\",\"name\":\"x\",\"label\":\"x\",\"value\":\"1 +* 2\",\"range\":{\"min\":0,\"max\":1}}");
    c_validate(&bad2);
    def_t bad3 = inline_def("{not json");
    c_validate(&bad3);
    /* stimulus */
    c_stim_validate(k_stim);
    c_stim_sample(k_stim, 0, 100, 0.5);
    c_stim_sample(k_stim, 44, 52, 0.05);
    c_stim_validate(k_stim_repeat);
    c_stim_sample(k_stim_repeat, 0, 35, 0.25);
    c_stim_validate("{\"format\":1,\"kind\":\"stimulus\",\"signals\":{\"a\":[{\"shape\":\"wobble\"}]}}");
    c_stim_sample(k_stim, 0, 100000, 0.001);
    seq_cases();
    return 0;
}
