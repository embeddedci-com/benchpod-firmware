/*
 * test_ch_capture.c — host tests for captures and the paced bulk read-back
 * (src/command_handler_capture.c): the chunk framing (decimal and "enc":"b64"), pacing against
 * the send ring, the deep capture_dual read-back (dense ADC region, then the LA region as
 * run-length edges) with its rates, the capture_read resume, the stall that drops a reader who
 * stopped, the trigger timeout, the teardown of a capture whose conn went away, and sensor_la
 * (wait for the bus's START, the pre-trigger, the timeout, the immediate capture).
 *
 * The capture engine, PSRAM, the heavy gate, the send ring and the clocks are fakes; replies are
 * parsed back into samples and compared with what the fake engine captured.
 */
#include "bp_errors.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "command_handler_internal.h"
#include "at_driver.h"
#include "signal_engine.h"
#include "sensor_mgr.h"
#include "psram.h"
#include "b64url.h"
#include "stm32h5xx_hal.h"
#include "pico_compat.h"
#include "i2c_bus.h"
#include "seq_cap.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---- fakes ----------------------------------------------------------------------------- */
static uint64_t g_now_us = 1000000u;
static uint32_t g_tick;
uint64_t time_us_64(void) { return g_now_us; }
uint32_t HAL_GetTick(void) { return g_tick; }
static void advance_ms(uint32_t ms) { g_now_us += (uint64_t)ms * 1000u; g_tick += ms; }

static int g_owner = -1;
static char g_err[256];
static int g_code;   /* the code of the last refusal (bp_err_noted / bp_error_send), 0 = none */
void send_error(int c, const char *m) {
    (void)c;
    bp_errcode_t code = BP_E_NONE;
    g_code = bp_err_noted(m, &code, NULL) ? (int)code : 0;
    snprintf(g_err, sizeof(g_err), "%s", m);
}
void bp_error_send(int c, bp_errcode_t code, const bp_err_arg_t *args, size_t n) {
    (void)c;
    g_code = (int)code;
    bp_err_render(g_err, sizeof(g_err), code, args, n);
}
bool heavy_begin(int c) { if (g_owner != -1 && g_owner != c) { bp_err_pod_busy(c); return false; } g_owner = c; return true; }
void heavy_release(int c) { if (g_owner == c) g_owner = -1; }
static float g_rate_hz;   /* the request's sample rate (0 = the device default) */
float parse_sample_rate_hz(const char *json) { (void)json; return g_rate_hz; }
bool require_la_voltage(int c) { (void)c; return true; }
static size_t g_note;
void dac_trace_note_capture(size_t samples) { g_note = samples; }
static int g_dac_stops;
int dac_stop(void) { g_dac_stops++; return 0; }

static char  *g_tx;      /* everything sent on the conn */
static size_t g_ntx, g_cap, g_avail = 1u << 20;
static int    g_closed = -1;
int at_send_data(int c, const uint8_t *b, size_t n) {
    (void)c;
    if (n > g_avail) return -1;
    if (g_ntx + n + 1 > g_cap) { g_cap = (g_ntx + n + 1) * 2; g_tx = realloc(g_tx, g_cap); }
    memcpy(g_tx + g_ntx, b, n); g_ntx += n; g_tx[g_ntx] = '\0';
    return 0;
}
size_t at_send_avail(int c) { (void)c; return g_avail; }
int at_close_connection(int c) { g_closed = c; return 0; }

/* the capture engine: g_adc / g_la are what it "captured" */
static uint16_t g_adc[3000], g_la[3000];
static uint8_t  g_ev[4096];          /* an LA change capture's event stream (or sensor_la's raw words) */
static uint32_t g_nev;
/* The FPGA's checksums of what it stored, as the real waits read them at the end of a capture, so every
   test here also checks that a good read-back passes.  g_flip: that read-back byte arrives wrong. */
#include "../src/cap_crc.h"
static size_t g_hw_an, g_hw_ln;      /* samples in each region; ln 0: the event stream */
static bool   g_hw_ev, g_corrupted;
static long   g_flip = -1, g_read;
static void hw_done(void) {
    uint8_t pad[sizeof(g_ev) + 6];
    memset(pad, 0, sizeof(pad)); memcpy(pad, g_ev, g_nev);
    if (g_hw_an > 3000 || g_hw_ln > 3000) { cap_crc_arm(true, true); return; }
    cap_crc_arm(g_hw_an != 0, g_hw_ev || g_hw_ln);
    cap_crc_set(cap_crc16(0xFFFF, (const uint8_t *)g_adc, (uint32_t)g_hw_an * 2u),
                g_hw_ev ? cap_crc16(0xFFFF, pad, g_hw_ln ? (uint32_t)g_hw_ln * 2u : (g_nev + 5u) / 6u * 6u)
                        : cap_crc16(0xFFFF, (const uint8_t *)g_la, (uint32_t)g_hw_ln * 2u));
}
static void hw_read(uint8_t *b, size_t n) {
    if (g_flip >= g_read && g_flip < g_read + (long)n) b[g_flip - g_read] ^= 0x10u;
    g_read += (long)n;
}
bool signal_engine_last_cap_corrupted(void) { return g_corrupted; }
static int  g_wait_rc, g_aborts, g_releases, g_trig_status;
static bool g_bus;
int adc_capture_psram_start(size_t n, float hz) { (void)n; (void)hz; return 0; }
uint32_t adc_capture_psram_rate_hz(void) { return 2050u; }
int adc_capture_psram_poll(uint16_t *out, size_t n) { if (g_wait_rc > 0) memcpy(out, g_adc, n * 2); return g_wait_rc; }
int measure_psram_start(const char *w, float f, uint8_t a, uint8_t o, size_t n, float hz) {
    (void)w; (void)f; (void)a; (void)o; (void)n; (void)hz; return 0;
}
static float g_dual_lhz = -1.0f;   /* the LA rate capture_dual asked the fabric for */
int fpga_dual_capture_start_hz(uint32_t an, float ahz, uint32_t ln, float lhz, float *aact, float *lact) {
    (void)ahz; g_hw_an = an; g_hw_ln = ln; g_hw_ev = false; g_dual_lhz = lhz; *aact = 400000.0f; *lact = 24000000.0f; return 0;
}
int fpga_capture_psram_wait(void) { if (g_wait_rc > 0) { g_bus = true; hw_done(); } return g_wait_rc; }
int fpga_capture_psram_read16(size_t idx, uint16_t *out, size_t n, size_t adc_n) {
    for (size_t i = 0; i < n; i++) out[i] = (idx + i < adc_n) ? g_adc[idx + i] : g_la[idx + i - adc_n];
    hw_read((uint8_t *)out, n * 2);
    return 0;
}
void fpga_capture_psram_release(void) { g_bus = false; g_releases++; }
void fpga_capture_abort(void) { g_aborts++; }
bool fpga_capture_adc_sentinel_survived(void) { return false; }
void fpga_capture_extend_deadline_ms(uint32_t ms) { (void)ms; }
/* the deep-LA engine rounds the request to a whole divider: 2.304 MHz -> 24 MHz / 11 */
static float g_la_req_hz;
static bool g_la_armed;     /* set by the fake arm: the send must run after it */
int fpga_la_capture_psram_start(size_t n, float hz, float *act) { g_hw_an = 0; g_hw_ln = n; g_hw_ev = n * 2u == g_nev; /* sensor_la reads its raw words there */ g_la_req_hz = hz; g_la_armed = true; if (act) *act = 24000000.0f / 11.0f; return 0; }

/* la_capture's "send" (command_handler_bus_send.c): prepared before the arm, run after it. */
static int  g_send_state;      /* 0 none, 1 prepared, 2 ran */
static bool g_send_ran_after_arm;
bool bus_send_prepare(int c, const char *json) {
    g_send_state = 0;
    if (!strstr(json, "\"send\"")) return true;
    if (strstr(json, "\"bus\":\"bad\"")) { send_error(c, "send bus must be i2c, spi or gpio"); return false; }
    g_send_state = 1;
    return true;
}
void bus_send_run(void) { if (g_send_state == 1) { g_send_ran_after_arm = g_la_armed; g_send_state = 2; } }
void bus_send_cancel(void) { g_send_state = 0; }
size_t bus_send_take(char *out, size_t cap) {
    if (g_send_state != 2) return 0;
    g_send_state = 0;
    return (size_t)snprintf(out, cap, ",\"send\":{\"bus\":\"i2c\",\"ack\":true,\"rx\":\"ARc\"}");
}
int fpga_la_capture_psram_wait(void) { if (g_wait_rc > 0) { g_bus = true; hw_done(); } return g_wait_rc; }
/* LA change capture (gw >= v50): g_ev is the event stream the gateware wrote to the LA region */
#include "la_rate.h"
static uint8_t  g_gw = 47;
static bool     g_ovf;
static size_t   g_chg_samples;
static uint32_t g_chg_k;
int fpga_la_psram_read(uint32_t off, uint8_t *b, uint32_t n) {
    memset(b, 0, n);
    for (uint32_t i = 0; i < n && off + i < g_nev; i++) b[i] = g_ev[off + i];
    hw_read(b, n);
    return 0;
}
static bool     g_chg_pre;
int fpga_la_change_start(size_t n, uint32_t k, bool pre) {
    g_chg_samples = n; g_chg_k = k; g_chg_pre = pre; g_hw_an = g_hw_ln = 0; g_hw_ev = true; return 0;
}
int fpga_la_change_wait(void) { if (g_wait_rc > 0) { g_bus = true; hw_done(); } return g_wait_rc; }
int fpga_dual_change_start(uint32_t an, float ahz, size_t ln, uint32_t k, float *aact) {
    (void)ahz; g_hw_an = an; g_hw_ln = 0; g_hw_ev = true; g_chg_samples = ln; g_chg_k = k; g_chg_pre = false; *aact = 400000.0f; return 0;
}
uint32_t signal_engine_la_change_units(void) { return (uint32_t)((g_chg_samples * g_chg_k + 255u) / 256u); }
static bool g_trig_pre;
int fpga_set_trigger_pre(unsigned la, uint8_t mode, bool pre) { (void)la; (void)mode; g_trig_pre = pre; return 0; }
uint32_t signal_engine_la_change_divisor(float hz) { return la_change_divisor(hz, g_gw); }
bool signal_engine_last_cap_overflowed(void) { return g_ovf; }
void fpga_la_psram_release(void) { g_bus = false; }
int fpga_set_capture_bases(uint32_t la, uint32_t adc) { (void)la; (void)adc; return 0; }
int fpga_set_dac_stop_after_us(uint32_t us) { (void)us; return 0; }
int fpga_set_trigger(unsigned la, uint8_t mode) { (void)la; (void)mode; return 0; }
int fpga_trigger_status(uint8_t *st) { *st = (uint8_t)g_trig_status; return 0; }
void psram_bus_acquire(void) { g_bus = true; }
int sm_i2c_pins(const char *inst, unsigned *sda, unsigned *scl, char *err, size_t cap) { (void)inst; (void)err; (void)cap; *sda = 1; *scl = 2; return 0; }
uint8_t  signal_engine_fpga_version(void) { return g_gw; }
uint8_t signal_engine_fpga_features_cached(void) { return 0; }
uint32_t signal_engine_adc_cap_base(void) { return 0x400000u; }
uint32_t signal_engine_la_cap_base(void) { return 0; }
uint32_t signal_engine_dac_resident_bytes(void) { return 0; }
uint32_t signal_engine_la_max_samples(bool adc) { (void)adc; return 4000000u; }
uint32_t signal_engine_adc_max_samples(void) { return 2000000u; }
void signal_engine_psram_report_wedge(void) {}
/* a timed sequence's capture (seq_cap_pod) */
static int g_seq_arms, g_seq_starts, g_path_set = -1, g_sleeps;
static uint32_t g_seq_adc_n, g_seq_la_n;
bool command_handler_acquire_adc(int c) { if (g_owner != -1) return false; g_owner = c; return true; }
int heavy_owner_conn(void) { return g_owner; }
int load_bin_owner(void) { return -1; }
bool module_is_off(void) { return false; }
void sleep_min_ms(uint32_t ms) { g_sleeps += (int)ms; }
int analog_path_set(analog_path_t p) { g_path_set = (int)p; return 0; }
adc_range_t adc_range_get(void) { return ADC_RANGE_NORMAL; }
static int g_seq_arm_rc;
int fpga_seq_capture_arm(uint32_t adc_n, uint32_t la_n) { g_hw_an = adc_n; g_hw_ln = la_n; g_hw_ev = false; cap_crc_arm(adc_n != 0, la_n != 0); g_seq_arms++; g_seq_adc_n = adc_n; g_seq_la_n = la_n; return g_seq_arm_rc; }
void fpga_seq_capture_started(uint32_t an, uint32_t ad, uint32_t ln, uint32_t ld) { (void)an; (void)ad; (void)ln; (void)ld; g_seq_starts++; }

/* ---- reply parsing --------------------------------------------------------------------- */
/* Walk the newline-separated frames of g_tx: dense values go to dense[], LA edges are expanded
   into la[] (up to each frame's la_upto). Returns the number of frames; *last_more is the last
   frame's "more", *first is a copy of the first frame. */
static int parse(uint16_t *dense, size_t *ndense, uint16_t *la, size_t *nla, bool *last_more, char *first, size_t fcap) {
    int frames = 0;
    *ndense = 0; *nla = 0; *last_more = true;
    long la_prev = -1; unsigned la_word = 0;
    char *line = g_tx;
    while (line && *line) {
        char *nl = strchr(line, '\n');
        if (!nl) break;
        *nl = '\0';
        if (frames == 0 && first) snprintf(first, fcap, "%s", line);
        frames++;
        char *p;
        if ((p = strstr(line, "\"data\":["))) {
            p += 8;
            while (*p && *p != ']') { dense[(*ndense)++] = (uint16_t)strtoul(p, &p, 10); if (*p == ',') p++; }
        } else if ((p = strstr(line, "\"b64\":\""))) {
            p += 7;
            char *q = strchr(p, '"'); *q = '\0';
            size_t got = 0;
            b64url_decode(p, (uint8_t *)(dense + *ndense), 65536, &got);
            *ndense += got / 2;
            *q = '"';
        } else if ((p = strstr(line, "\"la_edges\":["))) {
            p += 12;
            while (*p == '[') {
                unsigned long idx = strtoul(p + 1, &p, 10);
                unsigned long w = strtoul(p + 1, &p, 10);
                for (long i = la_prev + 1; i < (long)idx; i++) la[i] = (uint16_t)la_word;
                la[idx] = (uint16_t)w; la_word = (unsigned)w; la_prev = (long)idx;
                p += 1; if (*p == ',') p++;
            }
            char *u = strstr(line, "\"la_upto\":");
            unsigned long upto = strtoul(u + 10, NULL, 10);
            for (long i = la_prev + 1; i < (long)upto; i++) la[i] = (uint16_t)la_word;
            if ((long)upto - 1 > la_prev) la_prev = (long)upto - 1;
            *nla = upto;
        }
        *last_more = strstr(line, "\"more\":true") != NULL;
        *nl = '\n';
        line = nl + 1;
    }
    return frames;
}
static void clear_tx(void) { g_ntx = 0; if (g_tx) g_tx[0] = '\0'; g_closed = -1; g_err[0] = '\0'; }
static void pump_all(void) { for (int i = 0; i < 10000 && capture_busy(); i++) capture_poll(); }

static uint16_t d[8192], l[8192];
static size_t nd, nl;
static bool more;
static char first[256];

/* ---- tests ----------------------------------------------------------------------------- */
static void test_test_pattern_decimal_paced(void) {
    clear_tx();
    g_avail = 400;   /* forces many small chunks */
    handle_test(0, "{\"cmd\":\"test\",\"pattern\":\"counter\",\"samples\":300,\"enc\":\"dec\"}");
    CHECK(capture_busy() && g_owner == 0, "test did not start a bulk send");
    pump_all();
    int frames = parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(frames > 3, "expected paced chunks, got %d frame(s)", frames);
    CHECK(strncmp(first, "{\"status\":\"ok\",\"bits\":16,\"data\":[0,1,", 36) == 0, "first frame: %.60s", first);
    CHECK(strstr(g_tx, "\n{\"status\":\"chunk\",\"data\":[") != NULL, "later frames are not chunk frames");
    CHECK(nd == 300 && !more, "got %zu samples, more=%d", nd, more);
    bool ok = true;
    for (size_t i = 0; i < nd; i++) if (d[i] != i) ok = false;
    CHECK(ok, "counter pattern corrupted");
    CHECK(g_owner == -1 && !capture_busy(), "gate not released after the last chunk");
    /* every frame fit the room the ring had */
    char *p = g_tx, *nlp;
    while ((nlp = strchr(p, '\n'))) { CHECK((size_t)(nlp - p + 1) <= 400, "a frame of %zu bytes overran the ring", (size_t)(nlp - p + 1)); p = nlp + 1; }
    g_avail = 1u << 20;
}

static void test_test_pattern_b64(void) {
    clear_tx();
    handle_test(0, "{\"cmd\":\"test\",\"pattern\":\"ramp\",\"samples\":1000,\"enc\":\"b64\"}");
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strncmp(first, "{\"status\":\"ok\",\"bits\":16,\"b64\":\"", 31) == 0, "first frame: %.60s", first);
    CHECK(nd == 1000 && !more && d[0] == 0 && d[999] == 65535, "b64 samples: %zu, %u..%u", nd, d[0], d[999]);
}

static void test_capture_dual(void) {
    for (size_t i = 0; i < 1000; i++) g_adc[i] = (uint16_t)(i * 3);
    for (size_t i = 0; i < 2000; i++) g_la[i] = (uint16_t)((i / 300) & 0xFFF);   /* edges every 300 */
    clear_tx();
    g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000,\"enc\":\"dec\"}");
    CHECK(capture_busy() && g_owner == 1, "capture_dual did not arm");
    capture_poll();
    CHECK(g_ntx == 0, "replied before the capture completed");
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strncmp(first, "{\"status\":\"ok\",\"bits\":16,\"adc_sample_rate_hz\":400000,\"la_sample_rate_hz\":24000000,\"data\":[", 89) == 0,
          "first frame: %.90s", first);
    CHECK(nd == 1000 && nl == 2000 && !more, "adc %zu la %zu more %d", nd, nl, more);
    bool ok = true;
    for (size_t i = 0; i < 1000; i++) if (d[i] != g_adc[i]) ok = false;
    for (size_t i = 0; i < 2000; i++) if (l[i] != g_la[i]) ok = false;
    CHECK(ok, "capture data corrupted");
    CHECK(!g_bus && g_owner == -1, "bus or gate held after the read-back");
    size_t edges = 0;
    for (char *p = g_tx; (p = strstr(p, "],[")); p++) edges++;
    CHECK(edges < 20, "LA region was not run-length encoded (%zu separators)", edges);

    /* resume from the middle of the LA region */
    clear_tx();
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":1500,\"enc\":\"dec\"}");
    pump_all();
    CHECK(strncmp(g_tx, "{\"status\":\"chunk\",\"la\":true,\"la_edges\":[[500,", 44) == 0, "resume frame: %.60s", g_tx);
    CHECK(strstr(g_tx, "\"la_upto\":2000,\"more\":false}") != NULL, "resume did not reach the end");
    clear_tx();
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":3000,\"enc\":\"dec\"}");
    CHECK(strcmp(g_tx, "{\"status\":\"ok\",\"data\":[],\"more\":false}\n") == 0 && g_owner == -1, "resume at the end: %s", g_tx);
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":3001}");
    CHECK(strcmp(g_err, "offset out of range") == 0, "%s", g_err);
    g_wait_rc = 0;
}

/* la_capture reports the rate it achieved, not the one asked for: a 2.304 MHz request runs at
   24 MHz / 11 = 2181818 Hz, and a host that labels the trace 2.304 MHz decodes 115200 baud with
   ~6% timing error (80% framing errors on the bench). The resume keeps the same rate. */
static void test_la_capture_reports_achieved_rate(void) {
    for (size_t i = 0; i < 2000; i++) g_la[i] = (uint16_t)((i / 100) & 1);
    clear_tx();
    g_wait_rc = 0;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000,\"sample_rate_hz\":2304000}");
    CHECK(capture_busy() && g_owner == 6, "la_capture did not arm: %s", g_err);
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"la_sample_rate_hz\":2181818,") != NULL, "first frame: %.90s", first);
    CHECK(nl == 2000 && !more && l[100] == 1 && l[199] == 1 && l[200] == 0, "la %zu more %d", nl, more);
    CHECK(!g_bus && g_owner == -1, "bus or gate held after the read-back");

    /* a capture_read resume carries the same timebase as the first attempt */
    clear_tx();
    handle_capture_read(6, "{\"cmd\":\"capture_read\",\"offset\":0}");
    pump_all();
    CHECK(strstr(g_tx, "\"la_sample_rate_hz\":2181818,") != NULL, "resume frame: %.90s", g_tx);
    g_wait_rc = 0;
}

static void test_la_capture_send(void) {
    /* a bad send arms nothing */
    clear_tx();
    g_la_armed = false;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":500,\"send\":{\"bus\":\"bad\"}}");
    CHECK(!capture_busy() && !g_la_armed && strstr(g_err, "send bus") != NULL, "bad send armed: %s", g_err);

    /* the send runs after the arm and its result rides the last frame */
    for (size_t i = 0; i < 500; i++) g_la[i] = 0;
    clear_tx();
    g_la_armed = false; g_send_ran_after_arm = false;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":500,\"send\":{\"bus\":\"i2c\",\"addr\":72,\"read\":2}}");
    CHECK(capture_busy() && g_send_ran_after_arm, "send did not run after the arm: %s", g_err);
    g_wait_rc = 1;
    pump_all();
    char *last = strrchr(g_tx, '{');
    (void)last;
    CHECK(strstr(g_tx, ",\"send\":{\"bus\":\"i2c\",\"ack\":true,\"rx\":\"ARc\"},\"more\":false}") != NULL,
          "no send result in the last frame: %.200s", g_tx + (g_ntx > 200 ? g_ntx - 200 : 0));
    g_wait_rc = 0;
}

static void test_stall(void) {
    clear_tx();
    g_avail = 50;   /* below the pump's floor */
    handle_test(2, "{\"cmd\":\"test\",\"samples\":100}");
    capture_poll();
    advance_ms(29000);
    capture_poll();
    CHECK(capture_busy() && g_closed == -1, "ended before BULK_STALL_MS");
    advance_ms(1500);
    capture_poll();
    CHECK(!capture_busy() && g_closed == 2 && g_owner == -1, "a reader who stopped was not dropped");
    g_avail = 1u << 20;
}

/* A plain capture says which rate it ran at (the divider is whole, and a loop can move it by 1 %). */
static void test_capture_reports_rate(void) {
    clear_tx();
    g_wait_rc = 1;
    handle_capture(3, "{\"cmd\":\"capture\",\"samples\":8,\"sample_rate_hz\":2048}");
    for (int i = 0; i < 20 && capture_busy(); i++) capture_poll();
    CHECK(strstr(g_tx, "\"adc_sample_rate_hz\":2050,") != NULL, "no rate in the reply: %.120s", g_tx);
    g_wait_rc = 0;
}

static void test_trigger_timeout(void) {
    clear_tx();
    int aborts = g_aborts;
    handle_capture(3, "{\"cmd\":\"capture\",\"samples\":64,\"trigger\":{\"la\":9,\"edge\":\"rising\"},\"trigger_timeout_ms\":1000}");
    CHECK(capture_busy() && g_err[0] == '\0', "triggered capture refused: %s", g_err);
    CHECK(g_note == 64, "the RAM capture is not the next replay's trace");
    advance_ms(500);
    capture_poll();
    CHECK(capture_busy(), "timed out early");
    advance_ms(600);
    capture_poll();
    CHECK(g_code == BP_E_TRIGGER_TIMEOUT, "error: %s", g_err);
    CHECK(!capture_busy() && g_owner == -1 && g_aborts == aborts + 1, "timed-out capture not aborted");
}

static void test_conn_closed(void) {
    int aborts = g_aborts, stops = g_dac_stops;
    handle_measure(4, "{\"cmd\":\"measure\",\"waveform\":\"sine\",\"samples\":64}");
    CHECK(capture_busy(), "measure did not arm");
    heavy_release(4);           /* command_handler_conn_closed frees the gate after the hook */
    capture_conn_closed(4);
    CHECK(!capture_busy() && g_aborts == aborts + 1 && g_dac_stops == stops + 1,
          "a dead conn's measure kept running (aborts %d, dac stops %d)", g_aborts - aborts, g_dac_stops - stops);
    /* someone else's capture survives */
    g_wait_rc = 0;
    handle_capture(5, "{\"cmd\":\"capture\",\"samples\":8}");
    capture_conn_closed(4);
    CHECK(capture_busy(), "closing another conn aborted this capture");
    capture_conn_closed(5);
    heavy_release(5);
}

/* Above 12 MS/s on gateware >= v50 la_capture records the changes and reads them back as the
   same la_edges frames: one event per change, {delta(10), state(14)} little-endian. */
static void ev(uint32_t delta, uint32_t state) {
    uint32_t e = (delta << 14) | state;
    g_ev[g_nev++] = (uint8_t)e; g_ev[g_nev++] = (uint8_t)(e >> 8); g_ev[g_nev++] = (uint8_t)(e >> 16);
}
static void test_la_change_capture(void) {
    /* t0 state 0, 1 at tick 100, 3 at 250, a keep-alive, two changes inside one 24 MS/s
       sample (ticks 400, 401: the sample shows the last), 0 at 1500, the last tick, END */
    g_nev = 0;
    ev(0, 0); ev(100, 1); ev(150, 3); ev(150, 5); ev(1, 3); ev(871, 3); ev(228, 0); ev(547, 0); ev(0, 0);
    g_gw = 50;

    /* 48 MS/s: one sample per tick */
    clear_tx(); g_wait_rc = 0; g_rate_hz = 48e6f;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000}");
    CHECK(capture_busy() && g_chg_k == 1 && g_chg_samples == 2000, "48 MS/s: k %u, %zu samples, %s", g_chg_k, g_chg_samples, g_err);
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"la_sample_rate_hz\":48000000,") != NULL, "48 MS/s first frame: %.90s", first);
    CHECK(nl == 2000 && !more, "48 MS/s: %zu samples, more %d", nl, more);
    CHECK(l[0] == 0 && l[99] == 0 && l[100] == 1 && l[249] == 1 && l[250] == 3 && l[399] == 3 &&
          l[400] == 5 && l[401] == 3 && l[1499] == 3 && l[1500] == 0 && l[1999] == 0,
          "48 MS/s levels: %u %u %u %u %u %u %u %u", l[99], l[100], l[250], l[400], l[401], l[1499], l[1500], l[1999]);
    CHECK(!g_bus && g_owner == -1, "bus or gate held after the change read-back");

    /* a busy trace through a nearly full send buffer: many small frames, the same samples */
    uint32_t keep = g_nev; uint8_t save[4096]; memcpy(save, g_ev, g_nev);
    g_nev = 0; ev(0, 0);
    for (int i = 1; i <= 300; i++) ev(3, (uint32_t)(i & 1));
    ev(1022, 0); ev(125, 0); ev(0, 0);                 /* keep-alive, the last tick (2047), END */
    clear_tx(); g_wait_rc = 0; g_avail = 230;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000}");
    g_wait_rc = 1;
    pump_all();
    int nf = parse(d, &nd, l, &nl, &more, first, sizeof(first));
    bool ok = true;
    for (int t = 0; t < 2000; t++) ok &= l[t] == (uint16_t)((t >= 3 && t <= 900) ? (t / 3) & 1 : 0);
    CHECK(nf > 5 && nl == 2000 && !more && ok, "small frames: %d frames, %zu samples, more %d, levels ok %d, err %s",
          nf, nl, more, ok, g_err);
    g_avail = 1u << 20;
    memcpy(g_ev, save, keep); g_nev = keep;

    /* 24 MS/s: sample i is the state at tick 2i: tick 400 shows at sample 200, tick 401 at 201 */
    clear_tx(); g_wait_rc = 0; g_rate_hz = 24e6f;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":1000}");
    CHECK(g_chg_k == 2 && g_chg_samples == 1000, "24 MS/s: k %u", g_chg_k);
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"la_sample_rate_hz\":24000000,") != NULL, "24 MS/s first frame: %.90s", first);
    CHECK(nl == 1000 && l[49] == 0 && l[50] == 1 && l[125] == 3 && l[200] == 5 && l[201] == 3 &&
          l[749] == 3 && l[750] == 0,
          "24 MS/s: %zu samples, levels %u %u %u %u %u %u", nl, l[49], l[50], l[125], l[200], l[201], l[750]);

    /* a full buffer: the samples up to where it stopped come back, marked truncated */
    keep = g_nev; memcpy(save, g_ev, g_nev);
    g_nev = 0; ev(0, 0); ev(100, 1); ev(150, 3); ev(0, 1);     /* END cause 1 (ring full) at tick 250 */
    clear_tx(); g_wait_rc = 0; g_rate_hz = 48e6f; g_ovf = true;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000}");
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"truncated\":\"busy\"") && nl == 251 && !more && l[99] == 0 && l[100] == 1 && l[250] == 3,
          "overflow: %zu samples, first frame %.120s", nl, first);
    CHECK(!g_bus && g_owner == -1, "bus or gate held after a truncated read-back");
    g_ovf = false;

    /* a stream that ends before its last tick is refused, not passed off as whole */
    g_nev = 0; ev(0, 0); ev(100, 1); ev(0, 0);
    clear_tx(); g_wait_rc = 0;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000}");
    g_wait_rc = 1;
    pump_all();
    CHECK(g_code == BP_E_CAPTURE_CORRUPTED, "short stream: %s", g_err);

    /* PRE-TRIGGER: the stream starts mid-way (the first delta means nothing) and ends 2048 ticks
       after the trigger, so the trigger is at tick 2547 - 2047 = 500; 100 samples before it come back */
    g_nev = 0; ev(77, 1); ev(300, 2); ev(400, 6); ev(1022, 6); ev(825, 6); ev(0, 0);
    clear_tx(); g_wait_rc = 0; g_rate_hz = 48e6f;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000,\"trigger\":{\"la\":5,\"edge\":\"rising\",\"pre_samples\":100}}");
    CHECK(g_chg_k == 1 && g_chg_pre && g_trig_pre, "pre-trigger arm: k %u pre %d trig %d (%s)", g_chg_k, g_chg_pre, g_trig_pre, g_err);
    g_wait_rc = 1; g_trig_status = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"pre_samples\":100,") && nl == 2100 && !more && l[0] == 2 && l[100] == 2 &&
          l[299] == 2 && l[300] == 6 && l[2099] == 6,
          "pre-trigger: %zu samples, levels %u %u %u %u, first %.100s", nl, l[0], l[299], l[300], l[2099], first);
    g_trig_status = 0;

    /* pre_samples needs gateware v50 */
    g_gw = 49; clear_tx();
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000,\"trigger\":{\"la\":5,\"pre_samples\":100}}");
    CHECK(g_code == BP_E_GATEWARE_TOO_OLD && strstr(g_err, "pre_samples") != NULL, "gw 49 pre: %s", g_err);
    g_gw = 50;
    memcpy(g_ev, save, keep); g_nev = keep;

    /* older gateware keeps the raw path (which caps at 12 MS/s) */
    clear_tx(); g_wait_rc = 0; g_gw = 49; g_chg_k = 0; g_la_req_hz = 0;
    handle_la_capture(6, "{\"cmd\":\"la_capture\",\"samples\":2000}");
    CHECK(g_chg_k == 0 && g_la_req_hz == 48e6f, "gw 49: change k %u, raw request %g", g_chg_k, (double)g_la_req_hz);
    g_wait_rc = 1; pump_all();
    g_wait_rc = 0; g_gw = 47; g_rate_hz = 0;
}

/* capture_dual with the LA above 12 MS/s on gateware >= v50: the ADC samples as usual, then the LA
   decoded from its change stream into the same la_edges frames. */
/* A deep raw-LA capture_dual without a rate is lowered to what the burst ring drains (it ran at
   12 MS/s and overflowed); a short one keeps the full 12 MS/s. An overflow says what to change. */
static void test_capture_dual_la_rate_and_overflow(void) {
    clear_tx(); g_wait_rc = 0; g_ovf = false;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000000,\"adc_sample_rate_hz\":400000,\"la_samples\":1000000}");
    CHECK(capture_busy(), "deep capture_dual refused: %s", g_err);
    CHECK(g_dual_lhz > 0.0f && g_dual_lhz <= 4.0e6f, "deep LA asked the fabric for %.0f Hz", (double)g_dual_lhz);
    g_wait_rc = -1; g_ovf = true;
    pump_all();
    CHECK(g_code == BP_E_CAPTURE_OVERFLOWED && strstr(g_err, " la_ksps=") && strstr(g_err, " adc_ksps="),
          "overflow reply: %s", g_err);
    g_ovf = false;
    clear_tx(); g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000}");
    CHECK(capture_busy(), "short capture_dual refused: %s", g_err);
    CHECK(g_dual_lhz == 8.0e6f, "short LA with the ADC asked for %.0f Hz, want 8 MS/s", (double)g_dual_lhz);
    g_wait_rc = -1; pump_all();
    CHECK(g_code == BP_E_CAPTURE_FAILED, "a plain failure: %s", g_err);
    /* LA alone keeps the full 12 MS/s for a burst that fits the ring. */
    clear_tx(); g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"la_samples\":2000}");
    CHECK(capture_busy(), "LA-only capture_dual refused: %s", g_err);
    CHECK(g_dual_lhz == 12.0e6f, "LA-only asked for %.0f Hz, want 12 MS/s", (double)g_dual_lhz);
    g_wait_rc = -1; pump_all();
    /* An explicit rate that cannot run is refused, not slowed down: above the 8 MS/s ceiling with
       the ADC, and a depth the burst buffer cannot take at the rate asked. */
    clear_tx(); g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000,\"la_sample_rate_hz\":12000000}");
    CHECK(!capture_busy() && g_code == BP_E_LA_RATE_ABOVE_CEILING &&
          strstr(g_err, "rate_mhz=12.0 max_mhz=8.0 fit_mhz=8.0 samples=2000") != NULL, "12 MS/s + ADC: %s", g_err);
    clear_tx(); g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":1000000,\"la_sample_rate_hz\":8000000}");
    CHECK(!capture_busy() && g_code == BP_E_LA_RATE_TOO_DEEP &&
          strstr(g_err, "rate_mhz=8.0 samples=1000000") != NULL && strstr(g_err, "fit_mhz=3.0") != NULL, "deep 8 MS/s: %s", g_err);
    clear_tx(); g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":1000000,\"la_sample_rate_hz\":3000000}");
    CHECK(capture_busy() && g_dual_lhz == 3.0e6f, "deep 3 MS/s refused: %s", g_err);
    g_wait_rc = -1; pump_all();
    /* Gateware v53 fixed the writer: 12 MS/s with the ADC runs (for a depth the burst buffer takes). */
    { uint8_t gw = g_gw; g_gw = 53; clear_tx(); g_wait_rc = 0;
      handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000,\"la_sample_rate_hz\":12000000}");
      CHECK(capture_busy() && g_dual_lhz == 12.0e6f, "gw 53, 12 MS/s + ADC refused: %s", g_err);
      g_wait_rc = -1; pump_all();
      clear_tx(); g_wait_rc = 0;
      handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000}");
      CHECK(capture_busy() && g_dual_lhz == 12.0e6f, "gw 53, no rate + ADC: %.0f Hz", (double)g_dual_lhz);
      g_wait_rc = -1; pump_all(); g_gw = gw; }
    /* More than the fabric's per-stream region is refused up front, saying the limits. */
    clear_tx(); g_wait_rc = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":3000000}");
    CHECK(!capture_busy() && g_code == BP_E_CAPTURE_DUAL_TOO_DEEP &&
          strstr(g_err, "la_max=2097152 adc_max=2097152") != NULL, "oversize: %s", g_err);
}

static void test_capture_dual_changes(void) {
    for (size_t i = 0; i < 1000; i++) g_adc[i] = (uint16_t)(i * 7);
    g_nev = 0;
    ev(0, 0); ev(100, 1); ev(150, 3); ev(150, 5); ev(1, 3); ev(871, 3); ev(228, 0); ev(547, 0); ev(0, 0);
    g_gw = 50; clear_tx(); g_wait_rc = 0; g_chg_k = 0;
    handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000,\"la_sample_rate_hz\":48000000}");
    CHECK(capture_busy() && g_chg_k == 1 && g_chg_samples == 2000, "dual change: k %u, %zu, %s", g_chg_k, g_chg_samples, g_err);
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"la_sample_rate_hz\":48000000,") != NULL, "dual change first frame: %.100s", first);
    bool ok = nd == 1000;
    for (size_t i = 0; i < 1000 && ok; i++) if (d[i] != g_adc[i]) ok = false;
    CHECK(ok && nl == 2000 && !more && l[99] == 0 && l[100] == 1 && l[400] == 5 && l[401] == 3 && l[1500] == 0,
          "dual change: adc %zu ok %d, la %zu, more %d", nd, ok, nl, more);
    CHECK(!g_bus && g_owner == -1, "bus or gate held after the dual change read-back");
    g_wait_rc = 0; g_gw = 47;
}

/* sensor_la: the fake instance has SDA on LA1 (bit 0) and SCL on LA2 (bit 1); the packed reply
   holds {scl,sda} per sample, 4 per byte, oldest in the high bits. */
static unsigned packed(const uint16_t *b, size_t i) { return (b[i >> 2] >> (6u - 2u * (i & 3u))) & 3u; }
static void test_sensor_la_waits_for_start(void) {
    /* 16 bytes = 64 samples at 48 MS/s (k 1): 8 before the trigger, 56 after it (one 256-tick unit).
       Idle (3) from the arm, START (SDA low, 2) at tick 1020, SCL low (0) at 1030, SDA high (1) at
       1040, the last tick at 1020 + 255, END. */
    g_nev = 0;
    ev(77, 3); ev(1000, 3); ev(20, 2); ev(10, 0); ev(10, 1); ev(235, 1); ev(0, 0);
    g_gw = 54; clear_tx(); g_wait_rc = 0; g_rate_hz = 48e6f; g_chg_k = 0; g_chg_pre = false; g_trig_pre = false;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":16}");
    CHECK(capture_busy() && g_err[0] == '\0', "sensor_la refused: %s", g_err);
    CHECK(g_chg_k == 1 && g_chg_samples == 56 && g_chg_pre && g_trig_pre,
          "arm: k %u, %zu post samples, pre %d/%d", g_chg_k, g_chg_samples, g_chg_pre, g_trig_pre);
    advance_ms(1500);                  /* the DUT is quiet for a while: still waiting */
    capture_poll();
    CHECK(capture_busy() && g_err[0] == '\0', "gave up before the timeout: %s", g_err);
    g_wait_rc = 1; g_trig_status = 2;   /* TRIGGER_STATUS_FIRED */
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    bool ok = nd == 16;
    for (size_t i = 0; i < 64 && ok; i++) {
        unsigned want = i < 8 ? 3u : i < 18 ? 2u : i < 28 ? 0u : 1u;
        if (packed(d, i) != want) { ok = false; printf("  sample %zu: %u, want %u\n", i, packed(d, i), want); }
    }
    CHECK(ok && !more, "levels: %zu bytes, more %d", nd, more);
    CHECK(strstr(first, "\"la_sample_rate_hz\":48000000,") != NULL, "first frame: %.90s", first);
    CHECK(strstr(g_tx, "\"trigger\":{\"la\":1,\"edge\":\"falling\",\"fired\":true}") != NULL, "no trigger footer: %.200s", g_tx);
    CHECK(!g_bus && g_owner == -1 && !capture_busy(), "bus or gate held after sensor_la");

    /* the START right after the arm: the samples before the stream take its first level */
    g_nev = 0;
    ev(0, 3); ev(2, 2); ev(255, 2); ev(0, 0);   /* trigger at tick 2, last tick 257 */
    clear_tx(); g_wait_rc = 0;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":16}");
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(nd == 16 && packed(d, 0) == 3 && packed(d, 7) == 3 && packed(d, 8) == 2 && packed(d, 63) == 2,
          "early START: %zu bytes, %u %u %u %u (%s)", nd, packed(d, 0), packed(d, 7), packed(d, 8), packed(d, 63), g_err);

    /* 500 kHz (the SDK default): 48 MHz / 96 */
    clear_tx(); g_wait_rc = 0; g_rate_hz = 500e3f;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":4096}");
    CHECK(g_chg_k == 96 && g_chg_samples == 16384 - 2048, "500 kHz: k %u, %zu post samples", g_chg_k, g_chg_samples);
    capture_conn_closed(7);
    heavy_release(7);
    CHECK(!capture_busy(), "a dead conn's sensor_la kept running");
    g_trig_status = 0; g_wait_rc = 0;
}

static void test_sensor_la_timeout(void) {
    clear_tx(); g_wait_rc = 0; g_gw = 54; g_rate_hz = 500e3f;
    int aborts = g_aborts;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":256,\"timeout_ms\":500}");
    CHECK(capture_busy() && g_err[0] == '\0', "refused: %s", g_err);
    advance_ms(400);
    capture_poll();
    CHECK(capture_busy(), "timed out early");
    advance_ms(200);
    capture_poll();
    CHECK(g_code == BP_E_SENSOR_TRIGGER_TIMEOUT && strstr(g_err, "la=1") && strstr(g_err, "env") &&
          strstr(g_err, "timeout_ms=500"), "error: %s", g_err);
    CHECK(!capture_busy() && g_owner == -1 && g_aborts == aborts + 1, "timed-out sensor_la not aborted");
    /* the default timeout is 2 s */
    clear_tx();
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":256}");
    advance_ms(1900); capture_poll();
    CHECK(capture_busy(), "default timeout shorter than 2 s");
    advance_ms(200); capture_poll();
    CHECK(strstr(g_err, "timeout_ms=2000") != NULL && !capture_busy(), "default timeout: %s", g_err);
}

static void test_sensor_la_immediate_and_errors(void) {
    /* "trigger":"none": the raw capture at once, 2 bytes per sample, repacked */
    g_nev = 0;
    for (unsigned i = 0; i < 64; i++) { unsigned w = (i & 3u) | 0x0F00u; g_ev[g_nev++] = (uint8_t)w; g_ev[g_nev++] = (uint8_t)(w >> 8); }
    clear_tx(); g_wait_rc = 0; g_gw = 54; g_rate_hz = 500e3f; g_chg_k = 0; g_la_req_hz = 0; g_trig_pre = false;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":16,\"trigger\":\"none\"}");
    CHECK(capture_busy() && g_chg_k == 0 && g_la_req_hz == 500e3f && !g_trig_pre, "none: k %u, rate %g (%s)",
          g_chg_k, (double)g_la_req_hz, g_err);
    g_wait_rc = 1;
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(nd == 16 && d[0] == 0x1B && d[15] == 0x1B && !more, "none: %zu bytes, %u %u", nd, d[0], d[15]);
    CHECK(strstr(g_tx, "\"trigger\":") == NULL, "an immediate capture reports a trigger");
    CHECK(!g_bus && g_owner == -1 && !capture_busy(), "bus or gate held after sensor_la none");

    clear_tx(); g_wait_rc = 0;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"trigger\":\"rising\"}");
    CHECK(strcmp(g_err, "trigger must be \"start\" or \"none\"") == 0 && !capture_busy(), "bad trigger: %s", g_err);
    clear_tx();
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"timeout_ms\":0}");
    CHECK(strcmp(g_err, "timeout_ms must be 1..600000") == 0 && !capture_busy(), "bad timeout: %s", g_err);
    clear_tx();
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"timeout_ms\":\"2s\"}");
    CHECK(strcmp(g_err, "timeout_ms must be 1..600000") == 0, "bad timeout text: %s", g_err);
    clear_tx(); g_gw = 49;
    handle_sensor_la(7, "{\"cmd\":\"sensor_la\",\"instance\":\"env\"}");
    CHECK(g_code == BP_E_GATEWARE_TOO_OLD && strstr(g_err, "50") && !capture_busy(), "gw 49: %s", g_err);
    g_gw = 47; g_wait_rc = 0; g_rate_hz = 0;
}

/* A timed sequence's own capture: armed (the ADC routed, the gate held), polled to its end, the samples
   published for capture_read with the run's rates; an overflow keeps nothing; a stop keeps what it had. */
static void test_seq_capture(void) {
    for (size_t i = 0; i < 1000; i++) g_adc[i] = (uint16_t)(i * 5);
    for (size_t i = 0; i < 2000; i++) g_la[i] = (uint16_t)((i / 250) & 1);
    seq_cap_facts_t f;
    char why[96];
    g_gw = 60;
    CHECK(seq_cap_pod_facts(&f, why, sizeof(why)) == 0 && f.gw == 60 && f.adc && f.dac_bytes == 0, "facts");
    seq_cap_t c;
    memset(&c, 0, sizeof(c));
    c.adc_on = 1; c.adc_src = SEQ_CAP_SRC_CAL1; c.adc_n = 1000; c.adc_div = 60; c.la_n = 2000; c.la_div = 2; c.adc_base = 4000;
    g_wait_rc = 0;
    g_seq_arm_rc = -1;
    CHECK(seq_cap_pod(SEQ_CAP_ARM, &c) == -1 && !capture_busy() && g_owner == -1, "a failed arm must free the gate");
    g_seq_arm_rc = 0; g_seq_arms = 0; g_path_set = -1; g_sleeps = 0;
    CHECK(seq_cap_pod(SEQ_CAP_ARM, &c) == 0 && g_seq_arms == 1 && g_seq_adc_n == 1000 && g_seq_la_n == 2000, "arm");
    CHECK(g_path_set == ANALOG_PATH_CAL1 && g_sleeps >= 20 && capture_busy() && g_owner != -1, "routed, settled, busy (owner %d)", g_owner);
    CHECK(seq_cap_pod_facts(&f, why, sizeof(why)) != 0, "facts while it records: busy");
    CHECK(!heavy_begin(3), "a heavy command waits");
    CHECK(seq_cap_pod(SEQ_CAP_STARTED, &c) == 0 && g_seq_starts == 1, "started");
    CHECK(seq_cap_pod(SEQ_CAP_POLL, &c) == 1, "still recording");
    g_wait_rc = 1;
    CHECK(seq_cap_pod(SEQ_CAP_POLL, &c) == 0 && c.la_got == 2000 && c.adc_got == 1000 && !capture_busy() && g_owner == -1 && !g_bus, "done");
    g_wait_rc = 0;
    clear_tx();
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":0,\"enc\":\"dec\"}");
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(strstr(first, "\"adc_sample_rate_hz\":400000,\"la_sample_rate_hz\":12000000,") != NULL, "first frame: %.120s", first);
    CHECK(nd == 1000 && nl == 2000 && !more && d[999] == g_adc[999] && l[250] == 1 && l[499] == 1 && l[500] == 0, "read back adc %zu la %zu", nd, nl);

    /* an overflow: nothing kept, the gate free again */
    memset(&c, 0, sizeof(c));
    c.la_n = 2000; c.la_div = 2;
    CHECK(seq_cap_pod(SEQ_CAP_ARM, &c) == 0, "arm 2");
    g_wait_rc = -1; g_ovf = true;
    const int aborts = g_aborts;
    CHECK(seq_cap_pod(SEQ_CAP_POLL, &c) == -SEQ_CAPE_OVERFLOW && g_aborts == aborts + 1 && !capture_busy() && g_owner == -1, "overflow");
    g_wait_rc = 0; g_ovf = false;
    clear_tx();
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":0}");
    CHECK(strstr(g_err, "no capture") != NULL, "nothing to read after an overflow: %s", g_err);

    /* stopped early (an abort): the samples the executor counted */
    memset(&c, 0, sizeof(c));
    c.la_n = 2000; c.la_div = 2;
    CHECK(seq_cap_pod(SEQ_CAP_ARM, &c) == 0, "arm 3");
    c.la_got = 700;
    CHECK(seq_cap_pod(SEQ_CAP_STOP, &c) == 0 && !capture_busy() && g_owner == -1, "stop");
    clear_tx();
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":0,\"enc\":\"dec\"}");
    pump_all();
    parse(d, &nd, l, &nl, &more, first, sizeof(first));
    CHECK(nd == 0 && nl == 700 && !more, "kept la %zu", nl);
    g_gw = 47;
}

/* One wrong bit anywhere in a read-back: BP0129 or another error, never a complete reply with other
   samples in it.  Every byte the clean run reads is flipped once (every `step`th for the long ones). */
static void arm_dual(void)      { handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":2000}"); }
static void arm_adc(void)       { handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":1000,\"la_samples\":0}"); }
static void arm_la(void)        { handle_la_capture(1, "{\"cmd\":\"la_capture\",\"samples\":2000}"); }
static void arm_dual_chg(void)  { handle_capture_dual(1, "{\"cmd\":\"capture_dual\",\"adc_samples\":100,\"la_samples\":2000,\"la_sample_rate_hz\":48000000}"); }
static void arm_sensor(void)    { handle_sensor_la(1, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":16}"); }
static void arm_sensor_raw(void){ handle_sensor_la(1, "{\"cmd\":\"sensor_la\",\"instance\":\"env\",\"samples\":16,\"trigger\":\"none\"}"); }

static void flip_all(const char *what, void (*arm)(void), long step) {
    clear_tx(); g_code = 0; g_flip = -1; g_read = 0; g_wait_rc = 0;
    arm();
    g_wait_rc = 1; g_trig_status = 2;
    pump_all();
    const long total = g_read;
    char *clean = strdup(g_tx ? g_tx : "");
    CHECK(total > 0 && g_err[0] == '\0' && strstr(clean, "\"more\":false"), "%s: clean run: %s", what, g_err);
    int bp = 0, other = 0, silent = 0;
    for (long at = 0; at < total; at += step) {
        clear_tx(); g_code = 0; g_read = 0; g_wait_rc = 0; g_flip = at;
        arm();
        g_wait_rc = 1; g_trig_status = 2;
        pump_all();
        if (g_code == BP_E_CAPTURE_CORRUPTED) bp++;
        else if (g_err[0]) other++;
        else if (strcmp(g_tx, clean) != 0) { if (!silent) printf("  %s: byte %ld of %ld passed\n", what, at, total); silent++; }
        if (g_bus || g_owner != -1 || capture_busy()) { CHECK(false, "%s: byte %ld: bus or gate held", what, at); break; }
    }
    CHECK(silent == 0 && bp > 0, "%s: %d BP0129, %d other errors, %d silent", what, bp, other, silent);
    g_flip = -1; g_wait_rc = 0;
    free(clean);
}

/* A read-back resumed at any offset returns good data or an error, never a wrong sample: the FPGA's checksum
   covers the whole region, so what the client already has is checked with it.  Every 53rd byte read is
   flipped once. */
static void test_resume_corrupted(void) {
    static const unsigned at[] = { 0, 1, 127, 128, 700, 999, 1000, 1001, 1500, 2500, 2999 };
    clear_tx(); g_flip = -1; g_wait_rc = 0; g_code = 0;
    arm_dual(); g_wait_rc = 1; pump_all();
    CHECK(g_code == 0, "the capture failed: %s", g_err);
    for (size_t k = 0; k < sizeof(at) / sizeof(at[0]); k++) {
        char cmd[64];
        snprintf(cmd, sizeof(cmd), "{\"cmd\":\"capture_read\",\"offset\":%u}", at[k]);
        clear_tx(); g_code = 0; g_flip = -1; g_read = 0;
        handle_capture_read(1, cmd); pump_all();
        CHECK(g_code == 0 && strstr(g_tx, "\"more\":false}"), "a good resume at %u: %s", at[k], g_err);
        const long bytes = g_read;
        const long region = (long)(at[k] < 1000 ? 3000 : 2000) * 2;
        CHECK(bytes >= region, "resume at %u read %ld of %ld bytes", at[k], bytes, region);
        char *clean = strdup(g_tx);
        int bad = 0, silent = 0;
        for (long f = 0; f < bytes; f += 53) {
            clear_tx(); g_code = 0; g_read = 0; g_flip = f;
            handle_capture_read(1, cmd); pump_all();
            if (g_code == BP_E_CAPTURE_CORRUPTED) bad++;
            else if (strcmp(g_tx, clean) != 0) silent++;   /* (a sample read ahead and read again may be wrong the first time) */
            CHECK(!g_bus && g_owner == -1, "resume at %u: bus or gate held", at[k]);
        }
        CHECK(bad > 0 && silent == 0, "resume at %u: %d refused, %d wrong and not noticed", at[k], bad, silent);
        free(clean);
    }
    g_flip = -1; g_wait_rc = 0;
}

/* A wrong sample goes out, then the transfer is cut off. The PSRAM is fine, so the resumed part is too, and only the
   client's checksum of what it kept ("crc") shows that the two do not belong together. */
static void test_resume_kept_wrong_samples(void) {
    static const unsigned at[] = { 1, 256, 700, 999, 1001, 1500, 2999 };
    clear_tx(); g_flip = -1; g_wait_rc = 0; g_code = 0;
    arm_dual(); g_wait_rc = 1; pump_all();
    for (size_t k = 0; k < sizeof(at) / sizeof(at[0]); k++) {
        static uint16_t kept[3000];
        const bool la = at[k] >= 1000;
        const size_t n = la ? at[k] - 1000u : at[k];
        memcpy(kept, la ? g_la : g_adc, n * 2u);
        for (int wrong = 0; wrong < 2; wrong++) {
            char cmd[80];
            if (wrong) kept[n / 2u] ^= 0x10u;
            snprintf(cmd, sizeof(cmd), "{\"cmd\":\"capture_read\",\"offset\":%u,\"crc\":%u}", at[k],
                     cap_crc16(0xFFFF, (const uint8_t *)kept, (uint32_t)n * 2u));
            clear_tx(); g_code = 0; g_err[0] = '\0'; g_read = 0;
            handle_capture_read(1, cmd);
            pump_all();
            if (wrong) CHECK(g_code == BP_E_CAPTURE_CORRUPTED && g_ntx == 0, "kept a wrong sample before %u: code %d, %zu bytes sent", at[k], g_code, g_ntx);
            else       CHECK(g_code == 0 && strstr(g_tx, "\"more\":false}"), "kept good samples before %u: %s", at[k], g_err);
            CHECK(!g_bus && g_owner == -1, "bus or gate held");
        }
    }
    /* where a region starts there is nothing kept of it: any value is fine */
    clear_tx(); g_code = 0; g_err[0] = '\0';
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":1000,\"crc\":1}");
    pump_all();
    CHECK(g_code == 0 && strstr(g_tx, "\"more\":false}"), "at the region's start: %s", g_err);
    handle_capture_read(1, "{\"cmd\":\"capture_read\",\"offset\":5,\"crc\":65536}");
    CHECK(strcmp(g_err, "crc must be 0 to 65535") == 0 && g_owner == -1, "%s", g_err);
    g_wait_rc = 0;
}

static void test_corrupted(void) {
    for (size_t i = 0; i < 3000; i++) { g_adc[i] = (uint16_t)(i * 7); g_la[i] = (uint16_t)((i / 90) & 3); }
    g_gw = 47; g_rate_hz = 1e6f;
    flip_all("dual", arm_dual, 7);
    flip_all("adc only", arm_adc, 7);
    flip_all("la", arm_la, 7);
    for (size_t i = 0; i < 3000; i++) g_la[i] = (uint16_t)i;      /* an edge every sample: frames end early */
    flip_all("busy la", arm_la, 7);
    g_gw = 50; g_rate_hz = 48e6f;
    g_nev = 0;
    ev(0, 0);
    for (int i = 1; i <= 300; i++) ev(3, (uint32_t)(i & 1));
    ev(1022, 0); ev(125, 0); ev(0, 0);
    flip_all("la changes", arm_la, 1);
    flip_all("dual changes", arm_dual_chg, 1);
    g_nev -= 6; ev(124, 0); ev(1, 0); ev(0, 0);                   /* END in the other half of its word */
    flip_all("la changes, even", arm_la, 1);
    g_nev = 0; g_gw = 54;
    ev(77, 3); ev(1000, 3); ev(20, 2); ev(10, 0); ev(10, 1); ev(235, 1); ev(0, 0);
    flip_all("sensor", arm_sensor, 1);
    g_nev = 0; g_rate_hz = 500e3f;
    for (unsigned i = 0; i < 64; i++) { unsigned w = (i & 3u) | 0x0F00u; g_ev[g_nev++] = (uint8_t)w; g_ev[g_nev++] = (uint8_t)(w >> 8); }
    flip_all("sensor raw", arm_sensor_raw, 1);
    /* the small captures: the engine read it again, and it stayed wrong */
    clear_tx(); g_code = 0; g_wait_rc = 0; g_corrupted = true;
    handle_capture(1, "{\"cmd\":\"capture\",\"samples\":16}");
    g_wait_rc = -1;
    pump_all();
    CHECK(g_code == BP_E_CAPTURE_CORRUPTED && g_owner == -1, "small capture: %s", g_err);
    g_corrupted = false; g_wait_rc = 0; g_gw = 47; g_rate_hz = 0;
}

int main(void) {
    test_la_capture_send();
    test_test_pattern_decimal_paced();
    test_test_pattern_b64();
    test_capture_dual();
    test_capture_dual_la_rate_and_overflow();
    test_la_capture_reports_achieved_rate();
    test_la_change_capture();
    test_capture_dual_changes();
    test_stall();
    test_capture_reports_rate();
    test_trigger_timeout();
    test_conn_closed();
    test_sensor_la_waits_for_start();
    test_sensor_la_timeout();
    test_sensor_la_immediate_and_errors();
    test_seq_capture();
    test_corrupted();
    test_resume_corrupted();
    test_resume_kept_wrong_samples();
    free(g_tx);
    if (fails) { printf("test_ch_capture: %d FAILED\n", fails); return 1; }
    printf("test_ch_capture: all passed\n");
    return 0;
}
