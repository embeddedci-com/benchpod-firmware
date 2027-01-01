/*
 * test_ch_dac.c — host tests for the DAC uploads (src/command_handler_dac.c): `load_bin` and its
 * PROTO_LOAD raw mode (bytes counted, newlines and all, into the RAM pool or PSRAM; tunnel acks;
 * the completion reply and the return to JSON), the idle stall guard and its re-arm on progress,
 * the gate an upload holds for its `replay` and its release after LOADED_HOLD_MS, `load`, and the
 * teardown of an abandoned upload.
 *
 * The DAC engine, PSRAM, the heavy gate and the clock are fakes.
 */
#include <math.h>
#include "bp_errors.h"
#include <stdio.h>
#include <string.h>

#include "command_handler_internal.h"
#include "at_driver.h"
#include "signal_engine.h"
#include "psram.h"
#include "adc_pool.h"
#include "cloud_client.h"
#include "dac_limits.h"
#include "i2c_bus.h"
#include "wave16.h"
#include "cal_data.h"
#include "pico_compat.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

int shim_rtos_fail_after = -1;

/* ---- fakes ----------------------------------------------------------------------------- */
static uint64_t g_now_us = 1000000u;
uint64_t time_us_64(void) { return g_now_us; }
static void advance_ms(uint32_t ms) { g_now_us += (uint64_t)ms * 1000u; }

static proto_t g_proto[CH_CLOUD_TUNNEL_CONN_LAST + 1];
proto_t conn_proto(int c) { return g_proto[c]; }
void conn_proto_set(int c, proto_t p) { g_proto[c] = p; }

static int g_owner = -1;
bool heavy_in_flight(void) { return false; }
bool heavy_try_claim(int c) { if (g_owner != -1 && g_owner != c) return false; g_owner = c; return true; }
void heavy_release(int c) { if (g_owner == c) g_owner = -1; }
int  heavy_owner_conn(void) { return g_owner; }
static char g_reply[512];
void (send_ok_str)(int c, const char *p) { (void)c; snprintf(g_reply, sizeof(g_reply), "ok:%s", p); }
static int g_ecode;   /* the code of the last coded refusal, 0 = a plain one */
void send_error(int c, const char *m) { (void)c; g_ecode = 0; snprintf(g_reply, sizeof(g_reply), "err:%s", m); }
void bp_error_send(int c, bp_errcode_t code, const bp_err_arg_t *args, size_t n) {
    (void)c;   /* "err:" and the code's catalog message, like a plain refusal reads here */
    g_ecode = (int)code;
    memcpy(g_reply, "err:", 4);
    bp_err_render(g_reply + 4, sizeof(g_reply) - 4, code, args, n);
}
bool heavy_begin(int c) { if (!heavy_try_claim(c)) { bp_err_pod_busy(c); return false; } return true; }
float parse_sample_rate_hz(const char *json) { (void)json; return 0.0f; }
static char g_lines[512];
void cloud_send_json_line(int c, const char *json) { (void)c; strcat(g_lines, json); strcat(g_lines, "\n"); }
void cloud_client_request_link_snapshot(const char *tag) { (void)tag; }

static uint8_t g_psram[65536];
static bool    g_bus_held;
static uint32_t g_psram_base = 0x1000;
int psram_write(uint32_t a, const uint8_t *b, uint32_t n) { memcpy(g_psram + (a - g_psram_base), b, n); return 0; }
int psram_read(uint32_t a, uint8_t *b, uint32_t n) { memcpy(b, g_psram + (a - g_psram_base), n); return 0; }
void psram_bus_acquire(void) { g_bus_held = true; }
void psram_bus_release(void) { g_bus_held = false; }
void signal_engine_dac_psram_stage(uint32_t total) { (void)total; }
uint32_t signal_engine_dac_psram_base(void) { return g_psram_base; }

static size_t   g_played_len;
static uint32_t g_played_psram;
int dac_generate_arbitrary_rate(const uint8_t *d, size_t n, bool loop, float hz) {
    (void)d; (void)loop; (void)hz;
    if (n > SIGNAL_BUF_SIZE) return -1;   /* signal_engine refuses more than the DAC BRAM */
    g_played_len = n; return 0;
}
int dac_replay_psram(uint32_t count, float hz) { (void)hz; g_played_psram = count; return 0; }
uint32_t signal_engine_dac_replay_rate_hz(void) { return 80000u; }
int dac_generate_sine(float f, uint8_t a, uint8_t o, uint32_t d, float hz) { (void)f; (void)a; (void)o; (void)d; (void)hz; return 0; }
int dac_generate_square(float f, uint8_t a, uint8_t o, uint32_t d, float hz) { (void)f; (void)a; (void)o; (void)d; (void)hz; return 0; }
int dac_generate_sawtooth(float f, uint8_t a, uint8_t o, uint32_t d, float hz) { (void)f; (void)a; (void)o; (void)d; (void)hz; return 0; }
static int g_route = -1;
static double g_gen_amp, g_gen_mid;
static wave16_shape_t g_gen_shape;
static int g_gen16_calls;
int analog_path_set(analog_path_t p) { g_route = (int)p; return 0; }
adc_range_t adc_range_get(void) { return ADC_RANGE_NORMAL; }
int analog_path_from_name(const char *n, analog_path_t *out) {
    if (strcmp(n, "3v3") == 0) *out = ANALOG_PATH_DAC_3V3;
    else if (strcmp(n, "5v") == 0) *out = ANALOG_PATH_DAC_5V;
    else if (strcmp(n, "12v") == 0) *out = ANALOG_PATH_DAC_12V;
    else if (strcmp(n, "cal1") == 0) *out = ANALOG_PATH_CAL1;
    else if (strcmp(n, "ext") == 0) *out = ANALOG_PATH_ADC_EXT;
    else return -1;
    return 0;
}
int dac_generate16(int bipolar, wave16_shape_t s, float f, double amp, double mid, uint32_t d, float hz) {
    (void)bipolar;
    (void)f; (void)d; (void)hz; g_gen_shape = s; g_gen_amp = amp; g_gen_mid = mid; g_gen16_calls++; return 0;
}
static long g_held = -1;   /* the last dac_set_constant16 code */
int dac_set_constant16(uint16_t c, uint32_t div) { (void)div; g_held = c; return 0; }
int dac_stop(void) { return 0; }
bool fpga_dac_arm_on_capture(void) { return false; }
uint8_t signal_engine_fpga_version(void) { return 47; }
uint8_t signal_engine_fpga_features_cached(void) { return 0; }
bool signal_engine_has_control_loop(void) { return true; }
/* the order of the loop's gateware writes: B stop a running loop, S source, M map, A arm */
static char g_loop_seq[16];
static int  g_loop_begin_rc;
static void loop_op(char c) { size_t n = strlen(g_loop_seq); if (n + 1 < sizeof g_loop_seq) { g_loop_seq[n] = c; g_loop_seq[n + 1] = 0; } }
int dac_control_loop_begin(void) { loop_op('B'); return g_loop_begin_rc; }
int dac_control_loop_start(const uint8_t *c, size_t n, uint16_t k, uint16_t lo, uint16_t hi, uint16_t t) {
    (void)c; (void)n; (void)k; (void)lo; (void)hi; (void)t; loop_op('A'); return 0;
}
int dac_loop_set_source(uint8_t s, uint16_t i, uint16_t st) { (void)s; (void)i; (void)st; loop_op('S'); return 0; }
int dac_loop_set_inmap(uint16_t z, int16_t g, uint16_t t, bool m, bool te) { (void)z; (void)g; (void)t; (void)m; (void)te; loop_op('M'); return 0; }
uint16_t fpga_dac_loop_probe(void) { return 0; }
uint16_t fpga_dac_loop_input(void) { return 0; }
bool fpga_dac_loop_tripped(void) { return false; }
int signal_engine_adc_spi(uint16_t *out) { *out = 0; return 0; }
static dac_limits_t g_lim;
const dac_limits_t *dac_limits_get(void) { return &g_lim; }
const char *dac_limits_set(const dac_limits_t *in) { (void)in; return NULL; }
int dac_limits_clear(void) { return 0; }
const char *dac_limits_path_name(int path) { (void)path; return "5v"; }
int dac_limits_path_index(const char *name) { (void)name; return 1; }
int dac_limits_park_now(void) { return 0; }
int signal_engine_image_kind(void) { return 0; }
void sm_on_dac_stop(void) {}
static int g_outputs_done;
void dac_quad_outputs_done(void) { g_outputs_done++; }

/* ---- helpers --------------------------------------------------------------------------- */
static size_t rx(int conn, const uint8_t *b, size_t n) { return load_bin_receive(conn, b, n); }
static void arm(int conn, const char *json) { g_proto[conn] = PROTO_JSON; g_lines[0] = '\0'; handle_load_bin(conn, json); }

/* ---- tests ----------------------------------------------------------------------------- */
static void test_load_bin_refusals(void) {
    handle_load_bin(CH_CLOUD_CONN, "{\"cmd\":\"load_bin\",\"total\":4}");
    CHECK(strcmp(g_reply, "err:load_bin needs a stream connection") == 0, "%s", g_reply);
    arm(0, "{\"cmd\":\"load_bin\"}");
    CHECK(strcmp(g_reply, "err:missing total") == 0, "%s", g_reply);
    arm(0, "{\"cmd\":\"load_bin\",\"total\":0}");
    CHECK(strcmp(g_reply, "err:total out of range") == 0, "%s", g_reply);
    arm(0, "{\"cmd\":\"load_bin\",\"total\":4097}");   /* the DAC BRAM holds SIGNAL_BUF_SIZE bytes */
    CHECK(strcmp(g_reply, "err:total out of range") == 0, "%s", g_reply);
    g_owner = 3;
    arm(0, "{\"cmd\":\"load_bin\",\"total\":4}");
    CHECK(g_ecode == BP_E_POD_BUSY && g_proto[0] == PROTO_JSON, "%s", g_reply);
    g_owner = -1;
}

static void test_load_bin_ram(void) {
    arm(0, "{\"cmd\":\"load_bin\",\"total\":8}");
    CHECK(strcmp(g_reply, "ok:{\"ready\":8}") == 0 && g_proto[0] == PROTO_LOAD, "%s", g_reply);
    CHECK(g_owner == 0 && load_bin_owner() == 0, "the upload does not hold the gate");
    const uint8_t data[] = { 1, 0, '\n', 0, 3, 0, 4, 0, '{', '}' };
    CHECK(rx(0, data, 3) == 3 && g_proto[0] == PROTO_LOAD, "first chunk");
    CHECK(rx(0, data + 3, sizeof(data) - 3) == 5, "took more than the upload's bytes");
    CHECK(strcmp(g_reply, "ok:{\"total\":4}") == 0, "completion reply %s", g_reply);
    CHECK(g_proto[0] == PROTO_JSON && load_bin_owner() == -1, "not back to JSON");
    CHECK(memcmp(adc_pool, data, 8) == 0, "bytes not in the pool");
    CHECK(g_owner == 0, "the gate was released before the replay");
    CHECK(g_lines[0] == '\0', "a LAN conn got acks");
    handle_replay(0, "{\"cmd\":\"replay\"}");
    CHECK(strcmp(g_reply, "ok:{\"samples\":4,\"cotrig\":false,\"sample_rate_hz\":80000}") == 0 && g_played_len == 8, "replay %s", g_reply);
    CHECK(g_owner == -1, "replay kept the gate");
}

static void test_load_bin_psram_tunnel(void) {
    const int conn = CH_CLOUD_TUNNEL_CONN;
    static uint8_t data[20000];
    for (size_t i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(i * 7);
    arm(conn, "{\"cmd\":\"load_bin\",\"total\":20000,\"psram\":true}");
    CHECK(g_bus_held && g_proto[conn] == PROTO_LOAD, "bus not held for a PSRAM upload");
    size_t off = 0;
    while (off < sizeof(data)) {
        size_t n = sizeof(data) - off < 3000 ? sizeof(data) - off : 3000;
        off += rx(conn, data + off, n);
    }
    CHECK(strcmp(g_lines, "{\"ack\":9000}\n{\"ack\":18000}\n") == 0, "ack cadence: %s", g_lines);
    CHECK(memcmp(g_psram, data, sizeof(data)) == 0, "bytes not in PSRAM");
    CHECK(!g_bus_held && strcmp(g_reply, "ok:{\"total\":10000}") == 0, "completion: %s", g_reply);
    uint32_t base = 0, len = 0;
    CHECK(command_handler_psram_stage(&base, &len) && base == g_psram_base && len == 20000, "staged region");
    handle_replay(conn, "{\"cmd\":\"replay\",\"samples\":\"5000\"}");
    CHECK(g_played_psram == 5000 && g_owner == -1, "deep replay %s", g_reply);
}

/* Security review 2026-11 L20: a RAM `load` after a PSRAM upload left replay_in_psram set, so the
   next `replay` played the stale PSRAM trace instead of the one just loaded. */
static void test_load_after_psram_replays_ram(void) {
    const int conn = CH_CLOUD_TUNNEL_CONN;
    static uint8_t data[20000];
    arm(conn, "{\"cmd\":\"load_bin\",\"total\":20000,\"psram\":true}");
    size_t off = 0;
    while (off < sizeof(data)) off += rx(conn, data + off, sizeof(data) - off < 3000 ? sizeof(data) - off : 3000);
    CHECK(strcmp(g_reply, "ok:{\"total\":10000}") == 0, "psram upload: %s", g_reply);
    handle_load(conn, "{\"cmd\":\"load\",\"offset\":0,\"data\":\"AQIDBA\"}");   /* same holder */
    CHECK(strcmp(g_reply, "ok:{\"offset\":0,\"len\":4,\"total\":2}") == 0, "%s", g_reply);
    g_played_len = 0;
    g_played_psram = 0;
    handle_replay(conn, "{\"cmd\":\"replay\"}");
    CHECK(g_played_len == 4 && g_played_psram == 0, "replayed the old PSRAM trace: %s", g_reply);
}

static void test_stall_guard(void) {
    arm(1, "{\"cmd\":\"load_bin\",\"total\":4000}");
    static uint8_t data[4000];
    advance_ms(29000);
    dac_poll();
    CHECK(g_proto[1] == PROTO_LOAD, "timed out early");
    rx(1, data, 2000);                     /* under LOAD_BIN_REARM_BYTES: no re-arm */
    advance_ms(1001);
    dac_poll();
    CHECK(strcmp(g_reply, "err:load_bin timeout") == 0, "no timeout: %s", g_reply);
    CHECK(g_proto[1] == PROTO_JSON && g_owner == -1 && load_bin_owner() == -1, "stall not cleaned up");
    /* progress past LOAD_BIN_REARM_BYTES pushes the deadline out */
    static uint8_t big[20000];
    arm(CH_CLOUD_TUNNEL_CONN, "{\"cmd\":\"load_bin\",\"total\":20000,\"psram\":true}");
    advance_ms(25000);
    rx(CH_CLOUD_TUNNEL_CONN, big, 9000);
    advance_ms(25000);
    dac_poll();
    CHECK(g_proto[CH_CLOUD_TUNNEL_CONN] == PROTO_LOAD, "a progressing upload timed out");
    advance_ms(6000);
    dac_poll();
    CHECK(g_proto[CH_CLOUD_TUNNEL_CONN] == PROTO_JSON && !g_bus_held, "stall after progress not caught");
}

static void test_hold_release(void) {
    arm(2, "{\"cmd\":\"load_bin\",\"total\":4}");
    const uint8_t d[4] = { 1, 2, 3, 4 };
    rx(2, d, 4);
    advance_ms(119000);
    dac_poll();
    CHECK(g_owner == 2, "gate released early");
    advance_ms(2000);
    dac_poll();
    CHECK(g_owner == -1, "gate kept past LOADED_HOLD_MS");
    handle_replay(2, "{\"cmd\":\"replay\"}");
    CHECK(strcmp(g_reply, "err:nothing to replay") == 0, "a dropped RAM upload replayed: %s", g_reply);
}

static void test_load(void) {
    handle_load(0, "{\"cmd\":\"load\",\"offset\":4,\"data\":\"AQI\"}");
    CHECK(strcmp(g_reply, "err:load not started") == 0, "%s", g_reply);
    handle_load(0, "{\"cmd\":\"load\",\"offset\":0,\"data\":\"AQIDBA\"}");
    CHECK(strcmp(g_reply, "ok:{\"offset\":0,\"len\":4,\"total\":2}") == 0 && g_owner == 0, "%s", g_reply);
    handle_load(1, "{\"cmd\":\"load\",\"offset\":0,\"data\":\"AQIDBA\"}");
    CHECK(g_ecode == BP_E_POD_BUSY, "another conn took a held upload: %s", g_reply);
    handle_load(0, "{\"cmd\":\"load\",\"offset\":4,\"data\":\"BQYHCA\"}");
    CHECK(strcmp(g_reply, "ok:{\"offset\":4,\"len\":4,\"total\":4}") == 0, "%s", g_reply);
    handle_replay(0, "{\"cmd\":\"replay\"}");
    CHECK(g_played_len == 8 && g_owner == -1, "load + replay: %s", g_reply);
}

/* `load` stops at what a RAM replay can play (4096 bytes, the DAC BRAM): a longer upload is
   refused at the chunk that crosses it, not later at `replay`. */
static void test_load_cap(void) {
    char json[400];
    char b64[240];
    memset(b64, 'A', 200); b64[200] = '\0';           /* 200 chars = 150 bytes */
    size_t off = 0;
    for (; off + 150 <= 4096; off += 150) {
        snprintf(json, sizeof(json), "{\"cmd\":\"load\",\"offset\":%zu,\"data\":\"%s\"}", off, b64);
        handle_load(0, json);
        CHECK(strncmp(g_reply, "ok:", 3) == 0, "chunk at %zu: %s", off, g_reply);
    }
    /* off = 4050: 46 bytes still fit, 150 do not */
    snprintf(json, sizeof(json), "{\"cmd\":\"load\",\"offset\":%zu,\"data\":\"%s\"}", off, b64);
    handle_load(0, json);
    CHECK(strncmp(g_reply, "err:load: the trace would be longer than 4096 bytes", 51) == 0, "%s", g_reply);
    b64[60] = '\0';                                    /* 60 chars = 45 bytes: fits */
    snprintf(json, sizeof(json), "{\"cmd\":\"load\",\"offset\":%zu,\"data\":\"%s\"}", off, b64);
    handle_load(0, json);
    CHECK(strncmp(g_reply, "ok:{\"offset\":4050,\"len\":45,\"total\":2047}", 44) == 0, "%s", g_reply);
    handle_load(0, "{\"cmd\":\"load\",\"offset\":4097,\"data\":\"AA\"}");
    CHECK(strcmp(g_reply, "err:offset out of range") == 0, "%s", g_reply);
    handle_replay(0, "{\"cmd\":\"replay\"}");
    CHECK(g_played_len == 4094 && g_owner == -1, "the longest load did not replay: %s", g_reply);
}

static void test_teardown(void) {
    arm(CH_CLOUD_TUNNEL_CONN, "{\"cmd\":\"load_bin\",\"total\":100,\"psram\":true}");
    uint8_t d[10] = {0};
    rx(CH_CLOUD_TUNNEL_CONN, d, 10);
    heavy_release(CH_CLOUD_TUNNEL_CONN);   /* command_handler_conn_closed frees the gate */
    dac_conn_closed(CH_CLOUD_TUNNEL_CONN);
    CHECK(!g_bus_held && load_bin_owner() == -1, "abandoned upload left the bus held");
    /* the next upload starts clean */
    arm(0, "{\"cmd\":\"load_bin\",\"total\":2}");
    const uint8_t two[2] = { 9, 9 };
    CHECK(rx(0, two, 2) == 2 && strcmp(g_reply, "ok:{\"total\":1}") == 0, "next upload: %s", g_reply);
    heavy_release(0);
}

/* generate: volts or uA, routed, 16-bit; the old 0..255 form is refused. */
static void test_generate16(void) {
    g_gen16_calls = 0; g_route = -1;
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"freq_hz\":1000,\"path\":\"3v3\",\"amplitude_v\":1.48,\"offset_v\":1.65}");
    CHECK(strcmp(g_reply, "ok:null") == 0, "volts reply %s", g_reply);
    CHECK(g_gen16_calls == 1 && g_route == ANALOG_PATH_DAC_3V3 && g_gen_shape == WAVE16_SINE, "volts routed + played");
    CHECK(fabs(g_gen_mid - (double)dac_code16_for_volts(0, 1.65f)) <= 1.0, "mid %.1f", g_gen_mid);

    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"square\",\"freq_hz\":10,\"amplitude_ua\":4000,\"offset_ua\":12000,\"on_capture\":true}");
    CHECK(strcmp(g_reply, "ok:{\"cotrig\":false}") == 0, "uA reply %s", g_reply);
    CHECK(g_route == ANALOG_PATH_CURRENT_OUT && g_gen_shape == WAVE16_SQUARE, "uA routes the 4-20 mA output");

    g_gen16_calls = 0; g_route = -1;
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"path\":\"3v3\",\"amplitude_v\":1.0,\"offset_v\":3.0}");
    CHECK(strncmp(g_reply, "err:the peaks", 13) == 0 && g_gen16_calls == 0 && g_route == -1,
          "out of range refused before routing: %s", g_reply);
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"path\":\"ext\",\"amplitude_v\":1.0,\"offset_v\":1.0}");
    CHECK(strcmp(g_reply, "err:path must be 3v3|5v|12v|cal1 with amplitude_v") == 0, "%s", g_reply);
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"path\":\"3v3\",\"amplitude_v\":1.0}");
    CHECK(strcmp(g_reply, "err:offset_v is required with amplitude_v") == 0, "%s", g_reply);
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"triangle\",\"path\":\"3v3\",\"amplitude_v\":1.0,\"offset_v\":1.5}");
    CHECK(strcmp(g_reply, "err:unknown waveform") == 0, "%s", g_reply);

    /* path cal1: the 5 V stage into the ADC loopback, volts with the 5 V calibration. */
    g_gen16_calls = 0; g_route = -1;
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"freq_hz\":1000,\"path\":\"cal1\",\"amplitude_v\":0.5,\"offset_v\":2.5}");
    CHECK(strcmp(g_reply, "ok:null") == 0 && g_gen16_calls == 1 && g_route == ANALOG_PATH_CAL1, "cal1 %s route %d", g_reply, g_route);
    CHECK(fabs(g_gen_mid - (double)dac_code16_for_volts(1, 2.5f)) <= 1.0, "cal1 mid %.1f", g_gen_mid);

    /* route:false leaves the analog switching alone (a cal1 loopback). */
    g_route = -1;
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"path\":\"5v\",\"amplitude_v\":0.1,\"offset_v\":2.5,\"route\":false}");
    CHECK(strcmp(g_reply, "ok:null") == 0 && g_route == -1, "route:false %s route %d", g_reply, g_route);

    /* The 8-bit form (firmware up to 3.10.13) is gone. */
    g_gen16_calls = 0;
    handle_generate(0, "{\"cmd\":\"generate\",\"waveform\":\"sine\",\"freq_hz\":1000,\"amplitude\":100,\"offset\":128}");
    CHECK(strncmp(g_reply, "err:amplitude_v", 15) == 0 && g_gen16_calls == 0, "8-bit form refused: %s", g_reply);
}

/* dac_set: code16 is the 16-bit code and wins over value; value alone is the 8-bit form. */
static void test_dac_set(void) {
    g_held = -1;
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"code16\":40000}");
    CHECK(g_held == 40000 && !strcmp(g_reply, "ok:null"), "code16: held %ld, %s", g_held, g_reply);
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"code16\":51400,\"value\":200}");
    CHECK(g_held == 51400, "code16 with value: held %ld", g_held);
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"value\":128,\"divider\":240}");
    CHECK(g_held == 128 << 8, "value: held %ld", g_held);
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"value\":255}");
    CHECK(g_held == 65280, "value 255: held %ld", g_held);
    g_held = -1;
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"code16\":65536}");
    CHECK(g_held == -1 && strstr(g_reply, "err:code16 out of range"), "code16 65536: %s", g_reply);
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"code16\":-1}");
    CHECK(g_held == -1 && strstr(g_reply, "err:code16"), "code16 -1: %s", g_reply);
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"code16\":\"12x\"}");
    CHECK(g_held == -1 && strstr(g_reply, "err:code16"), "code16 12x: %s", g_reply);
    handle_dac_set(0, "{\"cmd\":\"dac_set\",\"value\":256}");
    CHECK(g_held == -1 && !strcmp(g_reply, "err:value out of range"), "value 256: %s", g_reply);
    handle_dac_set(0, "{\"cmd\":\"dac_set\"}");
    CHECK(g_held == -1 && strstr(g_reply, "err:missing code16"), "missing: %s", g_reply);
}

/* A loop started while another runs: that one stops before its input changes. */
/* A client's dac_stop ends its use of the outputs, except where the limits park and hold them. */
static void test_stop_ends_the_use(void) {
    g_outputs_done = 0;
    handle_dac_stop(1, "{}");
    CHECK(g_outputs_done == 1, "dac_stop: %d", g_outputs_done);
    g_lim.enabled = true;
    handle_dac_stop(1, "{}");
    CHECK(g_outputs_done == 1, "with limits: %d", g_outputs_done);
    g_lim.enabled = false;
}

static void test_loop_order(void) {
    static const char cmd[] = "{\"cmd\":\"dac_control_loop\",\"curve\":\"AAD_fw\",\"source\":\"fixed\",\"input\":5}";
    g_loop_seq[0] = 0;
    handle_dac_control_loop(1, cmd);
    CHECK(strcmp(g_loop_seq, "BSMA") == 0, "loop start order %s: %s", g_loop_seq, g_reply);
    g_loop_seq[0] = 0; g_reply[0] = 0; g_loop_begin_rc = -1;
    handle_dac_control_loop(1, cmd);
    CHECK(strcmp(g_loop_seq, "B") == 0 && g_reply[0], "the DAC did not stop, yet the loop went on: %s", g_loop_seq);
    g_loop_begin_rc = 0; 
}

int main(void) {
    cal_data_select(0);
    test_loop_order();
    test_generate16();
    test_dac_set();
    test_stop_ends_the_use();
    test_load_bin_refusals();
    test_load_bin_ram();
    test_load_bin_psram_tunnel();
    test_load_after_psram_replays_ram();
    test_stall_guard();
    test_hold_release();
    test_load();
    test_load_cap();
    test_teardown();
    if (fails) { printf("test_ch_dac: %d FAILED\n", fails); return 1; }
    printf("test_ch_dac: all passed\n");
    return 0;
}
