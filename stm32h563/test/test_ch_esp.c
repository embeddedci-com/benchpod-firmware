/*
 * test_ch_esp.c: host tests for the esp_flash status reply (src/command_handler_esp.c).
 *
 * A finished flash (the chip's MD5, result "ok") makes a payload of about 236 B. send_ok_str wraps
 * its payload in a 256-byte buffer and carries 231, so that status came back as BP0053 (reply too
 * large) on a flash that worked. The reply goes out with send_ok_large; the fakes below behave
 * like the real send_ok_str (refuse past 231 B) and send_ok_large (any length).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "command_handler_internal.h"
#include "bp_errors.h"
#include "esp_dut_flash.h"
#include "esp_rom_job.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static char g_reply[1024];
static int  g_too_large;
void (send_ok_str)(int c, const char *p) {
    (void)c;
    if (strlen(p) > SEND_OK_STR_PAYLOAD_MAX) { g_too_large++; snprintf(g_reply, sizeof(g_reply), "err:too large"); return; }
    snprintf(g_reply, sizeof(g_reply), "ok:%s", p);
}
void send_ok_large(int c, const char *p) { (void)c; snprintf(g_reply, sizeof(g_reply), "ok:%s", p); }
void send_error(int c, const char *m) { (void)c; snprintf(g_reply, sizeof(g_reply), "err:%s", m); }
void bp_error_send(int c, bp_errcode_t code, const bp_err_arg_t *a, size_t n) {
    (void)c; (void)a; (void)n;
    if (code == BP_E_REPLY_TOO_LARGE) g_too_large++;
    snprintf(g_reply, sizeof(g_reply), "err:code");
}
bool require_la_voltage(int c) { (void)c; return true; }
bool command_handler_acquire_adc(int c) { (void)c; return true; }
void command_handler_release_adc(int c) { (void)c; }
int  esp_dut_flash_start(const esp_dut_params_t *p, char *err, uint32_t cap) { (void)p; (void)err; (void)cap; return 0; }
static int g_aborts;
void esp_dut_flash_abort(void) { g_aborts++; }

static esp_dut_status_t g_st;
void esp_dut_flash_status(esp_dut_status_t *st) { *st = g_st; }

void handle_esp_flash(int conn_id, const char *json);

static void fill_finished(void) {
    memset(&g_st, 0, sizeof(g_st));
    g_st.have_result = true;
    g_st.phase = "done";
    g_st.chip = "ESP32-S3";
    g_st.done = g_st.total = 4294967295u;
    g_st.magic = 0xfffffffful;
    g_st.offset = g_st.len = g_st.baud = g_st.resends = g_st.ms = 4294967295u;
    g_st.result = ESP_ROM_OK;
    g_st.result_str = "ok";
    memcpy(g_st.md5, "0123456789abcdef0123456789abcdef", 33);
}

static void test_finished_status_is_not_too_large(void) {
    fill_finished();
    g_reply[0] = 0; g_too_large = 0;
    handle_esp_flash(0, "{\"cmd\":\"esp_flash\",\"op\":\"status\"}");
    CHECK(g_too_large == 0, "status of a finished flash came back as reply too large: %s", g_reply);
    CHECK(!strncmp(g_reply, "ok:{\"running\":false", 19), "reply: %s", g_reply);
    CHECK(strstr(g_reply, "\"md5\":\"0123456789abcdef0123456789abcdef\",\"result\":\"ok\"}"), "tail: %s", g_reply);
    CHECK(strlen(g_reply) - 3 > SEND_OK_STR_PAYLOAD_MAX, "payload %u B fits send_ok_str: the test no longer shows the bug",
          (unsigned)(strlen(g_reply) - 3));
}

static void test_other_states(void) {
    memset(&g_st, 0, sizeof(g_st));
    g_st.phase = "idle"; g_st.chip = "unknown";
    handle_esp_flash(0, "{\"op\":\"status\"}");
    CHECK(strstr(g_reply, "\"md5\":\"\",\"result\":null}"), "no result: %s", g_reply);
    fill_finished(); g_st.result = ESP_ROM_UNVERIFIED; g_st.md5[0] = 0;
    handle_esp_flash(0, "{\"op\":\"status\"}");
    CHECK(strstr(g_reply, "\"result\":\"unverified\"}"), "unverified: %s", g_reply);
    fill_finished(); g_st.running = true;
    handle_esp_flash(0, "{\"op\":\"abort\"}");
    CHECK(g_aborts == 1 && strstr(g_reply, "\"running\":true") && strstr(g_reply, "\"result\":null}"), "abort: %s", g_reply);
}

int main(void) {
    test_finished_status_is_not_too_large();
    test_other_states();
    if (fails) { printf("test_ch_esp: %d FAILED\n", fails); return 1; }
    printf("test_ch_esp: OK\n");
    return 0;
}
