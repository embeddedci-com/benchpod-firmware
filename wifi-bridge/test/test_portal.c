// Host test of the setup pages: the real main/portal.c, asked as a phone would. With a directory as its argument
// it also writes the pages there, to look at them in a browser.
#include <stdio.h>
#include <string.h>

#include "bridge.h"
#include "bridge_util.h"
#include "fwsig.h"
#include "management.h"
#include "mode.h"
#include "uplink.h"
#include "freertos/task.h"
#include "esp_event.h"

static int checks, failures;
#define CHECK(c) \
    do { \
        checks++; \
        if (!(c)) { \
            failures++; \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #c); \
        } \
    } while (0)

#ifdef __linux__  // glibc has it since 2.38
size_t strlcpy(char *d, const char *s, size_t n) { return (size_t)snprintf(d, n, "%s", s); }
#endif

// ---- the server
static httpd_uri_t uris[4];
static int n_uris;
static char out[40000], status[40], headers[1200];
static const char *host = "192.168.4.1", *agent = "Mozilla/5.0", *sent;
static bool finished, closed;
static int vanishes, sends;  // the phone is gone after so many chunks
esp_err_t httpd_start(httpd_handle_t *h, const httpd_config_t *c) { *h = uris; n_uris = 0; return ESP_OK; }
esp_err_t httpd_stop(httpd_handle_t h) { return ESP_OK; }
bool httpd_uri_match_wildcard(const char *a, const char *b, size_t n) { return true; }
esp_err_t httpd_register_uri_handler(httpd_handle_t h, const httpd_uri_t *u) { uris[n_uris++] = *u; return ESP_OK; }
esp_err_t httpd_resp_sendstr_chunk(httpd_req_t *r, const char *s)
{
    CHECK(!finished);
    if (vanishes && ++sends > vanishes)
        return ESP_FAIL;
    if (s && strlen(out) + strlen(s) < sizeof(out))
        strcat(out, s);
    finished = !s;
    return ESP_OK;
}
esp_err_t httpd_resp_sendstr(httpd_req_t *r, const char *s) { httpd_resp_sendstr_chunk(r, s); finished = true; return ESP_OK; }
esp_err_t httpd_resp_send_err(httpd_req_t *r, int code, const char *s) { snprintf(status, sizeof(status), "%d", code); return httpd_resp_sendstr(r, s); }
esp_err_t httpd_resp_set_status(httpd_req_t *r, const char *s) { snprintf(status, sizeof(status), "%s", s); return ESP_OK; }
esp_err_t httpd_resp_set_hdr(httpd_req_t *r, const char *k, const char *v)
{
    size_t n = strlen(headers);
    snprintf(headers + n, sizeof(headers) - n, "%s: %s\n", k, v);
    return ESP_OK;
}
esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *r, const char *k, char *v, size_t n)
{
    const char *s = !strcmp(k, "Host") ? host : !strcmp(k, "User-Agent") ? agent : NULL;
    if (!s)
        return ESP_FAIL;
    snprintf(v, n, "%s", s);
    return strlen(s) < n ? ESP_OK : ESP_FAIL;
}
int httpd_req_recv(httpd_req_t *r, char *b, size_t n) { memcpy(b, sent, n); sent += n; return (int)n; }
esp_err_t httpd_query_key_value(const char *q, const char *k, char *v, size_t n)
{
    size_t kl = strlen(k);
    for (; q && *q; q = strchr(q, '&') ? strchr(q, '&') + 1 : NULL)
        if (!strncmp(q, k, kl) && q[kl] == '=') {
            size_t l = strcspn(q + kl + 1, "&");
            if (l >= n)
                return ESP_FAIL;
            memcpy(v, q + kl + 1, l);
            v[l] = 0;
            return ESP_OK;
        }
    return ESP_FAIL;
}
esp_err_t httpd_sess_trigger_close(httpd_handle_t h, int fd) { closed = true; return ESP_OK; }

// ---- the rest of the bridge
bridge_t g_bridge;
static int64_t now_us = 5000000;
static uint8_t mode = MODE_POD;
static bool open_ = true, stores = true, shared, scan_ok = true, joined;
static int restarts;
static uplink_config_t saved;
static const char *names[] = {"Home network", "Caf\xc3\xa9 <b>\"&\"</b>", "two  spaces", "new"};
int64_t esp_timer_get_time(void) { return now_us; }
void vTaskDelay(unsigned t) { now_us += (int64_t)t * 1000; }
void vTaskDelete(void *t) {}
size_t esp_get_free_heap_size(void) { return 61234; }
uint32_t esp_get_minimum_free_heap_size(void) { return 40321; }
uint32_t esp_random(void) { return 0x1234abcd; }
const esp_app_desc_t *esp_app_get_description(void) { static const esp_app_desc_t d = {.version = "0.1.10"}; return &d; }
int xTaskCreate(void (*fn)(void *), const char *n, unsigned s, void *a, int p, void *h) { return pdPASS; }
static void (*phone)(void *, esp_event_base_t, int32_t, void *);
esp_err_t esp_event_handler_register(esp_event_base_t b, int id, void (*fn)(void *, esp_event_base_t, int32_t, void *), void *a) { phone = fn; return ESP_OK; }
esp_err_t esp_wifi_sta_get_ap_info(wifi_ap_record_t *a) { *a = (wifi_ap_record_t){-52, 6}; return joined ? ESP_OK : ESP_FAIL; }
esp_err_t esp_wifi_ap_get_sta_list(wifi_sta_list_t *l) { l->num = 1; return ESP_OK; }
esp_err_t esp_wifi_stop(void) { return ESP_OK; }
esp_err_t esp_wifi_start(void) { return ESP_OK; }
esp_err_t esp_wifi_set_mode(int m) { return ESP_OK; }
esp_err_t esp_wifi_set_config(int i, wifi_config_t *c) { CHECK(!strcmp((char *)c->ap.ssid, "BenchPod-Setup-abcdef") && c->ap.authmode == WIFI_AUTH_WPA2_PSK); return ESP_OK; }
esp_err_t esp_netif_init(void) { return ESP_OK; }
void *esp_netif_create_default_wifi_ap(void) { return NULL; }
bool eth_link_up(void) { return true; }
int64_t eth_link_since(void) { return 1000000; }
void board_reboot(void) { restarts++; }
bool ota_pending_verify(void) { return false; }
// The update as ota.c gets it: head, post-quantum part, image.
static struct { uint8_t head[FWSIG_LEN], tail[FWSIG_TAIL_LEN], img[3000]; size_t tail_len, size, len; int ended, aborted; bool on; } up;
void ota_abort(void) { up.aborted++; }
bwp_result_t ota_sig(uint32_t o, const uint8_t *d, size_t n, const char **m) { if (!up.on || o != up.tail_len) return BWP_E_BUSY; memcpy(up.tail + o, d, n); up.tail_len += n; return BWP_OK; }
bool fwsig_is_format2(const uint8_t *h, size_t n) { return h[4] == 2; }
bwp_result_t ota_begin(uint32_t s, const uint8_t *g, size_t n, const char **m) { if (!up.on) return BWP_E_BUSY; memcpy(up.head, g, n); up.size = s; return BWP_OK; }
bwp_result_t ota_data(uint32_t o, const uint8_t *d, size_t n, uint32_t *x, const char **m) { if (!up.on) return BWP_E_BUSY; memcpy(up.img + o, d, n); up.len = *x = o + n; return BWP_OK; }
bwp_result_t ota_end(const char **m) { up.ended++; return up.on ? BWP_OK : BWP_E_BUSY; }
void uplink_snapshot(mat_t *m) { memset(m, 0, sizeof(*m)); m->clients[0] = (mat_client_t){.ip = {192, 168, 1, 7}, .mac = {2, 0, 0, 0, 0xab, 0xcd}, .seen = 1}; }
bool autopair_shared(void) { return shared; }
static bool asked;
bool management_asked(void) { return asked; }
uint8_t mode_current(void) { return mode; }
bool mode_setup_open(void) { return open_; }
const char *mode_label(void) { return "BPS1abcdef0123456789abcdef0123"; }
bool mode_wifi(uplink_config_t *c) { memset(c, 0, sizeof(*c)); return true; }
bool mode_phone_save(const uplink_config_t *c) { saved = *c; return stores; }
bwp_result_t wifi_scan(bwp_ap_t *aps, size_t max, size_t *n)
{
    for (*n = 0; *n < 4; ++*n)
        snprintf(aps[*n].ssid, sizeof(aps[0].ssid), "%s", names[*n]);
    return scan_ok ? BWP_OK : BWP_E_BUSY;
}

// ---- the phone
static const char *dir;
static void ask(httpd_method_t method, const char *uri, const char *body)
{
    out[0] = headers[0] = 0;
    strcpy(status, "200 OK");
    finished = closed = false;
    sent = body;
    for (int i = 0; i < n_uris; i++)
        if (uris[i].method == method && (method == HTTP_GET || !strcmp(uris[i].uri, uri))) {
            uris[i].handler(&(httpd_req_t){7, uri, body ? strlen(body) : 0, uris});
            break;
        }
    CHECK(finished);
}
static void keep(const char *name)
{
    char path[300];
    CHECK(strstr(out, "name=viewport") && strstr(out, "<style>") && strstr(out, "</main>"));
    CHECK(strstr(headers, "default-src 'none'") && strstr(headers, "no-store"));
    CHECK(!strstr(out, "src=") && !strstr(out, "https:"));  // nothing from outside
    if (!dir)
        return;
    snprintf(path, sizeof(path), "%s/%s.html", dir, name);
    FILE *f = fopen(path, "w");
    if (f) {
        fputs(out, f);
        fclose(f);
    }
}
#define TOKEN "t=1234abcd1234abcd1234abcd1234abcd"
static void save(const char *fields)
{
    char body[600];
    snprintf(body, sizeof(body), TOKEN "%s", fields);
    memset(&saved, 0, sizeof(saved));
    restarts = 0;
    ask(HTTP_POST, "/save", body);
}

// bridge_upload: format 1 (128 + image) and format 2 (128 + the post-quantum part + image)
static void upload(int format, size_t img, size_t total)
{
    static uint8_t body[FWSIG_LEN + FWSIG_TAIL_LEN + 3000];
    for (size_t i = 0; i < sizeof(body); i++)
        body[i] = (uint8_t)(i * 7 + i / 251);
    body[4] = (uint8_t)format;
    memset(&up, 0, sizeof(up));
    up.on = true;
    restarts = 0;
    finished = closed = false;
    sent = (const char *)body;
    strcpy(status, "200 OK");
    bridge_upload(&(httpd_req_t){7, "/v1/update", total, uris});
    size_t tail = format == 2 ? FWSIG_TAIL_LEN : 0;
    if (img) {
        CHECK(restarts == 1 && up.ended == 1 && !up.aborted && up.size == img && up.len == img && up.tail_len == tail);
        CHECK(!memcmp(up.head, body, FWSIG_LEN) && !memcmp(up.tail, body + FWSIG_LEN, tail));
        CHECK(!memcmp(up.img, body + FWSIG_LEN + tail, img));
    } else {
        CHECK(!restarts && !up.ended && up.aborted == 1 && !strncmp(status, "400", 3));
    }
    up.on = false;
    restarts = 0;
}

int main(int argc, char **argv)
{
    dir = argc > 1 ? argv[1] : NULL;
    upload(1, 2500, FWSIG_LEN + 2500);
    upload(2, 2500, FWSIG_LEN + FWSIG_TAIL_LEN + 2500);
    upload(2, 0, FWSIG_LEN + 2500);                                  // no room for its second half
    upload(2, 0, FWSIG_LEN + FWSIG_TAIL_LEN + BU_IMG_DESC_END - 1);  // nor for an image
    portal_start(0, "");
    ask(HTTP_GET, "/", NULL);
    keep("first");
    CHECK(!strstr(out, "Could not join") && strstr(out, "BenchPod mode") && strstr(out, "Show password"));
    CHECK(strstr(out, "<option value=\"Caf\xc3\xa9 &lt;b&gt;&quot;&amp;&quot;&lt;/b&gt;\">") && !strstr(out, "<b>\"&"));
    CHECK(strstr(out, "value=\"two  spaces\"") && !strstr(out, "selected"));
    CHECK(strstr(out, "<details><summary>Details") < strstr(out, "Free memory"));
    CHECK(!strstr(out, "Signed firmware update"));  // not on a pod's bridge

    // What the phone asks for by itself: Apple's check gets one complete answer, everything else a redirect.
    phone(NULL, WIFI_EVENT, WIFI_EVENT_AP_STACONNECTED, NULL);
    now_us += 2000000;
    host = "captive.apple.com", agent = "CaptiveNetworkSupport-481.0.1 wispr";
    ask(HTTP_GET, "/hotspot-detect.html", NULL);
    CHECK(!strcmp(status, "200 OK") && !strstr(out, "Success") && closed && strstr(headers, "Connection: close"));
    agent = "Mozilla/5.0";
    ask(HTTP_GET, "/<x>", NULL);
    CHECK(!strcmp(status, "302 Found") && strstr(headers, "Location: http://192.168.4.1/") && closed);
    host = "192.168.4.1";
    ask(HTTP_GET, "/", NULL);
    CHECK(strstr(out, "2 s, Apple check: captive.apple.com/hotspot-detect.html") && strstr(out, "com/&lt;x&gt;"));

    // Saving
    save("&s=two++spaces&other=&w=pass%26word%25");
    keep("saved");
    CHECK(restarts == 1 && !strcmp(saved.ssid, "two  spaces") && !strcmp(saved.pass, "pass&word%"));
    CHECK(strstr(out, "Joining &quot;two  spaces&quot;") && strstr(out, "BenchPod-Setup-abcdef") && !strstr(out, "pass&"));
    save("&s=new&other=%3Cb%3Ehidden&w=password1");
    CHECK(restarts == 1 && !strcmp(saved.ssid, "<b>hidden") && strstr(out, "&lt;b&gt;hidden"));
    save("&s=&other=&w=password1");
    keep("no-network");
    CHECK(!restarts && !saved.ssid[0] && !strcmp(status, "400 Bad Request") && strstr(out, "network is missing"));
    save("&s=new&other=&w=short");
    CHECK(!restarts && !saved.ssid[0] && strstr(out, "8 to 63"));
    save("&s=new&other=&w=0123456789012345678901234567890123456789012345678901234567890123");  // 64
    CHECK(!restarts && !saved.ssid[0] && strstr(out, "8 to 63"));
    save("&s=012345678901234567890123456789012&other=&w=password1");  // 33
    CHECK(!restarts && !saved.ssid[0] && strstr(out, "network is missing"));
    stores = false;
    save("&s=new&other=&w=password1");
    CHECK(!restarts && !strcmp(status, "500 Internal Server Error"));
    stores = true;
    ask(HTTP_POST, "/save", "t=old&s=new&w=password1");
    CHECK(!strcmp(status, "403 Forbidden") && strstr(out, "out of date"));
    host = "example.com";
    save("&s=new&other=&w=password1");
    CHECK(!restarts && !saved.ssid[0]);
    host = "192.168.4.1";

    // After a failure: the network by name, chosen again, and what was wrong
    portal_start(SETUP_PASSWORD, "Home network");
    phone(NULL, WIFI_EVENT, WIFI_EVENT_AP_STADISCONNECTED, &(wifi_event_ap_stadisconnected_t){8});
    ask(HTTP_GET, "/", NULL);
    keep("wrong-password");
    CHECK(strstr(out, "Could not join &quot;Home network&quot;</b>Check the password and try again."));
    CHECK(strstr(out, "<option selected value=\"Home network\">") && strstr(out, "Last phone left: reason 8"));
    mode = MODE_GENERIC;
    portal_start(SETUP_NOT_FOUND, "Hidden <net>");
    ask(HTTP_GET, "/", NULL);
    keep("not-found");
    CHECK(strstr(out, "Hidden &lt;net&gt;&quot;</b>The network was not found, or") && !strstr(out, "Hidden <net>"));
    CHECK(strstr(out, "<details open><summary>Type") && strstr(out, "value=\"Hidden &lt;net&gt;\">"));
    CHECK(strstr(out, "Generic mode") && strstr(out, "Signed firmware update"));
    portal_start(SETUP_NO_ADDRESS, "new");
    ask(HTTP_GET, "/", NULL);
    CHECK(strstr(out, "gave the bridge no address"));
    mode = MODE_UNDECIDED;
    scan_ok = false;
    ask(HTTP_GET, "/rescan", NULL);
    CHECK(strstr(out, "The scan failed") && strstr(out, "automatic"));

    portal_status_start();
    joined = true;
    ask(HTTP_GET, "/", NULL);
    keep("status");
    CHECK(strstr(out, "192.168.1.7") && strstr(out, "Press PAIR briefly"));
    asked = true;
    ask(HTTP_GET, "/", NULL);
    CHECK(strstr(out, "A computer asks to pair") && !strstr(out, "to change the network"));

    portal_start(0, "");
    for (vanishes = 1; vanishes < 20; vanishes++) {  // sent once more at most, and the connection is closed
        out[0] = headers[0] = 0, finished = false, sends = 0;
        CHECK(uris[0].handler(&(httpd_req_t){7, "/", 0, uris}) == ESP_FAIL && sends == vanishes + 1);
    }
    printf("portal: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
