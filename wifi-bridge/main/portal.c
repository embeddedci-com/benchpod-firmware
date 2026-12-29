#include <errno.h>
#include <unistd.h>
#include <stdlib.h>
// Setup runs on an isolated, WPA2-protected AP: until the bridge has settings, or for five minutes when it
// has (mode.c). The LAN
// server has no configuration routes and never handles passwords.
#include <stdio.h>
#include <string.h>
#include "bridge.h"
#include "bridge_util.h"
#include "fwsig.h"
#include "uplink.h"
#include "management.h"
#include "mode.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_system.h"
#include "lwip/sockets.h"

static char nonce[33];
static bool failed;
static httpd_handle_t setup_server;
static volatile bool dns_stop;
static volatile uint16_t left_reason;  // why the last phone left, 0: none has
static volatile int left_link_s;       // how long Ethernet had a link then, -1: no link
static void last_phone(httpd_req_t *r);

// What the phone asked for by itself after it joined, for the setup page: an iPhone shows its sign-in sheet only
// after such a request, and the bridge has no log. The first ones count. Only the HTTP server's task uses the list.
static volatile uint32_t joined_ms;
static volatile uint8_t asked[3];  // DNS queries for captive.apple.com: A, AAAA, others (HTTPS)
static struct {
    uint16_t after_s;
    bool apple;
    char host[32], path[32];
} probes[6];
static unsigned n_probes;
static uint32_t probes_from;
static const char page[] =
    "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>BenchPod Bridge</title><style>body{background:#eff4f7;color:#12263c;font:16px/1.5 "
    "system-ui;margin:6vh auto;padding:20px;max-width:460px}"
    "main{background:white;border-radius:18px;padding:24px}h1{font-size:25px}small{color:#16635e;font-weight:"
    "bold}"
    "input,select,button{box-sizing:border-box;display:block;width:100%;padding:12px;border:1px solid "
    "#a8bbc7;border-radius:9px;margin:5px 0 16px;font:inherit}"
    "button{color:white;background:#006d65;border:none}p{font-size:15px}code{font-size:13px}</"
    "style><main><small>EmbeddedCI &nbsp; / &nbsp; BenchPod</small>";

static esp_err_t status(httpd_req_t *r)
{
    mat_t m;
    uplink_snapshot(&m);
    wifi_ap_record_t ap;
    char line[360];
    httpd_resp_sendstr_chunk(r, page);
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        snprintf(line, sizeof(line),
                 "<h1>Ethernet to Wi-Fi</h1>Wi-Fi %d dBm &middot; channel %u<br>Ethernet %s<p>Firmware %s<br>To "
                 "Wi-Fi %lu frames<br>To Ethernet %lu frames<br>Dropped or failed %lu</p><b>Recently seen "
                 "clients</b><br>",
                 ap.rssi, ap.primary, eth_link_up() ? "up" : "down", esp_app_get_description()->version,
                 (unsigned long)g_bridge.wifi_tx, (unsigned long)g_bridge.eth_tx,
                 (unsigned long)(g_bridge.drop_eth + g_bridge.wifi_tx_err + g_bridge.eth_tx_err));
        httpd_resp_sendstr_chunk(r, line);
        uint32_t now = esp_timer_get_time() / 1000000;
        for (int i = 0; i < MAT_CLIENTS; i++) {
            const mat_client_t *c = &m.clients[i];
            if (!c->ip[0] || now - c->seen > 3600)
                continue;
            snprintf(line, sizeof(line), "<code>%u.%u.%u.%u &middot; …%02X:%02X &middot; %lus ago</code><br>",
                     c->ip[0], c->ip[1], c->ip[2], c->ip[3], c->mac[4], c->mac[5],
                     (unsigned long)(now - c->seen));
            httpd_resp_sendstr_chunk(r, line);
        }
    }
    httpd_resp_sendstr_chunk(
        r, "<p>Hold PAIR for three seconds to change networks. This interrupts the uplink.</p></main>");
    return httpd_resp_sendstr_chunk(r, NULL);
}
static bool local(httpd_req_t *r)
{
    char host[40];
    return httpd_req_get_hdr_value_str(r, "Host", host, sizeof(host)) == ESP_OK &&
           (!strcmp(host, "192.168.4.1") || !strcmp(host, "192.168.4.1:80"));
}
// Scan once before serving the phone. Avoid interrupting the AP on each captive portal probe.
// Only the HTTP server task refreshes this list after startup.
static char networks[24][33];
static unsigned n_networks;
static bool scan_failed;

static void scan_networks(void)
{
    static bwp_ap_t aps[BWP_SCAN_MAX_APS];  // the HTTP server's task, or before it runs
    size_t count = 0;
    bwp_result_t err = wifi_scan(aps, BWP_SCAN_MAX_APS, &count);
    scan_failed = err != BWP_OK;
    if (!scan_failed) {
        n_networks = 0;
        for (size_t i = 0; i < count && n_networks < sizeof(networks) / sizeof(networks[0]); ++i)
            if (!strpbrk(aps[i].ssid, "\r\n"))
                strlcpy(networks[n_networks++], aps[i].ssid, sizeof(networks[0]));
    }
    ESP_LOGI("setup", "Wi-Fi scan %s, %u networks", scan_failed ? "failed" : "ok", n_networks);
}

static void network_option(httpd_req_t *r, const char *name)
{
    char escaped[32 * 6 + 1], option[2 * sizeof(escaped) + 40];
    bu_html_escape(name, escaped, sizeof(escaped));
    snprintf(option, sizeof(option), "<option value=\"%s\">%s</option>", escaped, escaped);
    httpd_resp_sendstr_chunk(r, option);
}

// What the settings below are for. The names are the ones the apps use.
static const char *mode_text(void)
{
    if (mode_current() == MODE_POD)
        return "<p><b>Mode: BenchPod.</b> This bridge belongs to a BenchPod and carries only its traffic.</p>";
    if (mode_current() == MODE_GENERIC || autopair_shared())
        return "<p><b>Mode: Generic.</b> Every device on the bridge&apos;s Ethernet port gets this network.</p>";
    return "<p><b>Mode: chosen by the cable.</b> A BenchPod that is connected directly gets the bridge for "
           "itself. Any other device, or a switch, gets a generic bridge.</p>";
}
// The phone is only the way in for a generic bridge: a pod's bridge has never taken updates here.
static bool has_firmware_update(void)
{
    uplink_config_t c;
    bool have = mode_current() == MODE_GENERIC && mode_wifi(&c);
    memset(&c, 0, sizeof(c));
    return have;
}

static void remember(httpd_req_t *r, bool apple)
{
    uint32_t joined = joined_ms;
    if (joined != probes_from)
        n_probes = 0;
    probes_from = joined;
    if (n_probes == sizeof(probes) / sizeof(probes[0]))
        return;
    uint32_t after = ((uint32_t)(esp_timer_get_time() / 1000) - joined) / 1000;
    probes[n_probes].after_s = after > UINT16_MAX ? UINT16_MAX : after;
    probes[n_probes].apple = apple;
    probes[n_probes].host[0] = 0;
    httpd_req_get_hdr_value_str(r, "Host", probes[n_probes].host, sizeof(probes[0].host));  // cut if too long
    strlcpy(probes[n_probes].path, r->uri, sizeof(probes[0].path));
    n_probes++;
}
// Any other address: a phone that checks for internet, or its sign-in sheet. Apple's check speaks HTTP/1.0, which
// has no chunks as the setup page uses, and may wait for the end of the connection. So it gets a short complete
// answer without a redirect, and the connection is closed. Anything but Apple's "Success" means a sign-in page.
static esp_err_t elsewhere(httpd_req_t *r)
{
    char agent[48] = "";
    httpd_req_get_hdr_value_str(r, "User-Agent", agent, sizeof(agent));  // cut if too long
    bool apple = strstr(agent, "CaptiveNetworkSupport") != NULL;
    remember(r, apple);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_set_hdr(r, "Connection", "close");
    if (!apple) {
        httpd_resp_set_status(r, "302 Found");
        httpd_resp_set_hdr(r, "Location", "http://192.168.4.1/");
    }
    esp_err_t err = httpd_resp_sendstr(r, "<!doctype html><title>BenchPod Bridge</title>"
                                          "<a href='http://192.168.4.1/'>Open http://192.168.4.1/</a>");
    httpd_sess_trigger_close(r->handle, httpd_req_to_sockfd(r));
    return err;
}

static esp_err_t form(httpd_req_t *r)
{
    if (!local(r))
        return elsewhere(r);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    char policy[220];
    snprintf(policy, sizeof(policy),
             "default-src 'none'; style-src 'unsafe-inline'; script-src 'nonce-%s'; connect-src 'self'; "
             "form-action 'self'; frame-ancestors 'none'",
             nonce);
    httpd_resp_set_hdr(r, "Content-Security-Policy", policy);
    httpd_resp_sendstr_chunk(r, page);
    httpd_resp_sendstr_chunk(r, "<h1>Connect your bridge</h1>");
    if (failed)
        httpd_resp_sendstr_chunk(
            r, "<p>Could not join that network. Check the password, signal and router DHCP.</p>");
    httpd_resp_sendstr_chunk(r, mode_text());
    if (mode_current() != MODE_POD)
        httpd_resp_sendstr_chunk(r, "<p>If using a switch, disconnect its other uplink first.</p>");
    httpd_resp_sendstr_chunk(r, "<form method=post action=/save><input type=hidden name=t value=");
    httpd_resp_sendstr_chunk(r, nonce);
    httpd_resp_sendstr_chunk(
        r, "><label>2.4 GHz "
           "network<select name=s><option value=''>Choose a network</option>");
    if (!strcmp(r->uri, "/rescan"))
        scan_networks();
    for (unsigned i = 0; i < n_networks; ++i)
        network_option(r, networks[i]);
    httpd_resp_sendstr_chunk(r, "</select></label>");
    if (scan_failed)
        httpd_resp_sendstr_chunk(r, "<p>Scan failed. Try again or type the network name below.</p>");
    else if (!n_networks)
        httpd_resp_sendstr_chunk(r, "<p>No visible 2.4 GHz networks found.</p>");
    httpd_resp_sendstr_chunk(
        r, "<a href=/rescan>Scan again</a><details><summary>Enter a network manually</summary>"
           "<label>Network name (overrides selection)<input name=other maxlength=32 autocomplete=off>"
           "</label></details><label>Wi-Fi password<input name=w type=password maxlength=63 "
           "autocomplete=new-password></label><button>Save and restart</button></form>");
    if (has_firmware_update()) {
        httpd_resp_sendstr_chunk(
            r, "<details><summary>Signed firmware update</summary><input type=file id=image "
               "accept=.bpu><button id=install>Install</button><p id=result></p></details><script nonce='");
        httpd_resp_sendstr_chunk(r, nonce);
        httpd_resp_sendstr_chunk(
            r,
            "'>document.getElementById('install').onclick=async function(){"
            "const "
            "f=document.getElementById('image').files[0],out=document.getElementById('result');if(!f)return;"
            "this.disabled=true;out.textContent='Checking update…';try{const res=await "
            "fetch('/"
            "update',{method:'POST',headers:{'X-Setup':document.querySelector('[name=t]').value},body:f});"
            "out.textContent=await res.text()}catch(e){out.textContent='Connection closed. Check the "
            "firmware version.'}this.disabled=false}</script>");
    }
    last_phone(r);
    httpd_resp_sendstr_chunk(r, "</main>");
    return httpd_resp_sendstr_chunk(r, NULL);
}

static void last_phone(httpd_req_t *r)
{
    char line[220];
    snprintf(line, sizeof(line), "<p><code>Firmware %s, free memory %lu, lowest %lu</code></p>",
             esp_app_get_description()->version, (unsigned long)esp_get_free_heap_size(),
             (unsigned long)esp_get_minimum_free_heap_size());
    httpd_resp_sendstr_chunk(r, line);
    snprintf(line, sizeof(line), "<p><code>Apple check: DNS %u A, %u AAAA, %u other</code></p>", asked[0], asked[1],
             asked[2]);
    httpd_resp_sendstr_chunk(r, line);
    for (unsigned i = 0; i < n_probes && probes_from == joined_ms; i++) {
        char host[80], path[80];
        bu_html_escape(probes[i].host, host, sizeof(host));
        bu_html_escape(probes[i].path, path, sizeof(path));
        snprintf(line, sizeof(line), "<code>%u s%s: %s%s</code><br>", probes[i].after_s,
                 probes[i].apple ? ", Apple check" : "", host, path);
        httpd_resp_sendstr_chunk(r, line);
    }
    if (!left_reason)
        return;
    snprintf(line, sizeof(line), "<p><code>Last phone left: reason %u, Ethernet link %d s</code></p>", left_reason,
             left_link_s);
    httpd_resp_sendstr_chunk(r, line);
}

static int hex(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}
static bool field(const char *body, const char *name, char *dst, size_t cap)
{
    char raw[200];
    if (httpd_query_key_value(body, name, raw, sizeof(raw)) != ESP_OK)
        return false;
    for (char *p = raw; *p; p++) {
        if (cap-- <= 1)
            return false;
        int v = (unsigned char)*p;
        if (v == '%') {
            if (hex(p[1]) < 0 || hex(p[2]) < 0)
                return false;
            v = 16 * hex(p[1]) + hex(p[2]);
            p += 2;
        } else if (v == '+')
            v = ' ';
        if (!v)
            return false;
        *dst++ = (char)v;
    }
    *dst = 0;
    return true;
}
static esp_err_t save(httpd_req_t *r)
{
    char body[512], token[33];
    if (!local(r) || r->content_len >= sizeof(body))
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Invalid request");
    size_t n = 0;
    while (n < r->content_len) {
        int got = httpd_req_recv(r, body + n, r->content_len - n);
        if (got <= 0)
            return ESP_FAIL;
        n += got;
    }
    body[n] = 0;
    if (!mode_setup_open() || !field(body, "t", token, sizeof(token)) || strcmp(token, nonce))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Reopen setup");
    uplink_config_t c = {0};
    bool manual = field(body, "other", c.ssid, sizeof(c.ssid)) && c.ssid[0];
    if ((!manual && !field(body, "s", c.ssid, sizeof(c.ssid))) || !c.ssid[0] ||
        !field(body, "w", c.pass, sizeof(c.pass)) || strlen(c.pass) < 8)
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST,
                                   "Enter a network (1-32 bytes) and WPA2/WPA3 password (8-63 bytes).");
    if (!mode_phone_save(&c))
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    httpd_resp_sendstr(r, "Restarting. Rejoin your normal Wi-Fi. If setup returns in a minute, reconnect to "
                          "check your settings.");
    vTaskDelay(pdMS_TO_TICKS(700));
    board_reboot();
    return ESP_OK;
}

// The upload is the existing 128-byte signed manifest followed by the image.
// Either the isolated setup handler or the mutually authenticated TLS server owns the upload.
static bool read_exact(httpd_req_t *r, uint8_t *p, size_t n)
{
    while (n) {
        int got = httpd_req_recv(r, (char *)p, n);
        if (got <= 0)
            return false;
        p += got;
        n -= got;
    }
    return true;
}
static esp_err_t update(httpd_req_t *r)
{
    char token[33];
    if (!local(r) || !has_firmware_update() ||
        httpd_req_get_hdr_value_str(r, "X-Setup", token, sizeof(token)) != ESP_OK || strcmp(token, nonce))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Configure Ethernet to Wi-Fi first");
    return bridge_upload(r);
}

esp_err_t bridge_upload(httpd_req_t *r)
{
    if (ota_pending_verify())
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Previous update still on trial");
    uint8_t sig[FWSIG_LEN], buf[BWP_OTA_CHUNK_MAX];
    const char *msg = NULL;
    if (r->content_len < sizeof(sig) + BU_IMG_DESC_END || !read_exact(r, sig, sizeof(sig)))
        goto fail;
    uint32_t size = r->content_len - sizeof(sig);
    if (ota_begin(size, sig, sizeof(sig), &msg) != BWP_OK)
        goto fail;
    for (uint32_t pos = 0; pos < size;) {
        size_t n = size - pos > sizeof(buf) ? sizeof(buf) : size - pos;
        if (!read_exact(r, buf, n))
            goto fail;
        if (ota_data(pos, buf, n, &pos, &msg) != BWP_OK)
            goto fail;
    }
    if (ota_end(&msg) != BWP_OK)
        goto fail;
    httpd_resp_sendstr(r, "Verified. Restarting on the saved network.");
    vTaskDelay(pdMS_TO_TICKS(700));
    board_reboot();
    return ESP_OK;
fail:
    ota_abort();
    return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Bridge image incomplete or verification failed");
}

static httpd_handle_t server(bool setup)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_open_sockets = setup ? 4 : 2;
    cfg.stack_size = 6144;
    cfg.lru_purge_enable = true;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    httpd_handle_t h;
    ESP_ERROR_CHECK(httpd_start(&h, &cfg));
    httpd_uri_t root = {.uri = setup ? "/*" : "/", .method = HTTP_GET, .handler = setup ? form : status};
    ESP_ERROR_CHECK(httpd_register_uri_handler(h, &root));
    if (setup) {
        httpd_uri_t post = {.uri = "/save", .method = HTTP_POST, .handler = save};
        ESP_ERROR_CHECK(httpd_register_uri_handler(h, &post));
        httpd_uri_t upload = {.uri = "/update", .method = HTTP_POST, .handler = update};
        ESP_ERROR_CHECK(httpd_register_uri_handler(h, &upload));
    }
    return h;
}
void portal_status_start(void) { (void)server(false); }

static void dns(void *arg)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr = {.sin_family = AF_INET, .sin_port = htons(53), .sin_addr.s_addr = INADDR_ANY};
    if (fd < 0 || bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        goto done;
    struct timeval wait = {.tv_sec = 1};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
    while (!dns_stop) {
        uint8_t q[528];
        socklen_t len = sizeof(addr);
        int n = recvfrom(fd, q, 512, 0, (struct sockaddr *)&addr, &len);
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            break;
        uint16_t type;
        size_t out = n > 0 ? bu_dns_answer(q, n, sizeof(q), &type) : 0;
        if (!out)
            continue;
        if (!strncasecmp((char *)q + 12, "\7captive\5apple\3com", 19))
            asked[type == 1 ? 0 : type == 28 ? 1 : 2]++;
        sendto(fd, q, out, 0, (struct sockaddr *)&addr, len);
    }
done:
    if (fd >= 0)
        close(fd);
    vTaskDelete(NULL);
}
// Phones leave a network without internet by themselves. Keep why and when, for the setup page: the
// bridge has no other place to say it.
static void phone_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    int64_t link = eth_link_since();
    int link_s = link ? (int)((esp_timer_get_time() - link) / 1000000) : -1;
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        asked[0] = asked[1] = asked[2] = 0;
        joined_ms = esp_timer_get_time() / 1000;
        ESP_LOGI("setup", "a phone joined, Ethernet link %d s", link_s);
    } else {
        left_reason = ((wifi_event_ap_stadisconnected_t *)data)->reason;
        left_link_s = link_s;
        ESP_LOGI("setup", "a phone left, reason %u, Ethernet link %d s", left_reason, link_s);
    }
}
int portal_phones(void)
{
    wifi_sta_list_t list = {0};
    return esp_wifi_ap_get_sta_list(&list) == ESP_OK ? list.num : -1;
}

// wifi_start has the station running, without a network. The scan comes first: it takes the radio off
// the setup network's channel.
void portal_start(bool retry)
{
    failed = retry;
    ESP_ERROR_CHECK(esp_netif_init());
    esp_netif_create_default_wifi_ap();
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STACONNECTED, phone_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STADISCONNECTED, phone_event, NULL));
    for (int i = 0; i < 4; i++)
        snprintf(nonce + i * 8, 9, "%08lx", (unsigned long)esp_random());
    // The station may still be starting.
    for (int i = 0; i < 10 && (scan_networks(), scan_failed); i++)
        vTaskDelay(pdMS_TO_TICKS(200));
    wifi_config_t cfg = {0};
    snprintf((char *)cfg.ap.ssid, sizeof(cfg.ap.ssid), "BenchPod-Setup-%.6s", mode_label() + 4);
    strlcpy((char *)cfg.ap.password, mode_label() + 10, sizeof(cfg.ap.password));
    cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    cfg.ap.max_connection = 1;
    cfg.ap.channel = 1;
    // Stopped meanwhile: the network must not appear with the driver's defaults, which are open.
    ESP_ERROR_CHECK(esp_wifi_stop());
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    setup_server = server(true);
    xTaskCreate(dns, "setup_dns", 3072, NULL, 4, NULL);
    ESP_LOGI("setup", "phone setup open, heap %lu", (unsigned long)esp_get_free_heap_size());
}

// The pod sent the settings: the station needs the radio. Not from the HTTP server's own task.
void portal_close(void)
{
    if (setup_server)
        httpd_stop(setup_server);
    setup_server = NULL;
    dns_stop = true;
    esp_wifi_set_mode(WIFI_MODE_STA);
}
