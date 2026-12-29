#include <unistd.h>
#include <stdlib.h>
// Setup runs on an isolated, WPA2-protected AP for five minutes. The LAN
// server has no configuration routes and never handles passwords.
#include <stdio.h>
#include <string.h>
#include "bridge.h"
#include "bridge_util.h"
#include "fwsig.h"
#include "uplink.h"
#include "management.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_app_desc.h"
#include "lwip/sockets.h"

static char nonce[33];
static bool failed;
static int64_t deadline;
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
    wifi_scan_config_t cfg = {.scan_type = WIFI_SCAN_TYPE_ACTIVE};
    uint16_t count = sizeof(networks) / sizeof(networks[0]);
    wifi_ap_record_t *aps = calloc(count, sizeof(*aps));
    esp_err_t err = aps ? esp_wifi_scan_start(&cfg, true) : ESP_ERR_NO_MEM;
    if (err == ESP_OK) {
        err = esp_wifi_scan_get_ap_records(&count, aps);
        esp_wifi_clear_ap_list();
    }
    scan_failed = err != ESP_OK;
    if (!scan_failed) {
        n_networks = 0;
        for (unsigned i = 0; i < count; ++i) {
            // Bound string operations even for a full 32-byte SSID.
            char name[sizeof(networks[0])] = {0};
            _Static_assert(sizeof(aps[i].ssid) >= sizeof(name) - 1, "scan record SSID capacity");
            memcpy(name, aps[i].ssid, sizeof(name) - 1);
            if (!*name || strpbrk(name, "\r\n"))
                continue;
            unsigned j = 0;
            while (j < n_networks && strcmp(networks[j], name))
                ++j;
            if (j == n_networks)
                strlcpy(networks[n_networks++], name, sizeof(networks[0]));
        }
    }
    free(aps);
    ESP_LOGI("setup", "Wi-Fi scan %s, %u distinct SSIDs", esp_err_to_name(err), n_networks);
}

static void network_option(httpd_req_t *r, const char *name)
{
    // The same escaped text is safe in a double-quoted value and the visible label.
    char escaped[32 * 6 + 1], option[2 * sizeof(escaped) + 40];
    char *out = escaped;
    for (; *name; ++name) {
        const char *entity = NULL;
        switch (*name) {
        case '&': entity = "&amp;"; break;
        case '<': entity = "&lt;"; break;
        case '>': entity = "&gt;"; break;
        case '"': entity = "&quot;"; break;
        }
        if (entity) {
            memcpy(out, entity, strlen(entity));
            out += strlen(entity);
        } else {
            *out++ = *name;
        }
    }
    *out = 0;
    snprintf(option, sizeof(option), "<option value=\"%s\">%s</option>", escaped, escaped);
    httpd_resp_sendstr_chunk(r, option);
}

static esp_err_t form(httpd_req_t *r)
{
    if (!local(r)) {
        httpd_resp_set_status(r, "302 Found");
        httpd_resp_set_hdr(r, "Location", "http://192.168.4.1/");
        return httpd_resp_sendstr(r, "Open http://192.168.4.1/");
    }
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
            r, "<p>Could not get a network address. Check the password, signal and router DHCP.</p>");
    httpd_resp_sendstr_chunk(r, "<p>Connect one Ethernet device directly or several through a switch. "
                                "If using a switch, disconnect its other uplink first.</p><form method=post action=/save><input type=hidden name=t value=");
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
    if (uplink_can_update()) {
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
    httpd_resp_sendstr_chunk(r, "</main>");
    return httpd_resp_sendstr_chunk(r, NULL);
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
    if (esp_timer_get_time() >= deadline || !field(body, "t", token, sizeof(token)) || strcmp(token, nonce))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Reopen setup");
    uplink_config_t c = {0};
    bool manual = field(body, "other", c.ssid, sizeof(c.ssid)) && c.ssid[0];
    if ((!manual && !field(body, "s", c.ssid, sizeof(c.ssid))) || !c.ssid[0] ||
        !field(body, "w", c.pass, sizeof(c.pass)) || strlen(c.pass) < 8)
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST,
                                   "Enter a network (1-32 bytes) and WPA2/WPA3 password (8-63 bytes).");
    if (!uplink_save(&c))
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    setup_pod_submitted();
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
    if (!local(r) || esp_timer_get_time() >= deadline || !uplink_can_update() ||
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

static void server(bool setup)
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
}
void portal_status_start(void) { server(false); }

// Only answer a single uncompressed IN A question. Other query types
// get an empty answer so phone connectivity probes can fall back to IPv4.
static void dns(void *arg)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr = {.sin_family = AF_INET, .sin_port = htons(53), .sin_addr.s_addr = INADDR_ANY};
    if (fd < 0 || bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        goto done;
    for (;;) {
        uint8_t q[528];
        socklen_t len = sizeof(addr);
        int n = recvfrom(fd, q, 512, 0, (struct sockaddr *)&addr, &len);
        if (n < 0)
            break;
        if (n < 17 || (q[2] & 0xf8) || q[4] || q[5] != 1)
            continue;
        int i = 12;
        while (i < n && q[i] && q[i] <= 63)
            i += q[i] + 1;
        if (i + 5 > n || q[i] || q[i + 3] || q[i + 4] != 1)
            continue;
        q[2] = 0x81;
        q[3] = 0x80;
        memset(q + 6, 0, 6);
        n = i + 5;
        if (q[i + 1] == 0 && q[i + 2] == 1) {
            q[7] = 1;
            const uint8_t ans[] = {0xc0, 12, 0, 1, 0, 1, 0, 0, 0, 0, 0, 4, 192, 168, 4, 1};
            memcpy(q + n, ans, sizeof(ans));
            n += sizeof(ans);
        }
        sendto(fd, q, n, 0, (struct sockaddr *)&addr, len);
    }
done:
    if (fd >= 0)
        close(fd);
    vTaskDelete(NULL);
}
// A configured bridge goes back to its uplink after the five minutes.
static void timeout(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(300000));
    while (ota_active())
        vTaskDelay(pdMS_TO_TICKS(1000));
    board_reboot();
}
// An unconfigured one looks for a pod all along, also after setup has closed.
static void watch_for_pod(void *arg)
{
    for (;;) {
        setup_pod_poll(esp_timer_get_time());
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}
void portal_start(const char *secret, const char *suffix, bool retry)
{
    failed = retry;
    esp_netif_create_default_wifi_ap();
    wifi_config_t cfg = {0};
    snprintf((char *)cfg.ap.ssid, sizeof(cfg.ap.ssid), "BenchPod-Setup-%.6s", suffix);
    strlcpy((char *)cfg.ap.password, secret, sizeof(cfg.ap.password));
    cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    cfg.ap.max_connection = 1;
    cfg.ap.channel = 1;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    for (int i = 0; i < 4; i++)
        snprintf(nonce + i * 8, 9, "%08lx", (unsigned long)esp_random());
    scan_networks();
    deadline = esp_timer_get_time() + 300000000LL;
    server(true);
    xTaskCreate(dns, "setup_dns", 3072, NULL, 4, NULL);
    if (uplink_can_update()) {
        xTaskCreate(timeout, "setup_timeout", 3072, NULL, 4, NULL);
    } else {
        setup_pod_start(retry, deadline);
        xTaskCreate(watch_for_pod, "setup_pod", 4096, NULL, 4, NULL);
    }
}
