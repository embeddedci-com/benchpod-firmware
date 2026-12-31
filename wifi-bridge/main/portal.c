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

static char nonce[33], setup_ssid[33];
static uint8_t failed;      // SETUP_*: why the last settings did not work
static const char *lost;    // ... and their network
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
// One look for every page. Nothing from outside: a phone here has no internet. 17 px, because iOS zooms into
// smaller fields.
static const char head[] =
    "<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>BenchPod Bridge</title><style>*{box-sizing:border-box}"
    "body{background:#eff4f7;color:#12263c;font:17px/1.5 system-ui,sans-serif;margin:0 auto;padding:16px;"
    "max-width:480px}main{background:#fff;border-radius:16px;padding:20px}h1{font-size:26px;line-height:1.25;"
    "margin:4px 0 12px;overflow-wrap:anywhere}p{margin:0 0 16px}.brand{color:#16635e;font-weight:bold;font-size:15px}"
    "label,.label{display:block;font-weight:600;margin-top:16px}"
    "input,select{display:block;width:100%;min-height:50px;padding:10px 12px;border:1px solid #6f8796;"
    "border-radius:10px;margin-top:6px;font:inherit;color:inherit;background:#fff}"
    ".check{display:flex;align-items:center;min-height:48px;margin:0;font-weight:normal}"
    ".check input{width:26px;height:26px;min-height:0;margin:0 12px 0 0;accent-color:#006d65}"
    "button,.button{display:block;width:100%;min-height:54px;padding:13px;margin-top:20px;border:0;border-radius:10px;"
    "background:#006d65;color:#fff;font:600 18px/1.5 system-ui,sans-serif;text-align:center;text-decoration:none}"
    "button.second{background:#fff;color:#006d65;border:2px solid #006d65}"
    ".link,summary{display:block;padding:12px 0;color:#006d65;cursor:pointer}summary{display:list-item}"
    ".bad{background:#fdecea;border:2px solid #b3261e;border-radius:12px;padding:14px;margin:0 0 16px;color:#7a1610}"
    ".bad b{display:block;font-size:20px;line-height:1.3;overflow-wrap:anywhere}"
    ".missing{color:#b3261e;font-weight:600;margin:6px 0 0}.missing:empty{display:none}"
    ".wrong{border:2px solid #b3261e}.log{font:13px/1.5 ui-monospace,monospace;overflow-wrap:anywhere}"
    "</style><main><div class=brand>EmbeddedCI BenchPod</div>";

// The phone can vanish in the middle of a page. Then nothing more is sent: each try could block for seconds.
static bool gone;
static void put(httpd_req_t *r, const char *s)
{
    if (!gone)
        gone = httpd_resp_sendstr_chunk(r, s) != ESP_OK;
}
static void put_text(httpd_req_t *r, const char *text)
{
    char escaped[32 * 6 + 1];
    bu_html_escape(text, escaped, sizeof(escaped));
    put(r, escaped);
}
static void begin(httpd_req_t *r)
{
    static char policy[220];  // the server keeps a pointer to it
    gone = false;
    snprintf(policy, sizeof(policy),
             "default-src 'none'; style-src 'unsafe-inline'; script-src 'nonce-%s'; connect-src 'self'; "
             "form-action 'self'; frame-ancestors 'none'",
             nonce);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_set_hdr(r, "Content-Security-Policy", policy);
    put(r, head);
}
static esp_err_t end(httpd_req_t *r)
{
    put(r, "</main>");
    return gone ? ESP_FAIL : httpd_resp_sendstr_chunk(r, NULL);
}
static esp_err_t refuse(httpd_req_t *r, const char *code, const char *title, const char *text)
{
    httpd_resp_set_status(r, code);
    begin(r);
    put(r, "<h1>Not saved</h1><div class=bad role=alert><b>");
    put(r, title);
    put(r, "</b>");
    put(r, text);
    put(r, "</div><a class=button href=/>Back to setup</a>");
    return end(r);
}

static esp_err_t status(httpd_req_t *r)
{
    mat_t m;
    uplink_snapshot(&m);
    wifi_ap_record_t ap;
    char line[360];
    begin(r);
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        snprintf(line, sizeof(line),
                 "<h1>Ethernet to Wi-Fi</h1><p>Wi-Fi %d dBm &middot; channel %u<br>Ethernet %s</p><p>Firmware %s<br>To "
                 "Wi-Fi %lu frames<br>To Ethernet %lu frames<br>Dropped or failed %lu</p><b>Recently seen "
                 "clients</b><br>",
                 ap.rssi, ap.primary, eth_link_up() ? "up" : "down", esp_app_get_description()->version,
                 (unsigned long)g_bridge.wifi_tx, (unsigned long)g_bridge.eth_tx,
                 (unsigned long)(g_bridge.drop_eth + g_bridge.wifi_tx_err + g_bridge.eth_tx_err));
        put(r, line);
        uint32_t now = esp_timer_get_time() / 1000000;
        for (int i = 0; i < MAT_CLIENTS; i++) {
            const mat_client_t *c = &m.clients[i];
            if (!c->ip[0] || now - c->seen > 3600)
                continue;
            snprintf(line, sizeof(line), "<code class=log>%u.%u.%u.%u &middot; …%02X:%02X &middot; %lus ago</code><br>",
                     c->ip[0], c->ip[1], c->ip[2], c->ip[3], c->mac[4], c->mac[5],
                     (unsigned long)(now - c->seen));
            put(r, line);
        }
    }
    put(r, management_asked()
               ? "<div class=bad style=margin-top:16px><b>A computer asks to pair with this bridge</b>A short press of "
                 "PAIR allows it to manage the bridge. Do not press if it is not yours.</div>"
               : "<p style=margin-top:16px>Press PAIR briefly to change the network. The bridge leaves this one "
                 "meanwhile.</p>");
    return end(r);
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

static void network_option(httpd_req_t *r, const char *name, bool selected)
{
    // With a value: a browser would take double spaces out of the text.
    put(r, selected ? "<option selected value=\"" : "<option value=\"");
    put_text(r, name);
    put(r, "\">");
    put_text(r, name);
    put(r, "</option>");
}

// What the settings below are for. The names are the ones the apps use.
static const char *mode_text(void)
{
    if (mode_current() == MODE_POD)
        return "<p><b>BenchPod mode:</b> only for the paired BenchPod.</p>";
    if (mode_current() == MODE_GENERIC || autopair_shared())
        return "<p><b>Generic mode:</b> for every device on the Ethernet port. On a switch, first unplug its other "
               "uplink.</p>";
    return "<p><b>Mode:</b> automatic, by what is on the Ethernet port. On a switch, first unplug its other uplink.</p>";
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
    if (!strcmp(r->uri, "/rescan"))
        scan_networks();
    begin(r);
    put(r, "<h1>Connect your bridge</h1>");
    if (failed) {
        put(r, "<div class=bad role=alert><b>Could not join &quot;");
        put_text(r, lost);
        put(r, "&quot;</b>");
        put(r, failed == SETUP_NOT_FOUND
                   ? "The network was not found, or it does not use WPA2 or WPA3. Check its name, that it is a 2.4 GHz "
                     "network, and that it is in range."
               : failed == SETUP_NO_ADDRESS
                   ? "The password was right, but the router gave the bridge no address. Check DHCP on the router."
               : failed == SETUP_PASSWORD ? "Check the password and try again."
                                          : "Check the password and the signal, and try again.");
        put(r, "</div>");
    }
    put(r, mode_text());
    put(r, "<form id=f method=post action=/save novalidate><input type=hidden name=t value=");
    put(r, nonce);
    put(r, "><label for=s>Wi-Fi network (2.4 GHz)</label><select id=s name=s><option value=''>Choose a network</option>");
    bool listed = false;
    for (unsigned i = 0; i < n_networks; ++i) {
        bool again = failed && !strcmp(networks[i], lost);
        listed |= again;
        network_option(r, networks[i], again);
    }
    put(r, "</select>");
    if (scan_failed)
        put(r, "<p class=missing>The scan failed. Scan again, or type the name.</p>");
    else if (!n_networks)
        put(r, "<p class=missing>No 2.4 GHz networks found. Scan again, or type the name.</p>");
    put(r, "<p id=sm class=missing role=alert></p><a class=link href=/rescan>Scan again</a>");
    bool typed = failed && !listed;
    put(r, typed ? "<details open>" : "<details>");
    put(r, "<summary>Type the network name</summary><label for=o>Network name</label><input id=o name=other maxlength=32 "
           "autocomplete=off autocorrect=off autocapitalize=none spellcheck=false value=\"");
    if (typed)
        put_text(r, lost);
    put(r, "\"></details><label for=w>Wi-Fi password</label><input id=w name=w type=password maxlength=63 "
           "autocomplete=off autocorrect=off autocapitalize=none spellcheck=false>"
           "<p id=wm class=missing role=alert></p>"
           "<label class=check><input id=v type=checkbox>Show password</label>"
           "<button>Connect</button></form><script nonce='");
    put(r, nonce);
    // The same limits as in save(), in bytes. iOS types curly quotes in a plain text field: no password has those.
    put(r, "'>{const $=i=>document.getElementById(i),s=$('s'),o=$('o'),w=$('w'),size=t=>new TextEncoder().encode(t).length,"
           "say=(e,m,t)=>{$(m).textContent=t;e.classList.toggle('wrong',!!t);return !t};"
           "$('v').checked=false;$('v').onchange=e=>{w.type=e.target.checked?'text':'password'};"
           "s.onchange=()=>{if(s.value)o.value='';say(s,'sm','')};o.oninput=()=>{if(o.value)s.value='';say(s,'sm','')};"
           "w.oninput=()=>say(w,'wm','');"
           "$('f').onsubmit=e=>{w.value=w.value.replace(/[\u2018\u2019]/g,\"'\").replace(/[\u201c\u201d]/g,'\"');"
           "const n=size(w.value),"
           "a=say(s,'sm',!s.value&&!o.value?'Choose a network, or type its name.':size(o.value)>32?"
           "'The network name is too long.':''),"
           "b=say(w,'wm',!n?'Enter the Wi-Fi password. Networks without one are not supported.':n<8?"
           "'Too short: a Wi-Fi password has at least 8 characters.':n>63?"
           "'Too long: a Wi-Fi password has at most 63 characters.':'');"
           "if(!a||!b){e.preventDefault();(a?w:s).focus()}}}</script>");
    if (has_firmware_update()) {
        put(r, "<details><summary>Signed firmware update</summary><input type=file id=image "
               "accept=.bpu><button class=second id=install>Install</button><p id=result></p></details><script nonce='");
        put(r, nonce);
        put(r, "'>document.getElementById('install').onclick=async function(){"
               "const "
               "f=document.getElementById('image').files[0],out=document.getElementById('result');if(!f)return;"
               "this.disabled=true;out.textContent='Checking update…';try{const res=await "
               "fetch('/"
               "update',{method:'POST',headers:{'X-Setup':document.querySelector('[name=t]').value},body:f});"
               "out.textContent=await res.text()}catch(e){out.textContent='Connection closed. Check the "
               "firmware version.'}this.disabled=false}</script>");
    }
    put(r, "<details><summary>Details</summary><div class=log>");
    last_phone(r);
    put(r, "</div></details>");
    return end(r);
}

static void last_phone(httpd_req_t *r)
{
    char line[220];
    snprintf(line, sizeof(line), "Firmware %s<br>Free memory %lu, lowest %lu<br>",
             esp_app_get_description()->version, (unsigned long)esp_get_free_heap_size(),
             (unsigned long)esp_get_minimum_free_heap_size());
    put(r, line);
    snprintf(line, sizeof(line), "Apple check: DNS %u A, %u AAAA, %u other<br>", asked[0], asked[1],
             asked[2]);
    put(r, line);
    for (unsigned i = 0; i < n_probes && probes_from == joined_ms; i++) {
        char host[80], path[80];
        bu_html_escape(probes[i].host, host, sizeof(host));
        bu_html_escape(probes[i].path, path, sizeof(path));
        snprintf(line, sizeof(line), "%u s%s: %s%s<br>", probes[i].after_s,
                 probes[i].apple ? ", Apple check" : "", host, path);
        put(r, line);
    }
    if (!left_reason)
        return;
    snprintf(line, sizeof(line), "Last phone left: reason %u, Ethernet link %d s<br>", left_reason,
             left_link_s);
    put(r, line);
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
        return refuse(r, HTTPD_400, "The form could not be read.", "Open setup again.");
    size_t n = 0;
    while (n < r->content_len) {
        int got = httpd_req_recv(r, body + n, r->content_len - n);
        if (got <= 0)
            return ESP_FAIL;
        n += got;
    }
    body[n] = 0;
    if (!mode_setup_open() || !field(body, "t", token, sizeof(token)) || strcmp(token, nonce))
        return refuse(r, "403 Forbidden", "This page is out of date.", "The bridge has restarted since. Open setup again.");
    uplink_config_t c = {0};
    bool manual = field(body, "other", c.ssid, sizeof(c.ssid)) && c.ssid[0];
    if ((!manual && !field(body, "s", c.ssid, sizeof(c.ssid))) || !c.ssid[0])
        return refuse(r, HTTPD_400, "The network is missing.", "Choose one, or type its name (at most 32 characters).");
    if (!field(body, "w", c.pass, sizeof(c.pass)) || strlen(c.pass) < 8 || strlen(c.pass) > 63)
        return refuse(r, HTTPD_400, "The password does not fit.", "A Wi-Fi password has 8 to 63 characters.");
    if (!mode_phone_save(&c))
        return refuse(r, HTTPD_500, "The bridge could not store the settings.", "Try again in a moment.");
    begin(r);
    put(r, "<h1>Joining &quot;");
    put_text(r, c.ssid);
    put(r, "&quot;</h1><p>The bridge restarts and joins this network now. Your phone goes back to its own Wi-Fi.</p>"
           "<p><b>If it does not work:</b> after about a minute the network <b>");
    put_text(r, setup_ssid);
    put(r, "</b> shows up again. Connect to it once more and open http://192.168.4.1. The page then says what went wrong.</p>");
    end(r);
    memset(&c, 0, sizeof(c));
    memset(body, 0, sizeof(body));
    vTaskDelay(pdMS_TO_TICKS(1500));  // the phone has to draw the page before its network goes away
    board_reboot();
    return ESP_OK;
}

// The upload is the signed manifest (.sig2, 3,100 bytes; .sig, 128 bytes, on development builds)
// followed by the image.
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
    if (fwsig_is_format2(sig, sizeof(sig))) {
        if (size < FWSIG_TAIL_LEN + BU_IMG_DESC_END)
            goto fail;
        size -= FWSIG_TAIL_LEN;
        for (uint32_t pos = 0; pos < FWSIG_TAIL_LEN;) {
            size_t n = FWSIG_TAIL_LEN - pos > sizeof(buf) ? sizeof(buf) : FWSIG_TAIL_LEN - pos;
            if (!read_exact(r, buf, n) || ota_sig(pos, buf, n, &msg) != BWP_OK)
                goto fail;
            pos += n;
        }
    }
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
void portal_start(uint8_t why, const char *ssid)
{
    failed = why;
    lost = ssid;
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
    snprintf(setup_ssid, sizeof(setup_ssid), "BenchPod-Setup-%.6s", mode_label() + 4);
    strlcpy((char *)cfg.ap.ssid, setup_ssid, sizeof(cfg.ap.ssid));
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
