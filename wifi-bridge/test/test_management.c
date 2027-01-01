// Host test of the standalone management API (main/management.c) against fakes of ESP-IDF and of
// the modules it calls. It drives the handlers the server registers, as a TLS client would: who may
// reset the bridge, what a reset erases and in which order, and that it answers before it restarts.
#include <stdio.h>
#include <string.h>

#include "bridge.h"
#include "management.h"
#include "mode.h"
#include "uplink.h"

static int checks, failures;
#define CHECK(c) \
    do { \
        checks++; \
        if (!(c)) { \
            failures++; \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #c); \
        } \
    } while (0)

// ---- fakes
static char events[256];  // what happened, in order
static void event(const char *what) { strcat(strcat(events, what), " "); }
static const char *fail = "";  // the event that fails
static esp_err_t step(const char *what)
{
    if (!strcmp(what, fail))
        return ESP_FAIL;
    event(what);
    return ESP_OK;
}

static uint8_t blob[512];
static size_t blob_len;
static bool pending, trial;
static int64_t now_us = 1000000;
static httpd_uri_t uris[8];
static int n_uris;
static void (*on_session)(esp_https_server_user_cb_arg_t *);
static int status;
static char body[512];

void vTaskDelay(unsigned ticks) { (void)ticks; event("delay"); }
int64_t esp_timer_get_time(void) { return now_us; }
size_t esp_get_free_heap_size(void) { return 0; }
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h)
{
    (void)mode;
    *h = 1;
    return strcmp(ns, "lan_admin") ? ESP_FAIL : ESP_OK;
}
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *n)
{
    (void)h, (void)key;
    if (!blob_len)
        return ESP_ERR_NVS_NOT_FOUND;
    memcpy(out, blob, blob_len);
    *n = blob_len;
    return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t n)
{
    (void)h, (void)key;
    memcpy(blob, data, n);
    blob_len = n;
    return ESP_OK;
}
esp_err_t nvs_erase_all(nvs_handle_t h)
{
    (void)h;
    if (step("clients"))
        return ESP_FAIL;
    blob_len = 0;
    return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t h) { (void)h; return ESP_OK; }
const esp_app_desc_t *esp_app_get_description(void)
{
    static esp_app_desc_t d;
    memset(d.version, 'v', sizeof(d.version));  // the longest one: the JSON must still fit
    return &d;
}
static const esp_partition_t part = {"0123456789abcdef"};
const esp_partition_t *esp_ota_get_running_partition(void) { return &part; }
const esp_partition_t *esp_partition_find_first(int type, int subtype, const char *label)
{
    (void)type, (void)subtype, (void)label;
    return &part;
}
esp_err_t esp_partition_read(const esp_partition_t *p, size_t off, void *out, size_t n)
{
    (void)p, (void)off;
    memset(out, 0, n);
    memcpy(out, "TLS1\1\0\1\0\1\0", 10);
    return ESP_OK;
}
esp_err_t httpd_resp_send_err(httpd_req_t *r, int code, const char *msg)
{
    (void)r;
    status = code;
    snprintf(body, sizeof(body), "%s", msg);
    return ESP_OK;
}
esp_err_t httpd_resp_sendstr(httpd_req_t *r, const char *msg)
{
    httpd_resp_send_err(r, 200, msg);
    event("answer");
    return ESP_OK;
}
esp_err_t httpd_ssl_start(httpd_handle_t *h, httpd_ssl_config_t *cfg)
{
    *h = uris;
    on_session = cfg->user_cb;
    return ESP_OK;
}
void httpd_ssl_stop(httpd_handle_t h) { (void)h; }
esp_err_t httpd_register_uri_handler(httpd_handle_t h, const httpd_uri_t *u)
{
    (void)h;
    uris[n_uris++] = *u;
    return ESP_OK;
}
bool eth_link_up(void) { return false; }
bool ota_pending_verify(void) { return pending; }
bool mode_on_trial(void) { return trial; }
bool mode_erase(void) { return step("uplink") == ESP_OK; }
static uint8_t mode = MODE_GENERIC;
uint8_t mode_current(void) { return mode; }
bool mode_try_pod(void) { return step("try") == ESP_OK; }
bool mode_stay_generic(void) { return step("generic") == ESP_OK; }
bool control_paired(void) { return true; }
esp_err_t creds_clear(void) { return step("wifi"); }
esp_err_t pairkey_clear(void) { return step("pod"); }
void board_reboot(void) { event("restart"); }
esp_err_t bridge_upload(httpd_req_t *r) { return httpd_resp_sendstr(r, "uploaded"); }

// ---- a client: `cert` is its certificate, NULL for none
static void request_as(const char *cert, uint32_t flags, httpd_method_t method, const char *uri)
{
    mbedtls_x509_crt crt = {{(const uint8_t *)cert, cert ? strlen(cert) : 0}};
    esp_tls_t tls = {{cert ? &crt : NULL, flags}, 7};
    on_session(&(esp_https_server_user_cb_arg_t){HTTPD_SSL_USER_CB_SESS_CREATE, &tls});
    events[0] = body[0] = '\0';
    status = 404;
    for (int i = 0; i < n_uris; i++)
        if (!strcmp(uris[i].uri, uri) && uris[i].method == method)
            uris[i].handler(&(httpd_req_t){7});
}
static void post(const char *cert, const char *uri)
{
    request_as(cert, MBEDTLS_X509_BADCERT_NOT_TRUSTED, HTTP_POST, uri);
}
static void pair(const char *cert)
{
    post(cert, "/v1/pair");
    CHECK(!strcmp(body, "press"));
    CHECK(management_press(now_us / 1000));
    post(cert, "/v1/pair");
    CHECK(!strcmp(body, "paired"));
    CHECK(management_press(now_us / 1000 + 3000));     // pressed again, to be sure: still for this request
    CHECK(!management_press(now_us / 1000 + 10000));   // nobody is asking: phone setup
}

int main(void)
{
    CHECK(management_start());
    CHECK(!management_press(now_us / 1000) && !management_asked());
    // Asked for a minute and pressed just too late: not approved, and no phone setup either.
    post("late", "/v1/pair");
    CHECK(!strcmp(body, "press") && management_asked());
    now_us += 59500000;
    post("late", "/v1/pair");
    now_us += 1000000;
    CHECK(!management_asked() && management_press(now_us / 1000));
    post("late", "/v1/pair");
    CHECK(!strcmp(body, "press"));
    now_us += 70000000;
    CHECK(!management_press(now_us / 1000));

    // Only a paired computer: no certificate, an unknown one, or one with another defect.
    post(NULL, "/v1/reset");
    CHECK(status == 403 && !events[0]);
    post("alice", "/v1/reset");
    CHECK(status == 403 && !events[0]);
    pair("alice");
    post("mallory", "/v1/reset");
    CHECK(status == 403 && !events[0]);
    request_as("alice", MBEDTLS_X509_BADCERT_NOT_TRUSTED | MBEDTLS_X509_BADCERT_EXPIRED, HTTP_POST, "/v1/reset");
    CHECK(status == 403 && !events[0]);
    request_as("alice", MBEDTLS_X509_BADCERT_NOT_TRUSTED, HTTP_GET, "/v1/reset");
    CHECK(status == 404 && !events[0]);  // never on a GET

    // The status says that reset is there, and is complete JSON with the longest values.
    request_as("alice", MBEDTLS_X509_BADCERT_NOT_TRUSTED, HTTP_GET, "/v1/status");
    CHECK(status == 200 && strstr(body, "\"reset\":true,\"sig2\":true,\"mode\":\"generic\",\"undecided\":false,\"pod\":true}") && body[strlen(body) - 1] == '}');

    // Not while an update or new Wi-Fi settings are on trial.
    pending = true;
    post("alice", "/v1/reset");
    CHECK(status == 400 && !events[0]);
    pending = false;
    trial = true;
    post("alice", "/v1/reset");
    CHECK(status == 400 && !events[0]);
    trial = false;

    // The mode: only a paired computer, not during a trial, and the answer is out before the restart.
    post("mallory", "/v1/mode/pod");
    CHECK(status == 403 && !events[0]);
    post("mallory", "/v1/mode/generic");
    CHECK(status == 403 && !events[0]);
    trial = true;
    post("alice", "/v1/mode/pod");
    CHECK(status == 400 && !events[0]);
    trial = false;
    fail = "try";
    post("alice", "/v1/mode/pod");
    CHECK(status == 500 && !strstr(events, "restart"));
    fail = "";
    post("alice", "/v1/mode/pod");
    CHECK(status == 200 && !strcmp(events, "try answer delay restart "));
    post("alice", "/v1/mode/generic");
    CHECK(status == 200 && !strcmp(events, "generic answer "));

    // A storage error is reported, does not restart, and can be tried again.
    const char *steps[] = {"clients", "wifi", "pod", "uplink"};
    for (int i = 0; i < 4; i++) {
        fail = steps[i];
        post("alice", "/v1/reset");
        CHECK(status == 500 && !strstr(events, "restart") && !strstr(events, "uplink"));
    }
    fail = "";

    // Everything goes, the uplink last, and the answer is out before the restart.
    post("alice", "/v1/reset");
    CHECK(status == 200 && !strcmp(body, "reset"));
    CHECK(!strcmp(events, "clients wifi pod uplink answer delay restart "));
    CHECK(blob_len == 0);

    printf("management: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
