#include <stdio.h>
#include "esp_timer.h"
#include "hmac_sha256.h"
#include "mbedtls/ssl.h"
#include "nvs.h"
#include <string.h>
#include "bridge.h"
#include "management.h"
#include "mode.h"
#include "uplink.h"
#include "esp_app_desc.h"
#include "esp_https_server.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/task.h"

static const char *TAG = "management";

// The server uses one connection. The ESP-TLS callback runs in the same task
// as the handlers. Bind the verified proof of key possession to this socket.
#define MAX_CLIENTS 4
typedef struct {
    uint8_t pins[MAX_CLIENTS][32];
    uint8_t factory_revoked;
} clients_t;
static clients_t clients;
static nvs_handle_t db;
static int peer_fd = -1;
static uint8_t peer[32], candidate[32];
static bool factory_client;
static portMUX_TYPE pair_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t expires;
static int64_t last_asked;  // when a computer last asked, in ms
static bool pressed;

static void session(esp_https_server_user_cb_arg_t *event)
{
    peer_fd = -1;
    if (event->user_cb_state != HTTPD_SSL_USER_CB_SESS_CREATE)
        return;
    mbedtls_ssl_context *ssl = esp_tls_get_ssl_context(event->tls);
    const mbedtls_x509_crt *crt = ssl ? mbedtls_ssl_get_peer_cert(ssl) : NULL;
    if (!crt)
        return;
    // A self-signed client is allowed to request pairing. No other certificate
    // errors (revocation, expiry, bad key usage, etc.) are accepted.
    uint32_t flags = mbedtls_ssl_get_verify_result(ssl);
    if (flags & ~MBEDTLS_X509_BADCERT_NOT_TRUSTED)
        return;
    sha256_ctx_t h;
    sha256_init(&h);
    sha256_update(&h, crt->raw.p, crt->raw.len);
    sha256_final(&h, peer);
    factory_client = !flags;
    int fd;
    if (esp_tls_get_conn_sockfd(event->tls, &fd) == ESP_OK)
        peer_fd = fd;
}

static bool identified(httpd_req_t *r)
{
    return peer_fd >= 0 && peer_fd == httpd_req_to_sockfd(r);
}

static int pin_index(const uint8_t hash[32])
{
    for (int i = 0; i < MAX_CLIENTS; i++)
        if (ct_memcmp(clients.pins[i], hash, 32) == 0)
            return i;
    return -1;
}

static bool allowed(httpd_req_t *r)
{
    return identified(r) && ((factory_client && !clients.factory_revoked) || pin_index(peer) >= 0);
}

static bool save_clients(const clients_t *next)
{
    if (nvs_set_blob(db, "clients", next, sizeof(*next)) != ESP_OK || nvs_commit(db) != ESP_OK)
        return false;
    clients = *next;
    return true;
}

// A short press never opens a general pairing window. It can only approve the client whose request was
// already pending when the press began. A second press, or one that comes just too late, is for the same
// request: true as well, so that it does not open phone setup and take the bridge off its network.
bool management_press(int64_t start_ms)
{
    portENTER_CRITICAL(&pair_lock);
    bool asked = expires && start_ms >= expires - 60000 && start_ms < expires;
    if (asked)
        pressed = true;
    bool mine = asked || (last_asked && start_ms - last_asked < 10000);
    portEXIT_CRITICAL(&pair_lock);
    return mine;
}

bool management_asked(void)
{
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&pair_lock);
    bool asked = expires && now < expires;
    portEXIT_CRITICAL(&pair_lock);
    return asked;
}

static esp_err_t pair_client(httpd_req_t *r)
{
    if (!identified(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Client certificate required");
    if (allowed(r))
        return httpd_resp_sendstr(r, "paired");
    int slot = pin_index((uint8_t[32]){0});
    if (slot < 0)
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Client list full");
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&pair_lock);
    last_asked = now;
    if (now >= expires) {
        memcpy(candidate, peer, 32);
        expires = now + 60000;
        pressed = false;
    }
    bool same = !ct_memcmp(candidate, peer, 32);
    bool accept = same && pressed;
    if (accept) {
        expires = 0;
        pressed = false;
    }
    portEXIT_CRITICAL(&pair_lock);
    if (!same)
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Another client is pending. Do not press PAIR.");
    if (!accept)
        return httpd_resp_sendstr(r, "press");
    clients_t next = clients;
    memcpy(next.pins[slot], peer, 32);
    if (!save_clients(&next))
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    return httpd_resp_sendstr(r, "paired");
}

static esp_err_t unpair_client(httpd_req_t *r)
{
    if (!allowed(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Not paired");
    clients_t next = clients;
    int slot = pin_index(peer);
    if (slot >= 0)
        memset(next.pins[slot], 0, 32);
    if (factory_client)
        next.factory_revoked = 1;
    if (!save_clients(&next))
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    return httpd_resp_sendstr(r, "unpaired");
}

// Back to an unconfigured bridge: no Wi-Fi, no uplink, no paired computers or pod. The setup label
// is in its own partition, and the identity key and certificate stay (as with BWP_FACTORY_RESET):
// without the certificate a pod gives this bridge no Wi-Fi. The running firmware stays too: the
// factory image can be much older, and then nothing but the pads or a phone could update it.
static esp_err_t reset(httpd_req_t *r)
{
    if (!allowed(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Not paired");
    // A restart now would roll the update back, and settings on trial are still being written.
    if (ota_pending_verify() || mode_on_trial())
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Update or settings still on trial");
    // The uplink goes last: if power fails in between, the bridge is still on this network and a
    // computer can pair with it again.
    if (nvs_erase_all(db) != ESP_OK || nvs_commit(db) != ESP_OK || creds_clear() != ESP_OK ||
        pairkey_clear() != ESP_OK || !mode_erase())
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    ESP_LOGW(TAG, "Reset by a paired computer");
    httpd_resp_sendstr(r, "reset");
    vTaskDelay(pdMS_TO_TICKS(700));  // let the answer leave
    board_reboot();
    return ESP_OK;
}

bool management_erase(void)
{
    if (!db && nvs_open("lan_admin", NVS_READWRITE, &db) != ESP_OK)
        return false;
    return nvs_erase_all(db) == ESP_OK && nvs_commit(db) == ESP_OK;
}

// Mode "BenchPod" for this bridge: it leaves this network and this API. When no pod shows up on its
// Ethernet port within a minute it comes back as it is now.
static esp_err_t to_pod(httpd_req_t *r)
{
    if (!allowed(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Not paired");
    if (ota_pending_verify() || mode_on_trial())
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Update or settings still on trial");
    if (!mode_try_pod())
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    httpd_resp_sendstr(r, "switching");
    vTaskDelay(pdMS_TO_TICKS(700));  // let the answer leave
    board_reboot();
    return ESP_OK;
}

// It answers here, so it is a generic bridge. A change of the undecided mode to this one needs no restart.
static esp_err_t to_generic(httpd_req_t *r)
{
    if (!allowed(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Not paired");
    if (!mode_stay_generic())
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Storage error");
    return httpd_resp_sendstr(r, "generic");
}

static esp_err_t upload(httpd_req_t *r)
{
    if (!allowed(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Not paired");
    return bridge_upload(r);
}

static esp_err_t info(httpd_req_t *r)
{
    if (!allowed(r))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Not paired");
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *slot = esp_ota_get_running_partition();
    char hash[65], json[352];
    for (size_t i = 0; i < 32; ++i)
        snprintf(hash + 2 * i, 3, "%02x", app->app_elf_sha256[i]);
    snprintf(json, sizeof(json),
             "{\"version\":\"%.32s\",\"elf_sha256\":\"%s\",\"slot\":\"%.16s\","
             "\"pending\":%s,\"ethernet\":%s,\"reset\":true,\"sig2\":true,\"mode\":\"generic\",\"undecided\":%s,\"pod\":%s}",
             app->version, hash, slot->label, ota_pending_verify() ? "true" : "false",
             eth_link_up() ? "true" : "false", mode_current() == MODE_UNDECIDED ? "true" : "false",
             control_paired() ? "true" : "false");
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, json);
}

static unsigned le16(const uint8_t *p) { return p[0] | (p[1] << 8); }

bool management_start(void)
{
    // TLS1 follows the existing 32-byte QR record. Keep DER buffers alive
    // for the server lifetime. Never start a listener with a missing CA.
    static uint8_t data[2048];
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "setup");
    if (!p || esp_partition_read(p, 32, data, sizeof(data)) != ESP_OK || memcmp(data, "TLS1", 4)) {
        ESP_LOGW(TAG, "No management identity provisioned");
        return false;
    }
    unsigned cert = le16(data + 4), key = le16(data + 6), ca = le16(data + 8);
    if (!cert || !key || !ca || 10 + cert + key + ca > sizeof(data))
        return false;

    if (nvs_open("lan_admin", NVS_READWRITE, &db) != ESP_OK)
        return false;
    size_t n = sizeof(clients);
    esp_err_t stored = nvs_get_blob(db, "clients", &clients, &n);
    if (stored != ESP_ERR_NVS_NOT_FOUND && (stored != ESP_OK || n != sizeof(clients)))
        return false;
    httpd_ssl_config_t cfg = HTTPD_SSL_CONFIG_DEFAULT();
    cfg.client_cert_authmode_optional = true;
    cfg.user_cb = session;
    cfg.servercert = data + 10;
    cfg.servercert_len = cert;
    cfg.prvtkey_pem = data + 10 + cert;
    cfg.prvtkey_len = key;
    cfg.cacert_pem = data + 10 + cert + key;
    cfg.cacert_len = ca;
    cfg.httpd.max_open_sockets = 1;
    cfg.httpd.stack_size = 12288;
    cfg.httpd.lru_purge_enable = true;
    cfg.httpd.recv_wait_timeout = 10;
    cfg.tls_handshake_timeout_ms = 5000;
    httpd_handle_t h;
    const httpd_uri_t get = {.uri = "/v1/status", .method = HTTP_GET, .handler = info};
    const httpd_uri_t post = {.uri = "/v1/update", .method = HTTP_POST, .handler = upload};
    const httpd_uri_t pair = {.uri = "/v1/pair", .method = HTTP_POST, .handler = pair_client};
    const httpd_uri_t unpair = {.uri = "/v1/unpair", .method = HTTP_POST, .handler = unpair_client};
    const httpd_uri_t pod = {.uri = "/v1/mode/pod", .method = HTTP_POST, .handler = to_pod};
    const httpd_uri_t generic = {.uri = "/v1/mode/generic", .method = HTTP_POST, .handler = to_generic};
    const httpd_uri_t wipe = {.uri = "/v1/reset", .method = HTTP_POST, .handler = reset};
    esp_err_t err = httpd_ssl_start(&h, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTPS failed: %s", esp_err_to_name(err));
        return false;
    }
    if (httpd_register_uri_handler(h, &get) != ESP_OK || httpd_register_uri_handler(h, &post) != ESP_OK ||
        httpd_register_uri_handler(h, &pair) != ESP_OK || httpd_register_uri_handler(h, &unpair) != ESP_OK ||
        httpd_register_uri_handler(h, &wipe) != ESP_OK || httpd_register_uri_handler(h, &pod) != ESP_OK ||
        httpd_register_uri_handler(h, &generic) != ESP_OK) {
        httpd_ssl_stop(h);
        return false;
    }
    ESP_LOGI(TAG, "Mutual TLS ready, heap %lu", (unsigned long)esp_get_free_heap_size());
    return true;
}
