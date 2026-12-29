// The little of ESP-IDF that main/management.c and the mode code use, for their host tests. The
// Makefile makes build/fake/<name>.h for every IDF header it includes; each one includes this file.
#pragma once
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef int esp_err_t;
enum { ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_NVS_NOT_FOUND = 0x1102 };
static inline const char *esp_err_to_name(esp_err_t e) { return e ? "error" : "ok"; }

#define CONFIG_BRIDGE_SWITCH 1
// BRIDGE_LOG=1 shows the log.
static inline __attribute__((format(printf, 2, 3))) void fake_log(const char *tag, const char *fmt, ...)
{
    if (!getenv("BRIDGE_LOG"))
        return;
    va_list a;
    va_start(a, fmt);
    printf("  %s: ", tag);
    vprintf(fmt, a);
    printf("\n");
    va_end(a);
}
#define ESP_LOGI fake_log
#define ESP_LOGW fake_log
#define ESP_LOGE fake_log
#define CONFIG_BRIDGE_HW_REV ""
#define CONFIG_BRIDGE_HELLO_INTERVAL_MS 2000

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) (void)(m)
#define portEXIT_CRITICAL(m) (void)(m)
#define pdMS_TO_TICKS(ms) (ms)
void vTaskDelay(unsigned ticks);
int64_t esp_timer_get_time(void);
size_t esp_get_free_heap_size(void);
void esp_fill_random(void *buf, size_t n);

typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
enum { ESP_ERR_NO_MEM = 0x101 };
SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void);
void xSemaphoreTakeRecursive(SemaphoreHandle_t s, unsigned wait);
void xSemaphoreGiveRecursive(SemaphoreHandle_t s);
enum { pdPASS = 1, pdTRUE = 1, portMAX_DELAY = 0x7fffffff };
QueueHandle_t xQueueCreate(int n, size_t size);
int xQueueSend(QueueHandle_t q, const void *item, unsigned wait);
int xQueueReceive(QueueHandle_t q, void *item, unsigned wait);
int xTaskCreate(void (*fn)(void *), const char *name, unsigned stack, void *arg, int prio, void *handle);
#define ESP_ERROR_CHECK(x) (void)(x)
size_t strlcpy(char *dst, const char *src, size_t n);

// main/board.c
typedef struct { uint64_t pin_bit_mask; int mode; } gpio_config_t;
enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT };
esp_err_t gpio_config(const gpio_config_t *c);
esp_err_t gpio_set_level(int pin, uint32_t level);
int gpio_get_level(int pin);
void esp_restart(void);
#define CONFIG_BRIDGE_RMII_CLK_EXT_OSC 1

typedef int nvs_handle_t;
enum { NVS_READONLY, NVS_READWRITE };
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h);
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *n);
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t n);
esp_err_t nvs_set_str(nvs_handle_t h, const char *key, const char *s);
esp_err_t nvs_get_str(nvs_handle_t h, const char *key, char *out, size_t *n);
esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t v);
esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *v);
esp_err_t nvs_erase_key(nvs_handle_t h, const char *key);
void nvs_close(nvs_handle_t h);
esp_err_t nvs_erase_all(nvs_handle_t h);
esp_err_t nvs_commit(nvs_handle_t h);

typedef struct { char version[32]; uint8_t app_elf_sha256[32]; } esp_app_desc_t;
const esp_app_desc_t *esp_app_get_description(void);
uint32_t esp_get_minimum_free_heap_size(void);
uint32_t esp_random(void);
typedef struct { const char *label; } esp_partition_t;
enum { ESP_PARTITION_TYPE_DATA = 1 };
const esp_partition_t *esp_ota_get_running_partition(void);
const esp_partition_t *esp_partition_find_first(int type, int subtype, const char *label);
esp_err_t esp_partition_read(const esp_partition_t *p, size_t off, void *out, size_t n);

typedef struct { struct { const uint8_t *p; size_t len; } raw; } mbedtls_x509_crt;
typedef struct { const mbedtls_x509_crt *crt; uint32_t flags; } mbedtls_ssl_context;
#define MBEDTLS_X509_BADCERT_EXPIRED 0x01
#define MBEDTLS_X509_BADCERT_NOT_TRUSTED 0x08
static inline const mbedtls_x509_crt *mbedtls_ssl_get_peer_cert(const mbedtls_ssl_context *s) { return s->crt; }
static inline uint32_t mbedtls_ssl_get_verify_result(const mbedtls_ssl_context *s) { return s->flags; }

typedef struct { mbedtls_ssl_context ssl; int fd; } esp_tls_t;
static inline void *esp_tls_get_ssl_context(esp_tls_t *t) { return &t->ssl; }
static inline esp_err_t esp_tls_get_conn_sockfd(esp_tls_t *t, int *fd) { *fd = t->fd; return ESP_OK; }

typedef void *httpd_handle_t;
typedef struct { int fd; const char *uri; size_t content_len; httpd_handle_t handle; } httpd_req_t;
typedef enum { HTTP_GET, HTTP_POST } httpd_method_t;
typedef struct { const char *uri; httpd_method_t method; esp_err_t (*handler)(httpd_req_t *r); } httpd_uri_t;
enum { HTTPD_400_BAD_REQUEST = 400, HTTPD_403_FORBIDDEN = 403, HTTPD_500_INTERNAL_SERVER_ERROR = 500 };
static inline int httpd_req_to_sockfd(httpd_req_t *r) { return r->fd; }
esp_err_t httpd_resp_send_err(httpd_req_t *r, int code, const char *msg);
esp_err_t httpd_resp_sendstr(httpd_req_t *r, const char *msg);
static inline esp_err_t httpd_resp_set_type(httpd_req_t *r, const char *t) { (void)r; (void)t; return ESP_OK; }

enum { HTTPD_SSL_USER_CB_SESS_CREATE, HTTPD_SSL_USER_CB_SESS_CLOSE };
typedef struct { int user_cb_state; esp_tls_t *tls; } esp_https_server_user_cb_arg_t;
typedef struct {
    struct { int max_open_sockets, stack_size, recv_wait_timeout; bool lru_purge_enable; } httpd;
    bool client_cert_authmode_optional;
    void (*user_cb)(esp_https_server_user_cb_arg_t *);
    const uint8_t *servercert, *prvtkey_pem, *cacert_pem;
    size_t servercert_len, prvtkey_len, cacert_len;
    int tls_handshake_timeout_ms;
} httpd_ssl_config_t;
#define HTTPD_SSL_CONFIG_DEFAULT() {0}
esp_err_t httpd_ssl_start(httpd_handle_t *h, httpd_ssl_config_t *cfg);
void httpd_ssl_stop(httpd_handle_t h);
// main/portal.c
typedef struct {
    int max_open_sockets, stack_size;
    bool lru_purge_enable;
    bool (*uri_match_fn)(const char *, const char *, size_t);
} httpd_config_t;
#define HTTPD_DEFAULT_CONFIG() {0}
#define HTTPD_400 "400 Bad Request"
#define HTTPD_500 "500 Internal Server Error"
bool httpd_uri_match_wildcard(const char *a, const char *b, size_t n);
esp_err_t httpd_start(httpd_handle_t *h, const httpd_config_t *cfg);
esp_err_t httpd_stop(httpd_handle_t h);
esp_err_t httpd_resp_sendstr_chunk(httpd_req_t *r, const char *s);
esp_err_t httpd_resp_set_status(httpd_req_t *r, const char *s);
esp_err_t httpd_resp_set_hdr(httpd_req_t *r, const char *k, const char *v);
esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *r, const char *k, char *out, size_t n);
int httpd_req_recv(httpd_req_t *r, char *out, size_t n);
esp_err_t httpd_query_key_value(const char *q, const char *k, char *out, size_t n);
esp_err_t httpd_sess_trigger_close(httpd_handle_t h, int fd);
typedef const char *esp_event_base_t;
#define WIFI_EVENT "wifi"
enum { WIFI_EVENT_AP_STACONNECTED, WIFI_EVENT_AP_STADISCONNECTED, WIFI_IF_AP, WIFI_AUTH_WPA2_PSK, WIFI_MODE_STA, WIFI_MODE_APSTA };
typedef struct { uint16_t reason; } wifi_event_ap_stadisconnected_t;
typedef struct { int num; } wifi_sta_list_t;
typedef struct { int8_t rssi; uint8_t primary; } wifi_ap_record_t;
typedef struct { struct { uint8_t ssid[32], password[64]; int authmode, max_connection, channel; } ap; } wifi_config_t;
esp_err_t esp_event_handler_register(esp_event_base_t b, int id, void (*fn)(void *, esp_event_base_t, int32_t, void *), void *arg);
esp_err_t esp_wifi_sta_get_ap_info(wifi_ap_record_t *a);
esp_err_t esp_wifi_ap_get_sta_list(wifi_sta_list_t *l);
esp_err_t esp_wifi_stop(void);
esp_err_t esp_wifi_start(void);
esp_err_t esp_wifi_set_mode(int m);
esp_err_t esp_wifi_set_config(int i, wifi_config_t *c);
esp_err_t esp_netif_init(void);
void *esp_netif_create_default_wifi_ap(void);
void vTaskDelete(void *t);
esp_err_t httpd_register_uri_handler(httpd_handle_t h, const httpd_uri_t *u);
