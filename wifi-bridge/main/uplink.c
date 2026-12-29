#include <stdio.h>
// Standalone factory personality. The setup AP and uplink never run together.
#include <string.h>
#include "uplink.h"
#include "advertise.h"
#include "bridge.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_partition.h"
#include "esp_private/wifi.h"
#include "esp_timer.h"
#include "nvs.h"

static mat_t map;
static bool active, management_ready;
static volatile bool on_trial;  // manage() still has to commit or drop the "trial" settings
static volatile bool online, leased;
static esp_netif_t *sta;
static nvs_handle_t store;
static uint32_t seconds(void) { return esp_timer_get_time() / 1000000; }
bool uplink_active(void) { return active; }

void uplink_reset_map(void)
{
    portENTER_CRITICAL(&g_bridge.lock);
    memset(map.clients, 0, sizeof(map.clients));
    portEXIT_CRITICAL(&g_bridge.lock);
}
void uplink_snapshot(mat_t *out)
{
    portENTER_CRITICAL(&g_bridge.lock);
    *out = map;
    portEXIT_CRITICAL(&g_bridge.lock);
}
void uplink_tx(uint8_t *f, size_t n)
{
    uint32_t now = seconds();
    portENTER_CRITICAL(&g_bridge.lock);
    bool send = online && mat_out(&map, f, n, now);
    portEXIT_CRITICAL(&g_bridge.lock);
    if (!send)
        g_bridge.drop_eth++;
    else if (esp_wifi_internal_tx(WIFI_IF_STA, f, n) == ESP_OK)
        g_bridge.wifi_tx++;
    else
        g_bridge.wifi_tx_err++;
}

// lwIP owns the original buffer for local traffic. Group frames go to
// Ethernet first (synchronous copy) and are unchanged by mat_in.
static esp_err_t receive(void *buf, uint16_t len, void *eb)
{
    uint8_t *f = buf;
    g_bridge.wifi_rx++;
    bool group = len >= 14 && (f[0] & 1);
    uint32_t now = seconds();
    portENTER_CRITICAL(&g_bridge.lock);
    bool send = mat_in(&map, f, len, now);
    portEXIT_CRITICAL(&g_bridge.lock);
    if (send) {
        if (eth_send(f, len) == ESP_OK)
            g_bridge.eth_tx++;
        else
            g_bridge.eth_tx_err++;
    }
    if (group || !send)
        return esp_netif_receive(sta, buf, len, eb);
    if (eb)
        esp_wifi_internal_free_rx_buffer(eb);
    return ESP_OK;
}
static void event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == IP_EVENT) {
        leased = id == IP_EVENT_STA_GOT_IP;
        if (leased) {
            ip_event_got_ip_t *info = data;
            ESP_LOGI("switch", "Status http://" IPSTR "/", IP2STR(&info->ip_info.ip));
        }
    } else if (id == WIFI_EVENT_STA_CONNECTED) {
        // Registered after the default station handlers on every association.
        online = esp_wifi_internal_reg_rxcb(WIFI_IF_STA, receive) == ESP_OK;
        if (!online)
            esp_wifi_disconnect();
    } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
        online = leased = false;
        uplink_reset_map();
        ESP_LOGW("switch", "Disconnected (%d)", ((wifi_event_sta_disconnected_t *)data)->reason);
    }
}

// Why the next start opens phone setup ("open" in NVS)
enum { SETUP_ASKED = 1, SETUP_FAILED, SETUP_SHARED };
static void request_setup(uint8_t why)
{
    ESP_ERROR_CHECK(nvs_set_u8(store, "open", why));
    ESP_ERROR_CHECK(nvs_commit(store));
    board_reboot();
}
static bool provisioned;
void uplink_setup(void)
{
    if (provisioned && !ota_active())
        request_setup(SETUP_ASKED);
}
void uplink_clear(void)
{
    ESP_ERROR_CHECK(nvs_erase_all(store));
    request_setup(SETUP_ASKED);
}
void uplink_take_pod(bool any)
{
    if (any) {
        ESP_ERROR_CHECK(nvs_set_u8(store, "any", 1));
        ESP_ERROR_CHECK(nvs_commit(store));
    }
    board_reboot();
}
bool uplink_on_trial(void) { return on_trial; }
// Everything the phone setup stored. Without "open" the next boot is an unconfigured one: it waits
// for a pod first (uplink_wait_for_pod), then opens phone setup.
bool uplink_erase(void)
{
    return nvs_erase_all(store) == ESP_OK && nvs_commit(store) == ESP_OK;
}
bool uplink_save(const uplink_config_t *c)
{
    return nvs_set_blob(store, "trial", c, sizeof(*c)) == ESP_OK && nvs_commit(store) == ESP_OK;
}
static void manage(void *arg)
{
    bool trial = arg != NULL;
    uint32_t start = seconds();
    for (;;) {
        if (online && leased && management_ready && ota_pending_verify())
            ota_confirm_self();
        if (trial && online && leased) {
            uplink_config_t c;
            size_t n = sizeof(c);
            ESP_ERROR_CHECK(nvs_get_blob(store, "trial", &c, &n));
            ESP_ERROR_CHECK(nvs_set_blob(store, "saved", &c, n));
            ESP_ERROR_CHECK(nvs_erase_key(store, "trial"));
            ESP_ERROR_CHECK(nvs_commit(store));
            trial = on_trial = false;
        }
        if (trial && seconds() - start >= 60) {
            ESP_ERROR_CHECK(nvs_erase_key(store, "trial"));
            request_setup(SETUP_FAILED);
        }
        if (!online)
            esp_wifi_connect();
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
static bool load(const char *key, uplink_config_t *c)
{
    size_t n = sizeof(*c);
    return nvs_get_blob(store, key, c, &n) == ESP_OK && n == sizeof(*c) && c->ssid[0] && !c->ssid[32] &&
           !c->pass[63] && strlen(c->pass) >= 8;
}
bool uplink_can_update(void)
{
    uplink_config_t c;
    return load("saved", &c);
}

// Give a directly connected pod several HELLO intervals to complete pairing.
// Only a successful pairing counts. Ordinary Ethernet traffic is irrelevant.
static void wait_for_pair(void *arg)
{
    unsigned waiting = 0;
    bool link = false;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(250));
        autopair_tick();
        bool up = eth_link_up();
        if (control_paired() || ota_active() || ota_pending_verify() || (up && !link) || autopair_listening()) {
            waiting = 0;  // while the cable is being judged no pod can pair: its 12 s start after that
            link = up;
            continue;
        }
        link = up;
        if (autopair_shared()) {
            ESP_LOGI("setup", "On a switch, starting phone setup");
            request_setup(SETUP_SHARED);
        } else if (++waiting >= 12 * 4) {
            ESP_LOGI("setup", "No pod paired, starting phone setup");
            request_setup(SETUP_ASKED);
        }
    }
}

void uplink_wait_for_pod(void)
{
    if (!provisioned)
        return;
    if (xTaskCreate(wait_for_pair, "auto_setup", 3072, NULL, 3, NULL) != pdPASS)
        ESP_LOGE("setup", "Unable to start automatic setup timer");
}

bool uplink_boot(void)
{
    // An app update cannot add a setup partition or issue a per-device QR label.
    const esp_partition_t *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "setup");
    char label[31] = {0};
    if (!part || esp_partition_read(part, 0, label, 30) != ESP_OK || memcmp(label, "BPS1", 4) ||
        strspn(label + 4, "0123456789abcdef") != 26)
        return false;
    provisioned = true;
    ESP_ERROR_CHECK(nvs_open("uplink", NVS_READWRITE, &store));
    uint8_t open = 0, any = 0, key[BWP_KEY_LEN], pub[32];
    nvs_get_u8(store, "open", &open);
    nvs_get_u8(store, "any", &any);
    if (open || any) {
        if (open)
            ESP_ERROR_CHECK(nvs_erase_key(store, "open"));
        if (any)
            ESP_ERROR_CHECK(nvs_erase_key(store, "any"));
        ESP_ERROR_CHECK(nvs_commit(store));
    }
    uplink_config_t c = {0};
    bool trial = load("trial", &c);
    bool saved = trial || load("saved", &c);
    // A saved phone configuration keeps its own uplink even if a pod is
    // subsequently attached to the switch. Never expose pod credentials.
    if (pairkey_load(key, pub))
        return false;
    if (!saved)
        autopair_start(open == SETUP_SHARED, any);
    if (!open && !saved)
        return false;
    active = true;
    ESP_ERROR_CHECK(esp_netif_init());
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_country_code(CONFIG_BRIDGE_COUNTRY, false));
    if (open || !saved) {
        portal_start(label + 10, label + 4, open == SETUP_FAILED);
        return true;
    }
    sta = esp_netif_create_default_wifi_sta();
    char host[32];
    snprintf(host, sizeof(host), "benchpod-bridge-%.6s", label + 4);
    ESP_ERROR_CHECK(esp_netif_set_hostname(sta, host));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, event, NULL));
    wifi_config_t cfg = {0};
    memcpy(cfg.sta.ssid, c.ssid, strlen(c.ssid));
    memcpy(cfg.sta.password, c.pass, strlen(c.pass));
    cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    cfg.sta.pmf_cfg.capable = true;
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, map.station));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(eth_start());
    ESP_ERROR_CHECK(esp_wifi_start());
    // The USB-powered uplink must receive downstream frames between DTIM beacons.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    portal_status_start();
    on_trial = trial;  // before the management server can take a reset
    management_ready = management_start();
    if (management_ready)
        advertise_bridge(host);
    xTaskCreate(manage, "uplink", 4096, trial ? &map : NULL, 4, NULL);
    return true;
}
