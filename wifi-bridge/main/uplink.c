#include <stdio.h>
// The generic bridge. The setup AP and the uplink never run together.
#include <string.h>
#include "uplink.h"
#include "advertise.h"
#include "bridge.h"
#include "bridge_util.h"
#include "mode.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_private/wifi.h"
#include "esp_timer.h"

static mat_t map;
static bool active, management_ready;
static volatile bool online, leased;
static esp_netif_t *sta;
static uplink_config_t config;  // without the password
static volatile uint16_t reason;
static uint32_t seconds(void) { return esp_timer_get_time() / 1000000; }
bool uplink_active(void) { return active; }
bool uplink_online(void) { return online; }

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
        reason = ((wifi_event_sta_disconnected_t *)data)->reason;
        ESP_LOGW("switch", "Disconnected (%d)", reason);
    }
    control_notify();
}

static void manage(void *arg)
{
    bool trial = arg != NULL;
    uint32_t start = seconds();
    for (;;) {
        if (online && leased && management_ready && ota_pending_verify())
            ota_confirm_self();
        if (trial && online && leased) {
            mode_trial_result(true);
            trial = mode_on_trial();
        }
        // Joined late: the router still gets time to answer. The bootloader's own limit is 120 s.
        if (trial && seconds() - start >= (online ? 80 : 60))
            mode_trial_result(false);
        if (!online)
            esp_wifi_connect();
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
// ---- what the pod asks about, when this bridge knows one (control.c by way of wifi.c)
uint8_t uplink_state(void)
{
    if (online)
        return leased ? BWP_ST_CONNECTED : BWP_ST_JOINING;
    return bu_state_for_reason(reason);
}

void uplink_fill_status(bwp_status_t *s)
{
    strlcpy(s->ssid, config.ssid, sizeof(s->ssid));
    s->reason = (uint8_t)reason;
    wifi_ap_record_t ap;
    if (online && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        s->channel = ap.primary;
        s->rssi = ap.rssi;
        memcpy(s->bssid, ap.bssid, 6);
    }
}

void uplink_start(void)
{
    active = true;
    bool trial = mode_on_trial();
    ESP_ERROR_CHECK(esp_netif_init());
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_country_code(CONFIG_BRIDGE_COUNTRY, false));
    sta = esp_netif_create_default_wifi_sta();
    char host[32];
    snprintf(host, sizeof(host), "benchpod-bridge-%.6s", mode_label() + 4);
    ESP_ERROR_CHECK(esp_netif_set_hostname(sta, host));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, event, NULL));
    wifi_config_t cfg = {0};
    mode_wifi(&config);
    memcpy(cfg.sta.ssid, config.ssid, strlen(config.ssid));
    memcpy(cfg.sta.password, config.pass, strlen(config.pass));
    memset(config.pass, 0, sizeof(config.pass));
    cfg.sta.threshold.authmode = cfg.sta.password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, map.station));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    memset(&cfg, 0, sizeof(cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    // The USB-powered uplink must receive downstream frames between DTIM beacons.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    // The pod's control channel: for the pod it is paired with, or while the first cable decides. A
    // generic bridge that knows no pod does not say HELLO.
    uint8_t key[BWP_KEY_LEN], pub[32];
    if (pairkey_load(key, pub) || mode_current() == MODE_UNDECIDED)
        control_start();  // after Wi-Fi: esp_random() needs the radio
    memset(key, 0, sizeof(key));
    ESP_ERROR_CHECK(eth_start());
    portal_status_start();
    management_ready = management_start();
    if (management_ready)
        advertise_bridge(host);
    xTaskCreate(manage, "uplink", 4096, trial ? &map : NULL, 4, NULL);
}
