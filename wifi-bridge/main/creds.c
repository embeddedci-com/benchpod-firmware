// Wi-Fi credentials in NVS. Production builds encrypt the NVS partition (flash-encryption based
// NVS encryption, keys in the encrypted nvs_keys partition): see docs/SECURITY.md.
#include <stdio.h>
#include <string.h>

#include "bridge.h"
#include "esp_log.h"
#include "esp_random.h"
#include "nvs.h"

static const char *TAG = "creds";
static const char *NS = "bridge";
static volatile int s_present = -1;  // cached: -1 unknown
static char s_try_ssid[33], s_try_pass[65];  // creds_override

bool creds_load(char ssid[33], size_t *ssid_len, char pass[65])
{
    nvs_handle_t h;
    bool ok = false;
    if (s_try_ssid[0]) {
        strcpy(ssid, s_try_ssid);
        strcpy(pass, s_try_pass);
        *ssid_len = strlen(ssid);
        return true;
    }
    if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
        size_t n = 32, p = 65;
        if (nvs_get_blob(h, "ssid", ssid, &n) == ESP_OK && n >= 1 && nvs_get_str(h, "pass", pass, &p) == ESP_OK) {
            ssid[n] = '\0';
            *ssid_len = n;
            ok = true;
        }
        nvs_close(h);
    }
    s_present = ok;
    return ok;
}

bool creds_present(void)
{
    if (s_present < 0) {
        char ssid[33], pass[65];
        size_t n;
        s_present = creds_load(ssid, &n, pass);
        memset(pass, 0, sizeof(pass));
    }
    return s_present == 1;
}

void creds_override(const char *ssid, const char *pass)
{
    snprintf(s_try_ssid, sizeof(s_try_ssid), "%s", ssid);
    snprintf(s_try_pass, sizeof(s_try_pass), "%s", pass);
    s_present = -1;
}

esp_err_t creds_store(const char *ssid, size_t ssid_len, const char *pass)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    nvs_erase_key(h, "pass");  // a power loss in between must not leave the new name with the old password
    err = nvs_set_blob(h, "ssid", ssid, ssid_len);
    if (err == ESP_OK) {
        err = nvs_set_str(h, "pass", pass);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
        creds_override("", "");
    }
    s_present = -1;
    return err;
}

esp_err_t creds_clear(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    nvs_erase_key(h, "pass");
    nvs_erase_key(h, "ssid");
    err = nvs_commit(h);
    nvs_close(h);
    creds_override("", "");
    s_present = 0;
    return err;
}

bool pairkey_load(uint8_t key[BWP_KEY_LEN], uint8_t pub[32])
{
    nvs_handle_t h;
    bool ok = false;
    if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
        size_t n = BWP_KEY_LEN, p = 32;
        ok = nvs_get_blob(h, "pairkey", key, &n) == ESP_OK && n == BWP_KEY_LEN &&
             nvs_get_blob(h, "pairpub", pub, &p) == ESP_OK && p == 32;
        nvs_close(h);
    }
    return ok;
}

esp_err_t pairkey_store(const uint8_t key[BWP_KEY_LEN], const uint8_t pub[32])
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, "pairkey", key, BWP_KEY_LEN);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, "pairpub", pub, 32);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t pairkey_clear(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    nvs_erase_key(h, "pairkey");
    nvs_erase_key(h, "pairpub");
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t bridge_set_wifi(const char *ssid, size_t ssid_len, const char *pass)
{
    esp_err_t err = creds_store(ssid, ssid_len, pass);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "store: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "Wi-Fi credentials stored (SSID %.*s)", (int)ssid_len, ssid);
    wifi_creds_changed();
    return ESP_OK;
}

esp_err_t bridge_clear_wifi(void)
{
    esp_err_t err = creds_clear();
    ESP_LOGI(TAG, "Wi-Fi credentials cleared");
    wifi_creds_changed();
    return err;
}

// ---- Bridge identity (bwp_id.h). The seed is made once, on the first boot of firmware 0.1.3+,
// and kept in the same NVS as the pairing key (encrypted in production). FACTORY_RESET and the
// PAIR button keep it; only erasing NVS (the power-up factory restore) makes a new one, which
// then needs a new certificate.

bool idseed_load_or_create(uint8_t seed[32])
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    size_t n = 32;
    bool ok = nvs_get_blob(h, "idseed", seed, &n) == ESP_OK && n == 32;
    if (!ok) {
        esp_fill_random(seed, 32);
        ok = nvs_set_blob(h, "idseed", seed, 32) == ESP_OK && nvs_commit(h) == ESP_OK;
        ESP_LOGW(TAG, "%s", ok ? "new bridge identity key: it needs a certificate" : "could not store the identity key");
    }
    nvs_close(h);
    return ok;
}

bool idcert_load(uint8_t cert[128])
{
    nvs_handle_t h;
    bool ok = false;
    if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
        size_t n = 128;
        ok = nvs_get_blob(h, "idcert", cert, &n) == ESP_OK && n == 128;
        nvs_close(h);
    }
    return ok;
}

esp_err_t idcert_store(const uint8_t cert[128])
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, "idcert", cert, 128);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

// uplink.c keeps the standalone setup here; the EMC test build does not include that file.
bool standalone_configured(void)
{
    nvs_handle_t h;
    size_t n = 0;
    if (nvs_open("uplink", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    bool have = nvs_get_blob(h, "saved", NULL, &n) == ESP_OK && n > 0;
    nvs_close(h);
    return have;
}
