#include "advertise.h"
#include "mdns.h"
#include "esp_log.h"

void advertise_bridge(const char *hostname)
{
    esp_err_t err = mdns_init();
    if (err == ESP_OK)
        err = mdns_hostname_set(hostname);
    if (err == ESP_OK)
        err = mdns_service_add(hostname, "_benchpod-wifi", "_tcp", 443, NULL, 0);
    if (err != ESP_OK)
        ESP_LOGW("discovery", "mDNS unavailable: %s", esp_err_to_name(err));
}
