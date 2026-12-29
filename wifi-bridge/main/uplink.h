#pragma once
#include "sdkconfig.h"
#if CONFIG_BRIDGE_SWITCH
#include "mat.h"
#include "esp_wifi.h"
typedef struct {
    char ssid[33], pass[64];
    uint8_t reserved; // retain the original NVS record size
} uplink_config_t;
void uplink_wait_for_pod(void);
bool uplink_can_update(void);
bool uplink_boot(void);
bool uplink_active(void);
void uplink_tx(uint8_t *f, size_t n);
void uplink_reset_map(void);
void uplink_setup(void);
void uplink_clear(void);
bool uplink_on_trial(void);  // new phone settings not committed yet
bool uplink_erase(void);     // forget the uplink settings; the caller restarts
bool uplink_save(const uplink_config_t *config);
void portal_start(const char *secret, const char *suffix, bool failed);
void portal_status_start(void);
// setup_pod.c: a pod takes an unconfigured bridge out of phone setup
void setup_pod_start(bool failed, int64_t until);  // until: when phone setup closes, esp_timer time
void setup_pod_submitted(void);                    // the phone's settings are stored
bool setup_pod_rx(const uint8_t *f, size_t n);     // true: taken, not for the uplink
void setup_pod_poll(int64_t now);
void management_press(int64_t start_ms);
bool management_start(void);
void uplink_snapshot(mat_t *out);
#else
#define uplink_active() false
#endif
