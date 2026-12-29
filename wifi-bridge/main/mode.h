// The bridge's mode, its Wi-Fi settings for either mode, and phone setup (mode.c). Not in EMC test builds.
#pragma once
#include "sdkconfig.h"
#if CONFIG_BRIDGE_SWITCH
#include "bridge.h"
#include "mode_plan.h"

typedef struct {
    char ssid[33];
    char pass[65];  // empty: open network; 64 hex digits: a raw key. The size of the record since 0.1.0.
} uplink_config_t;

// Reads the storage and puts it in order. True: run as a generic bridge (uplink_start), else as a pod's.
bool mode_boot(void);
void mode_start(void);            // once Wi-Fi and Ethernet run: phone setup, and the task behind it all
void mode_poll(int64_t now_us);   // that task, every 250 ms

bool mode_labelled(void);         // the board has a setup label: without one it only works with a pod
const char *mode_label(void);     // "BPS1", 6 digits for its name, 20 for the setup password
uint8_t mode_current(void);       // MODE_*
bool mode_setup_open(void);
bool mode_on_trial(void);         // new Wi-Fi settings, not kept yet
bool mode_wifi(uplink_config_t *c);  // the settings the generic bridge joins with

// The paired pod asks (control.c). Takes effect at the restart that follows the answer.
bwp_result_t mode_set(uint8_t mode, const char **msg);
// A paired computer asks for MODE_POD (management.c). Undone when no pod shows up.
bool mode_try_pod(void);
bool mode_stay_generic(void);     // ... or for MODE_GENERIC, before a cable has decided
void mode_pod_seen(void);         // a pod paired, or sent a signed request

bool mode_phone_save(const uplink_config_t *c);
bwp_result_t mode_set_wifi(const char *ssid, size_t ssid_len, const char *pass);  // the pod, the console
esp_err_t mode_clear_wifi(void);  // the mode and the pairings stay. The caller restarts.
void mode_erasing(bool on);       // an erase in several steps: nothing may be stored meanwhile
bool mode_erase(void);            // everything here; the caller restarts
void mode_button(void);           // a short PAIR press: opens phone setup, with a restart. Erases nothing.
void mode_trial_result(bool ok);  // the generic bridge joined with the settings on trial, or did not
void mode_restart_soon(void);     // once the answer to this request is out
#else
#define mode_restart_soon() (void)0
#define mode_pod_seen() (void)0
#endif
