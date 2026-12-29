// What a start of the bridge does, from what is stored. Every change of the mode or of the Wi-Fi settings
// is stored first and takes effect at the next start, so this one decision covers a power loss in between
// and settings from older firmware. Pure: main/mode.c reads and writes the storage.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// The values of BWP_T_MODE and of "mode" in NVS.
enum {
    MODE_NONE = 0,       // nothing stored: firmware before 0.1.10, or a new bridge
    MODE_POD = 1,        // "BenchPod": paired with one pod, carries only its traffic
    MODE_GENERIC = 2,    // a normal Ethernet to Wi-Fi bridge for everything on its port
    MODE_UNDECIDED = 3,  // the first cable decides
};

// Why phone setup opens ("open" in NVS)
enum {
    SETUP_ASKED = 1,
    // The settings on trial did not work:
    SETUP_FAILED,      // no clear reason
    SETUP_PASSWORD,
    SETUP_NOT_FOUND,
    SETUP_NO_ADDRESS,  // joined, but the router gave no IP address (generic mode)
};

typedef struct {
    uint8_t mode;        // MODE_*
    uint8_t open;        // SETUP_*, 0: not asked for
    bool try_pod;        // a computer asked for MODE_POD: only until a pod has shown up
    bool paired;         // a pod's key is stored
    bool pod_wifi;       // Wi-Fi settings of MODE_POD
    bool saved;          // Wi-Fi settings of MODE_GENERIC
    bool trial;          // new Wi-Fi settings, for either mode
} mode_state_t;

typedef struct {
    uint8_t mode;        // never MODE_NONE
    bool store_mode;     // write it: it was not stored like this
    bool uplink;         // run as a generic bridge (uplink.c), else as a pod's (wifi.c)
    bool setup;          // open phone setup
    uint8_t failed;      // ... because the settings on trial did not work: SETUP_FAILED and up
    bool settings;       // there are Wi-Fi settings to go back to
    bool trial, try_pod;
    // One mode's settings are kept. Moves are done before the mode is stored.
    bool saved_to_pod, pod_to_saved, drop_saved, drop_pod_wifi;
} mode_plan_t;

mode_plan_t mode_plan(const mode_state_t *s);
