#pragma once
#include "sdkconfig.h"
#if CONFIG_BRIDGE_SWITCH
#include "mat.h"
#include "bwp.h"
#include "esp_wifi.h"
// uplink.c: the generic bridge, on the network with its own MAC for everything on its Ethernet port
void uplink_start(void);
bool uplink_active(void);
bool uplink_online(void);                  // on the Wi-Fi network, perhaps without an IP address
void uplink_tx(uint8_t *f, size_t n);
void uplink_reset_map(void);
void uplink_snapshot(mat_t *out);
uint8_t uplink_state(void);                // bwp_state_t
void uplink_fill_status(bwp_status_t *s);
// portal.c: phone setup, next to the pod's control channel. The Wi-Fi station stays idle meanwhile.
void portal_start(uint8_t failed, const char *ssid);  // SETUP_* and the network that did not work, or 0
void portal_close(void);
int portal_phones(void);                   // phones on the setup network, -1: not known
void portal_status_start(void);            // the generic bridge's status page
// autopair.c: an undecided bridge pairs by itself only on a direct cable
void autopair_start(bool any);
void autopair_deny(void);                  // no pod may pair: a generic bridge
bool autopair_allowed(void);               // a pod may pair now
bool autopair_shared(void);                // it may not: there is a switch
bool autopair_heard(void);                 // some device spoke since the link-up
bool autopair_pressed(void);
void autopair_button(void);                // a PAIR press during phone setup: any pod may pair until the next restart
void autopair_link(bool up);
void autopair_rx(const uint8_t *f, size_t n);
void autopair_tick(void);                  // every 250 ms while no pod is paired
// management.c: paired computers, over HTTPS
bool management_press(int64_t start_ms);   // a short PAIR press. False: no computer is asking
bool management_asked(void);               // a computer is asking now
bool management_start(void);
bool management_erase(void);               // forget them all; the caller restarts
#else
#define uplink_active() false
#define autopair_allowed() true
#endif
