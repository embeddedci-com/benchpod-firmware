// A pod can still take the bridge while phone setup is open, and after it closed. Only for a bridge
// without saved uplink settings.
//
// The bridge announces itself on Ethernet (HELLO), as in pod mode, and a pod answers with PAIR. The
// pairing itself needs the pod firmware path, so the bridge restarts: an unconfigured start waits
// for a pod first (uplink_wait_for_pod). Only a PAIR sent to this bridge counts, and only on a
// direct cable or after a PAIR press (autopair.c).
//
// The phone goes first. While one is on the setup network, for PHONE_GRACE_US after it left (phones
// drop a network without internet and come back), and after settings were submitted, the bridge sends
// no HELLO and ignores PAIR. After settings that failed it also waits until setup has closed.
#include <string.h>

#include "bridge.h"
#include "bridge_util.h"
#include "bwp_crypto.h"
#include "uplink.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define PHONE_GRACE_US 30000000LL

static volatile bool listening;  // set once: eth.c hands the frames to setup_pod_rx
static volatile bool asked;      // a pod sent PAIR (set in the EMAC task)
static volatile bool submitted;  // the phone's settings are stored, the restart follows
static bool retry, open;
static int64_t open_until, phone_until;
static uint8_t mac[6], nonce[BWP_NONCE_LEN];
static bu_hello_timer_t hello;

void setup_pod_start(bool failed, int64_t until)
{
    retry = failed;
    open = true;
    open_until = until;
    esp_fill_random(nonce, sizeof(nonce));
    // Phone setup works without Ethernet, so a failure here is not fatal.
    if (eth_start() != ESP_OK)
        ESP_LOGE("setup", "Ethernet did not start: a pod cannot take this bridge");
    eth_get_mac(mac);
    listening = true;
}

void setup_pod_submitted(void) { submitted = true; }

// EMAC task. True: phone setup is open or over on an unconfigured bridge, no frame goes further.
bool setup_pod_rx(const uint8_t *f, size_t n)
{
    bwp_msg_t m;
    const uint8_t *key;
    uint16_t len;
    if (!listening)
        return false;
    if (bwp_parse(f, n, &m) == BWP_PARSE_OK && m.type == BWP_PAIR && !memcmp(m.dst, mac, 6) &&
        bwp_find(m.body, m.body_len, BWP_T_PUBKEY, &key, &len) && len == BWP_PUBKEY_LEN)
        asked = true;
    return true;
}

static void send_hello(void)
{
    static uint8_t frame[BWP_MAX_FRAME];
    // No identity here: the pod checks it when it pairs after the restart, and the certificate
    // flag that appears then makes it pair at once.
    bwp_hello_t h = {.fw_version = esp_app_get_description()->version, .hw_rev = CONFIG_BRIDGE_HW_REV,
                     .state = BWP_ST_UNCONFIGURED, .flags = BWP_F_ETH_LINK};
    memcpy(h.bridge_mac, mac, 6);
    memcpy(h.nonce, nonce, BWP_NONCE_LEN);
    size_t n = bwp_build_hello(frame, sizeof(frame), NULL, &h);
    if (n)
        eth_send(frame, n);
}

static bool phone_first(int64_t now)
{
    if (submitted)
        return true;
    if (!open)
        return false;
    wifi_sta_list_t phones = {0};
    if (esp_wifi_ap_get_sta_list(&phones) != ESP_OK || phones.num)
        phone_until = now + PHONE_GRACE_US;
    return (retry && !autopair_pressed()) || now < phone_until;
}

void setup_pod_poll(int64_t now)
{
    if (open && now >= open_until) {
        // The radio goes off, as before, but the bridge keeps looking for a pod.
        ESP_LOGI("setup", "Phone setup closed, waiting for a pod");
        esp_wifi_stop();
        open = false;
    }
    autopair_tick();
    if (phone_first(now) || !autopair_allowed()) {
        asked = false;
        hello.link = false;  // the first HELLO goes out as soon as a pod may have the bridge
        return;
    }
    if (asked) {
        ESP_LOGI("setup", "A pod wants to pair: leaving phone setup");
        uplink_take_pod(autopair_pressed());
        return;
    }
    if (bu_hello_due(&hello, eth_link_up(), now, (int64_t)CONFIG_BRIDGE_HELLO_INTERVAL_MS * 1000))
        send_hello();
}
