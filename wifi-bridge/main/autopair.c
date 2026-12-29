// May a pod pair with this bridge by itself? An unconfigured bridge says yes only on a direct cable
// (components/bridge_core/cable.c). On a switch it becomes generic: the pod then works through it like
// any other device. A PAIR press allows any pod on the port. A generic bridge that knows no pod says no.
//
// Not started on a paired bridge, nor on a board without a setup partition: nothing is refused there.
#include "bridge.h"
#include "bridge_util.h"
#include "cable.h"
#include "uplink.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "autopair";
static cable_t cable;  // guarded by g_bridge.lock
static volatile bool active, pressed, denied;
static cable_verdict_t logged = CABLE_DOWN;

void autopair_start(bool any)
{
    // The cable is known already when a PAIR press starts this later.
    denied = false;
    pressed = any;
    active = true;
    if (any)
        ESP_LOGI(TAG, "PAIR was pressed: any pod on Ethernet may pair");
}

void autopair_deny(void)
{
    active = denied = true;
    pressed = false;
}

static cable_verdict_t verdict(cable_t *copy)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&g_bridge.lock);
    *copy = cable;
    portEXIT_CRITICAL(&g_bridge.lock);
    return cable_verdict(copy, now);
}

bool autopair_allowed(void)
{
    cable_t c;
    return !denied && (!active || pressed || verdict(&c) == CABLE_DIRECT);
}

bool autopair_heard(void)
{
    cable_t c;
    verdict(&c);
    return c.have[0];
}

bool autopair_shared(void)
{
    cable_t c;
    return active && !pressed && verdict(&c) == CABLE_SHARED;
}

bool autopair_pressed(void) { return pressed; }

void autopair_button(void)
{
    if (!active || pressed || denied)
        return;
    pressed = true;
    ESP_LOGI(TAG, "PAIR pressed: any pod on Ethernet may pair");
}

void autopair_link(bool up)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&g_bridge.lock);
    cable_link(&cable, up, now);
    portEXIT_CRITICAL(&g_bridge.lock);
}

// EMAC task, every frame.
void autopair_rx(const uint8_t *f, size_t n)
{
    if (!active || control_paired())
        return;
    uint8_t own[6];
    eth_get_mac(own);
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&g_bridge.lock);
    cable_rx(&cable, own, f, n, now);
    portEXIT_CRITICAL(&g_bridge.lock);
}

void autopair_tick(void)
{
    if (!active || denied || control_paired())
        return;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&g_bridge.lock);
    bool ping = cable_ping_due(&cable, now);
    portEXIT_CRITICAL(&g_bridge.lock);
    if (ping) {
        uint8_t own[6], f[CABLE_PING_LEN];
        eth_get_mac(own);
        cable_build_ping(own, f);
        eth_send(f, sizeof(f));
    }
    cable_t c;
    cable_verdict_t v = verdict(&c);
    if (v == logged)
        return;
    logged = v;
    char a[18], b[18];
    bu_mac_str(c.mac[0], a);
    bu_mac_str(c.mac[1], b);
    if (v == CABLE_DIRECT) {
        ESP_LOGI(TAG, "direct cable (%s): a pod may pair", c.have[0] ? a : "nothing heard yet");
        control_notify();  // pod mode: HELLO now, not at the next poll
    } else if (v == CABLE_SHARED) {
        if (c.switch_frame)
            ESP_LOGW(TAG, "switch (STP or LLDP from %s): no pairing without a PAIR press", b);
        else
            ESP_LOGW(TAG, "several devices (%s, %s): no pairing without a PAIR press", a, b);
    }
}
