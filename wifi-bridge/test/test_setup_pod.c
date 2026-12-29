// Host test of main/setup_pod.c and main/autopair.c (direct cable or switch) against the pod's own bridge client (stm32h563/src/wifi_bridge.c):
// when a pod takes an unconfigured bridge out of phone setup, and when the phone goes first.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bridge.h"
#include "cable.h"
#include "esp_wifi.h"
#include "uplink.h"
#include "wifi_bridge.h"

static int checks, failures;
#define CHECK(c) \
    do { \
        checks++; \
        if (!(c)) { \
            failures++; \
            printf("%s: %s:%d: failed: %s\n", name, __FILE__, __LINE__, #c); \
        } \
    } while (0)

#define SETUP_S 300
static const uint8_t POD[6] = {2, 0x11, 0x22, 0x33, 0x44, 0x55}, BRIDGE[6] = {2, 0xbb, 0, 0, 0, 1};
static const char *name;
static wb_t pod;
static bool link_up, pod_there, radio;
static int phones, restarts, hellos, pairs, pings;
static bool restart_any, paired;
bridge_t g_bridge;
static unsigned now_ms;

// ---- fakes
void esp_fill_random(void *buf, size_t n) { memset(buf, 7, n); }
const esp_app_desc_t *esp_app_get_description(void)
{
    static const esp_app_desc_t d = {.version = "0.1.10"};
    return &d;
}
esp_err_t esp_wifi_ap_get_sta_list(wifi_sta_list_t *list)
{
    list->num = phones;
    return radio ? ESP_OK : ESP_FAIL;
}
esp_err_t esp_wifi_stop(void) { radio = false; return ESP_OK; }
esp_err_t eth_start(void) { return ESP_OK; }
bool eth_link_up(void) { return link_up; }
void eth_get_mac(uint8_t mac[6]) { memcpy(mac, BRIDGE, 6); }
esp_err_t eth_send(const uint8_t *f, size_t n)
{
    if (f[12] != 0x88) {
        CHECK(n == CABLE_PING_LEN);
        pings++;
        return ESP_OK;
    }
    hellos++;
    if (pod_there)
        wb_rx(&pod, f, n, now_ms);
    return ESP_OK;
}
void uplink_take_pod(bool any)
{
    restarts++;
    restart_any = any;
}
int64_t esp_timer_get_time(void) { return (int64_t)now_ms * 1000; }
bool control_paired(void) { return paired; }
void control_notify(void) {}

// eth.c's order: autopair_rx sees each frame first
static bool rx(const uint8_t *f, size_t n)
{
    autopair_rx(f, n);
    return setup_pod_rx(f, n);
}
static void link(bool up)
{
    if (link_up != up)
        autopair_link(up);
    link_up = up;
}
static void other_device(uint8_t last)  // it says something
{
    const uint8_t f[60] = {255, 255, 255, 255, 255, 255, 2, 0xcc, 0, 0, 0, last, 8, 6};
    rx(f, sizeof(f));
}

static void pod_send(const uint8_t *head, size_t hl, const uint8_t *body, size_t bl, const uint8_t *tail,
                     size_t tl, void *ctx)
{
    (void)ctx;
    static uint8_t f[BWP_MAX_FRAME];
    memcpy(f, head, hl);
    if (bl)
        memcpy(f + hl, body, bl);
    if (tl)
        memcpy(f + hl + bl, tail, tl);
    pairs += f[17] == BWP_PAIR;
    CHECK(rx(f, hl + bl + tl));
}
static int pod_secret(const uint8_t mac[6], uint8_t secret[32], void *ctx)
{
    (void)mac, (void)ctx;
    memset(secret, 9, 32);
    return 0;
}

// ---- the bench
static void pod_talks(void)  // its DHCP
{
    static const uint8_t f[60] = {255, 255, 255, 255, 255, 255, 2, 0x11, 0x22, 0x33, 0x44, 0x55, 8, 0};
    rx(f, sizeof(f));
}
static void plug_silent_pod(void)
{
    const wb_io_t io = {.send = pod_send, .derive_secret = pod_secret};
    wb_init(&pod, POD, &io);
    wb_set_link(&pod, true, now_ms);
    pod_there = true;
    link(true);
}
static void plug_pod(void)
{
    plug_silent_pod();
    pod_talks();
}
static void run(unsigned seconds)
{
    for (unsigned end = now_ms + seconds * 1000; now_ms < end && !restarts; now_ms += 250) {
        setup_pod_poll((int64_t)now_ms * 1000);
        if (pod_there)
            wb_poll(&pod, now_ms);
    }
}
static size_t pair_frame(uint8_t *f, const uint8_t dst[6], uint8_t type, size_t key_len)
{
    static const uint8_t key[32] = {1};
    bwp_writer_t w;
    bwp_begin(&w, f, BWP_MAX_FRAME, dst, POD, type, 1);
    bwp_put(&w, BWP_T_PUBKEY, key, key_len);
    return bwp_finish(&w);
}

// ---- cases: each one runs in its own process, because setup_pod.c starts once per boot
static void pod_during_setup(void)
{
    run(60);  // no cable: nothing to say
    CHECK(!hellos && !restarts);
    plug_pod();
    run(7);
    CHECK(restarts == 1 && pairs == 1 && radio);
    CHECK(now_ms < 66000 && !restart_any);  // five seconds of listening
}
static void pod_after_setup(void)
{
    run(SETUP_S + 3600);
    CHECK(!radio && !restarts);
    plug_pod();
    run(7);
    CHECK(restarts == 1);
}
static void switch_is_no_pod(void)
{
    static const uint8_t BCAST[6] = {255, 255, 255, 255, 255, 255}, OTHER[6] = {2, 0xbb, 0, 0, 0, 2};
    uint8_t f[BWP_MAX_FRAME];
    link(true);
    run(10);
    CHECK(hellos == 3);
    memset(f, 0xff, 60);
    CHECK(rx(f, 60));                                     // other traffic
    CHECK(rx(f, 3));                                      // a runt
    rx(f, pair_frame(f, OTHER, BWP_PAIR, 32));            // PAIR for another bridge
    rx(f, pair_frame(f, BCAST, BWP_PAIR, 32));            // not an answer to our HELLO
    rx(f, pair_frame(f, BRIDGE, BWP_STATUS, 32));         // another request
    rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 31));           // no usable key
    rx(f, pair_frame(f, BRIDGE, BWP_PAIR | BWP_RESPONSE, 32));
    run(SETUP_S);
    CHECK(!restarts && !radio);
    rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 32));
    run(1);  // the same device as in the frames above: heard for long enough
    CHECK(restarts == 1);
}
static void phone_goes_first(void)
{
    phones = 1;
    run(10);
    plug_pod();
    run(100);
    CHECK(!restarts && !hellos && !pairs);
    phones = 0;  // the phone drops the network and comes back
    run(20);
    phones = 1;
    run(20);
    CHECK(!restarts && !hellos);
    phones = 0;
    run(27);
    CHECK(!restarts && !hellos);
    run(5);
    CHECK(restarts == 1);
}
static void phone_joins_before_the_restart(void)
{
    uint8_t f[BWP_MAX_FRAME];
    link(true);
    run(3);
    rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 32));
    phones = 1;
    run(10);
    phones = 0;
    run(60);  // the old PAIR is forgotten
    CHECK(!restarts);
}
static void phone_until_setup_closes(void)
{
    phones = 1;
    plug_pod();
    run(SETUP_S);
    CHECK(!restarts && radio);
    run(5);
    CHECK(restarts == 1 && !radio);
}
static void submitted_settings(void)
{
    phones = 1;
    run(10);
    setup_pod_submitted();
    phones = 0;
    plug_pod();
    run(SETUP_S + 60);
    CHECK(!restarts && !hellos);
}
static void failed_settings(void)  // the phone comes back to correct them
{
    plug_pod();
    run(SETUP_S);
    CHECK(!restarts && !hellos);
    run(5);
    CHECK(restarts == 1);
}
// After the restart the bridge shows its certificate, and the pod pairs without its 5 s wait.
static void pairs_at_once_after_the_restart(void)
{
    plug_pod();
    run(7);
    CHECK(restarts == 1 && pairs == 1);
    wb_set_link(&pod, false, now_ms);
    now_ms += 1000;
    wb_poll(&pod, now_ms);
    wb_set_link(&pod, true, now_ms);
    uint8_t f[BWP_MAX_FRAME];
    bwp_hello_t h = {.fw_version = "0.1.10", .hw_rev = "", .flags = BWP_F_ETH_LINK | BWP_F_IDENTITY, .nonce = {8}};
    memcpy(h.bridge_mac, BRIDGE, 6);
    wb_rx(&pod, f, bwp_build_hello(f, sizeof(f), NULL, &h), now_ms);
    for (int i = 0; i < 2; i++)
        wb_poll(&pod, now_ms);
    CHECK(pairs == 2);
}

// ---- direct cable or switch
static void pod_on_a_switch(void)
{
    plug_pod();
    run(1);
    other_device(1);  // first heard, before the pod
    static const uint8_t arp[60] = {255, 255, 255, 255, 255, 255, 2, 0x11, 0x22, 0x33, 0x44, 0x55, 8, 6};
    rx(arp, sizeof(arp));
    run(SETUP_S + 600);  // during setup and after it
    CHECK(!restarts && !hellos && !pairs && autopair_shared());
}
static void device_after_the_pod_asked(void)
{
    uint8_t f[BWP_MAX_FRAME];
    link(true);
    pod_talks();
    run(6);
    CHECK(hellos == 1);
    rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 32));
    other_device(1);  // before the next look at it
    run(60);
    CHECK(!restarts && hellos == 1);
}
// The bench of 2026-12-29: every port of the switch starts forwarding `late` ms after its link is up,
// and another device there broadcasts once per second. The pod must never get as far as PAIR.
static void late_switch(void)
{
    for (unsigned late = 0; late <= 4750; late += 250) {
        for (unsigned phase = 0; phase < 1000; phase += 250) {
            for (int pod_first = 0; pod_first < 2; pod_first++) {
                link(false);
                now_ms += 1000;
                hellos = pairs = pings = 0;
                plug_silent_pod();
                unsigned t0 = now_ms;
                while (now_ms - t0 < 20000) {
                    unsigned t = now_ms - t0;
                    if (t >= late && t % 1000 == phase)
                        other_device(1);
                    if (pod_first && t == late)
                        pod_talks();
                    setup_pod_poll((int64_t)now_ms * 1000);
                    wb_poll(&pod, now_ms);
                    now_ms += 250;
                }
                // With a pod that says nothing by itself one HELLO can go out: its PAIR is the second
                // device, and is refused.
                CHECK(!restarts && autopair_shared() == (pod_first || pairs));
                CHECK(!pod_first || (!hellos && !pairs));
                CHECK(hellos <= 1);
            }
        }
    }
}
static void silent_pod(void)  // a direct cable, and the pod speaks only when it is asked
{
    plug_silent_pod();
    run(5);
    CHECK(!hellos && pings == 3);
    run(1);
    CHECK(hellos == 1 && pairs && !restarts);  // the PAIR was the first frame: not yet
    run(10);
    CHECK(restarts == 1 && now_ms < 12000);
}
static void quiet_after_the_first_frame(void)
{
    link(true);
    run(4);
    pod_talks();
    now_ms += 2999;
    CHECK(autopair_listening());
    now_ms++;
    CHECK(autopair_allowed());
}
static void another_cable(void)
{
    link(true);
    other_device(1);
    other_device(2);
    run(10);
    CHECK(autopair_shared());
    link(false);
    run(1);
    CHECK(!autopair_shared() && !autopair_allowed());
    plug_pod();
    run(7);
    CHECK(restarts == 1);
}
static void shared_before_the_restart(void)
{
    plug_pod();  // the switch is still there, only the pod has spoken so far
    run(60);
    CHECK(!restarts && !hellos && !pings);
    link(false);
    plug_pod();
    run(7);
    CHECK(restarts == 1);
}
static void button_on_a_switch(void)
{
    plug_pod();
    other_device(1);
    other_device(2);
    phones = 1;
    run(5);
    autopair_button();
    run(5);
    CHECK(!restarts && !hellos);  // a phone still goes first
    phones = 0;
    run(35);
    CHECK(restarts == 1 && restart_any);
}
static void button_after_failed_settings(void)
{
    plug_pod();
    run(10);
    CHECK(!restarts);
    autopair_button();
    run(2);
    CHECK(restarts == 1 && restart_any);
}
static void pressed_before_the_restart(void)
{
    plug_pod();
    other_device(1);
    CHECK(autopair_allowed() && !autopair_shared());  // no listening either
    run(1);
    CHECK(restarts == 1);
}
static void pod_mode(void)  // what control.c and uplink.c ask during the 12 s wait
{
    CHECK(!autopair_allowed() && !autopair_shared());  // no link
    link(true);
    CHECK(autopair_listening());
    now_ms += 4999;
    autopair_tick();
    CHECK(!autopair_allowed() && autopair_listening() && pings == 1);
    now_ms++;
    CHECK(autopair_allowed() && !autopair_listening());
    paired = true;  // from now on the switch does not matter
    other_device(1);
    other_device(2);
    CHECK(!autopair_shared());
    paired = false;
    other_device(1);
    other_device(2);
    CHECK(autopair_shared() && !autopair_allowed());
    autopair_button();
    CHECK(!autopair_shared() && autopair_allowed());
}
static bool shared_by(const uint8_t dst5, const uint8_t *src, uint16_t type)
{
    static cable_t c;
    cable_init(&c, false);
    cable_link(&c, true, 0);
    uint8_t f[60] = {1, 0x80, 0xc2, 0, 0, dst5};
    memcpy(f + 6, src, 6);
    f[12] = type >> 8, f[13] = (uint8_t)type;
    cable_rx(&c, BRIDGE, f, sizeof(f), 0);
    CHECK(!c.have[0] || !c.shared);
    return cable_verdict(&c, CABLE_LISTEN_US) == CABLE_SHARED;
}
static void cable_rules(void)
{
    CHECK(shared_by(0x00, POD, 0x0026));   // STP
    CHECK(shared_by(0x0e, POD, 0x88cc));   // LLDP
    CHECK(!shared_by(0x0f, POD, 0x88b6));  // the pod's EMI test stream
    CHECK(!shared_by(0x01, POD, 0x8808));  // pause
    cable_t c;
    cable_init(&c, false);
    cable_link(&c, true, 0);
    // The pod, our own frames coming back, and sources no device has.
    const uint8_t src[][6] = {{2, 0x11, 0x22, 0x33, 0x44, 0x55}, {2, 0xbb, 0, 0, 0, 1}, {0}, {1, 2, 3, 4, 5, 6}};
    for (int i = 0; i < 4; i++) {
        uint8_t f[60] = {255, 255, 255, 255, 255, 255};
        memcpy(f + 6, src[i], 6);
        cable_rx(&c, BRIDGE, f, sizeof(f), 0);
        cable_rx(&c, BRIDGE, f, 13, 0);
    }
    CHECK(cable_verdict(&c, CABLE_LISTEN_US) == CABLE_DIRECT);
    // The ping: its ICMPv6 checksum adds up, and it comes from fe80::bb:00ff:fe00:1.
    uint8_t p[CABLE_PING_LEN];
    cable_build_ping(BRIDGE, p);
    uint32_t sum = 8 + 58;
    for (int i = 22; i < CABLE_PING_LEN; i += 2)
        sum += (uint32_t)(p[i] << 8 | p[i + 1]);
    while (sum >> 16)
        sum = (sum & 0xffff) + (sum >> 16);
    CHECK(sum == 0xffff);
    const uint8_t ll[16] = {0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0xbb, 0, 0xff, 0xfe, 0, 0, 1};
    CHECK(!memcmp(p + 22, ll, 16) && !memcmp(p + 6, BRIDGE, 6));
    CHECK(p[12] == 0x86 && p[13] == 0xdd && p[19] == 8 && p[53] == 1);
}

int main(int argc, char **argv)
{
    static const struct { const char *name; void (*run)(void); bool failed; } cases[] = {
        {"a pod on a switch", pod_on_a_switch, false},
        {"a device after the pod asked", device_after_the_pod_asked, false},
        {"a switch that forwards late", late_switch, false},
        {"a silent pod", silent_pod, false},
        {"quiet after the first frame", quiet_after_the_first_frame, false},
        {"another cable", another_cable, false},
        {"switch before the restart", shared_before_the_restart, false},
        {"PAIR pressed on a switch", button_on_a_switch, false},
        {"PAIR pressed after failed settings", button_after_failed_settings, true},
        {"PAIR pressed before the restart", pressed_before_the_restart, false},
        {"pod mode", pod_mode, false},
        {"cable rules", cable_rules, false},
        {"pod during setup", pod_during_setup, false},
        {"pod after setup", pod_after_setup, false},
        {"a switch is no pod", switch_is_no_pod, false},
        {"phone goes first", phone_goes_first, false},
        {"phone joins before the restart", phone_joins_before_the_restart, false},
        {"phone until setup closes", phone_until_setup_closes, false},
        {"submitted settings", submitted_settings, false},
        {"failed settings", failed_settings, true},
        {"pairs at once after the restart", pairs_at_once_after_the_restart, false},
    };
    const int n = sizeof(cases) / sizeof(cases[0]);
    if (argc < 2) {
        int bad = 0;
        for (int i = 0; i < n; i++) {
            char cmd[512];
            fflush(stdout);
            snprintf(cmd, sizeof(cmd), "'%s' %d", argv[0], i);
            bad += system(cmd) != 0;
        }
        printf("setup_pod: %d cases, %d failures\n", n, bad);
        return bad != 0;
    }
    int i = atoi(argv[1]);
    if (i < 0 || i >= n)
        return 2;
    name = cases[i].name;
    CHECK(!setup_pod_rx((const uint8_t[60]){0}, 60));  // not in setup: the uplink's frame
    CHECK(autopair_allowed() && !autopair_shared());   // not started: nothing is refused
    autopair_button();
    CHECK(!autopair_pressed());
    radio = true;
    autopair_start(cases[i].run == shared_before_the_restart, cases[i].run == pressed_before_the_restart);
    setup_pod_start(cases[i].failed, SETUP_S * 1000000LL);
    cases[i].run();
    return failures != 0;
}
