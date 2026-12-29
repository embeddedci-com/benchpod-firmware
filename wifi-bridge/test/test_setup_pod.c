// Host test of main/setup_pod.c against the pod's own bridge client (stm32h563/src/wifi_bridge.c):
// when a pod takes an unconfigured bridge out of phone setup, and when the phone goes first.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bridge.h"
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
static int phones, restarts, hellos, pairs;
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
    hellos++;
    if (pod_there)
        wb_rx(&pod, f, n, now_ms);
    return ESP_OK;
}
void board_reboot(void) { restarts++; }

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
    CHECK(setup_pod_rx(f, hl + bl + tl));
}
static int pod_secret(const uint8_t mac[6], uint8_t secret[32], void *ctx)
{
    (void)mac, (void)ctx;
    memset(secret, 9, 32);
    return 0;
}

// ---- the bench
static void plug_pod(void)
{
    const wb_io_t io = {.send = pod_send, .derive_secret = pod_secret};
    wb_init(&pod, POD, &io);
    wb_set_link(&pod, true, now_ms);
    pod_there = link_up = true;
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
    run(5);
    CHECK(restarts == 1 && pairs == 1 && radio);
    CHECK(now_ms < 62000);
}
static void pod_after_setup(void)
{
    run(SETUP_S + 3600);
    CHECK(!radio && !restarts);
    plug_pod();
    run(5);
    CHECK(restarts == 1);
}
static void switch_is_no_pod(void)
{
    static const uint8_t BCAST[6] = {255, 255, 255, 255, 255, 255}, OTHER[6] = {2, 0xbb, 0, 0, 0, 2};
    uint8_t f[BWP_MAX_FRAME];
    link_up = true;
    run(10);
    CHECK(hellos == 5);
    memset(f, 0xff, 60);
    CHECK(setup_pod_rx(f, 60));                                     // other traffic
    CHECK(setup_pod_rx(f, 3));                                      // a runt
    setup_pod_rx(f, pair_frame(f, OTHER, BWP_PAIR, 32));            // PAIR for another bridge
    setup_pod_rx(f, pair_frame(f, BCAST, BWP_PAIR, 32));            // not an answer to our HELLO
    setup_pod_rx(f, pair_frame(f, BRIDGE, BWP_STATUS, 32));         // another request
    setup_pod_rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 31));           // no usable key
    setup_pod_rx(f, pair_frame(f, BRIDGE, BWP_PAIR | BWP_RESPONSE, 32));
    run(SETUP_S);
    CHECK(!restarts && !radio);
    setup_pod_rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 32));
    run(1);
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
    run(29);
    CHECK(!restarts && !hellos);
    run(5);
    CHECK(restarts == 1);
}
static void phone_joins_before_the_restart(void)
{
    uint8_t f[BWP_MAX_FRAME];
    link_up = true;
    run(3);
    setup_pod_rx(f, pair_frame(f, BRIDGE, BWP_PAIR, 32));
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
    run(5);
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

int main(int argc, char **argv)
{
    static const struct { const char *name; void (*run)(void); bool failed; } cases[] = {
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
    radio = true;
    setup_pod_start(cases[i].failed, SETUP_S * 1000000LL);
    cases[i].run();
    return failures != 0;
}
