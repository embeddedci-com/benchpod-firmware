// A simulated bench for the bridge's mode: main/mode.c, autopair.c, control.c and creds.c as they are, on a
// fake ESP-IDF, with the pod's own client (stm32h563/src/wifi_bridge.c) on the cable. Every start of the
// bridge is a new process, so only what is in the (shared) NVS survives a restart. Time is simulated.
#ifndef _GNU_SOURCE
#define _GNU_SOURCE  // MAP_ANONYMOUS
#endif
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include "bridge.h"
#include "bwp_crypto.h"
#include "bwp_id.h"
#include "fwsig.h"
#include "mode.h"
#include "freertos/queue.h"
#include "uplink.h"
#include "wifi_bridge.h"

#define STEP_MS 50
#define BOOT_MS 1500  // a restart: the link is down this long
static const uint8_t BRIDGE[6] = {2, 0xbb, 0, 0, 0, 1};

typedef struct { char ns[12], key[12]; bool used; uint16_t len; uint8_t data[200]; } cell_t;
typedef struct { unsigned at; void (*run)(void); } step_t;

// ---- the world outside one start of the bridge
typedef struct {
    unsigned now;
    cell_t nvs[24];
    int writes, power_fails_at;    // the power fails at this NVS write (0: never)
    wb_t pod;
    int others_on;                 // other devices on the cable
    bool pod_on, label, uplink, setup, online;
    uint8_t failed;
    char lost[33];
    int pod_nr, phones, restarts, hellos, hellos_unpaired;
    unsigned rand;
    uint8_t mode, wifi, hello_mode, hello_flags, reply;  // reply: the bridge's last answer to a request, 99: none
    char ssid[33];
    step_t steps[12];
    int next, checks, failures;
    const char *name;
} world_t;
static world_t *w;
static void dump(void);
#define CHECK(c) \
    do { \
        w->checks++; \
        if (!(c)) { \
            w->failures++; \
            printf("%s, %u s: %s:%d: failed: %s\n", w->name, w->now / 1000, __FILE__, __LINE__, #c); \
            dump(); \
        } \
    } while (0)

// ---- fake ESP-IDF
bridge_t g_bridge;
int64_t esp_timer_get_time(void);
static unsigned boot_at;
int64_t esp_timer_get_time(void) { return (int64_t)(w->now - boot_at) * 1000; }
void esp_fill_random(void *buf, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        w->rand = w->rand * 1103515245 + 12345;
        ((uint8_t *)buf)[i] = (uint8_t)(w->rand ^ w->rand >> 16);
    }
}
const esp_app_desc_t *esp_app_get_description(void)
{
    static const esp_app_desc_t d = {.version = "0.1.10"};
    return &d;
}
static const esp_partition_t part = {"setup"};
const esp_partition_t *esp_partition_find_first(int type, int subtype, const char *l)
{
    (void)type, (void)subtype, (void)l;
    return w->label ? &part : NULL;
}
esp_err_t esp_partition_read(const esp_partition_t *p, size_t off, void *out, size_t n)
{
    (void)p, (void)off;
    memcpy(out, "BPS1abcdef0123456789abcdef0123", n);
    return ESP_OK;
}
static const char *spaces[8];
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h)
{
    (void)mode;
    for (int i = 1; i < 8; i++)
        if (!spaces[i] || !strcmp(spaces[i], ns)) {
            spaces[i] = ns;
            *h = i;
            return ESP_OK;
        }
    abort();
}
void nvs_close(nvs_handle_t h) { (void)h; }
static cell_t *cell(nvs_handle_t h, const char *key, bool make)
{
    cell_t *f = NULL;
    for (int i = 0; i < 24; i++) {
        cell_t *c = &w->nvs[i];
        if (c->used && !strcmp(c->ns, spaces[h]) && !strcmp(c->key, key))
            return c;
        if (!c->used && !f)
            f = c;
    }
    if (make) {
        if (!f)
            abort();
        snprintf(f->ns, sizeof(f->ns), "%s", spaces[h]);
        snprintf(f->key, sizeof(f->key), "%s", key);
    }
    return make ? f : NULL;
}
static void before_write(void)
{
    if (++w->writes == w->power_fails_at) {
        w->restarts++;
        _exit(0);
    }
}
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t n)
{
    before_write();
    cell_t *c = cell(h, key, true);
    if (n > sizeof(c->data))
        abort();
    memcpy(c->data, data, n);
    c->len = (uint16_t)n;
    c->used = true;
    return ESP_OK;
}
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *n)
{
    cell_t *c = cell(h, key, false);
    if (!c)
        return ESP_ERR_NVS_NOT_FOUND;
    if (out && *n < c->len)
        return ESP_FAIL;
    if (out)
        memcpy(out, c->data, c->len);
    *n = c->len;
    return ESP_OK;
}
esp_err_t nvs_set_str(nvs_handle_t h, const char *key, const char *s) { return nvs_set_blob(h, key, s, strlen(s) + 1); }
esp_err_t nvs_get_str(nvs_handle_t h, const char *key, char *out, size_t *n) { return nvs_get_blob(h, key, out, n); }
esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t v) { return nvs_set_blob(h, key, &v, 1); }
esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *v)
{
    size_t n = 1;
    return nvs_get_blob(h, key, v, &n);
}
esp_err_t nvs_erase_key(nvs_handle_t h, const char *key)
{
    cell_t *c = cell(h, key, false);
    if (!c)
        return ESP_ERR_NVS_NOT_FOUND;
    before_write();
    c->used = false;
    return ESP_OK;
}
esp_err_t nvs_erase_all(nvs_handle_t h)
{
    before_write();
    for (int i = 0; i < 24; i++)
        if (w->nvs[i].used && !strcmp(w->nvs[i].ns, spaces[h]))
            w->nvs[i].used = false;
    return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t h) { (void)h; return ESP_OK; }
static bool stored(const char *ns, const char *key)
{
    for (int i = 0; i < 24; i++)
        if (w->nvs[i].used && !strcmp(w->nvs[i].ns, ns) && !strcmp(w->nvs[i].key, key))
            return true;
    return false;
}

// The control task is a thread that runs only while the main one waits for it.
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static bool control_turn, control_runs;
static struct { uint8_t item[16][64]; size_t size; int n; } queue;
static unsigned restart_at;
static void hand_over(bool to_control)
{
    control_turn = to_control;
    pthread_cond_broadcast(&cv);
    while (control_turn == to_control)
        pthread_cond_wait(&cv, &mu);
}
QueueHandle_t xQueueCreate(int n, size_t size)
{
    (void)n;
    queue.size = size;
    return &queue;
}
int xQueueSend(QueueHandle_t q, const void *item, unsigned wait)
{
    (void)q, (void)wait;
    if (queue.n == 16)
        return 0;
    memcpy(queue.item[queue.n++], item, queue.size);
    return pdTRUE;
}
int xQueueReceive(QueueHandle_t q, void *item, unsigned wait)
{
    (void)q;
    unsigned until = w->now + wait;
    while (!queue.n && w->now < until)
        hand_over(false);
    if (!queue.n)
        return 0;
    memcpy(item, queue.item[0], queue.size);
    memmove(queue.item[0], queue.item[1], sizeof(queue.item[0]) * (size_t)--queue.n);
    return pdTRUE;
}
static void (*control_fn)(void *);
static void *control_thread(void *arg)
{
    pthread_mutex_lock(&mu);
    while (!control_turn)
        pthread_cond_wait(&cv, &mu);
    control_fn(arg);
    return NULL;
}
int xTaskCreate(void (*fn)(void *), const char *name, unsigned stack, void *arg, int prio, void *handle)
{
    (void)stack, (void)prio, (void)handle, (void)arg;
    if (!strcmp(name, "control")) {
        pthread_t t;
        control_fn = fn;
        control_runs = true;
        if (pthread_create(&t, NULL, control_thread, NULL))
            abort();
    } else if (!strcmp(name, "restart")) {
        restart_at = w->now + 500;
    }  // "mode": the loop below calls mode_poll itself
    return pdPASS;
}
void vTaskDelay(unsigned ticks) { (void)ticks; }
static int held;  // the lock: given back every time, and never held into portal_close
SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void) { return &held; }
void xSemaphoreTakeRecursive(SemaphoreHandle_t s, unsigned wait) { (void)s, (void)wait; held++; }
void xSemaphoreGiveRecursive(SemaphoreHandle_t s) { (void)s; held--; }

// ---- the rest of the bridge
void board_reboot(void)
{
    w->restarts++;
    _exit(0);
}
static bool link_up;
bool eth_link_up(void) { return link_up; }
void eth_get_mac(uint8_t mac[6]) { memcpy(mac, BRIDGE, 6); }
esp_err_t eth_send(const uint8_t *f, size_t n)
{
    if (!link_up)
        return ESP_FAIL;
    bwp_msg_t m;
    if (bwp_parse(f, n, &m) == BWP_PARSE_OK && m.type == BWP_HELLO) {
        w->hellos++;
        w->hello_mode = 0;
        bwp_get_u8(m.body, m.body_len, BWP_T_MODE, &w->hello_mode);
        bwp_get_u8(m.body, m.body_len, BWP_T_FLAGS, &w->hello_flags);
        w->hellos_unpaired += !(w->hello_flags & BWP_F_PAIRED);
    }
    if (w->pod_on)
        wb_rx(&w->pod, f, n, w->now);
    return ESP_OK;
}
bool ota_active(void) { return false; }
bool ota_pending_verify(void) { return false; }
void ota_confirm(void) {}
void ota_poll(void) {}
void ota_abort(void) {}
bwp_result_t ota_sig(uint32_t o, const uint8_t *d, size_t n, const char **msg) { (void)o, (void)d, (void)n, (void)msg; return BWP_E_BUSY; }
bwp_result_t ota_begin(uint32_t size, const uint8_t *sig, size_t n, const char **msg) { (void)size, (void)sig, (void)n, (void)msg; return BWP_E_BUSY; }
bwp_result_t ota_data(uint32_t o, const uint8_t *d, size_t n, uint32_t *x, const char **msg) { (void)o, (void)d, (void)n, (void)x, (void)msg; return BWP_E_BUSY; }
bwp_result_t ota_end(const char **msg) { (void)msg; return BWP_E_BUSY; }
const uint8_t (*ota_trusted_keys(size_t *n))[32] { *n = 0; return NULL; }
fwsig_result_t fwsig_check_bridge_id(const uint8_t cert[FWSIG_LEN], const uint8_t id[32], const uint8_t (*keys)[32], size_t n)
{
    (void)cert, (void)id, (void)keys, (void)n;
    return FWSIG_OK;
}
const char *fwsig_result_str(fwsig_result_t r) { (void)r; return ""; }
void wifi_pod_back(void) {}
void wifi_pod_mac_changed(void) {}
void wifi_creds_changed(void) {}
bwp_result_t wifi_scan(bwp_ap_t *aps, size_t max, size_t *n) { (void)aps, (void)max; *n = 0; return BWP_OK; }
bool bridge_pod_mac(uint8_t mac[6])
{
    memcpy(mac, g_bridge.fwd.pod_mac, 6);
    return g_bridge.fwd.pod_known;
}
uint8_t wifi_state(void) { return w->wifi; }
bool uplink_active(void) { return w->uplink; }
bool uplink_online(void) { return w->online; }
uint8_t bridge_flags(void)
{
    char ssid[33], pass[65];
    size_t n;
    return (uint8_t)(BWP_F_ETH_LINK | (control_paired() ? BWP_F_PAIRED : 0) | BWP_F_IDENTITY |
                     (mode_setup_open() ? BWP_F_SETUP : 0) |
                     (uplink_active() || creds_load(ssid, &n, pass) ? BWP_F_CONFIGURED : 0));
}
void bridge_status(bwp_status_t *s)
{
    memset(s, 0, sizeof(*s));
    s->state = wifi_state();
    s->flags = bridge_flags();
    snprintf(s->ssid, sizeof(s->ssid), "%s", w->ssid);
}
bool bridge_factory_reset(void) { mode_erasing(true); return creds_clear() == ESP_OK && pairkey_clear() == ESP_OK && mode_erase(); }
static bool portal;
void portal_start(uint8_t failed, const char *ssid) { portal = true; w->failed = failed; strcpy(w->lost, ssid); }
void portal_close(void) { CHECK(!held); portal = false; }
int portal_phones(void) { return w->phones; }

// ---- the networks in range, and the station
static unsigned join_from;
static char joining[100];
static bool network(const char *ssid, const char *pass)
{
    return (!strcmp(ssid, "home") && !strcmp(pass, "password1")) || (!strcmp(ssid, "new") && !strcmp(pass, "password2"));
}
static void station(void)
{
    char id[100] = "", ssid[33] = "", pass[65] = "";
    size_t n;
    uplink_config_t c;
    uint8_t mac[6];
    bool have = w->uplink ? mode_wifi(&c) : creds_load(ssid, &n, pass);
    if (w->uplink) {
        snprintf(ssid, sizeof(ssid), "%s", c.ssid);
        snprintf(pass, sizeof(pass), "%s", c.pass);
    }
    snprintf(w->ssid, sizeof(w->ssid), "%s", ssid);
    if (!have || mode_setup_open()) {
        w->wifi = BWP_ST_UNCONFIGURED;
        joining[0] = 0;
        return;
    }
    CHECK(!portal);  // the radio is the station's now
    if (!w->uplink && !bridge_pod_mac(mac)) {
        w->wifi = BWP_ST_WAIT_POD;
        return;
    }
    snprintf(id, sizeof(id), "%s/%s", ssid, pass);
    if (strcmp(id, joining)) {
        strcpy(joining, id);
        join_from = w->now;
    }
    unsigned t = w->now - join_from;
    bool known = !strcmp(ssid, "home") || !strcmp(ssid, "new");
    w->online = w->uplink && !strcmp(ssid, "no-dhcp");
    // A bridge that cannot join tries again and again: every other second it says "joining".
    w->wifi = t < 2000 || w->online       ? BWP_ST_JOINING
              : network(ssid, pass)       ? BWP_ST_CONNECTED
              : t / 1000 % 2 && t < 59000 ? BWP_ST_JOINING
              : known                     ? BWP_ST_AUTH_FAILED
                                          : BWP_ST_NO_AP;
    if (w->uplink && mode_on_trial() && (w->wifi == BWP_ST_CONNECTED || t >= 60000))
        mode_trial_result(w->wifi == BWP_ST_CONNECTED);
}

// ---- the pod, and another device on a switch
static void pod_send(const uint8_t *head, size_t hl, const uint8_t *body, size_t bl, const uint8_t *tail, size_t tl,
                     void *ctx)
{
    (void)ctx;
    if (!link_up)
        return;
    uint8_t *f = malloc(BWP_MAX_FRAME);
    memcpy(f, head, hl);
    if (bl)
        memcpy(f + hl, body, bl);
    if (tl)
        memcpy(f + hl + bl, tail, tl);
    autopair_rx(f, hl + bl + tl);
    control_rx(f, hl + bl + tl);
}
static int pod_secret(const uint8_t mac[6], uint8_t secret[32], void *ctx)
{
    (void)mac, (void)ctx;
    memset(secret, 9 + w->pod_nr, 32);
    return 0;
}
static bool pod_cert(const uint8_t cert[BWP_ID_CERT_LEN], const uint8_t id[BWP_ID_PUB_LEN], void *ctx)
{
    (void)cert, (void)id, (void)ctx;
    return true;
}
static int pod_random(uint8_t *b, size_t n, void *ctx) { (void)ctx; memset(b, 3, n); return 0; }
static const wb_io_t pod_io = {.send = pod_send, .derive_secret = pod_secret, .check_cert = pod_cert, .random = pod_random};
static void pod_mac(uint8_t mac[6]) { memcpy(mac, (uint8_t[]){2, 0x11, 0x22, 0x33, 0x44, (uint8_t)(0x50 + w->pod_nr)}, 6); }
static void talks(uint8_t last)
{
    uint8_t f[60] = {255, 255, 255, 255, 255, 255, 2, 0xcc, 0, 0, 0, last, 8, 6};
    if (link_up)
        autopair_rx(f, sizeof(f));
}
static void pod_talks(void)
{
    uint8_t f[60] = {255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 0, 0, 8, 0};
    pod_mac(f + 6);
    if (link_up)
        autopair_rx(f, sizeof(f));
}

// ---- one start of the bridge, until it restarts or the time is over
static void boot(unsigned end)
{
    boot_at = w->now;
    w->now += 500;
    w->wifi = 0;
    w->uplink = mode_boot();
    uint8_t key[32], pub[32];
    if (!w->uplink || pairkey_load(key, pub) || mode_current() == MODE_UNDECIDED)
        control_start();
    mode_start();
    pthread_mutex_lock(&mu);
    for (; w->now < end; w->now += STEP_MS) {
        while (w->steps[w->next].run && w->steps[w->next].at <= w->now)
            w->steps[w->next++].run();
        bool cable = w->pod_on || w->others_on;
        if (cable != link_up) {
            link_up = cable;
            autopair_link(cable);
            control_notify();
            if (!cable)
                l2fwd_link_down(&g_bridge.fwd);
        }
        wb_set_link(&w->pod, link_up && w->pod_on, w->now);
        if (w->now % 1000 == 0) {
            if (w->others_on)
                talks(1);
            if (w->others_on > 1)
                talks(2);
            if (w->pod_on && w->now % 5000 == 0)
                pod_talks();
        }
        if (w->pod_on)
            wb_poll(&w->pod, w->now);
        wb_req_state_t rs = wb_request_state(&w->pod);
        if (rs == WB_REQ_DONE || rs == WB_REQ_TIMEOUT) {
            w->reply = rs == WB_REQ_DONE ? wb_request_reply(&w->pod)->result : 98;
            wb_request_release(&w->pod);
        }
        station();
        if (control_runs)
            hand_over(true);
        if (w->now % 250 == 0)
            mode_poll(esp_timer_get_time());
        w->mode = mode_current();
        w->setup = mode_setup_open();
        CHECK(portal == w->setup || w->now == boot_at + 500);
        CHECK(!held);
        if (restart_at && w->now >= restart_at)
            board_reboot();
    }
    _exit(9);
}

// ---- actions
static void plug_pod(void)
{
    uint8_t mac[6];
    pod_mac(mac);
    wb_init(&w->pod, mac, &pod_io);
    w->pod_on = true;
}
static void unplug(void) { w->pod_on = false, w->others_on = 0; }
static void plug_switch(void) { w->others_on = 2; }
static void plug_computer(void) { w->others_on = 1; }
static void other_pod(void) { w->pod_nr++; plug_pod(); }
static void phone_joins(void) { w->phones = 1; }
static void phone_goes(void) { w->phones = 0; }
static bool saves(const char *ssid, const char *pass)
{
    uplink_config_t c = {0};
    strcpy(c.ssid, ssid);
    strcpy(c.pass, pass);
    CHECK(portal);
    bool ok = portal && mode_phone_save(&c);
    if (ok)
        restart_at = w->now + 700;
    return ok;
}
static void phone_saves_home(void) { CHECK(saves("home", "password1")); w->phones = 0; }
static void phone_saves_new(void) { CHECK(saves("new", "password2")); w->phones = 0; }
static void phone_saves_wrong(void) { CHECK(saves("new", "wrong-password")); w->phones = 0; }
static void pair_pressed(void) { mode_button(); }
static void pair_held(void) { CHECK(bridge_factory_reset()); board_reboot(); }
static void erased_late(void) { CHECK(bridge_factory_reset()); restart_at = w->now + 20000; }
static void power_cycle(void) { board_reboot(); }
static void ask(uint8_t type, const uint8_t *t, size_t n)
{
    w->reply = 99;
    int r = wb_request(&w->pod, type, t, n, 1000, w->now);
    if (r == -1)
        w->steps[--w->next].at = w->now + STEP_MS;  // busy with its own request: again
    else
        CHECK(r == 0);
}
static void pod_sets_generic(void) { ask(BWP_SET_MODE, (uint8_t[]){BWP_T_MODE, 0, 1, BWP_MODE_GENERIC}, 4); }
static void pod_sets_pod(void) { ask(BWP_SET_MODE, (uint8_t[]){BWP_T_MODE, 0, 1, BWP_MODE_POD}, 4); }
static void pod_clears_wifi(void) { ask(BWP_CLEAR_WIFI, NULL, 0); }
static void pod_resets(void) { ask(BWP_FACTORY_RESET, NULL, 0); }
static void set_wifi(const char *ssid, const char *pass)
{
    static const uint8_t nonce[BWP_SEAL_NONCE_LEN] = {5};
    w->reply = 99;
    int r = wb_request_set_wifi(&w->pod, ssid, pass, nonce, 1000, w->now);
    if (r == -1)
        w->steps[--w->next].at = w->now + STEP_MS;
    else
        CHECK(r == 0);
}
static void pod_sets_wifi(void) { set_wifi("home", "password1"); }
static void pod_sets_new(void) { set_wifi("new", "password2"); }
static void pod_sets_wrong(void) { set_wifi("new", "wrong-password"); }
static void answered_ok(void)
{
    CHECK(w->reply == BWP_OK);
}
static void answered_busy(void)
{
    CHECK(w->reply == BWP_E_BUSY);
}
static void computer_asks_pod(void) { CHECK(w->uplink && mode_try_pod()); restart_at = w->now + 700; }
static void computer_says_generic(void) { CHECK(w->uplink && mode_stay_generic()); }
static void no_restart_so_far(void) { CHECK(w->restarts == 0); }
static void in_setup(void) { CHECK(w->setup && portal); }
static void in_setup_failed(void) { CHECK(w->setup && w->failed == SETUP_PASSWORD && !strcmp(w->lost, "new")); }
static void in_setup_not_found(void) { CHECK(w->setup && w->failed == SETUP_NOT_FOUND && !strcmp(w->lost, "elsewhere")); }
static void in_setup_no_address(void) { CHECK(w->setup && w->failed == SETUP_NO_ADDRESS && !strcmp(w->lost, "no-dhcp")); }
static void in_setup_asked(void) { CHECK(w->setup && !w->failed && !w->lost[0]); }
static void phone_saves_elsewhere(void) { CHECK(saves("elsewhere", "password1")); w->phones = 0; }
static void phone_saves_no_dhcp(void) { CHECK(saves("no-dhcp", "password1")); w->phones = 0; }
static void not_in_setup(void) { CHECK(!w->setup); }
static void wrong_password(void) { CHECK(w->mode == MODE_POD && (w->wifi == BWP_ST_AUTH_FAILED || w->wifi == BWP_ST_JOINING)); }
static void not_uplink(void) { CHECK(!w->uplink); }
static void uplink(void) { CHECK(w->uplink); }
static bool pod_knows(uint8_t mode, uint8_t state);
static void pod_sees_setup(void) { CHECK(pod_knows(BWP_MODE_POD, BWP_ST_UNCONFIGURED) && (w->hello_flags & BWP_F_SETUP)); }
static void phone_saves_if_open(void) { if (portal) phone_saves_new(); }
static void wrong_by_phone(void) { portal ? phone_saves_wrong() : (w->steps[--w->next].at = w->now + 3000, mode_button()); }

static void clean(const char *name)
{
    int c = w->checks, f = w->failures;
    memset(w, 0, sizeof(*w));
    w->checks = c, w->failures = f, w->name = name, w->label = true, w->rand = 7;
    w->nvs[0] = (cell_t){.ns = "bridge", .key = "idcert", .used = true, .len = 128};
}
static void go(const step_t *steps, unsigned seconds)
{
    if (steps)
        for (w->next = 0; w->next < 12; w->next++) {
            w->steps[w->next] = steps[w->next];
            if (!steps[w->next].run)
                break;
            w->steps[w->next].at = w->now + steps[w->next].at * 1000;
        }
    w->next = 0;
    unsigned end = w->now + seconds * 1000;
    while (w->now < end) {
        fflush(stdout);
        pid_t p = fork();
        if (!p)
            boot(end);
        int st = 0;
        waitpid(p, &st, 0);
        if (!WIFEXITED(st) || (WEXITSTATUS(st) != 0 && WEXITSTATUS(st) != 9)) {
            printf("%s, %u s: the bridge crashed (%d)\n", w->name, w->now / 1000, st);
            w->failures++;
            return;
        }
        if (WEXITSTATUS(st) == 9)
            return;
        // The link drops, and the pod sees it.
        wb_set_link(&w->pod, false, w->now);
        w->now += BOOT_MS - w->now % 50;
        w->uplink = false;
        w->phones = 0;
    }
}
#define GO(seconds, ...) go((const step_t[12]){__VA_ARGS__}, seconds)

static bool pod_knows(uint8_t mode, uint8_t state)
{
    wb_info_t i;
    wb_get_info(&w->pod, w->now, &i);
    return i.present && i.paired && i.genuine && i.state == state && w->hello_mode == mode;
}
static bool is_pod(const char *ssid)
{
    return w->mode == MODE_POD && !w->uplink && !w->setup && w->wifi == BWP_ST_CONNECTED && !strcmp(w->ssid, ssid) &&
           pod_knows(BWP_MODE_POD, BWP_ST_CONNECTED) && stored("bridge", "ssid") && !stored("uplink", "saved") &&
           !stored("uplink", "trial");
}
static bool is_generic(const char *ssid)
{
    return w->mode == MODE_GENERIC && w->uplink && w->wifi == BWP_ST_CONNECTED && !strcmp(w->ssid, ssid) &&
           stored("uplink", "saved") && !stored("bridge", "pass") && !stored("uplink", "trial");
}
static void start_as_pod(const char *name)
{
    clean(name);
    GO(60, {0, plug_pod}, {20, pod_sets_wifi});
    CHECK(is_pod("home"));
    w->restarts = 0;
}
static void start_as_generic(const char *name)  // that never met a pod
{
    clean(name);
    GO(60, {0, plug_switch}, {10, phone_saves_home});
    CHECK(is_generic("home"));
    unplug();
    w->restarts = 0;
}

// ---- mode_plan alone: every state it can find
static void plans(void)
{
    clean("plans");
    for (unsigned i = 0; i < 4 * 3 * 32; i++) {
        mode_state_t s = {.mode = i & 3, .open = i / 4 % 3, .try_pod = i / 12 & 1,
                          .paired = i / 12 & 2, .pod_wifi = i / 12 & 4, .saved = i / 12 & 8, .trial = i / 12 & 16};
        mode_plan_t p = mode_plan(&s);
        CHECK(p.mode != MODE_NONE && (p.mode == MODE_POD) == (s.paired && p.mode != MODE_GENERIC));
        CHECK(s.mode != MODE_GENERIC || p.mode == MODE_GENERIC);
        CHECK(!p.setup || (!p.uplink && !p.trial && !p.try_pod));
        CHECK(p.setup || p.settings || p.trial);  // never a bridge that can do nothing
        // What is stored after it: settings are never lost, and only one mode has some.
        bool saved = (s.saved || p.pod_to_saved) && !p.drop_saved, pod = (s.pod_wifi || p.saved_to_pod) && !p.drop_pod_wifi;
        CHECK((saved || pod) == (s.saved || s.pod_wifi));
        CHECK(p.mode != MODE_GENERIC || !pod);
        CHECK(p.mode != MODE_POD || !saved);
        // Doing it twice (a power loss after the moves) changes nothing more.
        mode_state_t again = s;
        again.saved = saved, again.pod_wifi = pod;
        if (p.store_mode)
            again.mode = p.mode;
        mode_plan_t q = mode_plan(&again);
        CHECK(q.mode == p.mode && q.uplink == p.uplink && q.setup == p.setup && !q.store_mode && !q.saved_to_pod &&
              !q.pod_to_saved && !q.drop_saved && !q.drop_pod_wifi);
    }
}

static void first_setup(void)
{
    // The phone stays on the setup network the whole time: pairing goes on behind it.
    for (unsigned at = 2; at <= 40; at += 1) {
        clean("first setup by phone, pod on the cable");
        GO(at + 40, {0, plug_pod}, {1, phone_joins}, {at, phone_saves_home});
        CHECK(is_pod("home"));
    }
    clean("first setup, pairing does not disturb the phone");
    GO(60, {0, plug_pod}, {1, phone_joins}, {59, no_restart_so_far}, {59, in_setup});
    CHECK(w->mode == MODE_POD && pod_knows(BWP_MODE_POD, BWP_ST_UNCONFIGURED) && (w->hello_flags & BWP_F_SETUP));

    clean("first setup from the pod");
    GO(60, {0, plug_pod}, {1, phone_joins}, {20, pod_sets_wifi}, {21, answered_ok}, {30, no_restart_so_far});
    CHECK(is_pod("home"));

    clean("the setup network stays open");
    GO(4 * 3600, {3600, plug_pod});
    CHECK(w->setup && w->restarts == 0 && w->mode == MODE_POD);

    clean("a pod that comes late");
    GO(60, {30, plug_pod}, {45, phone_saves_home});
    CHECK(is_pod("home"));
}
static void before_the_cable(void)
{
    clean("set up first, then a pod");
    GO(200, {5, phone_saves_home}, {60, plug_pod});
    CHECK(is_pod("home"));

    clean("set up first, then a switch, then a pod");
    GO(400, {5, phone_saves_home}, {60, plug_switch}, {100, unplug}, {110, plug_pod});
    CHECK(is_generic("home") && w->hellos == 0);

    clean("set up first, then a computer, then a pod");
    GO(400, {5, phone_saves_home}, {60, plug_computer}, {100, unplug}, {110, plug_pod});
    CHECK(is_generic("home") && w->hellos <= 8);

    clean("set up first, then a switch with a pod");
    GO(200, {5, phone_saves_home}, {60, plug_switch}, {60, plug_pod});
    CHECK(is_generic("home") && w->hellos == 0);

    clean("set up first, then a computer says generic");
    GO(200, {5, phone_saves_home}, {40, computer_says_generic}, {60, plug_pod});
    CHECK(is_generic("home") && w->hellos == 0);

    clean("set up with a wrong password, then right");
    GO(300, {5, phone_saves_wrong}, {90, in_setup_failed}, {100, phone_saves_home}, {160, plug_pod});
    CHECK(is_pod("home"));
}
static void on_a_switch(void)
{
    for (unsigned at = 8; at < 30; at += 3) {
        clean("first setup on a switch with a pod");
        GO(at + 60, {0, plug_switch}, {0, plug_pod}, {at, phone_saves_home});
        CHECK(is_generic("home") && w->hellos == 0);
    }
    clean("PAIR on a switch");
    GO(120, {0, plug_switch}, {0, plug_pod}, {20, pair_pressed}, {40, phone_saves_home});
    CHECK(is_pod("home"));
    clean("PAIR on a switch, the phone is faster than the pod");
    GO(120, {0, plug_switch}, {20, pair_pressed}, {21, phone_saves_home}, {25, plug_pod});
    CHECK(is_pod("home"));
}
static void change_network(void)
{
    start_as_pod("another network by phone");
    GO(120, {1, pair_pressed}, {10, in_setup}, {11, phone_joins}, {30, phone_saves_new});
    CHECK(is_pod("new"));

    start_as_pod("another network, wrong password");
    GO(200, {1, pair_pressed}, {10, phone_joins}, {30, phone_saves_wrong}, {60, wrong_password}, {120, in_setup_failed},
       {120, pod_sees_setup}, {175, not_in_setup});  // nobody corrects it: the old network after a minute
    CHECK(is_pod("home"));

    start_as_pod("another network, wrong password, corrected");
    GO(300, {1, pair_pressed}, {10, phone_saves_wrong}, {90, phone_joins}, {180, phone_saves_new});
    CHECK(is_pod("new"));

    start_as_pod("setup opened, nobody comes");
    GO(340, {1, pair_pressed}, {295, in_setup}, {310, not_in_setup});
    CHECK(is_pod("home"));

    start_as_pod("setup opened, the phone comes and goes");
    GO(340, {1, pair_pressed}, {10, phone_joins}, {40, phone_goes}, {90, phone_joins}, {100, phone_goes}, {295, in_setup}, {310, not_in_setup});
    CHECK(is_pod("home"));

    start_as_pod("setup opened, the pod is faster");
    GO(120, {1, pair_pressed}, {10, phone_joins}, {20, pod_sets_new}, {21, answered_ok}, {22, not_in_setup});
    CHECK(is_pod("new") && w->restarts == 1);

    start_as_pod("the phone saves, then the pod");
    GO(120, {1, pair_pressed}, {20, phone_saves_new}, {20, pod_sets_wifi});
    CHECK(is_pod("new") || is_pod("home"));

    start_as_pod("the pod ends the trial of the phone's settings");
    GO(120, {1, pair_pressed}, {20, phone_saves_wrong}, {40, pod_sets_new});
    CHECK(is_pod("new"));

    start_as_generic("setup on a generic bridge is not for a pod");
    w->hellos = 0;
    GO(60, {0, plug_pod}, {1, pair_pressed}, {20, pair_pressed}, {30, phone_saves_new});
    CHECK(is_generic("new") && w->hellos == 0 && !stored("bridge", "pairkey"));

    // A press right after saving interrupts the attempt. The new settings are tried again after it.
    clean("PAIR pressed while a new bridge joins");
    GO(420, {0, plug_pod}, {10, phone_saves_home}, {13, pair_pressed}, {20, in_setup_asked});
    CHECK(is_pod("home"));
    start_as_pod("PAIR pressed while it joins another network");
    GO(420, {1, pair_pressed}, {10, phone_saves_new}, {13, pair_pressed}, {20, in_setup_asked});
    CHECK(is_pod("new"));
    start_as_generic("PAIR pressed while it joins another network, generic, wrong password");
    GO(420, {1, pair_pressed}, {10, phone_saves_wrong}, {15, pair_pressed}, {20, in_setup_asked}, {390, in_setup_failed});
    GO(100, {0});
    CHECK(is_generic("home"));
    start_as_pod("PAIR pressed while it joins, then the pod sets a network");
    GO(420, {1, pair_pressed}, {10, phone_saves_wrong}, {15, pair_pressed}, {30, pod_sets_new});
    CHECK(is_pod("new"));

    start_as_pod("another network that is not there");
    GO(100, {1, pair_pressed}, {10, phone_saves_elsewhere}, {90, in_setup_not_found});
    start_as_generic("another network that is not there, generic");
    GO(100, {1, pair_pressed}, {10, phone_saves_elsewhere}, {90, in_setup_not_found});
    GO(100, {0});
    CHECK(is_generic("home") && !stored("uplink", "lost"));
    start_as_generic("another network without DHCP");
    GO(100, {1, pair_pressed}, {10, phone_saves_no_dhcp}, {90, in_setup_no_address});

    start_as_generic("another network for a generic bridge");
    GO(400, {1, pair_pressed}, {20, phone_saves_wrong}, {150, not_in_setup}, {200, pair_pressed}, {220, phone_saves_new});
    CHECK(is_generic("new"));
}
static void switch_mode(void)
{
    start_as_pod("the pod makes it generic, and back");
    GO(60, {1, pod_sets_generic}, {2, answered_ok});
    CHECK(is_generic("home") && pod_knows(BWP_MODE_GENERIC, BWP_ST_CONNECTED) && w->restarts == 1);
    GO(600, {1, plug_switch}, {300, power_cycle});
    CHECK(is_generic("home") && pod_knows(BWP_MODE_GENERIC, BWP_ST_CONNECTED));
    GO(60, {1, pod_sets_pod}, {2, answered_ok});
    CHECK(is_pod("home"));

    start_as_pod("generic: the pod still sets the network");
    GO(60, {1, pod_sets_generic});
    GO(60, {1, pod_sets_new}, {2, answered_ok});
    CHECK(is_generic("new") && pod_knows(BWP_MODE_GENERIC, BWP_ST_CONNECTED));
    GO(200, {1, pod_sets_wrong}, {2, answered_ok}, {10, pod_sets_pod}, {11, answered_busy});
    CHECK(is_generic("new") && pod_knows(BWP_MODE_GENERIC, BWP_ST_CONNECTED));

    start_as_pod("generic without a network");
    GO(60, {1, pod_sets_generic});
    GO(60, {1, pod_clears_wifi}, {20, in_setup}, {30, pod_sets_pod}, {50, in_setup});
    CHECK(w->mode == MODE_POD && pod_knows(BWP_MODE_POD, BWP_ST_UNCONFIGURED));
    GO(60, {1, phone_saves_home});
    CHECK(is_pod("home"));

    start_as_generic("a computer makes it a pod's, no pod");
    GO(100, {1, computer_asks_pod}, {50, not_uplink}, {80, uplink});
    CHECK(is_generic("home") && w->restarts == 2);
    GO(120, {1, plug_pod});
    CHECK(is_generic("home"));

    start_as_generic("a computer makes it a pod's");
    GO(120, {0, plug_switch}, {0, plug_pod}, {10, computer_asks_pod});
    CHECK(is_pod("home"));

    start_as_pod("a computer makes it a pod's, another pod");
    GO(60, {1, pod_sets_generic}, {20, unplug});
    GO(120, {1, other_pod}, {10, computer_asks_pod}, {30, pair_pressed});
    CHECK(is_pod("home"));

    start_as_pod("a computer makes it a pod's, another pod, PAIR pressed late");
    GO(60, {1, pod_sets_generic}, {20, unplug});
    GO(120, {10, computer_asks_pod}, {60, pair_pressed}, {80, other_pod});
    CHECK(is_pod("home"));

    start_as_pod("a computer makes it a pod's, PAIR pressed, but no other pod");
    GO(60, {1, pod_sets_generic}, {20, unplug});
    GO(120, {10, computer_asks_pod}, {30, pair_pressed}, {31, not_in_setup});
    CHECK(w->mode == MODE_GENERIC && w->uplink && stored("bridge", "pairkey"));
    GO(60, {1, plug_pod});
    CHECK(is_generic("home") && pod_knows(BWP_MODE_GENERIC, BWP_ST_CONNECTED));  // the old pod still manages it
}
static void forget(void)
{
    start_as_pod("PAIR held: the next pod gets it without the network");
    GO(60, {1, unplug}, {2, pair_held}, {10, in_setup}, {20, other_pod});
    CHECK(w->mode == MODE_POD && w->setup && !stored("bridge", "ssid") && pod_knows(BWP_MODE_POD, BWP_ST_UNCONFIGURED));
    CHECK(stored("bridge", "idcert"));

    start_as_pod("PAIR held: nothing is left but the identity");
    GO(20, {1, unplug}, {2, pair_held});
    CHECK(w->mode == MODE_UNDECIDED && w->setup && !stored("bridge", "pairkey") && !stored("uplink", "saved"));
    CHECK(stored("bridge", "idcert") && stored("bridge", "idseed"));

    // A press is harmless: however often, whenever, and whatever is plugged in meanwhile.
    start_as_pod("PAIR pressed on a pod's bridge");
    // The second press only gives it five minutes more.
    GO(600, {1, pair_pressed}, {10, in_setup_asked}, {200, pair_pressed}, {310, in_setup}, {520, not_in_setup});
    CHECK(is_pod("home") && w->restarts == 2);
    start_as_pod("PAIR pressed on a pod's bridge, another pod plugged in");
    GO(700, {1, pair_pressed}, {5, unplug}, {6, other_pod}, {20, pair_pressed});
    CHECK(w->mode == MODE_POD && stored("bridge", "ssid") && !pod_knows(BWP_MODE_POD, BWP_ST_CONNECTED));
    start_as_generic("PAIR pressed on a generic bridge");
    GO(400, {1, plug_switch}, {2, plug_pod}, {5, pair_pressed}, {10, in_setup_asked}, {20, pair_pressed});
    CHECK(is_generic("home") && w->hellos == 0);

    start_as_pod("another pod without PAIR");
    GO(60, {1, unplug}, {5, other_pod});
    CHECK(!pod_knows(BWP_MODE_POD, BWP_ST_CONNECTED) && w->mode == MODE_POD);

    start_as_pod("the pod resets it");
    GO(60, {1, pod_resets});
    CHECK(w->mode == MODE_POD && w->setup && !stored("bridge", "ssid") && !stored("uplink", "saved"));

    start_as_pod("the pod resets a generic one");
    GO(60, {1, pod_sets_generic});
    GO(60, {1, pod_resets});
    CHECK(w->mode == MODE_POD && w->setup && !stored("bridge", "ssid") && !stored("uplink", "saved"));

    start_as_generic("PAIR held: the cable decides again");
    GO(100, {1, pair_held}, {5, in_setup}, {6, plug_pod}, {30, phone_saves_home});
    CHECK(is_pod("home"));

    start_as_pod("the pod clears the network");
    GO(60, {1, pod_clears_wifi}, {2, answered_ok}, {20, in_setup}, {25, phone_saves_new});
    CHECK(is_pod("new"));
}
static void review(void)  // found by reading, 2026-12-29
{
    clean("undecided: a computer asks for the pod, on a switch");
    GO(120, {5, phone_saves_home}, {40, computer_asks_pod}, {41, plug_switch}, {41, plug_pod});
    CHECK(is_pod("home"));
    clean("undecided: a computer asks for the pod, no pod");
    GO(140, {5, phone_saves_home}, {40, computer_asks_pod}, {60, not_uplink}, {130, uplink});
    CHECK(w->mode == MODE_UNDECIDED && w->wifi == BWP_ST_CONNECTED && !strcmp(w->ssid, "home"));

    clean("erased while the trial succeeds, the restart is late");
    GO(60, {5, phone_saves_home}, {8, erased_late}, {40, in_setup});
    CHECK(!stored("uplink", "saved") && w->mode == MODE_UNDECIDED);
    clean("erased while the cable decides, the restart is late");
    GO(100, {5, phone_saves_home}, {40, plug_switch}, {41, erased_late}, {80, in_setup});
    CHECK(!stored("uplink", "saved") && w->mode == MODE_UNDECIDED);

    start_as_generic("0.1.9 made it standalone again after a rollback");
    for (int i = 0; i < 24; i++)
        if (w->nvs[i].used && !strcmp(w->nvs[i].key, "mode"))
            w->nvs[i].data[0] = MODE_POD;
    GO(100, {1, plug_pod});
    CHECK(is_generic("home"));
}
static void older_firmware(void)
{
    start_as_pod("0.1.9 on a pod, updated");
    for (int i = 0; i < 24; i++)
        if (!strcmp(w->nvs[i].ns, "uplink"))
            w->nvs[i].used = false;
    GO(60, {0});
    CHECK(is_pod("home") && w->restarts == 0 && stored("uplink", "mode"));

    start_as_generic("0.1.9 standalone, updated");
    for (int i = 0; i < 24; i++)
        if (!strcmp(w->nvs[i].key, "mode"))
            w->nvs[i].used = false;
    w->hellos = 0;
    GO(120, {1, plug_pod});
    CHECK(is_generic("home") && w->restarts == 0 && w->hellos == 0);

    clean("no setup label");
    w->label = false;
    GO(60, {0, plug_switch}, {0, plug_pod}, {20, pod_sets_wifi}, {40, pod_sets_generic});
    CHECK(w->wifi == BWP_ST_CONNECTED && !w->uplink && w->hello_mode == 0 && w->restarts == 0);
    CHECK(w->reply == BWP_E_UNSUPPORTED);
}
// The power fails at each write of the storage in turn. The bridge always comes back with a network, or with
// phone setup open, and a second try gets there.
static void power_loss(void)
{
    static const struct { const char *name; bool generic; void (*act)(void); int phone; } cases[] = {
        {"power loss: to generic", false, pod_sets_generic, 0},
        {"power loss: network by phone", false, pair_pressed, 1},
        {"power loss: network by phone, generic", true, pair_pressed, 1},
        {"power loss: a computer asks for the pod", true, computer_asks_pod, 0},
        {"power loss: PAIR held", false, pair_held, 0},
        {"power loss: network from the pod", false, pod_sets_new, 0},
        {"power loss: PAIR held, generic", true, pair_held, 0},
        {"power loss: PAIR pressed", false, pair_pressed, 0},
        {"power loss: PAIR pressed, generic", true, pair_pressed, 0},
        {"power loss: wrong network by phone", false, wrong_by_phone, 0},
    };
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        for (int n = 1;; n++) {
            cases[c].generic ? start_as_generic(cases[c].name) : start_as_pod(cases[c].name);
            if (!w->pod_on)
                plug_pod();
            w->writes = 0;
            w->power_fails_at = n;
            if (cases[c].phone)
                GO(150, {1, cases[c].act}, {20, phone_joins}, {21, phone_saves_if_open});
            else
                GO(150, {1, cases[c].act});
            if (w->writes < n)
                break;
            w->power_fails_at = 0;
            GO(400, {0});
            char what[80];
            snprintf(what, sizeof(what), "%s, write %d", cases[c].name, n);
            w->name = what;
            CHECK(is_pod("home") || is_pod("new") || is_generic("home") || is_generic("new") || w->setup);
            // Only a held PAIR is meant to lose the network. The pod's own change can lose it when the power
            // fails in the moment between the two halves: setup is open then, and the pod sees it.
            CHECK(c == 4 || c == 5 || c == 6 || !w->setup);
            w->name = cases[c].name;
        }
    }
}

static void dump(void)
{
    wb_info_t i;
    wb_get_info(&w->pod, w->now, &i);
    printf("    mode %d uplink %d setup %d wifi %d ssid %s restarts %d | pod: present %d paired %d genuine %d state %d flags %02x problem %s | hello mode %d\n",
           w->mode, w->uplink, w->setup, w->wifi, w->ssid, w->restarts, i.present, i.paired, i.genuine, i.state, i.flags, i.problem ? i.problem : "-", w->hello_mode);
    for (int k = 0; k < 24; k++)
        if (w->nvs[k].used)
            printf("    %s/%s (%u) %d\n", w->nvs[k].ns, w->nvs[k].key, w->nvs[k].len, w->nvs[k].data[0]);
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);  // a start ends with _exit
    w = mmap(NULL, sizeof(*w), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON, -1, 0);
    if (w == MAP_FAILED)
        return 2;
    plans();
    first_setup();
    before_the_cable();
    on_a_switch();
    change_network();
    switch_mode();
    forget();
    review();
    older_firmware();
    power_loss();
    printf("mode: %d checks, %d failures\n", w->checks, w->failures);
    return w->failures != 0;
}
