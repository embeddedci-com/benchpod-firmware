// Control channel on EtherType 0x88B5 (docs/PROTOCOL.md). One task handles requests in order,
// sends HELLO every 2 s and an unsolicited STATUS when the state changes.
//
// Pairing (components/bridge_core/pairing.c): the first pod that sends PAIR with a key is
// trusted; after that every request must be signed with that key and this boot's nonce, and
// responses to signed requests are signed too. Erasing the bridge forgets the key.
#include <stdlib.h>
#include <string.h>

#include "bridge.h"
#include "mode.h"
#include "uplink.h"
#include "bridge_util.h"
#include "bwp_crypto.h"
#include "bwp_id.h"
#include "fwsig.h"
#include "monocypher-ed25519.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "pairing.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "ctl";

typedef enum { IT_FRAME, IT_NOTIFY, IT_ANY_POD } item_kind_t;

typedef struct {
    item_kind_t kind;
    uint8_t *buf;
    uint16_t len;
} item_t;

static QueueHandle_t s_q;
static uint8_t s_out[BWP_MAX_FRAME];
static bwp_ap_t s_aps[BWP_SCAN_MAX_APS];
static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static bwp_pairing_t s_pair;      // owned by the control task
static volatile bool s_paired;    // copy for HELLO flags and the console
static uint8_t s_pub[BWP_PUBKEY_LEN];  // our X25519 public key from the pairing (HELLO)
static uint8_t s_id_sk[64];       // the identity key (Monocypher's 64-byte form), bwp_id.h
static uint8_t s_id_pub[32];
static uint8_t s_cert[128];
static volatile bool s_has_cert;  // s_cert is a valid certificate for s_id_pub
static bool s_sign;               // sign the response to the request being handled
static uint32_t s_counter;        // its COUNTER

void control_rx(uint8_t *frame, size_t len)
{
    item_t it = {.kind = IT_FRAME, .buf = frame, .len = (uint16_t)len};
    if (!s_q || xQueueSend(s_q, &it, 0) != pdTRUE) {
        free(frame);
    }
}

void control_notify(void)
{
    item_t it = {.kind = IT_NOTIFY};
    if (s_q) {
        xQueueSend(s_q, &it, 0);
    }
}

void control_allow_other_pod(void)
{
    item_t it = {.kind = IT_ANY_POD};
    if (s_q) {
        xQueueSend(s_q, &it, portMAX_DELAY);
    }
}

bool control_paired(void)
{
    return s_paired;
}

// A stored pairing puts a bridge in pod mode for good. The EMC test build pairs with whatever pod
// it is cabled to, so on a standalone bridge it keeps that pairing in RAM: back on the normal
// firmware, the bridge still has its own uplink.
static esp_err_t store_pairing(const uint8_t key[BWP_KEY_LEN], const uint8_t pub[BWP_PUBKEY_LEN])
{
#if CONFIG_BRIDGE_EMC_TEST
    if (standalone_configured()) {
        return ESP_OK;
    }
#endif
    return pairkey_store(key, pub);
}

// In RAM only: the stored pairing is replaced when a pod pairs, and is back after a restart when none does.
static void allow_other_pod(void)
{
    pairing_forget(&s_pair);
    memset(s_pub, 0, sizeof(s_pub));
    s_paired = false;
    // Let a different pod on the cable become "the pod" without unplugging it.
    portENTER_CRITICAL(&g_bridge.lock);
    l2fwd_set_auth_learn(&g_bridge.fwd, false);
    l2fwd_link_down(&g_bridge.fwd);
    portEXIT_CRITICAL(&g_bridge.lock);
    ESP_LOGW(TAG, "any pod on Ethernet may pair until the next restart");
}

// A request proved who the pod is (valid AUTH, or the PAIR we accepted): it is the pod MAC.
static void learn_pod(const uint8_t mac[6], bool force)
{
    bool back;
    portENTER_CRITICAL(&g_bridge.lock);
    l2_event_t ev = l2fwd_learn_pod(&g_bridge.fwd, mac, force, &back);
    portEXIT_CRITICAL(&g_bridge.lock);
    if (back) {
        wifi_pod_back();
    }
    if (ev != L2_EV_NONE) {
        char m[18];
        bu_mac_str(mac, m);
        ESP_LOGI(TAG, "pod MAC %s %s", ev == L2_EV_LEARNED ? "learned:" : "changed to", m);
        wifi_pod_mac_changed();
    }
}

static void secure_zero(void *p, size_t n)
{
    volatile uint8_t *v = p;
    while (n--) {
        *v++ = 0;
    }
}

static void send(size_t n)
{
    if (n && s_sign) {
        n = bwp_sign_frame(s_out, sizeof(s_out), s_pair.key, s_pair.nonce, s_counter);
    }
    if (n) {
        eth_send(s_out, n);
    }
}

static void send_status(const uint8_t dst[6], uint16_t seq)
{
    bwp_status_t s;
    uint8_t mac[6];
    bridge_status(&s);
    if (!s_sign) {
        // Unsigned (not paired, or the unsolicited STATUS): state and flags only, not which
        // network we are on (security review 2026-11, M9).
        memset(s.ssid, 0, sizeof(s.ssid));
        memset(s.bssid, 0, sizeof(s.bssid));
    }
    eth_get_mac(mac);
    send(bwp_build_status(s_out, sizeof(s_out), dst, mac, seq, &s));
}

void control_identity(uint8_t id_pub[32], bool *has_cert)
{
    memcpy(id_pub, s_id_pub, 32);
    *has_cert = s_has_cert;
}

const char *control_set_id_cert(const uint8_t cert[128])
{
    static char why[48];
    size_t n;
    const uint8_t (*keys)[32] = ota_trusted_keys(&n);
    fwsig_result_t r = fwsig_check_bridge_id(cert, s_id_pub, keys, n);
    if (r != FWSIG_OK) {
        snprintf(why, sizeof(why), "certificate: %s", r == FWSIG_IMAGE ? "for another bridge" : fwsig_result_str(r));
        return why;
    }
    if (idcert_store(cert) != ESP_OK) {
        return "certificate: could not store it";
    }
    memcpy(s_cert, cert, 128);
    s_has_cert = true;
    ESP_LOGI(TAG, "identity certificate stored");
    return NULL;
}

// A pod pairs with whoever says HELLO unpaired, so an unconfigured bridge on a switch stays quiet.
static bool hello_ready(void)
{
    return eth_link_up() && (s_paired || autopair_allowed());
}

static void send_hello(void)
{
    bwp_hello_t h = {.fw_version = esp_app_get_description()->version, .hw_rev = CONFIG_BRIDGE_HW_REV,
                     .state = wifi_state(), .flags = bridge_flags(), .id_pub = s_id_pub};
#if CONFIG_BRIDGE_SWITCH
    h.mode = mode_labelled() ? mode_current() : BWP_MODE_NONE;
#endif
    memcpy(h.nonce, s_pair.nonce, BWP_NONCE_LEN);
    memcpy(h.bridge_pub, s_pub, BWP_PUBKEY_LEN);
    eth_get_mac(h.bridge_mac);
    bool known = bridge_pod_mac(h.pod_mac);
    send(bwp_build_hello(s_out, sizeof(s_out), known ? h.pod_mac : NULL, &h));
}

static void reply(const bwp_msg_t *m, const uint8_t dst[6], uint8_t result, const char *msg)
{
    uint8_t mac[6];
    eth_get_mac(mac);
    send(bwp_build_result(s_out, sizeof(s_out), dst, mac, m->type, m->seq, result, msg));
}

static void handle(uint8_t *buf, size_t len)
{
    bwp_msg_t m;
    bwp_parse_t p = bwp_parse(buf, len, &m);
    if (p != BWP_PARSE_OK) {
        if (p != BWP_PARSE_NOT_BWP) {
            ESP_LOGW(TAG, "dropped frame: %s", p == BWP_PARSE_BAD_VERSION ? "unknown version" : "malformed");
        }
        return;
    }
    if (m.type & BWP_RESPONSE) {
        return;  // the bridge never sends requests
    }
    uint8_t dst[6], mac[6];
    memcpy(dst, m.src, 6);
    eth_get_mac(mac);
    const char *msg = NULL;
    bwp_result_t r;

    if (!s_paired && !autopair_allowed()) {
        // A switch, a generic bridge that knows no pod, or still listening: nobody is served.
        ESP_LOGW(TAG, "ignored request 0x%02x: no pod may pair now", m.type);
        return;
    }
    bool authed;
    const uint8_t *new_key;
    pair_verdict_t v = pairing_check(&s_pair, buf, &m, &authed, &s_counter, &new_key);
    if (v != PAIR_ACCEPT && v != PAIR_STORE_KEY) {
        // Unsigned answer with our nonce, so a pod that missed a reboot can resync.
        static const char *why[] = {[PAIR_NOT_PAIRED] = "not paired: send PAIR first",
                                    [PAIR_ALREADY_PAIRED] = "paired with another pod: hold PAIR on the bridge for 10 seconds",
                                    [PAIR_AUTH_MISSING] = "AUTH required",
                                    [PAIR_AUTH_BAD] = "AUTH wrong (key or nonce)",
                                    [PAIR_REPLAY] = "COUNTER not increasing",
                                    [PAIR_BAD_KEY] = "KEY must be 32 bytes"};
        ESP_LOGW(TAG, "refused request 0x%02x: %s", m.type, why[v]);
        bwp_writer_t w;
        bwp_begin(&w, s_out, sizeof(s_out), dst, mac, m.type | BWP_RESPONSE, m.seq);
        bwp_put_u8(&w, BWP_T_RESULT, pairing_result(v));
        bwp_put_str(&w, BWP_T_MESSAGE, why[v]);
        bwp_put(&w, BWP_T_NONCE, s_pair.nonce, BWP_NONCE_LEN);
        if (v == PAIR_REPLAY) {
            // The MAC was right, only the counter is old: a rebooted pod that started again at 1.
            // Tell it where to continue. This reveals nothing: counters are not secret.
            bwp_put_u32(&w, BWP_T_COUNTER, s_pair.last_counter);
        }
        send(bwp_finish(&w));
        return;
    }
    s_sign = authed;
    if (authed) {
        learn_pod(m.src, false);
        mode_pod_seen();
    }
    // A valid request from the pod proves a new image works end to end: keep it. Before any
    // OTA_BEGIN is handled, which would otherwise overwrite the rollback slot.
    ota_confirm();

    switch (m.type) {
    case BWP_PAIR: {
        // X25519: a fresh key pair for this pairing; the key is derived on both sides and never
        // crosses the cable. Our public key goes back in the answer (and in every HELLO).
        uint8_t secret[32], pub[BWP_PUBKEY_LEN], key[BWP_KEY_LEN];
        esp_fill_random(secret, sizeof(secret));
        bwp_x25519_public(secret, pub);
        if (bwp_pair_key(secret, new_key, new_key, pub, key) != 0) {
            r = BWP_E_BAD_REQUEST;
            msg = "bad public key";
        } else if (store_pairing(key, pub) != ESP_OK) {
            r = BWP_E_STORAGE;
        } else {
            r = BWP_OK;
        }
        secure_zero(secret, sizeof(secret));
        bwp_writer_t w;
        bwp_begin(&w, s_out, sizeof(s_out), dst, mac, m.type | BWP_RESPONSE, m.seq);
        bwp_put_u8(&w, BWP_T_RESULT, r);
        if (r == BWP_OK) {
            bwp_put(&w, BWP_T_PUBKEY, pub, sizeof(pub));
            // Who we are (bwp_id.h): the identity key, its certificate and the key's signature
            // over this pairing, so the pod can tell a genuine bridge before it trusts the key.
            uint8_t pod_nonce[BWP_POD_NONCE_LEN] = {0}, sig[BWP_ID_SIG_LEN];
            const uint8_t *pn;
            uint16_t pnl;
            if (bwp_find(m.body, m.body_len, BWP_T_POD_NONCE, &pn, &pnl) && pnl == BWP_POD_NONCE_LEN) {
                memcpy(pod_nonce, pn, BWP_POD_NONCE_LEN);
            }
            bwp_id_sign(s_id_sk, new_key, pub, s_pair.nonce, pod_nonce, sig);
            bwp_put(&w, BWP_T_ID_PUB, s_id_pub, sizeof(s_id_pub));
            if (s_has_cert) {
                bwp_put(&w, BWP_T_ID_CERT, s_cert, sizeof(s_cert));
            }
            bwp_put(&w, BWP_T_ID_SIG, sig, sizeof(sig));
        } else if (msg) {
            bwp_put_str(&w, BWP_T_MESSAGE, msg);
        }
        send(bwp_finish(&w));  // a rotation is answered under the old key, so switch after
        if (r == BWP_OK) {
            pairing_set_key(&s_pair, key);
            memcpy(s_pub, pub, sizeof(s_pub));
            s_paired = true;
            learn_pod(dst, true);  // the pod that paired is the pod, whoever spoke first
            portENTER_CRITICAL(&g_bridge.lock);
            l2fwd_set_auth_learn(&g_bridge.fwd, true);
            portEXIT_CRITICAL(&g_bridge.lock);
            char m6[18];
            bu_mac_str(dst, m6);
            ESP_LOGI(TAG, "%s with pod %s", authed ? "pairing key rotated" : "paired", m6);
            mode_pod_seen();
        }
        secure_zero(key, sizeof(key));
        return;
    }
    case BWP_STATUS:
        send_status(dst, m.seq);
        return;
    case BWP_SCAN: {
        size_t n = 0;
        r = wifi_scan(s_aps, BWP_SCAN_MAX_APS, &n);
        send(bwp_build_scan_result(s_out, sizeof(s_out), dst, mac, m.seq, r, s_aps, n));
        return;
    }
    case BWP_SET_WIFI: {
        bwp_set_wifi_t sw;
        r = bwp_parse_set_wifi(&m, s_pair.paired ? s_pair.key : NULL, &sw);
        if (r == BWP_OK && ota_active()) {
            r = BWP_E_BUSY;
            msg = "OTA in progress";
        } else if (r == BWP_OK) {
#if CONFIG_BRIDGE_SWITCH
            r = mode_set_wifi(sw.ssid, sw.ssid_len, sw.passphrase);
            if (r == BWP_E_BUSY) {
                msg = "a phone has just set up the Wi-Fi";
            }
#else
            r = bridge_set_wifi(sw.ssid, sw.ssid_len, sw.passphrase) == ESP_OK ? BWP_OK : BWP_E_STORAGE;
#endif
        } else if (r != BWP_OK) {
            msg = "SSID 1-32 bytes; passphrase sealed (ENC_PASSPHRASE), empty, 8-63 printable ASCII or 64 hex";
        }
        secure_zero(&sw, sizeof(sw));
        reply(&m, dst, r, msg);
        return;
    }
    case BWP_SET_ID_CERT: {
        const uint8_t *c;
        uint16_t cl;
        if (!bwp_find(m.body, m.body_len, BWP_T_ID_CERT, &c, &cl) || cl != BWP_ID_CERT_LEN) {
            reply(&m, dst, BWP_E_BAD_REQUEST, "ID_CERT must be 128 bytes");
            return;
        }
        msg = control_set_id_cert(c);
        reply(&m, dst, msg ? BWP_E_BAD_REQUEST : BWP_OK, msg);
        return;
    }
    case BWP_CLEAR_WIFI:
#if CONFIG_BRIDGE_SWITCH
        r = mode_clear_wifi() == ESP_OK ? BWP_OK : BWP_E_STORAGE;
        reply(&m, dst, r, NULL);
        if (r == BWP_OK && mode_labelled()) {
            mode_restart_soon();  // into phone setup
        } else if (r == BWP_OK) {
            wifi_creds_changed();
        }
#else
        reply(&m, dst, bridge_clear_wifi() == ESP_OK ? BWP_OK : BWP_E_STORAGE, NULL);
#endif
        return;
#if CONFIG_BRIDGE_SWITCH
    case BWP_SET_MODE: {
        uint8_t mode = 0;
        r = bwp_get_u8(m.body, m.body_len, BWP_T_MODE, &mode) ? mode_set(mode, &msg) : BWP_E_BAD_REQUEST;
        reply(&m, dst, r, msg);
        return;
    }
#endif
    case BWP_OTA_SIG: {
        uint32_t off;
        const uint8_t *data;
        uint16_t dlen;
        r = BWP_E_BAD_REQUEST;
        if (bwp_get_u32(m.body, m.body_len, BWP_T_OFFSET, &off) &&
            bwp_find(m.body, m.body_len, BWP_T_DATA, &data, &dlen)) {
            r = ota_sig(off, data, dlen, &msg);
        }
        reply(&m, dst, r, msg);
        return;
    }
    case BWP_OTA_BEGIN: {
        uint32_t size;
        const uint8_t *sig = NULL;
        uint16_t sig_len = 0;
        bwp_find(m.body, m.body_len, BWP_T_SIGNATURE, &sig, &sig_len);  // the pod's signed manifest
        r = bwp_get_u32(m.body, m.body_len, BWP_T_IMAGE_SIZE, &size) ? ota_begin(size, sig, sig_len, &msg)
                                                                     : BWP_E_BAD_REQUEST;
        reply(&m, dst, r, msg);
        return;
    }
    case BWP_OTA_DATA: {
        uint32_t off, next = 0;
        const uint8_t *data;
        uint16_t dlen;
        if (bwp_get_u32(m.body, m.body_len, BWP_T_OFFSET, &off) &&
            bwp_find(m.body, m.body_len, BWP_T_DATA, &data, &dlen)) {
            r = ota_data(off, data, dlen, &next, &msg);
        } else {
            r = BWP_E_BAD_REQUEST;
        }
        bwp_writer_t w;
        bwp_begin(&w, s_out, sizeof(s_out), dst, mac, m.type | BWP_RESPONSE, m.seq);
        bwp_put_u8(&w, BWP_T_RESULT, r);
        bwp_put_u32(&w, BWP_T_OFFSET, next);
        if (msg) {
            bwp_put_str(&w, BWP_T_MESSAGE, msg);
        }
        send(bwp_finish(&w));
        return;
    }
    case BWP_OTA_END:
        r = ota_end(&msg);
        reply(&m, dst, r, msg);
        return;
    case BWP_OTA_ABORT:
        ota_abort();
        reply(&m, dst, BWP_OK, NULL);
        return;
    case BWP_REBOOT:
        reply(&m, dst, BWP_OK, NULL);
        ESP_LOGW(TAG, "reboot requested by the pod");
        vTaskDelay(pdMS_TO_TICKS(200));
        board_reboot();
        return;
    case BWP_FACTORY_RESET:
        r = bridge_factory_reset() ? BWP_OK : BWP_E_STORAGE;
        reply(&m, dst, r, NULL);
        ESP_LOGW(TAG, "factory reset requested by the pod");
        vTaskDelay(pdMS_TO_TICKS(200));
        board_reboot();
        return;
    default:
        reply(&m, dst, BWP_E_UNSUPPORTED, NULL);
        return;
    }
}

static void control_task(void *arg)
{
    bu_hello_timer_t hello = {0};
    int64_t next_poll = 0;
    const int64_t interval = (int64_t)CONFIG_BRIDGE_HELLO_INTERVAL_MS * 1000;
    item_t it;
    for (;;) {
        // HELLO also right after a link-up (eth.c's link event wakes us with IT_NOTIFY), so a
        // pod learns a new boot's nonce before the unsolicited STATUS and before it signs.
        int64_t now = esp_timer_get_time();
        if (bu_hello_due(&hello, hello_ready(), now, interval)) {
            send_hello();
        }
        if (now >= next_poll) {
            ota_poll();
            next_poll = now + interval;
        }
        int64_t wake = hello.link && hello.next_us < next_poll ? hello.next_us : next_poll;
        if (xQueueReceive(s_q, &it, pdMS_TO_TICKS((wake - now) / 1000 + 1)) != pdTRUE) {
            continue;
        }
        if (bu_hello_due(&hello, hello_ready(), esp_timer_get_time(), interval)) {
            send_hello();  // the link came up while we waited: before the STATUS it woke us for
        }
        if (it.kind == IT_NOTIFY) {
            uint8_t pod[6];
            if (eth_link_up()) {
                send_status(bridge_pod_mac(pod) ? pod : BCAST, 0);
            }
            continue;
        }
        if (it.kind == IT_ANY_POD) {
            allow_other_pod();
            continue;
        }
        handle(it.buf, it.len);
        s_sign = false;
        secure_zero(it.buf, it.len);  // may hold a passphrase
        free(it.buf);
    }
}

void control_start(void)
{
    uint8_t nonce[BWP_NONCE_LEN], key[BWP_KEY_LEN];
    esp_fill_random(nonce, sizeof(nonce));  // true random: Wi-Fi (RF) is already started
    uint8_t seed[32];
    if (idseed_load_or_create(seed)) {
        crypto_ed25519_key_pair(s_id_sk, s_id_pub, seed);  // wipes seed
        size_t nk;
        const uint8_t (*keys)[32] = ota_trusted_keys(&nk);
        s_has_cert = idcert_load(s_cert) && fwsig_check_bridge_id(s_cert, s_id_pub, keys, nk) == FWSIG_OK;
    }
    secure_zero(seed, sizeof(seed));
    char hex[65];
    for (int i = 0; i < 32; i++) {
        snprintf(hex + 2 * i, 3, "%02x", s_id_pub[i]);
    }
    ESP_LOGI(TAG, "identity %s, certificate %s", hex, s_has_cert ? "ok" : "none");
    bool have = pairkey_load(key, s_pub);
    pairing_init(&s_pair, nonce, have ? key : NULL);
    secure_zero(key, sizeof(key));
    s_paired = have;
    portENTER_CRITICAL(&g_bridge.lock);
    l2fwd_set_auth_learn(&g_bridge.fwd, have);  // paired: the pod MAC only from a signed request
    portEXIT_CRITICAL(&g_bridge.lock);
    ESP_LOGI(TAG, "%s", have ? "paired with a pod" : "not paired: the first pod that sends PAIR is trusted");
    s_q = xQueueCreate(16, sizeof(item_t));
    xTaskCreate(control_task, "control", 6144, NULL, 6, NULL);
}
