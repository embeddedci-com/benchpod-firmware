/* Host test for wifi_bridge.c, the pod's Wi-Fi bridge client, against a simulated bridge that
   runs the bridge firmware's own pairing state machine and codec
   (wifi-bridge/components/bridge_core): pairing on first contact, signed requests, retries,
   pod and bridge reboots, a bridge paired with another pod, the PAIR button, spoofed answers. */
#include "wifi_bridge.h"
#include "pairing.h"
#include "bwp_crypto.h"
#include "wifi_bridge_ota.h"
#include "bwp_id.h"
#include "fw_sign.h"
#include "hmac_sha256.h"
#include "monocypher-ed25519.h"

#include <stdlib.h>

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static const uint8_t POD[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
static const uint8_t BRIDGE[6] = {0x24, 0x0a, 0xc4, 0x00, 0x00, 0x03};

/* ---- simulated bridge (a slice of wifi-bridge/main/control.c) */
typedef struct {
    bwp_pairing_t pair;
    uint8_t state, nonce_seed, key_seed;
    uint8_t pub[32];        /* our X25519 public key from the pairing (sent in HELLO) */
    char ssid[33];
    char pass[65];
    int drop_next;          /* swallow this many pod frames */
    int handled;            /* requests it acted on */
    int refused;            /* requests it refused (AUTH, REPLAY, NOT_PAIRED, ...) */
    bool quiet;             /* no HELLO on the 2 s timer (a bridge still booting, link not up yet) */
    uint8_t out[8][BWP_MAX_FRAME];
    size_t out_len[8];
    int n_out;
    uint8_t last_type;
    uint32_t last_counter_seen;
    /* OTA, as wifi-bridge/main/ota.c does it */
    char fw[16];
    uint8_t img[8192];
    uint32_t ota_size, ota_next, ota_last_off, ota_last_len, ota_version;
    bool ota_active, ota_done, refuse_begin, rollback;
    bool pending;           /* running a new image on trial: PENDING_VERIFY in HELLO */
    char prev_fw[16];       /* what a rollback returns to */
    char next_fw[16];       /* the version the installed image reports, when not the manifest's (EMC) */
    uint32_t trial_until;   /* with rollback: when the trial ends without a confirmation */
    int data_frames;
    uint8_t reset, emc;     /* STATUS: BWP_T_RESET, BWP_T_EMC (0: not sent) */
    uint8_t mode;           /* HELLO: BWP_T_MODE (0: not sent) */
    bool setup;             /* HELLO: phone setup is open */
    /* identity (bwp_id.h) */
    uint8_t id_sk[64], id_pub[32], cert[128];
    bool has_cert;
    bool bad_id_sig;        /* sign the transcript wrongly */
    bool old_firmware;      /* a bridge from before identities: no ID TLVs at all */
    uint8_t last_pair_answer[BWP_MAX_FRAME];
    size_t last_pair_len;
    int pairs;              /* PAIR requests it accepted */
} sim_t;

static sim_t sim;
static uint32_t now_ms;

/* A certificate as tools/fwsign.py makes it, signed with the key from `seed`. The test build trusts
   test/fw_sign_keys_gen.h: the vector key, whose seed is 00 01 .. 1f. */
static void make_cert(uint8_t seed0, uint8_t target, const uint8_t id_pub[32], uint8_t cert[128])
{
    uint8_t seed[32], sk[64], pub[32], h[64], msg[sizeof(FW_SIGN_CONTEXT) + 64];
    for (int i = 0; i < 32; i++) seed[i] = (uint8_t)(seed0 + i);
    crypto_ed25519_key_pair(sk, pub, seed);
    memset(cert, 0, 128);
    memcpy(cert, "BPSG", 4);
    cert[4] = 1;
    cert[6] = target;
    cert[8] = 32;                           /* size */
    bwp_id_cert_digest(id_pub, cert + 12);  /* sha256 */
    cert[48] = 7, cert[49] = 10, cert[50] = 3;   /* release 3.10.7 */
    crypto_sha512(h, pub, 32);
    memcpy(cert + 56, h, 8);                /* key_id */
    memcpy(msg, FW_SIGN_CONTEXT, sizeof(FW_SIGN_CONTEXT));
    memcpy(msg + sizeof(FW_SIGN_CONTEXT), cert, 64);
    crypto_ed25519_sign(cert + 64, sk, msg, sizeof(msg));
}

static void sim_identity(uint8_t seed0)
{
    uint8_t seed[32];
    memset(seed, seed0, sizeof(seed));
    crypto_ed25519_key_pair(sim.id_sk, sim.id_pub, seed);
}

static void sim_boot(void)
{
    uint8_t nonce[BWP_NONCE_LEN];
    uint8_t key[BWP_KEY_LEN];
    bool had = sim.pair.paired;
    memcpy(key, sim.pair.key, sizeof(key));
    memset(nonce, ++sim.nonce_seed, sizeof(nonce));
    pairing_init(&sim.pair, nonce, had ? key : NULL);
}

static void sim_emit(size_t n)
{
    if (n && sim.n_out < 8) {
        sim.out_len[sim.n_out++] = n;
    }
}

static void sim_hello(void)
{
    bwp_hello_t h = {.fw_version = sim.fw, .hw_rev = "A", .state = sim.state,
                     .flags = (uint8_t)(BWP_F_ETH_LINK | BWP_F_POD_KNOWN | (sim.pair.paired ? BWP_F_PAIRED : 0) |
                                        (sim.pending ? BWP_F_PENDING_VERIFY : 0) | (sim.setup ? BWP_F_SETUP : 0)),
                     .mode = sim.mode};
    memcpy(h.bridge_mac, BRIDGE, 6);
    memcpy(h.pod_mac, POD, 6);
    memcpy(h.nonce, sim.pair.nonce, BWP_NONCE_LEN);
    memcpy(h.bridge_pub, sim.pub, 32);
    if (!sim.old_firmware) {
        h.id_pub = sim.id_pub;
        if (sim.has_cert) h.flags |= BWP_F_IDENTITY;
    }
    sim_emit(bwp_build_hello(sim.out[sim.n_out], BWP_MAX_FRAME, POD, &h));
}

static void sim_rx(const uint8_t *f, size_t len)
{
    if (sim.drop_next > 0) {
        sim.drop_next--;
        return;
    }
    bwp_msg_t m;
    if (bwp_parse(f, len, &m) != BWP_PARSE_OK) {
        return;
    }
    bool authed;
    uint32_t counter;
    const uint8_t *nk;
    pair_verdict_t v = pairing_check(&sim.pair, f, &m, &authed, &counter, &nk);
    uint8_t *out = sim.out[sim.n_out];
    sim.last_type = m.type;
    if (v != PAIR_ACCEPT && v != PAIR_STORE_KEY) {
        sim.refused++;
        bwp_writer_t w;
        bwp_begin(&w, out, BWP_MAX_FRAME, POD, BRIDGE, m.type | BWP_RESPONSE, m.seq);
        bwp_put_u8(&w, BWP_T_RESULT, pairing_result(v));
        bwp_put(&w, BWP_T_NONCE, sim.pair.nonce, BWP_NONCE_LEN);
        if (v == PAIR_REPLAY) {
            bwp_put_u32(&w, BWP_T_COUNTER, sim.pair.last_counter);
        }
        sim_emit(bwp_finish(&w));
        return;
    }
    sim.handled++;
    sim.last_counter_seen = counter;
    if (sim.pending && !sim.rollback) {
        sim.pending = false;  /* a valid request from the pod confirms the new image (ota_confirm) */
    }
    size_t n;
    if (m.type == BWP_PAIR) {
        sim.pairs++;
        /* As the bridge firmware does: a fresh key pair, the key from X25519, answer, then switch. */
        uint8_t secret[32], pub[32], key[32];
        memset(secret, 0x80 + ++sim.key_seed, sizeof(secret));
        bwp_x25519_public(secret, pub);
        CHECK(bwp_pair_key(secret, nk, nk, pub, key) == 0);
        bwp_writer_t w;
        bwp_begin(&w, out, BWP_MAX_FRAME, POD, BRIDGE, m.type | BWP_RESPONSE, m.seq);
        bwp_put_u8(&w, BWP_T_RESULT, BWP_OK);
        bwp_put(&w, BWP_T_PUBKEY, pub, 32);
        if (!sim.old_firmware) {   /* as control.c does: who we are, signed over this pairing */
            uint8_t pn[BWP_POD_NONCE_LEN] = {0}, sig[64];
            const uint8_t *v;
            uint16_t vl;
            if (bwp_find(m.body, m.body_len, BWP_T_POD_NONCE, &v, &vl) && vl == BWP_POD_NONCE_LEN) memcpy(pn, v, vl);
            if (sim.bad_id_sig) pn[0] ^= 1;
            bwp_id_sign(sim.id_sk, nk, pub, sim.pair.nonce, pn, sig);
            bwp_put(&w, BWP_T_ID_PUB, sim.id_pub, 32);
            if (sim.has_cert) bwp_put(&w, BWP_T_ID_CERT, sim.cert, 128);
            bwp_put(&w, BWP_T_ID_SIG, sig, 64);
        }
        n = bwp_finish(&w);
        if (authed) {
            n = bwp_sign_frame(out, BWP_MAX_FRAME, sim.pair.key, sim.pair.nonce, counter);
        }
        memcpy(sim.last_pair_answer, out, n);
        sim.last_pair_len = n;
        sim_emit(n);
        pairing_set_key(&sim.pair, key);
        memcpy(sim.pub, pub, 32);
        return;
    } else if (m.type == BWP_STATUS) {
        bwp_status_t s = {.state = sim.state, .flags = (uint8_t)(BWP_F_PAIRED | (sim.pending ? BWP_F_PENDING_VERIFY : 0)), .channel = 6, .rssi = -58, .uptime_s = 77};
        strcpy(s.ssid, sim.ssid);
        s.counters.eth_rx = 1234;
        s.reset = sim.reset;
        s.emc = sim.emc;
        n = bwp_build_status(out, BWP_MAX_FRAME, POD, BRIDGE, m.seq, &s);
    } else if (m.type == BWP_SET_WIFI) {
        bwp_set_wifi_t sw;
        uint8_t r = bwp_parse_set_wifi(&m, sim.pair.key, &sw);
        if (r == BWP_OK) {
            strcpy(sim.ssid, sw.ssid);
            strcpy(sim.pass, sw.passphrase);
            sim.state = BWP_ST_JOINING;
        }
        n = bwp_build_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.type, m.seq, r, r ? "bad SSID" : NULL);
    } else if (m.type == BWP_OTA_BEGIN) {
        uint32_t size = 0;
        const uint8_t *sg;
        uint16_t sl = 0;
        uint8_t r = BWP_OK;
        if (!bwp_get_u32(m.body, m.body_len, BWP_T_IMAGE_SIZE, &size) ||
            !bwp_find(m.body, m.body_len, BWP_T_SIGNATURE, &sg, &sl) || sl != 128 || size > sizeof(sim.img)) {
            r = BWP_E_BAD_REQUEST;
        } else if (sim.refuse_begin) {
            r = BWP_E_OTA_VERIFY;
        } else {
            sim.ota_size = size, sim.ota_next = 0, sim.ota_last_len = 0, sim.ota_active = true, sim.ota_done = false;
            sim.ota_version = (uint32_t)sg[44] | (uint32_t)sg[45] << 8 | (uint32_t)sg[46] << 16 | (uint32_t)sg[47] << 24;
        }
        n = bwp_build_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.type, m.seq, r,
                             r == BWP_E_OTA_VERIFY ? "signature: unknown-key" : NULL);
    } else if (m.type == BWP_OTA_DATA) {
        uint32_t off = 0;
        const uint8_t *d;
        uint16_t dl = 0;
        uint8_t r = BWP_OK;
        sim.data_frames++;
        if (!bwp_get_u32(m.body, m.body_len, BWP_T_OFFSET, &off) || !bwp_find(m.body, m.body_len, BWP_T_DATA, &d, &dl)) {
            r = BWP_E_BAD_REQUEST;
        } else if (!sim.ota_active) {
            r = BWP_E_OTA_NOT_STARTED;
        } else if (sim.ota_last_len && off == sim.ota_last_off && dl == sim.ota_last_len) {
            /* a retransmission: ack again */
        } else if (off != sim.ota_next || off + dl > sim.ota_size) {
            r = BWP_E_OTA_BAD_OFFSET;
        } else {
            memcpy(sim.img + off, d, dl);
            sim.ota_last_off = off, sim.ota_last_len = dl, sim.ota_next += dl;
        }
        bwp_writer_t w;
        bwp_begin(&w, out, BWP_MAX_FRAME, POD, BRIDGE, m.type | BWP_RESPONSE, m.seq);
        bwp_put_u8(&w, BWP_T_RESULT, r);
        bwp_put_u32(&w, BWP_T_OFFSET, sim.ota_next);
        n = bwp_finish(&w);
    } else if (m.type == BWP_OTA_END) {
        extern uint8_t g_image[];
        bool good = sim.ota_active && sim.ota_next == sim.ota_size && memcmp(sim.img, g_image, sim.ota_size) == 0;
        sim.ota_active = false;
        sim.ota_done = good;
        n = bwp_build_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.type, m.seq, good ? BWP_OK : BWP_E_OTA_VERIFY, NULL);
    } else if (m.type == BWP_REBOOT) {
        n = bwp_build_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.type, m.seq, BWP_OK, NULL);
        if (authed) {
            n = bwp_sign_frame(out, BWP_MAX_FRAME, sim.pair.key, sim.pair.nonce, counter);
        }
        sim_emit(n);
        if (sim.ota_done) {  /* boots the new image on trial; a rollback build never confirms it */
            strcpy(sim.prev_fw, sim.fw);
            if (sim.next_fw[0]) strcpy(sim.fw, sim.next_fw);
            else wbo_version_str(sim.ota_version, sim.fw);
            sim.pending = true;
            sim.trial_until = now_ms + 8000;
        }
        sim.ota_done = false;
        sim_boot();
        return;
    } else if (m.type == BWP_SET_ID_CERT) {
        const uint8_t *c;
        uint16_t cl;
        uint8_t r = BWP_E_BAD_REQUEST;
        if (bwp_find(m.body, m.body_len, BWP_T_ID_CERT, &c, &cl) && cl == 128) {
            memcpy(sim.cert, c, 128);
            sim.has_cert = true;   /* the real bridge checks it first (fwsig_check_bridge_id) */
            r = BWP_OK;
        }
        n = bwp_build_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.type, m.seq, r, NULL);
    } else if (m.type == BWP_SCAN) {
        bwp_ap_t aps[2] = {{.ssid = "lab", .rssi = -40, .channel = 1, .authmode = 3},
                           {.ssid = "guest", .rssi = -70, .channel = 11, .authmode = 0}};
        n = bwp_build_scan_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.seq, BWP_OK, aps, 2);
    } else {
        n = bwp_build_result(out, BWP_MAX_FRAME, POD, BRIDGE, m.type, m.seq, BWP_E_UNSUPPORTED, NULL);
    }
    if (n && authed) {
        n = bwp_sign_frame(out, BWP_MAX_FRAME, sim.pair.key, sim.pair.nonce, counter);
    }
    sim_emit(n);
}

/* ---- pod side */
static wb_t pod;
static int sent;
static bool leaked;   /* the passphrase seen in clear in any frame the pod sent */

static bool contains(const uint8_t *hay, size_t n, const char *needle)
{
    size_t k = strlen(needle);
    for (size_t i = 0; i + k <= n; i++) {
        if (memcmp(hay + i, needle, k) == 0) {
            return true;
        }
    }
    return false;
}

static void io_send(const uint8_t *head, size_t hl, const uint8_t *body, size_t bl, const uint8_t *tail, size_t tl,
                    void *ctx)
{
    (void)ctx;
    static uint8_t f[BWP_MAX_FRAME];
    size_t len = hl + bl + tl;
    memcpy(f, head, hl);
    if (bl) memcpy(f + hl, body, bl);
    if (tl) memcpy(f + hl + bl, tail, tl);
    if (len < BWP_MIN_FRAME) {
        memset(f + len, 0, BWP_MIN_FRAME - len);
        len = BWP_MIN_FRAME;
    }
    sent++;
    if (contains(f, len, "correct horse")) {
        leaked = true;
    }
    sim_rx(f, len);
}

static int io_secret(const uint8_t mac[6], uint8_t secret[32], void *ctx)
{
    uint8_t seed = *(uint8_t *)ctx;  /* stands in for the pod's device key */
    for (int i = 0; i < 32; i++) {
        secret[i] = (uint8_t)(mac[i % 6] ^ seed ^ i);
    }
    return 0;
}

/* The certificate check as wifi_bridge_net.c does it, against the test key. */
static bool io_check_cert(const uint8_t cert[128], const uint8_t id_pub[32], void *ctx)
{
    (void)ctx;
    uint8_t d[32];
    bwp_id_cert_digest(id_pub, d);
    return fw_sign_check(cert, 128, BWP_ID_CERT_TARGET, 32, d, NULL) == FW_SIG_OK;
}
static uint8_t rnd_ctr;
static int io_random(uint8_t *buf, size_t n, void *ctx)
{
    (void)ctx;
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)(++rnd_ctr * 37 + i);
    return 0;
}
static bool pin_stored;
static uint8_t pin_mac_st[6], pin_pub_st[32];
static int pin_saves;
static bool io_load_pin(uint8_t mac[6], uint8_t pub[32], void *ctx)
{
    (void)ctx;
    if (pin_stored) { memcpy(mac, pin_mac_st, 6); memcpy(pub, pin_pub_st, 32); }
    return pin_stored;
}
static void io_save_pin(const uint8_t mac[6], const uint8_t pub[32], void *ctx)
{
    (void)ctx;
    pin_saves++;
    pin_stored = true;
    memcpy(pin_mac_st, mac, 6);
    memcpy(pin_pub_st, pub, 32);
}

static uint8_t pod_seed = 0x5a;
static const wb_io_t IO = {.send = io_send, .derive_secret = io_secret, .check_cert = io_check_cert,
                           .random = io_random, .load_pin = io_load_pin, .save_pin = io_save_pin,
                           .ctx = &pod_seed};

/* The key the pod should have: from its secret for this bridge and the bridge's public key. */
static void expected_key(uint8_t key[32])
{
    uint8_t secret[32], pub[32];
    io_secret(BRIDGE, secret, &pod_seed);
    bwp_x25519_public(secret, pub);
    CHECK(bwp_pair_key(secret, sim.pub, pub, sim.pub, key) == 0);
}

/* Deliver what the bridge sent, then let both sides run for `ms`. */
static void (*tick_hook)(void);   /* the relay, while its tests run */

static void run(uint32_t ms)
{
    for (uint32_t t = 0; t <= ms; t += 10) {
        if (tick_hook) {
            tick_hook();
        }
        int n = sim.n_out;
        sim.n_out = 0;
        for (int i = 0; i < n; i++) {
            wb_rx(&pod, sim.out[i], sim.out_len[i], now_ms);
        }
        if (sim.pending && sim.rollback && (int32_t)(now_ms - sim.trial_until) >= 0) {
            strcpy(sim.fw, sim.prev_fw);  /* no confirmation in time: the bootloader goes back */
            sim.pending = false;
            sim_boot();
            /* As the real bridge does: its first unsolicited STATUS (state change, no version,
               flags without PENDING_VERIFY) comes before the HELLO. */
            bwp_status_t us = {.state = sim.state, .flags = BWP_F_PAIRED};
            sim_emit(bwp_build_status(sim.out[sim.n_out], BWP_MAX_FRAME, POD, BRIDGE, 0, &us));
        }
        if (now_ms % 2000 == 0 && !sim.quiet) {
            sim_hello();
        }
        wb_poll(&pod, now_ms);
        now_ms += 10;
    }
}

/* A caller's request, run to completion like wifi_bridge_net.c does for the worker. */
static wb_req_state_t call(uint8_t type, const uint8_t *tlvs, size_t len, uint32_t timeout_ms)
{
    for (int i = 0; i < 300; i++) {
        int r = wb_request(&pod, type, tlvs, len, timeout_ms, now_ms);
        if (r == 0) {
            break;
        }
        if (r != -1) {
            return WB_REQ_TIMEOUT;
        }
        run(10);
    }
    for (int i = 0; i < 1000 && wb_request_state(&pod) == WB_REQ_PENDING; i++) {
        run(10);
    }
    return wb_request_state(&pod);
}

static wb_req_state_t call_set_wifi(const char *ssid, const char *pass)
{
    static const uint8_t nonce[BWP_SEAL_NONCE_LEN] = {7};
    int r = wb_request_set_wifi(&pod, ssid, pass, nonce, 1000, now_ms);
    if (r != 0) {
        return WB_REQ_TIMEOUT;
    }
    for (int i = 0; i < 1000 && wb_request_state(&pod) == WB_REQ_PENDING; i++) {
        run(10);
    }
    return wb_request_state(&pod);
}

/* ---- the firmware relay (wifi_bridge_ota.c) against the simulated bridge */
uint8_t g_image[5000];   /* filled in test_relay */
static wbo_t relay;
static wbo_image_t slot;
static bool bus_free = true;

static int ro_start(void *ctx, uint8_t type, const uint8_t *tlvs, size_t len, uint32_t timeout_ms)
{
    (void)ctx;
    int r = wb_request_ext(&pod, type, tlvs, len, timeout_ms, now_ms);
    return r == 0 ? 0 : r == -1 ? -1 : -2;
}

static wb_req_state_t ro_take(void *ctx, wb_reply_t *out)
{
    (void)ctx;
    wb_req_state_t st = wb_request_state(&pod);
    if (st == WB_REQ_DONE || st == WB_REQ_TIMEOUT) {
        *out = *wb_request_reply(&pod);
        wb_request_release(&pod);
    }
    return st;
}

static int ro_read(void *ctx, uint32_t off, uint8_t *buf, uint32_t n)
{
    (void)ctx;
    if (off + n > sizeof(g_image)) {
        return -1;
    }
    memcpy(buf, g_image + off, n);
    return 0;
}

static void relay_tick(void)
{
    wb_info_t i;
    wb_get_info(&pod, now_ms, &i);
    wbo_poll(&relay, &i, &slot, bus_free, now_ms);
}

static void test_relay(void)
{
    static const wbo_io_t io = {.start = ro_start, .take = ro_take, .read = ro_read, .alloc = malloc, .release = free};
    for (size_t i = 0; i < sizeof(g_image); i++) {
        g_image[i] = (uint8_t)(i * 7 + 3);
    }
    memset(&slot, 0, sizeof(slot));
    slot.present = true;
    slot.size = sizeof(g_image);
    slot.version = wbo_pack_version("0.2.0");
    memcpy(slot.manifest, "BPSG", 4);
    slot.manifest[44] = (uint8_t)slot.version, slot.manifest[45] = (uint8_t)(slot.version >> 8);
    slot.manifest[46] = (uint8_t)(slot.version >> 16);

    sim.drop_next = 0;
    bus_free = false;   /* the bus is busy: the update waits */
    wb_set_link(&pod, true, now_ms);
    static wb_reply_t reply;
    wbo_init(&relay, &io, &reply);
    tick_hook = relay_tick;
    run(3000);
    wb_info_t info;
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.present && info.paired);

    CHECK(wbo_pack_version("0.1.0") == 0x000100 && wbo_pack_version("1.2.3") == 0x010203);
    CHECK(wbo_pack_version("1.2") == 0 && wbo_pack_version("1.2.3x") == 0 && wbo_pack_version(NULL) == 0);

    run(6000);
    CHECK(relay.state == WBO_IDLE && strstr(wbo_status(&relay), "bus is busy") != NULL);
    bus_free = true;

    /* Newer image: updated on its own, one chunk lost on the way, then back with 0.2.0. */
    sim.drop_next = 0;
    int dropped_at = 0;
    for (int t = 0; t < 2000 && relay.state == WBO_IDLE; t++) {
        run(10);
    }
    for (int t = 0; t < 4000 && relay.state != WBO_IDLE; t++) {
        if (relay.state == WBO_DATA && !dropped_at && relay.off >= 2048) {
            sim.drop_next = 1;  /* lose one chunk: the client resends it */
            dropped_at = 1;
        }
        run(10);
    }
    CHECK(dropped_at);
    CHECK(strcmp(sim.fw, "0.2.0") == 0);
    CHECK(memcmp(sim.img, g_image, sizeof(g_image)) == 0);
    CHECK(strcmp(wbo_status(&relay), "updated to 0.2.0") == 0);
    CHECK(sim.data_frames >= 5);  /* 5000 bytes in 1 KB chunks, plus the resend */

    /* Same version now: nothing happens. */
    int frames = sim.data_frames;
    run(12000);
    CHECK(relay.state == WBO_IDLE && sim.data_frames == frames);

    /* A newer one that the bridge rolls back: failed, and not retried by itself... */
    slot.version = wbo_pack_version("0.3.0");
    slot.manifest[44] = (uint8_t)slot.version, slot.manifest[45] = (uint8_t)(slot.version >> 8);
    sim.rollback = true;
    for (int t = 0; t < 3000 && !strstr(wbo_status(&relay), "on trial"); t++) {
        run(10);
    }
    CHECK(relay.state == WBO_WAIT_BACK && strcmp(sim.fw, "0.3.0") == 0);
    CHECK(strstr(wbo_status(&relay), "updating to 0.3.0: on trial") != NULL);
    run(12000);  /* the trial ends: the bridge is back on 0.2.0, and the pod says so at once */
    CHECK(relay.state == WBO_IDLE && strcmp(sim.fw, "0.2.0") == 0);
    CHECK(strstr(wbo_status(&relay), "update to 0.3.0 failed: the bridge rolled back") != NULL);
    frames = sim.data_frames;
    run(12000);
    CHECK(sim.data_frames == frames);
    /* ...until forced: then it works. */
    sim.rollback = false;
    wbo_force(&relay);
    for (int t = 0; t < 8000 && strcmp(wbo_status(&relay), "updated to 0.3.0") != 0; t++) {
        run(10);
    }
    CHECK(strcmp(sim.fw, "0.3.0") == 0 && strcmp(wbo_status(&relay), "updated to 0.3.0") == 0);

    /* Lost on the way (the bridge stops answering mid-transfer, as when it loses power): retried
       on its own, and the next attempt goes through. */
    slot.version = wbo_pack_version("0.3.1");
    slot.manifest[44] = (uint8_t)slot.version, slot.manifest[45] = (uint8_t)(slot.version >> 8);
    for (int t = 0; t < 3000 && relay.state != WBO_DATA; t++) {
        run(10);
    }
    CHECK(relay.state == WBO_DATA);
    sim.drop_next = 1000;
    for (int t = 0; t < 3000 && relay.state != WBO_IDLE; t++) {
        run(10);
    }
    CHECK(strstr(wbo_status(&relay), "update to 0.3.1 failed (will retry): no answer to OTA_DATA") != NULL);
    sim.drop_next = 0;
    sim.ota_active = false;  /* the bridge restarted: its transfer is gone */
    for (int t = 0; t < 8000 && strcmp(wbo_status(&relay), "updated to 0.3.1") != 0; t++) {
        run(10);
    }
    CHECK(strcmp(sim.fw, "0.3.1") == 0 && strcmp(wbo_status(&relay), "updated to 0.3.1") == 0);

    /* Lost every time: WBO_TRIES attempts, then it gives up like any failure. */
    slot.version = wbo_pack_version("0.3.2");
    slot.manifest[44] = (uint8_t)slot.version, slot.manifest[45] = (uint8_t)(slot.version >> 8);
    for (int t = 0; t < 20000 && !strstr(wbo_status(&relay), "0.3.2 failed: "); t++) {
        if (relay.state == WBO_DATA) {
            sim.drop_next = 1000;
        }
        if (relay.state == WBO_IDLE) {
            sim.drop_next = 0;
            sim.ota_active = false;
        }
        run(10);
    }
    CHECK(strstr(wbo_status(&relay), "update to 0.3.2 failed: no answer") != NULL);
    CHECK(relay.tries == WBO_TRIES);
    frames = sim.data_frames;
    run(12000);
    CHECK(sim.data_frames == frames);  /* not tried again by itself */
    sim.drop_next = 0;
    sim.ota_active = false;
    wbo_force(&relay);
    for (int t = 0; t < 8000 && strcmp(wbo_status(&relay), "updated to 0.3.2") != 0; t++) {
        run(10);
    }
    CHECK(strcmp(sim.fw, "0.3.2") == 0);

    /* The bridge refuses the manifest: failed with its reason. */
    slot.version = wbo_pack_version("0.4.0");
    sim.refuse_begin = true;
    run(12000);
    CHECK(strstr(wbo_status(&relay), "update to 0.4.0 failed: ota-verify: signature: unknown-key") != NULL);
    CHECK(strcmp(sim.fw, "0.3.2") == 0);
    sim.refuse_begin = false;

    /* A bridge on an EMC test build ("-emc") keeps it: a newer image is not installed on its own,
       the status says why, and `bridge update` still replaces it. */
    CHECK(wbo_is_emc_build("0.1.1-emc") && !wbo_is_emc_build("0.1.1") && !wbo_is_emc_build("-emc"));
    CHECK(!wbo_is_emc_build("0.1.1-emc2") && !wbo_is_emc_build("") && !wbo_is_emc_build(NULL));
    strcpy(sim.fw, "0.3.2-emc");
    slot.version = wbo_pack_version("0.5.0");
    slot.manifest[44] = (uint8_t)slot.version, slot.manifest[45] = (uint8_t)(slot.version >> 8);
    frames = sim.data_frames;
    run(12000);
    CHECK(relay.state == WBO_IDLE && sim.data_frames == frames && strcmp(sim.fw, "0.3.2-emc") == 0);
    CHECK(strstr(wbo_status(&relay), "no automatic update: the bridge runs an EMC test build") != NULL);
    wbo_force(&relay);
    for (int t = 0; t < 8000 && strcmp(wbo_status(&relay), "updated to 0.5.0") != 0; t++) {
        run(10);
    }
    CHECK(strcmp(sim.fw, "0.5.0") == 0);

    /* The image's own version (ESP-IDF app descriptor) names it. */
    {
        uint8_t h[WBO_NAME_HEAD] = {0};
        char nm[WBO_NAME_LEN];
        h[0] = 0xE9;
        h[32] = 0x32, h[33] = 0x54, h[34] = 0xCD, h[35] = 0xAB;
        memcpy(h + 48, "0.1.3-emc", 9);
        CHECK(wbo_image_name(h, sizeof(h), nm) && strcmp(nm, "0.1.3-emc") == 0);
        CHECK(!wbo_image_name(h, sizeof(h) - 1, nm) && nm[0] == 0);       /* too short */
        memcpy(h + 48, "0.1.3-emc-with-a-long-tail", 26);
        CHECK(wbo_image_name(h, sizeof(h), nm) && strcmp(nm, "0.1.3-emc-with-") == 0);  /* cut like HELLO's */
        h[50] = '\n';
        CHECK(!wbo_image_name(h, sizeof(h), nm));                           /* not a version string */
        memset(h + 48, 0, 32);
        CHECK(!wbo_image_name(h, sizeof(h), nm));                           /* empty */
        memcpy(h + 48, "0.1.3", 5);
        h[33] = 0;
        CHECK(!wbo_image_name(h, sizeof(h), nm));                           /* no app descriptor */
        h[33] = 0x54, h[0] = 0;
        CHECK(!wbo_image_name(h, sizeof(h), nm));                           /* no ESP image */
    }

    /* An EMC image is signed with manifest version 0 and runs as "<version>-emc": never installed
       on its own, and when forced the status names it and the update ends once HELLO shows it. */
    slot.version = 0;
    slot.manifest[44] = slot.manifest[45] = slot.manifest[46] = 0;
    strcpy(slot.name, "0.5.0-emc");
    strcpy(sim.next_fw, "0.5.0-emc");
    frames = sim.data_frames;
    run(12000);
    CHECK(relay.state == WBO_IDLE && sim.data_frames == frames && strcmp(sim.fw, "0.5.0") == 0);
    wbo_force(&relay);
    relay_tick();
    CHECK(strcmp(wbo_status(&relay), "updating 0.5.0 to 0.5.0-emc: starting") == 0);
    for (int t = 0; t < 8000 && strcmp(wbo_status(&relay), "updated to 0.5.0-emc") != 0; t++) {
        run(10);
    }
    CHECK(strcmp(sim.fw, "0.5.0-emc") == 0 && strcmp(wbo_status(&relay), "updated to 0.5.0-emc") == 0);
    /* and back to the release image, named by the manifest when the image has no name */
    slot.version = wbo_pack_version("0.5.0");
    slot.manifest[44] = (uint8_t)slot.version, slot.manifest[45] = (uint8_t)(slot.version >> 8);
    slot.name[0] = 0;
    sim.next_fw[0] = 0;
    wbo_force(&relay);
    relay_tick();
    CHECK(strcmp(wbo_status(&relay), "updating 0.5.0-emc to 0.5.0: starting") == 0);
    for (int t = 0; t < 8000 && strcmp(wbo_status(&relay), "updated to 0.5.0") != 0; t++) {
        run(10);
    }
    CHECK(strcmp(sim.fw, "0.5.0") == 0);

    /* Forced without a bridge: says why. */
    wb_set_link(&pod, false, now_ms);
    wbo_force(&relay);
    run(100);
    CHECK(strstr(wbo_status(&relay), "cannot update: no Wi-Fi bridge") != NULL);
    tick_hook = NULL;
}

/* ---- bridge identity (firmware 3.10.7, bwp_id.h) */
static bwp_writer_t w_forge;
static void fresh_pod(void)
{
    wb_init(&pod, POD, &IO);
    wb_set_link(&pod, true, now_ms);
}

static void sim_unpair(void)
{
    pairing_forget(&sim.pair);
    memset(sim.pub, 0, sizeof(sim.pub));
}

/* A new pod (nothing stored) meets the simulated bridge as it is now; true when it ends genuine. */
static bool pair_from_scratch(void)
{
    wb_info_t info;
    sim_unpair();
    pin_stored = false;
    fresh_pod();
    run(3000);
    wb_get_info(&pod, now_ms, &info);
    return info.genuine;
}

static void expect_refused(const char *what, const char *problem_part)
{
    wb_info_t info;
    static const uint8_t nonce[BWP_SEAL_NONCE_LEN] = {9};
    wb_get_info(&pod, now_ms, &info);
    if (!(info.present && info.paired && !info.genuine && !pin_stored && info.problem &&
          strstr(info.problem, problem_part))) {
        printf("FAIL %s: present %d paired %d genuine %d pin %d problem %s\n", what, info.present, info.paired,
               info.genuine, pin_stored, info.problem ? info.problem : "(none)");
        failures++;
    }
    leaked = false;
    CHECK(wb_request_set_wifi(&pod, "lab", "correct horse", nonce, 1000, now_ms) == -3);
    CHECK(!leaked);
}

static void test_identity(void)
{
    wb_info_t info;
    uint8_t good_cert[128];
    tick_hook = NULL;
    sim.drop_next = 0;
    sim.quiet = false;
    sim.pending = false;
    sim.rollback = false;
    sim.state = BWP_ST_CONNECTED;
    memcpy(good_cert, sim.cert, 128);

    /* The genuine bridge, stored: after a pod reboot it is genuine again from the stored key,
       without a new PAIR. */
    CHECK(pair_from_scratch() && pin_stored);
    int pairs = sim.pairs;
    fresh_pod();
    run(2100);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.genuine && info.paired && sim.pairs == pairs);

    /* PAIR pressed on the bridge: the pod pairs again by itself, and checks the identity again. */
    sim_unpair();
    run(8000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.genuine && sim.pair.paired && sim.pairs == pairs + 1);

    /* Refused: a certificate for another target, by an unknown key, for another bridge's key; a
       wrong transcript signature; a bridge with no certificate; one from before identities. */
    make_cert(0, 0 /* firmware */, sim.id_pub, sim.cert);
    pair_from_scratch();
    expect_refused("wrong target", "identity check failed");
    make_cert(32, BWP_ID_CERT_TARGET, sim.id_pub, sim.cert);
    pair_from_scratch();
    expect_refused("unknown key", "identity check failed");
    uint8_t other_id[32];
    memset(other_id, 0x44, sizeof(other_id));
    make_cert(0, BWP_ID_CERT_TARGET, other_id, sim.cert);
    pair_from_scratch();
    expect_refused("cert for another key", "identity check failed");
    memcpy(sim.cert, good_cert, 128);
    sim.bad_id_sig = true;
    pair_from_scratch();
    expect_refused("transcript signature", "identity check failed");
    sim.bad_id_sig = false;
    sim.old_firmware = true;
    pair_from_scratch();
    expect_refused("old bridge firmware", "no identity certificate");
    sim.old_firmware = false;

    /* Provisioning: a bridge without a certificate pairs (STATUS, SCAN and updates still work) but
       gets nothing secret; once the certificate is installed (SET_ID_CERT, as `bridge cert` sends
       it) the pod checks the bridge again by itself (a signed PAIR) and it is genuine. */
    sim.has_cert = false;
    pair_from_scratch();
    expect_refused("no certificate", "no identity certificate");
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    wb_request_release(&pod);
    uint8_t t[3 + 128] = {BWP_T_ID_CERT, 0, 128};
    memcpy(t + 3, good_cert, 128);
    CHECK(wb_request_ext(&pod, BWP_SET_ID_CERT, t, sizeof(t), 1000, now_ms) == 0);   /* > WB_REQ_MAX: borrowed */
    for (int i = 0; i < 300 && wb_request_state(&pod) == WB_REQ_PENDING; i++) run(10);
    CHECK(wb_request_state(&pod) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    wb_request_release(&pod);
    pairs = sim.pairs;
    run(4000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.genuine && pin_stored && sim.pairs == pairs + 1 && info.problem == NULL);
    leaked = false;
    CHECK(call_set_wifi("lab", "correct horse") == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    wb_request_release(&pod);
    CHECK(!leaked && strcmp(sim.pass, "correct horse") == 0);

    /* Migration from firmware without identities: the bridge is already paired with this pod and
       nothing is stored. The key from HELLO works for STATUS; a signed PAIR proves the identity. */
    pin_stored = false;
    pairs = sim.pairs;
    fresh_pod();
    run(4000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.genuine && pin_stored && sim.pairs == pairs + 1);

    /* Replay: an old PAIR answer (a genuine one, recorded) to a new PAIR is refused: the transcript
       has the new pod nonce. */
    uint8_t old_answer[BWP_MAX_FRAME];
    size_t old_len = sim.last_pair_len;
    memcpy(old_answer, sim.last_pair_answer, old_len);
    sim_unpair();
    pin_stored = false;
    fresh_pod();
    sim_hello();
    sim.drop_next = 1;   /* the bridge never sees the PAIR: an attacker answers */
    for (int i = 0; i < 300 && !(pod.req_state == WB_REQ_PENDING && pod.req_type == BWP_PAIR); i++) {
        run(10);
    }
    CHECK(pod.req_state == WB_REQ_PENDING && pod.req_type == BWP_PAIR);
    old_answer[18] = (uint8_t)(pod.req_seq >> 8);
    old_answer[19] = (uint8_t)pod.req_seq;
    wb_rx(&pod, old_answer, old_len, now_ms);
    wb_get_info(&pod, now_ms, &info);
    CHECK(!info.genuine && !pin_stored);
    CHECK(pair_from_scratch());   /* the real bridge, afterwards */

    /* Another bridge says HELLO while ours is here: ignored. */
    static const uint8_t EVIL[6] = {0x02, 0xee, 0xee, 0xee, 0xee, 0x01};
    bwp_hello_t h = {.fw_version = "9.9.9", .hw_rev = "A", .state = BWP_ST_UNCONFIGURED, .flags = BWP_F_ETH_LINK};
    memcpy(h.bridge_mac, EVIL, 6);
    memset(h.nonce, 0x42, BWP_NONCE_LEN);
    uint8_t f[BWP_MAX_FRAME];
    size_t n = bwp_build_hello(f, sizeof(f), NULL, &h);
    int sent_before = sent;
    wb_rx(&pod, f, n, now_ms);
    wb_poll(&pod, now_ms);
    wb_get_info(&pod, now_ms, &info);
    CHECK(memcmp(info.mac, BRIDGE, 6) == 0 && info.genuine && sent == sent_before);

    /* Forged unsigned refusals: a REPLAY counter near 2^32 is not adopted, an AUTH refusal of one
       send does not unpair. */
    CHECK(wb_request(&pod, BWP_STATUS, NULL, 0, 300, now_ms) == 0);
    uint16_t seq = pod.req_seq;
    sim.drop_next = 1;
    run(10);
    bwp_begin(&w_forge, f, sizeof(f), POD, BRIDGE, BWP_STATUS | BWP_RESPONSE, seq);
    bwp_put_u8(&w_forge, BWP_T_RESULT, BWP_E_AUTH);
    bwp_put(&w_forge, BWP_T_NONCE, sim.pair.nonce, BWP_NONCE_LEN);
    bwp_put_u32(&w_forge, BWP_T_COUNTER, 0xFFFFFFFEu);
    n = bwp_finish(&w_forge);
    wb_rx(&pod, f, n, now_ms);
    CHECK(pod.counter < 0x80000000u);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.paired && info.genuine);
    for (int i = 0; i < 200 && wb_request_state(&pod) == WB_REQ_PENDING; i++) {
        run(10);
    }
    CHECK(wb_request_state(&pod) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    wb_request_release(&pod);
}

int main(void)
{
    wb_info_t info;

    memset(&sim, 0, sizeof(sim));
    sim.state = BWP_ST_CONNECTED;  /* STATUS carries RSSI only when connected */
    strcpy(sim.ssid, "old net");
    strcpy(sim.fw, "0.1.0");
    sim_identity(0x33);
    make_cert(0, BWP_ID_CERT_TARGET, sim.id_pub, sim.cert);   /* a genuine bridge */
    sim.has_cert = true;
    sim_boot();
    wb_init(&pod, POD, &IO);
    wb_set_link(&pod, true, now_ms);

    /* No HELLO yet: no bridge. */
    CHECK(wb_request(&pod, BWP_STATUS, NULL, 0, 1000, now_ms) == -2);
    wb_get_info(&pod, now_ms, &info);
    CHECK(!info.present);

    /* First contact: HELLO (unpaired) -> the pod pairs on its own, then polls STATUS, signed. */
    run(3000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.present && memcmp(info.mac, BRIDGE, 6) == 0);
    CHECK(sim.pair.paired);
    uint8_t expect[BWP_KEY_LEN];
    expected_key(expect);
    CHECK(memcmp(sim.pair.key, expect, BWP_KEY_LEN) == 0);  /* same key on both sides, never sent */
    CHECK(memcmp(pod.key, expect, BWP_KEY_LEN) == 0);
    CHECK(info.paired && info.problem == NULL && info.genuine && pin_stored);
    CHECK(info.have_status && info.rssi == -58 && info.counters.eth_rx == 1234);
    CHECK(strcmp(info.fw_version, "0.1.0") == 0);

    /* The bridge's mode comes with every HELLO, and goes when the bridge no longer says it. */
    CHECK(info.mode == BWP_MODE_NONE && !wb_mode_str(info.mode) && !(info.hello_flags & BWP_F_SETUP));
    sim.mode = BWP_MODE_GENERIC;
    sim.setup = true;
    run(3000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.paired && strcmp(wb_mode_str(info.mode), "generic") == 0 && (info.hello_flags & BWP_F_SETUP));
    sim.mode = BWP_MODE_POD;
    sim.setup = false;
    run(3000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(strcmp(wb_mode_str(info.mode), "pod") == 0 && !(info.hello_flags & BWP_F_SETUP));
    CHECK(!wb_mode_str(BWP_MODE_UNDECIDED) && !wb_mode_str(200));
    sim.mode = BWP_MODE_NONE;
    run(3000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.mode == BWP_MODE_NONE);

    /* A caller's SET_WIFI: signed, the passphrase sealed, answered, the signed answer accepted. */
    CHECK(call_set_wifi("lab net", "correct horse") == WB_REQ_DONE);
    CHECK(wb_request_reply(&pod)->result == BWP_OK);
    CHECK(strcmp(sim.ssid, "lab net") == 0 && strcmp(sim.pass, "correct horse") == 0);
    CHECK(!leaked);
    wb_request_release(&pod);
    /* Accepted: the previous network's connected status is gone, not read as this join's. */
    wb_get_info(&pod, now_ms, &info);
    CHECK(!info.have_status && info.state == BWP_ST_JOINING && !wb_rssi_known(&info));
    CHECK(call_set_wifi("guest", "") == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    CHECK(sim.pass[0] == 0);
    wb_request_release(&pod);

    /* The join race: a HELLO says connected before any signed STATUS has. The rssi from the
       older STATUS (taken while joining) is not shown, and the state change fetches a fresh
       STATUS at once instead of at the next poll. */
    run(WB_STATUS_EVERY_MS + 100);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.have_status && info.state == BWP_ST_JOINING && !wb_rssi_known(&info));
    sim.state = BWP_ST_CONNECTED;
    sim.drop_next = 3;  /* the immediate STATUS and its retries are lost */
    sim_hello();
    run(20);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.state == BWP_ST_CONNECTED && !wb_rssi_known(&info));
    CHECK(sim.drop_next < 3);  /* the fetch went out right away */
    sim.drop_next = 0;
    run(WB_STATUS_EVERY_MS + 1000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(wb_rssi_known(&info) && info.rssi == -58);

    /* Invalid SSID or passphrase: refused before anything is sent. */
    static const uint8_t nonce0[BWP_SEAL_NONCE_LEN];
    CHECK(wb_request_set_wifi(&pod, "", "correct horse", nonce0, 1000, now_ms) == -4);
    CHECK(wb_request_set_wifi(&pod, "lab", "short", nonce0, 1000, now_ms) == -4);

    /* A bad request comes back as the bridge's error, still signed. */
    static const uint8_t bad[] = {BWP_T_SSID, 0, 0};
    CHECK(call(BWP_SET_WIFI, bad, sizeof(bad), 1000) == WB_REQ_DONE);
    CHECK(wb_request_reply(&pod)->result == BWP_E_BAD_REQUEST);
    CHECK(strcmp(wb_request_reply(&pod)->message, "bad SSID") == 0);
    wb_request_release(&pod);

    /* SCAN, with the reply parsed. */
    CHECK(call(BWP_SCAN, NULL, 0, 1000) == WB_REQ_DONE);
    CHECK(wb_request_reply(&pod)->n_aps == 2);
    CHECK(strcmp(wb_request_reply(&pod)->aps[1].ssid, "guest") == 0 && wb_request_reply(&pod)->aps[1].rssi == -70);
    wb_request_release(&pod);

    /* A lost request: the retry is re-signed with a new counter and accepted. */
    int before = sim.handled;
    sim.drop_next = 1;
    CHECK(call(BWP_STATUS, NULL, 0, 200) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    CHECK(sim.handled == before + 1);
    wb_request_release(&pod);

    /* All three sends lost: timeout. */
    sim.drop_next = 3;
    CHECK(call(BWP_STATUS, NULL, 0, 100) == WB_REQ_TIMEOUT);
    CHECK(strstr(wb_request_reply(&pod)->message, "no answer") != NULL);
    wb_request_release(&pod);

    /* The pod reboots: same derived key, counter back at 0. The bridge says REPLAY with its
       last counter; the pod continues above it without bothering the caller. */
    uint32_t bridge_last = sim.pair.last_counter;
    CHECK(bridge_last > 3);
    wb_init(&pod, POD, &IO);
    wb_set_link(&pod, true, now_ms);
    run(2100);  /* HELLO, then the background STATUS resyncs */
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.paired && info.problem == NULL && info.have_status);
    CHECK(sim.pair.last_counter > bridge_last);

    /* Reset reason and the EMC radio state, from STATUS; no reboot seen yet. */
    CHECK(info.reset == 0 && info.emc == 0 && info.reboots == 0);
    sim.reset = BWP_RESET_BROWNOUT;
    sim.emc = BWP_EMC_FAILING;
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE);
    wb_request_release(&pod);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.reset == BWP_RESET_BROWNOUT && info.emc == BWP_EMC_FAILING);
    CHECK(strcmp(wb_reset_str(info.reset), "brownout") == 0 && strcmp(wb_emc_str(info.emc), "not transmitting") == 0);
    sim.reset = 0;
    sim.emc = 0;

    /* The bridge reboots: new nonce in HELLO, the counter starts over, requests still work. */
    sim_boot();
    run(2100);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.reboots == 1);
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    CHECK(sim.last_counter_seen < 5);
    wb_request_release(&pod);

    /* The bridge reboots as on the bench: its PHY drops the link while it restarts, the link comes
       back before its first HELLO (the bridge's HELLO timer skips HELLOs while the link is down),
       and a request comes in right then. The pod must not sign it with the old boot's nonce (the
       bridge logged "refused request 0x02: AUTH wrong"): it waits for the new nonce. */
    int refused = sim.refused;
    wb_set_link(&pod, false, now_ms);
    sim_boot();
    sim.quiet = true;
    run(500);
    wb_set_link(&pod, true, now_ms);
    CHECK(wb_request(&pod, BWP_STATUS, NULL, 0, 1000, now_ms) == -1);  /* not yet: no nonce */
    run(500);
    CHECK(sim.refused == refused);  /* nothing went out signed with the old nonce, background polls included */
    sim.quiet = false;
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    CHECK(sim.refused == refused);
    wb_request_release(&pod);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.reboots == 2);   /* the reboot behind the link drop */

    /* A link flap without a reboot: the same nonce comes back in the next HELLO, so the counter
       carries on (resetting it would draw a "COUNTER not increasing" refusal). */
    wb_set_link(&pod, false, now_ms);
    run(300);
    wb_set_link(&pod, true, now_ms);
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    CHECK(sim.refused == refused);
    wb_request_release(&pod);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.reboots == 2);   /* a flap is no reboot */

    /* A reboot the pod did not see (no link drop, no HELLO yet) on the last of the three sends:
       the AUTH refusal carries the new nonce, and the pod re-signs once more instead of telling
       the caller the bridge is paired with another pod. */
    sim.quiet = true;  /* no HELLO brings the new nonce in this window */
    for (int i = 0; i < 300 && pod.req_state == WB_REQ_PENDING; i++) {
        run(10);  /* let a background STATUS finish */
    }
    sim.drop_next = 2;
    CHECK(wb_request(&pod, BWP_STATUS, NULL, 0, 200, now_ms) == 0);
    run(250);   /* sends 1 and 2 lost */
    sim_boot();
    for (int i = 0; i < 100 && wb_request_state(&pod) == WB_REQ_PENDING; i++) {
        run(10);
    }
    CHECK(wb_request_state(&pod) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    CHECK(sim.refused == refused + 1);  /* the one refusal that taught it the nonce */
    wb_request_release(&pod);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.paired && info.problem == NULL);
    CHECK(info.reboots == 3);   /* learned from the AUTH refusal */
    sim.quiet = false;

    /* A spoofed answer (right seq, unsigned) to a signed request is ignored. */
    sim.drop_next = 1;
    CHECK(wb_request(&pod, BWP_CLEAR_WIFI, NULL, 0, 300, now_ms) == 0);
    uint8_t fake[BWP_MAX_FRAME];
    size_t fn = bwp_build_result(fake, sizeof(fake), POD, BRIDGE, BWP_CLEAR_WIFI, pod.req_seq, BWP_OK, NULL);
    wb_rx(&pod, fake, fn, now_ms);
    CHECK(wb_request_state(&pod) == WB_REQ_PENDING);
    for (int i = 0; i < 200 && wb_request_state(&pod) == WB_REQ_PENDING; i++) {
        run(10);
    }
    /* ...and the real one (after the retry) is the bridge's: CLEAR_WIFI is unsupported in this sim. */
    CHECK(wb_request_state(&pod) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_E_UNSUPPORTED);
    wb_request_release(&pod);

    /* A frame for another pod, or another EtherType, changes nothing. */
    fn = bwp_build_result(fake, sizeof(fake), BRIDGE, BRIDGE, BWP_STATUS, 1, BWP_OK, NULL);
    wb_rx(&pod, fake, fn, now_ms);
    fake[12] = 0x08;
    wb_rx(&pod, fake, fn, now_ms);

    /* PAIR pressed on the bridge: HELLO without the paired flag -> the pod pairs again. */
    pairing_forget(&sim.pair);
    memset(sim.pub, 0, sizeof(sim.pub));
    run(2100);
    run(6000);
    expected_key(expect);  /* a new pairing: new bridge key pair, new key */
    CHECK(sim.pair.paired && memcmp(sim.pair.key, expect, BWP_KEY_LEN) == 0);
    CHECK(memcmp(pod.key, expect, BWP_KEY_LEN) == 0);
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE && wb_request_reply(&pod)->result == BWP_OK);
    wb_request_release(&pod);

    /* The bridge is paired with another pod: our requests are refused, the user is told why. */
    uint8_t other[BWP_KEY_LEN];
    memset(other, 0xee, sizeof(other));
    pairing_set_key(&sim.pair, other);
    CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE);
    CHECK(wb_request_reply(&pod)->result == BWP_E_AUTH);
    CHECK(strstr(wb_request_reply(&pod)->message, "press PAIR") != NULL);
    wb_request_release(&pod);
    static const struct { const char *fw, *how; } button[] = {
        {"0.1.9", "press PAIR on the bridge"}, {"0.1.9-emc", "press PAIR on the bridge"}, {"0.1.10", "hold PAIR there for 10 s"},
        {"0.1.10-emc", "hold PAIR there for 10 s"}, {"0.2.0", "hold PAIR there for 10 s"}, {"1.0.0", "hold PAIR there for 10 s"}};
    char was_fw[sizeof(sim.fw)];
    strcpy(was_fw, sim.fw);
    for (size_t i = 0; i < sizeof(button) / sizeof(button[0]); i++) {
        strcpy(sim.fw, button[i].fw);
        run(2100);  /* its next HELLO */
        CHECK(call(BWP_STATUS, NULL, 0, 1000) == WB_REQ_DONE);
        CHECK(strstr(wb_request_reply(&pod)->message, button[i].how) != NULL);
        wb_request_release(&pod);
    }
    strcpy(sim.fw, was_fw);
    run(2100);
    wb_get_info(&pod, now_ms, &info);
    CHECK(!info.paired && info.problem != NULL);
    /* ...until PAIR is pressed there. */
    pairing_forget(&sim.pair);
    memset(sim.pub, 0, sizeof(sim.pub));
    run(8000);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.paired && info.problem == NULL && sim.pair.paired);

    /* The bridge goes away (no HELLO): requests fail fast, the info says so. */
    sim.drop_next = 1000;
    uint32_t until = now_ms + 7000;
    while (now_ms < until) {
        wb_poll(&pod, now_ms);  /* no HELLOs delivered */
        now_ms += 10;
    }
    wb_get_info(&pod, now_ms, &info);
    CHECK(!info.present);
    CHECK(wb_request(&pod, BWP_STATUS, NULL, 0, 1000, now_ms) == -2);

    /* Ethernet link down: no bridge either. */
    sim.drop_next = 0;
    run(2100);
    wb_get_info(&pod, now_ms, &info);
    CHECK(info.present);
    wb_set_link(&pod, false, now_ms);
    wb_get_info(&pod, now_ms, &info);
    CHECK(!info.present);

    test_relay();
    test_identity();

    CHECK(strcmp(wb_state_str(BWP_ST_CONNECTED), "connected") == 0);
    CHECK(strcmp(wb_result_str(BWP_E_ALREADY_PAIRED), "already-paired") == 0);
    printf("test_wifi_bridge: %s (%d failures, %d frames sent)\n", failures ? "FAIL" : "ok", failures, sent);
    return failures ? 1 : 0;
}
