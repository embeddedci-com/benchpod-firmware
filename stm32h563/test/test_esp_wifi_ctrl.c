/*
 * test_esp_wifi_ctrl.c — host tests for the Wi-Fi control state machine
 * (src/esp_wifi_ctrl.c) against a fake esp-hosted transport + fake ESP32-C3.
 *
 * Pins down the "dead C3 while connected" recovery:
 *   - a healthy link stays up: answered GetRssi never restarts anything;
 *   - RSSI_MAX_MISSES (3) GetRssi in a row that time out take the link down,
 *     hold the C3 in reset and restart it after the backoff (counted);
 *   - the same when the requests cannot even be queued (TX ring full, which is
 *     what a stuck HANDSHAKE looks like);
 *   - two misses and then an answer do NOT restart (the count is consecutive);
 *   - a boot event from the C3 while connected (or mid-connect) is a slave
 *     reset: link down + restart, counted separately;
 *   - a boot event while waiting for the boot event is just the boot event;
 *   - a reload while a background C3 flash runs does not start the C3 until it ends.
 *
 * The Wi-Fi scan (esp_wifi_ctrl_scan_request):
 *   - unconfigured: the C3 is started for the scan alone (no SetConfig, no Connect) and held in
 *     reset again afterwards; the networks come back strongest first;
 *   - joined: the scan runs alongside, the link never drops, RSSI polling resumes;
 *   - a C3 that never finishes the scan, or never boots, fails the request with a reason;
 *   - requests made while one is running share its answer.
 *
 * And that the credentials never reach the C3's flash:
 *   - SetStorage(RAM) is sent, and answered, before SetMode and SetConfig;
 *   - a C3 that refuses it, or does not answer it, is never sent the credentials.
 *
 * The module under test is compiled unmodified; everything it calls below it
 * (esp_hosted_spi_*, esp_netif_*, config_load, hw_worker, time) is faked here.
 */
#include "esp_wifi_ctrl.h"
#include "esp_hosted_spi.h"
#include "esp_netif.h"
#include "config_store.h"
#include "esp_rom_flash.h"
#include "hw_worker.h"
#include "pico/time.h"
#include "blob_store.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

/* ---- fake time ------------------------------------------------------------ */
static uint64_t s_now_us = 1000000;
uint64_t time_us_64(void) { return s_now_us; }
uint32_t time_us_32(void) { return (uint32_t)s_now_us; }

/* ---- fake transport + C3 --------------------------------------------------- */
static struct {
    bool running, ready, reset_latch;
    bool tx_ok;          /* esp_hosted_spi_send accepts frames */
    bool answer;         /* the fake C3 answers requests */
    int  starts, stops;
    uint32_t pending[16]; int npending;   /* request msg_ids awaiting an answer */
    uint32_t last_req;
    int  dropped;        /* requests the fake C3 ignored (answer == false) */
    uint32_t log[64]; int nlog;           /* every request msg_id, in the order sent */
    uint32_t storage;    /* Rpc_Req_WifiSetStorage.storage of the last SetStorage (313) */
    uint32_t storage_resp;                /* resp code the fake C3 gives SetStorage */
    bool mute_storage;   /* the fake C3 answers everything except SetStorage */
} C;
static esp_hosted_frame_cb_t s_serial_cb;

static struct { bool up; int downs, ups; } L;

void esp_hosted_spi_start(void) {
    if (C.running) return;
    C.running = true; C.ready = false; C.reset_latch = false; C.npending = 0; C.starts++;
}
void esp_hosted_spi_stop(void) {
    C.running = false; C.ready = false; C.reset_latch = false; C.npending = 0; C.stops++;
}
bool esp_hosted_spi_ready(void) { return C.ready; }
bool esp_hosted_spi_take_slave_reset(void) { bool r = C.reset_latch; C.reset_latch = false; return r; }
void esp_hosted_spi_set_serial_cb(esp_hosted_frame_cb_t cb) { s_serial_cb = cb; }

/* Pull msg_id (Rpc field 2) out of a TLV-wrapped request. */
static uint32_t req_msg_id(const uint8_t *p, uint16_t len) {
    size_t eplen = (size_t)p[1] | ((size_t)p[2] << 8);
    const uint8_t *pb = p + 3 + eplen + 3, *end = p + len;
    while (pb < end) {
        uint64_t key = 0, v = 0; int s = 0;
        do { key |= (uint64_t)(*pb & 0x7F) << s; s += 7; } while (*pb++ & 0x80);
        uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);
        if (wire == 0) {
            s = 0; do { v |= (uint64_t)(*pb & 0x7F) << s; s += 7; } while (*pb++ & 0x80);
            if (field == 2) return (uint32_t)v;
        } else if (wire == 2) {
            s = 0; do { v |= (uint64_t)(*pb & 0x7F) << s; s += 7; } while (*pb++ & 0x80);
            pb += v;
        } else {
            return 0;
        }
    }
    return 0;
}

/* Field 1 (varint) of the request's oneof payload (Rpc field msg_id); `none` if absent. */
static uint32_t req_arg1(const uint8_t *p, uint16_t len, uint32_t msg_id, uint32_t none) {
    size_t eplen = (size_t)p[1] | ((size_t)p[2] << 8);
    const uint8_t *pb = p + 3 + eplen + 3, *end = p + len;
    while (pb < end) {
        uint64_t key = 0, v = 0; int s = 0;
        do { key |= (uint64_t)(*pb & 0x7F) << s; s += 7; } while (*pb++ & 0x80);
        s = 0; do { v |= (uint64_t)(*pb & 0x7F) << s; s += 7; } while (*pb++ & 0x80);
        if ((key & 7) != 2) continue;                    /* a varint field: value consumed */
        if ((uint32_t)(key >> 3) == msg_id && v >= 2 && pb[0] == 0x08) return pb[1];
        pb += v;
    }
    return none;
}

int esp_hosted_spi_send(uint8_t if_type, uint8_t if_num, const uint8_t *payload, uint16_t len) {
    (void)if_num;
    if (!C.running || !C.tx_ok || if_type != ESP_SERIAL_IF) return -1;
    C.last_req = req_msg_id(payload, len);
    if (C.nlog < 64) C.log[C.nlog++] = C.last_req;
    if (C.last_req == 313) C.storage = req_arg1(payload, len, 313, 0xFF);
    if (C.npending < 16) C.pending[C.npending++] = C.last_req;
    return 0;
}

/* ---- protobuf helpers for the fake C3's replies ---------------------------- */
typedef struct { uint8_t b[128]; size_t n; } buf_t;
static void w_varint(buf_t *w, uint64_t v) { do { uint8_t x = v & 0x7F; v >>= 7; if (v) x |= 0x80; w->b[w->n++] = x; } while (v); }
static void w_int(buf_t *w, uint32_t f, uint64_t v) { w_varint(w, ((uint64_t)f << 3) | 0); w_varint(w, v); }
static void w_bytes(buf_t *w, uint32_t f, const uint8_t *d, size_t n) {
    w_varint(w, ((uint64_t)f << 3) | 2); w_varint(w, n); memcpy(w->b + w->n, d, n); w->n += n;
}

static void deliver(uint32_t type, uint32_t msg_id, const buf_t *inner) {
    buf_t rpc = {0};
    w_int(&rpc, 1, type);
    w_int(&rpc, 2, msg_id);
    w_bytes(&rpc, msg_id, inner->b, inner->n);
    esp_hosted_rx_t rx;
    memset(&rx, 0, sizeof(rx));
    rx.if_type = ESP_SERIAL_IF;
    rx.payload = rpc.b;            /* bare protobuf: tlv_unwrap passes it through */
    rx.payload_len = (uint16_t)rpc.n;
    s_serial_cb(&rx);
}

/* The fake C3's scan result (popped one record per GetApRecord, like esp_wifi_scan_get_ap_record). */
static struct {
    int n, next;
    const char *ssid[8]; int rssi[8]; unsigned ch[8], auth[8];
    bool mute_start;     /* never answers ScanStart */
    int starts;
} S;

static void answer(uint32_t req) {
    buf_t in = {0};
    if (req == 286) {                               /* ScanStart(block): answered when done */
        if (S.mute_start) return;
        S.starts++;
        S.next = 0;
        w_int(&in, 1, 0);
    } else if (req == 288) {                        /* GetApNum */
        w_int(&in, 1, 0);
        w_int(&in, 2, (uint64_t)(S.n - S.next));
    } else if (req == 351) {                        /* GetApRecord */
        if (S.next < S.n) {
            buf_t rec = {0};
            int k = S.next++;
            w_bytes(&rec, 2, (const uint8_t *)S.ssid[k], strlen(S.ssid[k]));
            w_int(&rec, 3, S.ch[k]);
            w_int(&rec, 5, (uint64_t)(int64_t)S.rssi[k]);
            w_int(&rec, 6, S.auth[k]);
            w_int(&in, 1, 0);
            w_bytes(&in, 2, rec.b, rec.n);
        } else {
            w_int(&in, 1, 0x300F);                  /* ESP_ERR_WIFI_NOT_STARTED-ish: none left */
        }
    } else if (req == 257) {                               /* GetMac */
        static const uint8_t mac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
        w_bytes(&in, 1, mac, 6);
        w_int(&in, 2, 0);
    } else if (req == 341) {                        /* GetRssi */
        w_int(&in, 1, 0);
        w_int(&in, 2, (uint64_t)(int64_t)-52);
    } else if (req == 313) {                        /* SetStorage */
        if (C.mute_storage) return;
        if (C.storage_resp) w_int(&in, 1, C.storage_resp);   /* proto3: a zero resp is omitted */
    } else {
        w_int(&in, 1, 0);
    }
    deliver(2, req + 256, &in);
}

static void evt_connected(void) { buf_t in = {0}; deliver(3, 775, &in); }

/* One net-loop pass: the transport runs first (answers arrive), then control. */
static void pass(void) {
    if (C.answer && C.running) {
        for (int i = 0; i < C.npending; i++) answer(C.pending[i]);
    } else {
        C.dropped += C.npending;             /* a dead C3 never answers them later */
    }
    C.npending = 0;
    esp_wifi_ctrl_poll();
}
static void run_ms(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10) { s_now_us += 10000; pass(); }
}

/* ---- faked neighbours ------------------------------------------------------- */
void esp_netif_set_link_up(bool up) { L.up = up; if (up) L.ups++; else L.downs++; }
void esp_netif_set_hwaddr(const uint8_t mac[6]) { (void)mac; }
static bool s_no_ssid;                       /* config_load finds no Wi-Fi configured */
int config_load(config_t *out) {
    memset(out, 0, sizeof(*out));
    if (s_no_ssid) return 0;
    strcpy(out->ssid, "bench-lab");
    strcpy(out->password, "not-a-real-password");
    return 0;
}
static int s_flash_submits;
bool hw_worker_submit_esp_flash(void) { s_flash_submits++; return true; }
static bool s_have_image;                    /* the esp slot holds an image (auto-flash armed) */
bool blob_store_present(blob_id_t id) { (void)id; return s_have_image; }   /* default: no image */
static int s_set_missing = -1;   /* last c3_image_set_missing argument, -1 = never called */
void c3_image_set_missing(bool missing) { s_set_missing = missing; }
static bool s_c3_flashing;                   /* a background C3 flash owns EN/BOOT */
bool esp_rom_flash_busy(void) { return s_c3_flashing; }

/* ---- scenarios -------------------------------------------------------------- */

static bool connected(void) { return esp_wifi_ctrl_connected(); }

/* Bring the link from reset to associated.  Returns true if it got there. */
static bool bring_up(void) {
    C.tx_ok = true; C.answer = true;
    run_ms(20);                              /* start() -> waiting for the boot event */
    C.ready = true;                          /* the C3 announces itself */
    for (int i = 0; i < 50 && strcmp(esp_wifi_ctrl_state_str(), "connecting") != 0; i++) run_ms(10);
    for (int i = 0; i < 50 && C.last_req != 257; i++) run_ms(10);   /* up to GetMac */
    run_ms(20);                              /* GetMac answered -> waiting for association */
    evt_connected();
    run_ms(20);
    return connected() && L.up;
}

static void fresh(void) {
    memset(&C, 0, sizeof(C));
    esp_wifi_ctrl_reload();                  /* re-inits from config_load, link down */
    memset(&L, 0, sizeof(L));
}

static void test_healthy_link_stays_up(void) {
    fresh();
    CHECK(bring_up());
    uint32_t nr0, rb0; esp_wifi_ctrl_slave_lost_counts(&nr0, &rb0);
    int starts = C.starts;
    run_ms(120000);                          /* two minutes of answered RSSI polls */
    uint32_t nr, rb; esp_wifi_ctrl_slave_lost_counts(&nr, &rb);
    CHECK(connected());
    CHECK(L.up);
    CHECK(L.downs == 0);
    CHECK(C.starts == starts);
    CHECK(nr == nr0 && rb == rb0);
    int dbm = 0;
    CHECK(esp_wifi_ctrl_rssi(&dbm) && dbm == -52);
}

/* Returns the time (ms) the link stayed up after the C3 went quiet. */
static uint32_t wait_for_link_down(uint32_t limit_ms) {
    uint32_t t = 0;
    while (L.up && t < limit_ms) { run_ms(10); t += 10; }
    return t;
}

static void test_rssi_timeouts_restart_c3(void) {
    fresh();
    CHECK(bring_up());
    uint32_t nr0, rb0; esp_wifi_ctrl_slave_lost_counts(&nr0, &rb0);
    int stops = C.stops, starts = C.starts;
    const c3_restarts_t *R = esp_wifi_ctrl_restarts();
    uint32_t tot0 = R->total, cnr0 = R->count[C3_RESTART_NO_RESPONSE];

    C.answer = false;                        /* C3 crashed: requests go unanswered */
    uint32_t t = wait_for_link_down(60000);
    CHECK(!L.up);
    CHECK(t > 10000);                        /* not on the first miss... */
    CHECK(t < 40000);                        /* ...but within 3 x (period + timeout) */
    CHECK(!connected());
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "backoff") == 0);
    CHECK(C.stops == stops + 1);             /* held in reset right away */
    CHECK(!C.running);
    uint32_t nr, rb; esp_wifi_ctrl_slave_lost_counts(&nr, &rb);
    CHECK(nr == nr0 + 1);
    CHECK(rb == rb0);
    CHECK(R->total == tot0 + 1);             /* the since-power-on counts, by cause */
    CHECK(R->count[C3_RESTART_NO_RESPONSE] == cnr0 + 1);
    CHECK(R->last_cause == C3_RESTART_NO_RESPONSE);
    CHECK(strcmp(R->last_reason, "no response to RSSI requests") == 0);

    /* After the backoff the C3 is released from reset again and can re-associate. */
    run_ms(6000);
    CHECK(C.starts == starts + 1);
    CHECK(C.running);
    CHECK(bring_up());
}

static void test_tx_full_counts_as_miss(void) {
    fresh();
    CHECK(bring_up());
    uint32_t nr0; esp_wifi_ctrl_slave_lost_counts(&nr0, NULL);
    C.tx_ok = false;                         /* stuck HANDSHAKE: the TX ring never drains */
    C.answer = false;
    uint32_t t = wait_for_link_down(60000);
    CHECK(!L.up);
    CHECK(t < 30000);
    uint32_t nr; esp_wifi_ctrl_slave_lost_counts(&nr, NULL);
    CHECK(nr == nr0 + 1);
    CHECK(!C.running);
}

static void test_two_misses_then_answer_does_not_restart(void) {
    fresh();
    CHECK(bring_up());
    uint32_t nr0; esp_wifi_ctrl_slave_lost_counts(&nr0, NULL);
    int downs = L.downs;
    for (int round = 0; round < 3; round++) {
        C.answer = false;
        C.dropped = 0;
        for (int i = 0; i < 3000 && C.dropped < 2; i++) run_ms(10);   /* 2 requests ignored */
        C.answer = true;
        run_ms(15000);                       /* both time out, then one is answered */
    }
    uint32_t nr; esp_wifi_ctrl_slave_lost_counts(&nr, NULL);
    CHECK(nr == nr0);
    CHECK(L.up);
    CHECK(L.downs == downs);
    CHECK(connected());
}

static void test_boot_event_while_up_restarts(void) {
    fresh();
    CHECK(bring_up());
    uint32_t nr0, rb0; esp_wifi_ctrl_slave_lost_counts(&nr0, &rb0);
    int stops = C.stops;
    C.reset_latch = true;                    /* the C3 announced a second boot */
    run_ms(10);
    CHECK(!L.up);                            /* immediately, not after RSSI misses */
    CHECK(C.stops == stops + 1);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "backoff") == 0);
    uint32_t nr, rb; esp_wifi_ctrl_slave_lost_counts(&nr, &rb);
    CHECK(rb == rb0 + 1);
    CHECK(nr == nr0);
    CHECK(esp_wifi_ctrl_restarts()->last_cause == C3_RESTART_REBOOTED);
    run_ms(6000);
    CHECK(C.running);
    CHECK(bring_up());
}

static void test_boot_event_mid_connect_restarts(void) {
    fresh();
    C.tx_ok = true; C.answer = false;        /* stall the sequence at the first step */
    run_ms(20);
    C.ready = true;
    run_ms(20);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "connecting") == 0);
    uint32_t rb0; esp_wifi_ctrl_slave_lost_counts(NULL, &rb0);
    C.reset_latch = true;
    run_ms(10);
    uint32_t rb; esp_wifi_ctrl_slave_lost_counts(NULL, &rb);
    CHECK(rb == rb0 + 1);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "backoff") == 0);
    CHECK(!C.running);
}

static void test_boot_event_while_waiting_is_ignored(void) {
    fresh();
    C.tx_ok = true; C.answer = true;
    run_ms(20);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "waiting-slave") == 0);
    uint32_t rb0; esp_wifi_ctrl_slave_lost_counts(NULL, &rb0);
    C.reset_latch = true;                    /* two boot announces before we looked */
    C.ready = true;
    run_ms(10);
    uint32_t rb; esp_wifi_ctrl_slave_lost_counts(NULL, &rb);
    CHECK(rb == rb0);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "connecting") == 0);
}

/* Position of the first request `id` in the log, or -1. */
static int sent_at(uint32_t id) {
    for (int i = 0; i < C.nlog; i++) if (C.log[i] == id) return i;
    return -1;
}

static void test_ram_storage_precedes_credentials(void) {
    fresh();
    CHECK(bring_up());
    int init = sent_at(278), storage = sent_at(313), mode = sent_at(260), cfg = sent_at(284);
    CHECK(init >= 0 && storage >= 0 && mode >= 0 && cfg >= 0);
    CHECK(init < storage);                   /* esp_wifi_set_storage needs an inited driver */
    CHECK(storage < mode);                   /* the mode is persisted too in flash storage */
    CHECK(storage < cfg);
    CHECK(C.storage == 1);                   /* WIFI_STORAGE_RAM */
}

/* Run a bring-up against a C3 that does not confirm RAM storage; the credentials must not go. */
static void no_credentials_without_ram_storage(void) {
    C.tx_ok = true; C.answer = true;
    run_ms(20);
    C.ready = true;
    for (int i = 0; i < 1000 && strcmp(esp_wifi_ctrl_state_str(), "backoff") != 0; i++) run_ms(10);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "backoff") == 0);
    CHECK(sent_at(313) >= 0);
    CHECK(sent_at(260) < 0);                 /* no SetMode */
    CHECK(sent_at(284) < 0);                 /* no SetConfig: SSID + password stayed here */
    CHECK(!connected());
    CHECK(!L.up);
    /* ...and not on the retries either. */
    run_ms(60000);
    CHECK(sent_at(284) < 0);
    CHECK(!connected());
}

static void test_storage_refused_sends_no_credentials(void) {
    fresh();
    C.storage_resp = 0x3001;                 /* ESP_ERR_WIFI_NOT_INIT, say */
    no_credentials_without_ram_storage();
}

static void test_storage_unanswered_sends_no_credentials(void) {
    fresh();
    C.mute_storage = true;                   /* a slave image without the RPC */
    no_credentials_without_ram_storage();
}

/* A refusal must not stick: the next request starts from a clean result code. */
static void test_storage_refusal_does_not_stick(void) {
    fresh();
    C.storage_resp = 0x3001;
    no_credentials_without_ram_storage();
    C.storage_resp = 0;
    C.nlog = 0;
    for (int i = 0; i < 1000 && strcmp(esp_wifi_ctrl_state_str(), "waiting-slave") != 0; i++) run_ms(10);
    CHECK(bring_up());
    CHECK(sent_at(313) >= 0 && sent_at(313) < sent_at(284));
}

/* A C3 flash runs in the background now, so wifi-set / wifi-clear can reload the control in the
   middle of it.  The control must not start the C3 (that releases EN and knocks the ROM loader
   out) until the flash ends. */
static void test_reload_during_c3_flash_waits(void) {
    fresh();
    CHECK(bring_up());
    s_c3_flashing = true;
    int starts = C.starts;
    esp_wifi_ctrl_reload();                  /* new credentials mid-flash */
    run_ms(5000);
    CHECK(C.starts == starts);               /* the C3 stays the flash's */
    s_c3_flashing = false;
    run_ms(100);
    CHECK(C.starts == starts + 1);           /* started once the flash ended */
    CHECK(bring_up());
}

/* The C3 never starts and the pod keeps no copy of its image (3.10.x and later): nothing to
   flash it from, so esp is reported missing for the next installer instead. */
static void test_dead_c3_without_image_reports_missing(void) {
    fresh();
    s_have_image = false;
    s_set_missing = -1;
    int submits = s_flash_submits;
    C.tx_ok = true; C.answer = true;         /* C.ready stays false: no boot event */
    run_ms(60000);
    CHECK(s_flash_submits == submits);       /* no copy to flash from */
    CHECK(s_set_missing == 1);
    fresh();
}

/* ---- Wi-Fi scan ---------------------------------------------------------------- */

static void fake_networks(void) {
    memset(&S, 0, sizeof(S));
    static const char *names[] = {"guest", "bench-lab", "office", "bench-lab", ""};
    static const int   rssi[]  = {-71, -64, -48, -52, -80};
    for (int i = 0; i < 5; i++) {
        S.ssid[i] = names[i]; S.rssi[i] = rssi[i]; S.ch[i] = 1u + (unsigned)i; S.auth[i] = 3;
    }
    S.n = 5;
}

/* Run until request `id` is answered (or `limit_ms` passes). */
static esp_wifi_scan_state_t scan_wait(uint32_t id, uint32_t limit_ms, const wifi_scan_list_t **l,
                                       const char **err) {
    esp_wifi_scan_state_t st = ESP_WIFI_SCAN_RUNNING;
    for (uint32_t t = 0; t < limit_ms && (st = esp_wifi_ctrl_scan_result(id, l, err)) == ESP_WIFI_SCAN_RUNNING; t += 10) {
        run_ms(10);
        if (C.running && !C.ready) C.ready = true;   /* the C3 boots as soon as it is released */
    }
    return st;
}

static void test_scan_unconfigured(void) {
    s_no_ssid = true;
    fresh();
    fake_networks();
    C.tx_ok = true; C.answer = true;
    run_ms(100);
    CHECK(!C.running);                         /* nothing configured: the C3 stays off */
    uint32_t id = esp_wifi_ctrl_scan_request();
    CHECK(id != 0);
    CHECK(esp_wifi_ctrl_scan_request() == id); /* a second ask shares the first */
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    CHECK(scan_wait(id, 5000, &l, &err) == ESP_WIFI_SCAN_DONE);
    CHECK(l && l->n == 4 && l->seen == 5);     /* bench-lab merged: its strongest kept */
    CHECK(l && strcmp(l->ap[0].ssid, "office") == 0 && l->ap[0].rssi == -48);
    CHECK(l && strcmp(l->ap[1].ssid, "bench-lab") == 0 && l->ap[1].rssi == -52 && l->ap[1].channel == 4);
    CHECK(l && l->ap[3].ssid[0] == '\0');
    CHECK(sent_at(313) >= 0 && sent_at(313) < sent_at(286));   /* RAM storage before the scan */
    CHECK(sent_at(280) >= 0 && sent_at(280) < sent_at(286));   /* WifiStart before the scan */
    CHECK(sent_at(284) < 0);                   /* no SetConfig */
    CHECK(sent_at(282) < 0);                   /* no Connect */
    run_ms(100);
    CHECK(!C.running);                         /* held in reset again */
    CHECK(!L.up);
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "disabled") == 0);
    CHECK(esp_wifi_ctrl_scan_request() != id); /* the next ask is a new scan */
    s_no_ssid = false;
}

/* Runs first, before any join told the MAC: a scan on a pod that never joined asks the C3 for its
   MAC before ScanStart, so status can report wifi_mac for the network's admin. */
static void test_scan_learns_mac(void) {
    s_no_ssid = true;
    fresh();
    fake_networks();
    C.tx_ok = true; C.answer = true;
    uint8_t m[6] = {0};
    CHECK(!esp_wifi_ctrl_mac(m));              /* not known before the C3 ran */
    uint32_t id = esp_wifi_ctrl_scan_request();
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    CHECK(scan_wait(id, 5000, &l, &err) == ESP_WIFI_SCAN_DONE);
    CHECK(sent_at(257) >= 0 && sent_at(257) < sent_at(286));   /* GetMac before the scan */
    CHECK(esp_wifi_ctrl_mac(m) && m[0] == 0x02 && m[5] == 0x55);
    CHECK(sent_at(282) < 0);                   /* still no Connect */
    run_ms(100);
    CHECK(!C.running);
    s_no_ssid = false;
}

static void test_scan_unconfigured_c3_silent(void) {
    s_no_ssid = true;
    fresh();
    fake_networks();
    C.tx_ok = true; C.answer = true;
    uint32_t id = esp_wifi_ctrl_scan_request();
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    esp_wifi_scan_state_t st = ESP_WIFI_SCAN_RUNNING;
    for (int t = 0; t < 30000 && (st = esp_wifi_ctrl_scan_result(id, &l, &err)) == ESP_WIFI_SCAN_RUNNING; t += 10)
        run_ms(10);                            /* C.ready never set: no boot event */
    CHECK(st == ESP_WIFI_SCAN_FAILED);
    CHECK(err && strstr(err, "did not start"));
    CHECK(!C.running);
    CHECK(s_flash_submits == 0);               /* a scan never flashes the C3 */
    s_no_ssid = false;
}

static void test_scan_joined(void) {
    fresh();
    fake_networks();
    CHECK(bring_up());
    int downs = L.downs, starts = C.starts;
    uint32_t id = esp_wifi_ctrl_scan_request();
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    CHECK(scan_wait(id, 5000, &l, &err) == ESP_WIFI_SCAN_DONE);
    CHECK(l && l->n == 4);
    CHECK(L.up && L.downs == downs);           /* the link never dropped */
    CHECK(C.starts == starts && C.running);    /* the C3 was not restarted */
    CHECK(connected());
    int nlog = C.nlog;
    run_ms(12000);                             /* RSSI polling resumes */
    bool rssi = false;
    for (int i = nlog; i < C.nlog; i++) if (C.log[i] == 341) rssi = true;
    CHECK(rssi);
    CHECK(connected());
}

static void test_scan_joined_timeout_keeps_link(void) {
    fresh();
    fake_networks();
    CHECK(bring_up());
    S.mute_start = true;                       /* the C3 never finishes the scan */
    uint32_t id = esp_wifi_ctrl_scan_request();
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    CHECK(scan_wait(id, 20000, &l, &err) == ESP_WIFI_SCAN_FAILED);
    CHECK(err && strstr(err, "did not finish"));
    CHECK(L.up && connected());                /* still joined; RSSI liveness owns the C3 */
    S.mute_start = false;
    id = esp_wifi_ctrl_scan_request();
    CHECK(scan_wait(id, 5000, &l, &err) == ESP_WIFI_SCAN_DONE);
}

/* Mid-connect, the request waits for the association, then scans alongside it. */
static void test_scan_waits_for_connect(void) {
    fresh();
    fake_networks();
    C.tx_ok = true; C.answer = true;
    run_ms(20);
    C.ready = true;
    for (int i = 0; i < 50 && C.last_req != 257; i++) run_ms(10);   /* up to GetMac */
    uint32_t id = esp_wifi_ctrl_scan_request();
    run_ms(500);
    CHECK(esp_wifi_ctrl_scan_result(id, NULL, NULL) == ESP_WIFI_SCAN_RUNNING);
    CHECK(S.starts == 0);
    evt_connected();
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    CHECK(scan_wait(id, 5000, &l, &err) == ESP_WIFI_SCAN_DONE);
    CHECK(S.starts == 1);
    CHECK(L.up && connected());
}

/* A reload (wifi-set / wifi-clear) mid-scan answers it with an error, not a stale list. */
static void test_scan_reload_fails_it(void) {
    fresh();
    fake_networks();
    CHECK(bring_up());
    S.mute_start = true;
    uint32_t id = esp_wifi_ctrl_scan_request();
    run_ms(100);
    esp_wifi_ctrl_reload();
    const char *err = NULL;
    CHECK(esp_wifi_ctrl_scan_result(id, NULL, &err) == ESP_WIFI_SCAN_FAILED);
    CHECK(err && strstr(err, "settings changed"));
    S.mute_start = false;
}

/* Digital v3r3 has no ESP32-C3. With an SSID stored (from an older board) and a C3 image in the
   W25Q, the control still never releases the C3's reset, never tries to flash it, keeps Wi-Fi
   unconfigured (so USB networking stays on), and a scan fails at once with ESP_WIFI_NO_MODULE. */
static void test_no_c3_module(void) {
    int submits = s_flash_submits;
    s_have_image = true;
    esp_wifi_ctrl_set_module_present(false);
    fresh();
    CHECK(!esp_wifi_ctrl_configured());
    CHECK(strcmp(esp_wifi_ctrl_state_str(), "absent") == 0);
    C.tx_ok = true; C.answer = true;
    run_ms(60000);                             /* past the 20 s boot wait and a backoff */
    CHECK(C.starts == 0 && !C.running);
    CHECK(s_flash_submits == submits);
    uint32_t id = esp_wifi_ctrl_scan_request();
    run_ms(20);
    const wifi_scan_list_t *l = NULL; const char *err = NULL;
    CHECK(esp_wifi_ctrl_scan_result(id, &l, &err) == ESP_WIFI_SCAN_FAILED);
    CHECK(err && strcmp(err, ESP_WIFI_NO_MODULE) == 0);
    CHECK(C.starts == 0);
    esp_wifi_ctrl_set_module_present(true);
    s_have_image = false;
    fresh();
    CHECK(esp_wifi_ctrl_configured());         /* the same settings on a board with the C3 */
}

int main(void) {
    esp_wifi_ctrl_restarts_boot(true);
    esp_wifi_ctrl_init();
    test_scan_learns_mac();
    test_healthy_link_stays_up();
    test_rssi_timeouts_restart_c3();
    test_tx_full_counts_as_miss();
    test_two_misses_then_answer_does_not_restart();
    test_boot_event_while_up_restarts();
    test_boot_event_mid_connect_restarts();
    test_boot_event_while_waiting_is_ignored();
    test_ram_storage_precedes_credentials();
    test_storage_refused_sends_no_credentials();
    test_storage_unanswered_sends_no_credentials();
    test_storage_refusal_does_not_stick();
    test_reload_during_c3_flash_waits();
    test_scan_unconfigured();
    test_scan_unconfigured_c3_silent();
    test_scan_joined();
    test_scan_joined_timeout_keeps_link();
    test_scan_waits_for_connect();
    test_scan_reload_fails_it();
    test_no_c3_module();
    test_dead_c3_without_image_reports_missing();
    CHECK(s_flash_submits == 0);
    if (failures) { printf("FAIL test_esp_wifi_ctrl: %d failure(s)\n", failures); return 1; }
    printf("PASS test_esp_wifi_ctrl\n");
    return 0;
}
