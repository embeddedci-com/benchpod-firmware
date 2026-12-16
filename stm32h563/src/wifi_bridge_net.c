/*
 * wifi_bridge_net.c — the Wi-Fi bridge client on the net task (see wifi_bridge_net.h).
 */
#include "wifi_bridge_net.h"

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bp_log.h"
#include "device_identity.h"
#include "esp_wifi_ctrl.h"
#include "lwip/err.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "mbedtls/sha256.h"
#include "net_server.h"
#include "rng.h"
#include "stm32h5xx_hal.h"
#include "task.h"
#include "watchdog.h"
#include "pod_policy.h"
#include "fw_sign.h"

static wb_t s_wb;                  /* net task only */
static struct netif *s_eth;
static volatile bool s_present;
static wb_info_t s_info;           /* snapshot for other tasks, copied under a critical section */
static uint32_t s_info_at;
wb_reply_t g_wifi_bridge_reply;    /* hw worker only, see the header */

static void io_send(const uint8_t *head, size_t hl, const uint8_t *body, size_t bl, const uint8_t *tail,
                    size_t tl, void *ctx)
{
    (void)ctx;
    if (!s_eth || !netif_is_link_up(s_eth)) {
        return;
    }
    size_t len = hl + bl + tl;
    size_t padded = len < BWP_MIN_FRAME ? BWP_MIN_FRAME : len;
    struct pbuf *p = pbuf_alloc(PBUF_RAW, (u16_t)padded, PBUF_RAM);  /* contiguous, from the lwIP heap */
    if (!p) {
        return;
    }
    uint8_t *f = p->payload;
    memcpy(f, head, hl);
    if (bl) memcpy(f + hl, body, bl);
    if (tl) memcpy(f + hl + bl, tail, tl);
    memset(f + len, 0, padded - len);
    s_eth->linkoutput(s_eth, p);
    pbuf_free(p);
}

/* Our X25519 secret for a bridge = SHA-256(Ed25519 signature of the bridge MAC under
   DEVICE_ID_CTX_WIFI_BRIDGE): the same after every reboot, different for every bridge, and only
   this pod can compute it. With the bridge's public key (HELLO) it gives the pairing key again. */
static int io_secret(const uint8_t mac[6], uint8_t secret[32], void *ctx)
{
    (void)ctx;
    uint8_t sig[DEVICE_ID_SIG_LEN];
    if (device_identity_sign_ctx(DEVICE_ID_CTX_WIFI_BRIDGE, mac, 6, sig) != 0) {
        return -1;
    }
    int r = mbedtls_sha256(sig, sizeof(sig), secret, 0);
    memset(sig, 0, sizeof(sig));
    return r == 0 ? 0 : -1;
}

/* A certificate (bwp_id.h): our signed manifest format, target "bridge-id", over the SHA-256 of
   the bridge's identity key, signed with a key this firmware trusts (fw_sign.h). */
static bool io_check_cert(const uint8_t cert[BWP_ID_CERT_LEN], const uint8_t id_pub[BWP_ID_PUB_LEN], void *ctx)
{
    (void)ctx;
    uint8_t digest[32];
    bwp_id_cert_digest(id_pub, digest);
    return fw_sign_check(cert, BWP_ID_CERT_LEN, BWP_ID_CERT_TARGET, BWP_ID_PUB_LEN, digest, NULL) == FW_SIG_OK;
}

static int io_random(uint8_t *buf, size_t n, void *ctx)
{
    (void)ctx;
    return rng_fill(buf, n);
}

/* The last genuine bridge lives in the pod policy record (pod_policy.h), loaded at boot before this. */
static bool io_load_pin(uint8_t mac[6], uint8_t pub[BWP_PUBKEY_LEN], void *ctx)
{
    (void)ctx;
    return pod_policy_bridge_pin(mac, pub);
}

static void io_save_pin(const uint8_t mac[6], const uint8_t pub[BWP_PUBKEY_LEN], void *ctx)
{
    (void)ctx;
    const char *why = pod_policy_set_bridge_pin(mac, pub);
    if (why) {
        LOG_W("[bridge] could not store the verified bridge: %s\n", why);
    } else {
        log_printf("[bridge] genuine Wi-Fi bridge %02x:%02x:%02x:%02x:%02x:%02x verified and stored\n",
                   mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
}

void wifi_bridge_net_init(struct netif *eth)
{
    static const wb_io_t io = {.send = io_send, .derive_secret = io_secret, .check_cert = io_check_cert,
                               .random = io_random, .load_pin = io_load_pin, .save_pin = io_save_pin,
                               .ctx = NULL};
    s_eth = eth;
    wb_init(&s_wb, eth->hwaddr, &io);
    log_printf("[bridge] Wi-Fi bridge control channel on\n");
}

int wifi_bridge_eth_input(struct pbuf *p, struct netif *netif)
{
    if (netif != s_eth || p->len < 14) {
        return ERR_VAL;
    }
    const uint8_t *h = p->payload;
    if (h[12] != (BWP_ETHERTYPE >> 8) || h[13] != (BWP_ETHERTYPE & 0xFF)) {
        return ERR_VAL;  /* not ours: lwIP counts and drops it as before */
    }
    if (p->tot_len == p->len) {
        wb_rx(&s_wb, h, p->len, HAL_GetTick());
    } else {
        struct pbuf *q = pbuf_clone(PBUF_RAW, PBUF_RAM, p);  /* chained: make it contiguous */
        if (q) {
            wb_rx(&s_wb, q->payload, q->len, HAL_GetTick());
            pbuf_free(q);
        }
    }
    pbuf_free(p);
    return ERR_OK;
}

static bool s_joined_edge;
static uint8_t s_last_state = 0xFF;

bool wifi_bridge_take_joined(void)
{
    bool j = s_joined_edge;
    s_joined_edge = false;
    return j;
}

void wifi_bridge_net_poll(void)
{
    if (!s_eth) {
        return;
    }
    uint32_t now = HAL_GetTick();
    bool was = s_present;
    wb_set_link(&s_wb, netif_is_link_up(s_eth), now);
    wb_poll(&s_wb, now);
    if ((uint32_t)(now - s_info_at) >= 100u) {
        wb_info_t i;
        wb_get_info(&s_wb, now, &i);
        taskENTER_CRITICAL();
        s_info = i;
        taskEXIT_CRITICAL();
        s_info_at = now;
        s_present = i.present;
        uint8_t st = i.present ? i.state : 0xFF;
        if (st == BWP_ST_CONNECTED && s_last_state != BWP_ST_CONNECTED) s_joined_edge = true;
        s_last_state = st;
        if (i.present != was) {
            char mac[18];
            snprintf(mac, sizeof(mac), "%02x:%02x:%02x:%02x:%02x:%02x", i.mac[0], i.mac[1], i.mac[2], i.mac[3],
                     i.mac[4], i.mac[5]);
            log_printf("[bridge] Wi-Fi bridge %s %s (fw %s)\n", i.present ? "found:" : "gone:", mac,
                       i.fw_version[0] ? i.fw_version : "?");
        }
    }
}

bool wifi_bridge_present(void)
{
    return s_present;
}

bool wifi_bridge_ignored(void)
{
    return s_present && esp_wifi_ctrl_configured();
}

bool wifi_bridge_in_use(void)
{
    return s_present && !esp_wifi_ctrl_configured();
}

void wifi_bridge_get_info(wb_info_t *out)
{
    taskENTER_CRITICAL();
    *out = s_info;
    taskEXIT_CRITICAL();
}

typedef struct {
    uint8_t id[BWP_ID_PUB_LEN];
    bool have;
} id_call_t;

static void on_net_identity(void *arg)
{
    id_call_t *c = arg;
    c->have = wb_identity(&s_wb, c->id);
}

bool wifi_bridge_identity(uint8_t id_pub[BWP_ID_PUB_LEN])
{
    id_call_t c = {.have = false};
    if (!net_call_sync(on_net_identity, &c, 2000) || !c.have) return false;
    memcpy(id_pub, c.id, BWP_ID_PUB_LEN);
    return true;
}

/* ---- worker side: one request at a time, through net_call_sync */
typedef struct {
    const char *ssid;            /* set: a sealed SET_WIFI instead of type/tlvs */
    const char *pass;
    uint8_t seal_nonce[BWP_SEAL_NONCE_LEN];
    uint8_t type;
    const uint8_t *tlvs;
    size_t len;
    uint32_t timeout_ms;
    int rc;
    wb_reply_t *out;
    wb_req_state_t state;
} call_t;

static void on_net_start(void *arg)
{
    call_t *c = arg;
    c->rc = c->ssid ? wb_request_set_wifi(&s_wb, c->ssid, c->pass, c->seal_nonce, c->timeout_ms, HAL_GetTick())
                    : c->len > WB_REQ_MAX  /* borrowed: the caller's buffer must be static */
                          ? wb_request_ext(&s_wb, c->type, c->tlvs, c->len, c->timeout_ms, HAL_GetTick())
                          : wb_request(&s_wb, c->type, c->tlvs, c->len, c->timeout_ms, HAL_GetTick());
}

static void on_net_take(void *arg)
{
    call_t *c = arg;
    c->state = wb_request_state(&s_wb);
    if (c->state == WB_REQ_DONE || c->state == WB_REQ_TIMEOUT) {
        *c->out = *wb_request_reply(&s_wb);
        wb_request_release(&s_wb);
        /* The caller may read the status next: not the snapshot from before this answer. */
        wb_info_t i;
        wb_get_info(&s_wb, HAL_GetTick(), &i);
        taskENTER_CRITICAL();
        s_info = i;
        taskEXIT_CRITICAL();
    }
}

static int run_call(call_t *cp, wb_reply_t *out, const char **err)
{
    call_t c = *cp;
    uint32_t timeout_ms = c.timeout_ms;
    /* Long enough for the first pairing (a few seconds) plus every retry of this request. */
    uint32_t start = HAL_GetTick(), limit = 6000u + WB_TRIES * timeout_ms + 1000u;
    memset(out, 0, sizeof(*out));
    *err = NULL;
    for (;;) {
        if (!net_call_sync(on_net_start, &c, 2000)) {
            *err = "net task busy";
            return -1;
        }
        if (c.rc == 0) {
            break;
        }
        if (c.rc == -2) {
            *err = "no Wi-Fi bridge on the Ethernet port";
            return -1;
        }
        if (c.rc == -4) {
            *err = "SSID 1-32 bytes; password empty, 8-63 printable characters or 64 hex digits";
            return -1;
        }
        if (c.rc == -3) {
            wb_info_t i;
            wifi_bridge_get_info(&i);
            *err = i.problem ? i.problem : "the Wi-Fi bridge cannot take this request";
            return -1;
        }
        if ((uint32_t)(HAL_GetTick() - start) >= limit) {
            *err = "the Wi-Fi bridge is busy or not paired yet";
            return -1;
        }
        watchdog_heartbeat(WD_TASK_WORKER, "bridge");
        vTaskDelay(pdMS_TO_TICKS(20));  /* our own PAIR or STATUS is in flight */
    }
    for (;;) {
        watchdog_heartbeat(WD_TASK_WORKER, "bridge");  /* a SCAN takes seconds */
        vTaskDelay(pdMS_TO_TICKS(10));
        if (!net_call_sync(on_net_take, &c, 2000)) {
            *err = "net task busy";
            return -1;
        }
        if (c.state == WB_REQ_DONE) {
            return 0;
        }
        if (c.state == WB_REQ_TIMEOUT) {
            *err = out->message[0] ? out->message : "no answer from the Wi-Fi bridge";
            return -1;
        }
    }
}

int wifi_bridge_call(uint8_t type, const uint8_t *tlvs, size_t len, uint32_t timeout_ms, wb_reply_t *out,
                     const char **err)
{
    call_t c = {.type = type, .tlvs = tlvs, .len = len, .timeout_ms = timeout_ms, .rc = -1, .out = out};
    return run_call(&c, out, err);
}

int wifi_bridge_set_wifi(const char *ssid, const char *pass, wb_reply_t *out, const char **err)
{
    call_t c = {.ssid = ssid, .pass = pass, .type = BWP_SET_WIFI, .timeout_ms = 1000, .rc = -1, .out = out};
    if (rng_fill(c.seal_nonce, sizeof(c.seal_nonce)) != 0) {  /* a fresh nonce per message */
        memset(out, 0, sizeof(*out));
        *err = "no random numbers (TRNG failed)";
        return -1;
    }
    return run_call(&c, out, err);
}
