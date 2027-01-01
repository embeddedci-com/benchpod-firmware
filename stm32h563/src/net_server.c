/*
 * net_server.c — LwIP (NO_SYS=1) bring-up + the JSON/SCPI TCP command server.
 *
 * Replaces the RP2350 ESP32-AT path: the wired RMII interface comes up via DHCP,
 * and a TCP server on port 8080 (plaintext) and 8443 (TLS, lan_tls.h) hands each connection's
 * bytes to the hw worker
 * task (hw_worker_submit_bytes) — command_handler now runs THERE, not here, so a
 * long command can't stall lwIP.  This file runs entirely on the net task and
 * owns lwIP exclusively (NO_SYS=1 is single-threaded): it drains the worker's
 * per-connection conn_tx reply rings into lwIP (net_tx_drain) and applies the
 * worker's close / Nagle requests.  The at_*() transmit seam (used by
 * command_handler.c / scpi_server.c ON THE WORKER) writes into those rings rather
 * than touching lwIP directly.
 */
#include "net_server.h"
#include "pod_policy.h"
#include "ethernetif.h"
#include "command_handler.h"
#include "at_driver.h"
#include "wifi_manager.h"
#include "cloud_client.h"
#include "mbedtls_port.h"
#include "esp_hosted_spi.h"
#include "net_dhcp.h"
#include "net_route.h"
#include "mdns_nsec_lwip.h"
#include "esp_netif.h"
#include "usb_netif.h"
#include "usb_device.h"
#include "esp_wifi_ctrl.h"
#include "blob_store.h"
#include "xip_image.h"   /* xip_supported: list the xip blob slot */
#include "board_variant.h"   /* board_has_wifi_module */
#include "esp_rom_flash.h"
#include "conn_tx.h"
#include "net_evict.h"
#include "recovery.h"
#include "recovery_log.h"
#include "tls_admit.h"
#include "sys_health.h"
#include "command_handler_internal.h"   /* conn_proto: idle JSON connections */
#include "hw_worker.h"
#include "bp_limits.h"
#if defined(BENCHPOD_EMI_TEST)
#include "emi_test.h"
#include "emi_http.h"
#endif
#include "net_reload.h"

#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/ip4.h"          /* struct ip_hdr, IP_HLEN: net_ip4_input_hook */
#include "lwip/tcp.h"
#include "lwip/altcp.h"
#include "lwip/altcp_tcp.h"
#include "lwip/altcp_tls.h"
#include "altcp_tls_bp/altcp_tls_bp.h"
#include "lan_tls.h"
#include "mbedtls/ssl.h"
#include "mbedtls/sha256.h"
#include "tls13_hs_free.h"
#include "bp_features.h"   /* BP_API: the mDNS TXT api= */
#include "lwip/timeouts.h"
#include "lwip/sys.h"            /* sys_now: connection idle times */

#include "lwip/dhcp.h"
#include "lwip/apps/mdns.h"
#include "netif/ethernet.h"

#include "FreeRTOS.h"
#include "task.h"        /* vTaskDelay — rare backstop in srv_recv's bulk path */

/* net_call_sync (defined further down, next to net_wifi_static) */
static TaskHandle_t s_net_task;
static void net_run_pending_call(void);

/* srv_recv accepts each inbound pbuf all-or-nothing into the hw_worker queue, so
   the queue must be able to hold a full lwIP receive window once drained — else a
   maximum-size pbuf could never fit and the connection would stall.  Pin it. */
_Static_assert((size_t)HW_WORK_QUEUE_DEPTH * (size_t)HW_WORK_DATA_MAX >= TCP_WND,
               "hw_worker queue smaller than TCP_WND — srv_recv could deadlock");

#include "device_identity.h"
#include "b64url.h"

#include "stm32h5xx_hal.h"
#include "bp_log.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#if defined(BENCHPOD_WIFI_BRIDGE)
#include "wifi_bridge_net.h"
#endif

#define TCP_SERVER_PORT   8080
#define SCPI_RAW_PORT     5025         /* the usual raw-socket SCPI port; SCPI only, while SCPI is on */
#define NET_MAX_CONN      5            /* TCP conn ids 0..4 (= CH_MAX_CONN), plaintext and TLS */
/* TLS sessions at once. The SDK opens a connection per command and keeps one for a UART session or
   a capture, so "UART console + capture + one command" needs three. An open session holds
   26,680 B of FreeRTOS heap in 4.0.9 (measured: 16 KB IN record buffer, 4 KB OUT, about 3 KB of
   TLS 1.3 handshake state, the session and the client certificate), freed again on close. From
   4.0.10 the handshake state and the certificate go once the session is up (tls13_hs_free.h), so
   a settled session is about 22 KB. A post-quantum handshake peaks at about 37.4 KB
   (TLS_ADMIT_SESSION_BYTES). A client is refused when the session would take the heap below the
   floor (room the cloud link needs to reconnect). The TLS layer asks tls_pre_accept before it sets
   the session up (altcp_tls_bp_set_admit), so a client that is refused, or that makes the
   longest-idle connection leave first, never has its buffers allocated; srv_accept then checks
   the floors once more on what the setup really took. */
#define LAN_TLS_MAX_SESSIONS   3
/* The floors (free total and largest free block) are in tls_admit.h. */

static struct altcp_pcb *conn_pcb[NET_MAX_CONN];
/* The TLS configuration a connection holds (lan_tls_ref), NULL for plaintext. */
static struct altcp_tls_config *s_conn_tls[NET_MAX_CONN];
/* The TLS client's key hash (lan_clients.h), set by srv_recv on the first data: application data
   only arrives after the handshake. 0 = not looked at yet, 1 = no client certificate, 2 = s_conn_fp
   holds it. Written by the net task before any of the connection's bytes reach the worker. */
static volatile uint8_t s_conn_fp_state[NET_MAX_CONN];
static uint8_t s_conn_fp[NET_MAX_CONN][LAN_CLIENT_FP_LEN];
static bool s_conn_refused[NET_MAX_CONN];   /* srv_recv refused data (TLS: kick when room) */
static volatile int8_t s_https_req = -1;    /* -1 none, else the new HTTPS-only setting */
static bool s_scpi;                         /* the net task's copy (pod_policy_scpi) */
static volatile int8_t s_scpi_req = -1;     /* -1 none, else the new SCPI setting */
static bool s_https_only;                   /* the net task's copy (pod_policy_https_only) */

/* ---- worker -> net requests (the worker task can't touch lwIP) ------------
   The hw worker executes commands and produces replies into the conn_tx rings,
   but the transport-control actions it triggers (close a socket, toggle Nagle)
   touch the lwIP pcb, which only the net task may do.  The worker flags them here
   and the net task applies them in net_poll(). */
static volatile uint8_t s_close_req[NET_MAX_CONN];    /* worker asked to close    */
static volatile bool    s_conn_usb[NET_MAX_CONN];     /* accepted on the USB network adapter */
static bool             s_lan_up;                     /* the external LAN may connect (lan_access) */
static volatile int8_t  s_nodelay_req[NET_MAX_CONN];  /* -1 none, 0/1 desired     */
static uint32_t s_conn_rx_ms[NET_MAX_CONN], s_conn_tx_ms[NET_MAX_CONN];   /* net_evict.h (net task) */
static volatile bool s_conn_scpi_port[NET_MAX_CONN];   /* accepted on SCPI_RAW_PORT */
static volatile uint32_t s_tls_refused;                /* TLS clients refused since boot (status) */
static const char k_scpi_listener;                     /* srv_accept's arg for SCPI_RAW_PORT */

uint32_t net_lan_tls_refused(void) { return s_tls_refused; }

/* ---- multihoming: one LwIP, two netifs (Ethernet always + Wi-Fi via the
   ESP32-C3). Ethernet is preferred; Wi-Fi is a fallback used only when it is
   configured + associated and the wired link is down. The ESP32 is held in
   reset until Wi-Fi credentials are provisioned (see esp_wifi_ctrl). --------- */
/* dhcp_process() runs on a ~500 ms cadence (see net_poll), so this is ~20 s: if
   a lease hasn't arrived by then we re-kick DISCOVER (resets lwIP's backoff to a
   fast 2/4/8 s cadence) rather than letting it drift out to the 60 s cap. Keeps
   reconnection snappy after a slow home router finishes rebooting. lwIP does its
   own retransmission on the fine timer; this is just a coarse backstop. */
#define DHCP_REKICK_TICKS  40

typedef struct {
    struct netif     netif;
    net_dhcp_t       dhcp;          /* pure acquire/retry state machine (net_dhcp.c) */
    uint32_t         dhcp_timer;
    uint8_t          dhcp_fails;    /* consecutive DISCOVER re-kicks with no lease */
    log_repeat_t     dhcp_rep;      /* "no lease" lines: the first, then one a minute (log_level.h) */
    char             ip[16];
    bool             is_eth;        /* wired vs Wi-Fi (log tag / route priority) */
} net_if_t;

static net_if_t s_eth  = { .ip = "0.0.0.0", .is_eth = true  };
static net_if_t s_wifi = { .ip = "0.0.0.0", .is_eth = false };
/* USB CDC-NCM link: fixed /30, no DHCP client (usb_netif.c). */
static struct netif s_usb_netif;
static bool     s_wifi_static;   /* wifi-static console test: skip DHCP on wifi */
static uint32_t link_timer;

/* After this many consecutive re-kicks (~DHCP_REKICK_TICKS each) with no lease,
   the wired link is presumed wedged (bad autoneg/PLL, not just a slow router) and
   we escalate from "re-send DISCOVER" to a full PHY soft reset. 3 * ~20 s ≈ 60 s
   before the first deep recovery. This is what lets a boot that missed its lease
   self-heal instead of printing "still no lease" forever. */
#define DHCP_ESCALATE_REKICKS  3
#define DHCP_ESCALATE_GAP_MS   (5u * 60u * 1000u)   /* at most one PHY reset for DHCP this often */
static uint32_t s_dhcp_rx_mark;       /* rx_frames at the last re-kick */
static bool     s_dhcp_escalated;
static uint32_t s_dhcp_escalate_ms;

/* Ethernet admin control (from the `eth` console/JSON command or the DHCP
   self-heal). Touching HAL_ETH + lwIP must happen on the net task, so other tasks
   only latch a request here; net_poll() applies it. */
typedef enum { ETH_REQ_NONE = 0, ETH_REQ_DOWN, ETH_REQ_UP, ETH_REQ_RESTART, ETH_REQ_SPEED,
               ETH_REQ_REFCLK, ETH_REQ_LOOPBACK } eth_req_t;
static volatile eth_req_t s_eth_req;

/* Wired-link diagnostics (eth_diag.h): refreshed every 2 s on this task, logged when an error
   counter moves, printed with every "no lease" line, and read by `eth stats`. */
#define ETH_DIAG_PERIOD_MS    2000u
#define ETH_DIAG_LOG_GAP_MS  10000u
static eth_diag_t s_eth_diag, s_eth_diag_logged;
static uint32_t   s_eth_diag_timer, s_eth_err_log_ms;
static bool       s_eth_diag_primed, s_eth_pool_stall_logged;

static void eth_diag_print(void)
{
    char line[384];
    eth_diag_format(&s_eth_diag, line, sizeof(line));
    LOG_D("[net] eth diag: %s\n", line);
}

static void eth_diag_poll(struct netif *netif, uint32_t now)
{
    if (now - s_eth_diag_timer < ETH_DIAG_PERIOD_MS) return;
    s_eth_diag_timer = now;
    bool was_stuck = s_eth_diag.rx_alloc_stuck;
    ethernetif_diag_refresh(netif, &s_eth_diag);
    if (!s_eth_diag_primed) {
        s_eth_diag_logged = s_eth_diag;
        s_eth_diag_primed = true;
        return;
    }
    char delta[160];
    if (eth_diag_error_delta(&s_eth_diag_logged, &s_eth_diag, delta, sizeof(delta)) > 0 &&
        now - s_eth_err_log_ms >= ETH_DIAG_LOG_GAP_MS) {
        s_eth_err_log_ms = now;
        s_eth_diag_logged = s_eth_diag;
        LOG_D("[net] eth errors: %s (phy %s, mac %s)\n", delta,
               eth_diag_phy_mode(s_eth_diag.physcsr), eth_diag_mac_mode(s_eth_diag.maccr));
    }
    if (was_stuck && s_eth_diag.rx_alloc_stuck && !s_eth_pool_stall_logged) {
        s_eth_pool_stall_logged = true;
        LOG_W("[net] eth receive stalled: RX buffer pool empty for over %u ms\n",
               (unsigned)ETH_DIAG_PERIOD_MS);
    } else if (!s_eth_diag.rx_alloc_stuck) {
        s_eth_pool_stall_logged = false;
    }
}

void net_eth_diag(eth_diag_t *out) { *out = s_eth_diag; }
static bool               s_eth_admin_down;  /* held down by an explicit `eth stop` */
static int                s_eth_force_mbit;  /* `eth speed`: 0 = autoneg, else 10 or 100 */
static int                s_eth_force_full;  /* `eth speed`: duplex when forced */
/* `eth refclk` result: the net task measures, the caller polls net_eth_refclk_result().
   seq increments on every completed measurement so a caller can tell a fresh one from
   the previous answer. */
static volatile uint32_t  s_eth_refclk_seq;
static volatile uint32_t  s_eth_refclk_hz;
/* `eth loopback`: same request/seq pattern as refclk. */
static int                   s_eth_lb_mbit;
static uint32_t              s_eth_lb_n;
static volatile uint32_t     s_eth_lb_seq;
static eth_loopback_result_t s_eth_lb_result;

static bool iface_addressed(const net_if_t *i) {
    return i->dhcp.state == NET_DHCP_DONE;
}

/* ---- at_driver transmit seam ---------------------------------------------
   Called by command_handler / scpi_server ON THE WORKER TASK.  Because lwIP is
   single-threaded on the net task, replies are NOT written to lwIP here — they go
   into the per-connection conn_tx rings (or the cloud reply capture) and the net
   task drains them (net_tx_drain). */
int at_send_data(int conn_id, const uint8_t *buf, size_t len)
{
    /* A timed sequence's command: its reply is caught, not sent (command_handler_seq_exec). A
       step's reply (or refusal) is never the outcome of the request id of the run that carries it. */
    if (command_handler_sink_take(conn_id, buf, len)) return 0;
    command_handler_req_reply(conn_id, buf, len);   /* a request id's outcome (req_ids.h) */
    /* Cloud command channel: capture the reply (worker-local buffer) so it can be
       framed as a command.response once the worker finishes the command. */
    if (conn_id == CH_CLOUD_CONN) {
        command_handler_cloud_capture_append(buf, len);
        return 0;
    }
#if defined(BENCHPOD_EMI_TEST)
    if (conn_id == CH_EMI_CONN) { emi_test_reply(buf, len); return 0; }
#endif
    /* Real TCP conns and cloud tunnels: enqueue into the conn's TX ring; the net
       task moves it into lwIP.  All or nothing (conn_tx_write): when the ring cannot
       take the whole buffer nothing is queued and this fails, so the peer never sees a
       torn line or frame.  Callers that may meet a full ring check at_send_avail()
       first (bulk senders, DAP, UART proxy); the others close the stuck connection. */
    if (conn_tx_slot(conn_id) >= 0) {
        if (conn_tx_write(conn_id, buf, len) != len) return -1;
        net_wake();
        return 0;
    }
    return -1;
}

size_t at_send_avail(int conn_id)
{
    if (command_handler_sink_on(conn_id)) return 0xFFFFu;
    if (conn_id == CH_CLOUD_CONN)   return 0xFFFFu;   /* captured to RAM, framed once */
#if defined(BENCHPOD_EMI_TEST)
    if (conn_id == CH_EMI_CONN)     return emi_test_avail();
#endif
    /* Real TCP conns and cloud tunnels: pace against the ring free space (the net
       task, in turn, only drains a tunnel ring as fast as the TLS/WS send buffer
       allows — so bulk_pump can never overrun the wire).  This ring-based pacing
       replaced reading tcp_sndbuf / cloud_client_tunnel_avail directly, which is
       lwIP state the worker task must not touch. */
    if (conn_tx_slot(conn_id) >= 0) return conn_tx_free(conn_id);
    return 0;
}

/* Worker-side request to close a connection: flag it; the net task performs the
   actual lwIP close in net_poll and then notifies the worker (WK_CLOSED). */
int at_close_connection(int conn_id)
{
    if (conn_id < 0 || conn_id >= NET_MAX_CONN) return -1;
    s_close_req[conn_id] = 1;
    return 0;
}

/* Worker-side request to toggle Nagle: record the desired state; net applies it. */
int at_set_tcp_nodelay(int conn_id, bool enable)
{
    if (conn_id < 0 || conn_id >= NET_MAX_CONN) return -1;
    s_nodelay_req[conn_id] = enable ? 1 : 0;
    return 0;
}

/* ---- connectivity-status seam (reports the active/default interface) ---- */
wifi_state_t wifi_get_state(void)
{
    return (iface_addressed(&s_eth) || iface_addressed(&s_wifi)) ? WIFI_READY
                                                                 : WIFI_DISCONNECTED;
}
const char *wifi_get_ip(void)
{
    if (iface_addressed(&s_eth))  return s_eth.ip;   /* Ethernet preferred */
    if (iface_addressed(&s_wifi)) return s_wifi.ip;
    return "0.0.0.0";
}

const char *wifi_sta_ip(void)
{
    return iface_addressed(&s_wifi) ? s_wifi.ip : "(none)";
}
int wifi_get_rssi(int *out_rssi_dbm) { if (out_rssi_dbm) *out_rssi_dbm = -1; return -1; }

/* ---- raw TCP server callbacks ------------------------------------------ */
static int conn_id_of(void *arg) { return (int)(intptr_t)arg - 1; }

#if defined(BENCHPOD_EMI_TEST)
/* The lab page on :80 (emi_http.h). An HTTP connection takes a LAN slot like an :8080 one: an API
   request goes to the hw worker as that slot's JSON command, and the slot closes once the reply's
   line is out. The page is sent from flash. Net task only. */
enum { HTTP_NONE = 0, HTTP_WAIT, HTTP_PAGE, HTTP_API, HTTP_DONE };
static uint8_t s_http[NET_MAX_CONN];
static size_t  s_http_off[NET_MAX_CONN];
static struct altcp_pcb *s_http_listen;

static void http_finish(int id) { s_http[id] = HTTP_DONE; s_close_req[id] = 1; }

/* The first segment of a request: answer it. Anything after it is read and dropped. */
static void http_recv(int id, struct altcp_pcb *pcb, struct pbuf *p)
{
    if (s_http[id] == HTTP_WAIT) {
        char req[256];
        const u16_t n = pbuf_copy_partial(p, req, sizeof(req), 0);
        emi_http_req_t r;
        emi_http_parse(req, n, emi_page_html_len, &r);
        if (r.kind == EMI_HTTP_API && !hw_worker_can_accept(r.cmd_len)) {
            r.kind = EMI_HTTP_ERROR;
            r.head_len = (size_t)snprintf(r.head, sizeof(r.head),
                "HTTP/1.0 503 Service Unavailable\r\nContent-Length: 5\r\nConnection: close\r\n\r\nbusy\n");
        }
        if (!r.head_len || altcp_write(pcb, r.head, (u16_t)r.head_len, TCP_WRITE_FLAG_COPY) != ERR_OK) {
            http_finish(id);
        } else if (r.kind == EMI_HTTP_PAGE) {
            s_http[id] = HTTP_PAGE;
            s_http_off[id] = 0;
        } else if (r.kind == EMI_HTTP_API &&
                   hw_worker_submit_bytes(id, (const uint8_t *)r.cmd, r.cmd_len)) {
            s_http[id] = HTTP_API;
        } else {
            http_finish(id);
        }
        altcp_output(pcb);
    }
    altcp_recved(pcb, p->tot_len);
    pbuf_free(p);
}

/* The page, as fast as the send buffer takes it; closed once all of it is queued. */
static void http_page_out(int id, struct altcp_pcb *pcb)
{
    bool wrote = false;
    while (s_http_off[id] < emi_page_html_len) {
        size_t n = emi_page_html_len - s_http_off[id];
        const u16_t sb = altcp_sndbuf(pcb);
        if (sb == 0) break;
        if (n > sb) n = sb;
        if (altcp_write(pcb, emi_page_html + s_http_off[id], (u16_t)n, TCP_WRITE_FLAG_COPY) != ERR_OK) break;
        s_http_off[id] += n;
        wrote = true;
    }
    if (wrote) altcp_output(pcb);
    if (s_http_off[id] >= emi_page_html_len) http_finish(id);
}

static err_t srv_accept(void *arg, struct altcp_pcb *newpcb, err_t err);
static err_t http_accept(void *arg, struct altcp_pcb *newpcb, err_t err)
{
    (void)arg;
    const err_t r = srv_accept(NULL, newpcb, err);
    if (r == ERR_OK) {
        const int id = conn_id_of(newpcb->arg);
        if (id >= 0 && id < NET_MAX_CONN) s_http[id] = HTTP_WAIT;
    }
    return r;
}
#endif

/* The slot no longer has a connection: drop its TLS configuration reference (lan_tls_collect
   frees a retired one later, after lwIP has freed the TLS state that points at it). */
static void conn_detach(int id)
{
    conn_pcb[id] = NULL;
    s_conn_refused[id] = false;
    if (s_conn_tls[id]) { lan_tls_unref(s_conn_tls[id]); s_conn_tls[id] = NULL; }
    s_conn_fp_state[id] = 0;
}

/* The client certificate's public key hash for TLS connection id (net task, after the handshake). */
static void conn_note_client_key(int id, struct altcp_pcb *pcb)
{
    if (s_conn_fp_state[id] || !s_conn_tls[id]) return;
    mbedtls_ssl_context *ssl = altcp_tls_context(pcb);
    const mbedtls_x509_crt *peer = ssl ? mbedtls_ssl_get_peer_cert(ssl) : NULL;
    if (peer && peer->pk_raw.p && peer->pk_raw.len) {
        mbedtls_sha256(peer->pk_raw.p, peer->pk_raw.len, s_conn_fp[id], 0);
        __asm volatile("" ::: "memory");
        s_conn_fp_state[id] = 2;
        /* The hash is all the pairing check reads, on every command. The certificate itself
           (about 1 KB of heap) can go: the session ticket that carries it for resumption was
           written during the handshake, and a resumed connection gets it back from that ticket. */
        tls_peer_cert_release(ssl);
    } else {
        s_conn_fp_state[id] = 1;
    }
}

static void conn_unhook(struct altcp_pcb *pcb)
{
    altcp_arg(pcb, NULL); altcp_recv(pcb, NULL); altcp_err(pcb, NULL);
}

static err_t srv_recv(void *arg, struct altcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    int id = conn_id_of(arg);

    if (p == NULL) {                          /* remote closed */
        if (id >= 0 && id < NET_MAX_CONN) { hw_worker_submit_closed(id); conn_detach(id); }
        conn_unhook(tpcb);
        if (altcp_close(tpcb) != ERR_OK) altcp_abort(tpcb);
        return ERR_OK;
    }
    if (err != ERR_OK) { pbuf_free(p); return err; }
    if (id >= 0 && id < NET_MAX_CONN) { conn_note_client_key(id, tpcb); s_conn_rx_ms[id] = sys_now(); }
#if defined(BENCHPOD_EMI_TEST)
    if (id >= 0 && id < NET_MAX_CONN && s_http[id]) { http_recv(id, tpcb, p); return ERR_OK; }
#endif

    /* Hand the inbound bytes to the worker task (it owns command_handler).
       ALL-OR-NOTHING: only consume this pbuf if the WHOLE thing fits the worker
       queue right now; otherwise return ERR_MEM without consuming or freeing it, so
       lwIP keeps the pbuf and redelivers it later (tcp_fasttmr retries refused data
       ~every 250 ms; any later inbound segment retries it sooner) once the worker
       has drained.  The queue is sized so a full receive window always fits when
       drained (see the _Static_assert above), so this never deadlocks.

       This replaces an earlier path that consumed a prefix and then DROPPED the
       rest when the queue filled mid-pbuf — which silently TRUNCATED a fast bulk
       upload (e.g. a >=32 KB deep-replay `load_bin{psram}`): the received byte
       count never reached `total`, so the completion ack never fired and the client
       timed out.  See docs / the concurrent-capture hwe2e tests. */
    if (id >= 0 && id < NET_MAX_CONN) {
        if (!hw_worker_reserve(p->tot_len)) { s_conn_refused[id] = true; return ERR_MEM; }
        size_t reserved = (p->tot_len + HW_WORK_DATA_MAX - 1u) / HW_WORK_DATA_MAX;
        if (reserved == 0) reserved = 1;

        static uint8_t seg[HW_WORK_DATA_MAX];   /* net task only (single-threaded) */
        u16_t off = 0;
        while (off < p->tot_len) {
            u16_t n = (u16_t)(p->tot_len - off);
            if (n > sizeof(seg)) n = sizeof(seg);
            pbuf_copy_partial(p, seg, n, off);
            /* hw_worker_reserve() set the room aside, so no other producer can take it: this
               succeeds unless a teardown for this slot got parked meanwhile.  Then wait briefly
               instead of truncating the tail (the pbuf is partly consumed, it can't be
               rewound for redelivery). */
            int spins = 0;
            while (!hw_worker_submit_bytes_reserved(id, seg, n)) {
                vTaskDelay(pdMS_TO_TICKS(5));
                if (++spins >= 100) {            /* ~0.5 s: worker wedged (should never) */
                    /* We already consumed `off` bytes of this pbuf into the worker and
                       cannot rewind, so acking a prefix and dropping the tail would
                       SILENTLY TRUNCATE the stream — corrupting a deep-replay/bulk
                       upload exactly like the pre-all-or-nothing bug. Abort the
                       connection instead: the client sees a reset and can retry
                       cleanly rather than receiving a corrupt trace. */
                    LOG_W("[net] conn %d: worker wedged mid-pbuf after %u/%u bytes — "
                           "aborting to avoid silent truncation\n",
                           id, (unsigned)off, (unsigned)p->tot_len);
                    hw_worker_unreserve(reserved);
                    hw_worker_submit_closed(id);
                    conn_detach(id);
                    conn_unhook(tpcb);
                    pbuf_free(p);
                    altcp_abort(tpcb);
                    return ERR_ABRT;
                }
            }
            if (reserved) reserved--;
            off += n;
        }
        altcp_recved(tpcb, p->tot_len);
        pbuf_free(p);
        return ERR_OK;
    }
    altcp_recved(tpcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void srv_err(void *arg, err_t err)
{
    (void)err;
    int id = conn_id_of(arg);
    if (id >= 0 && id < NET_MAX_CONN) { hw_worker_submit_closed(id); conn_detach(id); }
}

/* Close connection id now and tell the worker (net task). */
static void conn_close_now(int id)
{
    if (conn_pcb[id]) {
        struct altcp_pcb *pcb = conn_pcb[id];
        conn_detach(id);
        conn_unhook(pcb);
        if (altcp_close(pcb) != ERR_OK) altcp_abort(pcb);
    }
    conn_tx_reset(id);
    hw_worker_submit_closed(id);   /* worker releases gate/stream state */
}

static void evict_views(net_evict_view_t v[NET_MAX_CONN])
{
    for (int i = 0; i < NET_MAX_CONN; i++) {
        proto_t p = conn_proto(i);
        v[i] = (net_evict_view_t){
            .open = conn_pcb[i] != NULL,
            .tls = s_conn_tls[i] != NULL,
            .json = p == PROTO_JSON || p == PROTO_UNKNOWN,
            .busy = s_close_req[i] || hw_worker_conn_busy(i) || conn_tx_used(i) > 0,
            .last_rx_ms = s_conn_rx_ms[i],
            .last_tx_ms = s_conn_tx_ms[i],
        };
    }
}

/* Clients keep their command connection open: close those idle for NET_IDLE_CLOSE_MS (net task,
   about once a second). They dial again when they need the pod. */
static void net_idle_sweep(void)
{
    static uint32_t last;
    uint32_t now = sys_now();
    if (now - last < 1000u) return;
    last = now;
    net_evict_view_t v[NET_MAX_CONN];
    evict_views(v);
    for (int i = 0; i < NET_MAX_CONN; i++) {
        if (!net_evict_idle(&v[i], now, NET_IDLE_CLOSE_MS)) continue;
        LOG_D("[net] closing connection %d: idle for %lu s\n", i, (unsigned long)((now - v[i].last_tx_ms) / 1000u));
        conn_close_now(i);
    }
}

static int tls_sessions(void)
{
    int n = 0;
    for (int i = 0; i < NET_MAX_CONN; i++) if (s_conn_tls[i]) n++;
    return n;
}

/* May a new connection on the TLS listener get a TLS session? Called by the TLS layer before it
   allocates the session (altcp_tls_bp_set_admit), with the new inner TCP connection. A refused
   client costs no heap. When all sessions are taken, the one idle the longest makes room (the
   close frees its TLS state before the new session is allocated). Net task. */
static bool tls_pre_accept(struct altcp_pcb *inner)
{
    /* The refusals srv_accept makes anyway: LAN closed, no free slot. Not counted as TLS refusals. */
    bool usb = ip4_addr_eq(ip_2_ip4(altcp_get_ip(inner, 1)), netif_ip4_addr(&s_usb_netif));
    if (!usb && !s_lan_up) return false;

    if (tls_sessions() >= LAN_TLS_MAX_SESSIONS) {
        /* All taken: the one idle the longest makes room (net_evict.h). */
        net_evict_view_t v[NET_MAX_CONN];
        evict_views(v);
        uint32_t now = sys_now();
        int old = net_evict_pick(v, NET_MAX_CONN, now, NET_EVICT_MIN_IDLE_MS);
        if (old >= 0) {
            LOG_I("[net] TLS: closing connection %d (idle %lu ms) for a new client\n", old,
                  (unsigned long)(now - v[old].last_tx_ms));
            conn_close_now(old);
        }
    }
    bool free_slot = false;
    for (int i = 0; i < NET_MAX_CONN; i++) {
        if (conn_pcb[i] == NULL && !hw_worker_conn_busy(i)) { free_slot = true; break; }
    }
    if (!free_slot) return false;
    if (tls_sessions() >= LAN_TLS_MAX_SESSIONS ||
        !tls_admit_pre_ok(sys_health_heap_free(), sys_health_heap_largest(), pod_policy_post_quantum())) {
        s_tls_refused++;
        LOG_W("[net] TLS client refused: %d sessions, %u B heap free, largest block %u B\n",
              tls_sessions(), sys_health_heap_free(), sys_health_heap_largest());
        return false;
    }
    return true;
}

/* arg: the listener's TLS configuration, NULL for the plaintext listener, &k_scpi_listener for
   the SCPI port. */
static err_t srv_accept(void *arg, struct altcp_pcb *newpcb, err_t err)
{
    bool scpi_port = arg == &k_scpi_listener;
    struct altcp_tls_config *tls = scpi_port ? NULL : arg;
    if (err != ERR_OK || newpcb == NULL) return ERR_VAL;

    int id = -1;
    /* Not a slot whose previous connection's close the worker has not handled yet: its state
       (upload mode, SWD session, busy gate) and late replies still belong to that client. */
    for (int i = 0; i < NET_MAX_CONN; i++) {
        if (conn_pcb[i] == NULL && !hw_worker_conn_busy(i)) { id = i; break; }
    }
    if (id < 0) { altcp_abort(newpcb); return ERR_ABRT; }   /* too many clients */

    /* The LAN policy is for the external LAN (Ethernet, Wi-Fi). The USB network adapter means
       physical presence: it stays reachable under "off" too (pod_policy.h). So does plaintext
       under HTTPS-only: the USB link never crosses a network. The local address is enough to tell
       because net_ip4_input_hook drops packets for the USB subnet that arrive on another interface
       (lwIP alone is weak host: any address on any interface). */
    bool usb = ip4_addr_eq(ip_2_ip4(altcp_get_ip(newpcb, 1)), netif_ip4_addr(&s_usb_netif));
    if (!usb && !s_lan_up) { altcp_abort(newpcb); return ERR_ABRT; }
    /* HTTPS-only (the default from 4.0.0): plaintext :8080 from the external LAN only for SCPI,
       when that is on (command_handler_transport refuses JSON there). */
    if (!tls && !usb && s_https_only && !s_scpi) { altcp_abort(newpcb); return ERR_ABRT; }
    if (scpi_port && !s_scpi) { altcp_abort(newpcb); return ERR_ABRT; }   /* SCPI off: no :5025 */
    /* The TLS layer asked tls_pre_accept before it set the session up, which made room (evicted
       the longest-idle connection) or refused. This is the check on what is there now. */
    if (tls && (tls_sessions() >= LAN_TLS_MAX_SESSIONS ||
                !tls_admit_ok(sys_health_heap_free(), sys_health_heap_largest()))) {
        s_tls_refused++;
        LOG_W("[net] TLS client refused: %d sessions, %u B heap free, largest block %u B\n",
              tls_sessions(), sys_health_heap_free(), sys_health_heap_largest());
        altcp_abort(newpcb);
        return ERR_ABRT;
    }

    conn_tx_reset(id);           /* clear any stale bytes from a prior conn on this slot */
#if defined(BENCHPOD_EMI_TEST)
    s_http[id] = HTTP_NONE;      /* http_accept marks its own */
#endif
    s_close_req[id]   = 0;
    s_nodelay_req[id] = -1;
    s_conn_rx_ms[id] = s_conn_tx_ms[id] = sys_now();
    s_conn_scpi_port[id] = scpi_port;
    /* The slot's previous connection is closed on the worker too (accept skips busy slots), so its
       protocol is back to unknown: the SCPI port starts in SCPI, whatever the first byte. */
    if (scpi_port) conn_proto_set(id, PROTO_SCPI);
    conn_pcb[id] = newpcb;
    s_conn_usb[id] = usb;
    s_conn_refused[id] = false;
    s_conn_tls[id] = tls;
    s_conn_fp_state[id] = 0;
    if (tls) lan_tls_ref(tls);
    altcp_setprio(newpcb, TCP_PRIO_MIN);
    /* a dead idle client frees its slot (~50 s) */
    altcp_keepalive_enable(newpcb, TCP_KEEPIDLE_DEFAULT, TCP_KEEPINTVL_DEFAULT, TCP_KEEPCNT_DEFAULT);
    altcp_arg(newpcb, (void *)(intptr_t)(id + 1));
    altcp_recv(newpcb, srv_recv);
    altcp_err(newpcb, srv_err);
    return ERR_OK;
}

/* Drain the per-connection TX rings the worker filled: real TCP conns straight
   into lwIP (bounded by tcp_sndbuf), cloud tunnels via the WS framing (bounded by
   the TLS/WS send buffer).  Net task only. */
static void net_tx_drain(bool usb_only)
{
    for (int id = 0; id < NET_MAX_CONN; id++) {
        struct altcp_pcb *pcb = conn_pcb[id];
        if (!pcb || (usb_only && !s_conn_usb[id])) continue;
        if (hw_worker_conn_busy(id)) continue;   /* (cannot be: accept skips busy slots) */
#if defined(BENCHPOD_EMI_TEST)
        if (s_http[id] == HTTP_PAGE) { http_page_out(id, pcb); continue; }
        if (s_http[id] == HTTP_WAIT || s_http[id] == HTTP_DONE) continue;
        bool http_line_out = false;
#endif
        bool wrote = false;
        const uint8_t *chunk;
        size_t n;
        while ((n = conn_tx_peek(id, &chunk)) > 0) {
            u16_t sb = altcp_sndbuf(pcb);
            if (sb == 0) break;
            if (n > sb) n = sb;
            if (altcp_write(pcb, chunk, (u16_t)n, TCP_WRITE_FLAG_COPY) != ERR_OK) break;
#if defined(BENCHPOD_EMI_TEST)
            if (s_http[id] == HTTP_API && memchr(chunk, '\n', n)) http_line_out = true;
#endif
            conn_tx_advance(id, n);
            wrote = true;
        }
        if (wrote) { altcp_output(pcb); s_conn_tx_ms[id] = sys_now(); }
#if defined(BENCHPOD_EMI_TEST)
        if (http_line_out) http_finish(id);   /* the API reply is one line */
#endif
        /* A TLS connection whose plaintext srv_recv refused: hand it back once there is room
           (plaintext TCP retries by itself on the next segment or tcp_fasttmr). */
        if (s_conn_refused[id] && s_conn_tls[id] && hw_worker_can_accept(HW_WORK_DATA_MAX)) {
            s_conn_refused[id] = false;
            altcp_tls_bp_kick(pcb);
        }
    }
    if (usb_only) return;
    for (int t = 0; t < CH_CLOUD_TUNNEL_CONN_COUNT; t++) {
        int id = CH_CLOUD_TUNNEL_CONN + t;
        size_t used = conn_tx_used(id);
        if (!used) continue;
        const uint8_t *chunk;
        if (hw_worker_conn_busy(id)) {
            /* The previous session's reset has not reached the worker yet: whatever is in the
               ring is that session's late output, not for the tunnel now on this slot. */
            size_t n = conn_tx_peek(id, &chunk);
            conn_tx_advance(id, n);
            continue;
        }
        size_t avail = cloud_client_tunnel_avail(id);   /* raw bytes the WS buffer can take now */
        if (avail == 0) continue;
        size_t n = conn_tx_peek(id, &chunk);
        if (n > avail) n = avail;
        conn_tx_advance(id, cloud_client_tunnel_out(id, chunk, n));   /* only what went out */
    }
}

/* Apply the transport-control actions the worker requested (it can't touch lwIP):
   toggle Nagle, and close sockets (then tell the worker to clean up its state). */
static void net_apply_worker_requests(void)
{
    for (int id = 0; id < NET_MAX_CONN; id++) {
        /* Exchange, not read-then-clear: the worker shares this task's priority, so a request
           written between the read and the clear would be lost. */
        int8_t nd = __atomic_exchange_n(&s_nodelay_req[id], (int8_t)-1, __ATOMIC_ACQ_REL);
        if (nd >= 0) {
            if (conn_pcb[id]) {
                if (nd) altcp_nagle_disable(conn_pcb[id]);
                else                   altcp_nagle_enable(conn_pcb[id]);
            }
        }
        if (s_close_req[id]) {
            s_close_req[id] = 0;
            conn_close_now(id);
        }
    }
}

/* If the worker finished a cloud command.request, frame + send its reply. */
static void net_frame_cloud_reply(void)
{
    char        req_id[BP_TUNNEL_ID_MAX];
    static char reply[BP_CLOUD_REPLY_MAX];   /* net task only */
    size_t rl = 0;
    if (hw_worker_take_cloud_reply(req_id, sizeof(req_id), reply, sizeof(reply), &rl))
        cloud_client_send_command_response(req_id, reply, rl);
}

static struct altcp_pcb *s_listen;       /* :8080 (srv_accept applies the LAN policy) */
static struct altcp_pcb *s_scpi_listen;  /* :5025, SCPI only (srv_accept refuses it while SCPI is off) */
static struct altcp_pcb *s_tls_listen;   /* :8443, with s_tls_listen_cfg */
static struct altcp_tls_config *s_tls_listen_cfg;
static uint32_t s_tls_listen_gen;

static struct altcp_pcb *listen_on(struct altcp_pcb *pcb, u16_t port, void *arg)
{
    if (pcb == NULL) return NULL;
    if (altcp_bind(pcb, IP_ANY_TYPE, port) != ERR_OK) { altcp_close(pcb); return NULL; }
    struct altcp_pcb *l = altcp_listen(pcb);
    if (l == NULL) { altcp_close(pcb); return NULL; }
    altcp_arg(l, arg);
    altcp_accept(l, srv_accept);
    return l;
}

/* Start the :8443 listener, or give it the current certificate. Open TLS sessions keep the
   configuration they started with (lan_tls_ref). The listener stays open across a change: closing
   and binding :8443 again fails in lwIP while a connection (say, the one that installed the new
   certificate) still has that local port, and the port would then go dark. */
static void tls_listener_sync(void)
{
    struct altcp_tls_config *cfg = lan_tls_config();
    s_tls_listen_gen = lan_tls_generation();
    if (s_tls_listen && s_tls_listen_cfg == cfg) return;
    if (s_tls_listen && cfg) {
        altcp_tls_bp_set_listen_config(s_tls_listen, cfg);
        altcp_arg(s_tls_listen, cfg);   /* srv_accept's arg: the configuration accepted conns hold */
        lan_tls_ref(cfg);
        lan_tls_unref(s_tls_listen_cfg);
        s_tls_listen_cfg = cfg;
        log_printf("[net] :%d now serves the new certificate\n", LAN_TLS_PORT);
        return;
    }
    if (s_tls_listen) {
        altcp_accept(s_tls_listen, NULL);
        altcp_close(s_tls_listen);
        s_tls_listen = NULL;
    }
    if (s_tls_listen_cfg) { lan_tls_unref(s_tls_listen_cfg); s_tls_listen_cfg = NULL; }
    if (!cfg) return;
    s_tls_listen = listen_on(altcp_tls_new(cfg, IPADDR_TYPE_ANY), LAN_TLS_PORT, cfg);
    altcp_tls_bp_set_admit(tls_pre_accept);
    if (s_tls_listen) {
        s_tls_listen_cfg = cfg;
        lan_tls_ref(cfg);
    } else {
        LOG_W("[net] could not listen on :%d\n", LAN_TLS_PORT);
    }
}

static void server_start(void)
{
    if (!s_listen) s_listen = listen_on(altcp_tcp_new_ip_type(IPADDR_TYPE_ANY), TCP_SERVER_PORT, NULL);
    if (!s_scpi_listen)
        s_scpi_listen = listen_on(altcp_tcp_new_ip_type(IPADDR_TYPE_ANY), SCPI_RAW_PORT, (void *)&k_scpi_listener);
    tls_listener_sync();
#if defined(BENCHPOD_EMI_TEST)
    if (!s_http_listen) {
        s_http_listen = listen_on(altcp_tcp_new_ip_type(IPADDR_TYPE_ANY), EMI_HTTP_PORT, NULL);
        if (s_http_listen) altcp_accept(s_http_listen, http_accept);
        else LOG_W("[net] could not listen on :%d (the lab page)\n", EMI_HTTP_PORT);
    }
#endif
}

/* ---- DHCP management (per interface) ----------------------------------- */
/* Drive the pure net_dhcp_step() state machine and perform the side effect it
   asks for. Link state is POLLED here (netif_is_link_up) every ~500 ms tick, so
   there is no dependence on a link-change callback edge being delivered — a
   missed edge can no longer strand us at 0.0.0.0 (net_dhcp self-heals from OFF
   when the link is up). */
static void eth_reset_addr_state(void);

static void dhcp_process(net_if_t *i)
{
    struct netif *netif = &i->netif;
    const char *tag = i->is_eth ? "eth" : "wifi";

    bool link_up   = netif_is_link_up(netif);
    bool has_lease = dhcp_supplied_address(netif);
    bool ip_changed = has_lease &&
                      strcmp(ip4addr_ntoa(netif_ip4_addr(netif)), i->ip) != 0;

#if defined(BENCHPOD_WIFI_BRIDGE)
    /* Built-in Wi-Fi is configured: it wins over a bridge, so no address through the bridge.
       Clearing the built-in Wi-Fi ends this, and the OFF state then DISCOVERs. */
    if (i->is_eth && wifi_bridge_ignored()) {
        (void)wifi_bridge_take_joined();
        if (i->dhcp.state != NET_DHCP_OFF) {
            eth_reset_addr_state();
            LOG_W("[net] eth: Wi-Fi bridge ignored, built-in Wi-Fi is configured\n");
        }
        return;
    }
    /* The Ethernet goes into a Wi-Fi bridge that just joined: DISCOVER now. Its earlier tries
       were dropped while it was joining, and lwIP's backoff would wait up to ~16 s more. */
    if (i->is_eth && wifi_bridge_take_joined() && link_up && i->dhcp.state != NET_DHCP_OFF) {
        /* With a lease: maybe another network now. Ask to keep the address (RFC 2131 INIT-REBOOT):
           the same network says yes and connections survive, another one says no. */
        if (has_lease) {
            dhcp_network_changed_link_up(netif);
        } else {
            dhcp_start(netif);
        }
        log_printf("[net] eth DHCP: the Wi-Fi bridge joined, requesting again\n");
    }
#endif
    switch (net_dhcp_step(&i->dhcp, link_up, has_lease, ip_changed, DHCP_REKICK_TICKS)) {
    case NET_DHCP_DO_DISCOVER:
        ip_addr_set_zero_ip4(&netif->ip_addr);
        ip_addr_set_zero_ip4(&netif->netmask);
        ip_addr_set_zero_ip4(&netif->gw);
        dhcp_start(netif);
        LOG_D("[net] %s DHCP: requesting address...\n", tag);
        break;
    case NET_DHCP_DO_REKICK:
        /* No static fallback: keep retrying forever so a slow/awkward home router
           is tolerated. lwIP retransmits DISCOVER on its own fine timer; this is
           a coarse backstop that forces a fresh DISCOVER if a lease still hasn't
           arrived after ~20 s (e.g. after the router finishes rebooting).

           Escalation (wired only): if several re-kicks in a row still yield no
           lease, re-sending DISCOVER clearly isn't the problem — the MAC/PHY or
           autoneg is likely wedged (a state a power cycle "fixes"). Do a PHY soft
           reset to re-establish the link from scratch, then re-acquire. This is
           the self-heal for a boot that got stuck at "requesting address" forever. */
        /* Only when nothing arrives: frames still coming in (ARP, mDNS, a laptop's chatter) mean
           the PHY and MAC work and the network simply gives no lease (no DHCP server, e.g. a
           laptop on the cable for BPMON), and resetting the PHY then only drops the link every
           minute. And at most once per DHCP_ESCALATE_GAP_MS. */
        bool rx_moved = false;
        if (i->is_eth) {
            rx_moved = s_eth_diag_primed && s_eth_diag.rx_frames != s_dhcp_rx_mark;
            s_dhcp_rx_mark = s_eth_diag.rx_frames;
            if (rx_moved) i->dhcp_fails = 0;
        }
        if (i->is_eth && ++i->dhcp_fails >= DHCP_ESCALATE_REKICKS &&
            (!s_dhcp_escalated || (uint32_t)(HAL_GetTick() - s_dhcp_escalate_ms) >= DHCP_ESCALATE_GAP_MS)) {
            s_dhcp_escalated = true;
            s_dhcp_escalate_ms = HAL_GetTick();
            i->dhcp_fails = 0;
            i->dhcp.state = NET_DHCP_OFF;   /* re-DISCOVER once the link is back up */
            i->dhcp.wait_ticks = 0;
            ethernetif_phy_restart(netif);
            log_repeat_failf(&i->dhcp_rep, BP_LOG_WARN, "[net] %s DHCP: no lease yet", tag);
            LOG_D("[net] %s DHCP: no lease after %d re-kicks — PHY reset + re-acquire\n",
                   tag, DHCP_ESCALATE_REKICKS);
            eth_diag_print();   /* the state that led to the reset */
            break;
        }
        dhcp_start(netif);
        log_repeat_failf(&i->dhcp_rep, BP_LOG_WARN, "[net] %s DHCP: no lease yet", tag);
        LOG_D("[net] %s DHCP: still no lease, re-probing%s...\n", tag,
                   rx_moved ? " (frames arrive: the link works, no PHY reset)" : "");
        if (i->is_eth && log_on(BP_LOG_DEBUG)) eth_diag_print();
        break;
    case NET_DHCP_DO_BOUND:
        i->dhcp_fails = 0;
        strncpy(i->ip, ip4addr_ntoa(netif_ip4_addr(netif)), sizeof(i->ip) - 1);
        mdns_resp_announce(netif);   /* broadcast the now-valid A record */
        (void)log_repeat_ok(&i->dhcp_rep);
        log_printf("[net] %s DHCP: ip=%s\n", tag, i->ip);
        break;
    case NET_DHCP_DO_IPCHANGE:
        /* Bound but the router handed out a different address on renew/rebind. */
        strncpy(i->ip, ip4addr_ntoa(netif_ip4_addr(netif)), sizeof(i->ip) - 1);
        mdns_resp_announce(netif);   /* re-broadcast the new A record */
        log_printf("[net] %s DHCP: address changed -> %s\n", tag, i->ip);
        break;
    case NET_DHCP_DO_LINKDOWN:
        strcpy(i->ip, "0.0.0.0");
        log_printf("[net] %s link down\n", tag);
        break;
    case NET_DHCP_DO_NOTHING:
    default:
        break;
    }
}

/* Ethernet-priority default route: wired when it has an address, else Wi-Fi when
   it is associated + addressed. Outbound traffic (cloud_client) follows this. */
static void update_default_route(void)
{
    struct netif *want = &s_eth.netif;   /* default to wired */
    if (iface_addressed(&s_eth) && netif_is_link_up(&s_eth.netif)) {
        want = &s_eth.netif;
    } else if (iface_addressed(&s_wifi) && netif_is_link_up(&s_wifi.netif)) {
        want = &s_wifi.netif;
    }
    if (netif_default != want) {
        netif_set_default(want);
        log_printf("[net] default route -> %s\n", (want == &s_eth.netif) ? "eth" : "wifi");
    }
}

/* LWIP_HOOK_IP4_ROUTE_SRC (config/lwipopts.h): pick the outbound netif by source
   address, then eth-first on a shared subnet. Mirrors update_default_route()'s
   priority; returning NULL lets lwIP fall back to its subnet scan + default route.
   src is NULL when lwIP calls this after that scan found nothing. */
static void route_if_fill(net_route_if_t *r, const struct netif *n)
{
    r->ip     = ip4_addr_get_u32(netif_ip4_addr(n));
    r->mask   = ip4_addr_get_u32(netif_ip4_netmask(n));
    r->usable = netif_is_up(n) && netif_is_link_up(n) && r->ip != 0;
}

const char *net_uplink_name(uint32_t local_ip)
{
    net_route_if_t ifs[3];
    route_if_fill(&ifs[0], &s_eth.netif);
    route_if_fill(&ifs[1], &s_wifi.netif);
    route_if_fill(&ifs[2], &s_usb_netif);   /* through `benchpod usb-bridge` on the computer */
    switch (net_route_owner(ifs, 3, local_ip)) {
    case 0:  return "eth";
    case 1:  return "wifi";
    case 2:  return "usb";
    default: return "unknown";
    }
}

struct netif *net_route_src_hook(const ip4_addr_t *src, const ip4_addr_t *dest)
{
    struct netif *order[3] = { &s_eth.netif, &s_wifi.netif, &s_usb_netif };   /* priority */
    net_route_if_t ifs[3];
    for (int k = 0; k < 3; k++) route_if_fill(&ifs[k], order[k]);
    int i = net_route_pick(ifs, 3, src ? ip4_addr_get_u32(src) : 0, ip4_addr_get_u32(dest));
    return (i < 0) ? NULL : order[i];
}

/* LWIP_HOOK_IP4_INPUT (config/lwipopts.h): drop a packet for the USB link's subnet that came in
   on another interface. srv_accept marks a connection "USB link" by its local address, which is
   only sound because of this. Returns 1 when the packet was eaten (freed here). */
int net_ip4_input_hook(struct pbuf *p, struct netif *inp)
{
    if (p == NULL || p->len < IP_HLEN) return 0;   /* ip4_input drops it itself */
    const struct ip_hdr *iph = (const struct ip_hdr *)p->payload;
    if (net_route_usb_ingress_drop(ip4_addr_get_u32(&iph->dest), inp == &s_usb_netif,
                                   ip4_addr_get_u32(netif_ip4_addr(&s_usb_netif)),
                                   ip4_addr_get_u32(netif_ip4_netmask(&s_usb_netif)))) {
        static uint32_t s_dropped;
        if ((s_dropped++ & 0xFFu) == 0)
            LOG_D("[net] dropped a packet for the USB link that arrived on %c%c (%lu so far)\n",
                       inp ? inp->name[0] : '?', inp ? inp->name[1] : '?', (unsigned long)s_dropped);
        pbuf_free(p);
        return 1;
    }
    return 0;
}

/* Clear the wired netif's address + DHCP state so acquisition restarts clean. */
static void eth_reset_addr_state(void)
{
    dhcp_stop(&s_eth.netif);
    ip_addr_set_zero_ip4(&s_eth.netif.ip_addr);
    ip_addr_set_zero_ip4(&s_eth.netif.netmask);
    ip_addr_set_zero_ip4(&s_eth.netif.gw);
    s_eth.dhcp.state   = NET_DHCP_OFF;   /* dhcp_process re-DISCOVERs when the link is up */
    s_eth.dhcp.wait_ticks = 0;
    s_eth.dhcp_fails   = 0;
    strcpy(s_eth.ip, "0.0.0.0");
}

/* Apply a latched `eth` stop/start/restart request. Runs on the net task only
   (net_poll), so it can touch HAL_ETH + lwIP directly. */
static void net_eth_apply_request(void)
{
    /* Atomic read-and-clear: a request from the worker between a read and a clear was lost. */
    eth_req_t req = __atomic_exchange_n(&s_eth_req, ETH_REQ_NONE, __ATOMIC_ACQ_REL);
    if (req == ETH_REQ_NONE) return;

    switch (req) {
    case ETH_REQ_DOWN:
        s_eth_admin_down = true;
        ethernetif_stop(&s_eth.netif);
        eth_reset_addr_state();
        update_default_route();          /* fail over to Wi-Fi if it's up */
        log_printf("[net] eth: stopped (admin down)\n");
        break;
    case ETH_REQ_SPEED:
        s_eth_admin_down = false;
        eth_reset_addr_state();
        if (ethernetif_force_speed(&s_eth.netif, s_eth_force_mbit, s_eth_force_full) != 0) {
            LOG_W("[net] eth: forcing the link mode failed (MDIO write)\n");
            break;
        }
        if (s_eth_force_mbit == 0) {
            log_printf("[net] eth: autonegotiation restored, re-acquiring link + DHCP\n");
        } else {
            log_printf("[net] eth: link forced to %d M %s, re-acquiring link + DHCP%s\n",
                   s_eth_force_mbit, s_eth_force_full ? "full" : "half",
                   s_eth_force_full ? " (a switch port that autonegotiates falls back to HALF:"
                                      " expect a duplex mismatch)" : "");
        }
        break;
    case ETH_REQ_REFCLK: {
        uint32_t hz = 0;
        s_eth_admin_down = false;
        eth_reset_addr_state();
        (void)ethernetif_measure_refclk(&s_eth.netif, &hz);
        s_eth_refclk_hz = hz;
        s_eth_refclk_seq++;
        if (hz == 0) {
            log_printf("[net] eth refclk: no edges on PA1 — the PHY is not driving the RMII clock\n");
        } else {
            long ppm = ((long long)hz - 50000000LL) * 1000000LL / 50000000LL;
            log_printf("[net] eth refclk: %lu Hz (%+ld ppm vs 50 MHz, measured against the MCU crystal)\n",
                   (unsigned long)hz, ppm);
        }
        break;
    }
    case ETH_REQ_LOOPBACK: {
        eth_loopback_result_t r;
        s_eth_admin_down = false;
        eth_reset_addr_state();
        if (ethernetif_loopback_test(&s_eth.netif, s_eth_lb_mbit, s_eth_lb_n, &r) != 0)
            LOG_W("[net] eth loopback: could not put the PHY in loopback (MDIO write)\n");
        else
            log_printf("[net] eth loopback %dM: sent %lu, back %lu, intact %lu, corrupt %lu, "
                   "crc %lu, align %lu, tx fail %lu\n",
                   r.mbit, (unsigned long)r.sent, (unsigned long)r.received,
                   (unsigned long)r.intact, (unsigned long)r.corrupt,
                   (unsigned long)r.crc, (unsigned long)r.align, (unsigned long)r.tx_fail);
        s_eth_lb_result = r;
        __atomic_store_n(&s_eth_lb_seq, s_eth_lb_seq + 1u, __ATOMIC_RELEASE);   /* publish the result first */
        break;
    }
    case ETH_REQ_UP:
    case ETH_REQ_RESTART:
        s_eth_admin_down = false;
        eth_reset_addr_state();
        ethernetif_phy_restart(&s_eth.netif);   /* link re-negotiates; check_state re-ups */
        log_printf("[net] eth: %s — PHY reset, re-acquiring link + DHCP\n",
               req == ETH_REQ_UP ? "started" : "restarted");
        break;
    default:
        break;
    }
}

#if !defined(BENCHPOD_EMI_TEST)   /* the EMC test build watches its own stream (emi_test.c) */
/* Ethernet with its link up that does not work any more (ethernetif_stuck) restarts after
   RECOVERY_LINK_DOWN_MS, within the limits of recovery.h. */
static void eth_stuck_poll(uint32_t now)
{
    static recovery_t r;
    static uint32_t since;
    uint32_t no_resets = RECOVERY_RESETS_MAX;
    if (!ethernetif_stuck()) since = 0;
    else if (!since) since = now ? now : 1u;
    if (recovery_poll(&r, now, 0, since ? now - since : 0u, &no_resets) != RECOVERY_ETH_RESTART) return;
    recovery_done(&r, RECOVERY_ETH_RESTART, now, &no_resets);
    log_self_recovery("ethernet", "started");
    net_eth_restart();
}
#endif

/* Public control seam (see net_server.h). Callable from any task — these only
   latch a request; net_poll() applies it on the net task. */
void net_eth_stop(void)    { s_eth_req = ETH_REQ_DOWN; }
void net_eth_start(void)   { s_eth_req = ETH_REQ_UP; }
void net_eth_restart(void) { s_eth_req = ETH_REQ_RESTART; }
/* Ask for a reference-clock measurement, then poll net_eth_refclk_result(): it returns
   true once seq has moved past the value captured before the request. */
void net_eth_refclk_measure(void) { s_eth_req = ETH_REQ_REFCLK; }
uint32_t net_eth_refclk_seq(void) { return s_eth_refclk_seq; }
bool net_eth_refclk_result(uint32_t since_seq, uint32_t *hz_out)
{
    if (s_eth_refclk_seq == since_seq) return false;
    if (hz_out) *hz_out = s_eth_refclk_hz;
    return true;
}

void net_eth_loopback(int mbit, uint32_t n)
{
    s_eth_lb_mbit = mbit;
    s_eth_lb_n    = n;
    s_eth_req     = ETH_REQ_LOOPBACK;
}
uint32_t net_eth_loopback_seq(void) { return s_eth_lb_seq; }
bool net_eth_loopback_result(uint32_t since_seq, eth_loopback_result_t *out)
{
    if (__atomic_load_n(&s_eth_lb_seq, __ATOMIC_ACQUIRE) == since_seq) return false;
    if (out) *out = s_eth_lb_result;
    return true;
}

void net_eth_force_speed(int mbit, int full)
{
    s_eth_force_mbit = mbit;
    s_eth_force_full = full;
    s_eth_req = ETH_REQ_SPEED;
}

/* ---- mDNS / DNS-SD responder ------------------------------------------------
   Advertises the pod as "_benchpod._tcp" so a client can browse the LAN and
   enumerate every pod at once (one PTR -> N instances, each with its own A
   record + TXT). The hostname and DNS-SD instance name are made unique from a
   slice of the device's Ed25519 public key, and the full public key travels in
   the TXT record as the stable, collision-proof identifier. The same hostname
   is registered on both netifs, so a multihomed pod shows up once and resolves
   to whichever interface answered. ---------------------------------------- */
static char s_mdns_host[24];   /* "benchpod-a1b2c3"               */
static char s_mdns_inst[32];   /* "BenchPod a1b2c3" (instance)    */
static char s_mdns_id[B64URL_ENCODED_LEN(DEVICE_ID_PUBLIC_LEN) + 1]; /* full pubkey */

static void mdns_build_identity(void)
{
    if (s_mdns_host[0]) return;                 /* build once */
    uint8_t pub[DEVICE_ID_PUBLIC_LEN] = {0};
    device_identity_get_public(pub);            /* leaves zeros if id not ready */

    /* 3-byte slice -> 6 hex chars: a 16M-instance space, ample for a bench LAN. */
    snprintf(s_mdns_host, sizeof(s_mdns_host), "benchpod-%02x%02x%02x",
             pub[0], pub[1], pub[2]);
    snprintf(s_mdns_inst, sizeof(s_mdns_inst), "BenchPod %02x%02x%02x",
             pub[0], pub[1], pub[2]);
    b64url_encode(pub, sizeof(pub), s_mdns_id, sizeof(s_mdns_id));
}

/* TXT builder: clients read these to tell pods apart without connecting. */
static void mdns_txt(struct mdns_service *svc, void *arg)
{
    (void)arg;
    char kv[B64URL_ENCODED_LEN(DEVICE_ID_PUBLIC_LEN) + 8];
    int n;
    n = snprintf(kv, sizeof(kv), "id=%s",   s_mdns_id);       mdns_resp_add_service_txtitem(svc, kv, n);
    n = snprintf(kv, sizeof(kv), "host=%s", s_mdns_host);     mdns_resp_add_service_txtitem(svc, kv, n);
    n = snprintf(kv, sizeof(kv), "port=%d", TCP_SERVER_PORT); mdns_resp_add_service_txtitem(svc, kv, n);
    if (s_tls_listen) {
        n = snprintf(kv, sizeof(kv), "tls=%d", LAN_TLS_PORT);    mdns_resp_add_service_txtitem(svc, kv, n);
    }
    n = snprintf(kv, sizeof(kv), "https_only=%d", s_https_only ? 1 : 0);
    mdns_resp_add_service_txtitem(svc, kv, n);
    /* The client API level (features.toml api), so a client can tell before it connects. */
    n = snprintf(kv, sizeof(kv), "api=%u", (unsigned)BP_API);
    mdns_resp_add_service_txtitem(svc, kv, n);
}

static void mdns_register(struct netif *netif)
{
    mdns_build_identity();
    if (mdns_resp_add_netif(netif, s_mdns_host) != ERR_OK) return;
    mdns_resp_add_service(netif, s_mdns_inst, "_benchpod", DNSSD_PROTO_TCP,
                          TCP_SERVER_PORT, mdns_txt, NULL);
    /* With SCPI on (pod_policy.h), VISA / LXI discovery finds the pod as a raw socket instrument on
       the usual port (TCPIP::<host>::5025::SOCKET). :8080 still speaks SCPI too, for setups made
       before 5025 existed. */
    if (s_scpi)
        mdns_resp_add_service(netif, s_mdns_inst, "_scpi-raw", DNSSD_PROTO_TCP,
                              SCPI_RAW_PORT, NULL, NULL);
}

/* LAN policy "off" (pod_policy.h): the external LAN (Ethernet, Wi-Fi) gets no :8080 connections
   and no mDNS advertisement; the cloud link and USB (console and network adapter) are untouched.
   The worker asks (pod_policy_on_lan_change); the net task applies it, since it owns lwIP. */
static volatile int8_t s_lan_req = -1;   /* -1 none, 0 = stop LAN access, 1 = start it */

static void lan_access(bool up)
{
    if (up == s_lan_up) return;
    s_lan_up = up;
    if (up) {
        mdns_register(&s_eth.netif);
        mdns_register(&s_wifi.netif);
        if (iface_addressed(&s_eth))  mdns_resp_announce(&s_eth.netif);
        if (iface_addressed(&s_wifi)) mdns_resp_announce(&s_wifi.netif);
    } else {
        mdns_resp_remove_netif(&s_eth.netif);
        mdns_resp_remove_netif(&s_wifi.netif);
        for (int id = 0; id < NET_MAX_CONN; id++)
            if (conn_pcb[id] && !s_conn_usb[id]) s_close_req[id] = 1;   /* net_apply_worker_requests */
    }
    log_printf("[net] external LAN access %s\n", up ? "on" : "off (policy; USB stays on)");
}

bool net_conn_on_usb(int conn_id)
{
    return conn_id >= 0 && conn_id < NET_MAX_CONN && conn_pcb[conn_id] && s_conn_usb[conn_id];
}

bool net_conn_on_tls(int conn_id)
{
    return conn_id >= 0 && conn_id < NET_MAX_CONN && conn_pcb[conn_id] && s_conn_tls[conn_id];
}

bool net_conn_lan_paired(int conn_id)
{
    if (!net_conn_on_tls(conn_id) || s_conn_fp_state[conn_id] != 2) return false;
    return lan_tls_client_known(s_conn_fp[conn_id]);
}

int net_conn_client_key(int conn_id, uint8_t fp[LAN_CLIENT_FP_LEN])
{
    if (!net_conn_on_tls(conn_id)) return -1;
    if (s_conn_fp_state[conn_id] != 2) return 0;
    memcpy(fp, s_conn_fp[conn_id], LAN_CLIENT_FP_LEN);
    return 1;
}

int net_tls_sessions(void) { return tls_sessions(); }

void pod_policy_on_lan_change(pod_lan_policy_t now) { s_lan_req = (now == POD_LAN_OFF) ? 0 : 1; }
/* New connections look at it; a flag is enough. */
void pod_policy_on_post_quantum_change(bool on) { altcp_tls_bp_set_hybrid(on); }
void pod_policy_on_https_only_change(bool on) { s_https_req = on ? 1 : 0; }
void pod_policy_on_scpi_change(bool on) { s_scpi_req = on ? 1 : 0; }

/* HTTPS-only (pod_policy.h): plaintext :8080 connections from the external LAN close and new
   ones are refused (srv_accept). The USB link keeps plaintext. Net task. */
static void https_only_apply(bool on)
{
    if (on == s_https_only) return;
    s_https_only = on;
    if (on)
        for (int id = 0; id < NET_MAX_CONN; id++)
            if (conn_pcb[id] && !s_conn_usb[id] && !s_conn_tls[id]) s_close_req[id] = 1;
    /* The TXT record carries the setting: tell the LAN. */
    if (s_lan_up) {
        if (iface_addressed(&s_eth))  mdns_resp_announce(&s_eth.netif);
        if (iface_addressed(&s_wifi)) mdns_resp_announce(&s_wifi.netif);
    }
    log_printf("[net] HTTPS-only %s: plaintext :%d %s\n", on ? "on" : "off", TCP_SERVER_PORT,
               on ? "answers on USB only" : "open again");
}

/* SCPI on or off (pod_policy.h): the _scpi-raw service comes and goes (registered again on every
   interface), and with HTTPS-only on the plaintext LAN connections close (they were SCPI's). The
   worker refuses SCPI lines while it is off (command_handler_transport.c). Net task. */
static void scpi_apply(bool on)
{
    if (on == s_scpi) return;
    s_scpi = on;
    if (!on)
        for (int id = 0; id < NET_MAX_CONN; id++)
            if (conn_pcb[id] && (s_conn_scpi_port[id] || (s_https_only && !s_conn_usb[id] && !s_conn_tls[id])))
                s_close_req[id] = 1;
    mdns_resp_remove_netif(&s_usb_netif);
    mdns_register(&s_usb_netif);
    if (netif_is_link_up(&s_usb_netif)) mdns_resp_announce(&s_usb_netif);
    if (s_lan_up) {
        mdns_resp_remove_netif(&s_eth.netif);
        mdns_resp_remove_netif(&s_wifi.netif);
        mdns_register(&s_eth.netif);
        mdns_register(&s_wifi.netif);
        if (iface_addressed(&s_eth))  mdns_resp_announce(&s_eth.netif);
        if (iface_addressed(&s_wifi)) mdns_resp_announce(&s_wifi.netif);
    }
    log_printf("[net] SCPI %s\n", on ? "on" : "off");
}

/* ---- public API -------------------------------------------------------- */
void net_init(void)
{
    ip_addr_t zero;
    ip_addr_set_zero_ip4(&zero);

    s_net_task = xTaskGetCurrentTaskHandle();                         /* net_call_sync */
    for (int i = 0; i < NET_MAX_CONN; i++) s_nodelay_req[i] = -1;   /* -1 = no pending toggle */

    mbedtls_port_init();

    lwip_init();
    mdns_resp_init();
    mdns_nsec_install();   /* NSEC answer to AAAA questions (IPv4-only pod), every mDNS netif */

    /* Ethernet netif (always present, default route). dhcp_process() polls the
       link every tick (netif_is_link_up), so no link-change callback is wired. */
    netif_add(&s_eth.netif, &zero, &zero, &zero, NULL, &ethernetif_init, &ethernet_input);
    /* The ETH MAC inserts IP/UDP/TCP checksums in hardware, so leave those OFF in
       software (netif_add defaults to ENABLE_ALL — computing them in software too
       would clash with the MAC's pseudo-header insertion and corrupt UDP/TCP).
       ICMP stays software. The Wi-Fi netif (no HW) enables all — see esp_netif.c. */
    NETIF_SET_CHECKSUM_CTRL(&s_eth.netif,
        NETIF_CHECKSUM_ENABLE_ALL & ~(NETIF_CHECKSUM_GEN_IP |
                                      NETIF_CHECKSUM_GEN_UDP |
                                      NETIF_CHECKSUM_GEN_TCP));
    netif_set_default(&s_eth.netif);
#if defined(BENCHPOD_WIFI_BRIDGE)
    wifi_bridge_net_init(&s_eth.netif);   /* the Wi-Fi bridge's control channel */
#endif

    /* Wi-Fi netif over the ESP32-C3. The netif is registered (inert until the
       link comes up); the co-processor itself stays in reset until Wi-Fi is
       provisioned, gated inside esp_wifi_ctrl. Digital v3r3 has no C3: its EN, BOOT
       and CS nets are left unconnected, so the pins stay as they are at reset. */
    esp_wifi_ctrl_set_module_present(board_has_wifi_module());
    blob_store_set_esp_listed(board_has_wifi_module());   /* no C3: no esp blob to list or take */
    blob_store_set_xip_listed(xip_supported());             /* boards that can map the W25Q */
    if (esp_wifi_ctrl_module_present() && esp_hosted_spi_init() != 0)
        esp_wifi_ctrl_set_module_present(false);   /* no link to the C3: no Wi-Fi, and no C3 reflash for it */
    netif_add(&s_wifi.netif, &zero, &zero, &zero, NULL, &esp_netif_init, &ethernet_input);
    /* netif_add() prepends, leaving Wi-Fi first in netif_list. Put eth back in
       front so lwIP's own subnet scan (ICMP errors, anything that bypasses the
       route hook) also prefers the wire. */
    if (netif_list == &s_wifi.netif && s_wifi.netif.next == &s_eth.netif) {
        s_wifi.netif.next = s_eth.netif.next;
        s_eth.netif.next  = &s_wifi.netif;
        netif_list        = &s_eth.netif;
    }
    esp_wifi_ctrl_init();
    usb_net_set_enabled(!esp_wifi_ctrl_configured());   /* see net_poll */

    /* USB network adapter (CDC-NCM): its own /30, never the default route. Appended
       after eth and Wi-Fi so lwIP's subnet scan keeps preferring those. */
    netif_add(&s_usb_netif, &zero, &zero, &zero, NULL, &usb_netif_init, &ethernet_input);
    if (netif_list == &s_usb_netif) {
        struct netif *tail = s_usb_netif.next;
        netif_list = tail;
        while (tail->next) tail = tail->next;
        tail->next = &s_usb_netif;
        s_usb_netif.next = NULL;
    }
    netif_set_up(&s_usb_netif);
    log_printf("[net] usb: pod %s, host %s\n", usb_netif_pod_ip(), usb_netif_host_ip());

    /* The :8080 and :8443 listeners and mDNS: always on the USB network adapter, on the external
       LAN unless the LAN policy is "off" (pod_policy.h). The TLS certificate first (generated on
       the first boot of firmware with LAN TLS). */
    s_https_only = pod_policy_https_only();
    altcp_tls_bp_set_hybrid(pod_policy_post_quantum());
    s_scpi = pod_policy_scpi();
    lan_tls_init();
    server_start();
    mdns_register(&s_usb_netif);
    lan_access(pod_policy_lan() != POD_LAN_OFF);
    cloud_client_init();   /* outbound WSS control channel (if provisioned) */
    log_printf("[net] LwIP up — eth(RMII/LAN8742)%s, TCP server on :%d, TLS on :%d%s%s\n",
           esp_wifi_ctrl_module_present() ? " + wifi(ESP32-C3)" : "",
           TCP_SERVER_PORT, LAN_TLS_PORT, s_https_only ? " (HTTPS-only)" : "", s_scpi ? ", SCPI on" : "");
}

/* Carry out a reload a settings command requested (net_reload.h): after its reply has left the
   cloud link, or NET_RELOAD_MAX_WAIT_MS after the request if the link never drains. */
static void net_apply_reload(void)
{
    if (!net_reload_pending()) return;
    uint32_t what = net_reload_take(HAL_GetTick(), cloud_client_tx_busy());
    if (what & NET_RELOAD_CLOUD) cloud_client_reload();
    if (what & NET_RELOAD_WIFI)  esp_wifi_ctrl_reload();
}

void net_poll(void)
{
    {
        /* USB networking and Wi-Fi are one or the other: stored Wi-Fi credentials
           (wifi-set) turn USB networking off, wifi-clear turns it back on. */
        bool usb_on = !esp_wifi_ctrl_configured();
        if (usb_on != usb_net_enabled()) {
            usb_net_set_enabled(usb_on);
            log_printf("[net] usb networking %s\n", usb_on ? "on (no Wi-Fi configured)" : "off (Wi-Fi configured)");
        }
        bool was_up = netif_is_link_up(&s_usb_netif);
        usb_netif_poll(&s_usb_netif);    /* USB CDC-NCM frames, link, DHCP server */
        bool is_up = netif_is_link_up(&s_usb_netif);
        if (was_up != is_up) {
            LOG_D("[net] usb link %s\n", is_up ? "up" : "down");
            if (is_up) mdns_resp_announce(&s_usb_netif);
        }
    }
    /* A worker wake can have only a fraction of a tick before the next
       sequence step. Hand its replies to NCM before unrelated polling.
       Still service every interface and drain again after cloud work. */
    if (netif_is_link_up(&s_usb_netif)) net_tx_drain(true);
    ethernetif_input(&s_eth.netif);
    esp_hosted_spi_poll();           /* pump the Wi-Fi SPI transport (RX/TX)   */
    sys_check_timeouts();

    /* The net task owns lwIP; it no longer runs command_handler (that moved to
       the hw worker).  It drives the WS/Wi-Fi transport, then moves the worker's
       queued replies into lwIP and applies the worker's close/nodelay requests. */
    cloud_client_poll();             /* drive the outbound WSS control channel */
    esp_wifi_ctrl_poll();            /* drive Wi-Fi association (if configured) */
#if defined(BENCHPOD_WIFI_BRIDGE)
    wifi_bridge_net_poll();          /* Wi-Fi bridge: pairing, retries, STATUS  */
#endif
    net_tx_drain(false);                  /* worker reply rings -> lwIP              */
    net_idle_sweep();                /* idle command connections (net_evict.h)  */
#if defined(BENCHPOD_EMI_TEST)
    if (!s_eth_admin_down) emi_test_net_poll(&s_eth.netif);   /* the EMI build's UDP stream */
#endif
    /* Atomic read-and-clear (the worker can write a new request between a read and a clear). */
    { int8_t r = __atomic_exchange_n(&s_lan_req, (int8_t)-1, __ATOMIC_ACQ_REL);   if (r >= 0) lan_access(r == 1); }
    { int8_t r = __atomic_exchange_n(&s_https_req, (int8_t)-1, __ATOMIC_ACQ_REL); if (r >= 0) https_only_apply(r == 1); }
    { int8_t r = __atomic_exchange_n(&s_scpi_req, (int8_t)-1, __ATOMIC_ACQ_REL);  if (r >= 0) scpi_apply(r == 1); }
    if (s_tls_listen_gen != lan_tls_generation()) tls_listener_sync();   /* new certificate */
    lan_tls_collect();
    net_apply_worker_requests();     /* worker-requested close / Nagle toggles  */
    net_frame_cloud_reply();         /* a finished cloud command -> response    */
    net_eth_apply_request();         /* apply a pending eth stop/start/restart  */
    net_run_pending_call();          /* a worker call handed over by net_call_sync */
    net_apply_reload();              /* a settings change's reload, once its reply has left */

    uint32_t now = HAL_GetTick();
    if (now - link_timer >= 100) {
        link_timer = now;
        /* While the wired link is held down by `eth stop`, skip the link check so
           it stays down until an explicit `eth start` (the check would otherwise
           re-up it as soon as the PHY reports link). */
        if (!s_eth_admin_down) ethernet_link_check_state(&s_eth.netif);
#if !defined(BENCHPOD_EMI_TEST)
        if (!s_eth_admin_down) eth_stuck_poll(now);
#endif
        update_default_route();
    }
    if (!s_eth_admin_down) eth_diag_poll(&s_eth.netif, now);
    if (!s_eth_admin_down && now - s_eth.dhcp_timer >= 500) { s_eth.dhcp_timer  = now; dhcp_process(&s_eth);  }
    if (!s_wifi_static && now - s_wifi.dhcp_timer >= 500) { s_wifi.dhcp_timer = now; dhcp_process(&s_wifi); }
}

/* Bring-up diagnostic: pin a static IP on the Wi-Fi netif (disables DHCP on it)
   so a peer can ping the pod — a definitive test of whether the esp-hosted bridge
   delivers UNICAST-to-STA frames to this host. `mask`/`gw` dotted-quad. */
/* ---- run a function on the net task --------------------------------------------------------
   lwIP runs NO_SYS on this task only (SYS_LIGHTWEIGHT_PROT 0), and the Wi-Fi control and SPI
   transport are driven from it too.  The worker used to call cloud_client_reload (altcp close,
   TLS config free), esp_wifi_ctrl_reload / esp_hosted_spi_stop (netif link down, TX ring reset)
   and the wifi-static netif calls directly, and the net task (the same priority, time-sliced every
   tick) could preempt it mid-update: lwIP list or heap corruption.  net_call_sync hands the call over and
   waits for it.  Single caller at a time (the worker runs every command and console line). */
static volatile net_call_fn_t    s_net_call;       /* the pending call, NULL once taken */
static void *volatile            s_net_call_arg;
static volatile uint32_t         s_net_call_id;    /* id of the pending call */
static volatile uint32_t         s_net_call_done;  /* id of the last call that finished */
static uint32_t                  s_net_call_seq;   /* caller side: the last id handed out */

/* The pending call is taken in a critical section, so the caller's timeout can only withdraw a
   call that has not started.  (Withdrawing used to clear the slot while the net task might
   already be running the call; that task then cleared the slot again when done, wiping the
   next call the worker had put there, which timed out too.) */
static void net_run_pending_call(void)
{
    if (!s_net_call) return;
    taskENTER_CRITICAL();
    net_call_fn_t fn  = s_net_call;
    void         *arg = s_net_call_arg;
    uint32_t      id  = s_net_call_id;
    s_net_call = NULL;
    taskEXIT_CRITICAL();
    if (!fn) return;
    fn(arg);
    s_net_call_done = id;
}

bool net_call_sync(net_call_fn_t fn, void *arg, uint32_t timeout_ms)
{
    if (!s_net_task || xTaskGetCurrentTaskHandle() == s_net_task) {
        fn(arg);                           /* already the net task (or before it runs) */
        return true;
    }
    taskENTER_CRITICAL();
    uint32_t id = ++s_net_call_seq;
    s_net_call_id  = id;
    s_net_call_arg = arg;
    s_net_call     = fn;
    taskEXIT_CRITICAL();
    uint32_t t0 = HAL_GetTick();
    while (s_net_call_done != id) {
        if (HAL_GetTick() - t0 > timeout_ms) {
            taskENTER_CRITICAL();
            bool pending = (s_net_call != NULL && s_net_call_id == id);
            if (pending) s_net_call = NULL;   /* not started: withdraw it */
            taskEXIT_CRITICAL();
            if (pending) {
                LOG_W("[net] net_call_sync: the net task did not run the call in %lu ms\n",
                       (unsigned long)timeout_ms);
                return false;
            }
            /* Started: the net task is running it now; it returns, so wait for that. */
        }
        vTaskDelay(1);
    }
    return true;
}

static void call_cloud_reload(void *a) { (void)a; cloud_client_reload(); }
static void call_wifi_reload(void *a)  { (void)a; esp_wifi_ctrl_reload(); }
static void call_wifi_hold(void *a) {
    if (a) { esp_wifi_ctrl_pause(true); esp_hosted_spi_stop(); }   /* EN/BOOT + SPI are ours */
    else   { esp_wifi_ctrl_pause(false); esp_wifi_ctrl_reload(); }
}
void net_cloud_reload(void)          { (void)net_call_sync(call_cloud_reload, NULL, 2000); }
void net_cloud_reload_after_reply(void) { net_reload_request(NET_RELOAD_CLOUD, HAL_GetTick()); }
void net_wifi_reload_after_reply(void)  { net_reload_request(NET_RELOAD_WIFI, HAL_GetTick()); }
void net_wifi_reload(void)           { (void)net_call_sync(call_wifi_reload, NULL, 2000); }
void net_wifi_hold_for_flash(bool h) { (void)net_call_sync(call_wifi_hold, h ? (void *)1 : NULL, 2000); }

bool net_wifi_wipe_c3(void) {
    net_wifi_hold_for_flash(true);   /* link down, C3 in reset, EN/BOOT are the worker's */
    bool wiped = (esp_rom_flash_erase_nvs() == 0);
    net_wifi_hold_for_flash(false);  /* reload: with nothing configured the C3 stays in reset */
    return wiped;
}

typedef struct { char ip[16], mask[16], gw[16]; } wifi_static_args_t;

static void net_wifi_static_on_net(void *arg);

void net_wifi_static(const char *ip_s, const char *mask_s, const char *gw_s)
{
    static wifi_static_args_t a;
    strncpy(a.ip, ip_s, sizeof(a.ip) - 1);     a.ip[sizeof(a.ip) - 1] = '\0';
    strncpy(a.mask, mask_s, sizeof(a.mask) - 1); a.mask[sizeof(a.mask) - 1] = '\0';
    strncpy(a.gw, gw_s, sizeof(a.gw) - 1);     a.gw[sizeof(a.gw) - 1] = '\0';
    (void)net_call_sync(net_wifi_static_on_net, &a, 2000);
}

static void net_wifi_static_on_net(void *arg)
{
    const wifi_static_args_t *a = (const wifi_static_args_t *)arg;
    const char *ip_s = a->ip, *mask_s = a->mask, *gw_s = a->gw;
    ip4_addr_t ip, mask, gw;
    if (!ip4addr_aton(ip_s, &ip) || !ip4addr_aton(mask_s, &mask) || !ip4addr_aton(gw_s, &gw)) {
        log_printf("[net] wifi-static: bad address\n");
        return;
    }
    dhcp_stop(&s_wifi.netif);
    netif_set_addr(&s_wifi.netif, &ip, &mask, &gw);
    netif_set_up(&s_wifi.netif);
    netif_set_link_up(&s_wifi.netif);
    strncpy(s_wifi.ip, ip4addr_ntoa(&ip), sizeof(s_wifi.ip) - 1);
    s_wifi.dhcp.state = NET_DHCP_DONE;
    s_wifi_static = true;
    log_printf("[net] wifi static ip=%s gw=%s (DHCP off on wifi — ping to test unicast RX)\n",
           s_wifi.ip, gw_s);
}

const char *net_ip_str(void) { return wifi_get_ip(); }

/* Wired MAC as "aa:bb:cc:dd:ee:ff" (set by ethernetif_init). Returned in a
   static buffer — single-threaded console/command use only. */
void net_mac_fmt(char out[18])
{
    const uint8_t *m = s_eth.netif.hwaddr;   /* set once by ethernetif_init, never changed */
    snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
}

const char *net_mac_str(void)
{
    static char buf[18];
    net_mac_fmt(buf);
    return buf;
}
