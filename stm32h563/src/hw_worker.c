#include "hw_worker.h"
#include "bp_scan.h"
#include "fault_inject.h"
#include "seq_clock.h"         /* seq_clock_kick */
#include "lan_tls.h"
#include "boot_guard.h"
#include "command_handler.h"
#include "signal_engine.h"
#include "recovery.h"
#include "recovery_log.h"
#include "die_health.h"
#include "ice40_flash.h"     /* ice40_reload: the idle check's recovery (no write) */
#include "dac_quad.h"        /* dac_quad_boot: park the outputs after a reload */
#include "dac_limits.h"
#include "target_power.h"
#include "dut_supply.h"
#include "input_alert.h"
#include "ext_heat.h"
#include "heat_off.h"
#include "console.h"
#include "watchdog.h"
#include "bp_limits.h"
#include "ota.h"
#include "command_handler_internal.h"   /* heavy_or_claimed, capture_busy */
#include "module_link.h"                /* module_link_poll */
#include "esp_rom_flash.h"
#include "esp_dut_flash.h"
#include "prog_flash.h"
#include "idle_sleep.h"
#include "la_pins.h"
#include "sensor_mgr.h"
#include "power_profile.h"
#include "can_bus.h"
#include "xip_session.h"
#include "seq_port.h"
#include "seq_cmd.h"                    /* seq_link_lost, seq_link_seen: a timed sequence's link */
#if defined(BENCHPOD_USB_HOST)
#include "usb_flash.h"
#include "usb_serial.h"
#include "usb_check.h"
#include "usb_hid.h"
#endif
#include "c3_update.h"
#if defined(BENCHPOD_WIFI_BRIDGE)
#include "wifi_bridge_net.h"
#endif
#include "esp_wifi_ctrl.h"
#include "net_reload.h"
#include "status_led.h"
#if defined(BENCHPOD_EMI_TEST)
#include "emi_test.h"
#endif
#include "stm32h5xx_hal.h"   /* HAL_GetTick for the OTA staging watchdog */

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "bp_log.h"
#include "vref_out.h"
#include "la_pull.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/* HW_WORK_DATA_MAX / HW_WORK_QUEUE_DEPTH live in hw_worker.h so net_server.c can
   static_assert the "a full TCP window fits the queue" invariant against TCP_WND. */

enum { WK_BYTES = 0, WK_CONSOLE, WK_CLOUD, WK_CLOSED, WK_TUNNEL_RESET,
       WK_OTA_BEGIN, WK_OTA_DATA, WK_OTA_END, WK_OTA_ABORT, WK_OTA_COMMIT, WK_ESP_FLASH };

typedef struct {
    uint8_t  kind;
    int16_t  conn_id;
    uint16_t len;
    uint32_t u32;                         /* OTA: size (begin) / offset (data)   */
    uint8_t  data[HW_WORK_DATA_MAX + 1];  /* +1 so data[len]='\0' is always in bounds */
    char     req_id[BP_TUNNEL_ID_MAX];    /* cloud command / OTA sha256 hex       */
} cmd_work_t;

static QueueHandle_t s_q;
static TaskHandle_t s_task;
static cmd_work_t *s_slots;
static uint8_t s_free[HW_WORK_QUEUE_DEPTH];
static unsigned s_available;
_Static_assert(HW_WORK_QUEUE_DEPTH <= 256, "queue index must fit in one byte");

/* The Wi-Fi control asked for the ESP32-C3 reflash while a capture, upload or update owned the
   shared bus: it reads the W25Q for ~2 minutes, so it waits for the bus instead of cutting in. */
static bool s_esp_flash_deferred;
static uint32_t s_esp_flash_retry_at;   /* when a deferred C3 flash may try again (ms tick) */
static uint8_t  s_esp_flash_tries;

/* ---- cloud command reply handoff (worker -> net), single slot -------------
   Up to HW_CLOUD_QUEUE_MAX cloud commands wait in the work queue and run in order. Their
   replies share one slot, which the net task empties on every poll: a cloud command at the
   head of the queue waits there while the slot is full (next_work). Each item carries the
   link generation it arrived on; one from before a link drop is skipped. */
static volatile bool     s_cloud_ready;     /* a reply is ready to be taken             */
static volatile uint32_t s_cloud_sub;       /* net task: commands submitted             */
static volatile uint32_t s_cloud_taken;     /* net task: replies taken                  */
static volatile uint32_t s_cloud_skipped;   /* worker: commands skipped after a drop    */
static volatile uint32_t s_cloud_gen;       /* net task: bumped when the link drops     */
static char          s_cloud_req_id[BP_TUNNEL_ID_MAX];
static char          s_cloud_reply[BP_CLOUD_REPLY_MAX];
static size_t        s_cloud_reply_len;

/* ---- producers ------------------------------------------------------------ */

/* Queue slots the net task reserved for the rest of a pbuf (hw_worker_reserve). The other
   producers (console, cloud, teardown) only take a slot beyond them, so the check-then-send in the
   net task cannot lose its room to another task in between (it used to spin, and abort the
   connection after 0.5 s). */
static volatile uint32_t s_reserved;

/* Producers claim one slot before copying. A claimed slot has room in
   the index queue even if every other producer publishes first. */
static int claim_slot(bool reserved) {
    int i = -1;
    taskENTER_CRITICAL();
    if (s_available && (reserved || s_available > s_reserved)) {
        i = s_free[--s_available];
        if (reserved && s_reserved) s_reserved--;
    }
    taskEXIT_CRITICAL();
    return i;
}

static void release_slot(uint8_t i) {
    taskENTER_CRITICAL();
    s_free[s_available++] = i;
    taskEXIT_CRITICAL();
}

/* Only the worker removes items. A peek remains valid until it dequeues. */
static const cmd_work_t *work_head(void) {
    uint8_t i;
    return s_q && xQueuePeek(s_q, &i, 0) == pdTRUE ? &s_slots[i] : NULL;
}

static bool receive_work(cmd_work_t *out) {
    uint8_t i;
    if (xQueueReceive(s_q, &i, 0) != pdTRUE) return false;
    if (out) *out = s_slots[i];
    release_slot(i);
    return true;
}

static bool submit_r(uint8_t kind, int conn_id, const uint8_t *buf, size_t len,
                     const char *req_id, uint32_t u32, TickType_t wait, bool reserved) {
    if (!s_q) return false;
    int slot;
    while ((slot = claim_slot(reserved)) < 0) {
        if (!wait) return false;
        --wait;
        vTaskDelay(1);
    }
    const uint8_t i = (uint8_t)slot;
    cmd_work_t *w = &s_slots[i];
    w->kind = kind;
    w->conn_id = (int16_t)conn_id;
    w->u32 = u32;
    if (len > HW_WORK_DATA_MAX) len = HW_WORK_DATA_MAX;
    w->len = (uint16_t)len;
    if (buf && len) memcpy(w->data, buf, len);
    w->data[len] = 0;
    w->req_id[0] = 0;
    if (req_id) { strncpy(w->req_id, req_id, sizeof(w->req_id) - 1); w->req_id[sizeof(w->req_id) - 1] = 0; }
    if (xQueueSend(s_q, &i, 0) != pdTRUE) {
        release_slot(i);
        return false;
    }
    seq_clock_kick();
    if (s_task) xTaskNotifyGiveIndexed(s_task, 1);
    return true;
}

static bool submit_u(uint8_t kind, int conn_id, const uint8_t *buf, size_t len,
                     const char *req_id, uint32_t u32, TickType_t wait) {
    return submit_r(kind, conn_id, buf, len, req_id, u32, wait, false);
}

static bool submit(uint8_t kind, int conn_id, const uint8_t *buf, size_t len,
                   const char *req_id, TickType_t wait) {
    return submit_u(kind, conn_id, buf, len, req_id, 0, wait);
}

#define HW_PEND_IDS 16
#define PEND_CLOSED 1u
#define PEND_RESET  2u
static volatile uint8_t s_inflight[HW_PEND_IDS];   /* see "connection teardown" below */
static volatile uint8_t s_parked[HW_PEND_IDS];

bool hw_worker_submit_bytes(int conn_id, const uint8_t *buf, size_t len) {
    /* Not ahead of a parked teardown for this id: it would run first (see s_parked). */
    if (conn_id >= 0 && conn_id < HW_PEND_IDS && s_parked[conn_id]) return false;
    seq_link_seen(conn_id);   /* a timed sequence's heartbeat (link_timeout_ms) */
    return submit(WK_BYTES, conn_id, buf, len, NULL, 0);
}

/* True iff `len` bytes can be enqueued RIGHT NOW as ceil(len/HW_WORK_DATA_MAX)
   work items without blocking.  net_server uses this for all-or-nothing pbuf
   acceptance so a fast bulk upload (e.g. a deep-replay load_bin) is never
   partially consumed and truncated when the queue momentarily fills. */
static size_t segs_for(size_t len) {
    size_t segs = (len + (HW_WORK_DATA_MAX - 1)) / HW_WORK_DATA_MAX;
    return segs ? segs : 1u;
}

bool hw_worker_can_accept(size_t len) {
    if (!s_q) return false;
    taskENTER_CRITICAL();
    bool ok = s_available >= s_reserved + segs_for(len);
    taskEXIT_CRITICAL();
    return ok;
}

bool hw_worker_reserve(size_t len) {
    if (!s_q) return false;
    const size_t segs = segs_for(len);
    bool ok;
    taskENTER_CRITICAL();
    ok = s_available >= s_reserved + segs;
    if (ok) s_reserved += (uint32_t)segs;
    taskEXIT_CRITICAL();
    return ok;
}

void hw_worker_unreserve(size_t segs) {
    taskENTER_CRITICAL();
    s_reserved = segs >= s_reserved ? 0u : s_reserved - (uint32_t)segs;
    taskEXIT_CRITICAL();
}

bool hw_worker_submit_bytes_reserved(int conn_id, const uint8_t *buf, size_t len) {
    if (conn_id >= 0 && conn_id < HW_PEND_IDS && s_parked[conn_id]) return false;
    seq_link_seen(conn_id);
    return submit_r(WK_BYTES, conn_id, buf, len, NULL, 0, 0, true);
}

/* ---- connection teardown that is never dropped ------------------------------
   A close (LAN FIN/error) or tunnel reset is submitted with no wait, and it used to be DROPPED
   when the queue was full, which is exactly when it happens (a FIN right behind a bulk upload
   that filled the queue).  command_handler_conn_closed then never ran, and the next client on
   that slot inherited the old one's state: upload mode, an armed SWD session, the busy gate.
     * s_inflight[id]: a close/reset is on its way (queued or parked) and the worker has not
       handled it yet.  The net task does not reuse the slot meanwhile (hw_worker_conn_busy),
       and drops that slot's leftover output, so the old session's late replies cannot reach
       the next client.
     * s_parked[id]: it did not fit in the queue.  The worker applies it once the queue is
       empty, i.e. after everything that was queued before it; bytes for that id are refused
       until then (their callers retry), so nothing queued after it runs first. */
static void submit_teardown(uint8_t kind, uint8_t bit, int conn_id) {
    bool ok_id = conn_id >= 0 && conn_id < HW_PEND_IDS;
    if (ok_id) { taskENTER_CRITICAL(); s_inflight[conn_id] |= bit; taskEXIT_CRITICAL(); }
    /* Once one is parked, park the rest too, so they stay behind it. */
    if (ok_id && s_parked[conn_id] == 0 && submit(kind, conn_id, NULL, 0, NULL, 0)) return;
    if (!ok_id) { (void)submit(kind, conn_id, NULL, 0, NULL, 0); return; }
    taskENTER_CRITICAL(); s_parked[conn_id] |= bit; taskEXIT_CRITICAL();
}

/* A close reaches a running timed sequence at once (a sync run holds the worker: the queue waits for it). */
void hw_worker_submit_closed(int conn_id)       { seq_link_lost(conn_id); submit_teardown(WK_CLOSED, PEND_CLOSED, conn_id); }
void hw_worker_submit_tunnel_reset(int conn_id) { submit_teardown(WK_TUNNEL_RESET, PEND_RESET, conn_id); }

/* Commands of other connections taken off the queue's head while a sequence runs, so the pings behind them get
   answered (bench 9: a status, then the SDK's own commands, held every ping for the whole run). Kept in order, short
   ones only (a longer one keeps its place and stops the serving); a later item of a connection with one held is held
   too, so each connection's order stays. They go first when the worker is back (next_work), as they were. Entries:
   [conn_id lo][conn_id hi][len lo][len hi][bytes]. */
#define HW_HOLD_BYTES 384u
#define HW_HOLD_MAX   200u
static struct { uint16_t rd, wr; uint8_t buf[HW_HOLD_BYTES]; } s_hold;
static char s_busy_head[33];   /* the first bytes of the last command a run could not answer (timing.yield.head) */

static bool hold_any(void) { return s_hold.rd != s_hold.wr; }
static bool hold_has(int conn_id) {
    for (uint16_t o = s_hold.rd; o < s_hold.wr; o = (uint16_t)(o + 4u + (s_hold.buf[o + 2] | s_hold.buf[o + 3] << 8)))
        if ((int16_t)(s_hold.buf[o] | s_hold.buf[o + 1] << 8) == conn_id) return true;
    return false;
}
static bool hold_put(const cmd_work_t *w) {
    if (w->len > HW_HOLD_MAX || s_hold.wr + 4u + w->len > HW_HOLD_BYTES) return false;
    uint8_t *p = s_hold.buf + s_hold.wr;
    p[0] = (uint8_t)w->conn_id; p[1] = (uint8_t)((uint16_t)w->conn_id >> 8); p[2] = (uint8_t)w->len; p[3] = (uint8_t)(w->len >> 8);
    memcpy(p + 4, w->data, w->len);
    s_hold.wr = (uint16_t)(s_hold.wr + 4u + w->len);
    return true;
}
static bool hold_take(cmd_work_t *w) {
    if (!hold_any()) return false;
    const uint8_t *p = s_hold.buf + s_hold.rd;
    w->kind = WK_BYTES; w->conn_id = (int16_t)(p[0] | p[1] << 8); w->len = (uint16_t)(p[2] | p[3] << 8); w->u32 = 0; w->req_id[0] = 0;
    memcpy(w->data, p + 4, w->len);
    w->data[w->len] = 0;
    s_hold.rd = (uint16_t)(s_hold.rd + 4u + w->len);
    if (s_hold.rd == s_hold.wr) s_hold.rd = s_hold.wr = 0;
    return true;
}
static void note_head(const cmd_work_t *w) {
    size_t n = 0;
    for (size_t i = 0; i < w->len && n < sizeof(s_busy_head) - 1u; i++)
        s_busy_head[n++] = w->data[i] >= 0x20 && w->data[i] < 0x7F && w->data[i] != '"' && w->data[i] != '\\' ? (char)w->data[i] : '.';
    s_busy_head[n] = 0;
}
const char *hw_worker_busy_head(void) { return s_busy_head; }
size_t hw_worker_head_len(void) {
    const cmd_work_t *w = work_head();
    return w && w->kind == WK_BYTES ? w->len : 0u;
}

bool hw_worker_work_waiting(void) { return hold_any() || (s_q && uxQueueMessagesWaiting(s_q) != 0); }

/* The last answer's parts in sequence-clock ticks (4 ns): before it (the queue's head looked at, items set aside),
   taking it off the queue, handling it (timing.yield.serve_parts_ns). */
uint32_t seq_clock_ticks(void);
static uint32_t s_parts[3];
void hw_worker_serve_parts(uint32_t out[3]) { for (int i = 0; i < 3; i++) out[i] = s_parts[i] * 4u; }

int hw_worker_serve_light(int skip_conn) {
    int rc = 0;
    const uint32_t t0 = seq_clock_ticks();
    /* one answer a call: the executor calls it between monitor samples where it fits (seq_run.c mon_serve) */
    for (int n = 0, k = 0; n < 1 && k < HW_WORK_QUEUE_DEPTH; k++) {
        const cmd_work_t *w = work_head();
        if (!w) break;
        const bool other = w->kind == WK_BYTES && w->conn_id != skip_conn;
        const bool behind = other && hold_has(w->conn_id);
        if (other && !behind && command_handler_light(w->conn_id, w->data, w->len)) {
            const uint32_t t1 = seq_clock_ticks();
            /* Keep ownership through dispatch. Even a nested serve cannot reuse this slot. */
            uint8_t i;
            if (xQueueReceive(s_q, &i, 0) != pdTRUE) break;
            const uint32_t t2 = seq_clock_ticks();
            command_handler_process(w->conn_id, w->data, w->len);
            release_slot(i);
            s_parts[0] = t1 - t0; s_parts[1] = t2 - t1; s_parts[2] = seq_clock_ticks() - t2;
            rc = 1;
            n++;
            continue;
        }
        if (other && !behind) note_head(w);
        if (other && hold_put(w)) {   /* held: the order on its connection stays */
            (void)receive_work(NULL);
            continue;
        }
        return 2 | (int)(w->kind == WK_BYTES ? (w->conn_id == skip_conn ? 14u : 15u) : (w->kind & 0x0Fu)) << 4;
    }
    if (hold_any()) return 2 | 12 << 4;   /* held commands wait for the run's end */
    return s_q && uxQueueMessagesWaiting(s_q) != 0 ? 2 | 13 << 4 : rc;
}

bool hw_worker_conn_busy(int conn_id) {
    return conn_id >= 0 && conn_id < HW_PEND_IDS && s_inflight[conn_id] != 0;
}

static void teardown_done(int conn_id, uint8_t bit) {
    if (conn_id < 0 || conn_id >= HW_PEND_IDS) return;
    taskENTER_CRITICAL(); s_inflight[conn_id] &= (uint8_t)~bit; taskEXIT_CRITICAL();
}

/* Worker: apply parked teardowns once the queue holds nothing that was submitted before them. */
static void apply_parked_teardowns(void) {
    if (hold_any() || uxQueueMessagesWaiting(s_q) != 0) return;
    for (int id = 0; id < HW_PEND_IDS; id++) {
        if (!s_parked[id]) continue;
        taskENTER_CRITICAL();
        uint8_t bits = s_parked[id];
        s_parked[id] = 0;
        taskEXIT_CRITICAL();
        if (bits & PEND_CLOSED) { command_handler_conn_closed(id);  teardown_done(id, PEND_CLOSED); }
        if (bits & PEND_RESET)  { command_handler_tunnel_reset(id); teardown_done(id, PEND_RESET); }
    }
}

static uint32_t cloud_inflight(void) { return s_cloud_sub - s_cloud_taken - s_cloud_skipped; }

bool hw_worker_submit_cloud(const char *req_id, const char *command_json) {
    if (cloud_inflight() >= HW_CLOUD_QUEUE_MAX) return false;
    seq_link_seen(CH_CLOUD_CONN);   /* a cloud run's heartbeat: a WebSocket drop is not a close */
    s_cloud_sub++;   /* before the send: the worker may finish it at once */
    if (!submit_u(WK_CLOUD, -1, (const uint8_t *)command_json,
                  strlen(command_json), req_id, s_cloud_gen, 0)) {
        s_cloud_sub--;
        return false;
    }
    return true;
}

void hw_worker_cloud_drop_queued(void) { s_cloud_gen++; }

bool hw_worker_submit_console(const char *line) {
    return submit(WK_CONSOLE, -1, (const uint8_t *)line, strlen(line), NULL,
                  pdMS_TO_TICKS(100));
}

/* The item carries "<sha256 hex> <target> <version> [<manifest base64url>]" in its data. */
bool hw_worker_submit_ota_begin(uint32_t size, const char *sha256_hex, const char *target,
                                uint32_t version, const char *sig_b64) {
    char arg[320];
    int n = snprintf(arg, sizeof(arg), "%s %s %lu %s", sha256_hex,
                     (target && target[0]) ? target : "firmware", (unsigned long)version,
                     sig_b64 ? sig_b64 : "");
    if (n < 0 || n >= (int)sizeof(arg)) return true;   /* malformed: consumed, not replayed */
    return submit_u(WK_OTA_BEGIN, OTA_OWNER_CLOUD, (const uint8_t *)arg, (size_t)n, NULL, size, 0);
}
/* OTA items carry their session owner (ota.h) in conn_id: the cloud unless said otherwise. */
bool hw_worker_submit_ota_data(uint32_t offset, const uint8_t *buf, size_t len) {
    return hw_worker_submit_ota_data_from(OTA_OWNER_CLOUD, offset, buf, len);
}
bool hw_worker_submit_ota_data_from(int owner, uint32_t offset, const uint8_t *buf, size_t len) {
    return submit_u(WK_OTA_DATA, owner, buf, len, NULL, offset, 0);
}
/* false = the queue is full: the caller keeps the frame and retries (these were dropped). */
bool hw_worker_submit_ota_end(void)    { return submit(WK_OTA_END, OTA_OWNER_CLOUD, NULL, 0, NULL, 0); }
bool hw_worker_submit_ota_abort(void)  { return submit(WK_OTA_ABORT, OTA_OWNER_CLOUD, NULL, 0, NULL, 0); }
bool hw_worker_submit_ota_commit(void) { return submit(WK_OTA_COMMIT, OTA_OWNER_CLOUD, NULL, 0, NULL, 0); }
bool hw_worker_submit_esp_flash(void)  { return submit(WK_ESP_FLASH, -1, NULL, 0, NULL, 0); }

bool hw_worker_take_cloud_reply(char *req_id, size_t req_id_cap,
                                char *reply, size_t reply_cap, size_t *reply_len) {
    if (!s_cloud_ready) return false;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);       /* read the reply only after ready */
    strncpy(req_id, s_cloud_req_id, req_id_cap - 1);
    req_id[req_id_cap - 1] = '\0';
    size_t n = s_cloud_reply_len < reply_cap - 1 ? s_cloud_reply_len : reply_cap - 1;
    memcpy(reply, s_cloud_reply, n);
    reply[n] = '\0';
    *reply_len = n;
    __atomic_thread_fence(__ATOMIC_RELEASE);       /* done reading before freeing the slot */
    s_cloud_ready = false;   /* free the slot for the next cloud command */
    s_cloud_taken++;
    return true;
}

bool hw_worker_cloud_pending(void) { return cloud_inflight() != 0; }

/* ---- worker task ---------------------------------------------------------- */

/* The Wi-Fi control's automatic C3 flash.  It runs in the background (esp_rom_flash_poll in the
   loop below), so commands keep being served during its ~2 minutes; an unverified write (no MD5
   came back) still boots the C3, and the Wi-Fi control sees whether it comes up. */
static void esp_flash_finished(int result) { esp_wifi_ctrl_flash_done(result >= 0); }

/* The ROM-loader code runs from the usb image (xip blob slot): when that cannot run the C3 is not
   touched, the reason is logged (esp_rom_flash.c) and goes to the Wi-Fi status; installing the xip
   blob later re-arms the automatic flash (blob_hooks.c). A capture or another W25Q code job in the
   way is retried once a second for about a minute. */
#define ESP_FLASH_BUSY_TRIES 60u

static void start_esp_flash(void)
{
    int rc = esp_rom_flash_start(esp_flash_finished);
    if (rc == 0) { s_esp_flash_tries = 0; return; }
    if (rc == ESP_FLASH_START_XIP_BUSY && s_esp_flash_tries++ < ESP_FLASH_BUSY_TRIES) {
        s_esp_flash_deferred = true;
        s_esp_flash_retry_at = HAL_GetTick() + 1000u;
        return;
    }
    s_esp_flash_tries = 0;
    if (rc == ESP_FLASH_START_NO_XIP) esp_wifi_ctrl_flash_refused("C3 flash needs xip blob: install-blobs");
    esp_wifi_ctrl_flash_done(false);
}

static void handle_work(cmd_work_t *w) {
    switch (w->kind) {
    case WK_BYTES:
        command_handler_process(w->conn_id, w->data, w->len);
        break;
    case WK_CONSOLE:
        w->data[w->len] = '\0';
        console_run_line((char *)w->data);
        break;
    case WK_CLOUD: {
        if (w->u32 != s_cloud_gen) { s_cloud_skipped++; break; }   /* queued before a link drop */
        w->data[w->len] = '\0';
        s_cloud_reply_len = command_handler_dispatch_cloud(
            (const char *)w->data, s_cloud_reply, sizeof(s_cloud_reply));
        strncpy(s_cloud_req_id, w->req_id, sizeof(s_cloud_req_id) - 1);
        s_cloud_req_id[sizeof(s_cloud_req_id) - 1] = '\0';
        __atomic_thread_fence(__ATOMIC_RELEASE);   /* reply and id written before ready */
        s_cloud_ready = true;   /* net task frames it as command.response */
        break;
    }
    case WK_CLOSED:
        command_handler_conn_closed(w->conn_id);
        teardown_done(w->conn_id, PEND_CLOSED);
        break;
    case WK_TUNNEL_RESET:
        command_handler_tunnel_reset(w->conn_id);
        teardown_done(w->conn_id, PEND_RESET);
        break;
    case WK_OTA_BEGIN: {
        w->data[w->len] = '\0';           /* "<sha256 hex> <target> <version> [<manifest>]" */
        char sha[80] = {0}, target[16] = {0}, sig_b64[200] = {0};
        char ver[12];
        const char *p = bp_scan_word((const char *)w->data, sha, sizeof(sha));
        if (!sha[0]) break;
        p = bp_scan_word(p, target, sizeof(target));
        p = bp_scan_word(p, ver, sizeof(ver));
        (void)bp_scan_word(p, sig_b64, sizeof(sig_b64));
        const unsigned long version = strtoul(ver, NULL, 10);
        const ota_owner_t who = w->conn_id;
        int t = ota_target_from_name(target);
        if (t < 0) { ota_refuse_for(who, "bad target"); break; }
        /* Same gate as the LAN and console paths: another transport's update, or a capture or
           waveform upload on the PSRAM bus. A refusal of someone else's session reaches the cloud
           through its own ota.status view (ota_view_for) and leaves that session alone. */
        const char *busy = ota_begin_gate(who);
        if (busy) { ota_refuse_for(who, busy); break; }
        ota_begin_owned_b64(who, w->u32, sha, (ota_target_t)t, (uint32_t)version, sig_b64);
        break;
    }
    case WK_OTA_DATA:
        ota_data_by(w->conn_id, w->u32, w->data, w->len);
        break;
    case WK_OTA_END:
        ota_end_by(w->conn_id);
        break;
    case WK_OTA_ABORT:
        if (ota_abort_by(w->conn_id) != 0)   /* another transport's live session */
            ota_refuse_for(w->conn_id, ota_busy_replace_for(w->conn_id));
        break;
    case WK_OTA_COMMIT: {
        const char *busy = ota_busy_for(w->conn_id);
        if (busy) { ota_refuse_for(w->conn_id, busy); break; }
        ota_commit();                     /* does not return on success */
        break;
    }
    case WK_ESP_FLASH:                    /* Wi-Fi found no esp-hosted image on the C3 */
        if (heavy_or_claimed()) {
            if (!s_esp_flash_deferred)
                LOG_W("[hw] ESP32-C3 flash deferred: a capture, upload or update owns the PSRAM bus\n");
            s_esp_flash_deferred = true;
            break;
        }
        start_esp_flash();
        break;
    default:
        break;
    }
}

/* The next work item, or false when there is none or the head is a cloud command whose
   reply slot is still full (the net task empties it within a poll; it keeps its place). */
static bool next_work(cmd_work_t *w) {
    if (hold_take(w)) return true;   /* serve_light's held commands: they were ahead of everything queued */
    const cmd_work_t *head = work_head();
    if (!head || (head->kind == WK_CLOUD && head->u32 == s_cloud_gen && s_cloud_ready)) return false;
    return receive_work(w);
}

#if !defined(BENCHPOD_EMI_TEST)
/* The idle iCE40 check (recovery.h): every ICE40_CHECK_MS, when nothing uses the bus, ping the
   iCE40. One that answered since boot (the bring-up's ping counts) and stops answering (an ESD hit that hung or unconfigured
   it) is reloaded from its flash after RECOVERY_FAIL_MS (no erase, no write), at most
   RECOVERY_RELOADS_PER_HOUR times an hour, and its outputs parked as at boot. A capture that never
   finished is looked into as well (capture_stuck_check). Never an STM32 reset
   here: that would also power-cycle the user's DUT. The EMI build has its own ladder
   (emi_test.c). */
#define ICE40_CHECK_MS       5000u
#define ICE40_CHECK_FAIL_MS  2000u     /* while it fails, check this often */
static recovery_t s_rcv;
static bool       s_rcv_init, s_ice_seen_alive;
static uint32_t   s_check_t, s_ping_fail_since;

static bool pod_active(void);

/* Reload the iCE40 from its flash, its outputs parked as at boot. */
static bool ice40_idle_reload(uint32_t now) {
    uint32_t no_resets = RECOVERY_RESETS_MAX;
    recovery_done(&s_rcv, RECOVERY_ICE40_RELOAD, now, &no_resets);
    const int rc = ice40_reload();
    const bool alive = rc == 0 && signal_engine_refresh_version();
    dac_quad_boot();
    if (dac_limits_get()->enabled) (void)dac_limits_park_now();
    log_self_recovery("fpga", alive ? "ok" : "failed");
    /* The reload booted offset 0, the loop image: load the image the pod was on again. */
    if (alive) {
        signal_engine_restore_wanted_image();
        (void)recovery_poll(&s_rcv, HAL_GetTick(), 0, 0, &no_resets);   /* it works from now on */
    }
    return alive;
}

/* The iCE40 answers, but the last capture never finished. The self-test's own capture tells a stuck
   capture engine, which a reload frees, from a dead ADC, which it does not. Not while something
   runs or an output is held: a reload would drop it. */
static void capture_stuck_check(uint32_t now) {
    static recovery_capture_t s_cap;
    if (!recovery_capture_pending(&s_cap, signal_engine_take_capture_stuck(), signal_engine_captures_finished())) return;
    if (heavy_or_claimed() || capture_busy() || pod_active() || dac_quad_outputs_in_use()) return;
    if (!recovery_reload_allowed(&s_rcv, now)) return;   /* it may need one: wait */
    s_cap.pending = false;
    bool works = signal_engine_capture_selftest_at(BP_LOG_DEBUG, 16, NULL) == 0;
    if (!works && s_cap.in_vain < RECOVERY_RELOADS_PER_EPISODE) {
        works = ice40_idle_reload(now) && signal_engine_capture_selftest_at(BP_LOG_DEBUG, 16, NULL) == 0;
        if (!works) s_cap.in_vain++;
    }
    if (works) s_cap.in_vain = 0;
}

static void ice40_idle_check(uint32_t now) {
    if (!boot_hw_ready()) return;
    if (!s_rcv_init) {
        recovery_init(&s_rcv, now);
        s_rcv_init = true;
        s_check_t = now;
        s_ice_seen_alive = signal_engine_fpga_version() != 0;   /* it may stop before the first check */
    }
    if (!s_ping_fail_since) capture_stuck_check(now);
    if (now - s_check_t < (s_ping_fail_since ? ICE40_CHECK_FAIL_MS : ICE40_CHECK_MS)) return;
    if (heavy_or_claimed() || capture_busy()) return;
    s_check_t = now;
    if (signal_engine_refresh_version()) {
        s_ice_seen_alive = true;
        s_ping_fail_since = 0;
    } else if (s_ice_seen_alive && !s_ping_fail_since) {
        s_ping_fail_since = now ? now : 1u;
        LOG_E("[hw] the iCE40 stopped answering\n");
    }
    uint32_t no_resets = RECOVERY_RESETS_MAX;   /* the idle check never resets the STM32 */
    const uint32_t fail_ms = s_ping_fail_since ? now - s_ping_fail_since : 0u;
    const recovery_action_t a = recovery_poll(&s_rcv, now, fail_ms, 0, &no_resets);
    if (a == RECOVERY_ICE40_RELOAD) {
        if (ice40_idle_reload(now)) s_ping_fail_since = 0;
    } else if (recovery_exhausted(&s_rcv, now, fail_ms, no_resets)) {
        LOG_W("[hw] recovery: the iCE40 still does not answer and the reload limit is reached\n");
    }
}
#endif

/* The polls that keep a promise about time (a waveform's end, a supply switched off after a delay, the
   heat limit). Each looks at a clock first, so running them after every work item costs little. */
static void deadline_polls(void) {
    signal_engine_poll();     /* stop timed waveforms when their duration expires  */
    target_power_poll();      /* deferred eFuse enable + fault/EN change events     */
    (void)heat_off_poll();    /* die temperature, VDD detector; the heat shutdown   */
    (void)ext_heat_poll();    /* 5v + external heat limit (first v3 boards)        */
    dut_supply_poll();        /* deferred J1 supply switches (digital v4)           */
}

void hw_worker_wait_ms(uint32_t ms) {
    const uint32_t t0 = HAL_GetTick();
    do {
        watchdog_progress("worker");
        deadline_polls();
        vTaskDelay(pdMS_TO_TICKS(2));
    } while (HAL_GetTick() - t0 < ms);
}

/* Anything the core must not sleep through (idle_sleep.h). GPIO pins, a supply that is just on and
   a level the DAC8554 holds by itself do not count, or a pod in use would never sleep. */
static bool pod_active(void) {
    const uint32_t passive = LA_FN_BIT(LA_FN_NONE) | LA_FN_BIT(LA_FN_GPIO);
    for (unsigned la = 1; la <= LA_PINS_COUNT; la++)   /* an open UART, SWD, SPI, I2C or JTAG session, a sensor, a step train */
        if (!(LA_FN_BIT(la_pins_fn(la)) & passive)) return true;
    return signal_engine_dac_on() || heavy_or_claimed() || capture_busy() || seq_cmd_running() ||
           sm_analog_active() || power_profile_running() || can_is_enabled() || xip_session_active() ||
           esp_rom_flash_busy() || esp_dut_flash_busy() || prog_flash_busy();
}

static void worker_task(void *arg) {
    (void)arg;
    static cmd_work_t w;   /* static: the item is ~1.6 KB, keep it off the stack */
    /* iCE40 / PSRAM bring-up happens here, after USB and the scheduler are up, so however it
       goes the USB console is already there.  Commands queue until it is done. */
    boot_deferred_hw_init();
    console_boot_done();          /* the first prompt, after the bring-up's boot lines */
    status_led_boot_finished();   /* boot OK blinks green, a failed bring-up shows red */
    for (;;) {
        watchdog_heartbeat(WD_TASK_WORKER, "worker");
        fi_worker_poll();         /* fault injection builds only (fault_inject.h) */
        /* Drain a bounded batch so the periodic polls still run promptly even
           under a burst of inbound commands. */
        for (int i = 0; i < HW_WORK_QUEUE_DEPTH; i++) {
            if (!next_work(&w)) break;
            idle_sleep_block();
            handle_work(&w);
            /* A link reload this item asked for may go once its reply is queued (net_reload.h). */
            net_reload_commit(HAL_GetTick());
            /* Not on top of the loop's own round while a sequence runs: after the item that started an async
               run, it made every hard step about 1 us later and half the runs missed one (safety_bench 7c). */
            if (!seq_cmd_running()) deadline_polls();
        }
        apply_parked_teardowns(); /* closes/resets that did not fit in the queue */
        if (s_esp_flash_deferred && !heavy_or_claimed() &&   /* the bus is free again */
            (int32_t)(HAL_GetTick() - s_esp_flash_retry_at) >= 0) {
            s_esp_flash_deferred = false;
            LOG_I("[hw] running the deferred ESP32-C3 flash\n");
            start_esp_flash();
        }
        lan_tls_poll();           /* the LAN TLS certificate a first boot still needs (XIP) */
        c3_update_poll();         /* an esp update: start writing it into the C3 when due */
        esp_rom_flash_poll();     /* a C3 flash: one step, never a wait */
        const bool sampled = seq_poll();               /* a timed sequence started with async: one step, never a long wait */
        prog_flash_poll();        /* a chip flash over its programming pins (prog_flash): one step */
        esp_dut_flash_poll();     /* an ESP32 DUT flash (esp_flash): one step, never a wait */
#if defined(BENCHPOD_USB_HOST)
        usb_flash_poll();         /* a USB drive flash (usb_flash): one step of a few sectors */
        usb_serial_con_poll();    /* the USB serial console: bind it to a port that came back */
        usb_hid_poll();           /* a HID capture ends with host mode */
        usb_check_poll();         /* a USB check (usb_check): one step */
#endif
        {
            extern volatile uint32_t g_malloc_failures;   /* main.c */
            static uint32_t seen;
            uint32_t n = g_malloc_failures;
            if (n != seen) {
                LOG_E("[heap] %lu allocation failure(s) so far (free %u, min %u)\n",
                      (unsigned long)n, (unsigned)xPortGetFreeHeapSize(),
                      (unsigned)xPortGetMinimumEverFreeHeapSize());
                seen = n;
            }
        }
        command_handler_poll();   /* async captures + paced bulk sends -> conn_tx rings */
        deadline_polls();
        input_alert_poll();        /* input undervoltage alert, PE10 (digital v4)        */
        vref_out_poll(HAL_GetTick()); /* J1 pin 21 sense (digital v4 only)            */
        heat_off_service(!heavy_or_claimed() && !capture_busy());   /* hot: everything off, and it stays off */
        if (boot_hw_ready() && !heavy_or_claimed() && !capture_busy()) adc_idle_poll();
        module_link_poll(HAL_GetTick(), boot_hw_ready() && !heavy_or_claimed() && !capture_busy());
        la_pull_poll();           /* pull-ups follow the pod's target power (v4 only) */
        status_led_service();     /* the RGB status LED follows the pod's state         */
#if !defined(BENCHPOD_EMI_TEST)
        ice40_idle_check(HAL_GetTick());   /* an iCE40 that stopped answering (recovery.h) */
#endif
#if defined(BENCHPOD_EMI_TEST)
        emi_test_poll();          /* the EMC test build's activity loop (emi_test.h)    */
#endif
        ota_watchdog(HAL_GetTick()); /* drop a staging session that stopped receiving   */
        idle_sleep_update(pod_active(), HAL_GetTick());
        (void)ulTaskNotifyTakeIndexed(1, pdTRUE, sampled ? 0 : 1);
    }
}


bool hw_worker_is_current(void) {
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) return true;   /* boot: one thread */
    return s_task == NULL || xTaskGetCurrentTaskHandle() == s_task;
}

bool hw_worker_init(void) {
    s_slots = pvPortMalloc(HW_WORK_QUEUE_DEPTH * sizeof(*s_slots));
    if (!s_slots) { LOG_E("[hw] worker pool alloc failed\n"); return false; }
    for (unsigned i = 0; i < HW_WORK_QUEUE_DEPTH; i++) s_free[i] = (uint8_t)i;
    s_available = HW_WORK_QUEUE_DEPTH;
    s_q = xQueueCreate(HW_WORK_QUEUE_DEPTH, sizeof(uint8_t));
    if (!s_q) { LOG_E("[hw] worker queue alloc failed\n"); return false; }
    if (xTaskCreate(worker_task, "hw", 3072, NULL,
                    tskIDLE_PRIORITY + 1, &s_task) != pdPASS) {
        LOG_E("[hw] worker task create failed\n");
        return false;
    }
    return true;
}
