/*
 * test_hw_worker.c — host tests for the hw worker's queue handoff (src/hw_worker.c), above all
 * the connection teardown that is never dropped: a close or tunnel reset that finds the queue
 * full is parked, the slot stays busy, bytes for that slot are refused until it ran, and the
 * worker applies it only after everything queued before it. Also the single-slot cloud reply and
 * hw_worker_can_accept.
 *
 * hw_worker.c is included (its statics and worker steps are reached directly); shim_worker holds
 * the FreeRTOS and HAL headers, and the queue is a bounded FIFO here.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/hw_worker.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

/* ---- fake queue ------------------------------------------------------------------------ */
struct shim_queue { size_t depth, item, head, n; unsigned char *buf; };

QueueHandle_t xQueueCreate(UBaseType_t depth, UBaseType_t item_size) {
    struct shim_queue *q = calloc(1, sizeof(*q));
    q->depth = depth; q->item = item_size; q->buf = calloc(depth, item_size);
    return q;
}
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait) {
    (void)wait;
    if (q->n == q->depth) return pdFALSE;
    memcpy(q->buf + ((q->head + q->n) % q->depth) * q->item, item, q->item);
    q->n++;
    return pdTRUE;
}
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait) {
    (void)wait;
    if (q->n == 0) return pdFALSE;
    memcpy(item, q->buf + q->head * q->item, q->item);
    q->head = (q->head + 1) % q->depth;
    q->n--;
    return pdTRUE;
}
BaseType_t xQueuePeek(QueueHandle_t q, void *item, TickType_t wait) {
    (void)wait;
    if (q->n == 0) return pdFALSE;
    memcpy(item, q->buf + q->head * q->item, q->item);
    return pdTRUE;
}
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q) { return q->n; }
UBaseType_t uxQueueSpacesAvailable(QueueHandle_t q) { return q->depth - q->n; }

/* ---- what the worker calls: an event log --------------------------------------------- */
#define EV_MAX 256
static char s_ev[EV_MAX][24];
static int  s_ev_n;
static void ev(const char *fmt, int id) {
    if (s_ev_n < EV_MAX) snprintf(s_ev[s_ev_n++], sizeof(s_ev[0]), fmt, id);
}
static void ev_reset(void) { s_ev_n = 0; }
static int ev_find(const char *e) {
    for (int i = 0; i < s_ev_n; i++) if (strcmp(s_ev[i], e) == 0) return i;
    return -1;
}

void command_handler_process(int conn_id, const uint8_t *buf, size_t len) {
    (void)len;
    char tag[24];
    snprintf(tag, sizeof(tag), "bytes%d:%c", conn_id, buf[0]);
    if (s_ev_n < EV_MAX) strcpy(s_ev[s_ev_n++], tag);
}
/* the light check (command_handler_transport.c): here a ping is any item starting with 'p' */
bool command_handler_light(int conn_id, const uint8_t *buf, size_t len) { (void)conn_id; return len && buf[0] == 'p'; }
void command_handler_conn_closed(int conn_id)  { ev("closed%d", conn_id); }
void command_handler_tunnel_reset(int conn_id) { ev("reset%d", conn_id); }
size_t command_handler_dispatch_cloud(const char *json, char *out, size_t cap) {
    return (size_t)snprintf(out, cap, "{\"echo\":%s}", json);
}
void console_run_line(const char *line) { (void)line; ev("console%d", 0); }
/* a timed sequence's link (seq_cmd.c): the worker reports closes at once and every request it takes */
static int s_link_lost = -2, s_link_seen = -2, s_link_seen_n;
void seq_link_lost(int conn_id) { s_link_lost = conn_id; }
void seq_link_seen(int conn_id) { s_link_seen = conn_id; s_link_seen_n++; }
void command_handler_poll(void) {}
void signal_engine_poll(void) {}
void target_power_poll(void) {}
void dut_supply_poll(void) {}
void input_alert_poll(void) {}
bool ext_heat_poll(void) { return false; }
bool heat_off_poll(void) { return false; }
void heat_off_service(bool fpga_free) { (void)fpga_free; }
void vref_out_poll(uint32_t now_ms) { (void)now_ms; }
void pull_exp_poll(void) {}
void watchdog_heartbeat(int task, const char *name) { (void)task; (void)name; }
void watchdog_progress(const char *what) { (void)what; }
void boot_deferred_hw_init(void) {}
void status_led_boot_finished(void) {}
void status_led_service(void) {}
bool heavy_or_claimed(void) { return false; }
void module_link_poll(uint32_t now_ms, bool fpga_free) { (void)now_ms; (void)fpga_free; }
int  esp_rom_flash_start(esp_flash_done_fn done) { if (done) done(0); return 0; }
void esp_rom_flash_poll(void) {}
void esp_wifi_ctrl_flash_done(bool ok) { (void)ok; }
void esp_wifi_ctrl_flash_refused(const char *why) { (void)why; }
int  ota_target_from_name(const char *n) { (void)n; return 0; }
void ota_refuse_for(ota_owner_t who, const char *why) { (void)who; (void)why; }
const char *ota_begin_gate(ota_owner_t who) { (void)who; return NULL; }
int  ota_begin_owned_b64(ota_owner_t who, uint32_t size, const char *sha, ota_target_t t, uint32_t v,
                         const char *sig_b64) {
    (void)who; (void)size; (void)sha; (void)t; (void)v; (void)sig_b64; return 0;
}
int  ota_data_by(ota_owner_t who, uint32_t off, const uint8_t *b, uint32_t len) { (void)who; (void)off; (void)b; (void)len; return 0; }
int  ota_end_by(ota_owner_t who) { (void)who; return 0; }
int  ota_abort_by(ota_owner_t who) { (void)who; return 0; }
const char *ota_busy_replace_for(ota_owner_t who) { (void)who; return NULL; }
const char *ota_busy_for(ota_owner_t who) { (void)who; return NULL; }
int  ota_commit(void) { return 0; }
void ota_watchdog(uint32_t now) { (void)now; }
uint32_t HAL_GetTick(void) { return 0; }
size_t xPortGetFreeHeapSize(void) { return 0; }
size_t xPortGetMinimumEverFreeHeapSize(void) { return 0; }
BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack, void *arg,
                       UBaseType_t prio, void *handle) {
    (void)fn; (void)name; (void)stack; (void)arg; (void)prio; (void)handle; return pdPASS;
}
void vTaskDelay(TickType_t t) { (void)t; }
volatile uint32_t g_malloc_failures;

/* One pass of worker_task's loop body (the queue part). */
static void worker_step(void) {
    static cmd_work_t w;
    for (int i = 0; i < HW_WORK_QUEUE_DEPTH; i++) {
        if (!next_work(&w)) break;
        handle_work(&w);
    }
    apply_parked_teardowns();
}

static void drain(void) { for (int i = 0; i < 8; i++) worker_step(); }

static void fill(int conn_id, int n) {
    for (int i = 0; i < n; i++) {
        uint8_t b = (uint8_t)('a' + (i % 26));
        CHECK(hw_worker_submit_bytes(conn_id, &b, 1), "fill %d/%d refused", i, n);
    }
}

/* ---- tests ----------------------------------------------------------------------------- */

static unsigned g_kicks;   /* seq_clock_kick: a queued command wakes a timeline's sleeping executor */

static void test_close_fits(void) {
    ev_reset();
    const unsigned k0 = g_kicks;
    fill(3, 2);
    CHECK(g_kicks == k0 + 2u, "each queued command kicks the sequence clock: %u", g_kicks - k0);
    hw_worker_submit_closed(3);
    CHECK(hw_worker_conn_busy(3), "slot not busy while its close is queued");
    CHECK(s_parked[3] == 0, "parked although the queue had room");
    worker_step();
    CHECK(!hw_worker_conn_busy(3), "slot still busy after the close ran");
    CHECK(ev_find("bytes3:a") == 0 && ev_find("bytes3:b") == 1 && ev_find("closed3") == 2,
          "order: %s %s %s", s_ev[0], s_ev[1], s_ev[2]);
}

static void test_close_parked_when_full(void) {
    ev_reset();
    fill(3, HW_WORK_QUEUE_DEPTH);                  /* a bulk upload filled the queue */
    hw_worker_submit_closed(3);                    /* the FIN right behind it */
    CHECK(s_parked[3] == PEND_CLOSED, "close not parked: %u", s_parked[3]);
    CHECK(hw_worker_conn_busy(3), "slot not busy while the close is parked");
    /* bytes for that slot are refused until the close ran (the caller retries) */
    uint8_t x = 'Z';
    CHECK(!hw_worker_submit_bytes(3, &x, 1), "bytes queued behind a parked close");
    /* a later reset for the same slot parks too, even with room, so it stays behind the close */
    worker_step();                                 /* drains the 16 bytes; queue empty -> applies */
    CHECK(ev_find("closed3") == HW_WORK_QUEUE_DEPTH, "close not after the queued bytes (at %d)",
          ev_find("closed3"));
    CHECK(!hw_worker_conn_busy(3) && s_parked[3] == 0, "close not applied");
    CHECK(hw_worker_submit_bytes(3, &x, 1), "bytes refused after the close ran");
    drain();
}

static void test_parked_close_then_reset(void) {
    ev_reset();
    fill(7, HW_WORK_QUEUE_DEPTH);
    hw_worker_submit_closed(7);
    /* one item drained: the queue has room now, but the reset must not overtake the close */
    cmd_work_t w;
    CHECK(receive_work(&w), "receive");
    handle_work(&w);
    hw_worker_submit_tunnel_reset(7);
    CHECK(s_parked[7] == (PEND_CLOSED | PEND_RESET), "reset not parked behind the close: %u", s_parked[7]);
    worker_step();
    int c = ev_find("closed7"), r = ev_find("reset7");
    CHECK(c >= 0 && r == c + 1, "close %d, reset %d (want reset right after close)", c, r);
    CHECK(!hw_worker_conn_busy(7), "slot busy after both ran");
}

static void test_parked_waits_for_older_work(void) {
    ev_reset();
    fill(2, HW_WORK_QUEUE_DEPTH);
    hw_worker_submit_closed(2);
    /* the worker can only take part of the queue in one pass: the parked close waits */
    cmd_work_t w;
    for (int i = 0; i < 4; i++) { CHECK(receive_work(&w), "receive"); handle_work(&w); }
    apply_parked_teardowns();
    CHECK(ev_find("closed2") < 0, "parked close ran before the older queued work");
    CHECK(hw_worker_conn_busy(2), "slot freed early");
    /* other slots keep flowing meanwhile */
    uint8_t y = 'y';
    CHECK(hw_worker_submit_bytes(5, &y, 1), "another slot refused");
    drain();
    CHECK(ev_find("closed2") > ev_find("bytes5:y"), "close not after everything queued before it ran");
}

static void test_out_of_range_id(void) {
    ev_reset();
    hw_worker_submit_closed(HW_PEND_IDS + 2);      /* not tracked, still delivered */
    CHECK(!hw_worker_conn_busy(HW_PEND_IDS + 2), "untracked id reads busy");
    worker_step();
    CHECK(ev_find("closed18") >= 0, "untracked close not delivered");
    hw_worker_submit_tunnel_reset(-1);
    worker_step();
    CHECK(ev_find("reset-1") >= 0, "reset for -1 not delivered");
    /* a full queue drops an untracked teardown (nowhere to park it) without touching others */
    fill(1, HW_WORK_QUEUE_DEPTH);
    hw_worker_submit_closed(HW_PEND_IDS);
    for (int i = 0; i < HW_PEND_IDS; i++) CHECK(s_parked[i] == 0, "slot %d parked", i);
    drain();
}

static bool take_is(const char *want_id) {
    char id[BP_TUNNEL_ID_MAX], reply[256];
    size_t n = 0;
    if (!hw_worker_take_cloud_reply(id, sizeof(id), reply, sizeof(reply), &n)) return false;
    return strcmp(id, want_id) == 0;
}

static void test_cloud_slot(void) {
    char id[BP_TUNNEL_ID_MAX], reply[256];
    size_t n = 0;
    CHECK(!hw_worker_take_cloud_reply(id, sizeof(id), reply, sizeof(reply), &n), "reply before any command");
    CHECK(!hw_worker_cloud_pending(), "pending before any command");
    CHECK(hw_worker_submit_cloud("r1", "{\"cmd\":\"ping\"}"), "first cloud command refused");
    CHECK(hw_worker_cloud_pending(), "not pending after a submit");
    worker_step();
    CHECK(hw_worker_take_cloud_reply(id, sizeof(id), reply, sizeof(reply), &n), "no reply");
    CHECK(strcmp(id, "r1") == 0 && strcmp(reply, "{\"echo\":{\"cmd\":\"ping\"}}") == 0 && n == strlen(reply),
          "reply %s '%s'", id, reply);
    CHECK(!hw_worker_cloud_pending(), "pending after the take");
    CHECK(hw_worker_submit_cloud("r2", "{\"cmd\":\"status\"}"), "slot not freed by the take");
    worker_step();
    /* a reply cut to the caller's buffer stays terminated */
    char small[8];
    CHECK(hw_worker_take_cloud_reply(id, sizeof(id), small, sizeof(small), &n) && n == 7 && small[7] == '\0',
          "cut reply n=%zu", n);
    /* a full queue frees the slot again instead of wedging it */
    fill(4, HW_WORK_QUEUE_DEPTH);
    CHECK(!hw_worker_submit_cloud("r3", "{}"), "accepted into a full queue");
    CHECK(!hw_worker_cloud_pending(), "a refused command counted as in flight");
    drain();
    CHECK(hw_worker_submit_cloud("r3", "{}"), "slot wedged after a full-queue refusal");
    drain();
    CHECK(hw_worker_take_cloud_reply(id, sizeof(id), reply, sizeof(reply), &n), "r3 reply");
}

/* Cloud commands queue (HW_CLOUD_QUEUE_MAX) and run in order through the one reply slot; the
   next one is busy. Other work is not reordered around them. */
static void test_cloud_queue(void) {
    drain();
    ev_reset();
    CHECK(hw_worker_submit_cloud("q1", "{}"), "q1 refused");
    CHECK(hw_worker_submit_cloud("q2", "{}"), "q2 refused");
    CHECK(hw_worker_submit_cloud("q3", "{}"), "q3 refused");
    CHECK(!hw_worker_submit_cloud("q4", "{}"), "accepted past HW_CLOUD_QUEUE_MAX");
    uint8_t b = 'x';
    CHECK(hw_worker_submit_bytes(2, &b, 1), "bytes refused");
    worker_step();
    CHECK(s_ev_n == 0, "work behind a waiting cloud command ran first");
    CHECK(uxQueueMessagesWaiting(s_q) == 3, "q2 left its place: %u", (unsigned)uxQueueMessagesWaiting(s_q));
    CHECK(take_is("q1"), "q1 reply");
    CHECK(hw_worker_submit_cloud("q4", "{}"), "q4 refused after a take");
    worker_step();
    CHECK(take_is("q2"), "q2 reply");
    worker_step();
    CHECK(take_is("q3"), "q3 reply");
    CHECK(ev_find("bytes2:x") >= 0, "bytes behind the cloud commands never ran");
    worker_step();
    CHECK(take_is("q4"), "q4 reply");
    CHECK(!hw_worker_cloud_pending(), "pending after the last take");
    worker_step();
    CHECK(!take_is("q4"), "a reply twice");
}

/* After a link drop the commands that have not started are skipped (the server sends them again);
   the one that ran still hands its reply over, and the queue takes new commands. */
static void test_cloud_drop_queued(void) {
    drain();
    CHECK(hw_worker_submit_cloud("d1", "{}"), "d1 refused");
    CHECK(hw_worker_submit_cloud("d2", "{}"), "d2 refused");
    CHECK(hw_worker_submit_cloud("d3", "{}"), "d3 refused");
    worker_step();                     /* d1 runs, d2 waits for the slot */
    hw_worker_cloud_drop_queued();
    worker_step();                     /* d2 and d3 are skipped */
    CHECK(uxQueueMessagesWaiting(s_q) == 0, "stale commands left in the queue");
    CHECK(hw_worker_cloud_pending(), "d1's reply not counted");
    CHECK(take_is("d1"), "d1 reply");
    CHECK(!hw_worker_cloud_pending(), "skipped commands still counted");
    CHECK(hw_worker_submit_cloud("d4", "{}"), "new command refused after a drop");
    worker_step();
    CHECK(take_is("d4"), "d4 reply");
}

static void test_can_accept(void) {
    drain();
    CHECK(hw_worker_can_accept(0) && hw_worker_can_accept(1), "empty queue");
    CHECK(hw_worker_can_accept((size_t)HW_WORK_DATA_MAX * HW_WORK_QUEUE_DEPTH), "exactly the queue");
    CHECK(!hw_worker_can_accept((size_t)HW_WORK_DATA_MAX * HW_WORK_QUEUE_DEPTH + 1), "one byte over");
    fill(6, HW_WORK_QUEUE_DEPTH - 1);
    CHECK(hw_worker_can_accept(HW_WORK_DATA_MAX) && !hw_worker_can_accept(HW_WORK_DATA_MAX + 1),
          "one slot left");
    drain();
}

/* Slots the net task reserved are not taken by other producers between its check and its sends. */
static void test_reserve(void) {
    drain();
    fill(6, HW_WORK_QUEUE_DEPTH - 2);                       /* two slots left */
    CHECK(hw_worker_reserve(2u * HW_WORK_DATA_MAX), "two free slots not reservable");
    CHECK(!hw_worker_can_accept(1), "can_accept counts reserved slots as free");
    CHECK(!hw_worker_submit_console("status"), "the console took a reserved slot");
    uint8_t b = 0x55;
    CHECK(hw_worker_submit_bytes_reserved(6, &b, 1), "reserved send 1 refused");
    CHECK(hw_worker_submit_bytes_reserved(6, &b, 1), "reserved send 2 refused");
    CHECK(s_reserved == 0, "reservation not used up: %u", (unsigned)s_reserved);
    drain();
    fill(6, HW_WORK_QUEUE_DEPTH - 1);                       /* one slot left */
    CHECK(!hw_worker_reserve(2u * HW_WORK_DATA_MAX), "reserved more than is free");
    CHECK(hw_worker_reserve(1), "one free slot not reservable");
    hw_worker_unreserve(1);                                  /* an abandoned pbuf gives it back */
    CHECK(hw_worker_submit_console("status"), "an unreserved slot refused to the console");
    drain();
}

/* Link loss and the heartbeat of a timed sequence: a close reaches seq_cmd before the queue runs it; requests count. */
static void test_seq_link(void) {
    ev_reset();
    drain();
    s_link_lost = -2; s_link_seen_n = 0;
    CHECK(!hw_worker_work_waiting(), "work waiting with an empty queue");
    CHECK(hw_worker_submit_bytes(2, (const uint8_t *)"x", 1), "bytes refused");
    CHECK(s_link_seen == 2 && s_link_seen_n == 1, "heartbeat: conn %d n %d", s_link_seen, s_link_seen_n);
    CHECK(hw_worker_work_waiting(), "no work waiting after a submit");
    hw_worker_submit_closed(2);
    CHECK(s_link_lost == 2, "link lost not reported at once: %d", s_link_lost);
    drain();
    CHECK(!hw_worker_work_waiting(), "work waiting after the drain");
    /* a running sequence answers queued pings from other connections, in order, and stops at anything else */
    ev_reset();
    CHECK(hw_worker_serve_light(1) == 0, "serve with an empty queue");
    hw_worker_submit_bytes(2, (const uint8_t *)"p", 1);
    hw_worker_submit_bytes(3, (const uint8_t *)"p", 1);
    hw_worker_submit_bytes(2, (const uint8_t *)"x", 1);
    hw_worker_submit_bytes(3, (const uint8_t *)"p", 1);
    /* the 'x' (short, another connection) is held back: the ping behind it is answered; it goes first afterwards */
    CHECK(hw_worker_serve_light(1) == (2 | 13 << 4) && ev_find("bytes2:p") == 0 && ev_find("bytes3:p") < 0, "one a call: %d events", s_ev_n);
    CHECK(hw_worker_serve_light(1) == (2 | 13 << 4) && ev_find("bytes3:p") >= 0, "the second ping: %d events", s_ev_n);
    CHECK(hw_worker_serve_light(1) == (2 | 12 << 4) && s_ev_n == 3 && ev_find("bytes2:p") == 0 && ev_find("bytes3:p") == 1,
          "serve: %d events", s_ev_n);
    CHECK(hw_worker_work_waiting(), "the held command counts as waiting");
    ev_reset();
    drain();
    CHECK(s_ev_n == 1 && ev_find("bytes2:x") == 0 && !hw_worker_work_waiting(), "the held command ran first: %d events", s_ev_n);
    /* its connection's next items are held behind it (the order on a connection); other connections' pings pass */
    ev_reset();
    hw_worker_submit_bytes(2, (const uint8_t *)"x", 1);
    hw_worker_submit_bytes(2, (const uint8_t *)"p", 1);
    hw_worker_submit_bytes(2, (const uint8_t *)"y", 1);
    hw_worker_submit_bytes(3, (const uint8_t *)"p", 1);
    CHECK(hw_worker_serve_light(1) == (2 | 12 << 4) && s_ev_n == 1 && ev_find("bytes3:p") == 0, "the held connection's ping: %d events", s_ev_n);
    CHECK(!strcmp(hw_worker_busy_head(), "x"), "busy head %s", hw_worker_busy_head());
    ev_reset();
    drain();
    CHECK(s_ev_n == 3 && ev_find("bytes2:x") == 0 && ev_find("bytes2:p") == 1 && ev_find("bytes2:y") == 2, "in order: %d", s_ev_n);
    /* a long command keeps its place: the pings behind it wait */
    {
        static uint8_t big[300];
        memset(big, 'z', sizeof(big));
        ev_reset();
        hw_worker_submit_bytes(2, big, sizeof(big));
        hw_worker_submit_bytes(3, (const uint8_t *)"p", 1);
        CHECK(hw_worker_serve_light(1) == (2 | 15 << 4) && s_ev_n == 0, "a long command was passed: %d events", s_ev_n);
        drain();
        CHECK(s_ev_n == 2 && ev_find("bytes2:z") == 0 && ev_find("bytes3:p") == 1, "long, in order: %d", s_ev_n);
    }
    ev_reset();
    hw_worker_submit_bytes(1, (const uint8_t *)"p", 1);   /* the run's own connection waits for the run */
    CHECK(hw_worker_serve_light(1) == (2 | 14 << 4) && s_ev_n == 0, "the run's own connection was served");
    drain();
    hw_worker_submit_bytes(2, (const uint8_t *)"p", 1);
    CHECK(hw_worker_serve_light(1) == 1 && !hw_worker_work_waiting(), "serve one ping");
    {
        uint32_t p[3];
        hw_worker_serve_parts(p);
        CHECK(p[0] == 100u && p[1] == 100u && p[2] == 100u, "the answer's parts %u %u %u ns", p[0], p[1], p[2]);
    }
}

uint32_t seq_clock_ticks(void) { static uint32_t t; return t += 25u; }   /* 100 ns a read */
void seq_clock_kick(void) { g_kicks++; }

int main(void) {
    CHECK(hw_worker_init(), "worker init");
    CHECK(s_q != NULL, "queue not created");
    CHECK(s_q->item == 1, "only indices may be copied under the queue lock");
    int pending = claim_slot(false);
    CHECK(pending >= 0 && !hw_worker_reserve(HW_WORK_QUEUE_DEPTH * HW_WORK_DATA_MAX),
          "an unpublished producer must count against capacity");
    CHECK(hw_worker_reserve((HW_WORK_QUEUE_DEPTH - 1) * HW_WORK_DATA_MAX), "reserve remaining slots");
    CHECK(claim_slot(false) < 0, "producer stole a reservation");
    release_slot((uint8_t)pending);
    hw_worker_unreserve(HW_WORK_QUEUE_DEPTH - 1);
    test_close_fits();
    test_close_parked_when_full();
    test_parked_close_then_reset();
    test_parked_waits_for_older_work();
    test_out_of_range_id();
    test_cloud_slot();
    test_cloud_queue();
    test_cloud_drop_queued();
    test_can_accept();
    test_reserve();
    test_seq_link();
    if (failures) { printf("test_hw_worker: %d FAILED\n", failures); return 1; }
    printf("test_hw_worker: all passed\n");
    return 0;
}
