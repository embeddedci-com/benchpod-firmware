#ifndef HW_WORKER_H
#define HW_WORKER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * hw_worker — the single task that owns ALL instrument-hardware access and all
 * command_handler state.
 *
 * lwIP is NO_SYS=1 (single-threaded on the net task), so command execution can't
 * live there without long operations (flash, captures) starving the network.
 * Instead this worker task drains a queue of inbound work — TCP/tunnel bytes,
 * console lines, cloud command.requests, and connection-closed / tunnel-reset
 * events — and runs command_handler on them, plus the async capture poll and the
 * signal-engine / target-power periodic polls.  Because it is the ONLY task that
 * touches the instrument buses and command state, there is no cross-task hardware
 * race and no dispatch lock is needed.
 *
 * Replies never call lwIP directly: at_send_data() writes them into per-connection
 * conn_tx rings (conn_tx.c) that the net task drains into lwIP.  A cloud command's
 * reply is handed back through a one-slot channel the net task frames as a
 * command.response.
 *
 * All hw_worker_submit_* functions are called from the net or console tasks
 * (producers); the worker is the single consumer.
 */

/* Work-queue sizing (exposed so net_server can static_assert the invariant that a
   full lwIP receive window fits the queue — see hw_worker.c / srv_recv). */
#define HW_WORK_DATA_MAX     1536
#define HW_WORK_QUEUE_DEPTH  16

/* Create the work queue and start the worker task.  Call before the scheduler
   starts, after command_handler / signal_engine are initialised. */
bool hw_worker_init(void);

/* True on the worker task, and before the scheduler starts (boot runs on one thread).  For
   code that is safe only there, such as the MCU ADC (mcu_adc.h). */
bool hw_worker_is_current(void);

/* Worker task only: wait in a command handler while the timed polls (waveform end, delayed supply
   switches, the heat limit) go on. For waits longer than a few tens of ms. */
void hw_worker_wait_ms(uint32_t ms);

/* Inbound command bytes for a real TCP conn or a cloud tunnel pseudo-conn.
   Non-blocking (net-task safe): returns false if the queue is full so the caller
   can apply transport backpressure (e.g. return ERR_MEM to lwIP). */
bool hw_worker_submit_bytes(int conn_id, const uint8_t *buf, size_t len);

/* True iff `len` bytes fit the work queue right now (as ceil(len/HW_WORK_DATA_MAX)
   items).  Lets a producer accept an inbound buffer all-or-nothing so a bulk
   upload is never partially taken and truncated when the queue briefly fills. */
bool hw_worker_can_accept(size_t len);
/* Reserve the queue slots `len` bytes take (ceil(len / HW_WORK_DATA_MAX)) for the net task, all or
   nothing: other producers cannot take them. Send each segment with
   hw_worker_submit_bytes_reserved (it uses one), and give back what is left with
   hw_worker_unreserve(segments) if the pbuf is abandoned. Net task only. */
bool hw_worker_reserve(size_t len);
bool hw_worker_submit_bytes_reserved(int conn_id, const uint8_t *buf, size_t len);
void hw_worker_unreserve(size_t segments);

/* A TCP connection closed (net task): the worker runs command_handler_conn_closed
   so gate/stream state is released on the task that owns it. */
void hw_worker_submit_closed(int conn_id);

/* A cloud tunnel opened/closed (net task): the worker runs
   command_handler_tunnel_reset for that tunnel pseudo-conn. */
void hw_worker_submit_tunnel_reset(int conn_id);
/* A close/reset for this id is still on its way to the worker (queued or parked because the
   queue was full).  The net task must not reuse the slot, and drops its leftover output. */
bool hw_worker_conn_busy(int conn_id);
/* Items wait in the worker's queue (a timed sequence hands the worker back between monitor samples). */
bool hw_worker_work_waiting(void);

/* From inside a running timed sequence (the worker's own task): handle queued pings (and sequence status/abort) from connections
   other than `skip_conn` (-1: none; command_handler_light), one a call. 0: the queue is empty, 1: it handled some and nothing else
   waits, 2 | kind << 4: other work waits (the worker loop must run it); kind is the head's WK_* kind, 15 bytes that
   are not pings, 14 the run's own connection's bytes, 13 more than it handles in one call, 12 short commands of
   other connections it held back so the pings behind them get answered (they run first afterwards) (timing.yield). */
int hw_worker_serve_light(int skip_conn);
/* The last answer's parts (ns): before it, taking it off the queue, handling it. */
void hw_worker_serve_parts(uint32_t out[3]);
/* The first bytes (printable, at most 32) of the last command of another connection a run could not answer between its
   steps (timing.yield.head): diagnostics. */
const char *hw_worker_busy_head(void);
/* The length of the command at the queue's head (0: none, or not a command's bytes): what a serve answers next. */
size_t hw_worker_head_len(void);

/* Cloud command.requests the pod takes at once (one running, the rest waiting); the next one is
   answered "device busy". */
#define HW_CLOUD_QUEUE_MAX 3

/* A cloud command.request (net task).  Cloud commands run in order; each reply is
   delivered back via hw_worker_take_cloud_reply().  Returns false if
   HW_CLOUD_QUEUE_MAX are already in flight or the queue is full (the server will retry). */
bool hw_worker_submit_cloud(const char *req_id, const char *command_json);
/* The cloud link dropped (net task): cloud commands that have not started yet are skipped
   (the server sends them again after the reconnect). */
void hw_worker_cloud_drop_queued(void);

/* A console command line (console task).  Blocks briefly if the queue is momentarily
   full; returns false only if it still could not be queued. */
bool hw_worker_submit_console(const char *line);

/* Net task: if the worker has finished a cloud command, copy its request_id and
   reply out and return true (one-shot).  The net task frames it as a
   command.response.  Returns false when nothing is ready. */
bool hw_worker_take_cloud_reply(char *req_id, size_t req_id_cap,
                                char *reply, size_t reply_cap, size_t *reply_len);

/* A cloud command is in flight: submitted and its reply not yet taken (or skipped). */
bool hw_worker_cloud_pending(void);

/* ---- OTA (firmware update) — driven from the WS ota.* frames (or LAN) -------
   The bytes are staged into PSRAM + verified on the worker (it owns the PSRAM
   bus).  begin/data/end/abort/commit map to ota.c.  All are called from the net
   task (WS) or console; non-blocking submits. */
/* sig_b64: the image's signed manifest as base64url (fw_sign.h), NULL or "" = none came. */
bool hw_worker_submit_ota_begin(uint32_t size, const char *sha256_hex, const char *target,
                                uint32_t version, const char *sig_b64);
bool hw_worker_submit_ota_data(uint32_t offset, const uint8_t *buf, size_t len);
/* The same for another session owner (ota.h OTA_OWNER_*): the USB console's upload-data. The
   plain hw_worker_submit_ota_* calls are the cloud's. */
bool hw_worker_submit_ota_data_from(int owner, uint32_t offset, const uint8_t *buf, size_t len);
bool hw_worker_submit_ota_end(void);
bool hw_worker_submit_ota_abort(void);
bool hw_worker_submit_ota_commit(void);

/* Net task (Wi-Fi control): flash the embedded esp-hosted image onto the ESP32-C3 (~140 s),
   then report through esp_wifi_ctrl_flash_done().  False if it could not be queued. */
bool hw_worker_submit_esp_flash(void);

#endif /* HW_WORKER_H */
