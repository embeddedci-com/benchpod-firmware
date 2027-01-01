#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Process a newline-terminated JSON command received on conn_id.
   Dispatches to signal_engine functions and sends JSON responses
   back via at_send_data(conn_id, ...). */
void command_handler_process(int conn_id, const uint8_t *json_buf, size_t len);

/* Are these bytes whole JSON lines on a TCP connection, each a ping or a sequence status or abort (nothing buffered
   before them)? A running timed sequence answers those between its steps (hw_worker_serve_light): they change nothing
   on the pod but the run's abort flag. */
bool command_handler_light(int conn_id, const uint8_t *buf, size_t len);

/* Reserved, unused pseudo-connection id. It was the serial console's JSON mode, which is gone:
   the USB console runs its own text commands and never reaches the JSON handlers, so nothing
   routes replies for it any more. Kept so the ids after it stay where they are. */
#define CH_CONSOLE_CONN 5

/* The EMI test build (`make EMI_TEST=1`, emi_test.h) drives the pod through that reserved id:
   its replies go to emi_test_reply() instead of a socket, and it counts as the USB console. */
#define CH_EMI_CONN CH_CONSOLE_CONN

/* Reserved pseudo-connection id for cloud-originated JSON commands (a server
   command.request arriving over the outbound WebSocket).  at_send_data() routes
   replies for this id into a capture buffer (see command_handler_dispatch_cloud)
   instead of the TCP server, so the cloud client can wrap them in a
   command.response. */
#define CH_CLOUD_CONN 6

/* Reserved pseudo-connection id for the cloud byte-tunnel (a remote programmatic client driving
   this device through embeddedci-server). Unlike CH_CLOUD_CONN (single-command), tunnel bytes flow
   through command_handler_process()'s full state machine — JSON commands AND the raw SWD/UART modes
   used for flashing and captures — exactly like a local TCP client. at_send_data() routes this id's
   output back out as tunnel.data WS frames (see cloud_client_tunnel_out). */
#define CH_CLOUD_TUNNEL_CONN 7

/* Number of concurrent cloud byte-tunnels the device supports. Each tunnel binds to its own pseudo-
   connection in the range CH_CLOUD_TUNNEL_CONN .. CH_CLOUD_TUNNEL_CONN_LAST, each with independent
   protocol state — so a held UART proxy, an LA capture, AND a DAC waveform replay can run on three
   separate tunnels at the same time (the three independent FPGA engines). The cloud client maps
   tunnel_id -> slot and feeds bytes to the matching conn; line_asm[]/proto[] are sized by
   CH_CLOUD_TUNNEL_CONN_LAST so raising this count grows them automatically. */
#define CH_CLOUD_TUNNEL_CONN_COUNT 3
#define CH_CLOUD_TUNNEL_CONN_LAST  (CH_CLOUD_TUNNEL_CONN + CH_CLOUD_TUNNEL_CONN_COUNT - 1)

/* The highest command tier (cmd_tier.h) the user behind a cloud tunnel may use, from the
   server's tunnel.open "max_tier" (docs/design/policy-commands.md section 3); 3 when the server
   did not say (older servers). Set by the net task before the tunnel's reset is queued. */
void command_handler_set_tunnel_max_tier(int conn_id, int max_tier);

/* Reset one cloud-tunnel pseudo-connection's protocol state (disarm any in-flight SWD/UART, clear the
   line buffer). Called by the cloud client on tunnel.open / tunnel.close. conn_id must be in
   CH_CLOUD_TUNNEL_CONN .. CH_CLOUD_TUNNEL_CONN_LAST. */
void command_handler_tunnel_reset(int conn_id);

/* Run a single command (the `command` object from a cloud command.request) and
   capture its full reply line ({"status":"ok","data":...} or
   {"status":"error","message":...}) into out.  command_json is a NUL-terminated
   flat JSON object, e.g. {"cmd":"status"}.  Streaming/heavy commands
   (capture/stream/measure/test/load/replay/dap_start/uart_proxy_start) are
   refused with an error reply — only the single-packet command surface is
   carried over the cloud channel.  Returns the number of bytes written to out
   (excluding the NUL), or 0 if the reply did not fit. */
size_t command_handler_dispatch_cloud(const char *command_json, char *out, size_t out_cap);

/* Append bytes to the in-progress cloud reply capture.  Called only by
   at_send_data() for CH_CLOUD_CONN; not for general use. */
void command_handler_cloud_capture_append(const uint8_t *buf, size_t len);

/* Timed sequences (seq_cmd.h): run one command, or only its gates, as `conn_id`, with the reply caught. */
void command_handler_seq_exec(int conn_id, const char *json, char *reply, size_t cap);
bool command_handler_seq_gate(int conn_id, const char *verb, const char *json, char *code, size_t ccap, char *why, size_t wcap);
/* at_send_data / at_send_avail: the reply of that connection is being caught. */
bool command_handler_sink_take(int conn_id, const uint8_t *buf, size_t len);
bool command_handler_sink_on(int conn_id);
/* at_send_data: a reply line, before it is sent. The first one of a command with a request id is its
   outcome (req_ids.h). */
void command_handler_req_reply(int conn_id, const uint8_t *buf, size_t len);

/* Call from main loop: sends pending stream chunks after async ADC DMA
   completes.  Must run in main-loop context (not IRQ) because it calls
   at_send_data which does blocking UART I/O. */
void command_handler_poll(void);

/* Notify the command handler that a TCP connection has closed (or is being
   reclaimed).  Releases the shared ADC buffer if this connection owned an
   in-flight heavy operation (capture/stream/measure/test) and clears any
   partial command buffered for it.  Safe to call for any conn_id. */
void command_handler_conn_closed(int conn_id);

/* Re-sync this module's mirrors of gateware registers after a RECONFIGURATION (image swap,
 * flash-ice40, boot/OTA reflash).  Called by ice40_reflash_image(). */
void command_handler_on_gateware_reconfigured(void);

/* Stop everything the pod drives and let every pin go (the heat shutdown, heat_off.h). Hw worker. */
void command_handler_outputs_off(void);

/* The safe-mode, heat and digital-board checks JSON commands get (cmd_gate_device), for another
   transport's command that does what JSON verb `verb` (with its JSON line `json`, may be NULL)
   does. NULL = may run, else the refusal. SCPI runs every hardware command through this. */
const char *command_handler_device_gate(const char *verb, const char *json);

/* Claim / release the single shared ADC (and its capture path) so the SCPI
   handler's blocking captures cannot collide with an in-flight JSON
   capture/stream/measure/test.  acquire returns false if another connection
   currently owns it. */
bool command_handler_acquire_adc(int conn_id);
void command_handler_release_adc(int conn_id);
/* The gate holder id for the text console's capture/PSRAM diagnostics (not a connection, so it
   never collides with a connection's hold). */
#define CH_CONSOLE_TEXT_OWNER (-2)

/* SCPI DIGital:* entry points, under the same LA pin-ownership rules as the JSON `gpio` / `la`
   commands (the refusal reason is logged on the console).
     dig_output: 0 ok, -1 pin out of range, -2 refused (la voltage unset, or the pin belongs to
                 another function).  The pin becomes a gpio output at that level.
     dig_step:   0 ok, -1 bad arguments, -2 refused (voltage / ownership), -3 a train is running. */
int  command_handler_dig_output(unsigned la, int level);
int  command_handler_dig_step(unsigned la, uint32_t steps, uint32_t delay_us, unsigned dir_la, int dir);
bool command_handler_step_busy(void);

/* Timed sequences, a bounded adc_read: pre (unmasked, before the window: the heavy gate, the capture armed;
   -1 busy), undo (the window failed), post (the read-back, the reply's "mv" in *mv; -1 with the handler's
   error text). path: analog_path_t. Hw worker. */
int  adc_read_seq_pre(void);
void adc_read_seq_undo(void);
int  adc_read_seq_post(int path, double *mv, char *why, size_t wc);
/* Timed sequences, bounded bus writes: the session state the plan starts from, and the tail of the handler
   after the window's frames (0, or -1 with the handler's error text). Hw worker. */
bool     spi_seq_cs_held(void);
uint32_t spi_seq_hz(void);
int      spi_seq_post(unsigned n, char *why, size_t wc);
unsigned i2c_seq_half(void);
int      i2c_seq_post(unsigned nw, char *why, size_t wc);
/* Timed sequences: a bounded target_power step names no wiring profile (the rail's profile becomes none). */
void target_power_rail_profile_clear(int efuse);

/* The LA I/O voltage is set, or was just set from the wiring profile's la_mv (the profile a powered
   rail was switched on with, else the pod's default). False when neither: the caller refuses with
   "la voltage not set". Hw worker. */
bool la_voltage_from_profile(void);
#define VREF_OUTPUT_ONLY "J1 pin 21 is VREF OUT only. Do not connect a DUT supply."
void la_voltage_note_external(bool blocked);
void la_voltage_refuse(int conn_id);
