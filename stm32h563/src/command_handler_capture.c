/*
 * command_handler_capture.c — captures and the paced bulk read-back.
 *
 *   capture, stream, measure        16-bit ADC into PSRAM, read back from the RAM pool
 *   capture_dual, la_capture        deep ADC/LA captures, streamed chunked out of PSRAM
 *   capture_read                    resume a stalled capture_dual / la_capture read-back
 *   test, sensor_la                 synthetic and I2C-sensor byte read-backs
 *
 * The heavy handlers arm the capture and return; capture_poll (from command_handler_poll) waits
 * for completion and streams the reply through the bulk sender, paced by the connection's send
 * ring. Runs on the hw worker task, like the rest of command_handler.
 */
#include "command_handler.h"
#include "sensor_def_int.h"   /* sd_sin: libm's sinf is 3.5 KB */
#include "command_handler_internal.h"
#include "bp_errors.h"
#include "gw_caps.h"
#include "at_driver.h"
#include "bp_json.h"
#include "signal_engine.h"
#include "la_rate.h"
#include "stm32h5xx_hal.h"  /* HAL_GetTick: bulk stall timer */
#include "psram.h"          /* psram_bus_acquire for a resumed read-back */
#include "psram_alloc.h"
#include "cap_crc.h"        /* the samples against the FPGA's checksum */
#include "fpga_config.h"    /* FPGA_PSRAM_* region map, caps */
#include "psram_regions.h"  /* capture_read: is the capture still in PSRAM */
#include "adc_pool.h"       /* the RAM sample buffer, shared with SCPI and the console */
#include "b64url.h"
#include "la_pins.h"        /* capture-trigger parsing/messages */
#include "sensor_mgr.h"   /* sensor_la: an I2C instance's pins */
#include "seq_cap.h"        /* a timed sequence's own capture */
#include "board_caps.h"
#include "module_link.h"    /* module_is_off */
#include "i2c_bus.h"        /* analog_path_set, adc_range_get */
#if defined(BENCHPOD_EMI_TEST)
#include "emi_test.h"     /* emi_test_readback_on: `emi readback off` */
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "pico/time.h"
#include "bp_log.h"

#define CHUNK_SAMPLES    256

/* JSON parsing is shared (see bp_json.h); same aliases as command_handler.c. */
#define json_get_value      bp_json_get

/* ---- ADC buffer and chunk sender ---- */

/* The RAM sample buffer is the shared pool (adc_pool.h): the shallow `capture`/`stream`/`test`
   read-back (v2 captures are 16-bit, MCP33131) and the `load`/`load_bin` staging for `replay` use
   all of it, and the sensor/I2C-LA byte reads (adc_cmd_buf) its scratch region. DEEP captures
   (`capture_dual`) stream CHUNKED straight out of PSRAM via the bulk sender and never touch it.
   Sizing it to ADC_CAP_MAX_SAMPLES (the multi-MB PSRAM region) would ask for several MB of SRAM
   the STM32H563 does not have. SCPI and the console share the pool under the same heavy gate. */
#define ADC_MONO_BUF_SAMPLES ADC_POOL_SAMPLES
#define adc_buf16            adc_pool
#define adc_cmd_buf          adc_pool_scratch()
_Static_assert(ADC_POOL_SCRATCH_BYTES >= SIGNAL_BUF_SIZE, "adc_cmd_buf needs SIGNAL_BUF_SIZE bytes");

/* Static to avoid stack pressure; single TCP client means no reentrancy.
   Sized for a chunk of 16-bit decimal values (up to 5 digits + comma each). */
static char chunk_buf[CHUNK_SAMPLES * 7 + 48];


/* ---- v2 async PSRAM capture/measure ----
   On the v2 gateware the iCE40 captures autonomously into PSRAM, so the heavy
   handlers just arm it and return; command_handler_poll() polls for completion
   (keeping the net task servicing lwIP meanwhile), reads the samples back, and
   sends the response.  The heavy gate stays claimed across polls so a second
   client can't race the in-flight capture. */
static struct {
    bool   active;
    int    conn_id;
    size_t samples;
    bool   stop_dac;   /* measure: stop the DAC sequencer once captured */
    bool   b64;        /* reply dense samples as base64 (the default, see bulk.b64) */
    uint32_t rate_hz;  /* the rate it runs at, reported as adc_sample_rate_hz (0 = not reported) */
} v2cap;

/* ---- v2 async deep LA→PSRAM capture ----
   Like v2cap but for LA_CAPTURE: arm the iCE40, poll for completion in
   command_handler_poll(), then stream the trace back from PSRAM in chunks
   (bulk_begin_psram).  `bytes` = samples * 2. */
static struct {
    bool   active;
    int    conn_id;
    size_t bytes;
    bool   stop_dac;   /* HW-cut a concurrently-running DAC during this capture; free it after */
    uint32_t rate_hz;  /* ACHIEVED rate (whole divider, maybe burst-capped), reported as la_rate_hz */
    uint32_t chg_k;    /* > 0: a change capture (gw >= v50: above 12 MS/s, or a pre-trigger), 48 MHz / chg_k */
    uint32_t pre;      /* pre-trigger samples asked for (change capture only) */
} lacap;

/* ---- change capture: scan the event stream before the read-back ----
   One pass over the events in the LA region (on the poll, a few KB per call) finds END, its cause
   and the last tick, so the read-back knows the stream is whole, where the trigger is (a
   pre-trigger stream starts mid-way and is counted back from its last tick) and how many samples
   it really holds when it stopped early. */
static struct {
    bool     active;
    int      conn_id;
    size_t   samples;    /* post-t0 samples asked for */
    uint32_t k, pre, la_hz;
    uint32_t off, region;/* region bytes scanned so far / available */
    uint64_t t;          /* tick of the last event, from the first one in the region */
    bool     first, ended;
    uint32_t cause;      /* END's state: 0 done, 1 ring full, 2 region end */
    size_t   adc_n;      /* capture_dual: ADC samples sent ahead of the LA */
    uint32_t adc_hz;
    bool     b64;
} chgscan;

/* ---- sensor_la: an I2C instance's two pins, packed 4 samples per byte ----
   Armed by handle_sensor_la, completed on the poll: the DUT keeps talking to the emulated
   sensor while the pod waits (the gateware serves it and sm_poll keeps running), which is what
   fires the trigger.  With trigger "start" it is an LA change capture with a pre-trigger window,
   triggered on SDA falling (on an idle bus the first SDA fall is a START): the read-back scans the
   events once for the end tick (that places the trigger), then decodes them into the packed
   bytes.  With trigger "none" it is the raw deep-LA capture at once, repacked the same way.
   Either way the packed bytes go out through the bulk sender as before (adc_cmd_buf). */
static struct {
    bool     active;     /* armed: waiting for the capture to complete */
    bool     reading;    /* captured: scanning/decoding PSRAM (the bus is held) */
    int      conn_id;
    size_t   bytes;      /* packed output bytes (4 samples each) */
    uint8_t  sda_bit, scl_bit;   /* LA word bit of each pin (LA1..14 -> 0..13) */
    uint32_t k;          /* > 0: change capture at 48 MHz / k; 0: raw capture */
    uint32_t pre;        /* samples before the trigger (change capture) */
    uint32_t rate_hz;    /* achieved sample rate, reported as la_rate_hz */
    /* read-back */
    bool     decoding;   /* change capture: false = finding the end tick, true = decoding */
    uint32_t off, region;/* PSRAM bytes read so far / at most */
    uint32_t end;        /* where the stream ended (after END), from the first pass */
    uint64_t t;          /* tick of the last event, from the first one */
    bool     first;
    int64_t  base;       /* tick of sample 0 (before the stream's first event: negative) */
    size_t   out;        /* samples produced */
    unsigned state;      /* the LA word of the last event */
} sensla;

/* ---- v2 async unified simultaneous capture (CMD_CAPTURE 0x31) ----
   Arms the ADC + raw-LA producers off ONE trigger; command_handler_poll() reads
   BOTH regions back into adc_buf16 (ADC first, then the LA words) and streams the
   combined array with bulk_begin.  The server splits it at adc_samples. */
static struct {
    bool   active;
    int    conn_id;
    size_t adc_samples;
    size_t la_samples;
    float  adc_rate_hz;   /* ACHIEVED rates (24MHz/divider), not the requested ones — */
    float  la_rate_hz;    /* the server needs these for a correct, aligned timebase.   */
    bool   stop_dac;      /* HW-cut a concurrently-running DAC during this capture; free it after */
    bool   b64;           /* reply the ADC region as base64 (the default, see bulk.b64) */
    uint32_t chg_k;       /* > 0: the LA is a change capture (gw >= v50, LA above 12 MS/s) */
} dualcap;

/* ---- Resume support for a stalled capture_dual read-back ----
   The captured ADC+LA data lives in PSRAM (ADC_BASE / LA_BASE) until the NEXT capture
   overwrites it, so if the read-back stalls the host can RESUME from where it left off
   (`capture_read` below) instead of re-triggering — the samples are still there, no need to
   re-capture.  We remember the last completed capture's geometry + achieved rates here.
   Invalidated whenever a new capture arms (its regions get overwritten). */
static struct {
    bool     valid;
    size_t   adc_samples;
    size_t   la_samples;
    uint32_t adc_rate_hz;
    uint32_t la_rate_hz;
} last_cap;

/* ---- Poll-driven, sndbuf-paced bulk sample sender ----
   A capture/measure/test response is a JSON array of up to 4096 samples — far
   bigger than the ~5.8 KB TCP send buffer.  Blasting every chunk in one call
   overran it: tcp_write returned ERR_MEM and the connection got aborted
   mid-response.  Instead the array is delivered chunk-by-chunk across net_poll
   cycles, each chunk gated on the free send-buffer space (at_send_avail), so
   lwIP drains acked data between polls and the buffer is never overrun.  Only
   one bulk send is in flight at a time (the heavy gate guarantees it); the gate
   is released once the final chunk has been queued. */
static struct {
    bool     active;
    int      conn_id;
    size_t   total;       /* samples (or bytes, LA-byte path) to send */
    size_t   sent;        /* samples/bytes sent so far */
    bool     is16;        /* emit 16-bit values (2 B/sample) vs 8-bit */
    bool     from_psram;  /* read each chunk from PSRAM vs RAM */
    size_t   adc_samples; /* deep unified (from_psram && is16): the ADC/LA region
                             boundary — samples [0,adc_samples) come from the ADC PSRAM
                             region, the rest from the LA region.  0 for the other paths. */
    uint32_t adc_rate_hz; /* achieved rates (integer Hz, 0 = omit) reported in the */
    uint32_t la_rate_hz;  /* first reply chunk so the server can label the timebase */
    int      la_last;     /* LA run-length carry: last word emitted in the LA region
                             (-1 = none yet) so only TRANSITIONS go on the wire */
    bool     trig_present;/* this capture was triggered: the LAST chunk carries "trigger":{...} */
    la_trigger_t trig;
    bool     trig_fired;
    bool     b64;         /* dense 16-bit chunks carry "b64":"<base64url of little-endian
                             uint16>" instead of "data":[decimal,...] (see wants_b64) */
    uint32_t progress_ms; /* HAL_GetTick() of the last chunk the connection took */
    size_t   pre_i, pre_end; /* a resumed read-back: the samples of its region before the offset, which go
                             through the checksum first (bulk_check_skipped).  pre_end 0 = none */
    int32_t  pre_want;    /* the client's CRC-16 of the samples of that region it kept, -1 = not given */
    uint16_t pre_run;     /* ours of the same samples, as read now */
    /* LA change capture read-back (gw >= v50): the LA region holds 3-byte change events
       (ice40/src/la_change_capture.v), decoded here into the same la_edges frames a raw LA
       capture sends: sample i is the state at tick chg_base + i * chg_k (point sampling).  `sent` =
       samples already final. */
    bool     chg;
    bool     chg_hdr;     /* the first frame (with the metadata) went out */
    bool     chg_first;   /* the next event is t0 */
    bool     chg_done;    /* END read, or past `total` */
    uint32_t chg_k;
    uint32_t chg_off;     /* region byte offset of the next unread event */
    uint32_t chg_end;     /* region bytes: never read past them */
    uint16_t chg_n, chg_i;/* events buffered in psram_chunk: bytes held, bytes used */
    uint64_t chg_t;       /* tick of the last event */
    uint64_t chg_base;    /* tick of sample 0: sample i is the state at chg_base + i * chg_k */
    uint32_t chg_pre;     /* samples before the trigger (pre-trigger), reported as pre_samples */
    uint32_t chg_trunc;   /* 0, or why the stream stopped early (1 too busy, 2 memory full) */
    long     chg_pend_i;  /* edge held until the index moves on (-1 none): a later event in the */
    unsigned chg_pend_w;  /* same sample replaces it, so a sample shows its last state */
} bulk;

/* A client that stays connected but stops reading held the PSRAM bus and the busy gate for as
   long as it stayed connected (a dead tunnel's ring never drains either).  No progress for this
   long ends the send. */
#define BULK_STALL_MS 30000u

/* ---- compact dense read-back (base64, the default from firmware 4.0.0) ----
   Decimal JSON costs up to 6 B per 16-bit sample ("65535,") plus a snprintf per sample, and
   that text, not the capture, was the read-back bottleneck (2M ADC samples = ~12 MB).  Base64url
   (unpadded, RFC 4648 §5) of the raw little-endian words is 8/3 B per sample, a fixed cost, and
   stays inside the same newline-delimited JSON chunk, so the LAN socket, the USB console and the
   cloud tunnel all carry it unchanged.  Every reply uses it unless the request says "enc":"dec"
   (the decimal "data":[...] that was the default up to 3.10.13).  Only the dense region
   changes; LA run-length frames ("la_edges") are already compact and stay as they are. */
static bool wants_b64(const char *json) {
    char enc[8] = {0};
    return !(json_get_value(json, "enc", enc, sizeof(enc)) && strcmp(enc, "dec") == 0);
}
/* Worst-case first-chunk header: {"status":"ok","bits":16,"adc_sample_rate_hz":NNNNNNNNNN,
   "la_sample_rate_hz":NNNNNNNNNN,"b64":" is 105 B. */
#define BULK_B64_HEADER_MAX 112u

/* ---- capture trigger (gateware >= CAPTURE_TRIGGER_MIN_GW) -----------------
   A triggered capture's producers load on the arm but do not sample until the fabric sees
   the condition, so the completion poll alone cannot tell "still waiting" from "slow": that
   is what trigwait is for.  It runs the trigger_timeout_ms budget and aborts the capture
   with the `trigger timeout:` error when the condition never arrives.  trig_reply carries the
   outcome from the completing capture to the bulk reply that follows it. */
static struct {
    bool            active;
    int             conn_id;
    la_trigger_t    t;
    absolute_time_t deadline;     /* trigger_timeout_ms after the arm */
    absolute_time_t next_check;   /* TRIGGER_STATUS is an SPI read: don't do it every pass */
    bool            fired;
    char            sensor[40];   /* sensor_la: the instance whose SDA it waits on (BP0039); "" = BP0038 */
} trigwait;
#define TRIGWAIT_POLL_US  5000

static struct { bool present; la_trigger_t t; bool fired; } trig_reply;

/* The reply footer grows by ~46 B ("trigger":{"la":12,"edge":"falling","fired":true}) on a
   triggered capture; bulk_pump reserves that on top of its usual framing budget. */
/* A capture's send result (la_capture "send", command_handler_bus_send.c) rides the same frame. */
static char   bulk_send[BUS_SEND_RESULT_MAX + 16];
static size_t bulk_send_len;

static size_t bulk_footer_reserve(void) { return (bulk.trig_present ? 112u : 64u) + bulk_send_len; }

static int bulk_emit_trigger(char *buf, size_t cap) {
    int n = 0;
    if (bulk.trig_present)
        n = snprintf(buf, cap, ",\"trigger\":{\"la\":%u,\"edge\":\"%s\",\"fired\":%s}",
                     (unsigned)bulk.trig.la, la_edge_name(bulk.trig.edge),
                     bulk.trig_fired ? "true" : "false");
    if (bulk_send_len && n >= 0 && (size_t)n + bulk_send_len < cap) {
        memcpy(buf + n, bulk_send, bulk_send_len);
        n += (int)bulk_send_len;
        buf[n] = '\0';
    }
    bulk_send_len = 0;
    return n;
}

/* Attach the trigger the just-finished capture ran with (if any) to this reply. */
static void bulk_take_trigger(void) {
    bulk.trig_present  = trig_reply.present;
    bulk.trig          = trig_reply.t;
    bulk.trig_fired    = trig_reply.fired;
    trig_reply.present = false;
    bulk_send_len      = bus_send_take(bulk_send, sizeof(bulk_send));
}

/* Parse "trigger" / "trigger_timeout_ms" and, when present, gate on the gateware version and
   program SET_TRIGGER.  Call it AFTER the rest of the request validates and BEFORE the capture
   is armed — the fabric latches the trigger at the arm.  false = the error was already sent. */
static bool capture_trigger_program(int conn_id, const la_trigger_t *out, bool allow_pre);
static bool capture_trigger_begin(int conn_id, const char *json, la_trigger_t *out, bool allow_pre) {
    char err[LA_PINS_ERR_MAX];
    trig_reply.present = false;   /* a previous capture's outcome must never ride this reply */
    if (!la_trigger_parse(json, out, err, sizeof(err))) { send_error(conn_id, err); return false; }
    if (!out->present) return true;
    return capture_trigger_program(conn_id, out, allow_pre);
}

/* Gate a parsed (or built) trigger on the gateware version and program SET_TRIGGER. */
static bool capture_trigger_program(int conn_id, const la_trigger_t *out, bool allow_pre) {
    trig_reply.present = false;
    if (!gw_caps()->capture_trigger) {
        bp_err_gateware_too_old(conn_id, "capture triggers", CAPTURE_TRIGGER_MIN_GW);
        return false;
    }
    if (out->pre_samples && !allow_pre) {
        send_error(conn_id, "trigger pre_samples is only for la_capture");
        return false;
    }
    if (out->pre_samples && !gw_caps()->la_change) {
        bp_err_gateware_too_old(conn_id, "trigger pre_samples", LA_CHANGE_MIN_GW);
        return false;
    }
    if (fpga_set_trigger_pre(out->la, (uint8_t)out->edge, out->pre_samples != 0u) != 0) {
        send_error(conn_id, "could not arm the capture trigger (SPI)");
        return false;
    }
    return true;
}

/* The capture armed: start the timeout budget on top of its own completion deadline. */
static void capture_trigger_armed(int conn_id, const la_trigger_t *t) {
    if (!t->present) return;
    trigwait.sensor[0]  = '\0';   /* the generic trigger timeout (BP0038) unless the caller names a sensor */
    trigwait.active     = true;
    trigwait.conn_id    = conn_id;
    trigwait.t          = *t;
    trigwait.fired      = false;
    trigwait.deadline   = make_timeout_time_ms(t->timeout_ms);
    trigwait.next_check = make_timeout_time_us(TRIGWAIT_POLL_US);
    fpga_capture_extend_deadline_ms(t->timeout_ms);
}

/* Arming failed: drop the trigger we already programmed so the next capture is untriggered. */
static void capture_trigger_cancel(const la_trigger_t *t) {
    if (t->present) (void)fpga_set_trigger(0u, 0u);
}

/* The capture ended (completed or failed): stage "trigger":{...} for the reply and turn the
   fabric trigger off, so a later untriggered capture is unaffected. */
static void capture_trigger_done(void) {
    if (!trigwait.active) return;
    uint8_t st = 0;
    if (!trigwait.fired && fpga_trigger_status(&st) == 0 && (st & TRIGGER_STATUS_FIRED))
        trigwait.fired = true;
    trig_reply.present = true;
    trig_reply.t       = trigwait.t;
    trig_reply.fired   = trigwait.fired;
    trigwait.active    = false;
    (void)fpga_set_trigger(0u, 0u);
}

/* True while any async capture path owns the shared buffers: a v2 PSRAM
   capture/measure (v2cap), a deep LA→PSRAM capture (lacap), a unified capture
   (dualcap), or a paced bulk send (bulk). */
/* A timed sequence's capture (seq_cap.h) from its arm to its end. */
static struct { bool active; } seqcap;

bool capture_busy(void) {
    return v2cap.active || lacap.active || chgscan.active || dualcap.active || sensla.active ||
           sensla.reading || bulk.active || seqcap.active;
}

/* Scratch for one PSRAM-sourced chunk (deep LA capture read-back).  Sized to one
   bulk chunk so the readback streams straight from PSRAM without a giant RAM
   buffer; the PSRAM bus is held for the whole send (released on completion). */
static uint8_t psram_chunk[CHUNK_SAMPLES];
/* 16-bit scratch for the deep unified capture read-back (one chunk of ADC/LA words
   pulled from PSRAM before formatting).  Separate from the byte-oriented psram_chunk
   used by the deep-LA path. */
static uint16_t psram_chunk16[CHUNK_SAMPLES];

static void bulk_begin(int conn_id, size_t total, bool is16) {
    bulk.active      = true;
    bulk.pre_i = bulk.pre_end = 0u;
    bulk.progress_ms = HAL_GetTick();
    bulk.conn_id     = conn_id;
    bulk.total       = total;
    bulk.sent        = 0;
    bulk.is16        = is16;
    bulk.from_psram  = false;
    bulk.adc_samples = 0;
    bulk.adc_rate_hz = 0;   /* default: omit; a rate-aware caller sets these after */
    bulk.la_rate_hz  = 0;
    bulk.b64         = false;   /* the caller sets it after (wants_b64: base64 unless "enc":"dec") */
    bulk.chg         = false;
    bulk_take_trigger();
}

/* Deep unified capture: stream the combined 16-bit result straight from PSRAM —
   adc_samples ADC samples from the ADC region, then la_samples LA words from the LA
   region — chunk-by-chunk.  The shared bus must already be held (fpga_capture_psram_wait
   grabbed it); bulk_pump releases it on completion.  Wire format is identical to the old
   combined adc_buf16 stream (is16, ADC then LA), so the server split at adc_samples is
   unchanged — only the source (chunked PSRAM vs one big SRAM read) differs. */
static void bulk_begin_capture16(int conn_id, size_t adc_samples, size_t la_samples) {
    bulk.active      = true;
    bulk.pre_i = bulk.pre_end = 0u;
    bulk.progress_ms = HAL_GetTick();
    bulk.conn_id     = conn_id;
    bulk.total       = adc_samples + la_samples;
    bulk.sent        = 0;
    bulk.is16        = true;
    bulk.from_psram  = true;
    bulk.adc_samples = adc_samples;
    bulk.adc_rate_hz = 0;
    bulk.la_rate_hz  = 0;
    bulk.la_last     = -1;   /* LA region streams transitions; first LA sample is an edge */
    bulk.b64         = false;
    bulk.chg         = false;
    bulk_take_trigger();
}

/* RESUME a capture_dual read-back from `offset` (global sample index): stream the SAME
   PSRAM data from offset..end.  The shared bus must already be held.  offset>0 makes
   bulk_pump use the "chunk" framing (no metadata header) — the server already has the
   rates/geometry from the first attempt and just appends this tail. */
static void bulk_begin_capture16_resume(int conn_id, size_t offset, int32_t crc) {
    bulk.active      = true;
    bulk.progress_ms = HAL_GetTick();
    bulk.conn_id     = conn_id;
    bulk.total       = last_cap.adc_samples + last_cap.la_samples;
    bulk.sent        = offset;
    bulk.is16        = true;
    bulk.from_psram  = true;
    bulk.adc_samples = last_cap.adc_samples;
    bulk.adc_rate_hz = last_cap.adc_rate_hz;
    bulk.la_rate_hz  = last_cap.la_rate_hz;
    bulk.la_last     = -1;   /* re-reading LA from `offset`: emit its first sample as an edge */
    const bool la    = offset >= last_cap.adc_samples;
    bulk.pre_i       = la ? last_cap.adc_samples : 0u;
    bulk.pre_want    = bulk.pre_i < offset ? crc : -1;
    bulk.pre_run     = 0xFFFFu;
    bulk.pre_end     = bulk.pre_want >= 0 || cap_crc_known(la ? CAP_CRC_LA : CAP_CRC_ADC) ? offset : 0u;
    bulk.trig_present = false;   /* a resume is a read-back, not a capture: no trigger outcome */
    bulk.b64         = false;
    bulk.chg         = false;
}


/* Stream an LA change capture: `samples` from tick `base` at 48 MHz / k, decoded from the events in
   the first `region` bytes of the LA region, after `adc_n` dense ADC samples (capture_dual; 0 for
   la_capture).  The shared bus must already be held. */
static void bulk_begin_la_changes(int conn_id, size_t adc_n, size_t samples, uint32_t k, uint32_t region,
                                  uint64_t base, uint32_t pre, uint32_t trunc) {
    bulk_begin_capture16(conn_id, adc_n, samples);
    bulk.chg        = true;
    bulk.chg_hdr    = adc_n > 0;          /* capture_dual: the ADC frames carried the metadata */
    bulk.chg_first  = true;
    bulk.chg_done   = false;
    bulk.chg_k      = k;
    bulk.chg_off    = 0;
    bulk.chg_end    = region;
    bulk.chg_n      = 0;
    bulk.chg_i      = 0;
    bulk.chg_t      = 0;
    bulk.chg_base   = base;
    bulk.chg_pre    = pre;
    bulk.chg_trunc  = trunc;
    bulk.chg_pend_i = -1;
}

/* One la_edges frame of a change capture read-back.  Returns false when the connection died
   (the caller returns), true otherwise. */
/* A change stream's events up to `off` were fed to cap_crc; they end at `end` (after END, 0 = where off is).
   Feeds what is left and the unused half of the last 6-byte word: true = not what the FPGA stored.
   Events past the last sample are at most one 256-tick unit: more left means a damaged event. */
static bool chg_stream_bad(uint32_t off, uint32_t end) {
    uint8_t b[96];
    end = (end + 5u) / 6u * 6u;
    if (end - off > 2048u) return true;
    while (off < end) {
        const uint32_t n = end - off < sizeof(b) ? end - off : (uint32_t)sizeof(b);
        if (fpga_la_psram_read(off, b, n) != 0) return true;
        cap_crc_feed(CAP_CRC_LA, off, b, n);
        off += n;
    }
    return cap_crc_bad(CAP_CRC_LA, end);
}

/* End the read-back with an error: `bad` = it does not match the FPGA's checksum (BP0129), else it did
   not work at all (BP0126). */
static void bulk_fail(int conn, bool bad) {
    LOG_E("[cmd] PSRAM read-back failed at %u/%u\n", (unsigned)bulk.sent, (unsigned)bulk.total);
    bulk.active = false;
    fpga_capture_psram_release();
    if (bad) bp_err_capture_corrupted(conn);
    else     bp_err_capture_failed(conn);
    heavy_release(conn);
}

static bool bulk_pump_changes(int conn, size_t avail) {
    int pos = 0;
    size_t la_total = bulk.total - bulk.adc_samples;    /* LA indices are LA-relative, as in capture_dual */
    if (!bulk.chg_hdr) {
        pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "{\"status\":\"ok\",\"bits\":16,");
        if (bulk.la_rate_hz)
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"la_sample_rate_hz\":%lu,", (unsigned long)bulk.la_rate_hz);
        if (bulk.chg_pre)
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"pre_samples\":%lu,", (unsigned long)bulk.chg_pre);
        if (bulk.chg_trunc)
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"truncated\":\"%s\",",
                            bulk.chg_trunc == 1 ? "busy" : "memory");
        pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"la\":true,\"la_edges\":[");
    } else {
        pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "{\"status\":\"chunk\",\"la\":true,\"la_edges\":[");
    }
    size_t limit = sizeof(chunk_buf);
    if (avail < limit) limit = avail;
    limit -= 56 + (bulk.trig_present ? 48u : 0u) + 24u;   /* footer + trigger + the final flush */
    bool first = true;
    int  reads = 0;
#define CHG_EMIT(i, w) do { \
        pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "%s[%lu,%u]", \
                        first ? "" : ",", (unsigned long)(i), (unsigned)(w)); \
        first = false; bulk.la_last = (int)(w); } while (0)
    while (!bulk.chg_done && (size_t)pos + 24u <= limit) {
        if (bulk.chg_i >= bulk.chg_n) {
            if (reads == 8) break;                          /* bound the work per frame */
            uint32_t left = bulk.chg_end - bulk.chg_off;
            if (left < 3u) { bulk.chg_done = true; break; }
            uint32_t n = left < 255u ? left : 255u;         /* 85 events in psram_chunk */
            n -= n % 3u;
            if (fpga_la_psram_read(bulk.chg_off, psram_chunk, n) != 0) {
                bulk_fail(conn, false);
                return false;
            }
            cap_crc_feed(CAP_CRC_LA, bulk.chg_off, psram_chunk, n);
            bulk.chg_n = (uint16_t)n;
            bulk.chg_i = 0;
            reads++;
        }
        const uint8_t *b = &psram_chunk[bulk.chg_i];
        bulk.chg_i   += 3u;
        bulk.chg_off += 3u;
        uint32_t e = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16);
        uint32_t d = e >> 14;
        unsigned w = e & 0x3FFFu;
        if (bulk.chg_first)  bulk.chg_first = false;            /* t0: delta 0, the state at t0 */
        else if (d == 0u)  { bulk.chg_done = true; break; }     /* END */
        else                 bulk.chg_t += d;
        /* sample i is the state at tick base + i*k: an event at t shows from the first sample at or
           after it, and every event up to base belongs to sample 0 */
        uint64_t idx = bulk.chg_t <= bulk.chg_base ? 0u
                     : (bulk.chg_t - bulk.chg_base + bulk.chg_k - 1u) / bulk.chg_k;
        if (idx >= la_total) { bulk.chg_done = true; break; }
        if (bulk.chg_pend_i >= 0 && (uint64_t)bulk.chg_pend_i != idx) {
            if ((unsigned)bulk.la_last != bulk.chg_pend_w || bulk.la_last < 0)
                CHG_EMIT(bulk.chg_pend_i, bulk.chg_pend_w);
            bulk.sent = bulk.adc_samples + (size_t)idx;         /* LA samples before idx are final */
        }
        bulk.chg_pend_i = (long)idx;
        bulk.chg_pend_w = w;
    }
    if (bulk.chg_done && chg_stream_bad(bulk.chg_off + bulk.chg_n - bulk.chg_i, bulk.chg_end)) {
        bulk_fail(conn, true);
        return false;
    }
    if (bulk.chg_done) {
        if (bulk.chg_pend_i >= 0 && ((unsigned)bulk.la_last != bulk.chg_pend_w || bulk.la_last < 0))
            CHG_EMIT(bulk.chg_pend_i, bulk.chg_pend_w);
        bulk.chg_pend_i = -1;
        bulk.sent = bulk.total;
    }
#undef CHG_EMIT
    bool last = bulk.chg_done;
    pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "],\"la_upto\":%u",
                    (unsigned)(bulk.sent - bulk.adc_samples));
    if (last) pos += bulk_emit_trigger(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos);
    pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, ",\"more\":%s}\n", last ? "false" : "true");
    if (at_send_data(conn, (const uint8_t *)chunk_buf, (size_t)pos) != 0) {
        LOG_E("[cmd] read-back send failed at %u/%u — conn %d dropped\n", (unsigned)bulk.sent, (unsigned)bulk.total, conn);
        bulk.active = false;
        fpga_capture_psram_release();
        heavy_release(conn);
        at_close_connection(conn);
        return false;
    }
    bulk.chg_hdr = true;
    return true;
}

/* The FPGA's checksum covers a whole region, so a read-back resumed at an offset reads the region's
   samples before it once more, only to check them.  They are good in the PSRAM then, but the client may
   have got a wrong one before it was cut off: with "crc" it says what it kept.  About a second for the largest capture, in steps of
   20 ms so the worker keeps its other promises.  false = not done yet, or the read-back failed. */
#define BULK_CHECK_STEP_MS 20u
static bool bulk_check_skipped(void) {
    const uint32_t t0 = HAL_GetTick();
    while (bulk.pre_i < bulk.pre_end) {
        const bool la = bulk.pre_i >= bulk.adc_samples;
        size_t n = bulk.pre_end - bulk.pre_i;
        if (n > CHUNK_SAMPLES) n = CHUNK_SAMPLES;
        if (fpga_capture_psram_read16(bulk.pre_i, psram_chunk16, n, bulk.adc_samples) != 0) { bulk_fail(bulk.conn_id, false); return false; }
        cap_crc_feed(la ? CAP_CRC_LA : CAP_CRC_ADC, (uint32_t)((bulk.pre_i - (la ? bulk.adc_samples : 0u)) * 2u),
                     psram_chunk16, (uint32_t)(n * 2u));
        if (bulk.pre_want >= 0) bulk.pre_run = cap_crc16(bulk.pre_run, (const uint8_t *)psram_chunk16, (uint32_t)(n * 2u));
        bulk.pre_i += n;
        bulk.progress_ms = HAL_GetTick();
        if (HAL_GetTick() - t0 >= BULK_CHECK_STEP_MS) break;
    }
    if (bulk.pre_i < bulk.pre_end) return false;
    if (bulk.pre_end && bulk.pre_want >= 0 && bulk.pre_run != (uint16_t)bulk.pre_want) { bulk_fail(bulk.conn_id, true); return false; }
    bulk.pre_end = 0u;
    return true;
}

static void bulk_pump(void) {
    if (!bulk.active) return;
    int conn = bulk.conn_id;
    if (!bulk_check_skipped()) return;

    while (bulk.sent < bulk.total) {
        /* Pace against the TCP send buffer: reserve ~64 bytes for the JSON
           framing and budget up to 7 bytes per sample ("65535,").  If it is
           nearly full, stop and resume next poll once lwIP has drained acks. */
        size_t avail = at_send_avail(conn);
        if (avail < 96) {
            if (HAL_GetTick() - bulk.progress_ms > BULK_STALL_MS) {
                LOG_W("[cmd] bulk send stalled %lu ms on conn %d at %lu/%lu: ending it\n",
                      (unsigned long)BULK_STALL_MS, conn,
                      (unsigned long)bulk.sent, (unsigned long)bulk.total);
                bulk.active = false;
                if (bulk.from_psram) fpga_capture_psram_release();
                heavy_release(conn);
                at_close_connection(conn);   /* the reply is incomplete: drop the connection */
            }
            return;
        }
        bulk.progress_ms = HAL_GetTick();

        if (bulk.chg && bulk.sent >= bulk.adc_samples) {
            if (avail < 200) return;
            if (!bulk_pump_changes(conn, avail)) return;
            continue;
        }

        /* ---- LA region of a deep unified capture: stream TRANSITIONS (run-length) ----
           Digital lanes are mostly static, so sending one (index,word) pair per CHANGE
           instead of one word per sample slashes the data over the tunnel.  The ADC region
           (below) stays dense.  Server reassembles via `la_edges`/`la_upto`. */
        if (bulk.is16 && bulk.from_psram && bulk.sent >= bulk.adc_samples) {
            if (avail < 200) return;   /* header + >=1 edge + footer must fit this send */
            size_t la_remaining = bulk.total - bulk.sent;
            size_t to_read = la_remaining < CHUNK_SAMPLES ? la_remaining : CHUNK_SAMPLES;
            if (fpga_capture_psram_read16(bulk.sent, psram_chunk16, to_read, bulk.adc_samples) != 0) {
                bulk_fail(conn, false);
                return;
            }
            size_t la_base = bulk.sent - bulk.adc_samples;   /* LA-relative index of psram_chunk16[0] */
            int pos = 0;
            if (bulk.sent == 0) {
                /* adc_samples==0 (LA-only unified capture): first chunk still carries metadata. */
                pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "{\"status\":\"ok\",\"bits\":16,");
                if (bulk.adc_rate_hz)
                    pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"adc_sample_rate_hz\":%lu,", (unsigned long)bulk.adc_rate_hz);
                if (bulk.la_rate_hz)
                    pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"la_sample_rate_hz\":%lu,", (unsigned long)bulk.la_rate_hz);
                pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"la\":true,\"la_edges\":[");
            } else {
                pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "{\"status\":\"chunk\",\"la\":true,\"la_edges\":[");
            }
            /* Cap the output at whichever of the format buffer / TCP send buffer is smaller,
               minus a reserve for the "],\"la_upto\":NNNNNNNNNN,\"more\":false}\n" footer. */
            size_t limit = sizeof(chunk_buf);
            if (avail < limit) limit = avail;
            limit -= 56 + (bulk.trig_present ? 48u : 0u);
            int    la_last = bulk.la_last;
            bool   first   = true;
            size_t covered = 0;
            for (size_t i = 0; i < to_read; i++) {
                unsigned w = psram_chunk16[i];
                if (la_last < 0 || (unsigned)la_last != w) {
                    if ((size_t)pos + 24 > limit) break;   /* edge won't fit — end frame BEFORE sample i */
                    pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                                    "%s[%u,%u]", first ? "" : ",", (unsigned)(la_base + i), w);
                    first = false;
                    la_last = (int)w;
                }
                covered = i + 1;
            }
            bulk.la_last = la_last;
            size_t la_upto = la_base + covered;
            bool   last    = (bulk.sent + covered >= bulk.total);
            cap_crc_feed(CAP_CRC_LA, (uint32_t)(la_base * 2u), psram_chunk16, (uint32_t)(covered * 2u));
            if (last && cap_crc_bad(CAP_CRC_LA, (uint32_t)(la_upto * 2u))) { bulk_fail(conn, true); return; }
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                            "],\"la_upto\":%u", (unsigned)la_upto);
            if (last) pos += bulk_emit_trigger(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos);
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                            ",\"more\":%s}\n", last ? "false" : "true");
            if (at_send_data(conn, (const uint8_t *)chunk_buf, (size_t)pos) != 0) {
                LOG_E("[cmd] read-back send failed at %u/%u — conn %d dropped\n", (unsigned)bulk.sent, (unsigned)bulk.total, conn);
                bulk.active = false;
                fpga_capture_psram_release();
                heavy_release(conn);
                at_close_connection(conn);
                return;
            }
            bulk.sent += covered;
            continue;
        }

        size_t reserve = bulk_footer_reserve();
        size_t room;                               /* samples that fit right now */
        if (bulk.b64 && bulk.is16) {
            /* 2 B/sample -> 8/3 chars: whole samples in (avail - framing) chars. */
            if (avail <= reserve + BULK_B64_HEADER_MAX + 8) return;
            room = (avail - reserve - BULK_B64_HEADER_MAX) * 3u / 8u;
        } else {
            if (avail <= reserve + 7) return;
            room = (avail - reserve) / 7;
        }
        if (room == 0) return;
        size_t remaining  = bulk.total - bulk.sent;
        size_t this_chunk = remaining < CHUNK_SAMPLES ? remaining : CHUNK_SAMPLES;
        if (this_chunk > room) this_chunk = room;
        /* Deep unified capture: a chunk must not straddle the ADC/LA region boundary,
           since the two live in different PSRAM regions. */
        if (bulk.from_psram && bulk.is16 &&
            bulk.sent < bulk.adc_samples && bulk.sent + this_chunk > bulk.adc_samples)
            this_chunk = bulk.adc_samples - bulk.sent;
        bool last = (bulk.sent + this_chunk >= bulk.total);

        /* Pull this chunk out of PSRAM (the bus is held for the whole send) into a
           scratch buffer before formatting.  Two PSRAM modes: the deep unified capture
           reads 16-bit samples spanning the ADC then LA regions; the deep-LA path reads
           raw bytes from the LA region. */
        if (bulk.from_psram) {
            int rc = bulk.is16
                ? fpga_capture_psram_read16(bulk.sent, psram_chunk16, this_chunk, bulk.adc_samples)
                : fpga_la_psram_read((uint32_t)bulk.sent, psram_chunk, (uint32_t)this_chunk);
            if (rc != 0) {
                bulk_fail(conn, false);
                return;
            }
            const uint32_t upto = (uint32_t)(bulk.sent + this_chunk);
            if (bulk.is16) {   /* the ADC region: the LA's words went out above */
                cap_crc_feed(CAP_CRC_ADC, (uint32_t)(bulk.sent * 2u), psram_chunk16, (uint32_t)(this_chunk * 2u));
                if (upto == bulk.adc_samples && cap_crc_bad(CAP_CRC_ADC, upto * 2u)) { bulk_fail(conn, true); return; }
            } else {
                cap_crc_feed(CAP_CRC_LA, (uint32_t)bulk.sent, psram_chunk, (uint32_t)this_chunk);
                if (last && cap_crc_bad(CAP_CRC_LA, upto)) { bulk_fail(conn, true); return; }
            }
        }

        int pos = 0;
        if (bulk.sent == 0) {
            /* First chunk carries the reply metadata: bits + the ACHIEVED sample
               rate(s). Integer Hz via %lu — nano printf has no float. */
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                            "{\"status\":\"ok\",%s", bulk.is16 ? "\"bits\":16," : "");
            if (bulk.adc_rate_hz)
                pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                                "\"adc_sample_rate_hz\":%lu,", (unsigned long)bulk.adc_rate_hz);
            if (bulk.la_rate_hz)
                pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                                "\"la_sample_rate_hz\":%lu,", (unsigned long)bulk.la_rate_hz);
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                            (bulk.b64 && bulk.is16) ? "\"b64\":\"" : "\"data\":[");
        } else {
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                            (bulk.b64 && bulk.is16) ? "{\"status\":\"chunk\",\"b64\":\""
                                                    : "{\"status\":\"chunk\",\"data\":[");
        }
        if (bulk.b64 && bulk.is16) {
            /* The words are already little-endian in memory (Cortex-M33), so encode them as is. */
            const uint16_t *w = bulk.from_psram ? psram_chunk16 : &adc_buf16[bulk.sent];
            pos += (int)b64url_encode((const uint8_t *)w, this_chunk * 2u,
                                      chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos);
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "\"");
        } else {
            for (size_t i = 0; i < this_chunk; i++) {
                unsigned v = bulk.from_psram ? (bulk.is16 ? psram_chunk16[i] : psram_chunk[i])
                           : bulk.is16       ? adc_buf16[bulk.sent + i]
                                             : adc_cmd_buf[bulk.sent + i];
                pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                                "%u%s", v, (i < this_chunk - 1) ? "," : "");
            }
            pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos, "]");
        }
        if (last) pos += bulk_emit_trigger(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos);
        pos += snprintf(chunk_buf + pos, sizeof(chunk_buf) - (size_t)pos,
                        ",\"more\":%s}\n", last ? "false" : "true");

        if (at_send_data(conn, (const uint8_t *)chunk_buf, (size_t)pos) != 0) {
            LOG_E("[cmd] read-back send failed at %u/%u — conn %d dropped\n",
                  (unsigned)bulk.sent, (unsigned)bulk.total, conn);
            bulk.active = false;          /* connection died — drop it */
            if (bulk.from_psram) fpga_capture_psram_release();
            heavy_release(conn);
            at_close_connection(conn);
            return;
        }
        bulk.sent += this_chunk;
    }

    LOG_D("[cmd] read-back complete: %u %s sent over websocket\n",
          (unsigned)bulk.total, bulk.is16 ? "samples" : "bytes");
    bulk.active = false;                  /* all chunks queued */
    if (bulk.from_psram) fpga_capture_psram_release();
    heavy_release(conn);
}

/* A change capture's end: the error that tells the user why it failed, the bus and the gate freed. */
/* A capture that ended without data. An overflow (STATUS bit 5: the PSRAM could not take the
   samples as fast as they came) says what ran and what to change, instead of BP0126. */
static void send_capture_failed(int cid, uint32_t adc_hz, uint32_t la_hz) {
    if (signal_engine_last_cap_corrupted()) { bp_err_capture_corrupted(cid); return; }
    if (!signal_engine_last_cap_overflowed()) { bp_err_capture_failed(cid); return; }
    bp_err_capture_overflowed(cid, (int32_t)(la_hz / 1000u), (int32_t)(adc_hz / 1000u));   /* BP0071 */
}

/* The EMI test build's `emi readback off` (emi_test.h): the EMI loop's capture ends with its data
   in the PSRAM and a short reply, without the STM32's read-back over the bus, so a scan can tell
   the read-back's emissions from the capture's. Takes the bus and gate back like a read-back's end.
   The data stays where it is; capture_read does not resume it (last_cap is cleared). */
#if defined(BENCHPOD_EMI_TEST)
static bool emi_skip_readback(int cid, size_t adc_n, size_t la_n) {
    if (cid != CH_EMI_CONN || emi_test_readback_on()) return false;
    last_cap.valid = false;
    fpga_capture_psram_release();
    trig_reply.present = false;
    char payload[80];
    snprintf(payload, sizeof(payload), "{\"adc_samples\":%u,\"la_samples\":%u,\"read_back\":false}",
             (unsigned)adc_n, (unsigned)la_n);
    send_ok_str(cid, payload);
    heavy_release(cid);
    return true;
}
#else
static inline bool emi_skip_readback(int cid, size_t adc_n, size_t la_n) {
    (void)cid; (void)adc_n; (void)la_n;
    return false;
}
#endif

#define DUAL_LA_RAW_MAX_HZ 8.0e6f   /* raw LA ceiling with the ADC in the same capture on gateware
                                       before v53 (24 MHz / 3): the PSRAM writer starved the ADC FIFO
                                       at 12 MS/s, at every depth and ADC rate (fixed in v53:
                                       gw_caps()->dual_la_full_rate) */

/* The fastest raw LA a capture runs: 12 MS/s, or 8 MS/s with ADC samples on gateware before v53. */
static float la_raw_ceiling(bool with_adc) {
    return (with_adc && !gw_caps()->dual_la_full_rate) ? DUAL_LA_RAW_MAX_HZ : LA_RAW_MAX_HZ;
}

/* "3.4" for 3428571 Hz (newlib-nano's printf has no %f). */
static void fmt_mhz(char *buf, size_t n, float hz) {
    const unsigned long k = (unsigned long)lroundf(hz / 100000.0f);   /* tenths of a MHz */
    snprintf(buf, n, "%lu.%lu", k / 10u, k % 10u);
}

/* An explicit raw-LA rate (12 MS/s and below) is refused when the capture cannot run at it, rather
   than slowed down: above the ceiling (la_raw_ceiling: 12 MS/s, 8 with the ADC before gw v53), or a depth
   the burst buffer cannot take at that rate. The reply names both ways out. No rate (req_hz 0)
   always fits: la_psram_plan picks the fastest rate that does. */
static bool la_rate_fits(int conn_id, size_t samples, float req_hz, bool with_adc) {
    if (req_hz <= 0.0f) return true;
    const float ceiling = la_raw_ceiling(with_adc);
    char req[12], top[12];
    fmt_mhz(req, sizeof(req), req_hz);
    if (req_hz > ceiling * 1.001f) {
        /* the fastest that fits this depth under the ceiling */
        fmt_mhz(top, sizeof(top), (float)la_psram_plan(FPGA_HFOSC_HZ, (uint32_t)samples, ceiling).rate_hz);
        char cap[12];
        fmt_mhz(cap, sizeof(cap), ceiling);
        bp_err_la_rate_above_ceiling(conn_id, req, cap, top, (int32_t)samples);   /* BP0068 */
        return false;
    }
    const la_plan_t plan = la_psram_plan(FPGA_HFOSC_HZ, (uint32_t)samples, req_hz);
    if (!plan.capped) return true;
    const uint32_t most = la_psram_max_samples_at(FPGA_HFOSC_HZ, req_hz, (uint32_t)samples);
    fmt_mhz(top, sizeof(top), (float)plan.rate_hz);
    bp_err_la_rate_too_deep(conn_id, req, (int32_t)samples, (int32_t)most, top);   /* BP0069 */
    return false;
}

/* samples outside 1..max: BP0067. `why` (a deep capture's limit at this rate) only goes to the
   log. */
static void send_samples_range(int conn_id, unsigned long max, const char *why) {
    if (why) LOG_D("[cmd] samples out of range: 1 to %lu%s\n", max, why);
    bp_err_samples_out_of_range(conn_id, (int32_t)max);
}

static const char k_unread[] = "";   /* why: the PSRAM could not be read, BP0126.  NULL: its data is damaged, BP0129 */
static void send_why(int cid, const char *why) {
    if (!why)        bp_err_capture_corrupted(cid);
    else if (!*why)  bp_err_capture_failed(cid);
    else             send_error(cid, why);
}
static void chgscan_fail(const char *why) {
    char msg[240];
    if (why && *why) { snprintf(msg, sizeof(msg), "la capture failed: %s", why); why = msg; }
    chgscan.active = false;
    fpga_capture_psram_release();
    trig_reply.present = false;
    send_why(chgscan.conn_id, why);
    heavy_release(chgscan.conn_id);
}

/* The trigger channel's level (bit `bit` of the event state) at ticks trig - 2 and trig - 1, from a
   second pass over the start of the stream.  Bounded: a pre-trigger stream holds at most the ring's
   newest pre-trigger words before the trigger.  -1 (both unknown) on a read error. */
static int chgscan_levels_before(uint64_t trig, unsigned bit, int *m2, int *m1) {
    uint64_t t = 0;
    uint32_t st = 0, off = 0;
    bool first = true;
    *m2 = *m1 = -1;
    if (trig < 2u) return -1;
    while (off + 3u <= chgscan.off) {
        uint32_t n = chgscan.off - off;
        if (n > 255u) n = 255u;
        n -= n % 3u;
        if (fpga_la_psram_read(off, psram_chunk, n) != 0) { *m2 = *m1 = -1; return -1; }
        for (uint32_t i = 0; i + 3u <= n; i += 3u) {
            uint32_t e = (uint32_t)psram_chunk[i] | ((uint32_t)psram_chunk[i + 1] << 8) |
                         ((uint32_t)psram_chunk[i + 2] << 16);
            uint32_t d = e >> 14, s = e & 0x3FFFu;
            if (first) { first = false; st = s; continue; }  /* t = 0: the state at the stream start */
            if (d == 0u) goto end;                           /* END */
            uint64_t te = t + d;                             /* this event's tick */
            if (*m2 < 0 && te > trig - 2u) *m2 = (int)((st >> bit) & 1u);
            if (te > trig - 1u) { *m1 = (int)((st >> bit) & 1u); return 0; }
            t = te;
            st = s;
        }
        off += n;
    }
end:
    if (*m2 < 0) *m2 = (int)((st >> bit) & 1u);
    *m1 = (int)((st >> bit) & 1u);
    return 0;
}

/* Scan a few KB of the change stream per poll; at END check it and start the read-back. */
static void chgscan_step(void) {
    for (int reads = 0; reads < 16 && !chgscan.ended; reads++) {
        uint32_t left = chgscan.region - chgscan.off;
        if (left < 3u) break;
        uint32_t n = left < 255u ? left : 255u;
        n -= n % 3u;
        if (fpga_la_psram_read(chgscan.off, psram_chunk, n) != 0) {
            chgscan_fail(k_unread);
            return;
        }
        const uint32_t from = chgscan.off;
        for (uint32_t i = 0; i + 3u <= n; i += 3u) {
            uint32_t e = (uint32_t)psram_chunk[i] | ((uint32_t)psram_chunk[i + 1] << 8) |
                         ((uint32_t)psram_chunk[i + 2] << 16);
            uint32_t d = e >> 14;
            chgscan.off += 3u;
            if (chgscan.first) { chgscan.first = false; continue; }   /* t = 0: the stream's first event */
            if (d == 0u) { chgscan.ended = true; chgscan.cause = e & 0x3FFFu; break; }
            chgscan.t += d;
        }
        cap_crc_feed(CAP_CRC_LA, from, psram_chunk, chgscan.off - from);
    }
    if (!chgscan.ended && chgscan.region - chgscan.off >= 3u) return;   /* more next poll */

    char why[200];
    uint32_t k = chgscan.k, mhz10 = chgscan.la_hz / 100000u;
    uint64_t post = (uint64_t)signal_engine_la_change_units() * LA_CHANGE_UNIT_TICKS;
    if (!chgscan.ended) { chgscan_fail(NULL); return; }
    if (chgscan.cause == 0u && signal_engine_last_cap_overflowed()) {
        chgscan_fail(k_unread);
        return;
    }
    if (chg_stream_bad(chgscan.off, chgscan.off)) { chgscan_fail(NULL); return; }
    uint64_t base = 0;
    uint32_t pre = 0, trunc = 0;
    size_t   total = chgscan.samples;
    if (chgscan.cause == 0u) {
        /* whole: the last event is on the last tick after t0 */
        if (chgscan.t + 1u < post || (chgscan.pre == 0u && chgscan.t + 1u != post)) {
            chgscan_fail(NULL);
            return;
        }
        uint64_t trig = chgscan.t + 1u - post;               /* t0 (0 without a pre-trigger) */
        if (chgscan.pre && trig_reply.present && trig_reply.t.la >= 1u) {
            /* The trigger is seen at 24 MHz and the samples are 48 MHz: move it to the edge's own
               sample when the edge fell in the first half of the clk period (la_change_trigger_tick). */
            int m2, m1;
            if (chgscan_levels_before(trig, (unsigned)trig_reply.t.la - 1u, &m2, &m1) == 0)
                trig = la_change_trigger_tick(trig, (uint8_t)trig_reply.t.edge, m1, m2);
        }
        if (chgscan.pre) {
            uint64_t avail = trig / k;
            pre = avail < chgscan.pre ? (uint32_t)avail : chgscan.pre;
        }
        base  = trig - (uint64_t)pre * k;
        total = chgscan.samples + pre;
    } else {
        snprintf(why, sizeof(why), chgscan.cause == 1u
                 ? "the signals changed faster than the pod can store at %lu.%lu MS/s (about 6 million changes per "
                   "second, all channels together); capture at 12 MS/s or lower"
                 : "the changes filled the free capture memory at %lu.%lu MS/s; capture fewer samples or at a lower rate",
                 (unsigned long)(mhz10 / 10u), (unsigned long)(mhz10 % 10u));
        if (chgscan.pre) { chgscan_fail(why); return; }      /* the trigger can't be placed */
        uint64_t have = chgscan.t / k + 1u;                  /* samples up to the last event */
        if (have < total) total = (size_t)have;
        trunc = chgscan.cause == 1u ? 1u : 2u;
        LOG_W("[cmd] la_capture: stopped early (%s): returning %u of %u samples\n",
              trunc == 1u ? "too busy" : "memory full", (unsigned)total, (unsigned)chgscan.samples);
    }
    chgscan.active = false;
    LOG_D("[cmd] la_capture: change capture ready (%u samples%s), streaming...\n",
          (unsigned)total, pre ? " incl. pre-trigger" : "");
    bulk_begin_la_changes(chgscan.conn_id, chgscan.adc_n, total, k, chgscan.off, base, pre, trunc);
    bulk.la_rate_hz  = chgscan.la_hz;
    bulk.adc_rate_hz = chgscan.adc_n ? chgscan.adc_hz : 0u;
    bulk.b64         = chgscan.b64;
}

/* ---- sensor_la read-back ---- */

/* Samples [out, until) of the packed reply take the level of LA word w (until is clamped). */
static void sensla_put(unsigned w, size_t until) {
    uint8_t *buf  = adc_cmd_buf;
    size_t total = sensla.bytes * 4u;
    uint8_t v = (uint8_t)((((w >> sensla.scl_bit) & 1u) << 1) | ((w >> sensla.sda_bit) & 1u));
    if (until > total) until = total;
    for (; sensla.out < until; sensla.out++)   /* oldest sample in the high bits */
        buf[sensla.out >> 2] |= (uint8_t)(v << (6u - 2u * (unsigned)(sensla.out & 3u)));
}

static void sensla_fail(const char *why) {
    int cid = sensla.conn_id;
    sensla.reading = false;
    fpga_la_psram_release();
    trig_reply.present = false;
    send_why(cid, why);
    heavy_release(cid);
}

static void sensla_done(void) {
    int cid = sensla.conn_id;
    sensla.reading = false;
    fpga_la_psram_release();
    LOG_D("[sensor] LA capture %u bytes (%u samples, sda=LA%u scl=LA%u%s)\n", (unsigned)sensla.bytes,
          (unsigned)(sensla.bytes * 4u), sensla.sda_bit + 1u, sensla.scl_bit + 1u,
          sensla.k ? ", from the START" : "");
    bulk_begin(cid, sensla.bytes, false);   /* paced send; frees the gate when done */
    bulk.la_rate_hz = sensla.rate_hz;
}

/* The change stream ended (END, cause in its state field): place the trigger, so the decode pass
   knows the tick of sample 0.  false = failed (the reply was sent). */
static bool sensla_place(uint32_t cause) {
    uint64_t post = (uint64_t)signal_engine_la_change_units() * LA_CHANGE_UNIT_TICKS;
    if (cause == 1u) {
        sensla_fail("la capture failed: the bus changed faster than the pod can store; use a lower sample_rate_hz");
        return false;
    }
    if (cause != 0u) {
        sensla_fail("la capture failed: the changes filled the free capture memory; capture fewer samples");
        return false;
    }
    if (signal_engine_last_cap_overflowed()) {
        sensla_fail(k_unread);
        return false;
    }
    if (sensla.t + 1u < post) {
        sensla_fail(NULL);
        return false;
    }
    /* the stream ends `post` ticks after the trigger; sample 0 is `pre` samples before it.  When
       the trigger came sooner than that after the arm, the samples before the stream's first
       event take its level (the level at the arm). */
    int64_t trig = (int64_t)(sensla.t + 1u - post);
    sensla.base  = trig - (int64_t)sensla.pre * (int64_t)sensla.k;
    return true;
}

/* A few KB per poll: the raw words, or the change events (two passes), into adc_cmd_buf. */
static void sensla_step(void) {
    const size_t total = sensla.bytes * 4u;
    for (int reads = 0; reads < 16; reads++) {
        if (!sensla.k) {
            /* raw: 2 bytes per sample, LE (byte 0 = LA1..8, byte 1 = LA9..12) */
            if (sensla.out >= total) {
                if (cap_crc_bad(CAP_CRC_LA, sensla.off)) { sensla_fail(NULL); return; }
                sensla_done();
                return;
            }
            size_t n = total - sensla.out;
            if (n > sizeof(psram_chunk) / 2u) n = sizeof(psram_chunk) / 2u;
            if (fpga_la_psram_read(sensla.off, psram_chunk, (uint32_t)(n * 2u)) != 0) {
                sensla_fail(k_unread);
                return;
            }
            cap_crc_feed(CAP_CRC_LA, sensla.off, psram_chunk, (uint32_t)(n * 2u));
            sensla.off += (uint32_t)(n * 2u);
            for (size_t i = 0; i < n; i++) {
                unsigned w = (unsigned)psram_chunk[2u * i] | ((unsigned)(psram_chunk[2u * i + 1u] & 0x0Fu) << 8);
                sensla_put(w, sensla.out + 1u);
            }
            continue;
        }
        uint32_t left = sensla.region - sensla.off;
        if (left < 3u) {
            sensla_fail(NULL);
            return;
        }
        uint32_t n = left < 255u ? left : 255u;
        n -= n % 3u;
        if (fpga_la_psram_read(sensla.off, psram_chunk, n) != 0) {
            sensla_fail(k_unread);
            return;
        }
        /* The second pass knows where the stream ends: the checksum stops there. */
        const uint32_t from = sensla.off;
        if (sensla.decoding && from >= sensla.end) { sensla_fail(NULL); return; }   /* END read well the first time only */
        if (sensla.decoding) cap_crc_feed(CAP_CRC_LA, from, psram_chunk, from + n < sensla.end ? n : sensla.end - from);
        for (uint32_t i = 0; i + 3u <= n; i += 3u) {
            uint32_t e = (uint32_t)psram_chunk[i] | ((uint32_t)psram_chunk[i + 1] << 8) |
                         ((uint32_t)psram_chunk[i + 2] << 16);
            uint32_t d = e >> 14;
            unsigned w = e & 0x3FFFu;
            sensla.off += 3u;
            if (sensla.first) {             /* the stream's first event: tick 0 (its delta means nothing) */
                sensla.first = false;
                sensla.state = w;
                continue;
            }
            if (d == 0u) {                  /* END */
                if (sensla.decoding) {
                    if (sensla.off != sensla.end || chg_stream_bad(sensla.end, sensla.end)) { sensla_fail(NULL); return; }
                    sensla_put(sensla.state, total);
                    sensla_done();
                    return;
                }
                cap_crc_feed(CAP_CRC_LA, from, psram_chunk, sensla.off - from);
                if (!signal_engine_last_cap_overflowed() && chg_stream_bad(sensla.off, sensla.off)) { sensla_fail(NULL); return; }
                if (!sensla_place(w)) return;
                sensla.end = sensla.off;
                sensla.decoding = true;     /* second pass from the start */
                sensla.off = 0; sensla.t = 0; sensla.first = true;
                break;
            }
            sensla.t += d;
            if (sensla.decoding) {
                /* sample i is the state at tick base + i*k: an event shows from the first sample
                   at or after it, so the samples before that keep the previous level */
                int64_t rel = (int64_t)sensla.t - sensla.base;
                size_t idx = rel <= 0 ? 0u : (size_t)(((uint64_t)rel + sensla.k - 1u) / sensla.k);
                sensla_put(sensla.state, idx);
                sensla.state = w;
                if (sensla.out >= total) {
                    const uint32_t read = from + n < sensla.end ? from + n : sensla.end;
                    if (chg_stream_bad(read, sensla.end)) { sensla_fail(NULL); return; }
                    sensla_done();
                    return;
                }
            }
        }
        if (!sensla.decoding) cap_crc_feed(CAP_CRC_LA, from, psram_chunk, n);
    }
}

/* command_handler_poll's capture pass: trigger timeouts, async completions, then the paced
   bulk read-back. */
void capture_poll(void) {
    /* ---- triggered capture: abort if the condition never arrives ----
       The producers are loaded but parked in the fabric, so the capture's own completion
       deadline says nothing; this is what turns "waiting forever" into the documented
       `trigger timeout:` error. */
    if (trigwait.active && time_reached(trigwait.next_check)) {
        trigwait.next_check = make_timeout_time_us(TRIGWAIT_POLL_US);
        uint8_t st = 0;
        if (fpga_trigger_status(&st) == 0 && (st & TRIGGER_STATUS_FIRED)) trigwait.fired = true;
        if (!trigwait.fired && time_reached(trigwait.deadline)) {
            int  conn = trigwait.conn_id;
            char msg[LA_PINS_ERR_MAX];
            if (trigwait.sensor[0])
                bp_note_sensor_trigger_timeout(msg, sizeof(msg), (int32_t)trigwait.t.la, trigwait.sensor,
                                               (int32_t)trigwait.t.timeout_ms);
            else
                la_trigger_timeout_msg(&trigwait.t, msg, sizeof(msg));
            fpga_capture_abort();              /* also turns SET_TRIGGER off */
            trigwait.active = false;
            if (v2cap.active   && v2cap.conn_id   == conn) v2cap.active   = false;
            if (lacap.active   && lacap.conn_id   == conn) lacap.active   = false;
            if (sensla.active  && sensla.conn_id  == conn) sensla.active  = false;
            if (dualcap.active && dualcap.conn_id == conn) dualcap.active = false;
            send_error(conn, msg);
            heavy_release(conn);
        }
    }

    /* ---- v2 PSRAM capture/measure: poll the iCE40 for completion ---- */
    if (v2cap.active) {
        int r = adc_capture_psram_poll(adc_buf16, v2cap.samples);
        if (r != 0) {                          /* done (1) or timeout/error (-1) */
            capture_trigger_done();
            int    cid     = v2cap.conn_id;
            size_t nsamp   = v2cap.samples;
            bool   stopdac = v2cap.stop_dac;
            v2cap.active = false;
            if (stopdac) dac_stop();           /* measure: release the DAC loop */
            if (r > 0) {
                bulk_begin(cid, nsamp, true);  /* paced send; frees the gate when done */
                bulk.b64 = v2cap.b64;
                bulk.adc_rate_hz = v2cap.rate_hz;
            } else {
                fpga_capture_abort();          /* a timeout leaves the fabric capturing */
                trig_reply.present = false;
                if (signal_engine_last_cap_corrupted()) bp_err_capture_corrupted(cid);
                else bp_err_capture_failed(cid);
                heavy_release(cid);
            }
        }
    }

    /* ---- v2 deep LA→PSRAM capture: poll for completion, then stream from PSRAM ---- */
    if (lacap.active) {
        int r = lacap.chg_k ? fpga_la_change_wait() : fpga_la_capture_psram_wait();
        if (r != 0) {                          /* done (1) or timeout (-1) */
            capture_trigger_done();
            int    cid     = lacap.conn_id;
            size_t samples = lacap.bytes / 2u;
            bool   stopdac = lacap.stop_dac;
            uint32_t la_hz = lacap.rate_hz;
            uint32_t chg_k = lacap.chg_k;
            lacap.active = false;
            /* Firmware-side cleanup after the iCE40's mid-capture DAC cut (v21): free the deep-DAC
               PSRAM region + send the official stop so the depth budget + UI state stay in sync. */
            if (stopdac) dac_stop();
            if (r > 0 && chg_k) {
                /* change capture: scan the events first (chgscan below), then decode them into the
                   raw capture's edge frames.  No resume (capture_read): last_cap describes raw words. */
                last_cap.valid = false;
                memset(&chgscan, 0, sizeof(chgscan));
                chgscan.active  = true;
                chgscan.conn_id = cid;
                chgscan.samples = samples;
                chgscan.k       = chg_k;
                chgscan.pre     = lacap.pre;
                chgscan.la_hz   = la_hz;
                chgscan.region  = signal_engine_la_max_samples(false) * 2u;
                chgscan.first   = true;
            } else if (r > 0 && emi_skip_readback(cid, 0, samples)) {
                /* EMI build, `emi readback off`: the trace stays in the PSRAM */
            } else if (r > 0) {
                /* _wait() took the shared bus.  Stream the trace back through the SAME
                   16-bit read-back as capture_dual but with NO ADC region (adc_samples=0),
                   so the whole thing is the LA region → run-length edges on the wire.  Also
                   remember it (last_cap) so a stalled read-back can RESUME from PSRAM
                   (capture_read) instead of re-capturing this potentially multi-MB trace. */
                last_cap.valid       = true;
                last_cap.adc_samples = 0;
                last_cap.la_samples  = samples;
                last_cap.adc_rate_hz = 0;
                last_cap.la_rate_hz  = la_hz;
                psram_regions_track(signal_engine_la_cap_base(), (uint32_t)(samples * 2u), 0, 0);
                LOG_D("[cmd] la_capture: PSRAM data ready (%u samples), streaming back over websocket...\n",
                      (unsigned)samples);
                bulk_begin_capture16(cid, 0, samples);
                /* the ACHIEVED rate, not the request: without it the host labelled the trace
                   with the requested rate (2.304 MHz for a 2.18 MHz capture) */
                bulk.la_rate_hz = la_hz;
            } else {
                fpga_capture_abort();          /* a timeout leaves the fabric capturing */
                trig_reply.present = false;
                bp_err_capture_failed(cid);
                heavy_release(cid);
            }
        }
    }

    if (chgscan.active) chgscan_step();

    /* ---- sensor_la: wait for the capture, then repack it on the poll ---- */
    if (sensla.active) {
        int r = sensla.k ? fpga_la_change_wait() : fpga_la_capture_psram_wait();
        if (r != 0) {                          /* done (1, bus held) or timeout (-1) */
            capture_trigger_done();
            sensla.active = false;
            if (r > 0) {
                memset(adc_cmd_buf, 0, sensla.bytes);
                sensla.reading  = true;
                sensla.decoding = false;
                sensla.off = 0; sensla.t = 0; sensla.first = true; sensla.out = 0; sensla.state = 0;
                sensla.region = signal_engine_la_max_samples(false) * 2u;
            } else {
                fpga_capture_abort();          /* a timeout leaves the fabric capturing */
                trig_reply.present = false;
                bp_err_capture_failed(sensla.conn_id);
                heavy_release(sensla.conn_id);
            }
        }
    }
    if (sensla.reading) sensla_step();

    /* ---- v2 unified simultaneous capture: DEEP, chunked straight from PSRAM ----
       Both regions can be multi-MB, so we never buffer them in SRAM: fpga_capture_
       psram_wait() grabs+holds the shared bus on CAP_DONE, then bulk_begin_capture16
       streams the ADC region [0..adc_samples) followed by the LA region as one 16-bit
       array (the server splits it at adc_samples: ADC samples | LA 12-bit words), and
       bulk_pump releases the bus + gate when finished. ---- */
    if (dualcap.active) {
        int r = fpga_capture_psram_wait();
        if (r != 0) {
            capture_trigger_done();
            int    cid   = dualcap.conn_id;
            size_t adc_n = dualcap.adc_samples;
            size_t la_n  = dualcap.la_samples;
            uint32_t adc_hz = (uint32_t)lroundf(dualcap.adc_rate_hz);
            uint32_t la_hz  = (uint32_t)lroundf(dualcap.la_rate_hz);
            bool stopdac = dualcap.stop_dac;
            dualcap.active = false;
            /* The iCE40 already cut the DAC mid-capture (v21 auto-stop); now do the firmware-side
               cleanup — free the deep-DAC PSRAM region + send the official stop — so the capture
               depth budget and the UI's "DAC live" state reflect that the output is off. */
            if (stopdac) dac_stop();
            if (r > 0 && adc_n >= 4 && fpga_capture_adc_sentinel_survived()) {
                /* the iCE40 never wrote the ADC region — a capture datapath/timing
                   fault, NOT the analog ADC (run cap-selftest).  This is the definitive
                   runtime PSRAM wedge: flag the datapath inoperable so status.psram_ok
                   flips and the UI can offer the reboot+reflash recovery. */
                fpga_capture_psram_release();
                signal_engine_psram_report_wedge();
                trig_reply.present = false;
                bp_err_capture_failed(cid);
                heavy_release(cid);
            } else if (r > 0 && dualcap.chg_k && la_n) {
                /* the LA is a change capture: scan its stream (chgscan), then the ADC samples
                   followed by the LA edges.  No capture_read resume: last_cap describes raw words. */
                last_cap.valid = false;
                memset(&chgscan, 0, sizeof(chgscan));
                chgscan.active  = true;
                chgscan.conn_id = cid;
                chgscan.samples = la_n;
                chgscan.k       = dualcap.chg_k;
                chgscan.la_hz   = la_hz;
                chgscan.region  = signal_engine_adc_cap_base() - signal_engine_la_cap_base();
                chgscan.first   = true;
                chgscan.adc_n   = adc_n;
                chgscan.adc_hz  = adc_hz;
                chgscan.b64     = dualcap.b64;
            } else if (r > 0 && emi_skip_readback(cid, adc_n, la_n)) {
                /* EMI build, `emi readback off`: the samples stay in the PSRAM */
            } else if (r > 0) {
                /* Data is safely in PSRAM now — the capture itself succeeded; all that's
                   left is streaming it back.  Log it so a stall during read-back is
                   distinguishable from a capture failure. */
                LOG_D("[cmd] capture_dual: PSRAM data ready (ADC=%u + LA=%u samples), streaming back over websocket...\n",
                      (unsigned)adc_n, (unsigned)la_n);
                /* Remember this capture so a stalled read-back can RESUME from PSRAM
                   (capture_read) instead of re-triggering — the data stays in PSRAM until
                   the next capture overwrites it. */
                last_cap.valid       = true;
                last_cap.adc_samples = adc_n;
                last_cap.la_samples  = la_n;
                last_cap.adc_rate_hz = adc_n ? adc_hz : 0;
                last_cap.la_rate_hz  = la_n  ? la_hz  : 0;
                /* capture_read refuses once anything writes over these (psram_regions.h). */
                psram_regions_track(signal_engine_adc_cap_base(), (uint32_t)(adc_n * 2u),
                                    signal_engine_la_cap_base(),  (uint32_t)(la_n  * 2u));
                bulk_begin_capture16(cid, adc_n, la_n);   /* paced send; frees bus+gate when done */
                bulk.b64 = dualcap.b64;
                /* report the ACHIEVED rates (0 for a stream with 0 samples) so the
                   server can label each lane's timebase correctly + aligned. */
                bulk.adc_rate_hz = adc_n ? adc_hz : 0;
                bulk.la_rate_hz  = la_n  ? la_hz  : 0;
            } else {
                fpga_capture_abort();          /* a timeout leaves the fabric capturing */
                trig_reply.present = false;
                send_capture_failed(cid, adc_n ? adc_hz : 0u, la_n ? la_hz : 0u);
                heavy_release(cid);
            }
        }
    }

    /* ---- bulk sample send: deliver the response paced by the TCP send buffer ---- */
    bulk_pump();
}

void capture_conn_closed(int conn_id) {
    /* Abort an in-flight PSRAM capture/measure owned by this conn, in the fabric too.  Only
       forgetting it (as before) freed the gate while the iCE40 kept writing PSRAM, so the next
       capture or upload took the bus mid-burst; and a forgotten capture_dual streamed its result
       to the dead conn when it finished, holding the bus and the gate until the slot was reused.
       A measure or a stop-after capture also leaves the DAC running: stop it. */
    bool cap_owned = false, cap_stopdac = false;
    if (v2cap.active && v2cap.conn_id == conn_id) {
        cap_owned = true; cap_stopdac |= v2cap.stop_dac; v2cap.active = false;
    }
    if (lacap.active && lacap.conn_id == conn_id) {
        cap_owned = true; cap_stopdac |= lacap.stop_dac; lacap.active = false;
    }
    if (dualcap.active && dualcap.conn_id == conn_id) {
        cap_owned = true; cap_stopdac |= dualcap.stop_dac; dualcap.active = false;
    }
    if (sensla.active && sensla.conn_id == conn_id) {
        cap_owned = true; sensla.active = false;
    }
    if (chgscan.active && chgscan.conn_id == conn_id) {   /* captured, not yet streaming: free the bus */
        chgscan.active = false;
        fpga_capture_psram_release();
    }
    if (sensla.reading && sensla.conn_id == conn_id) {    /* captured, not yet streaming: free the bus */
        sensla.reading = false;
        fpga_la_psram_release();
    }
    if (cap_owned) {
        fpga_capture_abort();              /* also turns SET_TRIGGER off */
        if (trigwait.active && trigwait.conn_id == conn_id) trigwait.active = false;
        if (cap_stopdac) dac_stop();
        LOG_W("[cmd] PSRAM capture aborted: conn %d closed\n", conn_id);
    }
    /* Abort an in-flight paced bulk send owned by this conn.  If it was reading
       back from PSRAM, hand the shared bus back to the iCE40 or it stays stuck
       MCU-owned and blocks the next capture. */
    if (bulk.active && bulk.conn_id == conn_id) {
        if (bulk.from_psram) fpga_la_psram_release();
        /* A closed conn while a read-back is still streaming almost always means the
           other end (server/browser) gave up first — i.e. a capture timeout. Report
           how far we got so a truncated capture is diagnosable from the console. */
        LOG_W("[cmd] bulk send aborted — conn %d closed at %lu/%lu samples "
              "(likely capture timeout on the server)\n",
              conn_id, (unsigned long)bulk.sent, (unsigned long)bulk.total);
        bulk.active = false;
    }
    /* A capture still parked on its trigger is abandoned with it: abort in the fabric so the
       producers are not left armed, and turn SET_TRIGGER off. */
    if (trigwait.active && trigwait.conn_id == conn_id) {
        fpga_capture_abort();
        trigwait.active = false;
        LOG_W("[cmd] triggered capture aborted — conn %d closed before the trigger\n", conn_id);
    }
}

/* An armed capture died with the fabric. */
void capture_on_gateware_reconfigured(void) {
    trigwait.active    = false;   /* an armed capture died with the fabric */
    trig_reply.present = false;
}

void handle_capture(int conn_id, const char *json) {
    char samples_s[16] = {0};
    json_get_value(json, "samples", samples_s, sizeof(samples_s));
    size_t samples = samples_s[0] ? (size_t)atoi(samples_s) : 256;
    float  sr_hz   = parse_sample_rate_hz(json);   /* 0 = max rate */
    /* `capture`/`stream` are the SHALLOW monolithic path (read straight into adc_buf16,
       also the capture->replay staging buffer), so they are bounded by the fixed 64 KB
       buffer, NOT the multi-MB PSRAM region.  For deep multi-second ADC use capture_dual
       (adc_samples with la_samples:0), which streams chunked from PSRAM. */
    if (samples == 0 || samples > ADC_MONO_BUF_SAMPLES) {
        send_samples_range(conn_id, ADC_MONO_BUF_SAMPLES, NULL);
        return;
    }
    la_trigger_t trig;
    if (!capture_trigger_begin(conn_id, json, &trig, false)) return;
    if (!heavy_begin(conn_id)) { capture_trigger_cancel(&trig); return; }
    /* Arm the iCE40 to stream 16-bit samples into PSRAM, then return;
       command_handler_poll() reads them back and replies once it finishes, so the
       net task keeps servicing lwIP while the capture runs. */
    if (adc_capture_psram_start(samples, sr_hz) != 0) {
        heavy_release(conn_id);
        capture_trigger_cancel(&trig);
        bp_err_capture_failed(conn_id);
        return;
    }
    capture_trigger_armed(conn_id, &trig);
    last_cap.valid = false;   /* this capture overwrites a PSRAM region */
    v2cap.active   = true;
    v2cap.conn_id  = conn_id;
    v2cap.samples  = samples;
    v2cap.stop_dac = false;
    v2cap.b64      = wants_b64(json);
    v2cap.rate_hz  = adc_capture_psram_rate_hz();
    dac_trace_note_capture(samples);   /* the read-back lands in the pool */
    return;            /* gate stays claimed until poll completes it */
}

/* Parse a named "<key>" rate field in Hz (0 = auto). */
static float parse_named_rate_hz(const char *json, const char *key) {
    char s[16] = {0};
    if (!json_get_value(json, key, s, sizeof(s)) || !s[0]) return 0.0f;
    float hz = (float)atof(s);
    return hz > 0.0f ? hz : 0.0f;
}

/* Unified simultaneous capture (v2): arm the ADC + raw 12-ch LA producers off ONE
   trigger and stream BOTH regions back as one 16-bit array — the ADC samples first,
   then the LA words — which the server splits at adc_samples.  Either count may be
   0 to capture just the other (so this one verb also serves ADC-only / LA-only).
     {"cmd":"capture_dual","adc_samples":N,"adc_sample_rate_hz":R,
                           "la_samples":M,"la_sample_rate_hz":S}
   command_handler_poll() reads back + replies, so the net task keeps running. */
void handle_capture_dual(int conn_id, const char *json) {
    char s[16] = {0};
    size_t adc_n = 0, la_n = 0;
    if (json_get_value(json, "adc_samples", s, sizeof(s)) && s[0]) adc_n = (size_t)atoi(s);
    s[0] = 0;
    if (json_get_value(json, "la_samples", s, sizeof(s)) && s[0]) la_n = (size_t)atoi(s);
    if (adc_n == 0 && la_n == 0) {
        send_error(conn_id, "adc_samples and la_samples are both 0");
        return;
    }
    /* Deep DUAL capture: ADC and LA stream to their OWN multi-MB PSRAM regions and are
       read back CHUNKED (no shared RAM buffer), so each is bounded only by its own region
       — no adc+la sum limit.  Caps are DYNAMIC (>=v18): in a DUAL capture LA stays below
       the ADC region (adc_in_capture=true), and both shrink below a resident deep-DAC
       replay at the top of PSRAM. */
    /* The fabric's dual capture takes at most LA_PSRAM_MAX_SAMPLES and ADC_CAP_MAX_SAMPLES (4 MB
       each); a bigger request used to pass the planner and fail at the start as "capture failed". */
    if (la_n > LA_PSRAM_MAX_SAMPLES || adc_n > ADC_CAP_MAX_SAMPLES) {
        bp_err_capture_dual_too_deep(conn_id, (int32_t)LA_PSRAM_MAX_SAMPLES, (int32_t)ADC_CAP_MAX_SAMPLES,
                                     (int32_t)signal_engine_la_max_samples(false));   /* BP0070 */
        return;
    }
    float adc_hz = parse_named_rate_hz(json, "adc_sample_rate_hz");
    float la_hz  = parse_named_rate_hz(json, "la_sample_rate_hz");
    /* LA above 12 MS/s on gateware >= v50: the LA records its changes (48, 24 or 16 MS/s) */
    uint32_t chg_k = la_n ? signal_engine_la_change_divisor(la_hz) : 0u;
    /* Raw LA: the same plan la_capture uses (la_psram_plan). No rate means the fastest; a
       capture deeper than the burst ring is lowered to the fastest rate the ring drains
       without dropping a sample. Without this an omitted rate ran at 12 MS/s, the bandwidth
       check below saw 0, and a deep capture overflowed (1M samples: "capture failed"). */
    bool la_capped = false;
    if (la_n && !chg_k) {
        /* An explicit rate must fit as asked (la_rate_fits refuses otherwise); without one the
           LA runs at the fastest that fits: the ceiling (8 MS/s with the ADC, 12 without), lowered
           for a capture deeper than the burst buffer. */
        if (!la_rate_fits(conn_id, la_n, la_hz, adc_n != 0)) return;
        if (la_hz <= 0.0f) {
            la_plan_t lp = la_psram_plan(FPGA_HFOSC_HZ, (uint32_t)la_n,
                                         la_raw_ceiling(adc_n != 0));
            la_capped = lp.capped != 0;
            la_hz = (float)lp.rate_hz;
        }
    }
    /* Dynamic tri-capture zone allocation (gateware >= v22): pack LA (@0) + ADC + any
       resident deep-DAC into 8 MB and REJECT up front if the combined depth won't fit or
       the combined sustained rate would overrun the bus (docs/tri-capture-unified-psram.md).
       On older gateware fall back to the static per-stream region caps. */
    uint32_t adc_base = FPGA_PSRAM_ADC_BASE;   /* legacy fixed map default */
    if (gw_caps()->capture_bases) {
        psram_request_t req = {
            .la_samples  = (uint32_t)la_n,  .adc_samples = (uint32_t)adc_n,
            .dac_bytes   = signal_engine_dac_resident_bytes(),
            /* The LA's SUSTAINED load on the bus: it samples into the 96 KB burst ring, which
               drains to the PSRAM at most LA_PSRAM_DRAIN_HZ; a short burst above that waits in the
               ring (la_psram_plan lowered a deep one already). A change stream is drain-paced. */
            .la_rate_hz  = chg_k ? 0u : (uint32_t)lroundf(la_hz > LA_PSRAM_DRAIN_HZ ? LA_PSRAM_DRAIN_HZ : la_hz),
            .adc_rate_hz = (uint32_t)lroundf(adc_hz),
            .dac_rate_hz = signal_engine_dac_resident_bytes() ? DAC_MAX_RATE_HZ : 0u,
        };
        psram_layout_t lo = psram_plan(&req);
        if (lo.status == PSRAM_ALLOC_ERR_CAPACITY) {
            bp_err_psram_too_small(conn_id);   /* BP0072 */
            return;
        }
        if (lo.status == PSRAM_ALLOC_ERR_BANDWIDTH) {
            bp_err_psram_bandwidth(conn_id);   /* BP0073 */
            return;
        }
        adc_base = lo.adc_base;   /* ADC packed right after LA (LA @ base 0) */
        if (chg_k) {
            /* the change stream's size depends on the signals: give it everything below the ADC,
               which goes to the top of the free space (under a resident deep-DAC waveform) */
            uint32_t ceil = FPGA_PSRAM_TOTAL - signal_engine_dac_resident_bytes();
            uint32_t top  = (ceil - (uint32_t)adc_n * 2u) & ~0x3Fu;
            if (top > adc_base) adc_base = top;
        }
    } else if (adc_n > signal_engine_adc_max_samples() || la_n > signal_engine_la_max_samples(true)) {
        send_error(conn_id, "samples out of range (per-stream PSRAM region limit)");
        return;
    }
    /* Optional capture-tied DAC auto-stop (>=v21): cut a concurrently-running DAC this many µs
       into the capture so the window shows it switch off.  Arm the iCE40 BEFORE the capture
       trigger so the threshold is latched by t0.  0/absent leaves the DAC running. */
    s[0] = 0;
    uint32_t stop_us = 0;
    if (json_get_value(json, "stop_dac_after_us", s, sizeof(s)) && s[0]) stop_us = (uint32_t)strtoul(s, NULL, 10);
    bool stop_dac_armed = stop_us > 0 && gw_caps()->dac_capture_stop;
    la_trigger_t trig;
    if (!capture_trigger_begin(conn_id, json, &trig, false)) return;
    if (!heavy_begin(conn_id)) { capture_trigger_cancel(&trig); return; }
    float adc_actual = 0.0f, la_actual = 0.0f;
    int armed;
    if (fpga_set_capture_bases(0u, adc_base) != 0 ||     /* latch runtime zones; no-op on gw < v22 */
        fpga_set_dac_stop_after_us(stop_us) != 0) {      /* arm or (0) disarm; no-op on gw < v21 */
        armed = -1;
    } else if (chg_k && gw_caps()->capture_bases) {
        armed = fpga_dual_change_start((uint32_t)adc_n, adc_hz, la_n, chg_k, &adc_actual);
        la_actual = 48e6f / (float)chg_k;
    } else {
        chg_k = 0;
        armed = fpga_dual_capture_start_hz((uint32_t)adc_n, adc_hz, (uint32_t)la_n, la_hz,
                                           &adc_actual, &la_actual);
    }
    if (armed != 0) {
        heavy_release(conn_id);
        capture_trigger_cancel(&trig);
        bp_err_capture_failed(conn_id);
        return;
    }
    if (la_capped)
        LOG_D("[cmd] capture_dual: no LA rate given: %lu kS/s, the fastest that fits %u samples\n",
              (unsigned long)lroundf(la_actual / 1000.0f), (unsigned)la_n);
    capture_trigger_armed(conn_id, &trig);
    last_cap.valid = false;   /* the new capture is overwriting the PSRAM regions */
    dualcap.active      = true;
    dualcap.conn_id     = conn_id;
    dualcap.adc_samples = adc_n;
    dualcap.la_samples  = la_n;
    dualcap.adc_rate_hz = adc_actual;   /* achieved rates -> reported in the reply */
    dualcap.la_rate_hz  = la_actual;
    dualcap.stop_dac    = stop_dac_armed;   /* free the HW-cut DAC when this capture completes */
    dualcap.b64         = wants_b64(json);
    dualcap.chg_k       = chg_k;
    /* Log the ACHIEVED rate as integer kHz — newlib-nano's printf has no %f, so the
       old "@%.3fMS/s" silently printed nothing (the frequency vanished from the
       console). Integer kHz via %lu prints correctly. */
    LOG_D("[cmd] capture_dual: ADC=%u @%lukHz + LA=%u @%lukHz (one trigger)\n",
          (unsigned)adc_n, (unsigned long)lroundf(adc_actual / 1000.0f),
          (unsigned)la_n,  (unsigned long)lroundf(la_actual  / 1000.0f));
}

/* {"cmd":"capture_read","offset":N[,"crc":C]}
   RESUME streaming the last capture_dual's PSRAM data from global sample index N — the
   samples are still in PSRAM, so a stalled read-back resumes here instead of re-capturing.
   Reuses the same bulk read-back path; command_handler_poll() streams + frees the bus. */
void handle_capture_read(int conn_id, const char *json) {
    if (!last_cap.valid) {
        send_error(conn_id, "no capture to resume (run capture_dual first)");
        return;
    }
    /* The samples must still be the capture's: an OTA staging, a load_bin psram, a gateware
       reload or a SCPI/console capture since then wrote over them. */
    const char *stale = psram_regions_stale();
    if (stale) {
        char why[128];
        snprintf(why, sizeof(why), "capture data was overwritten by %s; run the capture again", stale);
        send_error(conn_id, why);
        return;
    }
    char s[16] = {0};
    size_t offset = 0;
    if (json_get_value(json, "offset", s, sizeof(s)) && s[0]) offset = (size_t)atoi(s);
    size_t total = last_cap.adc_samples + last_cap.la_samples;
    if (offset > total) {
        send_error(conn_id, "offset out of range");
        return;
    }
    long crc = -1;
    if (json_get_value(json, "crc", s, sizeof(s)) && s[0]) {
        char *end;
        crc = strtol(s, &end, 10);
        if (*end || crc < 0 || crc > 0xFFFF) {
            send_error(conn_id, "crc must be 0 to 65535");
            return;
        }
    }
    if (!heavy_begin(conn_id)) return;
    if (offset == total) {
        /* Nothing left — send a final empty chunk so the server closes the stream cleanly. */
        static const char empty[] = "{\"status\":\"ok\",\"data\":[],\"more\":false}\n";
        at_send_data(conn_id, (const uint8_t *)empty, sizeof(empty) - 1);
        heavy_release(conn_id);
        return;
    }
    psram_bus_acquire();                              /* hold the bus for the read-back */
    bulk_begin_capture16_resume(conn_id, offset, (int32_t)crc);
    bulk.b64 = wants_b64(json);
    LOG_D("[cmd] capture_read: resuming from %u/%u samples over websocket...\n",
          (unsigned)offset, (unsigned)total);
}

/* `test` — pure Pico-side diagnostic that fills a buffer with a known
   pattern (varying or constant) and returns it via the same chunked-array
   format as capture/measure.  Useful for verifying TCP, JSON serialisation,
   and the multi-chunk response path WITHOUT involving the FPGA.

   Patterns:
     "sine"    (default) — one full period across `samples`, centred at 128
                           with amplitude 100.  Obvious visual shape.
     "counter"           — 0,1,2,...,255,0,1,...  Each byte unique within a
                           256-window, so corruption is easy to spot.
     "ramp"              — linear 0..255 across the full sample count.
     "const"             — every byte = `value` (defaults to 255).

   Examples:
     {"cmd":"test"}                                → 256-sample sine
     {"cmd":"test","pattern":"counter","samples":512}
     {"cmd":"test","pattern":"const","value":42,"samples":128}
*/
void handle_test(int conn_id, const char *json) {
    char pattern[16]   = {0};
    char value_s[8]    = {0};
    char samples_s[16] = {0};

    json_get_value(json, "pattern", pattern,   sizeof(pattern));
    json_get_value(json, "value",   value_s,   sizeof(value_s));
    json_get_value(json, "samples", samples_s, sizeof(samples_s));

    size_t samples = samples_s[0] ? (size_t)atoi(samples_s) : 256;
    if (samples == 0 || samples > SIGNAL_BUF_SIZE) {
        send_samples_range(conn_id, SIGNAL_BUF_SIZE, NULL);
        return;
    }

    /* Default pattern: sine (varies visibly).  If user gave a `value` but
       no pattern, fall back to "const" so {"cmd":"test","value":N} keeps
       its old constant-fill semantics. */
    if (pattern[0] == '\0') {
        strcpy(pattern, value_s[0] ? "const" : "sine");
    }

    if (!heavy_begin(conn_id)) return;

    /* 16-bit synthetic patterns (full-scale 0..65535), matching the v2 ADC. */
    if (strcmp(pattern, "const") == 0) {
        uint16_t v = value_s[0] ? (uint16_t)atoi(value_s) : 65535u;
        for (size_t i = 0; i < samples; i++) adc_buf16[i] = v;
    } else if (strcmp(pattern, "counter") == 0) {
        for (size_t i = 0; i < samples; i++) adc_buf16[i] = (uint16_t)(i & 0xFFFF);
    } else if (strcmp(pattern, "ramp") == 0) {
        for (size_t i = 0; i < samples; i++)
            adc_buf16[i] = (uint16_t)((uint32_t)i * 65535u / (samples - 1));
    } else if (strcmp(pattern, "sine") == 0) {
        for (size_t i = 0; i < samples; i++) {
            float angle = 2.0f * 3.14159265f * (float)i / (float)samples;
            int32_t v = (int32_t)((float)sd_sin(angle) * 25000.0f) + 32768;
            if (v < 0)     v = 0;
            if (v > 65535) v = 65535;
            adc_buf16[i] = (uint16_t)v;
        }
    } else {
        heavy_release(conn_id);
        send_error(conn_id, "unknown pattern (use sine|counter|ramp|const)");
        return;
    }

    LOG_D("[cmd] test pattern=%s samples=%u (FPGA not touched)\n",
          pattern, (unsigned)samples);

    bulk_begin(conn_id, samples, true);   /* paced send; frees the gate when done */
    bulk.b64 = wants_b64(json);
}

void handle_measure(int conn_id, const char *json) {
    char waveform[16] = {0};
    char freq_s[16]   = {0};
    char amp_s[8]     = {0};
    char off_s[8]     = {0};
    char samples_s[16]= {0};

    json_get_value(json, "waveform",  waveform,   sizeof(waveform));
    json_get_value(json, "freq_hz",   freq_s,     sizeof(freq_s));
    json_get_value(json, "amplitude", amp_s,      sizeof(amp_s));
    json_get_value(json, "offset",    off_s,      sizeof(off_s));
    json_get_value(json, "samples",   samples_s,  sizeof(samples_s));

    if (waveform[0] == '\0') {
        send_error(conn_id, "missing waveform");
        return;
    }
    if (strcmp(waveform, "sine") != 0 && strcmp(waveform, "square") != 0 &&
        strcmp(waveform, "sawtooth") != 0) {   /* was only "measure start failed" */
        send_error(conn_id, "unknown waveform (use sine, square or sawtooth)");
        return;
    }

    float    freq      = freq_s[0]    ? (float)atof(freq_s)     : 1000.0f;
    uint8_t  amplitude = amp_s[0]     ? (uint8_t)atoi(amp_s)    : 127;
    uint8_t  offset    = off_s[0]     ? (uint8_t)atoi(off_s)    : 128;
    size_t   samples   = samples_s[0] ? (size_t)atoi(samples_s) : 256;
    float    sr_hz     = parse_sample_rate_hz(json);   /* 0 = auto */

    /* measure plays a 16-bit waveform of `samples` points (period = samples),
       so the load is samples*2 bytes -> bounded by SIGNAL_MAX_SAMPLES. */
    if (samples == 0 || samples > SIGNAL_MAX_SAMPLES) {
        send_samples_range(conn_id, SIGNAL_MAX_SAMPLES, NULL);
        return;
    }

    /* Integer Hz — newlib-nano printf has no %f (the old %.1f printed nothing). */
    LOG_D("[cmd] measure waveform=%s freq=%luHz amp=%u off=%u samples=%u\n",
          waveform, (unsigned long)lroundf(freq), amplitude, offset, (unsigned)samples);

    if (!heavy_begin(conn_id)) return;

    /* Phase-locked DAC waveform + ADC->PSRAM.  Arm it and defer the read-back +
       16-bit reply (and the DAC stop) to command_handler_poll(), so the net task
       keeps servicing lwIP while the measurement runs. */
    if (measure_psram_start(waveform, freq, amplitude, offset,
                            samples, sr_hz) != 0) {
        heavy_release(conn_id);
        send_error(conn_id, "measure start failed");
        return;
    }
    last_cap.valid = false;   /* this capture overwrites a PSRAM region */
    v2cap.active   = true;
    v2cap.conn_id  = conn_id;
    v2cap.samples  = samples;
    v2cap.rate_hz  = 0;
    v2cap.stop_dac = true;
    v2cap.b64      = wants_b64(json);
    dac_trace_note_capture(samples);   /* the read-back lands in the pool */
}

/* {"cmd":"sensor_la","instance":"env","samples":1024,"sample_rate_hz":2000000}: an I2C instance's
   SDA/SCL captured, 4 samples per byte (oldest in the high bits: bit7 = scl(s0), bit6 = sda(s0) ...
   bit0 = sda(s3)). SPI and UART instances: use la_capture on their pins.
   "trigger":"start" (the default) waits up to "timeout_ms" (SENSOR_LA_TIMEOUT_DEFAULT_MS) for the
   bus's next START (SDA falling) and keeps 1/8 of the capture before it; "none" captures at once.
   Arm here, complete on the poll (sensla). */
#define SENSOR_LA_TIMEOUT_DEFAULT_MS 2000u
void handle_sensor_la(int conn_id, const char *json) {
    char inst[40] = {0}, err[SM_ERR_MAX];
    unsigned sda = 0, scl = 0;
    if (!json_get_value(json, "instance", inst, sizeof(inst)) || !inst[0]) { send_error(conn_id, "missing instance"); return; }
    if (sm_i2c_pins(inst, &sda, &scl, err, sizeof(err)) != 0) {
        send_error(conn_id, err[0] ? err : "sensor_la captures I2C sensors only; use la_capture for SPI and UART pins");
        return;
    }
    if (sda == 0 || scl == 0 || sda > LA_PINS_COUNT || scl > LA_PINS_COUNT) { send_error(conn_id, "la capture failed"); return; }
    char samples_s[16] = {0};
    json_get_value(json, "samples", samples_s, sizeof(samples_s));
    /* "samples" here = packed capture bytes (4 raw {SCL,SDA} samples per byte) */
    size_t bytes = samples_s[0] ? (size_t)atoi(samples_s) : 256;
    float  sr_hz = parse_sample_rate_hz(json);   /* 0 = max rate */

    if (bytes == 0 || bytes > SIGNAL_BUF_SIZE) {
        send_samples_range(conn_id, SIGNAL_BUF_SIZE, NULL);
        return;
    }
    char trig_s[16] = {0};
    bool wait_start = true;
    if (json_get_value(json, "trigger", trig_s, sizeof(trig_s)) && strcmp(trig_s, "null") != 0) {
        if      (strcmp(trig_s, "start") == 0) wait_start = true;
        else if (strcmp(trig_s, "none") == 0)  wait_start = false;
        else { send_error(conn_id, "trigger must be \"start\" or \"none\""); return; }
    }
    uint32_t timeout_ms = SENSOR_LA_TIMEOUT_DEFAULT_MS;
    char to_s[16] = {0};
    if (json_get_value(json, "timeout_ms", to_s, sizeof(to_s)) && strcmp(to_s, "null") != 0) {
        char *end = NULL;
        long ms = strtol(to_s, &end, 10);
        if (end == to_s || *end != '\0' || ms < 1 || ms > (long)LA_TRIGGER_TIMEOUT_MAX_MS) {
            send_error(conn_id, "timeout_ms must be 1..600000");
            return;
        }
        timeout_ms = (uint32_t)ms;
    }

    const size_t total = bytes * 4u;
    la_trigger_t trig;
    memset(&trig, 0, sizeof(trig));
    uint32_t k = 0, pre = 0;
    if (wait_start) {
        /* the pre-trigger needs the change capture (gateware >= v50; the emulation image is v54) */
        k = la_change_divisor_pre(sr_hz, signal_engine_fpga_version());
        if (!k) {
            bp_err_gateware_too_old(conn_id, "sensor_la trigger \"start\"", LA_CHANGE_MIN_GW);
            return;
        }
        pre = (uint32_t)(total / 8u);
        trig.present     = true;
        trig.la          = (uint8_t)sda;
        trig.edge        = LA_EDGE_FALLING;   /* on an idle bus the first SDA fall is a START */
        trig.timeout_ms  = timeout_ms;
        trig.pre_samples = pre;
        if (!capture_trigger_program(conn_id, &trig, true)) return;
    } else {
        trig_reply.present = false;
    }
    if (!heavy_begin(conn_id)) { capture_trigger_cancel(&trig); return; }
    float actual = 0.0f;
    int armed = k ? fpga_la_change_start(total - pre, k, true)
                  : fpga_la_capture_psram_start(total, sr_hz, &actual);
    if (k) actual = 48e6f / (float)k;
    if (armed != 0) {
        heavy_release(conn_id);
        capture_trigger_cancel(&trig);
        bp_err_capture_failed(conn_id);
        return;
    }
    capture_trigger_armed(conn_id, &trig);
    if (trig.present)
        snprintf(trigwait.sensor, sizeof(trigwait.sensor), "%s", inst);
    last_cap.valid = false;   /* this capture overwrites the LA PSRAM region */
    memset(&sensla, 0, sizeof(sensla));
    sensla.active  = true;
    sensla.conn_id = conn_id;
    sensla.bytes   = bytes;
    sensla.sda_bit = (uint8_t)(sda - 1u);
    sensla.scl_bit = (uint8_t)(scl - 1u);
    sensla.k       = k;
    sensla.pre     = pre;
    sensla.rate_hz = (uint32_t)lroundf(actual);
}

/* la_capture: general multi-channel logic-analyzer snapshot of ALL 14 LA
 * channels.  Unlike sensor_la (the 2 emulated-I2C pins packed 4 samples/byte),
 * this records every LA channel as TWO little-endian bytes per sample
 * (byte 2k = LA1..LA8, byte 2k+1 = {00, LA9..LA14}).  The cloud server renders
 * the raw logic traces — the retired agent only ever decoded I2C; this is the
 * new general view.
 *   {"cmd":"la_capture","samples":1024,"sample_rate_hz":2000000}
 * "samples" is the LA sample count (2 bytes each); 2*samples must fit the buffer.  The first
 * reply frame carries "la_rate_hz", the ACHIEVED rate: 24 MHz over a whole divider, lowered
 * further for a capture deeper than the burst ring (la_rate.c), so it can differ from the
 * request. */
void handle_la_capture(int conn_id, const char *json) {
    if (!require_la_voltage(conn_id)) return;
    char samples_s[16] = {0};
    json_get_value(json, "samples", samples_s, sizeof(samples_s));
    size_t samples = samples_s[0] ? (size_t)atoi(samples_s) : 256;
    float  sr_hz   = parse_sample_rate_hz(json);   /* 0 = max rate */

    /* Stream the LA capture into PSRAM and read it back in chunks.  Asynchronous — arm
       here, then command_handler_poll() waits for completion and starts the read-back.
       Validate the count BEFORE claiming the gate so a bad request doesn't have to
       release it.  The cap is DYNAMIC (>=v18): an LA-only capture can use the whole chip,
       shrinking to the space below a resident deep-DAC replay (max_LA = (8MB-dac_bytes)/2).
       adc_in_capture=false — this is the LA-only path (capture_dual bounds its own LA). */
    uint32_t la_max = signal_engine_la_max_samples(false);
    if (samples == 0 || samples > la_max) {
        send_samples_range(conn_id, la_max, la_max < (FPGA_PSRAM_TOTAL - FPGA_PSRAM_LA_BASE) / 2u
                           ? " (a DAC waveform in the PSRAM holds the rest; dac_stop frees it)" : NULL);
        return;
    }
    /* Optional capture-tied DAC auto-stop (>=v21): cut a concurrently-running DAC this many µs
       into the capture.  Arm the iCE40 BEFORE the capture trigger; 0/absent leaves it running. */
    char stop_s[16] = {0};
    uint32_t stop_us = 0;
    if (json_get_value(json, "stop_dac_after_us", stop_s, sizeof(stop_s)) && stop_s[0])
        stop_us = (uint32_t)strtoul(stop_s, NULL, 10);
    bool stop_dac_armed = stop_us > 0 && gw_caps()->dac_capture_stop;
    la_trigger_t trig;
    if (!bus_send_prepare(conn_id, json)) return;
    if (!capture_trigger_begin(conn_id, json, &trig, true)) { bus_send_cancel(); return; }
    /* Above the raw sampler's 12 MS/s, gateware >= v50 records the CHANGES at 48 MS/s and the
       read-back turns them into the same edges a raw capture sends (48, 24 or 16 MS/s, the
       nearest to the request); older gateware keeps the raw path, which caps at 12 MS/s. */
    /* A pre-trigger (trigger.pre_samples) always records the changes, at any rate. */
    uint32_t pre   = trig.present ? trig.pre_samples : 0u;
    uint32_t chg_k = pre ? la_change_divisor_pre(sr_hz, signal_engine_fpga_version())
                         : signal_engine_la_change_divisor(sr_hz);
    /* (Gateware before v50 has no change capture and runs a request above 12 MS/s at 12, as
       documented: check the depth at that.) */
    if (!chg_k && !la_rate_fits(conn_id, samples, sr_hz > LA_RAW_MAX_HZ ? LA_RAW_MAX_HZ : sr_hz, false)) {
        capture_trigger_cancel(&trig);
        bus_send_cancel();
        return;
    }
    if (!heavy_begin(conn_id)) { capture_trigger_cancel(&trig); bus_send_cancel(); return; }
    float la_actual = 0.0f;
    int armed = fpga_set_dac_stop_after_us(stop_us) != 0 ? -1   /* arm or (0) disarm; no-op on gw < v21 */
                      : chg_k ? fpga_la_change_start(samples, chg_k, pre != 0u)
                      : fpga_la_capture_psram_start(samples, sr_hz, &la_actual);
    if (chg_k) la_actual = 48e6f / (float)chg_k;
    if (armed != 0) {
        heavy_release(conn_id);
        capture_trigger_cancel(&trig);
        bus_send_cancel();
        bp_err_capture_failed(conn_id);
        return;
    }
    capture_trigger_armed(conn_id, &trig);
    bus_send_run();           /* the transaction, now the capture (and its trigger) is armed */
    last_cap.valid = false;   /* this capture overwrites the LA PSRAM region */
    lacap.active   = true;
    lacap.conn_id  = conn_id;
    lacap.bytes    = samples * 2u;
    lacap.stop_dac = stop_dac_armed;
    lacap.rate_hz  = (uint32_t)lroundf(la_actual);
    lacap.chg_k    = chg_k;
    lacap.pre      = pre;
}

/* ---- a timed sequence's own capture (seq_cap.h, docs/API.md "Capture during a run") ----
   The run plans it (seq_cap.c, prepare), arms it here before its t0, writes the CMD_CAPTURE frame itself at
   its time with interrupts masked (seq_run.c), and polls it here after the body. While it records it counts
   in capture_busy(): heavy commands and every W25Q session (bus_busy_reason) wait, as for capture_dual. The
   samples stay in the PSRAM: capture_read streams them (last_cap), until the next capture. */
#define SEQCAP_CONN (-3)   /* the heavy gate's owner while it runs (ADC_SEQ_CONN is -2) */

int seq_cap_pod_facts(seq_cap_facts_t *f, char *why, size_t wc)
{
    f->gw = signal_engine_fpga_version();
    if (!f->gw) f->gw = 1;   /* the iCE40 does not answer: refused as too old (0 is the planner's newest) */
    f->adc = board_caps()->analog.present && !module_is_off();
    f->dac_bytes = signal_engine_dac_resident_bytes();
    if (capture_busy() || heavy_owner_conn() != -1 || load_bin_owner() >= 0) {
        snprintf(why, wc, "capture: a capture, upload, DAC stream or loop holds the capture engine");
        return -1;
    }
    return 0;
}

/* The kept samples as capture_read's: the read-back covers them until anything writes over them. */
static void seqcap_publish(const seq_cap_t *c)
{
    last_cap.valid = c->la_got || c->adc_got;
    last_cap.adc_samples = c->adc_got;
    last_cap.la_samples = c->la_got;
    last_cap.adc_rate_hz = c->adc_got ? FPGA_HFOSC_HZ / c->adc_div : 0u;
    last_cap.la_rate_hz = c->la_got ? FPGA_HFOSC_HZ / c->la_div : 0u;
    if (last_cap.valid)
        psram_regions_track(signal_engine_adc_cap_base(), c->adc_got * 2u, signal_engine_la_cap_base(), c->la_got * 2u);
}

static void seqcap_end(void)
{
    seqcap.active = false;
    heavy_release(SEQCAP_CONN);
}

int seq_cap_pod(int op, seq_cap_t *c)
{
    switch (op) {
    case SEQ_CAP_ARM: {
        if (!command_handler_acquire_adc(SEQCAP_CONN)) return -1;
        static const analog_path_t k_src[] = { ANALOG_PATH_OFF, ANALOG_PATH_ADC_EXT, ANALOG_PATH_CAL1, ANALOG_PATH_CAL2, ANALOG_PATH_CURRENT_IN };
        if (c->adc_on && c->adc_src && c->adc_src < 5u) {
            if (analog_path_set(k_src[c->adc_src]) != 0) { heavy_release(SEQCAP_CONN); return -1; }
            sleep_min_ms(20);    /* the relays and the front end settle, as adc_read */
        }
        c->adc_range = adc_range_get() == ADC_RANGE_LOW;
        last_cap.valid = false;   /* the regions are written over */
        (void)fpga_set_trigger(0u, 0u);          /* the run's write starts it, no pin trigger (-2: none on this gateware) */
        if (fpga_set_capture_bases(0u, c->adc_n ? c->adc_base : signal_engine_adc_cap_base()) != 0) { heavy_release(SEQCAP_CONN); return -1; }
        if (fpga_set_dac_stop_after_us(0u) != 0 || fpga_seq_capture_arm(c->adc_n, c->la_n) != 0) {
            heavy_release(SEQCAP_CONN);
            return -1;
        }
        seqcap.active = true;
        return 0;
    }
    case SEQ_CAP_STARTED:
        fpga_seq_capture_started(c->adc_n, c->adc_div, c->la_n, c->la_div);
        return 0;
    case SEQ_CAP_POLL: {
        const int r = fpga_capture_psram_wait();
        if (r == 0) return 1;
        if (r > 0) {   /* done: the bus is held */
            if (c->adc_n >= 4u && fpga_capture_adc_sentinel_survived()) {
                fpga_capture_psram_release();
                signal_engine_psram_report_wedge();
                seqcap_end();
                return -SEQ_CAPE_NOT_WRITTEN;
            }
            c->la_got = c->la_n;
            c->adc_got = c->adc_n;
            seqcap_publish(c);
            fpga_capture_psram_release();
            seqcap_end();
            return 0;
        }
        const bool ovf = signal_engine_last_cap_overflowed();
        fpga_capture_abort();   /* a timeout leaves the fabric capturing */
        seqcap_end();
        return ovf ? -SEQ_CAPE_OVERFLOW : -SEQ_CAPE_TIMEOUT;
    }
    case SEQ_CAP_STOP:
        fpga_capture_abort();
        seqcap_publish(c);
        seqcap_end();
        return 0;
    default:
        return -1;
    }
}
