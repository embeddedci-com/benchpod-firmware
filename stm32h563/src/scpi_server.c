#include "scpi_server.h"
#include "sensor_def_int.h"   /* sd_sin: libm's sinf is 3.5 KB */
#include "command_handler.h"
#include "at_driver.h"
#include "signal_engine.h"
#include "target_power.h"
#include "bp_errors.h"
#include "wifi_manager.h"
#include "device_identity.h"
#include "b64url.h"
#include "watchdog.h"
#include "dac_limits.h"
#include "adc_pool.h"
#include "version.h"      /* FIRMWARE_VERSION: the *IDN? firmware field */
#include "pico/time.h"   /* make_timeout_time_ms / time_reached / sleep_ms */

#include "scpi/scpi.h"
#include "bp_log.h"

#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>

/* SCPI (IEEE-488.2 / SCPI-99) interface, implemented on libscpi
   (j123b567/scpi-parser).  Shares the single ESP-AT TCP server with the JSON
   protocol; command_handler routes a connection here once its first byte is
   not '{'.  All actions reuse the same engine APIs as the JSON handler, and
   bulk sample data is returned as ASCII CSV. */


#define SCPI_INPUT_BUFFER_LENGTH 256
#define SCPI_ERROR_QUEUE_SIZE    16
#define RESP_BUF_SIZE            1024

/* ---- Instrument state (device-wide; one DAC/ADC) ---- */

typedef struct {
    char     shape;        /* 's' sine, 'q' square, 'r' ramp/sawtooth */
    float    freq;
    uint8_t  amplitude;
    uint8_t  offset;
    float    srate_hz;     /* 0 = auto-pick */
    uint32_t duration_ms;  /* 0 = continuous */
} src_cfg_t;

static src_cfg_t src;
static bool      output_on;
static size_t    sense_points;
static float     sense_srate_hz;   /* ADC capture clock for READ? (0 = max) */

/* SCPI's capture/replay trace lives in the shared sample pool (adc_pool.h), filled under the
   heavy gate it shares with JSON and the console. READ?/MEASure? capture into the pool's trace
   region; TRACe:DATA can overwrite it with a host-uploaded trace (16-bit little-endian samples,
   as the JSON `load`); the USER source shape replays it out the DAC as byte pairs, exactly like
   the JSON `replay`. The DAC BRAM holds SIGNAL_MAX_SAMPLES, so a longer capture replays its first
   SIGNAL_MAX_SAMPLES samples. Each fill takes a pool generation: once a JSON capture or upload
   has filled the pool since, the trace is gone (USER refuses, TRACe:POINts? says 0) instead of
   replaying the other client's data. DIAGnostic:PATTern? and :CAPture? use the pool's scratch
   region, so they never touch the trace. */
static uint32_t scpi_trace_gen;     /* the pool generation of the trace, 0 = none */
static size_t   scpi_replay_bytes;  /* valid bytes of the trace for replay (<= SIGNAL_BUF_SIZE) */

static bool scpi_trace_held(void) { return scpi_replay_bytes && adc_pool_holds(scpi_trace_gen); }

static void scpi_replay_set_samples(size_t n) {
    if (n > SIGNAL_MAX_SAMPLES) n = SIGNAL_MAX_SAMPLES;
    scpi_replay_bytes = n * 2u;
}

static void scpi_reset_state(void) {
    src.shape       = 's';
    src.freq        = 1000.0f;
    src.amplitude   = 127;
    src.offset      = 128;
    src.srate_hz    = 0.0f;
    src.duration_ms = 0;
    output_on       = false;
    sense_points    = 256;
    sense_srate_hz  = 0.0f;
    scpi_replay_bytes = 0;
    scpi_trace_gen    = 0;
}

/* 'u' (USER) replays the captured/uploaded buffer; it has no parametric
   generator, so the engine-name fallback is "sine" (only MEASure? consults
   this, and MEASure? with a USER shape is not a meaningful combination). */
static const char *shape_engine_name(char s) {
    return s == 'q' ? "square" : s == 'r' ? "sawtooth" : "sine";
}
static const char *shape_scpi_name(char s) {
    return s == 'q' ? "SQU" : s == 'r' ? "RAMP" : s == 'u' ? "USER" : "SIN";
}

/* ---- libscpi context + buffered response path ---- */

static scpi_t       scpi_ctx;
static char         scpi_input_buf[SCPI_INPUT_BUFFER_LENGTH];
static scpi_error_t scpi_err_queue[SCPI_ERROR_QUEUE_SIZE];

/* Only the hw worker task runs SCPI + device-wide state → one shared response buffer.
   conn_id for the in-flight line is carried in scpi_ctx.user_context. */
static char   resp_buf[RESP_BUF_SIZE];
static size_t resp_len;

static int cur_conn(scpi_t *ctx) { return (int)(intptr_t)ctx->user_context; }

/* Paced send.  A reply is queued into the connection's TX ring (conn_tx, 2 KB),
   which the net task drains into lwIP.  READ?/MEASure? can return 4096 values
   (~24 KB of CSV), and at_send_data() is all or nothing (it queues none of a write
   the ring cannot take whole), so a reply is sent in pieces as the ring drains.

   The hw worker serves every connection, so it must not wait on one peer's ring.
   What does not fit right away is kept in the sample pool's scratch region
   (adc_pool.h, under the heavy gate like the JSON bulk send) and scpi_poll() sends
   it from the worker loop.  The connection's next bytes wait in a small hold
   buffer until the reply is out (SCPI answers in order), then run.  A peer that
   takes nothing for SCPI_SEND_STALL_MS (not reading, or gone) has its reply
   abandoned and the connection closed.

   When the pool is busy (another client's capture), or a client sends more than
   the hold buffer while its reply waits, the send blocks as it always did: 1 ms
   sleeps that feed the worker's watchdog heartbeat. */
#ifndef SCPI_SEND_STALL_MS
#define SCPI_SEND_STALL_MS   5000u
#endif
#define SCPI_SEND_MIN_CHUNK  256u   /* don't dribble: wait for this much room (or the rest) */

/* Scratch layout: DIAGnostic:PATTern?/CAPture? input first, then the reply, then held input. */
#define SCPI_OUT_OFF   SIGNAL_BUF_SIZE
#define SCPI_HOLD_MAX  1024u
#define SCPI_OUT_MAX   (ADC_POOL_SCRATCH_BYTES - SCPI_OUT_OFF - SCPI_HOLD_MAX)
_Static_assert(SCPI_OUT_MAX >= 6u * SIGNAL_BUF_SIZE + 64u, "a full READ? reply fits the pool");

static struct {
    bool            active;    /* a reply is waiting in the pool; this conn holds the gate */
    int             conn;
    size_t          len, off;  /* reply bytes kept / sent */
    size_t          hold_len;  /* input bytes that arrived meanwhile */
    absolute_time_t stall_deadline;
} out;

static char    *out_buf(void)  { return (char *)adc_pool_scratch() + SCPI_OUT_OFF; }
static uint8_t *hold_buf(void) { return adc_pool_scratch() + ADC_POOL_SCRATCH_BYTES - SCPI_HOLD_MAX; }

static bool resp_aborted;   /* this line's reply was abandoned; drop the rest of it */

static void out_end(void) {
    if (!out.active) return;
    out.active   = false;
    out.hold_len = 0;
    command_handler_release_adc(out.conn);
}

static void resp_abort(int conn, const char *why, size_t sent, size_t len) {
    log_printf("[scpi] conn %d: reply aborted (%s) after %u of %u bytes of this chunk; closing\n",
           conn, why, (unsigned)sent, (unsigned)len);
    at_close_connection(conn);
    resp_aborted = true;
    if (out.active && out.conn == conn) out_end();
}

/* The blocking send (the fallback, see above). */
static int send_paced(int conn, const char *buf, size_t len) {
    if (resp_aborted) return -1;
    absolute_time_t stall_deadline = make_timeout_time_ms(SCPI_SEND_STALL_MS);
    size_t off = 0;
    while (off < len) {
        size_t want  = len - off;
        size_t avail = at_send_avail(conn);
        size_t need  = want < SCPI_SEND_MIN_CHUNK ? want : SCPI_SEND_MIN_CHUNK;
        if (avail < need) {
            if (time_reached(stall_deadline)) {
                resp_abort(conn, "send buffer stalled", off, len);
                return -1;
            }
            watchdog_heartbeat(WD_TASK_WORKER, "worker");
            sleep_ms(1);
            continue;
        }
        size_t n = want < avail ? want : avail;
        if (at_send_data(conn, (const uint8_t *)buf + off, n) != 0) {
            resp_abort(conn, "send failed", off, len);
            return -1;
        }
        off += n;
        stall_deadline = make_timeout_time_ms(SCPI_SEND_STALL_MS);   /* progress */
    }
    return 0;
}

/* Send what the ring takes now: 1 all sent, 0 more to go, -1 abandoned. */
static int out_pump(void) {
    while (out.off < out.len) {
        size_t want  = out.len - out.off;
        size_t avail = at_send_avail(out.conn);
        size_t need  = want < SCPI_SEND_MIN_CHUNK ? want : SCPI_SEND_MIN_CHUNK;
        if (avail < need) {
            if (!time_reached(out.stall_deadline)) return 0;
            resp_abort(out.conn, "send buffer stalled", out.off, out.len);
            return -1;
        }
        size_t n = want < avail ? want : avail;
        if (at_send_data(out.conn, (const uint8_t *)out_buf() + out.off, n) != 0) {
            resp_abort(out.conn, "send failed", out.off, out.len);
            return -1;
        }
        out.off += n;
        out.stall_deadline = make_timeout_time_ms(SCPI_SEND_STALL_MS);   /* progress */
    }
    return 1;
}

/* The reply is out: free the pool, then run the input that waited for it. */
static void out_done(void) {
    int    conn = out.conn;
    size_t n    = out.hold_len;
    out_end();
    if (n) command_handler_process(conn, hold_buf(), n);   /* a new reply may hold the rest again */
}

/* Queue reply bytes: straight into the ring when they fit and nothing waits, else after the
   bytes already kept. */
static int emit(int conn, const char *buf, size_t len) {
    if (resp_aborted) return -1;
    if (!(out.active && out.conn == conn)) {
        if (at_send_avail(conn) >= len) {
            if (at_send_data(conn, (const uint8_t *)buf, len) == 0) return 0;
            resp_abort(conn, "send failed", 0, len);
            return -1;
        }
        if (out.active || !command_handler_acquire_adc(conn)) return send_paced(conn, buf, len);
        out.active = true;
        out.conn   = conn;
        out.len    = out.off = out.hold_len = 0;
        out.stall_deadline = make_timeout_time_ms(SCPI_SEND_STALL_MS);
    }
    if (len > SCPI_OUT_MAX - out.len) {
        /* Several big queries on one line: send what is kept first, then keep going. */
        if (send_paced(conn, out_buf() + out.off, out.len - out.off) != 0) return -1;
        out.len = out.off = 0;
    }
    memcpy(out_buf() + out.len, buf, len);
    out.len += len;
    return 0;
}

void scpi_poll(void) {
    if (out.active && out_pump() == 1) out_done();
}

bool scpi_out_busy(void) { return out.active; }

bool scpi_out_hold(int conn_id, const uint8_t *buf, size_t len) {
    while (out.active && out.conn == conn_id) {
        if (len <= SCPI_HOLD_MAX - out.hold_len) {
            memmove(hold_buf() + out.hold_len, buf, len);   /* buf may lie in the hold buffer */
            out.hold_len += len;
            return true;
        }
        /* More than the hold buffer: finish the reply the blocking way, run what waited. */
        resp_aborted = false;   /* outside a line: only this reply counts */
        if (send_paced(conn_id, out_buf() + out.off, out.len - out.off) != 0) { out_end(); return false; }
        out.off = out.len;
        out_done();
    }
    return false;
}

/* libscpi calls write in fragments; batch into resp_buf and emit on flush (or
   when full) so a short query is one send instead of many. */
static size_t cb_write(scpi_t *ctx, const char *data, size_t len) {
    int conn = cur_conn(ctx);
    if (resp_aborted) return len;   /* already logged + closing: discard the rest */
    size_t off = 0;
    while (off < len) {
        if (resp_len == RESP_BUF_SIZE) {
            int rc = emit(conn, resp_buf, resp_len);
            resp_len = 0;
            if (rc != 0) return len;   /* aborted: drop the remainder */
        }
        size_t space = RESP_BUF_SIZE - resp_len;
        size_t n = (len - off) < space ? (len - off) : space;
        memcpy(resp_buf + resp_len, data + off, n);
        resp_len += n;
        off += n;
    }
    return len;
}

static scpi_result_t cb_flush(scpi_t *ctx) {
    int conn = cur_conn(ctx);
    if (resp_len > 0) {
        (void)emit(conn, resp_buf, resp_len);
        resp_len = 0;
    }
    return SCPI_RES_OK;
}

static int cb_error(scpi_t *ctx, int_fast16_t err) {
    (void)ctx;
    log_printf("[scpi] error %d: %s\n", (int)err, SCPI_ErrorTranslate((int16_t)err));
    return 0;
}

static scpi_result_t cb_control(scpi_t *ctx, scpi_ctrl_name_t ctrl, scpi_reg_val_t val) {
    (void)ctx; (void)ctrl; (void)val;
    return SCPI_RES_OK;
}

/* *RST handler (interface reset) — stop output, restore defaults. */
static scpi_result_t cb_reset(scpi_t *ctx) {
    (void)ctx;
    dac_stop();
    scpi_reset_state();
    return SCPI_RES_OK;
}

/* ---- SYSTem custom queries ---- */

static scpi_result_t scpi_system_pingQ(scpi_t *ctx) {
    SCPI_ResultMnemonic(ctx, "PONG");
    return SCPI_RES_OK;
}

static scpi_result_t scpi_wifi_stateQ(scpi_t *ctx) {
    const char *s;
    switch (wifi_get_state()) {
        case WIFI_DISCONNECTED: s = "DISCONNECTED"; break;
        case WIFI_CONNECTING:   s = "CONNECTING";   break;
        case WIFI_CONNECTED:    s = "CONNECTED";    break;
        case WIFI_READY:        s = "READY";        break;
        default:                s = "UNKNOWN";      break;
    }
    SCPI_ResultMnemonic(ctx, s);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_wifi_rssiQ(scpi_t *ctx) {
    int rssi = 0;
    if (wifi_get_rssi(&rssi) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    SCPI_ResultInt32(ctx, rssi);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_lan_ipQ(scpi_t *ctx) {
    SCPI_ResultMnemonic(ctx, wifi_get_ip());
    return SCPI_RES_OK;
}

/* ---- Device identity (Ed25519) ----
   PUBlic? returns the base64url public key.  POP? <nonce> signs the supplied
   base64url nonce and returns the base64url signature (proof of possession). */

#define IDENT_NONCE_MAX 128   /* max nonce length we will sign, in bytes */

static scpi_result_t scpi_identity_publicQ(scpi_t *ctx) {
    uint8_t pub[DEVICE_ID_PUBLIC_LEN];
    if (device_identity_get_public(pub) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_SYSTEM_ERROR);
        return SCPI_RES_ERR;
    }
    char b64[B64URL_ENCODED_LEN(DEVICE_ID_PUBLIC_LEN) + 1];
    b64url_encode(pub, sizeof(pub), b64, sizeof(b64));
    SCPI_ResultMnemonic(ctx, b64);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_identity_popQ(scpi_t *ctx) {
    char   nonce_b64[B64URL_ENCODED_LEN(IDENT_NONCE_MAX) + 4];
    size_t b64_len = 0;
    if (!SCPI_ParamCopyText(ctx, nonce_b64, sizeof(nonce_b64), &b64_len, TRUE)) {
        return SCPI_RES_ERR;   /* libscpi already queued the parameter error */
    }

    uint8_t nonce[IDENT_NONCE_MAX];
    size_t  nonce_len = 0;
    if (b64url_decode(nonce_b64, nonce, sizeof(nonce), &nonce_len) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
        return SCPI_RES_ERR;
    }

    uint8_t sig[DEVICE_ID_SIG_LEN];
    /* Proof-of-possession context — a signature obtained here can't be replayed
       as cloud WS auth (which uses DEVICE_ID_CTX_WS_AUTH). See device_identity.h. */
    if (device_identity_sign_ctx(DEVICE_ID_CTX_POP, nonce, nonce_len, sig) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_SYSTEM_ERROR);
        return SCPI_RES_ERR;
    }

    char b64[B64URL_ENCODED_LEN(DEVICE_ID_SIG_LEN) + 1];
    b64url_encode(sig, sizeof(sig), b64, sizeof(b64));
    SCPI_ResultMnemonic(ctx, b64);
    return SCPI_RES_OK;
}

/* ---- SOURce config ---- */

static const scpi_choice_def_t shape_choices[] = {
    {"SINusoid", 's'},
    {"SQUare",   'q'},
    {"RAMP",     'r'},
    {"USER",     'u'},   /* replay the captured/uploaded trace buffer */
    SCPI_CHOICE_LIST_END,
};

static scpi_result_t scpi_src_function(scpi_t *ctx) {
    int32_t tag;
    if (!SCPI_ParamChoice(ctx, shape_choices, &tag, TRUE)) return SCPI_RES_ERR;
    src.shape = (char)tag;
    return SCPI_RES_OK;
}
static scpi_result_t scpi_src_functionQ(scpi_t *ctx) {
    SCPI_ResultMnemonic(ctx, shape_scpi_name(src.shape));
    return SCPI_RES_OK;
}

static scpi_result_t scpi_src_freq(scpi_t *ctx) {
    scpi_number_t num;
    if (!SCPI_ParamNumber(ctx, scpi_special_numbers_def, &num, TRUE)) return SCPI_RES_ERR;
    if (num.special) {
        switch (num.content.tag) {
            case SCPI_NUM_MIN: src.freq = 1.0f;       break;
            case SCPI_NUM_MAX: src.freq = 1.0e6f;     break;
            case SCPI_NUM_DEF: src.freq = 1000.0f;    break;
            default:
                SCPI_ErrorPush(ctx, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
                return SCPI_RES_ERR;
        }
    } else {
        if (num.content.value <= 0.0) {
            SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
            return SCPI_RES_ERR;
        }
        src.freq = (float)num.content.value;   /* unit prefix (k/M) already applied */
    }
    return SCPI_RES_OK;
}
static scpi_result_t scpi_src_freqQ(scpi_t *ctx) {
    SCPI_ResultDouble(ctx, (double)src.freq);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_src_ampl(scpi_t *ctx) {
    uint32_t v;
    if (!SCPI_ParamUInt32(ctx, &v, TRUE)) return SCPI_RES_ERR;
    if (v > 255) { SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE); return SCPI_RES_ERR; }
    src.amplitude = (uint8_t)v;
    return SCPI_RES_OK;
}
static scpi_result_t scpi_src_amplQ(scpi_t *ctx) {
    SCPI_ResultUInt32(ctx, src.amplitude);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_src_offset(scpi_t *ctx) {
    uint32_t v;
    if (!SCPI_ParamUInt32(ctx, &v, TRUE)) return SCPI_RES_ERR;
    if (v > 255) { SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE); return SCPI_RES_ERR; }
    src.offset = (uint8_t)v;
    return SCPI_RES_OK;
}
static scpi_result_t scpi_src_offsetQ(scpi_t *ctx) {
    SCPI_ResultUInt32(ctx, src.offset);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_src_srate(scpi_t *ctx) {
    double mhz;
    if (!SCPI_ParamDouble(ctx, &mhz, TRUE)) return SCPI_RES_ERR;
    if (mhz < 0.0) { SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE); return SCPI_RES_ERR; }
    src.srate_hz = mhz > 0.0 ? (float)(mhz * 1.0e6) : 0.0f;   /* 0 = auto */
    return SCPI_RES_OK;
}
static scpi_result_t scpi_src_srateQ(scpi_t *ctx) {
    SCPI_ResultDouble(ctx, (double)(src.srate_hz / 1.0e6f));
    return SCPI_RES_OK;
}

static scpi_result_t scpi_src_duration(scpi_t *ctx) {
    uint32_t v;
    if (!SCPI_ParamUInt32(ctx, &v, TRUE)) return SCPI_RES_ERR;
    src.duration_ms = v;
    return SCPI_RES_OK;
}
static scpi_result_t scpi_src_durationQ(scpi_t *ctx) {
    SCPI_ResultUInt32(ctx, src.duration_ms);
    return SCPI_RES_OK;
}

/* ---- OUTPut[:STATe] — DAC waveform enable ---- */

/* The DAC output limits (dac_limits) apply here exactly as on the JSON API: with limits set,
   raw waveforms are refused there (generate/replay/measure), so SCPI must refuse them too or it
   is a way around them. Pushes -221 "Settings conflict" with the same reason text. */
static bool scpi_refused_by_limits(scpi_t *ctx, const char *what) {
    const char *why = dac_limits_check_raw(what);
    if (!why) return false;
    SCPI_ErrorPushEx(ctx, SCPI_ERROR_SETTINGS_CONFLICT, (char *)why, strlen(why));
    return true;
}

/* The safe-mode and digital-board refusals a JSON command gets (cmd_gate.h), asked with the JSON
   verb this SCPI command stands for: OUTPut = generate (OFF = dac_stop), READ? = capture,
   MEASure? = measure, DIAGnostic:CAPture? = capture_dual, TRACe:DATA = load, DIGital = la.
   Commands that touch no hardware (the SOURce/SENSe settings, PATTern?) or only what runs in
   safe mode (target power, identity, network) are not asked. True = refused, error queued:
   -240 in safe mode, -241 on the digital-only board, -200 with "BP0128 ..." while shut down for heat. */
static bool scpi_refused_by_gate(scpi_t *ctx, const char *verb, const char *json) {
    const char *why = command_handler_device_gate(verb, json);
    if (!why) return false;
    bp_errcode_t code = BP_E_NONE;
    (void)bp_err_noted(why, &code, NULL);
    SCPI_ErrorPushEx(ctx, code == BP_E_POD_TOO_HOT ? SCPI_ERROR_EXECUTION_ERROR
                          : strncmp(why, "safe mode", 9) == 0 ? SCPI_ERROR_HARDWARE_ERROR
                                                              : SCPI_ERROR_HARDWARE_MISSING,
                     (char *)why, strlen(why));
    return true;
}

static int output_start(void) {
    int rc;
    switch (src.shape) {
        case 'q': rc = dac_generate_square(src.freq, src.amplitude, src.offset,
                                           src.duration_ms, src.srate_hz); break;
        case 'r': rc = dac_generate_sawtooth(src.freq, src.amplitude, src.offset,
                                             src.duration_ms, src.srate_hz); break;
        case 'u': /* USER: replay the captured/uploaded buffer at SOURce:SRATe */
                  if (scpi_replay_bytes < 2u || !scpi_trace_held()) return -1;
                  rc = dac_generate_arbitrary_rate((const uint8_t *)adc_pool,
                                                   scpi_replay_bytes & ~(size_t)1u,
                                                   true, src.srate_hz); break;
        default:  rc = dac_generate_sine(src.freq, src.amplitude, src.offset,
                                         src.duration_ms, src.srate_hz); break;
    }
    if (rc == 0) output_on = true;
    return rc;
}

static scpi_result_t scpi_output(scpi_t *ctx) {
    scpi_bool_t on;
    if (!SCPI_ParamBool(ctx, &on, TRUE)) return SCPI_RES_ERR;
    if (scpi_refused_by_gate(ctx, on ? "generate" : "dac_stop", NULL)) return SCPI_RES_ERR;
    if (on) {
        if (scpi_refused_by_limits(ctx, "OUTPut")) return SCPI_RES_ERR;
        if (output_start() != 0) {
            SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
            return SCPI_RES_ERR;
        }
    } else {
        if (dac_stop() != 0) {
            SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
            return SCPI_RES_ERR;
        }
        output_on = false;
    }
    return SCPI_RES_OK;
}
static scpi_result_t scpi_outputQ(scpi_t *ctx) {
    SCPI_ResultBool(ctx, output_on);
    return SCPI_RES_OK;
}

/* ---- SENSe:SWEep:POINts ---- */

static scpi_result_t scpi_points(scpi_t *ctx) {
    uint32_t v;
    if (!SCPI_ParamUInt32(ctx, &v, TRUE)) return SCPI_RES_ERR;
    if (v == 0 || v > SIGNAL_BUF_SIZE) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    sense_points = (size_t)v;
    return SCPI_RES_OK;
}
static scpi_result_t scpi_pointsQ(scpi_t *ctx) {
    SCPI_ResultUInt32(ctx, (uint32_t)sense_points);
    return SCPI_RES_OK;
}

/* SENSe:SRATe — ADC capture sample clock in MHz (0 = the maximum, about 0.4 MHz: the ADC
   engine's divider floor of 60 at 24 MHz, see adc_min_divider in signal_engine.c).  A lower
   rate stretches the READ? capture window so a slow waveform fits the buffer
   (e.g. 0.08 → 80 kS/s → 4096 samples ≈ 51 ms). */
static scpi_result_t scpi_sense_srate(scpi_t *ctx) {
    double mhz;
    if (!SCPI_ParamDouble(ctx, &mhz, TRUE)) return SCPI_RES_ERR;
    if (mhz < 0.0) { SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE); return SCPI_RES_ERR; }
    sense_srate_hz = mhz > 0.0 ? (float)(mhz * 1.0e6) : 0.0f;
    return SCPI_RES_OK;
}
static scpi_result_t scpi_sense_srateQ(scpi_t *ctx) {
    SCPI_ResultDouble(ctx, (double)(sense_srate_hz / 1.0e6f));
    return SCPI_RES_OK;
}

/* ---- READ? / MEASure? / DIAGnostic:PATTern? — CSV sample data ---- */

static scpi_result_t scpi_readQ(scpi_t *ctx) {
    int conn = cur_conn(ctx);
    size_t n = sense_points;
    uint32_t v;
    if (SCPI_ParamUInt32(ctx, &v, FALSE)) {            /* optional inline count */
        if (v == 0 || v > SIGNAL_BUF_SIZE) {
            SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
            return SCPI_RES_ERR;
        }
        n = (size_t)v;
    }
    if (scpi_refused_by_gate(ctx, "capture", NULL)) return SCPI_RES_ERR;
    if (!command_handler_acquire_adc(conn)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);   /* ADC busy */
        return SCPI_RES_ERR;
    }
    scpi_trace_gen = adc_pool_take();
    if (adc_capture_psram(adc_pool, n, sense_srate_hz) != 0) {
        command_handler_release_adc(conn);
        scpi_replay_bytes = 0;   /* the pool holds part of a capture now, not the old trace */
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    command_handler_release_adc(conn);
    /* Leave the capture in the buffer so SOURce:FUNCtion USER + OUTPut ON can
       replay this exact trace out the DAC. */
    scpi_replay_set_samples(n);
    /* Sent after the release: every pool user runs on the hw worker, which is busy here. */
    SCPI_ResultArrayUInt16(ctx, adc_pool, n, SCPI_FORMAT_ASCII);
    return SCPI_RES_OK;
}

static scpi_result_t scpi_measureQ(scpi_t *ctx) {
    int conn = cur_conn(ctx);
    size_t n = sense_points;
    if (scpi_refused_by_gate(ctx, "measure", NULL)) return SCPI_RES_ERR;
    if (scpi_refused_by_limits(ctx, "MEASure?")) return SCPI_RES_ERR;   /* it plays a waveform */
    if (!command_handler_acquire_adc(conn)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    /* Phase-locked DAC waveform + 16-bit ADC->PSRAM (measure_psram stops the DAC
       itself).  Blocking is fine here — SCPI is synchronous — and bounded by the
       real capture time. */
    scpi_trace_gen = adc_pool_take();
    int rc = measure_psram(adc_pool, shape_engine_name(src.shape), src.freq,
                           src.amplitude, src.offset, n, src.srate_hz);
    output_on = false;
    command_handler_release_adc(conn);
    if (rc != 0) {
        scpi_replay_bytes = 0;   /* the pool holds part of a capture now, not the old trace */
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);   /* measure failed */
        return SCPI_RES_ERR;
    }
    scpi_replay_set_samples(n);
    SCPI_ResultArrayUInt16(ctx, adc_pool, n, SCPI_FORMAT_ASCII);
    return SCPI_RES_OK;
}

static const scpi_choice_def_t pattern_choices[] = {
    {"SINusoid", 0},
    {"COUNter",  1},
    {"RAMP",     2},
    {"CONStant", 3},
    SCPI_CHOICE_LIST_END,
};

static scpi_result_t scpi_diag_patternQ(scpi_t *ctx) {
    int conn = cur_conn(ctx);
    int32_t pat;
    if (!SCPI_ParamChoice(ctx, pattern_choices, &pat, TRUE)) return SCPI_RES_ERR;

    uint32_t value = 255;   /* used by CONStant */
    SCPI_ParamUInt32(ctx, &value, FALSE);
    size_t n = 256;
    uint32_t pts;
    if (SCPI_ParamUInt32(ctx, &pts, FALSE)) {
        if (pts == 0 || pts > SIGNAL_BUF_SIZE) {
            SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
            return SCPI_RES_ERR;
        }
        n = (size_t)pts;
    }

    if (!command_handler_acquire_adc(conn)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    uint8_t *scpi_adc_buf = adc_pool_scratch();   /* n <= SIGNAL_BUF_SIZE */
    switch (pat) {
        case 3: /* CONStant */
            memset(scpi_adc_buf, (uint8_t)value, n);
            break;
        case 1: /* COUNter */
            for (size_t i = 0; i < n; i++) scpi_adc_buf[i] = (uint8_t)(i & 0xFF);
            break;
        case 2: /* RAMP */
            for (size_t i = 0; i < n; i++)
                scpi_adc_buf[i] = (uint8_t)((i * 255u) / (n > 1 ? n - 1 : 1));
            break;
        default: /* SINusoid */
            for (size_t i = 0; i < n; i++) {
                float angle = 2.0f * 3.14159265f * (float)i / (float)n;
                int32_t v = (int32_t)((float)sd_sin(angle) * 100.0f) + 128;
                if (v < 0)   v = 0;
                if (v > 255) v = 255;
                scpi_adc_buf[i] = (uint8_t)v;
            }
            break;
    }
    command_handler_release_adc(conn);
    SCPI_ResultArrayUInt8(ctx, scpi_adc_buf, n, SCPI_FORMAT_ASCII);
    return SCPI_RES_OK;
}

/* ---- DIAGnostic:CAPture? [<adc_n>][,<la_n>] ----
   v2: simultaneously capture adc_n ADC + la_n raw 14-ch LA samples off ONE trigger
   and return them as CSV: the adc_n ADC samples first, then the la_n LA words (low
   14 bits = LA1..LA14).  Protocol decode is done off-device.  Defaults 16 + 16. */
#define SCPI_CAP_MAX 128u
static scpi_result_t scpi_diag_captureQ(scpi_t *ctx) {
    int conn = cur_conn(ctx);
    uint32_t an = 16, ln = 16, v;
    if (SCPI_ParamUInt32(ctx, &v, FALSE)) an = v;   /* optional inline counts */
    if (SCPI_ParamUInt32(ctx, &v, FALSE)) ln = v;
    if (an > SCPI_CAP_MAX || ln > SCPI_CAP_MAX || (an == 0 && ln == 0)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    char gate_json[40];   /* an LA-only capture is fine on the digital board */
    snprintf(gate_json, sizeof(gate_json), "{\"adc_samples\":%lu}", (unsigned long)an);
    if (scpi_refused_by_gate(ctx, "capture_dual", gate_json)) return SCPI_RES_ERR;
    if (!command_handler_acquire_adc(conn)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);   /* ADC busy */
        return SCPI_RES_ERR;
    }
    uint16_t *adcb = (uint16_t *)adc_pool_scratch();   /* pool scratch: SCPI_CAP_MAX each */
    uint16_t *lab  = adcb + SCPI_CAP_MAX;
    int rc = fpga_dual_capture(an ? adcb : NULL, (uint16_t)an, 240,
                               ln ? lab : NULL, (uint16_t)ln, 24);
    command_handler_release_adc(conn);
    if (rc != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    /* One CSV list: libscpi puts the separator between results, so two arrays read as one. */
    for (uint32_t i = 0; i < ln; i++) lab[i] &= 0x3FFFu;   /* LA1..LA14 */
    SCPI_ResultArrayUInt16(ctx, adcb, an, SCPI_FORMAT_ASCII);
    SCPI_ResultArrayUInt16(ctx, lab, ln, SCPI_FORMAT_ASCII);
    return SCPI_RES_OK;
}

/* ---- TRACe — upload a waveform for replay ----
   TRACe:DATA <offset>,"<base64url>" uploads one chunk of raw sample bytes (16-bit
   little-endian samples, at most SIGNAL_BUF_SIZE bytes) into the replay buffer.  A full trace won't fit one 256-byte line, so the host
   sends offset 0 first then successive offsets (≤150 bytes/chunk).  Replay the
   result with SOURce:FUNCtion USER; OUTPut ON.  TRACe:POINts? reports the
   loaded length in samples. */
static scpi_result_t scpi_trace_data(scpi_t *ctx) {
    uint32_t offset;
    if (!SCPI_ParamUInt32(ctx, &offset, TRUE)) return SCPI_RES_ERR;
    if (offset > SIGNAL_BUF_SIZE) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    if (scpi_refused_by_gate(ctx, "load", NULL)) return SCPI_RES_ERR;

    /* A parameter can't be longer than the line it rode in on (SCPI_INPUT_BUFFER_LENGTH);
       sizing this for a whole 4 KB trace put 5.5 KB on the 12 KB worker stack. */
    char   data_b64[SCPI_INPUT_BUFFER_LENGTH];
    size_t b64_len = 0;
    if (!SCPI_ParamCopyText(ctx, data_b64, sizeof(data_b64), &b64_len, TRUE)) {
        return SCPI_RES_ERR;   /* libscpi already queued the parameter error */
    }

    /* The pool is shared: write it under the heavy gate, and take it over (a new trace) when a
       JSON capture or upload has filled it since this trace was ours. */
    int conn = cur_conn(ctx);
    if (!command_handler_acquire_adc(conn)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);   /* a capture or upload is running */
        return SCPI_RES_ERR;
    }
    if (!adc_pool_holds(scpi_trace_gen)) scpi_trace_gen = adc_pool_take();
    size_t dec_len = 0;
    int rc = b64url_decode(data_b64, (uint8_t *)adc_pool + offset, SIGNAL_BUF_SIZE - offset, &dec_len);
    command_handler_release_adc(conn);
    if (rc != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
        return SCPI_RES_ERR;
    }
    scpi_replay_bytes = offset + dec_len;
    return SCPI_RES_OK;
}

static scpi_result_t scpi_trace_pointsQ(scpi_t *ctx) {
    SCPI_ResultUInt32(ctx, scpi_trace_held() ? (uint32_t)(scpi_replay_bytes / 2u) : 0u);   /* 16-bit samples */
    return SCPI_RES_OK;
}

/* ---- DIGital (GPIO) ---- */

static scpi_result_t scpi_dig_output(scpi_t *ctx) {
    uint32_t la, state;
    if (!SCPI_ParamUInt32(ctx, &la, TRUE))    return SCPI_RES_ERR;
    if (!SCPI_ParamUInt32(ctx, &state, TRUE)) return SCPI_RES_ERR;
    if (scpi_refused_by_gate(ctx, "gpio", NULL)) return SCPI_RES_ERR;
    /* The pin becomes a gpio output (JSON `gpio`), so it shows up in la_pins, is released with
       gpio mode off, and is refused while another function owns it. */
    int rc = command_handler_dig_output((unsigned)la, state != 0 ? 1 : 0);
    if (rc == -1) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    if (rc != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_SETTINGS_CONFLICT);
        return SCPI_RES_ERR;
    }
    return SCPI_RES_OK;
}

static scpi_result_t scpi_dig_step(scpi_t *ctx) {
    uint32_t la, steps, delay_us;
    if (!SCPI_ParamUInt32(ctx, &la, TRUE))       return SCPI_RES_ERR;
    if (!SCPI_ParamUInt32(ctx, &steps, TRUE))    return SCPI_RES_ERR;
    if (!SCPI_ParamUInt32(ctx, &delay_us, TRUE)) return SCPI_RES_ERR;
    if (steps == 0 || delay_us == 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    /* Optional direction channel: <dir_la>[,<dir>] driven before stepping. */
    uint32_t dir_la = 0, dir = 0;
    if (SCPI_ParamUInt32(ctx, &dir_la, FALSE)) {
        SCPI_ParamUInt32(ctx, &dir, FALSE);
        if (dir_la == 0) {
            SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
            return SCPI_RES_ERR;
        }
    }
    if (scpi_refused_by_gate(ctx, "la_step", NULL)) return SCPI_RES_ERR;
    /* Same ownership rules as the JSON `la_step`: free pins are claimed for the train. */
    int rc = command_handler_dig_step((unsigned)la, steps, delay_us, (unsigned)dir_la, dir != 0);
    if (rc == -2) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_SETTINGS_CONFLICT);
        return SCPI_RES_ERR;
    }
    if (rc == -3) {
        /* A step train is already running — device is busy, not a data error. */
        SCPI_ErrorPush(ctx, SCPI_ERROR_DEVICE_ERROR);
        return SCPI_RES_ERR;
    }
    if (rc != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    /* Non-blocking: returns immediately once the FPGA step train is started. */
    return SCPI_RES_OK;
}

/* DIGital:STEP:BUSY? — 1 while a step train is running, 0 once it completes. */
static scpi_result_t scpi_dig_step_busyQ(scpi_t *ctx) {
    if (scpi_refused_by_gate(ctx, "la_step", NULL)) return SCPI_RES_ERR;
    SCPI_ResultBool(ctx, command_handler_step_busy());
    return SCPI_RES_OK;
}

/* ---- OUTPut:POWer<n> — target eFuse power ---- */

static int efuse_from_cmd(scpi_t *ctx) {
    int32_t nums[1] = {1};
    SCPI_CommandNumbers(ctx, nums, 1, 1);
    return (int)nums[0];
}

static scpi_result_t scpi_pow_state(scpi_t *ctx) {
    int efuse = efuse_from_cmd(ctx);
    scpi_bool_t on;
    if (!SCPI_ParamBool(ctx, &on, TRUE)) return SCPI_RES_ERR;
    if (on && scpi_refused_by_gate(ctx, "target_power", NULL)) return SCPI_RES_ERR;
    const int rc = target_power_enable(efuse, on);
    if (rc != 0) {
        SCPI_ErrorPush(ctx, rc == TARGET_POWER_BLOCKED ? SCPI_ERROR_EXECUTION_ERROR : SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    return SCPI_RES_OK;
}
static scpi_result_t scpi_pow_stateQ(scpi_t *ctx) {
    target_power_status_t s;
    if (target_power_get_status(efuse_from_cmd(ctx), &s) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    SCPI_ResultBool(ctx, s.enabled);
    return SCPI_RES_OK;
}
static scpi_result_t scpi_pow_faultQ(scpi_t *ctx) {
    target_power_status_t s;
    if (target_power_get_status(efuse_from_cmd(ctx), &s) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    SCPI_ResultBool(ctx, s.fault);
    return SCPI_RES_OK;
}
static scpi_result_t scpi_pow_validQ(scpi_t *ctx) {
    target_power_status_t s;
    if (target_power_get_status(efuse_from_cmd(ctx), &s) != 0) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_DATA_OUT_OF_RANGE);
        return SCPI_RES_ERR;
    }
    if (!s.read_ok) {   /* the expander did not answer: unknown, not "invalid" */
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    SCPI_ResultBool(ctx, s.valid);
    return SCPI_RES_OK;
}

/* ---- Command table ---- */

static const scpi_command_t scpi_commands[] = {
    /* IEEE 488.2 mandated (handled by libscpi core) */
    {.pattern = "*CLS",  .callback = SCPI_CoreCls},
    {.pattern = "*ESE",  .callback = SCPI_CoreEse},
    {.pattern = "*ESE?", .callback = SCPI_CoreEseQ},
    {.pattern = "*ESR?", .callback = SCPI_CoreEsrQ},
    {.pattern = "*IDN?", .callback = SCPI_CoreIdnQ},
    {.pattern = "*OPC",  .callback = SCPI_CoreOpc},
    {.pattern = "*OPC?", .callback = SCPI_CoreOpcQ},
    {.pattern = "*RST",  .callback = SCPI_CoreRst},
    {.pattern = "*SRE",  .callback = SCPI_CoreSre},
    {.pattern = "*SRE?", .callback = SCPI_CoreSreQ},
    {.pattern = "*STB?", .callback = SCPI_CoreStbQ},
    {.pattern = "*TST?", .callback = SCPI_CoreTstQ},
    {.pattern = "*WAI",  .callback = SCPI_CoreWai},

    /* Required SCPI system nodes (libscpi core) */
    {.pattern = "SYSTem:ERRor[:NEXT]?", .callback = SCPI_SystemErrorNextQ},
    {.pattern = "SYSTem:ERRor:COUNt?",  .callback = SCPI_SystemErrorCountQ},
    {.pattern = "SYSTem:VERSion?",      .callback = SCPI_SystemVersionQ},

    /* Custom system queries */
    {.pattern = "SYSTem:PING?",                     .callback = scpi_system_pingQ},
    {.pattern = "SYSTem:WIFI:STATe?",               .callback = scpi_wifi_stateQ},
    {.pattern = "SYSTem:WIFI:RSSI?",                .callback = scpi_wifi_rssiQ},
    {.pattern = "SYSTem:COMMunicate:LAN:IPADdress?", .callback = scpi_lan_ipQ},

    /* Device identity (Ed25519) */
    {.pattern = "SYSTem:IDENtity:PUBlic?", .callback = scpi_identity_publicQ},
    {.pattern = "SYSTem:IDENtity:POP?",    .callback = scpi_identity_popQ},

    /* Source (waveform generation config) */
    {.pattern = "[SOURce]:FUNCtion[:SHAPe]",   .callback = scpi_src_function},
    {.pattern = "[SOURce]:FUNCtion[:SHAPe]?",  .callback = scpi_src_functionQ},
    {.pattern = "[SOURce]:FREQuency",          .callback = scpi_src_freq},
    {.pattern = "[SOURce]:FREQuency?",         .callback = scpi_src_freqQ},
    {.pattern = "[SOURce]:VOLTage[:AMPLitude]",  .callback = scpi_src_ampl},
    {.pattern = "[SOURce]:VOLTage[:AMPLitude]?", .callback = scpi_src_amplQ},
    {.pattern = "[SOURce]:VOLTage:OFFSet",     .callback = scpi_src_offset},
    {.pattern = "[SOURce]:VOLTage:OFFSet?",    .callback = scpi_src_offsetQ},
    {.pattern = "[SOURce]:SRATe",              .callback = scpi_src_srate},
    {.pattern = "[SOURce]:SRATe?",             .callback = scpi_src_srateQ},
    {.pattern = "[SOURce]:DURation",           .callback = scpi_src_duration},
    {.pattern = "[SOURce]:DURation?",          .callback = scpi_src_durationQ},

    /* Output enable (waveform) */
    {.pattern = "OUTPut[:STATe]",  .callback = scpi_output},
    {.pattern = "OUTPut[:STATe]?", .callback = scpi_outputQ},

    /* Sense (acquisition length + capture rate) */
    {.pattern = "SENSe:SWEep:POINts",  .callback = scpi_points},
    {.pattern = "SENSe:SWEep:POINts?", .callback = scpi_pointsQ},
    {.pattern = "SENSe:SRATe",         .callback = scpi_sense_srate},
    {.pattern = "SENSe:SRATe?",        .callback = scpi_sense_srateQ},

    /* Acquisition */
    {.pattern = "READ?",                .callback = scpi_readQ},
    {.pattern = "MEASure?",             .callback = scpi_measureQ},
    {.pattern = "DIAGnostic:PATTern?",  .callback = scpi_diag_patternQ},
    {.pattern = "DIAGnostic:CAPture?", .callback = scpi_diag_captureQ},

    /* Trace upload for replay (play back via SOURce:FUNCtion USER; OUTPut ON) */
    {.pattern = "TRACe[:DATA]",   .callback = scpi_trace_data},
    {.pattern = "TRACe:POINts?",  .callback = scpi_trace_pointsQ},

    /* Digital GPIO */
    {.pattern = "DIGital:OUTPut", .callback = scpi_dig_output},
    {.pattern = "DIGital:STEP",   .callback = scpi_dig_step},
    {.pattern = "DIGital:STEP:BUSY?", .callback = scpi_dig_step_busyQ},

    /* Target eFuse power */
    {.pattern = "OUTPut:POWer#[:STATe]",  .callback = scpi_pow_state},
    {.pattern = "OUTPut:POWer#[:STATe]?", .callback = scpi_pow_stateQ},
    {.pattern = "OUTPut:POWer#:FAULt?",   .callback = scpi_pow_faultQ},
    {.pattern = "OUTPut:POWer#:VALid?",   .callback = scpi_pow_validQ},

    SCPI_CMD_LIST_END,
};

static scpi_interface_t scpi_if = {
    .error   = cb_error,
    .write   = cb_write,
    .control = cb_control,
    .flush   = cb_flush,
    .reset   = cb_reset,
};

/* ---- Public entry points ---- */

static bool inited = false;

void scpi_push_execution_error(void) {
    if (inited) SCPI_ErrorPush(&scpi_ctx, SCPI_ERROR_EXECUTION_ERROR);
}

void scpi_dispatch_line(int conn_id, const char *line) {
    if (!inited) {
        scpi_reset_state();
        SCPI_Init(&scpi_ctx, scpi_commands, &scpi_if, scpi_units_def,
                  "EmbeddedCI", "BenchPod", "0", FIRMWARE_VERSION,
                  scpi_input_buf, SCPI_INPUT_BUFFER_LENGTH,
                  scpi_err_queue, SCPI_ERROR_QUEUE_SIZE);
        inited = true;
    }

    /* Route this line's response to the right TCP connection. */
    scpi_ctx.user_context = (void *)(intptr_t)conn_id;
    resp_len = 0;
    resp_aborted = false;

    /* command_handler already assembled one complete line (no terminator);
       feed it plus a terminator so libscpi parses and dispatches it now. */
    SCPI_Input(&scpi_ctx, line, (int)strlen(line));
    SCPI_Input(&scpi_ctx, "\r\n", 2);
    /* End of input: a line cut off inside a data block would otherwise wait for the rest of it and
       take the next line, which may be another client's. Here it is an error and is dropped. */
    SCPI_Input(&scpi_ctx, "", 0);
    if (out.active && out.conn == conn_id && out_pump() == 1) out_end();   /* the rest: scpi_poll */
}

void scpi_conn_closed(int conn_id) {
    if (out.active && out.conn == conn_id) out_end();   /* a reply still waiting is dropped */
}
