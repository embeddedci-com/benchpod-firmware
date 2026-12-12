/*
 * command_handler_can.c — CAN (FDCAN1 / TCAN1044) command handlers.
 *
 * Extracted verbatim from command_handler.c to keep that file focused on the
 * coupled instrument core. These handlers only touch the can_bus.c driver plus
 * the shared reply helpers (command_handler_internal.h); they hold no dispatch or
 * capture state. Dispatch is still driven by dispatch_line() in command_handler.c.
 */
#include "command_handler.h"
#include "command_handler_internal.h"
#include "at_driver.h"
#include "can_bus.h"
#include "can_timing.h"
#include "can_fault.h"
#include "bp_json.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* Flat-JSON accessors: same aliases command_handler.c uses, kept local so the
   moved handler bodies are byte-for-byte identical. */
#define json_get_value      bp_json_get
#define json_get_byte_array bp_json_byte_array
#define json_flag           bp_json_flag

/* ============================================================================
 * CAN (FDCAN1 / TCAN1044) — classic CAN and CAN FD over the on-board transceiver.
 * All single-reply (cloud-safe).  Loopback modes let a lone pod self-test.
 * ========================================================================== */

/* CAN byte-array fields ("data"/"reply_data") parse via the shared
   bp_json_byte_array (aliased to json_get_byte_array at the top of this file). */

/* Parse the frame fields shared by can_write and can_respond: data bytes (up
   to 64), the FD flags.  `fd` defaults to the bus (FD frames on an FD bus),
   `brs` to on.  Returns 0, or -1 with *err set. */
static int can_parse_frame(const char *json, const char *data_key, const char *fd_key,
                           const char *brs_key, can_frame_t *f, const char **err) {
    uint8_t data[CAN_FD_MAX_LEN + 1] = {0};
    int len = 0;
    json_get_byte_array(json, data_key, data, (int)sizeof(data), &len);
    can_status_t st; can_get_status(&st);
    const bool bus_fd = st.enabled && st.data_bitrate != 0u;
    char tmp[8];
    f->fd  = json_get_value(json, fd_key, tmp, sizeof(tmp)) ? json_flag(json, fd_key)
                                                            : (bus_fd && !f->rtr);
    f->brs = json_get_value(json, brs_key, tmp, sizeof(tmp)) ? json_flag(json, brs_key) : true;
    if (f->fd && f->rtr) { *err = "rtr needs a classic frame (CAN FD has no remote frames)"; return -1; }
    if (len > (int)CAN_FD_MAX_LEN) { *err = "data is longer than 64 bytes"; return -1; }
    if (len > 8 && !f->fd) {
        *err = bus_fd ? "more than 8 data bytes needs an FD frame"
                      : "more than 8 data bytes needs CAN FD (can_start with data_bitrate)";
        return -1;
    }
    f->dlc = (uint8_t)len;
    memcpy(f->data, data, (size_t)len);
    return 0;
}

/* can_start — bring FDCAN1 up (can_config up to firmware 3.10.13).  {"cmd":"can_start","bitrate":500000,
   "data_bitrate":2000000,"mode":"internal|external|normal|listen",
   "term":true|false}.  Defaults: bitrate 500000, classic CAN (no
   data_bitrate), mode normal, term off.  A data_bitrate turns CAN FD on, with
   bit-rate switching when it is above the bitrate. */
void handle_can_start(int conn_id, const char *json) {
    char br_s[12] = {0}, dbr_s[12] = {0}, mode_s[12] = {0};
    uint32_t bitrate = 500000u, data_bitrate = 0u;
    if (json_get_value(json, "bitrate", br_s, sizeof(br_s)))
        bitrate = (uint32_t)strtoul(br_s, NULL, 0);
    if (json_get_value(json, "data_bitrate", dbr_s, sizeof(dbr_s)))
        data_bitrate = (uint32_t)strtoul(dbr_s, NULL, 0);
    can_mode_t mode = CAN_MODE_NORMAL;
    if (json_get_value(json, "mode", mode_s, sizeof(mode_s)) &&
        can_mode_from_name(mode_s, &mode) != 0) {
        send_error(conn_id, "mode must be normal|internal|external|listen");
        return;
    }
    bool term = json_flag(json, "term");
    int rc = can_configure(bitrate, data_bitrate, mode, term);
    if (rc == -1) { send_error(conn_id, "unsupported bitrate (no exact bit timing)"); return; }
    if (rc == -3) {
        send_error(conn_id, "unsupported data_bitrate (no exact bit timing at 80 MHz; "
                            "1, 2, 4, 5 and 8 Mbit/s work)");
        return;
    }
    if (rc == -4) { send_error(conn_id, "data_bitrate must be from bitrate up to 8000000"); return; }
    if (rc != 0)  { send_error(conn_id, "can init failed"); return; }
    char payload[128];
    snprintf(payload, sizeof(payload),
             "{\"bitrate\":%lu,\"data_bitrate\":%lu,\"fd\":%s,\"mode\":\"%s\",\"term\":%s}",
             (unsigned long)bitrate, (unsigned long)data_bitrate,
             data_bitrate ? "true" : "false", can_mode_name(mode), term ? "true" : "false");
    send_ok_str(conn_id, payload);
}

/* can_write — queue one frame.
   {"cmd":"can_write","id":291,"ext":false,"rtr":false,"data":[1,2,3]}
   On a CAN FD bus frames are FD with bit-rate switching unless "fd":false
   (classic frame) or "brs":false. */
void handle_can_write(int conn_id, const char *json) {
    char id_s[12] = {0};
    if (!json_get_value(json, "id", id_s, sizeof(id_s))) { send_error(conn_id, "missing id"); return; }
    can_frame_t f = {0};
    f.id  = (uint32_t)strtoul(id_s, NULL, 0);
    f.ext = json_flag(json, "ext");
    f.rtr = json_flag(json, "rtr");
    const char *err = NULL;
    if (can_parse_frame(json, "data", "fd", "brs", &f, &err) != 0) { send_error(conn_id, err); return; }
    int rc = can_tx(&f);
    if (rc == -1) { send_error(conn_id, "can not enabled"); return; }
    if (rc == -2) { send_error(conn_id, "bus off"); return; }
    if (rc == -4) { send_error(conn_id, "invalid frame"); return; }
    if (rc != 0)  { send_error(conn_id, "tx failed (fifo full?)"); return; }
    /* dlc: bytes on the bus (an FD length is padded up to 12, 16, ... 64). */
    uint8_t len = f.dlc;
    if (f.fd) {
        int code = can_len_to_dlc(len, true);
        if (code >= 0) len = can_dlc_to_len((uint32_t)code);
    }
    can_status_t st; can_get_status(&st);
    const bool brs = f.fd && f.brs && st.data_bitrate > st.bitrate;
    const int faulted = can_tx_fault();   /* a can_fault rule took it */
    char payload[120];
    int n = snprintf(payload, sizeof(payload), "{\"id\":%lu,\"ext\":%s,\"dlc\":%u,\"fd\":%s,\"brs\":%s",
                     (unsigned long)f.id, f.ext ? "true" : "false", (unsigned)len,
                     f.fd ? "true" : "false", brs ? "true" : "false");
    if (faulted) n += snprintf(payload + n, sizeof(payload) - (size_t)n, ",\"faulted\":\"%s\"", can_fault_names[faulted]);
    snprintf(payload + n, sizeof(payload) - (size_t)n, "}");
    send_ok_str(conn_id, payload);
}

/* Room for one can_read frame object: 64 bytes x "255," plus the fields. */
#define CAN_READ_FRAME_MAX  (CAN_FD_MAX_LEN * 4u + 128u)
/* The whole reply must fit a cloud command reply (BP_CLOUD_REPLY_MAX = 1792)
   with room for the header and trailer: stop adding frames before that and
   leave the rest queued ("pending" says how many). */
#define CAN_READ_REPLY_MAX  1650u

static size_t can_frame_json(char *out, size_t cap, const can_frame_t *f, bool first) {
    size_t off = 0;
    off += (size_t)snprintf(out + off, cap - off,
                            "%s{\"id\":%lu,\"ext\":%s,\"rtr\":%s,\"fd\":%s,\"brs\":%s,\"dlc\":%d,\"data\":[",
                            first ? "" : ",", (unsigned long)f->id,
                            f->ext ? "true" : "false", f->rtr ? "true" : "false",
                            f->fd ? "true" : "false", f->brs ? "true" : "false", f->dlc);
    for (int b = 0; b < f->dlc && off < cap; b++)
        off += (size_t)snprintf(out + off, cap - off, "%s%u", b ? "," : "", f->data[b]);
    if (off < cap)
        off += (size_t)snprintf(out + off, cap - off, "],\"ts_ms\":%lu}", (unsigned long)f->ts);   /* ts up to 3.10.13 */
    return (off < cap) ? off : cap - 1u;
}

/* can_read — drain up to `max` (default 8, capped 8) received frames.
   {"cmd":"can_read","max":8} -> {"frames":[...],"overflow":N,"pending":N}.
   Fewer frames than asked for come back when 64-byte FD frames would make the
   reply too long for a cloud reply; the rest stay queued.  The reply goes out
   one frame at a time (a cloud reply is collected by cloud_reply_cap), so no
   reply-sized buffer is needed. */
void handle_can_read(int conn_id, const char *json) {
    char max_s[8] = {0};
    int want = 8;
    if (json_get_value(json, "max", max_s, sizeof(max_s))) want = atoi(max_s);
    if (want < 1) want = 1;
    if (want > 8) want = 8;

    static const char head[] = "{\"status\":\"ok\",\"data\":{\"frames\":[";
    char one[CAN_READ_FRAME_MAX];
    if (at_send_data(conn_id, (const uint8_t *)head, sizeof(head) - 1u) != 0) {
        at_close_connection(conn_id);
        return;
    }
    size_t total = sizeof(head) - 1u;
    int n = 0;
    can_frame_t fr;
    while (n < want && can_rx_peek(&fr)) {
        size_t len = can_frame_json(one, sizeof(one), &fr, n == 0);
        if (total + len > CAN_READ_REPLY_MAX) break;
        (void)can_rx_pop(&fr, 1);
        n++;
        total += len;
        if (at_send_data(conn_id, (const uint8_t *)one, len) != 0) {
            at_close_connection(conn_id);
            return;
        }
    }
    can_status_t st; can_get_status(&st);
    int len = snprintf(one, sizeof(one), "],\"overflow\":%lu,\"pending\":%lu}}\n",
                       (unsigned long)st.rx_overflow, (unsigned long)st.rx_pending);
    if (at_send_data(conn_id, (const uint8_t *)one, (size_t)len) != 0) {
        at_close_connection(conn_id);
    }
}

static void can_fault_json(char *out, size_t cap);

void handle_can_status(int conn_id, const char *json) {
    (void)json;
    can_status_t s; can_get_status(&s);
    char resp[760];
    snprintf(resp, sizeof(resp),
             "{\"status\":\"ok\",\"data\":{"
             "\"enabled\":%s,\"mode\":\"%s\",\"bitrate\":%lu,\"data_bitrate\":%lu,\"fd\":%s,\"term\":%s,"
             "\"tec\":%u,\"rec\":%u,\"bus_off\":%s,\"error_passive\":%s,"
             "\"rx_pending\":%lu,\"rx_overflow\":%lu,"
             "\"responder_rules\":%lu,\"responder_hits\":%lu,\"bus_off_recoveries\":%lu,\"faults\":[",
             s.enabled ? "true" : "false", can_mode_name(s.mode),
             (unsigned long)s.bitrate, (unsigned long)s.data_bitrate,
             s.data_bitrate ? "true" : "false", s.term ? "true" : "false",
             s.tec, s.rec, s.bus_off ? "true" : "false",
             s.error_passive ? "true" : "false",
             (unsigned long)s.rx_pending, (unsigned long)s.rx_overflow,
             (unsigned long)s.responder_rules, (unsigned long)s.responder_hits,
             (unsigned long)s.bus_off_recoveries);
    size_t n = strlen(resp);
    can_fault_json(resp + n, sizeof(resp) - n);
    n += strlen(resp + n);
    snprintf(resp + n, sizeof(resp) - n, "]}}\n");
    if (at_send_data(conn_id, (const uint8_t *)resp, strlen(resp)) != 0) {
        at_close_connection(conn_id);
    }
}

/* The fault rules as JSON objects, comma-separated (can_status). */
static void can_fault_json(char *out, size_t cap) {
    const can_fault_tab_t *t = can_fault_tab();
    size_t n = 0;
    out[0] = '\0';
    for (unsigned i = 0; i < CAN_FAULT_MAX && n < cap; i++) {
        const can_fault_rule_t *r = &t->r[i];
        if (!r->action) continue;
        n += (size_t)snprintf(out + n, cap - n, "%s{\"rule\":%u,\"id\":%lu,\"action\":\"%s\",\"matched\":%lu,\"applied\":%lu}",
                              n ? "," : "", i, (unsigned long)r->id, can_fault_names[r->action],
                              (unsigned long)r->matched, (unsigned long)r->applied);
    }
    if (n >= cap) out[0] = '\0';
}

/* can_fault — skip or corrupt frames the pod sends (responder replies, can_write, sequence
   can.write steps).  {"cmd":"can_fault","id":256,"ext":false,"mask":2047,"action":"corrupt",
   "byte":7,"xor":1,"count":3,"every":1}; {"cmd":"can_fault","remove":0} (a slot);
   {"cmd":"can_fault","remove":true,"id":256,"action":"corrupt"} (the newest rule with that id, ext and action);
   {"cmd":"can_fault","clear":true}.  Up to 4 rules;
   can_status lists them with their counters, can_stop clears them. */
void handle_can_fault(int conn_id, const char *json) {
    char v[16];
    if (json_flag(json, "clear")) (void)can_fault_ctl(NULL, -1);
    else if (json_get_value(json, "remove", v, sizeof(v)) && ((v[0] >= '0' && v[0] <= '9') || v[0] == '-')) {   /* a slot (false, null: no) */
        const int slot = atoi(v);
        if (slot < 0 || can_fault_ctl(NULL, slot) != 0) { send_error(conn_id, "no fault rule in that slot"); return; }
    } else {
        can_fault_rule_t r = { .mask = 0xFFFFFFFFu, .every = 1u };
        static const char k_num[4][6] = { "byte", "xor", "count", "every" };
        long n[4] = { 0, 0xFF, 0, 1 };
        for (unsigned i = 0; i < 4; i++) {
            if (!json_get_value(json, k_num[i], v, sizeof(v))) continue;
            char *end = NULL;
            n[i] = strtol(v, &end, 0);
            if (end == v || *end) n[i] = -1;
        }
        if (!json_get_value(json, "action", v, sizeof(v)) ||
            !(r.action = !strcmp(v, can_fault_names[CAN_FAULT_SKIP]) ? CAN_FAULT_SKIP
                         : !strcmp(v, can_fault_names[CAN_FAULT_CORRUPT]) ? CAN_FAULT_CORRUPT : 0)) {
            send_error(conn_id, "action must be skip or corrupt");
            return;
        }
        if (!json_get_value(json, "id", v, sizeof(v))) { send_error(conn_id, "missing id"); return; }
        r.id  = (uint32_t)strtoul(v, NULL, 0);
        r.ext = json_flag(json, "ext");
        if (json_get_value(json, "mask", v, sizeof(v))) r.mask = (uint32_t)strtoul(v, NULL, 0);
        if (n[0] < 0 || n[0] > 63 || n[1] < 1 || n[1] > 255 || n[2] < 0 || n[3] < 1) {
            send_error(conn_id, "byte must be 0 to 63, xor 1 to 255, count 0 or more, every 1 or more");
            return;
        }
        r.byte = (uint8_t)n[0]; r.xor_ = (uint8_t)n[1]; r.count = (uint32_t)n[2]; r.every = (uint32_t)n[3];
        if (json_flag(json, "remove")) (void)can_fault_ctl(&r, -2);   /* "remove":true: the rules like this one */
        else if (can_fault_ctl(&r, -1) < 0) { send_error(conn_id, "fault table full (4 rules): clear it first"); return; }
    }
    char payload[16];
    snprintf(payload, sizeof(payload), "{\"rules\":%u}", can_fault_tab()->n);
    send_ok_str(conn_id, payload);
}

/* can_respond — autonomous ECU simulation. Add a rule so the firmware auto-
   replies (from the RX ISR) to a matching request:
   {"cmd":"can_respond","match_id":291,"ext":false,"reply_id":292,
    "reply_ext":false,"reply_data":[0x50,0x03]}
   On a CAN FD bus the reply is an FD frame unless "reply_fd":false;
   "reply_brs":false turns bit-rate switching off for it.
   {"cmd":"can_respond","clear":true}  → remove all rules. */
void handle_can_respond(int conn_id, const char *json) {
    if (json_flag(json, "clear")) {
        can_responder_clear();
        send_ok_str(conn_id, "{\"rules\":0}");
        return;
    }
    char mid_s[12] = {0}, rid_s[12] = {0};
    if (!json_get_value(json, "match_id", mid_s, sizeof(mid_s))) { send_error(conn_id, "missing match_id"); return; }
    if (!json_get_value(json, "reply_id", rid_s, sizeof(rid_s))) { send_error(conn_id, "missing reply_id"); return; }
    can_frame_t reply = {0};
    reply.id  = (uint32_t)strtoul(rid_s, NULL, 0);
    reply.ext = json_flag(json, "reply_ext");
    reply.rtr = json_flag(json, "reply_rtr");
    const char *err = NULL;
    if (can_parse_frame(json, "reply_data", "reply_fd", "reply_brs", &reply, &err) != 0) {
        send_error(conn_id, err);
        return;
    }
    uint32_t match_id = (uint32_t)strtoul(mid_s, NULL, 0);
    bool match_ext = json_flag(json, "ext");
    int idx = can_responder_add(match_id, match_ext, &reply);
    if (idx == -2) { send_error(conn_id, "invalid reply frame"); return; }
    if (idx < 0) { send_error(conn_id, "responder table full"); return; }
    char payload[48];
    snprintf(payload, sizeof(payload), "{\"rule\":%d,\"rules\":%d}", idx, can_responder_count());
    send_ok_str(conn_id, payload);
}

/* can_term — toggle the 120 Ω termination (works even with CAN disabled).
   {"cmd":"can_term","on":true|false}. */
void handle_can_term(int conn_id, const char *json) {
    char on_s[8] = {0};
    if (!json_get_value(json, "on", on_s, sizeof(on_s))) { send_error(conn_id, "missing on"); return; }
    bool on = (on_s[0] == '1' || on_s[0] == 't' || on_s[0] == 'T' ||
               on_s[0] == 'y' || on_s[0] == 'Y');
    can_set_term(on);
    char payload[32];
    snprintf(payload, sizeof(payload), "{\"term\":%s}", on ? "true" : "false");
    send_ok_str(conn_id, payload);
}

/* can_stop — stop CAN (can_disable up to firmware 3.10.13) and switch the 120 ohm termination off, so a closed bus
   leaves nothing on the wire for the next user.  can_term turns it back on
   with CAN off when that is wanted. */
void handle_can_stop(int conn_id, const char *json) {
    (void)json;
    can_disable();
    can_set_term(false);
    (void)can_fault_ctl(NULL, -1);   /* a fault rule left behind would surprise the next user */
    send_ok_str(conn_id, "{\"enabled\":false,\"term\":false}");
}
