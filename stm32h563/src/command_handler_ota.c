/*
 * command_handler_ota.c — firmware OTA (PSRAM-staged) command handlers.
 *
 * Extracted verbatim from command_handler.c. These single-reply handlers drive
 * ota.c and share only the reply helpers + the heavy-op gate query
 * (command_handler_internal.h); dispatch stays in command_handler.c. The bulk
 * image chunks normally arrive as WS ota.* frames, with base64 ota_data commands
 * for LAN testing.
 */
#include "net_server.h"   /* net_conn_on_usb: the USB link may set the CA and proxy */
#include "command_handler.h"
#include "command_handler_internal.h"
#include "bp_errors.h"
#include "at_driver.h"
#include "ota.h"
#include "fw_boot.h"
#include "blob_store.h"
#include "c3_image.h"
#include "cloud_client.h"   /* frames_seen: wire-level vs staged, for stall triage */
#include "b64url.h"
#include "bp_json.h"
#include "bp_limits.h"
#include "boot_guard.h"     /* safe mode: no PSRAM to stage into */

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* Flat-JSON accessor alias: same as command_handler.c so the moved bodies match. */
#define json_get_value      bp_json_get

/* ============================================================================
 * OTA (firmware update, PSRAM-staged) — single-reply commands, so they ride the
 * cloud command channel too, but the bulk chunks normally arrive as WS ota.*
 * frames (or, for LAN testing, base64 ota_data commands).  See ota.c.
 * ========================================================================== */

ota_owner_t ota_owner_for_conn(int conn_id) {
    switch (command_handler_policy_src(conn_id)) {
    case POLICY_SRC_USB:   return OTA_OWNER_USB;
    case POLICY_SRC_CLOUD: return OTA_OWNER_CLOUD;
    default:               return OTA_OWNER_LAN(conn_id);
    }
}

const char *ota_begin_gate(ota_owner_t who) {
    /* Safe mode turned the iCE40/PSRAM bring-up off: the OCTOSPI was never initialised, so there
       is nowhere to stage. The JSON path already refuses every ota_* command there; the cloud's
       ota.* frames and the console's upload-begin did not, and staged into an uninitialised bus. */
    if (boot_guard_skip_hw())
        return "safe mode: the PSRAM is off this boot, so an update cannot be staged; unplug and "
               "replug the pod, or flash it over USB DFU";
    const char *why = ota_busy_replace_for(who);   /* another transport's live session */
    if (why) return why;
    /* Staging takes the PSRAM bus, which a running capture or waveform upload owns. "busy" is not
       a permanent error: the server retries. */
    if (capture_or_upload_busy()) return bp_tag_pod_busy("busy: a capture or upload is running");
    return NULL;
}

/* Build+send an ota status reply: {state,received,size,owner,error}. */
static void ota_reply(int conn_id) {
    char resp[560];
    unsigned remaining;
    const char *service = fw_boot_log_status(&remaining);
    char owner[16];
    bp_emit_t e;
    bp_emit_init(&e, resp, sizeof(resp));
    bp_emit(&e, "{\"status\":\"ok\",\"data\":{\"state\":\"%s\",\"target\":\"%s\",\"received\":%lu,"
                "\"size\":%lu,\"frames_seen\":%lu,\"sig\":\"%s\",\"sig_key\":\"%s\",\"owner\":\"%s\",\"fw_boot\":\"%s\",\"blobs_stale\":%s,\"sig_policy\":\"%s\",\"loader_version\":%lu,\"loader_update\":\"%s\",\"log_free\":%u,\"log_service\":\"%s\",\"error\":",
            ota_state_str(), ota_target_name(ota_target()),
            (unsigned long)ota_received(), (unsigned long)ota_size(),
            (unsigned long)cloud_client_ota_frames_seen(), ota_sig_result(), ota_sig_key_id(),
            ota_owner_tag(ota_owner(), owner, sizeof(owner)), fw_boot_state(), fw_boot_blobs_stale() ? "true" : "false",
            sig_lock_policy_name(), (unsigned long)fw_boot_loader_version(), fw_boot_loader_update_state(), remaining, service);
    bp_emit_jstr(&e, ota_error());
    bp_emit_raw(&e, "}}\n");
    if (!bp_emit_ok(&e)) { bp_err_reply_too_large(conn_id); return; }
    if (at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e)) != 0)
        at_close_connection(conn_id);
}

/* {"cmd":"ota_begin","size":N,"sha256":"<64 hex>"[,"target":"gw0|gw1|gw2|esp|ca","version":V,
    "sig":"<base64url manifest>"]}  No target = the firmware; sig: see fw_sign.h. */
void handle_ota_begin(int conn_id, const char *json) {
    char size_s[16] = {0}, sha_s[80] = {0}, target_s[16] = {0}, ver_s[16] = {0}, sig_s[200] = {0};
    if (!json_get_value(json, "size", size_s, sizeof(size_s)) ||
        !json_get_value(json, "sha256", sha_s, sizeof(sha_s))) {
        send_error(conn_id, "missing size/sha256");
        return;
    }
    json_get_value(json, "target", target_s, sizeof(target_s));
    json_get_value(json, "version", ver_s, sizeof(ver_s));
    json_get_value(json, "sig", sig_s, sizeof(sig_s));
    int target = ota_target_from_name(target_s);
    if (target < 0) { bp_err_ota_unknown_target(conn_id, target_s); return; }
    /* The company CA is cloud-link trust config: never from the LAN (pod_policy_cloud_link_gate). */
    if (target == OTA_TARGET_CA) {
        const char *why = pod_policy_cloud_link_gate("cloud_ca", command_handler_policy_src(conn_id),
                                                     net_conn_on_usb(conn_id));
        if (why) { send_error(conn_id, why); return; }
    }
    /* The LAN TLS certificate: never from the external LAN, TLS or not (pod_policy_lan_tls_gate). */
    if (target == OTA_TARGET_TLS) {
        const char *why = pod_policy_lan_tls_gate(command_handler_policy_src(conn_id),
                                                  net_conn_on_usb(conn_id));
        if (why) { send_error(conn_id, why); return; }
    }
    /* Refuse if another transport's update or a capture/measure/LA is in flight. */
    const ota_owner_t who = ota_owner_for_conn(conn_id);
    const char *busy = ota_begin_gate(who);
    if (busy) { send_error(conn_id, busy); return; }
    uint32_t size = (uint32_t)strtoul(size_s, NULL, 0);
    /* Ethernet or Wi-Fi (not the USB network adapter): only signed images (ota.h). */
    const bool external_lan = command_handler_policy_src(conn_id) == POLICY_SRC_LAN && !net_conn_on_usb(conn_id);
    if (ota_begin_owned_b64_from(who, external_lan, size, sha_s, (ota_target_t)target,
                                 (uint32_t)strtoul(ver_s, NULL, 0), sig_s) != 0) {
        send_error(conn_id, ota_error());
        return;
    }
    ota_reply(conn_id);
}

/* {"cmd":"ota_data","offset":O,"data":"<base64url>"} */
void handle_ota_data(int conn_id, const char *json) {
    char off_s[16] = {0};
    char data_b64[BP_CLOUD_RX_MAX];
    json_get_value(json, "offset", off_s, sizeof(off_s));
    if (!json_get_value(json, "data", data_b64, sizeof(data_b64))) {
        send_error(conn_id, "missing data");
        return;
    }
    uint32_t offset = (uint32_t)strtoul(off_s, NULL, 0);
    static uint8_t raw[B64URL_DECODED_MAX(BP_CLOUD_RX_MAX)];
    size_t rawlen = 0;
    if (b64url_decode(data_b64, raw, sizeof(raw), &rawlen) != 0) {
        send_error(conn_id, "invalid data");
        return;
    }
    const ota_owner_t who = ota_owner_for_conn(conn_id);
    const char *busy = ota_busy_for(who);
    if (busy) { send_error(conn_id, busy); return; }
    if (ota_data_by(who, offset, raw, (uint32_t)rawlen) != 0) { send_error(conn_id, ota_error()); return; }
    ota_reply(conn_id);
}

/* {"cmd":"ota_end"} — verify the staged image's SHA-256. */
void handle_ota_end(int conn_id, const char *json) {
    (void)json;
    const ota_owner_t who = ota_owner_for_conn(conn_id);
    const char *busy = ota_busy_for(who);
    if (busy) { send_error(conn_id, busy); return; }
    ota_end_by(who);    /* sets state to verified or error */
    ota_reply(conn_id);
}

/* {"cmd":"ota_status"} */
void handle_ota_status(int conn_id, const char *json) { (void)json; ota_reply(conn_id); }

/* {"cmd":"ota_abort"} */
/* Another transport's live session is refused (ota.h); an abandoned one may be cleared. */
void handle_ota_abort(int conn_id, const char *json) {
    (void)json;
    const ota_owner_t who = ota_owner_for_conn(conn_id);
    if (ota_abort_by(who) != 0) { send_error(conn_id, ota_busy_replace_for(who)); return; }
    ota_reply(conn_id);
}

/* {"cmd":"ota_selftest"} — SAFE validation of the RAM-resident flash writer
   against a scratch sector (never the app).  Run + confirm PASS before ota_commit. */
void handle_ota_selftest(int conn_id, const char *json) {
    (void)json;
    if (heavy_or_claimed()) { bp_err_pod_busy(conn_id); return; }
    int rc = ota_commit_selftest();
    if (rc == 0) send_ok_str(conn_id, "{\"selftest\":\"pass\"}");
    else         send_error(conn_id, "ota selftest failed (see console log)");
}

/* {"cmd":"ota_commit"} — firmware: write the VERIFIED image to flash and reset (no return on
   success, so the ack goes first).  A blob: write it to its W25Q slot and reply with the state. */
void handle_ota_commit(int conn_id, const char *json) {
    (void)json;
    const char *busy = ota_busy_for(ota_owner_for_conn(conn_id));
    if (busy) { send_error(conn_id, busy); return; }
    if (ota_get_state() != OTA_VERIFIED) {
        send_error(conn_id, "no verified image staged");
        return;
    }
    if (ota_target() != OTA_TARGET_FIRMWARE) {
        if (ota_commit() != 0) { send_error(conn_id, ota_error()); return; }
        ota_reply(conn_id);
        return;
    }
    /* Best-effort ack before we disappear into the flash writer + reset. */
    send_ok_str(conn_id, "{\"committing\":true}");
    ota_commit();       /* does not return on success */
    send_error(conn_id, ota_error());   /* only reached if commit refused */
}

/* {"cmd":"blob_status"} — what each W25Q slot holds (cached headers, no bus access). */
void handle_blob_status(int conn_id, const char *json) {
    (void)json;
    /* Three GW, three XIP, ESP and bridge, including full SHA-256 and
       decimal versions. Keep room for all eight even during an upgrade. */
    static char resp[8 * 176 + 64];
    bp_emit_t e;
    bp_emit_init(&e, resp, sizeof(resp));
    bp_emit_raw(&e, "{\"status\":\"ok\",\"data\":{\"blobs\":[");
    bool first = true;
    for (int i = 0; i < BLOB_SLOT_COUNT; i++) {
        if (!blob_listed((blob_id_t)i)) continue;   /* + "bridge" in BENCHPOD_WIFI_BRIDGE builds */
        const blob_info_t *in = blob_report_info((blob_id_t)i);   /* esp: what the C3 runs */
        char hex[65] = "";
        if (in->present)
            for (int k = 0; k < 32; k++) snprintf(hex + k * 2, 3, "%02x", in->sha256[k]);
        /* state: ok = exactly the blob this firmware was built with; outdated / missing = an
           installer should send it; unknown = this build expects nothing in particular. */
        bp_emit(&e, "%s{\"name\":\"%s\",\"state\":\"%s\",\"present\":%s,\"size\":%lu,"
                    "\"version\":%lu,\"sha256\":\"%s\"}",
                first ? "" : ",", blob_name((blob_id_t)i), blob_state_str(blob_report_state((blob_id_t)i)),
                in->present ? "true" : "false", (unsigned long)in->len,
                (unsigned long)in->version, hex);
        first = false;
    }
    bp_emit_raw(&e, "]}}\n");
    if (!bp_emit_ok(&e)) { bp_err_reply_too_large(conn_id); return; }
    if (at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e)) != 0)
        at_close_connection(conn_id);
}
