/*
 * command_handler_recovery.c — the JSON commands that took over from the USB console in
 * firmware 4.0.0, when the console became a recovery tool only (docs/usb-serial-interface.md):
 *
 *   identity_wipe   erase the device key and make a new one (USB link only: physical presence)
 *   usb_reattach    drop off the USB bus and enumerate again (macOS and a locked screen)
 *   wifi_bridge     the external Wi-Fi bridge: reboot, factory_reset, mode, cert (cert: USB link)
 *
 * The console had these as identity-wipe, usb-reattach and bridge. Its flash-esp32 has no command
 * of its own: the pod keeps no copy of the Wi-Fi module image, so OTA target esp installs it.
 */
#include "command_handler.h"
#include "command_handler_internal.h"
#include "bp_errors.h"
#include "bp_json.h"
#include "net_server.h"        /* net_conn_on_usb, net_cloud_reload_after_reply */
#include "device_identity.h"
#include "usb_device.h"
#if defined(BENCHPOD_WIFI_BRIDGE)
#include "wifi_bridge_net.h"
#endif

#include <stdio.h>
#include <string.h>

/* {"cmd":"identity_wipe","confirm":"<short id>"|"unknown"} -> {"short_id":"<new>"}: the way back
   for a pod whose identity record the firmware will not replace. Over the USB link only (a person
   at the pod, as the console was); the token names the identity being wiped (device_identity.h).
   The cloud then needs the pod registered again. */
void handle_identity_wipe(int conn_id, const char *json) {
    if (!net_conn_on_usb(conn_id)) { bp_err_setting_device_only(conn_id, "identity_wipe"); return; }
    char confirm[16] = {0};
    if (!bp_json_get(json, "confirm", confirm, sizeof(confirm)) || !confirm[0]) {
        send_error(conn_id, "identity_wipe: confirm with the pod's short id (identity_public), or unknown");
        return;
    }
    const char *why = device_identity_wipe(confirm);
    if (why) {
        char m[160];
        snprintf(m, sizeof(m), "identity_wipe: %s", why);
        send_error(conn_id, m);
        return;
    }
    char id[DEVICE_ID_SHORT_LEN + 1], p[40];
    device_identity_short_id(id);
    snprintf(p, sizeof(p), "{\"short_id\":\"%s\"}", id);
    send_ok_str(conn_id, p);
    net_cloud_reload_after_reply();   /* log in again with the new key */
}

/* {"cmd":"usb_reattach"} -> {"reattach":true}: about 0.4 s after the reply the pod drops off the
   USB bus for half a second and connects again, so the computer enumerates the console and the
   network adapter anew (macOS ignores an adapter that appeared while the screen was locked). */
void handle_usb_reattach(int conn_id, const char *json) {
    (void)json;
    send_ok_str(conn_id, "{\"reattach\":true}");
    usb_reattach_request();
}

/* ---- wifi_bridge: the external Wi-Fi bridge box on the Ethernet port ---------------------- */

#if defined(BENCHPOD_WIFI_BRIDGE)
static bool bridge_refused(int conn_id, int rc, const char *err) {
    char m[128];
    if (rc != 0) snprintf(m, sizeof(m), "Wi-Fi bridge: %s", err ? err : "no reply");
    else if (g_wifi_bridge_reply.result != BWP_OK)
        snprintf(m, sizeof(m), "Wi-Fi bridge: %s%s%s", wb_result_str(g_wifi_bridge_reply.result),
                 g_wifi_bridge_reply.message[0] ? ": " : "", g_wifi_bridge_reply.message);
    else return false;
    send_error(conn_id, m);
    return true;
}

/* The identity certificate is 128 bytes, more than a command line: four parts of 32 bytes (64 hex
   digits) in any order, sent to the bridge once all four are in. */
static void bridge_cert(int conn_id, const char *json) {
    if (!net_conn_on_usb(conn_id)) { bp_err_setting_device_only(conn_id, "wifi_bridge cert"); return; }
    static uint8_t t[3 + BWP_ID_CERT_LEN];   /* ID_CERT TLV */
    static uint8_t parts;                    /* bit per part received */
    char part_s[4] = {0}, hex[68] = {0};
    int part = bp_json_get(json, "part", part_s, sizeof(part_s)) ? part_s[0] - '0' : 0;
    bool good = part >= 1 && part <= 4 && part_s[1] == '\0' &&
                bp_json_get_fit(json, "hex", hex, sizeof(hex)) == 1 && strlen(hex) == 64;
    for (unsigned k = 0; good && k < 32; k++) {
        int hi = bp_hex_nibble(hex[2 * k]), lo = bp_hex_nibble(hex[2 * k + 1]);
        good = hi >= 0 && lo >= 0;
        t[3 + 32 * (part - 1) + k] = (uint8_t)(hi << 4 | lo);
    }
    if (!good) { send_error(conn_id, "wifi_bridge cert: part 1-4 and hex, 64 hex digits"); return; }
    parts |= (uint8_t)(1u << (part - 1));
    char p[48];
    if (parts != 0x0F) {
        snprintf(p, sizeof(p), "{\"part\":%d,\"parts\":%u}", part, (unsigned)parts);
        send_ok_str(conn_id, p);
        return;
    }
    parts = 0;
    t[0] = BWP_T_ID_CERT, t[1] = 0, t[2] = BWP_ID_CERT_LEN;
    const char *err = NULL;
    int rc = wifi_bridge_call(BWP_SET_ID_CERT, t, sizeof(t), 2000, &g_wifi_bridge_reply, &err);
    if (bridge_refused(conn_id, rc, err)) return;
    send_ok_str(conn_id, "{\"part\":4,\"parts\":15,\"stored\":true}");
}
#endif

#if defined(BENCHPOD_WIFI_BRIDGE)
/* "mode":"pod"|"generic" -> {"mode":"generic","restarting":true}. The bridge answers first and restarts
   half a second later; it stays paired in both modes. */
static void bridge_mode(int conn_id, const char *json) {
    char name[12] = {0};
    bp_json_get(json, "mode", name, sizeof(name));
    uint8_t t[4] = {BWP_T_MODE, 0, 1, !strcmp(name, "pod") ? BWP_MODE_POD : BWP_MODE_GENERIC};
    if (t[3] != BWP_MODE_POD && strcmp(name, "generic") != 0) {
        send_error(conn_id, "wifi_bridge mode: mode must be pod or generic");
        return;
    }
    wb_info_t i;
    wifi_bridge_get_info(&i);
    const char *err = NULL;
    int rc = wifi_bridge_call(BWP_SET_MODE, t, sizeof(t), 1000, &g_wifi_bridge_reply, &err);
    /* Older bridge firmware does not know the request. A bridge that cannot change says why. */
    if (rc == 0 && g_wifi_bridge_reply.result == BWP_E_UNSUPPORTED && !g_wifi_bridge_reply.message[0]) {
        bp_err_wifi_bridge_no_mode(conn_id, i.fw_version[0] ? i.fw_version : "unknown");
        return;
    }
    if (bridge_refused(conn_id, rc, err)) return;
    char p[48];
    snprintf(p, sizeof(p), "{\"mode\":\"%s\",\"restarting\":%s}", name, i.mode == t[3] ? "false" : "true");
    send_ok_str(conn_id, p);
}
#endif

/* {"cmd":"wifi_bridge","action":"update"|"reboot"|"factory_reset"|"mode"|"cert"[,"part":1-4,"hex":".."]}
   The bridge's state is in wifi_status, its scan in wifi_scan. */
void handle_wifi_bridge(int conn_id, const char *json) {
#if defined(BENCHPOD_WIFI_BRIDGE)
    char action[16] = {0};
    bp_json_get(json, "action", action, sizeof(action));
    if (!wifi_bridge_present()) { send_error(conn_id, "wifi_bridge: no Wi-Fi bridge on the Ethernet port"); return; }
    const char *err = NULL;
    int rc;
    if (!strcmp(action, "update")) {
        send_error(conn_id, "Pre-flashed bridge: update directly with benchpod wifi-bridge update in standalone mode");
    } else if (!strcmp(action, "reboot")) {
        rc = wifi_bridge_call(BWP_REBOOT, NULL, 0, 1000, &g_wifi_bridge_reply, &err);
        if (!bridge_refused(conn_id, rc, err)) send_ok_str(conn_id, "{\"rebooting\":true}");
    } else if (!strcmp(action, "factory_reset")) {
        rc = wifi_bridge_call(BWP_FACTORY_RESET, NULL, 0, 1000, &g_wifi_bridge_reply, &err);
        if (!bridge_refused(conn_id, rc, err)) send_ok_str(conn_id, "{\"factory_reset\":true}");
    } else if (!strcmp(action, "mode")) {
        bridge_mode(conn_id, json);
    } else if (!strcmp(action, "cert")) {
        bridge_cert(conn_id, json);
    } else {
        send_error(conn_id, "wifi_bridge: action must be update, reboot, factory_reset, mode or cert");
    }
#else
    (void)json;
    send_error(conn_id, "wifi_bridge: this firmware has no Wi-Fi bridge support");
#endif
}
