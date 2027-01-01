/*
 * command_handler_status.c: the `status` reply.
 *
 * Runs on the hw worker task, like the rest of command_handler.
 *
 * Two forms. The full form goes to LAN, USB, serial and the cloud byte tunnels. The short form
 * ("short_form":true) goes to the cloud command channel (CH_CLOUD_CONN), which caps a reply at
 * BP_CLOUD_REPLY_MAX (cloud_reply_cap.c), and to any connection whose TX ring cannot take the
 * full form whole (conn_tx.c). It leaves out what a client gets elsewhere:
 *   lan_tls{}              the `lan_tls` command
 *   lease{}                the server, which owns the cloud lease
 *   local_lease{}          the lease.local frames (cloud_client.c)
 *   module{}               the `module` command (digital v3r3)
 *   adc_cal_*, adc_range*  the capabilities frame (server cap.*)
 *   sensors_format, ota_sig, sig_policy_cmd, lan_policy_cmd, tunnel_max_tier, lease_state
 *                          fixed feature flags, also in the capabilities frame (server cap.*)
 *   (stacks{}, lwip_*, pbuf_pool_*, malloc_failures, rx_dropped, tx_dropped and board_rev_mv
 *   are in neither form since 3.10.9: the `diag` command has them, which keeps the full form
 *   well under the 2048 bytes a connection's TX ring takes whole; see handle_diag below.)
 *   emi_test               the `emi_log` command (EMC test build)
 * and cuts last_crash and safe_reason to STATUS_SHORT_TEXT_MAX characters ("boot_health_cut":true
 * when it did; the capabilities frame has them whole). test_ch_status.c builds the worst case of
 * the short form and checks that it fits the cloud channel with STATUS_SHORT_MARGIN bytes to spare.
 */
#include "link_stats.h"
#include "idle_sleep.h"
#include "command_handler.h"
#include "command_handler_internal.h"
#include "command_handler_status.h"
#include "at_driver.h"
#include "bp_json.h"
#include "console.h"     /* console_rx_dropped / console_tx_dropped */
#include "signal_engine.h"
#include "la_io.h"
#include "stm32h5xx_hal.h"   /* HAL_GetTick */
#include "wifi_manager.h"
#include "cloud_client.h"
#include "esp_wifi_ctrl.h"
#if defined(BENCHPOD_WIFI_BRIDGE)
#include "wifi_bridge_net.h"   /* status reports the bridge's Wi-Fi when there is no built-in link */
#endif
#include "usb_device.h"
#include "usb_netif.h"
#include "board_info.h"
#include "board_rev.h"
#include "usb_cc.h"
#include "fault.h"       /* reset cause + last-crash summary */
#include "die_health.h"
#include "heat_off.h"
#include "log_keep.h"
#include "bp_limits.h"   /* BP_CLOUD_REPLY_MAX */
#include "sys_health.h"  /* heap/stack headroom */
#include "ice40_flash.h"
#include "ice40_switch.h"
#if defined(BENCHPOD_EMI_TEST)
#include "emi_test.h"
#endif
#include "version.h"     /* FIRMWARE_VERSION (single source) */
#include "fw_sign.h"
#include "cloud_caps.h"     /* the capabilities, shared with the cloud announcement */
#include "lease_gate.h"
#include "lease_local.h"
#include "module_link.h"   /* digital v3r3: the module object */
#include "psram.h"       /* psram_selftest_str */
#include "pod_policy.h"
#include "lwip/stats.h"    /* lwIP memory high-water marks */
#include "lwip/memp.h"
#include "lan_tls.h"
#include "tls_rec_stats.h"
/* FreeRTOS heap_4 (declared here so this file also builds in the host tests, like bp_log.c). */
#include <stddef.h>
void *pvPortMalloc(size_t size);
void  vPortFree(void *p);
uint32_t net_lan_tls_refused(void);     /* net_server.h (which pulls in lwIP for the host tests) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Free-form text. In the short form (max > 0) it is cut to max characters (*cut set when it was)
   and every character JSON escapes is written as '?', so the text costs at most max bytes, like
   the capabilities frame's short texts (cloud_caps.c). */
static void emit_text(bp_emit_t *e, const char *s, size_t max, bool *cut) {
    if (!s) s = "";
    if (max == 0) { bp_emit_jstr(e, s); return; }
    char b[STATUS_SHORT_TEXT_MAX + 1];
    if (max > STATUS_SHORT_TEXT_MAX) max = STATUS_SHORT_TEXT_MAX;
    size_t n = 0;
    for (; *s && n < max; s++) {
        unsigned char ch = (unsigned char)*s;
        b[n++] = (ch < 0x20 || ch == '"' || ch == '\\') ? '?' : (char)ch;
    }
    b[n] = '\0';
    if (*s) *cut = true;
    bp_emit_jstr(e, b);
}

/* What both forms share, read once: the Wi-Fi RSSI costs an AT round-trip. */
typedef struct {
    const char  *ip, *wstate, *wifi;
    char         rssi_field[24];
#if defined(BENCHPOD_WIFI_BRIDGE)
    char         wifi_buf[32];
#endif
    cloud_caps_t caps;
    usb_cc_t cc;               /* read once: the reply can be built twice (full, then short) */
    bool have_cc;
    lease_local_view_t local_lease;   /* the pod's own lease as the asking connection sees it */
    int8_t       lan_paired;          /* the asking connection: 1 paired, 0 not, -1 needs none
                                         (USB, the USB link, the cloud) */
} status_in_t;

static void status_read(status_in_t *in) {
    in->ip = wifi_get_ip();
    wifi_state_t st = wifi_get_state();
    switch (st) {
        case WIFI_DISCONNECTED: in->wstate = "disconnected"; break;
        case WIFI_CONNECTING:   in->wstate = "connecting";   break;
        case WIFI_CONNECTED:    in->wstate = "connected";    break;
        case WIFI_READY:        in->wstate = "ready";        break;
        default:                in->wstate = "unknown";      break;
    }
    /* RSSI is null if not associated; otherwise the AP signal strength in
       dBm.  Querying it costs an AT round-trip (~10s of ms) so we only do
       it when associated. */
    strcpy(in->rssi_field, "null");
    if (st == WIFI_CONNECTED || st == WIFI_READY) {
        int rssi = 0;
        if (wifi_get_rssi(&rssi) == 0) snprintf(in->rssi_field, sizeof(in->rssi_field), "%d", rssi);
    }
    in->wifi = esp_wifi_ctrl_state_str();
#if defined(BENCHPOD_WIFI_BRIDGE)
    /* No built-in Wi-Fi configured (v4 has no radio, a v3 has it off) and a Wi-Fi bridge on the
       Ethernet port: "wifi" and rssi_dbm are the bridge's, e.g. "bridge connected". */
    if (wifi_bridge_in_use()) {
        wb_info_t bi;
        wifi_bridge_get_info(&bi);
        snprintf(in->wifi_buf, sizeof(in->wifi_buf), "bridge %s", wb_state_str(bi.state));
        in->wifi = in->wifi_buf;
        if (wb_rssi_known(&bi)) snprintf(in->rssi_field, sizeof(in->rssi_field), "%d", bi.rssi);
        else                    strcpy(in->rssi_field, "null");
    }
#endif
    cloud_caps_collect(&in->caps);
    in->have_cc = usb_cc_read(&in->cc) == 0 && in->cc.supported;
}

/* One form of the reply into e (the bounds-tracked emitter: last_crash is free-form text,
   escaped via bp_emit_jstr, so it can never break the JSON). */
static void status_emit(bp_emit_t *e, const status_in_t *in, bool brief) {
    const cloud_caps_t *c = &in->caps;
    const size_t text_max = brief ? STATUS_SHORT_TEXT_MAX : 0;
    bool text_cut = false;
    bp_emit(e, "{\"status\":\"ok\",\"data\":{"
               "\"device\":\"benchpod\",\"version\":\"%s\",\"board\":\"%s\",\"net\":\"%s\","
               "\"ip\":\"%s\",\"rssi_dbm\":%s,\"wifi\":\"%s\",\"cloud\":\"%s\",",
            FIRMWARE_VERSION, BOARD_NAME, in->wstate, in->ip, in->rssi_field,
            in->wifi, cloud_client_state_str());
    if (brief) bp_emit_raw(e, "\"short_form\":true,");
    /* The MACs for a managed network (cloud_caps.h): wifi_mac only on a pod with Wi-Fi, null
       until known (a join or a Wi-Fi scan tells it). Full form only: the cloud has them from the
       capabilities frame, and the short form keeps its margin. */
    if (!brief) bp_emit(e, "\"eth_mac\":\"%s\",", c->eth_mac);
    if (!brief && c->has_wifi) {
        if (c->wifi_mac[0]) bp_emit(e, "\"wifi_mac\":\"%s\",", c->wifi_mac);
        else                bp_emit_raw(e, "\"wifi_mac\":null,");
    }
    /* C3 restarts since power-on (c3_restarts.h); the causes are in wifi_status. */
    if (esp_wifi_ctrl_module_present())
        bp_emit(e, "\"c3_restarts\":%lu,", (unsigned long)esp_wifi_ctrl_restarts()->total);
    /* USB network adapter (CDC-NCM): on unless Wi-Fi is configured; ip is the pod's end of
       the /30, host_ip the address its DHCP server hands the computer. */
    /* source: what the USB-C port powering the pod advertises (usb_cc.h, v3; null on v2). */
    {
        /* net: the adapter is up; enabled: the stored USB network setting (firmware up to 3.10.13:
           "net" and "setting" as "on"/"off"); off_reason when net is off. */
        bp_emit(e, "\"usb\":{\"net\":%s,\"enabled\":%s,",
                usb_net_on() ? "true" : "false", usb_net_setting_on() ? "true" : "false");
        if (!usb_net_on())
            bp_emit(e, "\"off_reason\":\"%s\",", usb_net_setting_on() ? "wifi" : "setting");
        bp_emit(e, "\"link\":%s,\"ip\":\"%s\",\"host_ip\":\"%s\",",
                usb_net_link_up() ? "true" : "false", usb_netif_pod_ip(), usb_netif_host_ip());
        if (in->have_cc) bp_emit(e, "\"source\":\"%s\",\"source_ma\":%d},", in->cc.advertised, in->cc.advertised_ma);
        else         bp_emit_raw(e, "\"source\":null,\"source_ma\":null},");
    }
#if defined(BENCHPOD_EMI_TEST)
    /* The EMC test build (emi_test.h): the short state (the whole of it is in emi_log's reply).
       The full object made the LAN status 2115 bytes, more than a connection's TX ring takes
       whole, so the pod closed the connection instead of answering. Full form only. */
    if (!brief) {
        char emi[192];
        if (!emi_test_json_short(emi, sizeof(emi))) snprintf(emi, sizeof(emi), "null");
        bp_emit(e, "\"emi_test\":%s,", emi);
    }
#endif
    bp_emit(e, "\"adc_bits\":%d,\"adc_fullscale_mv\":%d,\"adc_channels\":%d,\"la_vccio_mv\":%d,",
            ADC_BITS, ADC_FULLSCALE_MV, ADC_CHANNELS, la_io_get_mv());
    /* la_vccio_mv is the DUT's I/O voltage: 5000 in the 5 V mode of digital v4.  Pin 21 itself
       is in the la_voltage reply (the status reply has no room for it; the hw fact vref_out). */
    /* The front-SMA fit captures are scaled with, this pod's offset included (adc_cal.h): the
       same values the cloud capabilities carry, so a LAN client scales like the server does.
       Full form only: cloud clients get the fit from the capabilities frame. */
    if (c->analog && !brief)
        bp_emit(e, "\"adc_cal_a_uv\":%ld,\"adc_cal_b_nv\":%ld,\"adc_cal_unwrap\":true,"
                    "\"adc_range\":\"%s\",\"adc_range_fs_mv\":%ld,",
                c->adc_cal_a_uv, c->adc_cal_b_nv, c->adc_range, c->adc_range_fs_mv);
    /* Board revision decides which of the rev3 features below actually exist,
       so clients read it once here rather than probing each command. */
    bp_emit(e, "\"board_rev\":\"%s\",", board_rev_str());
    bp_emit(e, "\"nrst_pin\":%s,", c->nrst_pin ? "true" : "false");
    /* Internal flash of this MCU: 2048 (ZIT6) or 1024 (ZGT6). Updaters check it before sending
       an image (flash_layout.h). */
    bp_emit(e, "\"flash_kb\":%lu,", c->flash_kb);
    /* Emulated sensors: the definition format the pod takes, and whether I2C/SPI/UART sensors work
       (the emulation image is installed or running). Clients tell from these that the pod may be on
       the emulation image, which has neither the loop's nor the deep image's feature. */
    /* The features themselves are in the table (features_rev below): no flags here. */
    bp_emit(e, "\"sensors_digital\":%s,", c->sensors_digital ? "true" : "false");
    /* Signed updates (fw_sign.h): the policy, and how many keys the firmware trusts. */
    bp_emit(e, "\"sig_policy\":\"%s\",\"sig_keys\":%u,\"lan_policy\":\"%s\",",
            c->sig_policy, (unsigned)fw_sign_key_count(), c->lan_policy);
    /* LAN pairing (docs/design/lan-pairing.md): whether Ethernet/Wi-Fi computers must be paired, and
       whether the asking one is (null: it needs no pairing). Both forms: the CLI and the SDK read it
       to say "pair this computer" before they try anything else. */
    bp_emit(e, "\"lan_pairing\":%s,\"lan_paired\":%s,", pod_policy_lan_pairing() ? "true" : "false",
            in->lan_paired < 0 ? "null" : in->lan_paired ? "true" : "false");
    if (!brief) {
        /* The LAN API over TLS (lan_tls.h): clients pin this certificate's sha256. Full form only:
           the `lan_tls` command has it. */
        lan_tls_info_t tls;
        lan_tls_get_info(&tls);
        bp_emit(e, "\"lan_tls\":{\"port\":%d,\"https_only\":%s,\"scpi\":%s,\"sha256\":\"%s\",\"refused\":%lu,"
                "\"rx_record_max\":%lu,\"rx_record_peak\":%lu,\"rx_records_over_4k\":%lu},",
                LAN_TLS_PORT, pod_policy_https_only() ? "true" : "false", pod_policy_scpi() ? "true" : "false",
                tls.ready ? tls.sha256 : "", (unsigned long)net_lan_tls_refused(),
                (unsigned long)lan_tls_rx_record_max(), (unsigned long)lan_tls_rx_record_peak(),
                (unsigned long)lan_tls_rx_records_over_4k());
    }
    /* The pod's copy of the cloud lease (lease_gate.h). The server owns the lease, so a cloud
       client has it already: full form only. */
    if (!brief) {
        uint32_t left = 0;
        bool held = lease_gate_active(HAL_GetTick(), &left);
        bp_emit(e, "\"lease\":{\"held\":%s,\"holder\":\"%s\",\"left_s\":%lu},",
                held ? "true" : "false", held ? lease_gate_holder() : "", (unsigned long)left);
        /* The pod's own lease (lease_local.h). Never its id: the id is what makes a connection
           an owner. The cloud learns it from the lease.local frames: full form only. */
        const lease_local_view_t *ll = &in->local_lease;
        if (!ll->held)
            bp_emit_raw(e, "\"local_lease\":{\"held\":false},");
        else
            bp_emit(e, "\"local_lease\":{\"held\":true,\"holder\":\"%s\",\"purpose\":\"%s\","
                        "\"left_s\":%lu,\"mine\":%s},",
                    ll->holder, ll->purpose, (unsigned long)ll->left_s, ll->mine ? "true" : "false");
    }
    /* The gateware running in the iCE40 and the one this firmware embeds (0 = unknown). They
       differ after a firmware update until the boot-time gateware update has run. */
    bp_emit(e, "\"gateware\":%u,\"gateware_embedded\":%u,\"loop_tripped\":%s,\"uart_rx_overflow\":%s,",
            (unsigned)signal_engine_fpga_version(), (unsigned)ice40_embedded_gw_version(),
            fpga_dac_loop_tripped() ? "true" : "false", fpga_uart_rx_overflowed() ? "true" : "false");
    /* A wrong parity bit in the current (or last) UART session (gateware v56+). Full form only:
       the cloud's short form has no room left. */
    if (!brief) bp_emit(e, "\"uart_rx_parity_error\":%s,", fpga_uart_rx_parity_error() ? "true" : "false");
    /* Gateware image switches since boot and the config-flash writes they cost (ice40_switch.h).
       Full form only (the short form has no room); fpga_image replies carry it too. */
    if (!brief) { ice40_switch_emit(e); bp_emit_raw(e, ","); }
    bp_emit(e, "\"psram\":\"%s\",\"psram_ok\":%s,\"heap_free\":%u,\"heap_min\":%u,\"stack_min\":%u,"
                "\"reset\":\"%s\",\"last_crash\":",
            psram_selftest_str(), signal_engine_psram_operable() ? "true" : "false",
            sys_health_heap_free(), sys_health_heap_min_free(),
            sys_health_stack_min_free(), fault_last_reset_str());
    emit_text(e, fault_last_crash_str(), text_max, &text_cut);
    /* Analog front end (board_variant.h): false on the digital-only board. */
    bp_emit(e, ",\"analog\":%s", c->analog ? "true" : "false");
    /* Digital v3r3 only (module_link.h): the analog module and the two rails it switches, short
       form (~90 B; `module` has the EEPROM ID). Full form only. */
    if (module_link_board() && !brief) {
        bp_emit_raw(e, ",\"module\":");
        module_emit_state(e, false);
    }
    /* Safe mode (boot_guard.h): the reason says what is off and why; "" when not. */
    bp_emit(e, ",\"safe_mode\":%s,\"safe_reason\":", c->safe_mode ? "true" : "false");
    emit_text(e, c->safe_reason, text_max, &text_cut);
    if (text_cut) bp_emit_raw(e, ",\"boot_health_cut\":true");
    /* The table's revision, the running image and the hardware facts (cloud_caps.h): a client
       looks the features up in its copy of features/features.json. Firmware 4.0.0 dropped the
       caps[] list older clients read; "caps" in the request is ignored. */
    cloud_caps_emit_facts(e, c);
    bp_emit_raw(e, "}}\n");
}

bool net_conn_on_usb(int conn_id);      /* net_server.h (which pulls in lwIP for the host tests) */
bool net_conn_lan_paired(int conn_id);

void handle_status(int conn_id, const char *json) {
    (void)json;
    /* The full form's worst case is over 2 KB (test_ch_status.c); the hw task has ~7 KB of stack
       left. A connection's TX ring takes a reply only whole (conn_tx.c, 2048 B), so a full form
       it does not take goes out as the short form instead. */
    char resp[2304];
    status_in_t in;
    status_read(&in);
    lease_local_get(conn_id, HAL_GetTick(), &in.local_lease);
    in.lan_paired = (command_handler_policy_src(conn_id) != POLICY_SRC_LAN || net_conn_on_usb(conn_id) ||
                     !pod_policy_lan_pairing()) ? -1 : net_conn_lan_paired(conn_id) ? 1 : 0;
    bp_emit_t e;
    /* The cloud command channel always gets the short form (see the top of this file). */
    if (conn_id != CH_CLOUD_CONN) {
        bp_emit_init(&e, resp, sizeof(resp));
        status_emit(&e, &in, false);
        if (bp_emit_ok(&e) && at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e)) == 0)
            return;
        /* conn_tx is all or nothing: nothing went out, so send the short form. */
    }
    bp_emit_init(&e, resp, sizeof(resp));
    status_emit(&e, &in, true);
    if (!bp_emit_ok(&e)) { send_error(conn_id, "status too large"); return; }
    if (at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e)) != 0) {
        /* A reply the connection's TX ring cannot take whole says so instead of the connection
           just closing. */
        char msg[64];
        snprintf(msg, sizeof(msg), "status too large for this connection (%u bytes)",
                 (unsigned)bp_emit_len(&e));
        send_error(conn_id, msg);
    }
}

/* {"cmd":"log"[,"from":N][,"boot":"prev"]}: one page of the recent log (log_keep.h) from position N.
   Sent as is, not through send_ok_large, which would trace the log into the console. */
void handle_log(int conn_id, const char *json) {
    char v[12];
    const bool prev = bp_json_get(json, "boot", v, sizeof(v)) && strcmp(v, "prev") == 0;
    uint32_t from = bp_json_get(json, "from", v, sizeof(v)) ? (uint32_t)strtoul(v, NULL, 10) : 0u, end;
    char *resp = pvPortMalloc(BP_CLOUD_REPLY_MAX + LOG_PAGE_BYTES + 1u);
    if (!resp) { send_error(conn_id, "out of memory for the reply"); return; }
    char *text = resp + BP_CLOUD_REPLY_MAX;
    const uint32_t n = (uint32_t)log_keep_read(prev, &from, &end, text, LOG_PAGE_BYTES + 1u);
    bp_emit_t e;
    bp_emit_init(&e, resp, BP_CLOUD_REPLY_MAX);
    bp_emit(&e, "{\"status\":\"ok\",\"data\":{\"from\":%lu,\"next\":%lu,\"end\":%lu,\"uptime_s\":%lu,\"prev\":%s,\"text\":",
            (unsigned long)from, (unsigned long)(from + n), (unsigned long)end,
            (unsigned long)(HAL_GetTick() / 1000u), log_keep_prev() ? "true" : "false");
    bp_emit_jstr(&e, text);
    bp_emit_raw(&e, "}}\n");
    at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e));
    vPortFree(resp);
}

/* `diag`: the diagnostics that used to make the full status form too big for a connection's TX
   ring (3.10.9): per-task stack headroom (minimum-ever free bytes, every task incl. IDLE, so
   stack_min says which task it is), the heap, the lwIP memory and pbuf pool high-water marks,
   failed allocations, the console's dropped-byte counters and the revision-strap voltage. */
#define DIAG_CRASH_LOG_BYTES 256u   /* the tail of the previous boot's log in diag.crash_log */
void handle_diag(int conn_id, const char *json) {
    (void)json;
    char resp[DIAG_REPLY_MAX];
    bp_emit_t e;
    bp_emit_init(&e, resp, sizeof(resp));
    extern volatile uint32_t g_malloc_failures;   /* main.c: allocations that failed after boot */
    bp_emit(&e, "{\"status\":\"ok\",\"data\":{\"heap_free\":%u,\"heap_min\":%u,\"heap_largest\":%u,\"stack_min\":%u,\"msp_min\":%u,\"libc_heap\":%u,",
            sys_health_heap_free(), sys_health_heap_min_free(), sys_health_heap_largest(), sys_health_stack_min_free(),
            sys_health_msp_free(), sys_health_libc_heap_used());
    bp_emit(&e, "\"lwip_mem_max\":%lu,\"lwip_mem_size\":%lu,\"lwip_mem_err\":%lu,\"pbuf_pool_max\":%u,\"pbuf_pool_size\":%u,\"pbuf_pool_err\":%lu,",
            (unsigned long)lwip_stats.mem.max, (unsigned long)lwip_stats.mem.avail,
            (unsigned long)lwip_stats.mem.err,
            (unsigned)lwip_stats.memp[MEMP_PBUF_POOL]->max, (unsigned)lwip_stats.memp[MEMP_PBUF_POOL]->avail,
            (unsigned long)lwip_stats.memp[MEMP_PBUF_POOL]->err);
    bp_emit(&e, "\"malloc_failures\":%lu,\"rx_dropped\":%lu,\"tx_dropped\":%lu,\"board_rev_mv\":%d,",
            (unsigned long)g_malloc_failures, (unsigned long)console_rx_dropped(),
            (unsigned long)console_tx_dropped(), board_rev_strap_mv());
    /* The second strap: digital v4 and later only, so older boards report what they did. */
    if (board_rev2_strap_mv() >= 0) bp_emit(&e, "\"board_rev2_mv\":%d,", board_rev2_strap_mv());
    /* Die temperature and supply (die_health.h): absent until the first reading. */
    bp_emit(&e, "\"sleep_pct\":%u,", idle_sleep_percent());
    if (die_health_temp_c() != DIE_HEALTH_UNKNOWN) bp_emit(&e, "\"temp_c\":%d,", die_health_temp_c());
    bp_emit(&e, "\"heat_off\":%s,\"heat_trips\":%lu,", heat_off_active() ? "true" : "false",
            (unsigned long)heat_off_get()->trips);
    if (die_health_vdda_mv() > 0) bp_emit(&e, "\"vdda_mv\":%d,", die_health_vdda_mv());
    bp_emit(&e, "\"pvd\":%s,\"pvd_trips\":%lu,", die_health_pvd_low() ? "true" : "false",
            (unsigned long)die_health_pvd_trips());
    /* A UART frame of the current or last session had a low stop bit (its byte is lost). */
    bp_emit(&e, "\"uart_rx_frame_error\":%s,\"uart_tx_dropped\":%lu,", fpga_uart_rx_frame_error() ? "true" : "false",
            (unsigned long)fpga_uart_tx_dropped());
    /* Sags of the 3.3 V supply, this boot and the one before (vdd_sag.h). */
    vdd_sag_t sag;
    die_health_sag(&sag);
    vdd_sag_emit(&e, &sag, die_health_sag_prev(), die_health_brownout(), HAL_GetTick());
    bp_emit_raw(&e, ",");
    /* After a crash: the last log lines before it, kept across the reset (log_keep.h). The console
       `status` has all of them. */
    const log_ring_t *prev = log_keep_prev();
    if (prev) {
        char tail[DIAG_CRASH_LOG_BYTES];
        log_ring_tail(prev, tail, sizeof(tail));
        bp_emit_raw(&e, "\"crash_log\":");
        bp_emit_jstr(&e, tail);
        bp_emit_raw(&e, ",");
    }
    sys_health_task_t t[SYS_HEALTH_MAX_TASKS];
    int n = sys_health_tasks(t, SYS_HEALTH_MAX_TASKS);
    bp_emit(&e, "\"failures\":{\"fpga_spi\":%lu,\"i2c_bus\":%lu,\"i2c_no_answer\":%lu,\"dac_stop_retries\":%lu,\"supply_off_retries\":%lu},",
            (unsigned long)g_fpga_spi_failed, (unsigned long)g_i2c_bus_failed, (unsigned long)g_i2c_no_answer,
            (unsigned long)g_dac_stop_retries, (unsigned long)g_supply_off_retries);
    bp_emit_raw(&e, "\"stacks\":{");
    for (int i = 0; i < n; i++) {
        if (i) bp_emit_raw(&e, ",");
        bp_emit_jstr(&e, t[i].name);
        bp_emit(&e, ":%u", t[i].stack_free);
    }
    bp_emit_raw(&e, "}}}\n");
    if (!bp_emit_ok(&e)) { send_error(conn_id, "diag too large"); return; }
    at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e));
}
