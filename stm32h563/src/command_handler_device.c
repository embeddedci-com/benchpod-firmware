/*
 * command_handler_device.c — the pod itself: target power, identity and the iCE40 (status is in
 * command_handler_status.c).
 *
 *   power_status, target_power, target_status
 *   identity_public, identity_pop, identity_wipe (USB console only)
 *   usb_cc, nrst
 *   fpga_image, reboot, psram_ping
 *
 * Runs on the hw worker task, like the rest of command_handler.
 */
#include "command_handler.h"
#include "command_handler_internal.h"
#include "gw_caps.h"
#include "wiring_doc.h"
#include "wiring_store.h"   /* la_voltage_from_profile reads the active profile's la_mv */
#include "bp_errors.h"
#include "at_driver.h"
#include "bp_json.h"     /* shared flat-JSON parser + bounds-tracked emitter */
#include "signal_engine.h"
#include "la_io.h"
#include "stm32h5xx_hal.h"   /* NVIC_SystemReset for the reboot command, HAL_GetTick */
#include "boot_guard.h"       /* boot_guard_planned_reset before the reboot */
#include "wifi_manager.h"
#include "target_power.h"
#include "board_caps.h"
#include "device_identity.h"
#include "i2c_bus.h"
#include "ina238.h"
#include "b64url.h"
#include "cloud_client.h"
#include "esp_wifi_ctrl.h"
#include "usb_device.h"
#include "usb_netif.h"
#include "board_info.h"
#include "board_rev.h"
#include "usb_cc.h"
#include "nrst_ctrl.h"
#include "dac_limits.h"
#include "ice40_flash.h"
#include "blob_store.h"
#include "sensor_mgr.h"   /* sensor_mgr_digital_names: an image switch away from emulation */
#include "version.h"     /* FIRMWARE_VERSION (single source) */
#include "cloud_caps.h"     /* the capabilities, shared with the cloud announcement */
#include "module_link.h"   /* digital v3r3: the module object */
#include "la_pins.h"
#include "dut_supply.h"
#include "input_alert.h"
#include "ext_heat.h"
#include "heat_off.h"
#include "die_health.h"   /* power_status: temp_c */
#include "supply.h"
#include "psram.h"       /* psram_selftest_str */
#include "pwr_cycle.h"   /* reboot "hard" */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/time.h"
#include "bp_log.h"
#include "ice40_switch.h"   /* fpga_image: switch counters */

/* JSON parsing is shared (see bp_json.h); same aliases as command_handler.c. */
#define json_get_value      bp_json_get
#define json_flag           bp_json_flag

/* Deferred reboot for the `reboot` command: send the reply first, then reset a beat later
   (command_handler_poll) so it flushes to the client before the pod restarts. */
static bool             s_reboot_pending;
static bool             s_reboot_hard;     /* power-cycle instead of a processor reset */
static absolute_time_t  s_reboot_at;

/* command_handler_poll's device pass: the deferred `reboot`.  Quiet the outputs first (the
   reset would drop them anyway, but a DAC or DUT supply never keeps running into the restart),
   then reset. */
void device_poll(void) {
    if (s_reboot_pending && time_reached(s_reboot_at)) {
        LOG_W("[reboot] restarting the pod (boot reloads the iCE40)\n");
        dac_stop();
        sm_on_dac_stop();
        (void)target_power_enable(1, false);
        (void)target_power_enable(2, false);
        (void)dut_supply_set(DUT_SUPPLY_3V3, false);   /* no-ops without the J1 supplies */
        (void)dut_supply_set(DUT_SUPPLY_1V8, false);
        boot_guard_planned_reset(true);
        if (s_reboot_hard) {
            LOG_W("[reboot] switching the pod's power off (PWR_CYCLE)\n");
            (void)pwr_cycle_now(2000);   /* does not return when the power drops */
            LOG_W("[reboot] power did not drop (PWR_CYCLE), restarting the processor instead\n");
        }
        NVIC_SystemReset();   /* does not return */
    }
}

/* The wiring profile each rail was switched on with (target_power "profile"), "" = none named.
   RAM only: a reboot turns the DUT off, and the next power-on names its profile again. */
static char s_rail_profile[2][WIRING_NAME_MAX + 1];   /* [efuse - 1] */

void target_power_rail_profile_clear(int efuse) {
    if (efuse == 1 || efuse == 2) s_rail_profile[efuse - 1][0] = '\0';
}

/* The supply a request names: "supply" ("5v", "external", "3v3", "1v8") or the older "efuse" (1 or 2),
   never both (BP0091).  1: *out is set.  0: neither key.  -1: the error is sent. */
int request_supply(int conn_id, const char *json, supply_t *out) {
    char sv[16] = {0}, ef[16] = {0};
    bool has_s = json_get_value(json, "supply", sv, sizeof(sv));
    bool has_e = json_get_value(json, "efuse", ef, sizeof(ef));
    switch (supply_resolve(has_s ? sv : NULL, has_e ? ef : NULL, false, out)) {
    case SUPPLY_REQ_OK:         return 1;
    case SUPPLY_REQ_ABSENT:     return 0;
    case SUPPLY_REQ_BOTH:       bp_err_power_supply_and_efuse(conn_id); return -1;
    case SUPPLY_REQ_BAD_SUPPLY: send_error(conn_id, "supply must be one of " SUPPLY_LIST); return -1;
    default:                    send_error(conn_id, "invalid efuse: use 1 or 2, or supply " SUPPLY_LIST); return -1;
    }
}

void handle_target_power(int conn_id, const char *json) {
    char profile[WIRING_NAME_MAX + 1] = {0};
    char delay_s[12] = {0};

    supply_t sup;
    int rq = request_supply(conn_id, json, &sup);
    if (rq < 0) return;
    if (rq == 0) {
        send_error(conn_id, "missing supply (" SUPPLY_LIST ")");
        return;
    }
    char en_s[8] = {0};   /* "enabled":true|false (firmware up to 3.10.13: "state":0|1) */
    if (!json_get_value(json, "enabled", en_s, sizeof(en_s)) ||
        (strcmp(en_s, "true") != 0 && strcmp(en_s, "false") != 0)) {
        send_error(conn_id, "enabled must be true or false");
        return;
    }

    bool     on       = strcmp(en_s, "true") == 0;
    if (supply_is_j1(sup)) {   /* "3v3" / "1v8" (BenchPod v4): J1 pin 17 or 18 */
        uint32_t rd = 0;
        if (json_get_value(json, "delay_ms", delay_s, sizeof(delay_s)))
            rd = (uint32_t)strtoul(delay_s, NULL, 0);
        int sr = dut_supply_schedule(sup == SUPPLY_3V3 ? DUT_SUPPLY_3V3 : DUT_SUPPLY_1V8, on, rd);
        if (sr == DUT_SUPPLY_BLOCKED) {
            bp_err_power_supply_interlock(conn_id, supply_name(sup),
                                          supply_name(sup == SUPPLY_3V3 ? SUPPLY_1V8 : SUPPLY_3V3));
            return;
        }
        if (sr != 0) {
            bp_err_power_supply_not_on_pod(conn_id, supply_name(sup));
            return;
        }
        char rp[72];
        snprintf(rp, sizeof(rp), "{\"supply\":\"%s\",\"enabled\":%s,\"delay_ms\":%u}", supply_name(sup),
                 on ? "true" : "false", (unsigned)rd);
        send_ok_str(conn_id, rp);
        return;
    }
    int      efuse    = supply_efuse(sup);
    int pr = bp_json_get_fit(json, "profile", profile, sizeof(profile));
    if (pr != 0 && (pr < 0 || !wiring_name_ok(profile))) {
        bp_err_wiring_bad_name(conn_id, profile);
        return;
    }
    if (on) {
        const wiring_index_t *idx = wiring_store_index();
        const uint8_t *doc = wiring_store_doc();
        if (idx && doc) {
            int at = profile[0] ? wiring_index_find(idx, profile) : idx->def;
            if (at >= 0 && at < idx->count &&
                wiring_doc_json_vref_dut(doc + idx->e[at].off, idx->e[at].len)) {
                send_error(conn_id, VREF_OUTPUT_ONLY);
                return;
            }
        }
    }
    uint32_t delay_ms = 0;
    if (json_get_value(json, "delay_ms", delay_s, sizeof(delay_s)))
        delay_ms = (uint32_t)strtoul(delay_s, NULL, 0);

    /* delay_ms == 0 applies immediately; > 0 schedules and fires from the main
       poll loop, so the connection can switch to e.g. UART proxy meanwhile. */
    const int sr = target_power_schedule(efuse, on, delay_ms);
    if (sr == TARGET_POWER_BLOCKED) {
        const ext_heat_t *eh = ext_heat_get();
        bp_err_power_external_heat(conn_id, eh ? (int32_t)ext_heat_retry_s(eh) : 0);
        return;
    }
    if (sr != 0) {
        send_error(conn_id, "the power expander did not answer: the supply was not changed");
        return;
    }
    strcpy(s_rail_profile[efuse - 1], on ? profile : "");

    /* "enabled" echoes the requested state; with delay_ms > 0 it is the state
       the eFuse will reach once the delay elapses.  "efuse" stays for hosts from before "supply". */
    char payload[96];
    snprintf(payload, sizeof(payload),
             "{\"supply\":\"%s\",\"efuse\":%d,\"enabled\":%s,\"delay_ms\":%u}",
             supply_name(sup), efuse, on ? "true" : "false", (unsigned)delay_ms);
    send_ok_str(conn_id, payload);
}

/* The I/O voltage from the wiring profile, when none is set yet (RAM only: unset after a boot, so
   the hosts used to have to set it every time). The profile is the one a powered rail was switched
   on with, else the pod's default (the active profile). Its la_mv is read from the copy in RAM, so
   this never touches the bus. Hw worker (with every LA operation and every profile save). */
bool la_voltage_from_profile(void) {
    if (la_vccio_get_mv() != LA_VCCIO_UNSET) return true;
    la_voltage_note_external(false);
    const wiring_index_t *idx = wiring_store_index();
    const uint8_t *doc = wiring_store_doc();
    if (!idx || !doc || idx->count == 0) return false;
    int at = -1;
    for (int ef = 1; ef <= 2 && at < 0; ef++) {
        bool on = false;
        (void)target_power_get_cached(ef, &on, NULL);
        if (on && s_rail_profile[ef - 1][0]) at = wiring_index_find(idx, s_rail_profile[ef - 1]);
    }
    if (at < 0 && idx->def != WIRING_NO_DEFAULT) at = idx->def;
    if (at < 0) return false;
    const wiring_entry_t *e = &idx->e[at];
    if (wiring_doc_json_vref_dut(doc + e->off, e->len)) {
        la_voltage_note_external(true);
        return false;
    }
    uint16_t mv = wiring_doc_json_la_mv(doc + e->off, e->len);
    /* A 5 V profile on a board without 5 V I/O counts as no voltage, as before 5 V existed. */
    if (mv == LA_VCCIO_5V0 && !board_caps()->la_5v) mv = 0;
    if (!mv) return false;
    char why[LA_PINS_ERR_MAX];
    if (!la_pins_check_voltage_change(LA_VCCIO_UNSET, mv, why, sizeof(why))) {
        LOG_W("[la] I/O voltage from profile %s refused: %s\n", e->name, why);
        return false;
    }
    if (la_vccio_set_mv(mv) != 0) {
        LOG_W("[la] I/O voltage %u mV from profile %s refused by the board\n", (unsigned)mv, e->name);
        return false;
    }
    LOG_D("[la] I/O voltage %u mV from wiring profile %s\n", (unsigned)mv, e->name);
    return true;
}

#define TF(b) ((b) ? "true" : "false")

/* One eFuse's state as the object target_status reports it ("efuse1"/"efuse2" and "supplies"). */
static void emit_efuse_state(bp_emit_t *e, const target_power_status_t *st, const char *profile) {
    bp_emit(e, "{\"enabled\":%s,\"fault\":%s,\"valid\":%s,\"flt_pin\":%d,\"reverse_blocks\":%lu,\"profile\":%s%s}",
            TF(st->enabled), TF(st->fault), TF(st->valid), st->flt_pin, (unsigned long)st->reverse_blocks, profile,
            st->read_ok ? "" : ",\"read_ok\":false");
}

void handle_target_status(int conn_id, const char *json) {
    (void)json;
    target_power_status_t ef[2];
    target_power_get_status_all(ef);
    const target_power_status_t e1 = ef[0], e2 = ef[1];

    /* "profile": the wiring profile the supply was switched on with (target_power "profile"),
       null when it is off or none was named. */
    char p1[WIRING_NAME_MAX + 3] = "null", p2[WIRING_NAME_MAX + 3] = "null";
    if (e1.enabled && s_rail_profile[0][0]) snprintf(p1, sizeof(p1), "\"%s\"", s_rail_profile[0]);
    if (e2.enabled && s_rail_profile[1][0]) snprintf(p2, sizeof(p2), "\"%s\"", s_rail_profile[1]);
    /* Built and sent directly like handle_status (the reply outgrows send_ok_str's buffer).
       "efuse1"/"efuse2"/"status_supported" are the released keys; "supplies" is the same by name,
       plus "3v3" and "1v8" (J1 pins 17 and 18) on boards that switch them. */
    char resp[1024];
    bp_emit_t e;
    bp_emit_init(&e, resp, sizeof(resp));
    bp_emit_raw(&e, "{\"status\":\"ok\",\"data\":{\"efuse1\":");
    emit_efuse_state(&e, &e1, p1);
    bp_emit_raw(&e, ",\"efuse2\":");
    emit_efuse_state(&e, &e2, p2);
    bp_emit(&e, ",\"status_supported\":%s,\"supplies\":{\"5v\":", TF(e1.status_supported));
    emit_efuse_state(&e, &e1, p1);
    bp_emit_raw(&e, ",\"external\":");
    emit_efuse_state(&e, &e2, p2);
    if (dut_supply_present())
        bp_emit(&e, ",\"3v3\":{\"enabled\":%s},\"1v8\":{\"enabled\":%s}",
                TF(dut_supply_get(DUT_SUPPLY_3V3)), TF(dut_supply_get(DUT_SUPPLY_1V8)));
    bp_emit_raw(&e, "}}}\n");
    if (!bp_emit_ok(&e)) {   /* cannot happen with the sizes above; never send a torn reply */
        send_error(conn_id, "target_status reply overflow");
        return;
    }
    if (at_send_data(conn_id, (const uint8_t *)resp, bp_emit_len(&e)) != 0) {
        at_close_connection(conn_id);
    }
}

/* `power_status` — read the on-board INA238 current monitors (0x40 = the 5v supply,
   0x44 = external supply). Reports bus voltage (mV) + current (µA) per supply;
   `ok:false` when a supply can't be read. Single-reply (cloud command channel).
   Boards with the pod's own monitor (0x41) add "pod": the pod's 5 V current (the DUT's
   5v supply bypasses that shunt) and total_ua, pod + 5v supply = what the USB input
   delivers. Older boards leave "pod" out. */
void handle_power_status(int conn_id, const char *json) {
    (void)json;
    int ibus = 0, ish = 0, icur = 0;
    int ebus = 0, esh = 0, ecur = 0;
    int pbus = 0, psh = 0, pcur = 0;
    bool int_ok = (ina238_read(I2C_ADDR_INA238_INTERNAL, &ibus, &ish, &icur) == 0);
    bool ext_ok = (ina238_read(I2C_ADDR_INA238_EXTERNAL, &ebus, &esh, &ecur) == 0);
    bool pod = ina_pod_present(), pod_ok = false;
    if (pod) {
        pod_ok = (ina238_read(I2C_ADDR_INA_POD, &pbus, &psh, &pcur) == 0);
    }

    char resp[768];
    bp_emit_t e;
    bp_emit_init(&e, resp, sizeof(resp));
    /* "internal"/"external" are the released keys; "supplies" is the same by supply name. */
    bp_emit(&e, "{\"status\":\"ok\",\"data\":{"
                "\"internal\":{\"ok\":%s,\"bus_mv\":%d,\"current_ua\":%d},"
                "\"external\":{\"ok\":%s,\"bus_mv\":%d,\"current_ua\":%d},"
                "\"supplies\":{\"5v\":{\"ok\":%s,\"bus_mv\":%d,\"current_ua\":%d},"
                "\"external\":{\"ok\":%s,\"bus_mv\":%d,\"current_ua\":%d}}",
            int_ok ? "true" : "false", ibus, icur,
            ext_ok ? "true" : "false", ebus, ecur,
            int_ok ? "true" : "false", ibus, icur,
            ext_ok ? "true" : "false", ebus, ecur);
    if (pod) {
        bp_emit(&e, ",\"pod\":{\"ok\":%s,\"bus_mv\":%d,\"current_ua\":%d",
                pod_ok ? "true" : "false", pbus, pcur);
        if (pod_ok && int_ok) bp_emit(&e, ",\"total_ua\":%ld", (long)pcur + (long)icur);
        /* Digital v4: the input undervoltage alert (input_alert.h).  events: dips of +5V_IN
           below limit_mv since boot; before_boot: one happened before this boot (the latch
           survived an MCU reset); min_mv: the lowest voltage read during them. */
        const input_alert_t *ia = input_alert_get();
        if (ia) {
            bp_emit(&e, ",\"input_alert\":{\"limit_mv\":%u,\"active\":%s,\"events\":%lu,"
                        "\"before_boot\":%s,\"min_mv\":",
                    (unsigned)INPUT_ALERT_LIMIT_MV, TF(ia->active), (unsigned long)ia->events,
                    TF(ia->before_boot));
            if (ia->min_mv >= 0) bp_emit(&e, "%d", ia->min_mv); else bp_emit_raw(&e, "null");
            bp_emit_raw(&e, ",\"last_s_ago\":");
            if (ia->events) bp_emit(&e, "%lu", (unsigned long)((HAL_GetTick() - ia->last_ms) / 1000u));
            else            bp_emit_raw(&e, "null");
            bp_emit_raw(&e, "}");
        }
        bp_emit_raw(&e, "}");
    }
    if (die_health_temp_c() != DIE_HEALTH_UNKNOWN) bp_emit(&e, ",\"temp_c\":%d", die_health_temp_c());
    bp_emit(&e, ",\"heat_off\":%s", TF(heat_off_active()));   /* the pod's own shutdown (heat_off.h) */
    /* The first v3 boards: the heat limit on 5v and external together (ext_heat.h). */
    const ext_heat_t *eh = ext_heat_get();
    if (eh)
        bp_emit(&e, ",\"heat_limit\":{\"state\":\"%s\",\"trips\":%lu,\"retry_s\":%lu}",
                ext_heat_state_name(eh->state), (unsigned long)eh->trips, (unsigned long)ext_heat_retry_s(eh));
    bp_emit_raw(&e, "}}\n");
    if (at_send_data(conn_id, (const uint8_t *)resp, strlen(resp)) != 0) {
        at_close_connection(conn_id);
    }
}

/* ---- Device identity (Ed25519) ---- */

#define IDENT_NONCE_MAX 128   /* max nonce we will sign, in bytes */

void handle_identity_public(int conn_id, const char *json) {
    (void)json;
    uint8_t pub[DEVICE_ID_PUBLIC_LEN];
    if (device_identity_get_public(pub) != 0) {
        char msg[128];
        snprintf(msg, sizeof(msg), "identity not available: %s", device_identity_problem());
        send_error(conn_id, msg);
        return;
    }
    char b64[B64URL_ENCODED_LEN(DEVICE_ID_PUBLIC_LEN) + 1];
    b64url_encode(pub, sizeof(pub), b64, sizeof(b64));

    char payload[B64URL_ENCODED_LEN(DEVICE_ID_PUBLIC_LEN) + 16];
    snprintf(payload, sizeof(payload), "{\"public\":\"%s\"}", b64);
    send_ok_str(conn_id, payload);
}

void handle_identity_pop(int conn_id, const char *json) {
    char nonce_b64[B64URL_ENCODED_LEN(IDENT_NONCE_MAX) + 4];
    if (!json_get_value(json, "nonce", nonce_b64, sizeof(nonce_b64))) {
        send_error(conn_id, "missing nonce");
        return;
    }

    uint8_t nonce[IDENT_NONCE_MAX];
    size_t  nonce_len = 0;
    if (b64url_decode(nonce_b64, nonce, sizeof(nonce), &nonce_len) != 0) {
        send_error(conn_id, "invalid nonce");
        return;
    }

    uint8_t sig[DEVICE_ID_SIG_LEN];
    /* Signed under the proof-of-possession context, NOT the WS-auth context, so
       a pop signature obtained over the open command port can't be replayed as
       cloud WS authentication (see device_identity.h). */
    if (device_identity_sign_ctx(DEVICE_ID_CTX_POP, nonce, nonce_len, sig) != 0) {
        send_error(conn_id, "identity not available");
        return;
    }

    char b64[B64URL_ENCODED_LEN(DEVICE_ID_SIG_LEN) + 1];
    b64url_encode(sig, sizeof(sig), b64, sizeof(b64));

    /* {"status":"ok","data":{"signature":"<86 chars>"}}\n exceeds send_ok_str's
       128-byte buffer, so build and send directly like handle_target_status. */
    char resp[B64URL_ENCODED_LEN(DEVICE_ID_SIG_LEN) + 64];
    snprintf(resp, sizeof(resp),
             "{\"status\":\"ok\",\"data\":{\"signature\":\"%s\"}}\n", b64);
    if (at_send_data(conn_id, (const uint8_t *)resp, strlen(resp)) != 0) {
        at_close_connection(conn_id);
    }
}

/* identity_wipe: command_handler_recovery.c (the USB link; the console had it up to 3.10.13). */

/* Report the USB-C CC-line state (rev3+): which orientation the cable is in and
   how much current the upstream source advertises.
     {"cmd":"usb_cc"}  -> {"supported":true,"cc1_mv":..,"cc2_mv":..,
                           "orientation":"cc1"|"cc2"|"none",
                           "advertised":"none"|"default"|"1.5A"|"3.0A",
                           "advertised_ma":0|500|1500|3000}
   Report-only: nothing in the firmware gates on it. */
void handle_usb_cc(int conn_id, const char *json) {
    (void)json;
    usb_cc_t cc;
    if (usb_cc_read(&cc) != 0) {
        /* Distinguish "this board has no CC taps" from "the conversion failed",
           so a genuine ADC fault is never reported as a valid 0 mV reading. */
        send_error(conn_id, cc.supported ? "usb cc read failed"
                                         : "usb cc monitoring needs a v3 pod");
        return;
    }
    static const char *const orient[] = { "none", "cc1", "cc2" };
    char payload[176];
    snprintf(payload, sizeof(payload),
             "{\"supported\":%s,\"cc1_mv\":%d,\"cc2_mv\":%d,\"orientation\":\"%s\","
             "\"advertised\":\"%s\",\"advertised_ma\":%d}",
             cc.supported ? "true" : "false", cc.cc1_mv, cc.cc2_mv,
             orient[(cc.orientation >= 0 && cc.orientation <= 2) ? cc.orientation : 0],
             cc.advertised, cc.advertised_ma);
    send_ok_str(conn_id, payload);
}

/* Drive the dedicated target-reset line (rev3+, /NRST_CONTROL on J1 pin 22).
     {"cmd":"nrst","assert":true}   -> hold the target in reset
     {"cmd":"nrst","assert":false}  -> release (Hi-Z; the DUT's pull-up wins)
     {"cmd":"nrst","pulse_ms":50}   -> assert, wait, release
     {"cmd":"nrst"}                 -> report state
   Flashing does NOT need this: dap_start's CMSIS-DAP SWJ_PINS already drives the
   same pin, so an OpenOCD/pyOCD connect-under-reset works with no extra call.
   This is for power-on-reset style test steps that are not flashing. */
void handle_nrst(int conn_id, const char *json) {
    if (!nrst_ctrl_supported()) {
        send_error(conn_id, "nrst pin needs a v3 pod");
        return;
    }
    char s[12] = {0};
    if (json_get_value(json, "pulse_ms", s, sizeof(s))) {
        int ms = atoi(s);
        if (ms <= 0) { send_error(conn_id, "pulse_ms must be > 0"); return; }
        nrst_ctrl_pulse((uint32_t)ms);
    } else if (json_get_value(json, "assert", s, sizeof(s))) {
        nrst_ctrl_assert(json_flag(json, "assert"));
    }
    char payload[64];
    snprintf(payload, sizeof(payload), "{\"supported\":true,\"asserted\":%s}",
             nrst_ctrl_is_asserted() ? "true" : "false");
    send_ok_str(conn_id, payload);
}

/* {"cmd":"fpga_image","image":0|1|2|"loop"|"deep"|"emulation"} — switch the running iCE40
   gateware IMAGE (0 = closed-loop, 1 = deep-DAC-PSRAM-replay, 2 = sensor emulation, gateware v54+).
   fpga_warmboot() loads the image straight from its W25Q slot in SPI slave mode (about 80 ms, no
   flash write; ice40_slave_load), falling back to writing it to the config flash (2-3 s) when
   that fails. Returns the new image's {image, name, version, features}; also asks the
   net task to re-announce capabilities so the server's cached caps track the swap.
   {"cmd":"fpga_image"} alone reports the running image. Leaving the emulation image while I2C,
   SPI or UART sensors run is refused (they need it): sensor_stop them first.
   Asking for the image that already runs does nothing ("switched":false, no flash write);
   "force":true reloads it anyway. Every reply carries the switch counters since boot
   (ice40_switch.h, also in status). */
void handle_fpga_image(int conn_id, const char *json) {
    char s[16] = {0};
    char payload[ICE40_SWITCH_REPLY_MAX];   /* worst case ~270: every counter at 2^32-1 */
    bp_emit_t e;
    if (!json_get_value(json, "image", s, sizeof(s)) || !s[0]) {
        int kind = signal_engine_image_kind();
        bp_emit_init(&e, payload, sizeof(payload));
        ice40_switch_reply(&e, kind, signal_engine_image_name(kind), signal_engine_fpga_version(),
                           signal_engine_fpga_features(), -1);
        send_ok_large(conn_id, payload);   /* ~270 B worst case: past send_ok_str (231) */
        return;
    }
    int img = -1;
    if (!strcmp(s, "0") || !strcmp(s, "loop")) img = 0;
    else if (!strcmp(s, "1") || !strcmp(s, "deep")) img = 1;
    else if (!strcmp(s, "2") || !strcmp(s, "emulation")) img = 2;
    if (img < 0) { send_error(conn_id, "image must be 0 (loop), 1 (deep) or 2 (emulation)"); return; }
    if (img == 2 && !require_gw(conn_id, gw_caps()->emulation, "the emulation image", EMULATION_MIN_GW)) return;
    if (img != 2) {
        char names[96];
        if (sensor_mgr_digital_names(names, sizeof(names))) {
            bp_err_image_switch_sensors_running(conn_id, names);
            return;
        }
    }
    uint8_t ver = 0, feats = 0;
    bool skipped = false;
    if (!fpga_image_swap_ex(conn_id, img, json_flag(json, "force"), &skipped, &ver, &feats)) return;
    bp_emit_init(&e, payload, sizeof(payload));
    ice40_switch_reply(&e, img, signal_engine_image_name(img), ver, feats, skipped ? 0 : 1);
    send_ok_large(conn_id, payload);   /* ~270 B worst case: past send_ok_str (231) */
}

bool fpga_image_swap(int conn_id, int img, uint8_t *ver_out, uint8_t *feats_out) {
    return fpga_image_swap_ex(conn_id, img, false, NULL, ver_out, feats_out);
}

bool fpga_image_swap_ex(int conn_id, int img, bool force, bool *skipped_out,
                        uint8_t *ver_out, uint8_t *feats_out) {
    if (!heavy_begin(conn_id)) return false;
    bool skipped = false;
    int rc = fpga_warmboot_ex((uint8_t)img, force, &skipped);
    if (skipped_out) *skipped_out = skipped;
    uint8_t ver = signal_engine_fpga_version();
    uint8_t feats = signal_engine_fpga_features();
    heavy_release(conn_id);
    if (rc == -1) { send_error(conn_id, "image must be 0 (loop), 1 (deep) or 2 (emulation)"); return false; }
    if (rc == -2) {
        char msg[128];
        snprintf(msg, sizeof(msg), "image %d is not installed on the pod (W25Q slot %s is empty): "
                 "install the gateware blobs", img, blob_name((blob_id_t)ice40_image_slot(img)));
        send_error(conn_id, msg);
        return false;
    }
    if (rc == -3) { send_error(conn_id, "image switch: reflash failed (CDONE never rose)"); return false; }
    if (rc == -5) { signal_engine_psram_report_wedge(); send_error(conn_id, "image switch: iCE40->PSRAM write inoperable after retries (reboot the pod: it restarts and reloads the iCE40)"); return false; }
    if (rc != 0)  { send_error(conn_id, "image switch failed"); return false; }
    if (skipped) {   /* nothing changed: no caps resend, no DAC re-park */
        if (ver_out) *ver_out = ver;
        if (feats_out) *feats_out = feats;
        return true;
    }
    /* The live image (and thus dac_control_loop / dac_deep_replay / dac_replay_max_samples) just
       changed — re-announce so the cloud/webapp gate on the NEW image, not the connect-time one. */
    cloud_client_request_caps_resend();
    /* A reconfigure can glitch the DAC's SPI lines: put an output stage back on its park level. */
    if (dac_limits_get()->enabled) (void)dac_limits_park_now();
    if (ver_out) *ver_out = ver;
    if (feats_out) *feats_out = feats;
    return true;
}

/* Gateware v65 split the bus masters out of the emulation image (FPGA_FEATURE_BUS_MASTERS).
   On that image with no emulated I2C/SPI/UART sensor running, swap to the loop image first
   (about 80 ms, as the first sensor_start swaps the other way), so a client that never heard of the
   split keeps working.  With a digital sensor running, refuse with BP0059: the swap would stop it. */
bool require_bus_masters(int conn_id, const char *feature) {
    if (gw_caps()->bus_masters) return true;
    /* The cached FPGA_FEATURES could predate a reconfigure: read it once more before swapping. */
    (void)signal_engine_fpga_features();
    if (gw_caps()->bus_masters) return true;
    char names[96];
    if (sensor_mgr_digital_names(names, sizeof(names))) {
        bp_err_fpga_image_sensors_first(conn_id, feature, "loop");
        return false;
    }
    LOG_I("[image] %s needs the bus masters: leaving the emulation image for the loop image\n", feature);
    return fpga_image_swap(conn_id, 0, NULL, NULL);
}

/* {"cmd":"reboot"[,"mode":"soft"|"hard"]} — restart the pod.  The reboot resets every
   firmware-side mirror and peripheral, and the boot self-test auto-reflashes the iCE40 side
   (psram_boot_selftest_with_recovery), so the pod returns healthy without a physical
   power-cycle: it is also the remote recovery for an inoperable PSRAM datapath.
   "soft" (default): reply {"reboot":"soft"}, then stop the DAC and the DUT supplies and restart
   the processor.  The client gets the reply and then the connection drops: that is success.
   "hard": reply {"reboot":"hard"}, quiet the outputs the same way, then switch the pod's own
   power off and on (PC10 PWR_CYCLE, pwr_cycle.h).  Only a pod with board_caps()->power_cycle
   can (digital v4): every other pod refuses with BP0093 and keeps running.  If the power does
   not drop within 2 s (a fixture feeding +5V_EFUSE), it restarts the processor instead.
   Any other mode is refused. */
void handle_reboot(int conn_id, const char *json) {
    char mode[12] = {0};
    if (!json_get_value(json, "mode", mode, sizeof(mode))) strcpy(mode, "soft");
    bool hard = strcmp(mode, "hard") == 0;
    if (!hard && strcmp(mode, "soft") != 0) {
        send_error(conn_id, "mode must be soft or hard");
        return;
    }
    if (hard && !board_caps()->power_cycle) {
        bp_err_reboot_hard_not_on_pod(conn_id);
        return;
    }
    send_ok_str(conn_id, hard ? "{\"reboot\":\"hard\"}" : "{\"reboot\":\"soft\"}");
    s_reboot_hard = hard;
    s_reboot_at = make_timeout_time_ms(400);   /* let the reply flush, then reset in the poll loop */
    s_reboot_pending = true;
}

/* {"cmd":"psram_ping"[,"count":N]} → {"pass":bool,"count":N,"first_bad":i}
   Shared-bus write solidity check: the iCE40 streams a replicated 8-bit counter through
   the REAL capture datapath (writer -> shared quad bus -> PSRAM) and the STM32
   reads it back.  PASS => the iCE40 writes PSRAM and the STM32 sees it identically;
   FAIL => the iCE40->PSRAM write path is broken (NOT the analog ADC).  Cheap,
   deterministic, self-contained — used by hwe2e TestHW_V2_PsramPing. */
void handle_psram_ping(int conn_id, const char *json) {
    char v[12] = {0};
    int n = 16;
    if (json_get_value(json, "count", v, sizeof(v))) n = atoi(v);
    if (n < 4)   n = 4;
    /* Gateware v68 fails the self-test above 128 words (the capture datapath itself is fine:
       ADC/LA captures write far more). Cap it until the self-test logic is fixed. */
    if (n > 128) n = 128;
    if (!heavy_begin(conn_id)) return;
    int bad = -1;
    int rc = signal_engine_capture_selftest_at(BP_LOG_DEBUG, n, &bad);   /* the reply has the result */
    heavy_release(conn_id);
    char payload[64];
    snprintf(payload, sizeof(payload), "{\"pass\":%s,\"count\":%d,\"first_bad\":%d}",
             rc == 0 ? "true" : "false", n, bad);
    send_ok_str(conn_id, payload);
}
