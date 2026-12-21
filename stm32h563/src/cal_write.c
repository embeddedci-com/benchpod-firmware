/* Calibration changes run synchronously while the caller owns the heavy gate. */
#include "cal_write.h"
#include "command_handler.h"
#include "command_handler_internal.h"
#include "cal_data.h"
#include "i2c_bus.h"
#include "bp_json.h"
#include "cloud_client.h"
#include "dac_limits.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define json_get_value bp_json_get

/* A whole number from the request, e.g. "uv1":-5025500. */
static bool json_long(const char *json, const char *key, long *out) {
    char v[24] = {0};
    if (!json_get_value(json, key, v, sizeof(v)) || !v[0]) return false;
    char *end = NULL;
    long x = strtol(v, &end, 10);
    if (end == v || *end != '\0') return false;
    *out = x;
    return true;
}

/* `calibrate` — this pod's own calibration (adc_cal.h), on top of the compiled-in fits
   (cal_data.h) and kept in flash.
     {"cmd":"calibrate"}                         -> the stored calibration
     {"cmd":"calibrate","source":"current_in"}   -> the ADC offset: J8 must be DISCONNECTED
     {"cmd":"calibrate","dac":"5v","code1":N,"uv1":N,"code2":N,"uv2":N}
                                                 -> this pod's DAC line for a path, from two
                                                    DMM readings of set points it drove
     {"cmd":"calibrate","adc":"cal1"}            -> an ADC gain (cal1|cal2|ext) via a loopback
     {"cmd":"calibrate","comp_hf_dc_e4":N,"comp_c_top_ff":N}
                                                 -> record the ADC divider sweep's result (not applied)
     {"cmd":"calibrate","clear":true}            -> back to the compiled-in fits
     {"cmd":"calibrate","clear":"dac"}           -> one part: offset|dac|adc
   `current_in` is the source a pod can calibrate on its own: with J8 open the terminal is 0 V,
   so what it reads is the front end's offset, which every source shares (adc_cal.h). A reading
   outside +/-150 mV means something is driving J8: it is refused and the old calibration stays.
   The DMM forms are refused while DAC output limits are set (dac_limits.c). */
static void calibrate_write(int conn_id, const char *json) {
    char v[16] = {0};
    if (json_get_value(json, "clear", v, sizeof(v)) && strcmp(v, "false") != 0) {
        int rc = strcmp(v, "true") == 0 ? adc_cal_clear() : adc_cal_clear_part(v);
        if (rc == -4) { send_error(conn_id, "calibrate: cleared but the legacy offset backup failed"); return; }
        if (rc == -2) { send_error(conn_id, "calibrate: clear must be true, offset, dac or adc"); return; }
        if (rc != 0) { send_error(conn_id, "could not clear the calibration"); return; }
        cloud_client_request_caps_resend();
        calibrate_reply(conn_id, NULL, NULL);
        return;
    }
    if (json_get_value(json, "dac", v, sizeof(v))) {
        /* A distinct selector makes older pods reject this instead of fitting points 1 and 2. */
        if (!strcmp(v, "12v5")) {
            bipolar_curve_t p = {.count = 5};
            char code[] = "code1", uv[] = "uv1";
            for (int i = 0; i < 5; i++, code[4]++, uv[2]++) {
                long c, u;
                if (!json_long(json, code, &c) || !json_long(json, uv, &u) ||
                    c < 0 || c > 65535 || u < -20000000 || u > 20000000) {
                    send_error(conn_id, "calibrate: 12v5 needs five code/uv pairs");
                    return;
                }
                p.code[i] = (uint16_t)c;
                p.uv[i] = (int32_t)u;
            }
            const char *why = adc_cal_bipolar_store(&p);
            if (why) send_error(conn_id, why);
            else calibrate_reply(conn_id, NULL, NULL);
            return;
        }
        char extra[16];
        if (json_get_value(json, "code3", extra, sizeof(extra)) ||
            json_get_value(json, "uv3", extra, sizeof(extra))) {
            send_error(conn_id, "calibrate: use 12v5 for five points");
            return;
        }
        int path = dac_limits_path_index(v);
        long c1, u1, c2, u2;
        if (path < 0) { send_error(conn_id, "calibrate: dac must be 3v3, 5v or 12v"); return; }
        if (!json_long(json, "code1", &c1) || !json_long(json, "uv1", &u1) ||
            !json_long(json, "code2", &c2) || !json_long(json, "uv2", &u2)) {
            send_error(conn_id, "calibrate: dac needs code1, uv1, code2 and uv2 (16-bit codes, DMM microvolts)");
            return;
        }
        if (c1 < 0 || c1 > 65535 || c2 < 0 || c2 > 65535 || labs(u1) > 20000000L || labs(u2) > 20000000L) {
            send_error(conn_id, "calibrate: codes are 0-65535 and readings within +/-20 V");
            return;
        }
        const char *why = adc_cal_dac_store(path, (uint16_t)c1, (int32_t)u1, (uint16_t)c2, (int32_t)u2);
        if (why) { send_error(conn_id, why); return; }
        calibrate_reply(conn_id, NULL, NULL);
        return;
    }
    if (json_get_value(json, "comp_hf_dc_e4", v, sizeof(v))) {
        long hf, ctop;
        if (!json_long(json, "comp_hf_dc_e4", &hf) || !json_long(json, "comp_c_top_ff", &ctop)) {
            send_error(conn_id, "calibrate: comp_hf_dc_e4 and comp_c_top_ff go together");
            return;
        }
        const char *why = adc_cal_comp_store(hf, ctop);
        if (why) { send_error(conn_id, why); return; }
        calibrate_reply(conn_id, NULL, NULL);
        return;
    }
    if (json_get_value(json, "adc", v, sizeof(v))) {
        int src = adc_cal_src_index(v);
        /* "range":"low": the low range's gain, through cal1 (adc_cal.h). */
        char rv[12] = {0};
        bool low = json_get_value(json, "range", rv, sizeof(rv)) && strcmp(rv, "normal") != 0;
        if (low && strcmp(rv, "low") != 0) { send_error(conn_id, "calibrate: range must be normal or low"); return; }
        if (low && !adc_range_supported()) { send_error(conn_id, ADC_RANGE_UNSUPPORTED); return; }
        if (low && src != ADC_CAL_SRC_CAL1) {
            send_error(conn_id, "calibrate: the low range is calibrated through cal1 (adc cal1), and serves every source");
            return;
        }
        const char *why = adc_cal_gain_ready(src);
        if (why) { send_error(conn_id, why); return; }
        adc_cal_gain_meas_t m = {0};
        uint32_t span = 0;
        int rc = adc_cal_measure_gain(src, low, &m, &span);
        if (rc == -3) {
            char msg[160];
            snprintf(msg, sizeof(msg), "calibrate: %s not settled (%lu counts pk-pk). Is something connected to the DAC output?",
                     adc_cal_src_name(src), (unsigned long)span);
            send_error(conn_id, msg);
            return;
        }
        if (rc != 0) { send_error(conn_id, rc == -1 ? "route failed" : "adc read failed"); return; }
        why = low ? adc_cal_low_gain_store(&m) : adc_cal_gain_store(src, &m);
        if (why) { send_error(conn_id, why); return; }
        cloud_client_request_caps_resend();   /* the ext fit in the capabilities may have changed */
        calibrate_reply(conn_id, NULL, &m);
        return;
    }
    if (!json_get_value(json, "source", v, sizeof(v))) { calibrate_reply(conn_id, NULL, NULL); return; }
    if (strcmp(v, "current_in") != 0) { send_error(conn_id, "only current_in can be calibrated on the pod: source must be current_in"); return; }
    adc_reading_t rd;
    int rc = adc_cal_measure_current_in(&rd);
    if (rc != 0) { send_error(conn_id, rc == -1 ? "route failed" : "adc read failed"); return; }
    const char *why = adc_cal_current_in_store(&rd);
    if (why) { send_error(conn_id, why); return; }
    cloud_client_request_caps_resend();   /* the ext fit in the capabilities changed */
    calibrate_reply(conn_id, &rd, NULL);
}

int cal_write_entry(void *ctx) {
    cal_write_args_t *a = ctx;
    calibrate_write(a->conn_id, a->json);
    return 0;
}
