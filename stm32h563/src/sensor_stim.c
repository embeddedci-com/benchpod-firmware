/* ============================================================================
 * sensor_stim.c — stimulus files (format.md sections 7 and 8): how params
 * change over a test, and which faults happen when.
 *
 * sd_stim_compile() (sensor_stim_cc.c, in the prog XIP image on the pod) checks the JSON and lays it out
 * flat in a program buffer (segments in pre-order, a repeat followed by its body).  The player is a
 * pure function of time: sd_stim_value(s, i, t) is signal i at t seconds, and
 * sd_stim_step() reports every signal's value plus the faults that switched
 * on or off since the previous step.  Noise is a function of (seed, sample
 * index), so a replay gives the same values.
 * ========================================================================== */
#include "sensor_def_int.h"
#include "sensor_stim_int.h"

#include <math.h>

/* ---- the faults (sd_fault_from_json and the compiler, sensor_stim_cc.c) ---- */
bool sd_stim_word_field(const sdj_t *j, uint32_t obj, const char *key, char *buf, size_t cap, uint32_t *at) {
    uint32_t v;
    size_t n;
    if (!sdj_find(j, obj, key, &v) || sdj_type(j, v) != '"' || !sdj_str(j, v, buf, cap, &n)) return false;
    if (at) *at = v;
    return true;
}

bool sd_stim_name_ok(const char *s, size_t n) {
    if (n == 0 || n > 32) return false;
    for (size_t i = 0; i < n; i++)
        if (!((s[i] >= 'a' && s[i] <= 'z') || (s[i] >= 'A' && s[i] <= 'Z') || (s[i] >= '0' && s[i] <= '9') || s[i] == '_')) return false;
    return true;
}

int sd_stim_parse_fault(const sdj_t *j, uint32_t obj, sd_fault_t *f, uint32_t *bad_off, const char **why) {
    static const char *const keys[] = { "type", "at_s", "duration_s", "sensor", "param", "value", "at", "mask", "rate_hz", NULL };
    memset(f, 0, sizeof(*f));
    f->duration_s = -1;
    f->at = -1;
    *bad_off = obj;
    if (sdj_type(j, obj) != '{') { *why = "a fault is an object"; return SD_E_SCHEMA; }
    uint32_t it = obj, k, v;
    while (sdj_obj_next(j, &it, &k, &v)) {
        bool ok = false;
        for (const char *const *a = keys; *a && !ok; a++) ok = sdj_key_is(j, k, *a);
        if (!ok) { *bad_off = k; *why = "unknown key"; return SD_E_SCHEMA; }
    }
    char t[16];
    uint32_t tv;
    if (!sd_stim_word_field(j, obj, "type", t, sizeof(t), &tv)) { *why = "missing 'type'"; return SD_E_SCHEMA; }
    for (int q = SD_FAULT_STUCK; q <= SD_FAULT_SHORT; q++) if (strcmp(sd_fault_name((sd_fault_type_t)q), t) == 0) f->type = (sd_fault_type_t)q;
    if (!f->type) { *bad_off = tv; *why = "unknown fault type"; return SD_E_SCHEMA; }
    struct { const char *key; double *dst; double lo, hi; bool *flag; } nums[] = {
        { "at_s", &f->at_s, 0, 1e12, NULL }, { "duration_s", &f->duration_s, 0, 1e12, NULL },
        { "value", &f->value, -1e12, 1e12, &f->has_value }, { "rate_hz", &f->rate_hz, 0, 1e6, NULL } };
    for (unsigned q = 0; q < sizeof(nums) / sizeof(nums[0]); q++) {
        if (!sdj_find(j, obj, nums[q].key, &v)) continue;
        double d;
        if (!sdj_num(j, v, &d) || !(d >= nums[q].lo && d <= nums[q].hi)) { *bad_off = v; *why = "number out of range"; return SD_E_SCHEMA; }
        *nums[q].dst = d;
        if (nums[q].flag) *nums[q].flag = true;
    }
    if (sdj_find(j, obj, "at", &v)) {
        double d;
        if (!sdj_num(j, v, &d) || d != floor(d) || d < 0 || d > 255) { *bad_off = v; *why = "at: a register 0..255"; return SD_E_SCHEMA; }
        f->at = (int16_t)d;
    }
    if (sdj_find(j, obj, "mask", &v)) {
        double d;
        if (!sdj_num(j, v, &d) || d != floor(d) || d < 1 || d > 255) { *bad_off = v; *why = "mask: 1..255"; return SD_E_SCHEMA; }
        f->mask = (uint8_t)d;
    }
    const char *const sk[2] = { "sensor", "param" };
    char *dst[2] = { f->sensor, f->param };
    for (int q = 0; q < 2; q++) {
        if (!sdj_find(j, obj, sk[q], &v)) continue;
        size_t n;
        if (sdj_type(j, v) != '"' || !sdj_str(j, v, dst[q], 33, &n) || !sd_stim_name_ok(dst[q], n)) { *bad_off = v; *why = "a name: letters, digits, _"; return SD_E_SCHEMA; }
    }
    *bad_off = obj;
    switch (f->type) {
    case SD_FAULT_OFFSET: case SD_FAULT_GAIN:
        if (!f->param[0] || !f->has_value) { *why = "offset and gain need 'param' and 'value'"; return SD_E_SCHEMA; }
        break;
    case SD_FAULT_CORRUPT:
        if (f->at < 0 || !f->mask) { *why = "corrupt needs 'at' and 'mask'"; return SD_E_SCHEMA; }
        break;
    case SD_FAULT_BUS_STUCK:
        if (f->duration_s < 0 || f->duration_s > 1) { *why = "bus_stuck lasts at most 1 s ('duration_s')"; return SD_E_SCHEMA; }
        break;
    case SD_FAULT_DROP:
        if (!f->has_value || f->value < 0 || f->value > 1) { *why = "drop needs 'value' 0..1"; return SD_E_SCHEMA; }
        break;
    case SD_FAULT_BAUD_ERROR:
        if (!f->has_value) { *why = "baud_error needs 'value' (percent)"; return SD_E_SCHEMA; }
        break;
    case SD_FAULT_GARBAGE:
        if (f->rate_hz <= 0) f->rate_hz = 100;
        break;
    default: break;
    }
    return SD_OK;
}

int sd_fault_from_json(const char *json, size_t len, sd_fault_t *out, sd_err_t *err) {
    sd_err_t dummy;
    if (!err) err = &dummy;
    memset(err, 0, sizeof(*err));
    err->expr_off = -1;
    if (!json || !out) { err->code = SD_E_ARG; return SD_E_ARG; }
    const char *why = "invalid";
    uint32_t off = 0;
    int rc = sdj_validate(json, len, &off, &why);
    if (!rc) {
        sdj_t j = { json, (uint32_t)len };
        rc = sd_stim_parse_fault(&j, sdj_ws(&j, 0), out, &off, &why);
        if (rc) sdj_path_at(&j, sdj_ws(&j, 0), off, err->path, sizeof(err->path));
    }
    if (rc) {
        err->code = rc;
        err->json_off = off;
        size_t l = strlen(why);
        if (l >= sizeof(err->msg)) l = sizeof(err->msg) - 1;
        memcpy(err->msg, why, l);
        err->msg[l] = '\0';
    }
    return rc;
}

