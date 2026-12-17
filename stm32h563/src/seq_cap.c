/* ============================================================================
 * seq_cap.c: the run's own capture (seq_cap.h): the option (the plan: seq_cap_plan.c; its JSON: seq_cap_json.c).
 * Platform-free; on the pod it is in the seqp image (prepare reads the run's options and resolves the wiring
 * names there), and the WASM planner and the host tests link it.
 * ========================================================================== */
#include "seq_cap.h"
#include "seq_prog.h"     /* seq_fmt_num */
#include "la_rate.h"
#include "psram_alloc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- the option ---- */

static const char *ws(const char *p) { while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++; return p; }

/* Past one JSON value (string, number, literal, object or array); NULL when malformed. */
static const char *skip_val(const char *p)
{
    p = ws(p);
    if (*p == '"') {
        for (p++; *p && *p != '"'; p++) if (*p == '\\' && p[1]) p++;
        return *p ? p + 1 : NULL;
    }
    if (*p == '{' || *p == '[') {
        int depth = 0;
        for (; *p; p++) {
            if (*p == '"') { p = skip_val(p); if (!p) return NULL; p--; continue; }
            if (*p == '{' || *p == '[') depth++;
            else if ((*p == '}' || *p == ']') && --depth == 0) return p + 1;
        }
        return NULL;
    }
    const char *s = p;
    while (*p && *p != ',' && *p != '}' && *p != ']' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') p++;
    return p > s ? p : NULL;
}

/* Every key of the object is one of `keys` (a typo would otherwise fall back to a default). The first other
   one into bad. */
static bool keys_ok(const char *json, const char *const *keys, char *bad, size_t cap)
{
    const char *p = ws(json);
    if (*p != '{') return false;
    p = ws(p + 1);
    while (*p == '"') {
        const char *k = ++p;
        while (*p && *p != '"') p++;
        if (!*p) return false;
        const size_t kn = (size_t)(p - k);
        bool known = false;
        for (const char *const *q = keys; *q; q++) if (strlen(*q) == kn && !memcmp(*q, k, kn)) known = true;
        if (!known) {   /* no %.*s: the WASM build's printf has none */
            const size_t n = kn < cap - 1u ? kn : cap - 1u;
            memcpy(bad, k, n);
            bad[n] = '\0';
            return false;
        }
        p = ws(p + 1);
        if (*p != ':' || !(p = skip_val(p + 1))) return false;
        p = ws(p);
        if (*p == ',') p = ws(p + 1);
    }
    return *p == '}';
}

/* A whole number 0..max from a JSON scalar; absent: dflt. -1 malformed. */
static int num_opt(const char *json, const char *key, uint32_t max, uint32_t dflt, uint32_t *out)
{
    char v[32];
    *out = dflt;
    if (!bp_json_get(json, key, v, sizeof(v)) || !strcmp(v, "null")) return 0;
    char *end;
    const double d = strtod(v, &end);
    if (end == v || *end || !(d >= 0.0) || d > (double)max) return -1;
    *out = (uint32_t)(d + 0.5);
    return 0;
}

static int perr(char *msg, size_t mcap, const char *m)
{
    snprintf(msg, mcap, "capture: %s", m);
    return -1;
}

int seq_cap_parse(const char *json, seq_cap_t *c, char names[][SEQ_CAP_NAME_MAX], unsigned *nnames, char *msg, size_t mcap)
{
    static const char *const keys[] = { "la", "rate_hz", "pre_us", "post_us", "adc", "power", 0 };
    static const char *const akeys[] = { "source", "rate_hz", 0 };
    static const char *const srcs[] = { "", "ext", "cal1", "cal2", "current_in", 0 };
    char bad[28] = "", m[96];
    memset(c, 0, sizeof(*c));
    *nnames = 0;
    if (!keys_ok(json, keys, bad, sizeof(bad))) {
        snprintf(m, sizeof(m), bad[0] ? "unknown member `%s` (use la, rate_hz, pre_us, post_us, adc, power)" : "must be a JSON object", bad);
        return perr(msg, mcap, m);
    }
    char rail[12];
    int present = bp_json_get_fit(json, "power", rail, sizeof(rail));
    if (present) {
        if (present > 0 && !strcmp(rail, "5v")) c->power = 1;
        else if (present > 0 && !strcmp(rail, "external")) c->power = 2;
        else return perr(msg, mcap, "power must be 5v or external");
    }
    /* la: [1, "LA2", "SDA"] */
    const char *p = strstr(json, "\"la\"");
    if (p) {
        p = ws(p + 4);
        if (*p == ':') p = ws(p + 1);
        if (*p == '[') {
            for (p = ws(p + 1); *p && *p != ']';) {
                char t[40];
                size_t n = 0;
                if (*p == '"') { for (p++; *p && *p != '"' && n + 1 < sizeof(t); ) t[n++] = *p++; if (*p != '"') return perr(msg, mcap, "la: a bad channel name"); p++; }
                else while (*p && *p != ',' && *p != ']' && *p != ' ' && n + 1 < sizeof(t)) t[n++] = *p++;
                t[n] = '\0';
                const char *d = t + ((t[0] == 'L' || t[0] == 'l') && (t[1] == 'A' || t[1] == 'a') ? 2 : 0);
                char *end;
                const long la = strtol(d, &end, 10);
                if (n && end != d && !*end && la >= 1 && la <= 14) c->la_mask |= (uint16_t)(1u << (la - 1));
                else if (n && end == d && *nnames < 14u && n < SEQ_CAP_NAME_MAX) memcpy(names[(*nnames)++], t, n + 1u);
                else {
                    snprintf(m, sizeof(m), "la: `%.24s` is not an LA channel 1..14 or a wiring name", t);
                    return perr(msg, mcap, m);
                }
                p = ws(p);
                if (*p == ',') p = ws(p + 1);
            }
            if (*p != ']') return perr(msg, mcap, "la must be a list of channels, like [1, 2, \"LA6\"]");
        } else if (strncmp(p, "null", 4)) return perr(msg, mcap, "la must be a list of channels, like [1, 2, \"LA6\"]");
    }
    if (num_opt(json, "rate_hz", 1000000000u, 0, &c->la_req_hz) || (c->la_req_hz && c->la_req_hz < 367u))
        return perr(msg, mcap, "rate_hz must be the LA sample rate in Hz, 367 to 12000000");
    if (num_opt(json, "pre_us", SEQ_CAP_MAX_PRE_US, 100u, &c->pre_req_us)) return perr(msg, mcap, "pre_us must be 0 to 1000000");
    if (num_opt(json, "post_us", SEQ_CAP_MAX_POST_US, 1000u, &c->post_us)) return perr(msg, mcap, "post_us must be 0 to 10000000");
    /* adc: {"source": "ext", "rate_hz": 400000}, "ext" or true */
    char obj[96], v[24];
    if (bp_json_object(json, "adc", obj, sizeof(obj))) {
        if (!keys_ok(obj, akeys, bad, sizeof(bad))) { snprintf(m, sizeof(m), "adc: unknown member `%s` (use source, rate_hz)", bad); return perr(msg, mcap, m); }
        c->adc_on = 1;
        if (bp_json_get(obj, "source", v, sizeof(v)) && strcmp(v, "null")) {
            for (unsigned i = 1; srcs[i]; i++) if (!strcmp(v, srcs[i])) c->adc_src = (uint8_t)i;
            if (!c->adc_src) return perr(msg, mcap, "adc source must be ext, cal1, cal2 or current_in");
        }
        if (num_opt(obj, "rate_hz", 1000000000u, 0, &c->adc_req_hz) || (c->adc_req_hz && c->adc_req_hz < 367u))
            return perr(msg, mcap, "adc rate_hz must be 367 to 444444 (400000 before v75)");
    } else if (bp_json_get(json, "adc", v, sizeof(v)) && strcmp(v, "null") && strcmp(v, "false")) {
        c->adc_on = 1;
        if (strcmp(v, "true")) {
            for (unsigned i = 1; srcs[i]; i++) if (!strcmp(v, srcs[i])) c->adc_src = (uint8_t)i;
            if (!c->adc_src) return perr(msg, mcap, "adc must be an object, true, or a source: ext, cal1, cal2 or current_in");
        }
    }
    if (!c->la_mask && !*nnames && !c->adc_on) return perr(msg, mcap, "name the LA channels (la) or the ADC (adc) to capture");
    c->auto_rate = (c->la_mask || *nnames) && !c->la_req_hz;
    c->state = SEQ_CAPS_PLANNED;
    return 0;
}
