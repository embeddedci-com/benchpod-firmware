#include "j1_profile.h"
#include "wiring_doc.h"
#include <string.h>

typedef struct { const uint8_t *p, *end; } span_t;

static void ws(span_t *s) {
    while (s->p < s->end && strchr(" \t\r\n", *s->p)) s->p++;
}

static bool take(span_t *s, const char *token) {
    ws(s);
    size_t n = strlen(token);
    if ((size_t)(s->end - s->p) < n || memcmp(s->p, token, n)) return false;
    s->p += n;
    return true;
}

static bool flag(span_t *s, bool *on) {
    *on = take(s, "true");
    return *on || take(s, "false");
}

/* Digital v4 and newer default to pull-up on all 14 channels. */
static bool pulls(span_t *s, j1_profile_t *out) {
    if (take(s, "null")) return true;
    bool map = take(s, "{");
    if (!map && !take(s, "[")) return false;
    const char *close = map ? "}" : "]";
    if (take(s, close)) return true;
    do {
        if (map && !take(s, "\"")) return false;
        if (!map) ws(s);
        unsigned pin = 0;
        if (s->p == s->end || *s->p == '0') return false;
        while (s->p < s->end && *s->p >= '0' && *s->p <= '9') {
            pin = pin * 10 + *s->p++ - '0';
            if (pin > 14) return false;
        }
        if (!pin) return false;
        bool down = false;
        if (map) {
            if (s->p == s->end || *s->p++ != '"' || !take(s, ":")) return false;
            down = take(s, "\"down\"");
            if (!down && !take(s, "\"up\"")) return false;
        }
        uint16_t bit = 1u << (pin - 1);
        if ((out->up | out->down) & bit) return false;
        if (down) out->down |= bit;
        else out->up |= bit;
    } while (take(s, ","));
    return take(s, close);
}

/* Skip a host-only setting. The document validator has already checked
   balanced delimiters, strings and escapes. */
static bool skip(span_t *s) {
    ws(s);
    const uint8_t *start = s->p;
    unsigned depth = 0;
    bool quoted = false;
    while (s->p < s->end) {
        uint8_t c = *s->p;
        if (quoted && c == '\\') { s->p += 2; continue; }
        if (c == '"') quoted = !quoted;
        else if (!quoted) {
            if (!depth && (c == ',' || c == '}')) break;
            if (c == '[' || c == '{') depth++;
            if (c == ']' || c == '}') depth--;
        }
        s->p++;
    }
    return s->p != start;
}

bool j1_profile_parse(const uint8_t *data, size_t len, j1_profile_t *out) {
    *out = (j1_profile_t){0};
    if (!data || !len || len > WIRING_PROFILE_MAX || !wiring_doc_json_object_ok(data,len)) return false;
    span_t s = {data, data+len};
    j1_profile_t p = {0};
    unsigned seen = 0;
    static const char *const keys[] = {"la_mv", "j1_3v3", "j1_1v8", "can_enabled", "pulls", "vref"};
    if (!take(&s,"{")) return false;
    if (take(&s,"}")) return true;
    do {
        if (!take(&s,"\"")) return false;
        const uint8_t *key = s.p;
        while (s.p < s.end && *s.p != '"') {
            if (*s.p++ == '\\') return false;
        }
        size_t n = s.p - key;
        if (!take(&s,"\"") || !take(&s,":")) return false;
        unsigned i = 0;
        for (; i < sizeof(keys)/sizeof(*keys); i++)
            if (strlen(keys[i]) == n && !memcmp(key, keys[i], n)) break;
        if (i == sizeof(keys)/sizeof(*keys)) {
            if (!skip(&s)) return false;
            continue;
        }
        if (seen & (1u << i)) return false;
        seen |= 1u << i;
        switch (i) {
        case 0:
            if (take(&s,"1800")) p.mv = 1800;
            else if (take(&s,"3300")) p.mv = 3300;
            else if (take(&s,"5000")) p.mv = 5000;
            else if (!take(&s,"null") && !take(&s,"0")) return false;
            break;
        case 1: if (!flag(&s,&p.aux_3v3)) return false; break;
        case 2: if (!flag(&s,&p.aux_1v8)) return false; break;
        case 3: if (!flag(&s,&p.can)) return false; break;
        case 4: if (!pulls(&s,&p)) return false; break;
        case 5: if (!take(&s,"\"pod\"") && !take(&s,"null")) return false; break;
        }
    } while (take(&s,","));
    if (!take(&s,"}") || (!p.mv && (p.up || p.down))) return false;
    *out = p;
    return true;
}
