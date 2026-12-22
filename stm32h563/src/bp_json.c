#include "bp_json.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>
#include <ctype.h>

/* ---- parser --------------------------------------------------------------- */

static const char *skip_ws(const char *p) {
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    return p;
}

/* Skip one complete JSON value starting at p (string, object/array, or scalar).
   Returns the byte just past it, or NULL if the value is malformed/unterminated. */
static const char *skip_value(const char *p) {
    if (*p == '"') {
        p++;
        while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; }
        return *p ? p + 1 : NULL;
    }
    if (*p == '{' || *p == '[') {
        int depth = 0;
        bool in_str = false, esc = false;
        for (; *p; p++) {
            if (esc) { esc = false; continue; }
            if (in_str) {
                if (*p == '\\') esc = true;
                else if (*p == '"') in_str = false;
                continue;
            }
            if (*p == '"') { in_str = true; continue; }
            if (*p == '{' || *p == '[') depth++;
            else if (*p == '}' || *p == ']') { depth--; if (depth == 0) return p + 1; }
        }
        return NULL;
    }
    while (*p && *p != ',' && *p != '}' && *p != ']') p++;
    return p;
}

/* Only the hardware worker dispatches commands. Other tasks (notably
   the cloud parser) never access its stack or its active scope. */
#ifdef STM32H563xx
#include "hw_worker.h"
static bp_json_scope_t *active;
#else
static _Thread_local bp_json_scope_t *active;
#endif

static const char *skip_member(const char *json, const char *p) {
    if (*p == '[') {
#ifdef STM32H563xx
        if (!hw_worker_is_current()) return skip_value(p);
#endif
        if (active && json == active->json && p == active->array) return active->end;
    }
    return skip_value(p);
}

/* Walk the OUTERMOST object one member at a time, skipping each value wholesale, so a key
   nested inside a member can never match.  Every getter below goes through here: the plain and
   the _top variants are the same strict lookup.

   History: the first parser was a strstr scan that returned the first "key": anywhere, nesting
   included.  That silently broke the cloud command channel.  The server sends
       {"command":{"cmd":"sensor_start","type":"bmp280",...},...,"type":"command.request"}
   and routing the frame with the scan read the command's OWN "type", matched no branch and
   dropped the frame (a 30 s timeout and a 504).  The same shadowing was open to any command
   whose value held a nested object, or whose text repeated a key.

   A key that appears twice in the object is refused: the function returns NULL for it (and
   *status is set to BP_JSON_DUP_KEY), because two parsers that pick different copies of one key
   disagree about what the command says.  No allocation, one pass, no recursion. */
static const char *find_key(const char *json, const char *key, int *status) {
    if (status) *status = BP_JSON_OK;
#ifdef STM32H563xx
    if (hw_worker_is_current())
#endif
    {
        const bp_json_scope_t *scope = active;
        if (scope && scope->json == json && scope->count) {
            const size_t len = strlen(key);
            for (size_t i = 0; i < scope->count; ++i)
                if (scope->fields[i].len == len && !memcmp(scope->fields[i].key, key, len))
                    return scope->fields[i].value;
            return NULL;
        }
    }
    const char *p = skip_ws(json);
    if (*p != '{') return NULL;
    p++;
    size_t klen = strlen(key);
    const char *hit = NULL;
    for (;;) {
        p = skip_ws(p);
        if (*p == ',') { p++; continue; }
        if (*p == '}' || *p == '\0') break;
        if (*p != '"') break;                       /* not a key position */
        const char *ks = ++p;                        /* first char inside the quotes */
        while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; }
        if (*p != '"') break;
        size_t found = (size_t)(p - ks);
        p = skip_ws(p + 1);
        if (*p != ':') break;
        p = skip_ws(p + 1);
        if (found == klen && strncmp(ks, key, klen) == 0) {
            if (hit) { if (status) *status = BP_JSON_DUP_KEY; return NULL; }
            hit = p;
        }
        p = skip_member(json, p);
        if (!p) break;
    }
    return hit;
}

/* Compare two raw key spans (no unescaping: a key written with an escape is a different key). */
static bool key_eq(const char *a, size_t al, const char *b, size_t bl) {
    return al == bl && memcmp(a, b, al) == 0;
}

static int check(const char *json, char *dup_key, size_t cap, bp_json_scope_t *scope) {
    if (dup_key && cap) dup_key[0] = '\0';
    const char *p = skip_ws(json);
    if (*p != '{') return BP_JSON_MALFORMED;
    p++;
    const char *ks[BP_JSON_MAX_KEYS];
    size_t kl[BP_JSON_MAX_KEYS];
    size_t n = 0;
    for (;;) {
        p = skip_ws(p);
        if (*p == ',') { p++; continue; }
        if (*p == '}') {
            if (scope && n <= BP_JSON_INDEX_KEYS) scope->count = n;
            return BP_JSON_OK;
        }
        if (*p != '"') return BP_JSON_MALFORMED;
        const char *k = ++p;
        while (*p && *p != '"') { if (*p == '\\' && p[1]) p++; p++; }
        if (*p != '"') return BP_JSON_MALFORMED;
        size_t len = (size_t)(p - k);
        p = skip_ws(p + 1);
        if (*p != ':') return BP_JSON_MALFORMED;
        p = skip_ws(p + 1);
        for (size_t i = 0; i < n; i++) {
            if (key_eq(ks[i], kl[i], k, len)) {
                if (dup_key && cap) {
                    size_t c = len < cap - 1 ? len : cap - 1;
                    memcpy(dup_key, k, c);
                    dup_key[c] = '\0';
                }
                return BP_JSON_DUP_KEY;
            }
        }
        if (scope && n < BP_JSON_INDEX_KEYS) {
            scope->fields[n].key = k;
            scope->fields[n].len = len;
            scope->fields[n].value = p;
        }
        if (n < BP_JSON_MAX_KEYS) { ks[n] = k; kl[n] = len; n++; }
        const char *start = p;
        p = skip_value(p);
        if (!p) return BP_JSON_MALFORMED;
        if (scope && !scope->array && *start == '[') {
            scope->array = start;
            scope->end = p;
        }
    }
}

int bp_json_check(const char *json, char *dup_key, size_t cap) {
    return check(json, dup_key, cap, NULL);
}

int bp_json_enter(bp_json_scope_t *scope, const char *json, char *dup_key, size_t cap) {
    *scope = (bp_json_scope_t){ .json = json, .previous = active };
    int rc = check(json, dup_key, cap, scope);
    if (rc != BP_JSON_OK) scope->array = NULL;
    active = scope;
    return rc;
}

void bp_json_leave(bp_json_scope_t *scope) {
    active = scope->previous;
}

/* Decode one backslash escape.  *pp points just past the backslash; on return it
   points past the escape sequence.  Unknown escapes yield the literal char. */
static char unescape(const char **pp) {
    const char *p = *pp;
    char c = *p++;
    char out;
    switch (c) {
        case 'n': out = '\n'; break;
        case 'r': out = '\r'; break;
        case 't': out = '\t'; break;
        case 'b': out = '\b'; break;
        case 'f': out = '\f'; break;
        case '"': out = '"';  break;
        case '\\': out = '\\'; break;
        case '/': out = '/';  break;
        case 'u':   /* \uXXXX: skip up to 4 hex digits, emit a placeholder */
            for (int k = 0; k < 4 && isxdigit((unsigned char)*p); k++) p++;
            out = '?';
            break;
        default: out = c; break;
    }
    *pp = p;
    return out;
}

static bool json_get_at2(const char *json, const char *key, char *out, size_t out_len,
                        bool *truncated) {
    if (truncated) *truncated = false;
    if (!out || out_len == 0) return false;
    out[0] = '\0';
    const char *p = find_key(json, key, NULL);
    if (!p) return false;

    size_t i = 0;
    if (*p == '"') {
        p++;
        while (*p && *p != '"' && i + 1 < out_len) {
            char c = *p++;
            if (c == '\\' && *p) c = unescape(&p);
            out[i++] = c;
        }
        out[i] = '\0';
        if (truncated) *truncated = (*p && *p != '"');   /* stopped short of the closing quote */
        return true;   /* a present (even empty) string counts as found */
    }

    while (*p && *p != ',' && *p != '}' && *p != ' ' && *p != '\t' &&
           *p != '\n' && *p != '\r' && i + 1 < out_len) {
        out[i++] = *p++;
    }
    out[i] = '\0';
    if (truncated) *truncated = (*p && *p != ',' && *p != '}' && *p != ' ' && *p != '\t' &&
                                 *p != '\n' && *p != '\r');
    return i > 0;
}

int bp_json_get_fit(const char *json, const char *key, char *out, size_t out_len) {
    bool trunc = false;
    if (!json_get_at2(json, key, out, out_len, &trunc)) return 0;
    return trunc ? -1 : 1;
}

bool bp_json_get(const char *json, const char *key, char *out, size_t out_len) {
    return json_get_at2(json, key, out, out_len, NULL);
}

bool bp_json_get_top(const char *json, const char *key, char *out, size_t out_len) {
    return json_get_at2(json, key, out, out_len, NULL);
}

int bp_hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool bp_json_flag(const char *json, const char *key) {
    char s[8] = {0};
    if (!bp_json_get(json, key, s, sizeof(s))) return false;
    return s[0] == '1' || s[0] == 't' || s[0] == 'T' || s[0] == 'y' || s[0] == 'Y';
}

static bool json_object_at(const char *json, const char *key, char *out, size_t cap) {
    if (!out || cap == 0) return false;
    out[0] = '\0';
    const char *p = find_key(json, key, NULL);
    if (!p || *p != '{') return false;

    int depth = 0;
    bool in_str = false, esc = false;
    size_t i = 0;
    for (; *p; p++) {
        if (i + 1 >= cap) return false;
        out[i++] = *p;
        if (esc) { esc = false; continue; }
        if (in_str) {
            if (*p == '\\') esc = true;
            else if (*p == '"') in_str = false;
            continue;
        }
        if (*p == '"') in_str = true;
        else if (*p == '{') depth++;
        else if (*p == '}') { depth--; if (depth == 0) { out[i] = '\0'; return true; } }
    }
    return false;
}

bool bp_json_object(const char *json, const char *key, char *out, size_t cap) {
    return json_object_at(json, key, out, cap);
}

bool bp_json_object_top(const char *json, const char *key, char *out, size_t cap) {
    return json_object_at(json, key, out, cap);
}

int bp_json_byte_array(const char *json, const char *key,
                       uint8_t *out, int cap, int *len) {
    *len = 0;
    const char *p = find_key(json, key, NULL);
    if (!p || *p != '[') return 0;
    p++;
    int n = 0;
    while (*p && *p != ']') {
        while (*p == ' ' || *p == ',') p++;
        if (*p == ']' || *p == '\0') break;
        if (n < cap) out[n] = (uint8_t)strtoul(p, NULL, 0);
        n++;
        while (*p && *p != ',' && *p != ']') p++;
    }
    *len = (n > cap) ? cap : n;
    return 1;
}

/* ---- emitter -------------------------------------------------------------- */

static void emit_bytes(bp_emit_t *e, const char *s, size_t n) {
    if (!e->ok) return;
    if (n + 1 > e->cap - e->len) {   /* +1 for the NUL */
        e->ok = false;
        return;
    }
    memcpy(e->buf + e->len, s, n);
    e->len += n;
    e->buf[e->len] = '\0';
}

void bp_emit_init(bp_emit_t *e, char *buf, size_t cap) {
    e->buf = buf;
    e->cap = cap;
    e->len = 0;
    e->ok  = (cap > 0);
    if (cap > 0) buf[0] = '\0';
}

void bp_emit(bp_emit_t *e, const char *fmt, ...) {
    if (!e->ok) return;
    size_t space = e->cap - e->len;   /* includes the NUL slot */
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(e->buf + e->len, space, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= space) {
        e->ok = false;
        e->buf[e->len] = '\0';   /* drop the partial write */
        return;
    }
    e->len += (size_t)n;
}

void bp_emit_raw(bp_emit_t *e, const char *s) {
    emit_bytes(e, s, strlen(s));
}

void bp_emit_jstr(bp_emit_t *e, const char *s) {
    emit_bytes(e, "\"", 1);
    for (; *s && e->ok; s++) {
        unsigned char c = (unsigned char)*s;
        switch (c) {
            case '"':  emit_bytes(e, "\\\"", 2); break;
            case '\\': emit_bytes(e, "\\\\", 2); break;
            case '\n': emit_bytes(e, "\\n", 2);  break;
            case '\r': emit_bytes(e, "\\r", 2);  break;
            case '\t': emit_bytes(e, "\\t", 2);  break;
            default:
                if (c < 0x20) {
                    char u[7];
                    int n = snprintf(u, sizeof(u), "\\u%04x", c);
                    if (n > 0) emit_bytes(e, u, (size_t)n);
                } else {
                    emit_bytes(e, (const char *)&c, 1);
                }
        }
    }
    emit_bytes(e, "\"", 1);
}

bool bp_json_scan_str(const char *buf, size_t n, const char *key, char *out, size_t cap) {
    if (!out || cap == 0) return false;
    out[0] = '\0';
    size_t kl = strlen(key);
    for (size_t i = 0; i + kl + 3 < n; i++) {
        if (buf[i] != '"' || memcmp(buf + i + 1, key, kl) != 0 || buf[i + 1 + kl] != '"') continue;
        size_t j = i + kl + 2;
        while (j < n && (buf[j] == ' ' || buf[j] == '\t')) j++;
        if (j >= n || buf[j] != ':') continue;
        j++;
        while (j < n && (buf[j] == ' ' || buf[j] == '\t')) j++;
        if (j >= n || buf[j] != '"') continue;
        j++;
        size_t o = 0;
        while (j < n && buf[j] != '"' && o + 1 < cap) out[o++] = buf[j++];
        if (j >= n || buf[j] != '"') { out[0] = '\0'; continue; }   /* cut short or too long */
        out[o] = '\0';
        return true;
    }
    return false;
}
