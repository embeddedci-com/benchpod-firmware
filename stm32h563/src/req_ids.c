/* ============================================================================
 * req_ids.c — request ids for safe resends (req_ids.h).
 * ========================================================================== */
#include "req_ids.h"
#include "bp_json.h"

#include <stdio.h>
#include <string.h>

enum { R_EMPTY = 0, R_RUNNING, R_DONE };
enum { OK_NO = 0, OK_YES, OK_UNKNOWN };

typedef struct {
    uint64_t h;        /* FNV-1a of the id; 0 = empty */
    uint32_t run_id;
    uint16_t code;     /* BP number of an error reply, 0 for none */
    uint8_t  state;
    uint8_t  ok : 2, seen : 1;
} req_ent_t;

static req_ent_t s_ent[REQ_IDS_N];
static uint8_t   s_next;

void req_ids_reset(void) { memset(s_ent, 0, sizeof(s_ent)); s_next = 0; }

static uint64_t hash(const char *p, size_t n) {
    uint64_t h = 14695981039346656037ull;
    while (n--) h = (h ^ (uint8_t)*p++) * 1099511628211ull;
    return (h | 1u) & ~(uint64_t)0 >> 1;   /* never 0 (empty) or UINT64_MAX (bad) */
}

/* The id's hash, 0 when the line has none, UINT64_MAX when it is not 1 to 64 characters. */
static uint64_t id_hash(const char *json) {
    char id[REQ_ID_MAX + 1u];
    const int f = bp_json_get_fit(json, "req_id", id, sizeof(id));
    if (f == 0) return 0;
    if (f < 0 || !id[0]) return UINT64_MAX;
    return hash(id, strlen(id));
}

static req_ent_t *find(uint64_t h) {
    for (unsigned i = 0; i < REQ_IDS_N; i++)
        if (s_ent[i].h == h) return &s_ent[i];
    return NULL;
}

bool req_ids_running_raw(const uint8_t *p, size_t n) {
    static const char k[] = "\"req_id\"";
    for (size_t i = 0; i + sizeof(k) - 1u < n; i++) {
        if (memcmp(p + i, k, sizeof(k) - 1u)) continue;
        size_t j = i + sizeof(k) - 1u;
        while (j < n && (p[j] == ' ' || p[j] == '\t')) j++;
        if (j >= n || p[j++] != ':') continue;
        while (j < n && (p[j] == ' ' || p[j] == '\t')) j++;
        const bool str = j < n && p[j] == '"';
        j += str;
        size_t e = j;
        while (e < n && e - j <= REQ_ID_MAX &&
               (str ? (p[e] != '"' && p[e] != '\\') : (p[e] >= '0' && p[e] <= '9'))) e++;
        if (e == j || e - j > REQ_ID_MAX || e >= n || (str && p[e] != '"')) return false;   /* escapes: not light */
        const req_ent_t *en = find(hash((const char *)p + j, e - j));
        return en && en->state == R_RUNNING;
    }
    return false;
}

int req_ids_begin(const char *json, bool record, int *slot, char *reply, size_t *len) {
    *slot = -1;
    const uint64_t h = id_hash(json);
    if (h == UINT64_MAX) return -1;
    if (!h || !record) return 0;
    const req_ent_t *e = find(h);
    if (e) {   /* running: during a sync sequence run (the hw worker serves it as light), so the run's id */
        const bool run = e->state == R_RUNNING;
        char code[20] = "";
        if (e->code) snprintf(code, sizeof(code), ",\"code\":\"BP%04u\"", (unsigned)e->code);
        static const char *const k_ok[] = { "false", "true", "null" };
        *len = (size_t)snprintf(reply, REQ_REPLY_MAX, "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"%s\",\"ok\":%s,\"run_id\":%lu%s}}\n",
                                run ? "running" : "done", k_ok[run ? OK_UNKNOWN : e->ok],
                                (unsigned long)(run ? seq_cmd_live_run() : e->run_id), code);
        return 2;
    }
    for (unsigned k = 0; k < REQ_IDS_N; k++) {   /* the oldest entry that is not running */
        const unsigned i = (s_next + k) % REQ_IDS_N;
        if (s_ent[i].state == R_RUNNING) continue;
        s_next = (uint8_t)((i + 1u) % REQ_IDS_N);
        s_ent[i] = (req_ent_t){ .h = h, .state = R_RUNNING, .ok = OK_UNKNOWN };
        *slot = (int)i;
        return 1;
    }
    return 0;   /* every entry running (cannot happen: one command runs at a time, plus light ones) */
}

/* The first digits after pat in buf[0..n), or -1. */
static long num_after(const uint8_t *buf, size_t n, const char *pat) {
    const size_t m = strlen(pat);
    for (size_t i = 0; i + m < n; i++) {
        if (memcmp(buf + i, pat, m)) continue;
        long v = 0;
        size_t k = i + m, d = 0;
        for (; k < n && d < 10u && buf[k] >= '0' && buf[k] <= '9'; k++, d++) v = v * 10 + (buf[k] - '0');
        return d ? v : -1;
    }
    return -1;
}

void req_ids_reply(int slot, const uint8_t *buf, size_t n) {
    if (slot < 0 || (unsigned)slot >= REQ_IDS_N) return;
    req_ent_t *e = &s_ent[slot];
    if (e->seen) return;
    e->seen = 1;
    static const char k_ok[] = "{\"status\":\"ok\"";
    e->ok = (n >= sizeof(k_ok) - 1u && !memcmp(buf, k_ok, sizeof(k_ok) - 1u)) ? OK_YES : OK_NO;
    long v = num_after(buf, n, "\"run_id\":");
    if (v > 0) e->run_id = (uint32_t)v;
    if (e->ok == OK_NO && (v = num_after(buf, n, "\"code\":\"BP")) > 0) e->code = (uint16_t)v;
}

void req_ids_end(int slot) {
    if (slot < 0 || (unsigned)slot >= REQ_IDS_N) return;
    s_ent[slot].state = R_DONE;
}
