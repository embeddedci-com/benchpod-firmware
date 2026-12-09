/* seq_pod_wire.c — runs from the W25Q, in the seqp image (xip_image.h): a wiring name from the pod's
 * default profile, for prepare (seq_hooks_t.wire_profile, installed by xip_seqp_mod.c). */
#include "seq_pod.h"
#include "wiring_store.h"
#include "bp_json.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static const char *find_in(const char *hay, size_t len, const char *needle)
{
    const size_t n = strlen(needle);
    for (size_t i = 0; i + n <= len; i++) if (memcmp(hay + i, needle, n) == 0) return hay + i;
    return NULL;
}

/* A signal (`signals[].name`, its `la`), else a role key of the profile ("uart_rx", "supply", ...). The value as
   text: "5", "LA5", "3v3". The run request's `wiring` map was asked first (seq_cmd.c). */
int seq_pod_wire(const char *name, char *out, size_t cap)
{
    const wiring_index_t *idx = wiring_store_index();
    const uint8_t *doc = wiring_store_doc();
    if (!idx || !doc || idx->def == WIRING_NO_DEFAULT || name[0] == '\0') return -1;
    const wiring_entry_t *w = &idx->e[idx->def];
    const char *js = (const char *)doc + w->off;
    char key[64];
    if (snprintf(key, sizeof(key), "\"name\":\"%s\"", name) >= (int)sizeof(key)) return -1;
    for (const char *hit = js; (hit = find_in(hit, (size_t)(js + w->len - hit), key)) != NULL; hit += 1) {
        const char *b = hit, *e = hit;
        while (b > js && *b != '{') b--;
        while (e < js + w->len && *e != '}') e++;
        char obj[160];
        const size_t n = (size_t)(e - b) + 1u;
        if (*b != '{' || e >= js + w->len || n >= sizeof(obj)) continue;
        memcpy(obj, b, n); obj[n] = '\0';
        if (bp_json_get(obj, "la", out, cap) && out[0]) return 0;
    }
    /* a role key of the profile: "name": value */
    if (snprintf(key, sizeof(key), "\"%s\":", name) >= (int)sizeof(key)) return -1;
    const char *p = find_in(js, w->len, key);
    if (!p) return -1;
    p += strlen(key);
    while (p < js + w->len && (*p == ' ' || *p == '\t')) p++;
    const bool quoted = *p == '"';
    if (quoted) p++;
    size_t o = 0;
    while (p < js + w->len && o + 1 < cap && (quoted ? *p != '"' : (*p != ',' && *p != '}' && *p != ' '))) out[o++] = *p++;
    out[o] = '\0';
    return o && strcmp(out, "null") ? 0 : -1;
}
