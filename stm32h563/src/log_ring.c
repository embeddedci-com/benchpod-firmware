/*
 * log_ring.c — see log_ring.h.
 */
#include "log_ring.h"

#include <string.h>

static uint32_t crc32_bytes(uint32_t crc, const void *data, size_t n)
{
    static const uint32_t t[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu };
    const uint8_t *p = data;
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ t[crc & 15u];
        crc = (crc >> 4) ^ t[crc & 15u];
    }
    return ~crc;
}

/* Over seq, head, total and the text: everything but magic and the crc itself. */
static uint32_t slot_crc(const log_ring_t *r)
{
    return crc32_bytes(0, &r->seq, sizeof(*r) - offsetof(log_ring_t, seq));
}

void log_ring_clear(log_ring_t *r) { memset(r, 0, sizeof(*r)); }

void log_ring_append(log_ring_t *r, const char *text, size_t n)
{
    if (r->head >= LOG_RING_BYTES) r->head = 0;   /* a corrupt head must not index outside */
    if (n > LOG_RING_BYTES) { text += n - LOG_RING_BYTES; n = LOG_RING_BYTES; }
    for (size_t i = 0; i < n; i++) {
        r->buf[r->head] = text[i];
        r->head = (r->head + 1u) % LOG_RING_BYTES;
    }
    r->total = (r->total + n > LOG_RING_BYTES) ? LOG_RING_BYTES : (uint32_t)(r->total + n);
}

void log_ring_commit(log_ring_t *r, uint32_t seq)
{
    r->seq = seq;
    r->crc = slot_crc(r);
    r->magic = LOG_RING_MAGIC;
}

bool log_ring_valid(const log_ring_t *r)
{
    return r->magic == LOG_RING_MAGIC && r->head < LOG_RING_BYTES && r->total <= LOG_RING_BYTES &&
           r->crc == slot_crc(r);
}

size_t log_ring_view(const log_ring_t *r, const char **p1, size_t *n1, const char **p2, size_t *n2)
{
    *p1 = *p2 = r->buf; *n1 = *n2 = 0;
    if (r->total == 0 || r->head >= LOG_RING_BYTES) return 0;
    if (r->total < LOG_RING_BYTES) {          /* never wrapped: 0..head */
        *p1 = r->buf; *n1 = r->head;
        return r->head;
    }
    *p1 = r->buf + r->head; *n1 = LOG_RING_BYTES - r->head;   /* oldest .. end of buffer */
    *p2 = r->buf;           *n2 = r->head;                    /* start .. newest */
    /* The oldest line is partly overwritten: start after its newline. */
    size_t skip = 0;
    while (skip < *n1 && (*p1)[skip] != '\n') skip++;
    if (skip < *n1) {
        skip++;
    } else {                                   /* no newline in piece 1: look in piece 2 */
        size_t s2 = 0;
        while (s2 < *n2 && (*p2)[s2] != '\n') s2++;
        *n1 = 0;
        if (s2 < *n2) { s2++; *p2 += s2; *n2 -= s2; }
        return *n2;
    }
    *p1 += skip; *n1 -= skip;
    return *n1 + *n2;
}

size_t log_ring_tail(const log_ring_t *r, char *out, size_t cap)
{
    if (cap == 0) return 0;
    out[0] = '\0';
    const char *p1, *p2; size_t n1, n2;
    size_t len = log_ring_view(r, &p1, &n1, &p2, &n2);
    if (len == 0) return 0;
    size_t want = len < cap - 1u ? len : cap - 1u;
    size_t from = len - want;                 /* index into the joined text */
    /* Start on a line boundary: if we cut into a line, skip to its end. */
    if (from > 0) {
        for (;; from++) {
            if (from >= len) { out[0] = '\0'; return 0; }
            char c = from < n1 ? p1[from] : p2[from - n1];
            if (c == '\n') { from++; break; }
        }
    }
    size_t o = 0;
    for (size_t i = from; i < len; i++) out[o++] = i < n1 ? p1[i] : p2[i - n1];
    out[o] = '\0';
    return o;
}

size_t log_ring_read(const log_ring_t *r, uint32_t end, uint32_t *from, char *out, size_t cap)
{
    const char *p1, *p2; size_t n1, n2;
    uint32_t len = (uint32_t)log_ring_view(r, &p1, &n1, &p2, &n2);
    uint32_t left = end - *from;              /* modulo 2^32: the position may wrap */
    if (left > len) { left = len; *from = end - len; }
    size_t n = left < cap - 1u ? left : cap - 1u;
    size_t at = len - left;
    for (size_t i = 0; i < n; i++, at++) {
        char c = at < n1 ? p1[at] : p2[at - n1];
        out[i] = ((unsigned char)c < 0x20 && c != '\n' && c != '\t') ? '.' : c;
    }
    if (n < left) {                           /* cut: give a split character back to the next page */
        char c = at < n1 ? p1[at] : p2[at - n1];
        if (((unsigned char)c & 0xC0u) == 0x80u) {
            size_t b = n;
            while (b > 0 && ((unsigned char)out[b - 1u] & 0xC0u) == 0x80u) b--;
            if (b > 1u) n = b - 1u;
        }
    }
    out[n] = '\0';
    return n;
}

uint32_t log_ring_pick(const log_ring_t pool[2], int *live, int *prev)
{
    bool v0 = log_ring_valid(&pool[0]), v1 = log_ring_valid(&pool[1]);
    if (v0 && v1) {
        int newest = (int32_t)(pool[0].seq - pool[1].seq) >= 0 ? 0 : 1;
        *prev = newest; *live = 1 - newest;
        return pool[newest].seq + 1u;
    }
    if (v0 || v1) {
        *prev = v0 ? 0 : 1; *live = 1 - *prev;
        return pool[*prev].seq + 1u;
    }
    *prev = -1; *live = 0;
    return 1u;
}

void log_ring_each_line(const log_ring_t *r, void (*cb)(const char *line, void *ctx), void *ctx)
{
    const char *p1, *p2; size_t n1, n2;
    size_t len = log_ring_view(r, &p1, &n1, &p2, &n2);
    char line[LOG_RING_LINE];
    size_t o = 0;
    for (size_t i = 0; i < len; i++) {
        char c = i < n1 ? p1[i] : p2[i - n1];
        if (c == '\n') { line[o] = '\0'; cb(line, ctx); o = 0; continue; }
        if (c == '\r') continue;
        if (o < sizeof(line) - 1u) line[o++] = c;   /* a longer line is cut, not split */
    }
    if (o) { line[o] = '\0'; cb(line, ctx); }
}
