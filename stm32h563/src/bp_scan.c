/*
 * bp_scan.c - see bp_scan.h.
 */
#include "bp_scan.h"

const char *bp_scan_dotted(const char *s, unsigned n, unsigned *out)
{
    if (!s) return NULL;
    for (unsigned i = 0; i < n; i++) {
        if (i && *s++ != '.') return NULL;
        if (*s < '0' || *s > '9') return NULL;
        unsigned v = 0;
        for (; *s >= '0' && *s <= '9'; s++) {
            v = v * 10u + (unsigned)(*s - '0');
            if (v > 255u) return NULL;
        }
        out[i] = v;
    }
    return s;
}

static int is_space(char c) { return c == ' ' || (c >= '\t' && c <= '\r'); }

const char *bp_scan_word(const char *s, char *out, size_t cap)
{
    size_t n = 0;
    while (is_space(*s)) s++;
    for (; *s && !is_space(*s); s++)
        if (n + 1u < cap) out[n++] = *s;
    if (cap) out[n] = '\0';
    return s;
}
