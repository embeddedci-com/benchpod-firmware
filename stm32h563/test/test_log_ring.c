/* Host unit test for the log ring that survives a reset (log_ring.c): wrap-around, the CRC seal,
   the boot-time choice between the two rings, the tail and line walk. */
#include "log_ring.h"

#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

static void add(log_ring_t *r, const char *s) { log_ring_append(r, s, strlen(s)); }

static void joined(const log_ring_t *r, char *out, size_t cap)
{
    const char *p1, *p2; size_t n1, n2;
    log_ring_view(r, &p1, &n1, &p2, &n2);
    snprintf(out, cap, "%.*s%.*s", (int)n1, p1, (int)n2, p2);
}

static void test_basic_and_wrap(void)
{
    static log_ring_t r;
    char out[2 * LOG_RING_BYTES];
    log_ring_clear(&r);
    add(&r, "one\ntwo\n");
    joined(&r, out, sizeof(out));
    CHECK(strcmp(out, "one\ntwo\n") == 0);
    /* Fill past the end: the oldest line is cut, the rest is whole and in order. */
    log_ring_clear(&r);
    char line[40];
    for (int i = 0; i < 100; i++) { snprintf(line, sizeof(line), "line %03d\n", i); add(&r, line); }
    joined(&r, out, sizeof(out));
    CHECK(strlen(out) < LOG_RING_BYTES);
    CHECK(strstr(out, "line 099\n") != NULL);
    CHECK(strncmp(out, "line ", 5) == 0);                    /* starts on a whole line */
    CHECK(strcmp(out + strlen(out) - 9, "line 099\n") == 0);   /* ends with the newest */
    int prev = -1, ok = 1;
    for (const char *p = out; *p; p = strchr(p, '\n') + 1) {
        int n; if (sscanf(p, "line %d", &n) != 1 || (prev >= 0 && n != prev + 1)) ok = 0;
        prev = n;
    }
    CHECK(ok);
    /* One message longer than the ring keeps its end. */
    log_ring_clear(&r);
    char big[LOG_RING_BYTES + 500]; memset(big, 'x', sizeof(big)); big[sizeof(big) - 1] = '\n';
    log_ring_append(&r, big, sizeof(big));
    CHECK(r.total == LOG_RING_BYTES && r.head < LOG_RING_BYTES);
}

static void test_seal(void)
{
    static log_ring_t r;
    log_ring_clear(&r);
    add(&r, "before the crash\n");
    CHECK(!log_ring_valid(&r));                  /* never sealed */
    log_ring_commit(&r, 7);
    CHECK(log_ring_valid(&r) && r.seq == 7);
    r.buf[3] ^= 0x01;                            /* a flipped bit */
    CHECK(!log_ring_valid(&r));
    r.buf[3] ^= 0x01;
    CHECK(log_ring_valid(&r));
    add(&r, "late line\n");                      /* appended after the seal */
    CHECK(!log_ring_valid(&r));
    log_ring_commit(&r, 8);
    r.head = LOG_RING_BYTES + 5;                 /* a corrupt head is refused, even with a fresh CRC */
    log_ring_commit(&r, 9);
    CHECK(!log_ring_valid(&r));
    /* Random RAM (what power-on leaves) is not valid. */
    static log_ring_t junk;
    memset(&junk, 0xA5, sizeof(junk));
    CHECK(!log_ring_valid(&junk));
}

static void test_pick(void)
{
    static log_ring_t pool[2];
    int live, prev;
    memset(pool, 0x5A, sizeof(pool));
    CHECK(log_ring_pick(pool, &live, &prev) == 1u && prev == -1 && live == 0);
    log_ring_clear(&pool[0]); log_ring_clear(&pool[1]);
    add(&pool[1], "crash A\n"); log_ring_commit(&pool[1], 4);
    CHECK(log_ring_pick(pool, &live, &prev) == 5u && prev == 1 && live == 0);
    /* The next crash sealed the other ring: the newest is previous, the older is reused. */
    add(&pool[0], "crash B\n"); log_ring_commit(&pool[0], 5);
    CHECK(log_ring_pick(pool, &live, &prev) == 6u && prev == 0 && live == 1);
    /* Sequence wrap. */
    log_ring_clear(&pool[0]); add(&pool[0], "x\n"); log_ring_commit(&pool[0], 0xFFFFFFFFu);
    log_ring_clear(&pool[1]); add(&pool[1], "y\n"); log_ring_commit(&pool[1], 0u);
    CHECK(log_ring_pick(pool, &live, &prev) == 1u && prev == 1 && live == 0);
}

static void test_tail_and_lines(void)
{
    static log_ring_t r;
    char out[64];
    log_ring_clear(&r);
    add(&r, "alpha\nbravo\ncharlie\n");
    CHECK(log_ring_tail(&r, out, sizeof(out)) == 20 && strcmp(out, "alpha\nbravo\ncharlie\n") == 0);
    /* A small buffer takes whole lines from the end. */
    CHECK(log_ring_tail(&r, out, 14) > 0 && strcmp(out, "charlie\n") == 0);
    CHECK(log_ring_tail(&r, out, 5) == 0 && out[0] == '\0');   /* not even one line fits */
    log_ring_clear(&r);
    CHECK(log_ring_tail(&r, out, sizeof(out)) == 0);
}

static void count_line(const char *line, void *ctx)
{
    char *acc = ctx;
    strcat(acc, line); strcat(acc, "|");
}

static void test_each_line(void)
{
    static log_ring_t r;
    char acc[LOG_RING_BYTES * 2] = "";
    log_ring_clear(&r);
    add(&r, "a\r\nb\n\nlast no newline");
    log_ring_each_line(&r, count_line, acc);
    CHECK(strcmp(acc, "a|b||last no newline|") == 0);
    /* A long line is cut to the line buffer, not split. */
    log_ring_clear(&r);
    char big[400]; memset(big, 'z', sizeof(big) - 1); big[sizeof(big) - 1] = '\0';
    add(&r, big); add(&r, "\nend\n");
    acc[0] = '\0';
    log_ring_each_line(&r, count_line, acc);
    CHECK(strlen(acc) == (LOG_RING_LINE - 1) + 1 + 3 + 1);
}

/* Pages by position, as the `log` command reads them. */
static void test_read_pages(void)
{
    static log_ring_t r;
    char out[64];
    log_ring_clear(&r);
    uint32_t from = 0;
    CHECK(log_ring_read(&r, 0, &from, out, sizeof(out)) == 0 && out[0] == '\0' && from == 0);
    add(&r, "alpha\nbravo\n");
    CHECK(log_ring_read(&r, 12, &from, out, 9) == 8 && strcmp(out, "alpha\nbr") == 0 && from == 0);
    from = 8;
    CHECK(log_ring_read(&r, 12, &from, out, 9) == 4 && strcmp(out, "avo\n") == 0 && from == 8);
    from = 12;                                     /* read to the end: nothing new */
    CHECK(log_ring_read(&r, 12, &from, out, 9) == 0 && from == 12);
    from = 500;                                    /* past the end (the pod restarted): from the start */
    CHECK(log_ring_read(&r, 12, &from, out, sizeof(out)) == 12 && from == 0);

    /* Wrapped: every page joined is the kept text, whatever the page size. */
    log_ring_clear(&r);
    uint32_t end = 0;
    for (int i = 0; i < 600; i++) {
        char l[32]; int n = snprintf(l, sizeof(l), "line %d \xe2\x80\x94 x\n", i);
        log_ring_append(&r, l, (size_t)n); end += (uint32_t)n;
    }
    const char *p1, *p2; size_t n1, n2;
    size_t len = log_ring_view(&r, &p1, &n1, &p2, &n2);
    static char want[LOG_RING_BYTES + 1], got[LOG_RING_BYTES + 1];
    memcpy(want, p1, n1); memcpy(want + n1, p2, n2); want[len] = '\0';
    for (size_t cap = 4; cap <= sizeof(out); cap++) {
        got[0] = '\0'; from = 0;
        int pages = 0;
        for (uint32_t at = 0;;) {
            from = at;
            size_t n = log_ring_read(&r, end, &from, out, cap);
            if (!n) break;
            CHECK(((unsigned char)out[0] & 0xC0u) != 0x80u);   /* no page starts inside a character */
            if (++pages > 4000) break;
            strcat(got, out);
            at = from + (uint32_t)n;
        }
        CHECK(from == end && strcmp(got, want) == 0);
    }
    /* A wrapped position (2^32 bytes logged) still pages. */
    from = 0u - 4u;
    CHECK(log_ring_read(&r, 2, &from, out, sizeof(out)) == 6 && from == 0u - 4u);

    log_ring_clear(&r);                            /* control characters: one byte each, no JSON \u00XX */
    add(&r, "a\x01\x1b\r\tb\n"); from = 0;
    CHECK(log_ring_read(&r, 7, &from, out, sizeof(out)) == 7 && strcmp(out, "a...\tb\n") == 0);
}

int main(void)
{
    test_basic_and_wrap();
    test_seal();
    test_pick();
    test_tail_and_lines();
    test_each_line();
    test_read_pages();
    printf(fails ? "test_log_ring: %d FAILED\n" : "test_log_ring: all passed\n", fails);
    return fails ? 1 : 0;
}
