#ifndef LOG_RING_H
#define LOG_RING_H
/*
 * log_ring — the pure part of the log that survives a reset (host-tested, test_log_ring.c).
 *
 * A slot is a small byte ring of recent log text. log_keep.c keeps two of them in .noinit RAM:
 * one the live log goes to, one holding the log of the boot that crashed. A slot is "committed"
 * (magic + CRC over the whole struct) by the crash paths just before the reset, so a slot that
 * never reached a crash path (power-on RAM, a clean reboot, a torn write) fails the check and
 * is discarded. Append is not locked here: the caller serializes it.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LOG_RING_BYTES   3072u
#define LOG_RING_MAGIC   0x10647A11u   /* "committed" */

typedef struct {
    uint32_t magic;               /* LOG_RING_MAGIC once committed, anything else = not valid */
    uint32_t crc;                 /* CRC-32 of every field below, set by log_ring_commit */
    uint32_t seq;                 /* which crash this slot belongs to (newest = largest) */
    uint32_t head;                /* next write position, 0..LOG_RING_BYTES-1 */
    uint32_t total;               /* bytes written (saturates at LOG_RING_BYTES: the ring is full) */
    char     buf[LOG_RING_BYTES];
} log_ring_t;

void log_ring_clear(log_ring_t *r);
void log_ring_append(log_ring_t *r, const char *text, size_t n);
/* Seal the slot (seq = the crash's number). Safe from a fault handler: no locks, no allocation. */
void log_ring_commit(log_ring_t *r, uint32_t seq);
bool log_ring_valid(const log_ring_t *r);

/* The text in order, oldest first, as up to two pieces of the buffer. When the ring has wrapped
   the oldest line is cut, so the first piece starts after its first newline. Returns the total
   length (0: empty). */
size_t log_ring_view(const log_ring_t *r, const char **p1, size_t *n1, const char **p2, size_t *n2);

/* Copy the last lines that fit in `cap` bytes (a whole line at a time, newlines kept, NUL added)
   into out. Returns the length. */
size_t log_ring_tail(const log_ring_t *r, char *out, size_t cap);

/* One page of the text for a reader that follows the log by position. `end` is the position after
   the newest byte (bytes logged so far), so the oldest kept byte is at `end` minus the text's length.
   Reads from *from, moved to the oldest byte when that is gone (or *from is past the end), at most
   `cap` - 1 bytes, never ending inside a UTF-8 character unless the log does. Control characters but
   tab and newline become '.', so JSON at most doubles the length. NUL added. Returns the length. */
size_t log_ring_read(const log_ring_t *r, uint32_t end, uint32_t *from, char *out, size_t cap);

/* Call cb for each line of the text in order (newline and CR dropped; a line over LOG_RING_LINE - 1
   bytes is cut). The one line buffer is on the caller's stack. */
#define LOG_RING_LINE 160u
void log_ring_each_line(const log_ring_t *r, void (*cb)(const char *line, void *ctx), void *ctx);

/* Boot-time choice between the two slots after a reset: *prev = the committed slot of the newest
   crash, or -1; *live = the other slot, which the caller clears and logs into. A slot that is
   not valid is the live one; with both valid the older goes. Returns the next crash seq. */
uint32_t log_ring_pick(const log_ring_t pool[2], int *live, int *prev);

#endif /* LOG_RING_H */
