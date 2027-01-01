#ifndef LOG_KEEP_H
#define LOG_KEEP_H
/*
 * log_keep — the recent log, for the `log` command, kept across a crash's reset.
 *
 * bp_log.c copies every message it writes into a small ring in .noinit RAM (not flash: no wear).
 * Two rings: the live one, and the one from the boot that crashed. The crash paths in fault.c
 * seal the live ring just before the reset (a CRC over the ring; a ring never sealed fails the
 * check at the next boot and is dropped). After a crash the previous boot's lines are in the
 * console `status`, in `log` with "boot":"prev" and, the last few, in the `diag` field `crash_log`.
 * Every message starts with the uptime in seconds ("12.3 "), which the console does not print.
 * What users download: no secrets in a log line (test/check_log_secrets.py). See log_ring.h.
 * Task context only, like bp_log.h; the sealing calls also work from fault handlers.
 */
#include <stdbool.h>
#include <stddef.h>
#include "log_ring.h"

/* Once, early in boot (fault_boot_init): pick the rings. `crashed`: this boot follows a recorded
   crash or watchdog reset; otherwise the old crash log is dropped. */
void log_keep_boot(bool crashed);

/* Record one log message (as bp_log.c wrote it). Ignored before log_keep_boot and after sealing. */
void log_keep_add(const char *text, size_t n);

/* A crash path, right before NVIC_SystemReset: seal the live ring. No locks. */
void log_keep_seal(void);
/* The watchdog early warning: the reset is ~1 s away but may not come, so seal a copy and keep logging. */
void log_keep_seal_copy(void);

/* One page (log_ring_read) of this boot's log, or of the previous one's (prev; nothing without a crash).
   Task context. */
size_t log_keep_read(bool prev, uint32_t *from, uint32_t *end, char *out, size_t cap);

/* The previous boot's ring after a crash, or NULL. */
const log_ring_t *log_keep_prev(void);

#endif /* LOG_KEEP_H */
