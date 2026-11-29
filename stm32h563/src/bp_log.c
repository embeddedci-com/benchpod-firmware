/*
 * bp_log.c — see bp_log.h.
 */
#include "bp_log.h"

#include <stdio.h>
#include <string.h>

#include "console_io.h"
#include "log_keep.h"

/* FreeRTOS heap_4 (declared here so this file also builds in the host tests). */
void *pvPortMalloc(size_t size);
void  vPortFree(void *p);
uint32_t HAL_GetTick(void);

/* log_keep.c keeps the text across a reset; the host tests link without it. */
__attribute__((weak)) void log_keep_add(const char *text, size_t n) { (void)text; (void)n; }

/* boot_guard.c has the real one; the host tests link without it. */
__attribute__((weak)) bool boot_hw_ready(void) { return false; }

bp_log_level_t log_boot_level(void) { return boot_hw_ready() ? BP_LOG_DEBUG : BP_LOG_INFO; }

/* One finished message: to the console, and (log lines, not command replies) into the ring that
   survives a reset. */
static void emit(const char *text, size_t n, bool keep) {
    console_io_write_text(text, n);
    if (keep) log_keep_add(text, n);
}

/* Format and write one message, ungated. */
static int write_v(const char *fmt, va_list ap, bool keep) {
    char buf[LOG_STACK_BUF];
    va_list ap2;
    va_copy(ap2, ap);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n < 0) { va_end(ap2); return n; }
    if ((size_t)n < sizeof(buf)) {
        emit(buf, (size_t)n, keep);
        va_end(ap2);
        return n;
    }
    /* Longer than the stack buffer: format it again on the heap rather than cut a status dump. */
    char *big = pvPortMalloc((size_t)n + 1u);
    if (big) {
        vsnprintf(big, (size_t)n + 1u, fmt, ap2);
        emit(big, (size_t)n, keep);
        vPortFree(big);
    } else {
        size_t cut = sizeof(buf) - sizeof(LOG_CUT_MARK);
        memcpy(buf + cut, LOG_CUT_MARK, sizeof(LOG_CUT_MARK));   /* with its NUL */
        emit(buf, cut + sizeof(LOG_CUT_MARK) - 1u, keep);
    }
    va_end(ap2);
    return n;
}

int log_vprintf(const char *fmt, va_list ap) {
    if (!log_on(BP_LOG_INFO)) return 0;
    return write_v(fmt, ap, true);
}

int log_printf(const char *fmt, ...) {
    if (!log_on(BP_LOG_INFO)) return 0;
    va_list ap;
    va_start(ap, fmt);
    int n = write_v(fmt, ap, true);
    va_end(ap);
    return n;
}

int log_lprintf(bp_log_level_t lv, const char *fmt, ...) {
    if (!log_on(lv)) return 0;
    va_list ap;
    va_start(ap, fmt);
    int n = write_v(fmt, ap, true);
    va_end(ap);
    return n;
}

/* A command reply, not a log line: never kept. */
int log_reply(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = write_v(fmt, ap, false);
    va_end(ap);
    return n;
}

/* A log message already gated by the caller (the repeat limiter). */
static void log_keep_line(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    write_v(fmt, ap, true);
    va_end(ap);
}

static void vfmt(char *out, size_t cap, const char *fmt, va_list ap) {
    int n = vsnprintf(out, cap, fmt, ap);
    if (n < 0) out[0] = '\0';
}

void log_repeat_failf(log_repeat_t *r, bp_log_level_t lv, const char *fmt, ...) {
    log_repeat_action_t a = log_repeat_fail(r, HAL_GetTick());
    if (a == LOG_REPEAT_QUIET || !log_on(lv)) return;
    char msg[LOG_STACK_BUF - 40u];
    va_list ap;
    va_start(ap, fmt);
    vfmt(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    if (a == LOG_REPEAT_FIRST) log_keep_line("%s\n", msg);
    else                       log_keep_line("%s: still failing (%lu times)\n", msg, (unsigned long)r->fails);
}

uint32_t log_repeat_okf(log_repeat_t *r, bp_log_level_t lv, const char *fmt, ...) {
    uint32_t n = log_repeat_ok(r);
    if (n == 0 || !log_on(lv)) return n;
    char msg[LOG_STACK_BUF - 40u];
    va_list ap;
    va_start(ap, fmt);
    vfmt(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    log_keep_line("%s (after %lu failure%s)\n", msg, (unsigned long)n, n == 1 ? "" : "s");
    return n;
}
