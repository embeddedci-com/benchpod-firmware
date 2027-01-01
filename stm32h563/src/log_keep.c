/*
 * log_keep.c — see log_keep.h.
 */
#include "log_keep.h"
#include "stm32h5xx.h"

#include <stdio.h>
#include <string.h>

uint32_t HAL_GetTick(void);

/* .noinit: not loaded, not zeroed at startup, survives NVIC_SystemReset (like fault.c's record). */
static log_ring_t s_pool[2] __attribute__((section(".noinit")));
static int      s_live;
static int      s_prev = -1;
static uint32_t s_seq = 1u;
static uint32_t s_written;     /* bytes logged this boot: the position after the newest one */
static bool     s_mid_line;    /* the last message had no newline: the next one continues it */
static bool     s_on;          /* .bss: false until log_keep_boot, and again once sealed */

void log_keep_boot(bool crashed)
{
    s_seq = log_ring_pick(s_pool, &s_live, &s_prev);
    if (!crashed && s_prev >= 0) {          /* an old crash log from before a clean boot */
        log_ring_clear(&s_pool[s_prev]);
        s_prev = -1;
    }
    log_ring_clear(&s_pool[s_live]);
    s_on = true;
}

void log_keep_add(const char *text, size_t n)
{
    if (!s_on || n == 0) return;
    char up[16];
    const uint32_t ms = HAL_GetTick();
    size_t un = (size_t)snprintf(up, sizeof(up), "%lu.%lu ", (unsigned long)(ms / 1000u),
                                 (unsigned long)(ms % 1000u / 100u));
    uint32_t primask = __get_PRIMASK();     /* tasks log concurrently; the append is a few hundred cycles */
    __disable_irq();
    if (s_on) {
        if (s_mid_line) un = 0;
        log_ring_append(&s_pool[s_live], up, un);
        log_ring_append(&s_pool[s_live], text, n);
        s_written += (uint32_t)(un + n);
        s_mid_line = text[n - 1u] != '\n';
    }
    if (primask == 0U) __enable_irq();
}

void log_keep_seal(void)
{
    if (!s_on) return;
    s_on = false;
    log_ring_commit(&s_pool[s_live], s_seq);
}

void log_keep_seal_copy(void)
{
    if (!s_on) return;
    int spare = s_prev >= 0 ? s_prev : 1 - s_live;   /* a newer hang matters more than an older crash */
    s_pool[spare] = s_pool[s_live];
    log_ring_commit(&s_pool[spare], s_seq++);
    s_prev = -1;                                     /* the spare is not the previous boot's any more */
}

size_t log_keep_read(bool prev, uint32_t *from, uint32_t *end, char *out, size_t cap)
{
    if (prev) {
        const log_ring_t *r = log_keep_prev();
        *end = r ? r->total : 0u;
        if (!r) { *from = 0u; out[0] = '\0'; return 0; }
        return log_ring_read(r, *end, from, out, cap);
    }
    uint32_t primask = __get_PRIMASK();     /* no task may append while the page is copied */
    __disable_irq();
    *end = s_written;
    size_t n = log_ring_read(&s_pool[s_live], *end, from, out, cap);
    if (primask == 0U) __enable_irq();
    return n;
}

const log_ring_t *log_keep_prev(void)
{
    return s_prev >= 0 ? &s_pool[s_prev] : NULL;
}
