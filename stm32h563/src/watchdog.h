#ifndef WATCHDOG_H
#define WATCHDOG_H

/*
 * watchdog — IWDG-backed liveness guard for the two application tasks.
 *
 * The independent watchdog resets the pod if the firmware wedges, so a hang no
 * longer needs a physical power-cycle (the reset cause + last crash are reported
 * on the next boot via fault.c).  The IWDG is only refreshed while BOTH tasks
 * keep proving liveness through watchdog_heartbeat(); if either stops, refreshing
 * stops and the IWDG expires.
 *
 * The two tasks are held to different grace windows on purpose: the net task must
 * cycle briskly (it services lwIP + the cloud link), while the console task may
 * legitimately block for many seconds in a single iteration during an iCE40 /
 * ESP32 flash, so it is given a much longer window before it is considered hung.
 */
#include <stdint.h>

enum {
    WD_TASK_NET = 0,     /* net task — short grace (must service lwIP briskly)   */
    WD_TASK_CONSOLE,     /* console task — short grace (line editing only)       */
    WD_TASK_WORKER,      /* hw worker — long grace (runs multi-second flash ops) */
    WD_TASK_CLOCK,       /* no task: HAL_GetTick moves on (watchdog_service looks) */
    WD_TASK_COUNT
};

/* Configure and start the IWDG.  Call once before the scheduler starts (so a
   scheduler that never starts still trips the watchdog).  After this the IWDG is
   running and MUST be serviced within its timeout or the pod resets. */
void watchdog_init(void);

/* Arm the IWDG (same ~30 s timeout) at the start of boot, before watchdog_init(), so a hang
   before the scheduler resets the chip instead of leaving it dark.  watchdog_early_refresh()
   restarts the countdown; watchdog_init() takes over from there. */
void watchdog_arm_early(void);
void watchdog_early_refresh(void);

/* Called by each task at the top of its loop to prove it is alive.  Also updates
   the fault task hint so a crash is attributed to the right task. */
void watchdog_heartbeat(int task, const char *task_name);

/* The hw worker is still getting somewhere inside one long operation: a flash page written, one
   more look at a wait that has its own time limit.  Never call it from a loop without a limit:
   that would hide a real hang.  Does nothing on any other task, so a helper shared between tasks
   can call it without vouching for the worker. */
void watchdog_progress(const char *what);

/* The longest a hang of `task` lasts before the reset, in seconds (console: test-hang). */
unsigned watchdog_reset_after_s(int task);

/* Called from the net task loop.  Refreshes the IWDG only if every task has
   proven liveness within its grace window; otherwise it lets the IWDG expire.
   Time here is FreeRTOS's tick, not HAL_GetTick: that one follows a hardware timer, and with the
   timer stopped no task would ever look late.  A stopped HAL_GetTick itself also ends in the
   reset, as no timeout in the firmware works without it. */
void watchdog_service(void);

/* Deliberate hang test (console: test-hang).  watchdog_test_hang() arms it for one task;
   that task spins forever at its next watchdog_test_hang_point(), with interrupts on, so the
   early warning records it and the IWDG resets the pod. */
void watchdog_test_hang(int task);
void watchdog_test_hang_point(int task);

#endif /* WATCHDOG_H */
