#include "watchdog.h"
#include "fault.h"
#include "hw_worker.h"   /* hw_worker_is_current */
#include "stm32h5xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bp_log.h"

#include <stdio.h>

/* IWDG clock = LSI (~32 kHz) / prescaler.  /256 -> 125 Hz; reload 1250 -> ~10 s
   hardware timeout.  Nothing on the net task, which refreshes it, comes near that (a TLS handshake
   takes 1 to 2 s), and a true wedge ends ~10 s after the last refresh.
   A hang of the hw worker takes its grace window too: 25 s (20 s in the EMC test build, where the
   lab wants the pod running again within 60 s of a hit without anybody touching it). */
#define IWDG_PRESCALER_VAL  IWDG_PRESCALER_256
#define IWDG_RELOAD_VAL     1250u
#if defined(BENCHPOD_EMI_TEST)
#define WORKER_GRACE_MS     10000u
#else
#define WORKER_GRACE_MS     15000u
#endif
/* Early warning: the IWDG interrupt fires when the counter reaches this value, 125 ticks
   (~1 s) before the reset, so iwdg_ewi_capture() can record where the pod hung. */
#define IWDG_EWI_VAL        125u

/* Per-task grace windows: how long a task may go without a heartbeat before it is
   considered hung and refreshing stops.  The net task and the (now IO-only)
   console task must stay brisk; the hw worker may block for seconds in a single
   iteration, so it gets a longer window.  Anything on it that can take more than a few seconds
   (an erase, a slow capture, a wait for a DUT) must report through watchdog_progress. */
static const uint32_t s_grace_ms[WD_TASK_COUNT] = {
    [WD_TASK_NET]     = 8000u,
    [WD_TASK_CONSOLE] = 8000u,
    [WD_TASK_WORKER]  = WORKER_GRACE_MS,
    [WD_TASK_CLOCK]   = 8000u,
};
_Static_assert(WD_TASK_COUNT <= FAULT_WDG_TASKS, "a crash record slot for each");

/* Milliseconds on FreeRTOS's tick, which runs on when HAL_GetTick's timer stops. */
static uint32_t wd_now(void) { return (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS; }

static IWDG_HandleTypeDef s_iwdg;
static volatile uint32_t  s_hb[WD_TASK_COUNT];   /* bumped by heartbeat        */
static uint32_t           s_last_hb[WD_TASK_COUNT];
static uint32_t           s_last_change_ms[WD_TASK_COUNT];
static int                s_started;
/* wd_now() of each task's last heartbeat and of the last IWDG refresh, read by the
   early-warning interrupt to name the task that stalled (the net task that services the IWDG
   may be the one that hung).  The interrupt does not read the clock itself: the early warning fires a fixed time
   after the last refresh instead. */
static volatile uint32_t  s_hb_ms[WD_TASK_COUNT];
static volatile uint32_t  s_refresh_ms;
#define IWDG_EWI_AFTER_MS   ((IWDG_RELOAD_VAL - IWDG_EWI_VAL) * 1000u / 125u)
static const char *const  s_names[WD_TASK_COUNT] = {
    [WD_TASK_NET]     = "net",
    [WD_TASK_CONSOLE] = "console",
    [WD_TASK_WORKER]  = "hw",
    [WD_TASK_CLOCK]   = "clock",
};

/* The early-warning interrupt runs above FreeRTOS's syscall priority, so it fires even when a
   task is spinning in a critical section.  So it may only READ RTOS state: fault_note_watchdog
   takes the running task's name (xTaskGetCurrentTaskHandle, pcTaskGetName on a non-NULL
   handle, neither of which locks, blocks or asserts).  No printf, no queue, no critical
   section: those would deadlock or assert at this priority. */
static void iwdg_ewi_enable(void) {
    NVIC_SetPriority(IWDG_IRQn, 0);
    NVIC_EnableIRQ(IWDG_IRQn);
}

void watchdog_init(void) {
    s_iwdg.Instance       = IWDG;
    s_iwdg.Init.Prescaler = IWDG_PRESCALER_VAL;
    s_iwdg.Init.Reload    = IWDG_RELOAD_VAL;
    s_iwdg.Init.Window    = IWDG_WINDOW_DISABLE;   /* no lower-bound window */
    s_iwdg.Init.EWI       = IWDG_EWI_VAL;
    /* Seed the liveness bookkeeping so the first watchdog_service() has a sane
       baseline instead of instantly declaring every task hung. */
    uint32_t now = wd_now();
    for (int t = 0; t < WD_TASK_COUNT; t++) {
        s_last_hb[t] = s_hb[t];
        s_last_change_ms[t] = now;
        s_hb_ms[t] = now;
    }
    s_refresh_ms = now;
    iwdg_ewi_enable();
    if (HAL_IWDG_Init(&s_iwdg) != HAL_OK) {
        LOG_E("[wdg] IWDG init failed — running WITHOUT a watchdog\n");
        return;
    }
    s_started = 1;
    log_printf("[wdg] IWDG armed (~%lu ms)\n",
           (unsigned long)((IWDG_RELOAD_VAL + 1) * 256u * 1000u / 32000u));
}

void watchdog_arm_early(void) {
    s_iwdg.Instance       = IWDG;
    s_iwdg.Init.Prescaler = IWDG_PRESCALER_VAL;
    s_iwdg.Init.Reload    = IWDG_RELOAD_VAL;
    s_iwdg.Init.Window    = IWDG_WINDOW_DISABLE;
    s_iwdg.Init.EWI       = IWDG_EWI_VAL;
    iwdg_ewi_enable();
    if (HAL_IWDG_Init(&s_iwdg) != HAL_OK)
        LOG_E("[wdg] early IWDG arm failed\n");
}

void watchdog_early_refresh(void) {
    if (s_iwdg.Instance == IWDG) (void)HAL_IWDG_Refresh(&s_iwdg);
}

void watchdog_heartbeat(int task, const char *task_name) {
    if (task < 0 || task >= WD_TASK_COUNT) return;
    s_hb[task]++;
    s_hb_ms[task] = wd_now();
    fault_set_task_hint(task_name);
}

void watchdog_progress(const char *what) {
    if (hw_worker_is_current()) watchdog_heartbeat(WD_TASK_WORKER, what);
}

unsigned watchdog_reset_after_s(int task) {
    if (task < 0 || task >= WD_TASK_COUNT) return 0;
    /* The net task refreshes the IWDG itself: when it hangs, no grace window comes first. */
    const uint32_t grace = task == WD_TASK_NET ? 0u : s_grace_ms[task];
    return (unsigned)((grace + IWDG_RELOAD_VAL * 1000u / 125u) / 1000u);
}

void watchdog_service(void) {
    if (!s_started) return;
    uint32_t now = wd_now();
    int healthy = 1;
    /* The two clocks watch each other: "clock" beats when both moved on. With HAL_GetTick stopped
       its age below runs out; with FreeRTOS's tick stopped no age does, so HAL_GetTick tells here. */
    static uint32_t s_clock, s_clock_rtos;
    const uint32_t clock = HAL_GetTick();
    if (clock != s_clock && now != s_clock_rtos) {
        s_clock = clock;
        s_clock_rtos = now;
        s_hb[WD_TASK_CLOCK]++;
        s_hb_ms[WD_TASK_CLOCK] = now;
    } else if (clock - s_clock > s_grace_ms[WD_TASK_CLOCK]) {
        healthy = 0;
    }
    for (int t = 0; t < WD_TASK_COUNT; t++) {
        uint32_t hb = s_hb[t];
        if (hb != s_last_hb[t]) {          /* task advanced since last check */
            s_last_hb[t] = hb;
            s_last_change_ms[t] = now;
        } else if (now - s_last_change_ms[t] > s_grace_ms[t]) {
            healthy = 0;                    /* stalled past its grace window  */
        }
    }
    if (healthy) {
        HAL_IWDG_Refresh(&s_iwdg);
        s_refresh_ms = now;
    }
    /* else: stop refreshing — the IWDG expires and resets the pod. fault.c will
       report "iwdg" as the reset cause on the next boot. */
}

/* IWDG early warning (see IWDG_EWI_VAL): record which task stalled and where the CPU was, then
   let the reset happen.  Before watchdog_init() (early boot) no task is tracked yet. */
void iwdg_ewi_capture(uint32_t *frame);
void iwdg_ewi_capture(uint32_t *frame) {
    uint32_t stall[WD_TASK_COUNT] = {0};
    if (s_started) {
        uint32_t now = s_refresh_ms + IWDG_EWI_AFTER_MS;
        for (int t = 0; t < WD_TASK_COUNT; t++) {
            /* now is an estimate (the last refresh plus the early-warning delay): a healthy task can
               have beaten after it, which is not a stall (it read as 4294967 s before). */
            int32_t since = (int32_t)(now - s_hb_ms[t]);
            if (since > 0 && (uint32_t)since > s_grace_ms[t]) stall[t] = (uint32_t)since;
        }
    }
    fault_note_watchdog(frame, stall, s_names, WD_TASK_COUNT);
    IWDG->EWCR |= IWDG_EWCR_EWIC;   /* acknowledge; the reset follows regardless */
}

/* Pick MSP vs PSP from EXC_RETURN bit 2 and pass the stacked frame, as the fault handlers do. */
#if defined(__arm__)   /* not in the host tests */
__attribute__((naked)) void IWDG_IRQHandler(void) {
    __asm volatile(
        "tst lr, #4            \n"
        "ite eq               \n"
        "mrseq r0, msp        \n"
        "mrsne r0, psp        \n"
        "b    iwdg_ewi_capture \n");
}
#endif
