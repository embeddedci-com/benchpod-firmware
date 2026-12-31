/*
 * test_watchdog.c — host tests for the liveness check (src/watchdog.c): a healthy pod keeps the
 * IWDG fed; a task that hangs starves it after its grace window, also when the millisecond clock
 * (HAL_GetTick) has stopped; a stopped clock alone starves it too, and the crash record names it.
 */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "../src/watchdog.c"

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __func__, __LINE__, #c); failures++; } } while (0)

/* ---- fakes ---- */
IWDG_TypeDef shim_iwdg;
static uint32_t s_rtos, s_ms, s_real, s_fed_at;   /* s_real: time itself */
static bool s_clock_stopped, s_rtos_stopped;
static uint32_t s_stall[WD_TASK_COUNT];

TickType_t xTaskGetTickCount(void) { return s_rtos; }
uint32_t HAL_GetTick(void) { return s_ms; }
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h) { (void)h; s_fed_at = s_real; return HAL_OK; }
bool hw_worker_is_current(void) { return true; }
void fault_set_task_hint(const char *n) { (void)n; }
void fault_note_watchdog(const uint32_t *f, const uint32_t *stall, const char *const *names, int n) {
    (void)f;
    CHECK(n == WD_TASK_COUNT && !strcmp(names[WD_TASK_CLOCK], "clock"));
    memcpy(s_stall, stall, sizeof(s_stall));
}

/* Run the net task's loop for `ms`; `hung` (-1: none) sends no heartbeats. Returns how long ago
   the IWDG was fed. */
static uint32_t run(uint32_t ms, int hung) {
    for (uint32_t i = 0; i < ms; i++) {
        s_real++;
        if (!s_rtos_stopped) s_rtos++;
        if (!s_clock_stopped) s_ms++;
        for (int t = WD_TASK_NET; t <= WD_TASK_WORKER; t++)
            if (t != hung) watchdog_heartbeat(t, "t");
        watchdog_service();
    }
    return s_real - s_fed_at;
}

static void start(uint32_t rtos) {
    s_rtos = rtos;
    s_clock_stopped = s_rtos_stopped = false;
    watchdog_init();
    CHECK(run(60000, -1) == 0);
}

static void test_hang(void) {
    start(0);
    CHECK(run(WORKER_GRACE_MS - 1000u, WD_TASK_WORKER) == 0);        /* a long operation */
    CHECK(run(3000, WD_TASK_WORKER) >= 1900);                       /* starved from its grace on */
    CHECK(run(10, -1) == 0);                                        /* it came back */
    CHECK(run(9000, WD_TASK_CONSOLE) >= 900);
}

static void test_hang_with_the_clock_stopped(void) {
    start(0);
    s_clock_stopped = true;
    /* Before: no time passed, so nothing was ever late and the pod hung for good. */
    CHECK(run(WORKER_GRACE_MS + 10000u, WD_TASK_WORKER) >= 10000u);
}

static void test_the_clock_alone(void) {
    start(0);
    s_clock_stopped = true;
    CHECK(run(7900, -1) == 0);
    CHECK(run(2000, -1) >= 1800);
    run(7100, -1);
    iwdg_ewi_capture(NULL);                                         /* ~9 s after the last refresh */
    CHECK(s_stall[WD_TASK_CLOCK] > 8000u);
    CHECK(!s_stall[WD_TASK_NET] && !s_stall[WD_TASK_CONSOLE] && !s_stall[WD_TASK_WORKER]);
}

/* FreeRTOS's tick stopped, and events keep waking the net task. */
static void test_the_tick_alone(void) {
    start(0);
    s_rtos_stopped = true;
    CHECK(run(7900, -1) == 0);
    CHECK(run(2000, -1) >= 1800);
    run(7100, -1);
    iwdg_ewi_capture(NULL);
    CHECK(s_stall[WD_TASK_CLOCK] > 8000u);
}

static void test_tick_wrap(void) {
    start(0xFFFFFFFFu - 61000u);
    CHECK(run(5000, -1) == 0);                                      /* over the wrap */
    CHECK(run(WORKER_GRACE_MS + 2000u, WD_TASK_WORKER) >= 1900);
}

int main(void) {
    test_hang();
    test_hang_with_the_clock_stopped();
    test_the_clock_alone();
    test_the_tick_alone();
    test_tick_wrap();
    printf("watchdog: %s\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
