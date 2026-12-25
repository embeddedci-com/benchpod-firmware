/* boot_guard.c: see boot_guard.h. */
#include "boot_guard.h"
#include "boot_policy.h"
#include "fault.h"
#include "watchdog.h"
#include "stm32h5xx_hal.h"
#include "bp_log.h"
#include <stdint.h>
#include <stdio.h>

#define BOOT_GUARD_MAGIC 0x42475233u   /* "BGR3": .noinit is random after power-on */

typedef struct {
    uint32_t magic;
    uint32_t build;    /* the firmware build that wrote the record (fw_boot_build_id) */
    uint32_t failed_inv; /* ~failed: another firmware's RAM use can overwrite part of the record */
    uint32_t failed;   /* boots in a row that never reached boot_guard_healthy() */
    uint32_t stage;    /* the step the current boot is in */
    uint32_t last_stage;
    uint32_t started;  /* BOOT_SUB_* whose bring-up began this boot */
    uint32_t done;     /* BOOT_SUB_* whose bring-up finished this boot */
    uint32_t off;      /* BOOT_SUB_* this boot turned off (safe mode) */
} boot_record_t;

static volatile boot_record_t s_rec __attribute__((section(".noinit")));
static bool s_safe;
static uint32_t s_off;
static volatile bool s_hw_ready;
static uint32_t s_prior_failed;   /* the count before this boot (boot_guard_planned_reset) */
static char s_report[128];

static const char *const s_names[BOOT_STAGE_COUNT] = {
    [BOOT_STAGE_NONE]      = "start",
    [BOOT_STAGE_EARLY_HW]  = "early hardware",
    [BOOT_STAGE_IDENTITY]  = "device identity",
    [BOOT_STAGE_USB]       = "usb",
    [BOOT_STAGE_SCHEDULER] = "starting tasks",
    [BOOT_STAGE_NET_INIT]  = "network",
    [BOOT_STAGE_HW_INIT]   = "ice40/psram",
    [BOOT_STAGE_RUNNING]   = "running",
};

#define SAFE_PREFIX "safe mode: "

static void boot_test_loop_end(void);

static void set_failed(uint32_t n) {
    s_rec.failed = n;
    s_rec.failed_inv = ~n;
}

void boot_guard_begin(bool fresh_start, uint32_t build) {
    uint32_t failed = 0, last = BOOT_STAGE_NONE, started = 0, done = 0, prev_off = 0;
    /* The record stays in RAM while another firmware runs, whose heap or records may lie over it
       (4.2.4 left "32 failed boots" in 4.2.5's). Count only what this build wrote, whole. */
    if (!fresh_start && s_rec.magic == BOOT_GUARD_MAGIC && s_rec.build == build &&
        s_rec.failed_inv == ~s_rec.failed) {
        failed = s_rec.failed;
        last = s_rec.stage < BOOT_STAGE_COUNT ? s_rec.stage : BOOT_STAGE_NONE;
        started = s_rec.started;
        done = s_rec.done;
        prev_off = s_rec.off;
    }

    uint32_t culprit = boot_policy_culprit(started, done, fault_last_crash_task());
#if defined(BENCHPOD_EMI_TEST)
    /* The EMC test build never goes to safe mode: an ESD gun firing about once a second can crash
       two boots in a row, and safe mode turns off networking and the iCE40 until power is
       removed (criterion C at the lab). It keeps restarting and recovering instead; the crash
       records and the run log still say what happened. */
    if (failed >= BOOT_GUARD_SAFE_AFTER)
        LOG_W("[boot] EMI build: %lu failed boots in a row, safe mode skipped\n", (unsigned long)failed);
    if (0) {
#else
    if (failed >= BOOT_GUARD_SAFE_AFTER) {
#endif
        s_safe = true;
        s_off = boot_policy_off(prev_off, culprit);
        /* Name where it failed: the culprit if known, else the stage it stopped in. */
        const char *where = culprit == BOOT_SUB_NET ? s_names[BOOT_STAGE_NET_INIT]
                          : culprit == BOOT_SUB_HW  ? s_names[BOOT_STAGE_HW_INIT]
                          : s_names[last];
        snprintf(s_report, sizeof(s_report),
                 SAFE_PREFIX "%lu failed boots in a row, the last in \"%s\"; %s off",
                 (unsigned long)failed, where, boot_policy_off_str(s_off));
        log_printf("[boot] SAFE MODE: %s\n", s_report + sizeof(SAFE_PREFIX) - 1);
        boot_test_loop_end();   /* a test loop has done its job */
    }

    /* This boot counts as failed until boot_guard_healthy() says otherwise. */
    s_prior_failed = failed;
    s_rec.magic = BOOT_GUARD_MAGIC;
    s_rec.build = build;
    set_failed(failed + 1);
    s_rec.last_stage = last;
    s_rec.stage = BOOT_STAGE_NONE;
    s_rec.started = 0;
    s_rec.done = 0;
    s_rec.off = s_off;
    __DSB();
    watchdog_arm_early();
}

void boot_guard_stage(boot_stage_t stage) {
    s_rec.stage = (uint32_t)stage;
    __DSB();
    watchdog_early_refresh();
}

void boot_guard_sub_start(uint32_t sub) {
    s_rec.started |= sub;
    __DSB();
}

void boot_guard_sub_done(uint32_t sub) {
    s_rec.done |= sub;
    __DSB();
}

bool boot_guard_safe_mode(void) { return s_safe; }
bool boot_guard_skip_net(void)  { return (s_off & BOOT_SUB_NET) != 0; }
bool boot_guard_skip_hw(void)   { return (s_off & BOOT_SUB_HW) != 0; }

void boot_guard_healthy(void) {
    /* A safe-mode boot staying up proves nothing about a normal one: keep counting, so the
       next software reset stays in safe mode (a power-on or reset button starts over). */
    if (s_safe) return;
    set_failed(0);
    s_rec.stage = BOOT_STAGE_RUNNING;
    __DSB();
}

void boot_guard_planned_reset(bool planned) {
    /* A reset somebody asked for (reboot, dfu, an OTA commit, the reboot command) says nothing
       about this boot: give back the count it took, so two quick reboots in a row do not put
       the third boot in safe mode.  A crash before this boot is still counted.  Safe mode
       keeps counting (see boot_guard_healthy): it ends with a power-on or the reset button. */
    if (s_safe) return;
    set_failed(planned ? s_prior_failed : s_prior_failed + 1u);
    __DSB();
}

const char *boot_guard_report(void) { return s_report; }
const char *boot_guard_reason(void) {
    return s_report[0] ? s_report + sizeof(SAFE_PREFIX) - 1 : "";
}

bool boot_hw_ready(void) { return s_hw_ready; }

/* Called by boot_deferred_hw_init() when it is done. */
void boot_guard_set_hw_ready(void) { s_hw_ready = true; }

/* ---- deliberate boot-loop test (console: test-bootloop) ----------------------------------- */
#define BOOT_TEST_MAGIC 0x544c4f4fu   /* "TLOO" */
static volatile uint32_t s_test_magic __attribute__((section(".noinit")));
static volatile uint32_t s_test_left __attribute__((section(".noinit")));
static volatile uint32_t s_test_sub __attribute__((section(".noinit")));

static void boot_test_loop_end(void) {
    s_test_magic = 0;
    __DSB();
}

void boot_guard_arm_test_loop(uint32_t boots, uint32_t sub) {
    s_test_left = boots;
    s_test_sub = sub;
    s_test_magic = BOOT_TEST_MAGIC;
    __DSB();
}

void boot_guard_test_loop_point(uint32_t sub) {
    if (s_test_magic != BOOT_TEST_MAGIC || s_test_sub != sub) return;
    if (s_safe || s_test_left == 0) {   /* safe mode reached (or done): the test is over */
        boot_test_loop_end();
        return;
    }
    s_test_left--;
    __DSB();
    log_printf("[boot] test-bootloop: crashing on purpose (%lu more)\n", (unsigned long)s_test_left);
    __builtin_trap();   /* a real fault, recorded like any other */
}
