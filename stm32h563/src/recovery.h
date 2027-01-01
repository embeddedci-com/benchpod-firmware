#ifndef RECOVERY_H
#define RECOVERY_H

/*
 * recovery — when the pod gets stuck (an ESD hit that hangs the iCE40 or wedges a bus), it gets
 * itself running again, so a failure that would need an operator becomes one it recovers from.
 * This file is the decision only (which step, when, how often), so it runs in the host tests;
 * the steps themselves are in the callers (emi_test.c for the EMI build's activity loop,
 * hw_worker.c for the idle iCE40 check).
 *
 * The ladder, for captures that keep failing (the iCE40 / PSRAM side):
 *   1. RECOVERY_ICE40_RELOAD after RECOVERY_FAIL_MS of failing: reset the iCE40 and let it read
 *      its bitstream from its flash again. Never a write: the flash is rewritten only by the boot
 *      self-test, and only when the image in it no longer matches a gateware slot.
 *      Again after RECOVERY_RELOAD_GAP_MS if it still fails, up to RECOVERY_RELOADS_PER_EPISODE.
 *   2. RECOVERY_MCU_RESET when the reloads did not help, RECOVERY_RELOAD_GAP_MS after the last:
 *      reset the STM32 (the iCE40 is reloaded at boot when it fails the self-test).
 *   3. RECOVERY_POWER_CYCLE, the last step, once, on a pod that can switch its own power off
 *      (`power_cycle`): it takes the place of the last of RECOVERY_RESETS_MAX resets. Only
 *      removing the power frees a chip that latched up. When captures never worked since the
 *      reset it comes after RECOVERY_RESET_FAIL_MS, without more reloads (the boot did one): about
 *      t0+33 s, so the pod runs again well inside the 60 s of criterion B.
 *
 * A pod with step 3 gets one reload instead of two: what a reload does not fix, a second one hardly
 * ever does, and a dead ADC needs all the steps inside the 60 s.
 *
 * An iCE40 that is not configured at all (`unconfigured`: CDONE low) does not get better by itself
 * or by a second reload: every wait above is then RECOVERY_DEAD_MS and there is one reload.
 *
 * For the Ethernet link that stays down: RECOVERY_ETH_RESTART after RECOVERY_LINK_DOWN_MS (reset
 * the PHY and ask DHCP again; harmless when the cable is just out). Never an STM32 reset for it.
 *
 * Limits, so a pod that stays broken shows red instead of cycling forever, and nothing wears:
 *   - at most RECOVERY_RELOADS_PER_HOUR iCE40 reloads in any hour that did not help;
 *   - at most RECOVERY_RESETS_MAX STM32 resets until every kind of capture worked (`worked`) and
 *     none failed for RECOVERY_HEALTHY_MS, or the pod was powered off and on (the count survives the resets, recovery_noinit; the
 *     ladder's own power cycle loses that RAM, so the EMI build finds it in its run log);
 *   - at most RECOVERY_ETH_PER_HOUR PHY restarts in any hour, RECOVERY_ETH_GAP_MS apart; one that
 *     helped does not count, so each of many hits gets its restart inside the 60 s.
 * A hard hang of the STM32 itself is the independent watchdog's (watchdog.h).
 */

#include <stdbool.h>
#include <stdint.h>

#define RECOVERY_FAIL_MS             10000u   /* captures failing this long: start the ladder */
#define RECOVERY_RELOAD_GAP_MS       10000u   /* between reloads, and before the reset */
/* So failing captures from t0 get reloads at t0+10 s and t0+20 s and the reset at t0+30 s (with a
   power cycle to come: one reload, the reset at t0+20 s); the
   boot and the EMI loop's quick start after a recovery reset (EMI_TEST_RECOVERY_START_MS) have it
   running again by about t0+45 s, inside the 60 s of the lab's criterion B. (Was 30 s apart:
   the reset came at t0+70 s.) */
#define RECOVERY_RESET_FAIL_MS       5000u    /* failing since the ladder's reset: the power cycle */
#define RECOVERY_DEAD_MS             3000u    /* both waits, for an iCE40 that is not configured */
#define RECOVERY_RELOADS_PER_EPISODE 2u
#define RECOVERY_RELOADS_PER_HOUR    6u
#define RECOVERY_RESETS_MAX          2u
/* Working this long, the step before helped, and the limits start afresh: an ESD test hits the pod
   again and again, and each hit needs its steps. (Was 10 minutes for the resets, and never for the
   reloads: the seventh hit in an hour, or the second that needed a power cycle, stayed broken.) */
#define RECOVERY_RELOAD_OK_MS        5000u    /* for the reloads: the next hit can come soon */
#define RECOVERY_HEALTHY_MS          10000u   /* for the resets */
#define RECOVERY_BLIP_MS             2000u    /* failing for less (a capture refused once) is still healthy */
#define RECOVERY_LINK_DOWN_MS        20000u
#define RECOVERY_ETH_GAP_MS          25000u   /* a restart and DHCP take about 6 s */
#define RECOVERY_ETH_OK_MS           10000u   /* working this long: the restart helped */
#define RECOVERY_ETH_PER_HOUR        10u
#define RECOVERY_HOUR_MS             (60u * 60u * 1000u)

typedef enum {
    RECOVERY_NONE = 0,
    RECOVERY_ICE40_RELOAD,
    RECOVERY_MCU_RESET,
    RECOVERY_ETH_RESTART,
    RECOVERY_POWER_CYCLE,
} recovery_action_t;

typedef struct {
    /* set by the caller, after recovery_init */
    bool     power_cycle;          /* this pod can take RECOVERY_POWER_CYCLE now */
    bool     worked;               /* a capture succeeded since the boot */
    bool     unconfigured;         /* the iCE40 is not configured now */
    /* captures */
    uint32_t episode_reloads;      /* reloads since the captures started failing */
    uint32_t last_reload_ms;
    uint32_t reload_times[RECOVERY_RELOADS_PER_HOUR];   /* ring of the last reloads */
    uint32_t reload_n;             /* reloads ever (index into the ring) */
    uint32_t healthy_since_ms;     /* when captures last started working */
    bool     healthy_valid;
    /* Ethernet */
    uint32_t last_eth_ms;
    uint32_t eth_times[RECOVERY_ETH_PER_HOUR];
    uint32_t eth_n;
    uint32_t eth_ok_since_ms;
    bool     eth_ok;
    /* what was refused for a limit, for the log (once per episode) */
    bool     limit_noted;
} recovery_t;

void recovery_init(recovery_t *r, uint32_t now_ms);

/* One check. fail_ms: how long captures have been failing without one success (0 = working).
   link_down_ms: how long the Ethernet link has been down (0 = up, or not expected).
   *resets: the persisted reset count; cleared here after RECOVERY_HEALTHY_MS of health.
   Returns the step to take now; the caller does it and calls recovery_done. */
recovery_action_t recovery_poll(recovery_t *r, uint32_t now_ms, uint32_t fail_ms,
                                uint32_t link_down_ms, uint32_t *resets);

/* The caller took `a` at now_ms (counts it against the limits). */
void recovery_done(recovery_t *r, recovery_action_t a, uint32_t now_ms, uint32_t *resets);

/* True once per failure episode when the ladder is out of steps (limits reached): log it. */
bool recovery_exhausted(recovery_t *r, uint32_t now_ms, uint32_t fail_ms, uint32_t resets);

/* May the iCE40 be reloaded now: under the hourly limit, and RECOVERY_RELOAD_GAP_MS after the last one. recovery_poll
   asks by itself; for a failure it does not see (a capture that never finished). */
bool recovery_reload_allowed(const recovery_t *r, uint32_t now_ms);

/* A capture that never finished is looked into once the pod is idle (hw_worker.c). The look is itself a capture and
   overwrites the stored one, so a later capture that worked cancels it. Zero-initialized. */
typedef struct {
    bool     pending;
    uint8_t  in_vain;    /* reloads in a row that did not free the captures */
    uint32_t finished;
} recovery_capture_t;
/* stuck: one timed out since the last call. finished: how many captures finished so far. True: look into it. */
bool recovery_capture_pending(recovery_capture_t *c, bool stuck, uint32_t finished);

const char *recovery_action_name(recovery_action_t a);

#endif /* RECOVERY_H */
