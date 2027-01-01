/*
 * test_recovery.c — host unit test for the recovery ladder's decisions (recovery.h): the order of
 * the steps, their spacing, and the limits that stop a broken pod from cycling forever.
 */
#include "recovery.h"

#include <stdio.h>

static int failures;
#define CHECK(c) do { if(!(c)){printf("FAIL %s:%d  %s\n",__FILE__,__LINE__,#c);failures++;} } while(0)

/* Run the loop every 100 ms from t0 to t1 with captures failing since `fail_start` (0 = never
   failing), counting the actions taken. */
typedef struct { int reloads, resets, eth, power; uint32_t first_reload, first_reset, first_power; } tally_t;

static tally_t run(recovery_t *r, uint32_t t0, uint32_t t1, uint32_t fail_start, uint32_t link_down_start,
                   uint32_t *resets) {
    tally_t t = {0};
    for (uint32_t now = t0; now < t1; now += 100) {
        uint32_t fail = fail_start && now >= fail_start ? now - fail_start : 0;
        uint32_t down = link_down_start && now >= link_down_start ? now - link_down_start : 0;
        recovery_action_t a = recovery_poll(r, now, fail, down, resets);
        if (a == RECOVERY_NONE) continue;
        recovery_done(r, a, now, resets);
        if (a == RECOVERY_ICE40_RELOAD) { if (!t.reloads) t.first_reload = now; t.reloads++; }
        if (a == RECOVERY_MCU_RESET) { if (!t.resets) t.first_reset = now; t.resets++; }
        if (a == RECOVERY_ETH_RESTART) t.eth++;
        if (a == RECOVERY_POWER_CYCLE) { if (!t.power) t.first_power = now; t.power++; }
    }
    return t;
}

static void test_healthy_does_nothing(void) {
    recovery_t r;
    uint32_t resets = 0;
    recovery_init(&r, 0);
    tally_t t = run(&r, 0, 3600000, 0, 0, &resets);
    CHECK(t.reloads == 0 && t.resets == 0 && t.eth == 0);
    /* A short failure (under RECOVERY_FAIL_MS) is left alone: the LED shows it, it recovers. */
    t = run(&r, 3600000, 3600000 + 9000, 3600000, 0, &resets);
    CHECK(t.reloads == 0 && t.resets == 0);
}

static void test_ladder_order(void) {
    recovery_t r;
    uint32_t resets = 0;
    recovery_init(&r, 0);
    /* Captures fail from 1000 ms on, for 5 minutes: reload at +10 s, again 30 s later, then one
       STM32 reset 30 s after that. Then the reset is "done": the caller resets and a new boot
       begins; here the same recovery_t keeps going, so check the limit too. */
    tally_t t = run(&r, 0, 300000, 1000, 0, &resets);
    CHECK(t.reloads == 2);
    CHECK(t.first_reload == 1000 + RECOVERY_FAIL_MS);
    CHECK(t.resets == RECOVERY_RESETS_MAX);
    CHECK(t.first_reset == t.first_reload + 2 * RECOVERY_RELOAD_GAP_MS);
    /* The lab's criterion B: running again within 60 s of the failure. The reset must leave room
       for the boot and the loop's quick start (EMI_TEST_RECOVERY_START_MS) after it. */
    CHECK(t.first_reset - 1000 <= 30000);
    CHECK(resets == RECOVERY_RESETS_MAX);
    CHECK(recovery_exhausted(&r, 300000, 299000, resets));
    CHECK(!recovery_exhausted(&r, 300100, 299100, resets));   /* once per episode */
}

static void test_resets_limited_across_boots(void) {
    /* Each boot is a new recovery_t; only `resets` survives (noinit). */
    uint32_t resets = 0;
    int total = 0;
    for (int boot = 0; boot < 6; boot++) {
        recovery_t r;
        recovery_init(&r, 0);
        tally_t t = run(&r, 0, 200000, 1000, 0, &resets);
        total += t.resets;
        if (t.resets) {
            /* this boot ended in its reset */
        }
    }
    CHECK(total == RECOVERY_RESETS_MAX);
    /* A healthy stretch clears the count; a shorter one does not. */
    recovery_t r;
    recovery_init(&r, 0);
    run(&r, 0, 10 * RECOVERY_HEALTHY_MS, 0, 0, &resets);
    CHECK(resets == RECOVERY_RESETS_MAX);         /* nothing failed, but nothing worked either */
    recovery_init(&r, 0);
    r.worked = true;
    run(&r, 0, RECOVERY_HEALTHY_MS - 1000, 0, 0, &resets);
    CHECK(resets == RECOVERY_RESETS_MAX);
    run(&r, RECOVERY_HEALTHY_MS - 1000, RECOVERY_HEALTHY_MS + 1000, 0, 0, &resets);
    CHECK(resets == 0);
}

static void test_reload_hourly_limit(void) {
    /* Each reload brings it back for 4 s only: no more than RECOVERY_RELOADS_PER_HOUR. */
    recovery_t r;
    uint32_t resets = RECOVERY_RESETS_MAX;
    recovery_init(&r, 0);
    int reloads = 0;
    for (uint32_t t0 = 0; t0 < RECOVERY_HOUR_MS - 60000u; t0 += 25000u) {
        reloads += run(&r, t0, t0 + 15000, t0 + 1, 0, &resets).reloads;
        run(&r, t0 + 15000, t0 + 19000, 0, 0, &resets);
        run(&r, t0 + 19000, t0 + 25000, t0 + 19000, 0, &resets);
    }
    CHECK(reloads == RECOVERY_RELOADS_PER_HOUR);
    CHECK(resets == RECOVERY_RESETS_MAX);
}

/* A hit every 20 s, 12 s to recover from each (seen on a pod: the seventh stayed broken), then one
   a minute for half an hour: every one gets what it needs. */
static void test_a_blip_is_no_failure(void) {
    recovery_t r;
    uint32_t resets = RECOVERY_RESETS_MAX;
    recovery_init(&r, 0);
    r.worked = true;
    run(&r, 0, 6000, 0, 0, &resets);
    run(&r, 6000, 6500, 6000, 0, &resets);                         /* one capture refused */
    run(&r, 6500, RECOVERY_HEALTHY_MS + 200, 0, 0, &resets);
    CHECK(resets == 0);
    resets = RECOVERY_RESETS_MAX;                                  /* a real one starts the clock again */
    recovery_init(&r, 0);
    r.worked = true;
    run(&r, 0, 6000, 0, 0, &resets);
    run(&r, 6000, 9000, 6000, 0, &resets);
    run(&r, 9000, 9000 + RECOVERY_HEALTHY_MS - 1000, 0, 0, &resets);
    CHECK(resets == RECOVERY_RESETS_MAX);
}

static void test_many_hits(void) {
    recovery_t r;
    uint32_t resets = 0;
    recovery_init(&r, 0);
    r.worked = r.power_cycle = true;
    int reloads = 0;
    for (uint32_t t0 = 0; t0 < 30u * 20000u; t0 += 20000u) {
        reloads += run(&r, t0, t0 + 12000, t0 + 1, 0, &resets).reloads;
        run(&r, t0 + 12000, t0 + 20000, 0, 0, &resets);
    }
    CHECK(reloads == 30 && resets == 0);
    reloads = 0;
    recovery_init(&r, 0);
    r.worked = r.power_cycle = true;
    for (uint32_t t0 = 0; t0 < 30u * 60000u; t0 += 60000u) {      /* a reload helps */
        reloads += run(&r, t0, t0 + 12000, t0 + 1, 0, &resets).reloads;
        run(&r, t0 + 12000, t0 + 60000, 0, 0, &resets);
    }
    CHECK(reloads == 30 && resets == 0);
    for (int hit = 0; hit < 20; hit++) {                          /* only a power cycle helps */
        recovery_init(&r, 0);
        r.worked = r.power_cycle = true;
        CHECK(run(&r, 0, 21001, 1000, 0, &resets).resets == 1);
        recovery_init(&r, 0);
        r.power_cycle = true;
        CHECK(run(&r, 0, 10000, 1000, 0, &resets).power == 1);
        recovery_init(&r, 0);
        r.worked = r.power_cycle = true;                          /* it works again */
        run(&r, 0, RECOVERY_HEALTHY_MS + 200, 0, 0, &resets);
        CHECK(resets == 0);
    }
}

/* A pod that can switch its own power off, broken for good. Each boot is a new recovery_t. */
static void test_power_cycle_is_last_and_once(void) {
    uint32_t resets = 0;
    recovery_t r;
    recovery_init(&r, 0);
    r.power_cycle = true;
    r.worked = true;
    tally_t t = run(&r, 0, 21001, 1000, 0, &resets);
    CHECK(t.reloads == 1 && t.resets == 1 && t.power == 0);   /* the reset comes first */
    CHECK(t.first_reset == 21000);
    /* The boot after the reset, still failing: straight to the power cycle, no more reloads. */
    recovery_init(&r, 0);
    r.power_cycle = true;
    t = run(&r, 0, 1000 + RECOVERY_RESET_FAIL_MS + 1, 1000, 0, &resets);
    CHECK(t.power == 1 && t.reloads == 0 && t.resets == 0);
    CHECK(t.first_power == 1000 + RECOVERY_RESET_FAIL_MS);
    CHECK(resets == RECOVERY_RESETS_MAX);
    /* After it (the caller restores the count): reloads only, then out of steps. */
    recovery_init(&r, 0);
    r.power_cycle = true;
    t = run(&r, 0, 3600000, 1000, 0, &resets);
    CHECK(t.power == 0 && t.resets == 0);
    CHECK(t.reloads == 1);
    CHECK(recovery_exhausted(&r, 3600000, 3599000, resets));
}

/* The reset helped, then another failure within RECOVERY_HEALTHY_MS: reloads first again. */
static void test_power_cycle_after_a_working_stretch(void) {
    uint32_t resets = 1;
    recovery_t r;
    recovery_init(&r, 0);
    r.power_cycle = true;
    run(&r, 0, 6000, 0, 0, &resets);
    r.worked = true;
    tally_t t = run(&r, 6000, 150000, 6001, 0, &resets);
    CHECK(t.reloads == 1 && t.resets == 0 && t.power == 1);
    CHECK(t.first_power == t.first_reload + RECOVERY_RELOAD_GAP_MS);
}

/* An iCE40 that does not configure: one reload, then the reset, then the power cycle, each
   RECOVERY_DEAD_MS after the last. */
static void test_unconfigured_is_faster(void) {
    uint32_t resets = 0;
    recovery_t r;
    recovery_init(&r, 0);
    r.power_cycle = r.unconfigured = true;
    tally_t t = run(&r, 0, 1000 + 2 * RECOVERY_DEAD_MS + 1, 1000, 0, &resets);
    CHECK(t.reloads == 1 && t.resets == 1 && t.power == 0);
    CHECK(t.first_reload == 1000 + RECOVERY_DEAD_MS);
    CHECK(t.first_reset == t.first_reload + RECOVERY_DEAD_MS);
    recovery_init(&r, 0);
    r.power_cycle = r.unconfigured = true;
    t = run(&r, 0, 1000 + RECOVERY_DEAD_MS + 1, 1000, 0, &resets);
    CHECK(t.power == 1 && t.reloads == 0 && t.first_power == 1000 + RECOVERY_DEAD_MS);
    /* Broken for good: one more reload, then red. */
    recovery_init(&r, 0);
    r.power_cycle = r.unconfigured = true;
    t = run(&r, 0, 3600000, 1000, 0, &resets);
    CHECK(t.reloads == 1 && t.resets == 0 && t.power == 0);
    CHECK(recovery_exhausted(&r, 3600000, 3599000, resets));
    /* The reload configured it, and captures still fail: the usual pace from there. */
    resets = 0;
    recovery_init(&r, 0);
    r.unconfigured = true;
    run(&r, 0, 1000 + RECOVERY_DEAD_MS + 1, 1000, 0, &resets);
    r.unconfigured = false;
    t = run(&r, 1000 + RECOVERY_DEAD_MS + 100, 60000, 1000, 0, &resets);
    CHECK(t.reloads == 1 && t.first_reload == 1000 + RECOVERY_DEAD_MS + RECOVERY_RELOAD_GAP_MS);
}

static void test_ethernet(void) {
    recovery_t r;
    uint32_t resets = 0;
    recovery_init(&r, 0);
    /* Cable out for 10 minutes: a PHY restart at +20 s, then one every 25 s; never an STM32 reset. */
    tally_t t = run(&r, 0, 600000, 0, 1, &resets);
    CHECK(t.resets == 0 && t.reloads == 0);
    CHECK(t.eth == RECOVERY_ETH_PER_HOUR);
    /* Out for the rest of the hour: no more than the hourly limit. */
    t = run(&r, 600000, 3500000, 0, 1, &resets);
    CHECK(t.eth == 0);
    /* Short drops (under RECOVERY_LINK_DOWN_MS) are left alone. */
    recovery_init(&r, 0);
    t = run(&r, 0, 19000, 0, 1, &resets);
    CHECK(t.eth == 0);
    /* 30 hits in half an hour, 26 s down and 34 s working each: every one gets its restart. */
    recovery_init(&r, 0);
    int eth = 0;
    for (uint32_t t0 = 1; t0 < 30u * 60000u; t0 += 60000u) {
        eth += run(&r, t0, t0 + 26000, 0, t0, &resets).eth;
        run(&r, t0 + 26000, t0 + 60000, 0, 0, &resets);
    }
    CHECK(eth == 30);
    /* The next hit right after a recovery: the restart still comes in time for the 60 s. */
    recovery_init(&r, 0);
    CHECK(run(&r, 1, 26000, 0, 1, &resets).eth == 1);
    CHECK(run(&r, 26000, 30000, 0, 0, &resets).eth == 0);
    CHECK(run(&r, 30000, 30000 + 25001, 0, 30000, &resets).eth == 1);
    /* A link that comes up for 2 s after every restart and dies again: that did not help. */
    recovery_init(&r, 0);
    eth = 0;
    for (uint32_t t0 = 1; t0 < 3500000u; t0 += 30000u) {
        eth += run(&r, t0, t0 + 28000, 0, t0, &resets).eth;
        run(&r, t0 + 28000, t0 + 30000, 0, 0, &resets);
    }
    CHECK(eth == RECOVERY_ETH_PER_HOUR);
}

/* A capture times out while something else runs, so the look waits. A later one that works cancels it: the look
   would overwrite that capture, and capture_read could not read it back. */
static void test_a_later_capture_cancels_the_look(void) {
    recovery_capture_t c = {0};
    CHECK(!recovery_capture_pending(&c, false, 0));
    CHECK(recovery_capture_pending(&c, true, 3));     /* timed out after three good ones */
    CHECK(recovery_capture_pending(&c, false, 3));    /* still waiting for the pod to be idle */
    CHECK(!recovery_capture_pending(&c, false, 4));   /* the user's next one worked */
    CHECK(!recovery_capture_pending(&c, false, 4));
    /* The good one first, then the timeout, both before the worker looks: still pending. */
    CHECK(recovery_capture_pending(&c, true, 5));
    c.in_vain = 2;
    CHECK(recovery_capture_pending(&c, true, 5) && c.in_vain == 2);
    CHECK(!recovery_capture_pending(&c, false, 6) && c.in_vain == 0);
}

static void test_reload_allowed(void) {
    recovery_t r;
    uint32_t resets = 0, now = 1000;
    recovery_init(&r, 0);
    CHECK(recovery_reload_allowed(&r, now));
    for (unsigned i = 0; i < RECOVERY_RELOADS_PER_HOUR; i++) {
        CHECK(recovery_reload_allowed(&r, now));
        recovery_done(&r, RECOVERY_ICE40_RELOAD, now, &resets);
        CHECK(!recovery_reload_allowed(&r, now + RECOVERY_RELOAD_GAP_MS - 1));
        now += RECOVERY_RELOAD_GAP_MS;
    }
    CHECK(!recovery_reload_allowed(&r, now));
    CHECK(recovery_reload_allowed(&r, 1000 + RECOVERY_HOUR_MS));
}

int main(void) {
    test_healthy_does_nothing();
    test_ladder_order();
    test_resets_limited_across_boots();
    test_reload_hourly_limit();
    test_a_blip_is_no_failure();
    test_many_hits();
    test_power_cycle_is_last_and_once();
    test_power_cycle_after_a_working_stretch();
    test_unconfigured_is_faster();
    test_ethernet();
    test_a_later_capture_cancels_the_look();
    test_reload_allowed();
    if (failures) { printf("test_recovery: %d FAILED\n", failures); return 1; }
    printf("test_recovery: all passed\n");
    return 0;
}
