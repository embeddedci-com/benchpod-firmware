/*
 * test_fault_inject.c — host tests for the injected faults' bookkeeping (src/fault_inject.c): when a
 * fault starts and ends, what each option allows, and what survives a reset and a loss of power.
 */
#include <stdio.h>
#include <string.h>

#define section(name) unused   /* Mach-O has no .noinit */
#include "../src/fault_inject.c"
#undef section

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __func__, __LINE__, #c); failures++; } } while (0)

static uint32_t s_now;
uint32_t HAL_GetTick(void) { return s_now; }

static void power_on(void) {
    s_now = 1000;
    memset(&s_keep, 0x5A, sizeof(s_keep));
    fi_boot(true);
}

static bool armed(const char *want) {
    char line[80];
    for (unsigned i = 0; i < FI_COUNT; i++)
        if (fi_describe(i, line, sizeof(line)) && (!want || !strcmp(line, want))) return true;
    return false;
}

static void test_once(void) {
    power_on();
    CHECK(!armed(NULL));
    CHECK(fi_arm("crash", NULL) == NULL);
    CHECK(armed("crash once hits=0"));
    CHECK(!fi_begins(FI_CRASH));          /* the console's reply goes out first */
    s_now += FI_START_DELAY_MS;
    CHECK(!fi_begins(FI_HANG_NET));       /* another fault's hook */
    CHECK(fi_begins(FI_CRASH));
    CHECK(!fi_begins(FI_CRASH));          /* used up: the next boot does not crash */
    CHECK(!armed(NULL));
    fi_boot(false);
    CHECK(!fi_begins(FI_CRASH) && !armed(NULL));
}

static void test_once_is_one_operation(void) {
    power_on();
    CHECK(fi_arm("adc-fail", "once") == NULL);
    s_now += FI_START_DELAY_MS;
    CHECK(fi_hit(FI_ADC_FAIL));
    CHECK(!fi_hit(FI_ADC_FAIL));
}

/* `hot`: one reading is no shutdown, a persistent one goes on after a reset (heat_off.h). */
static void test_hot(void) {
    power_on();
    CHECK(fi_arm("hot", "once") == NULL);
    s_now += FI_START_DELAY_MS;
    CHECK(fi_hit(FI_HOT) && !fi_hit(FI_HOT));
    CHECK(fi_arm("hot", "persistent") == NULL);
    s_now += FI_START_DELAY_MS;
    CHECK(fi_hit(FI_HOT) && fi_hit(FI_HOT));
    fi_boot(false);
    s_now += FI_START_DELAY_MS;
    CHECK(fi_hit(FI_HOT));
    fi_clear();
    CHECK(!fi_hit(FI_HOT));
}

static void test_duration(void) {
    power_on();
    CHECK(fi_arm("ice40-hold", "duration=5000") == NULL);
    s_now += FI_START_DELAY_MS;
    CHECK(fi_begins(FI_ICE40_HOLD) && !fi_begins(FI_ICE40_HOLD));
    s_now += 4999;
    CHECK(fi_on(FI_ICE40_HOLD) && !fi_ends(FI_ICE40_HOLD));
    s_now += 1;
    CHECK(!fi_on(FI_ICE40_HOLD));
    CHECK(fi_ends(FI_ICE40_HOLD) && !fi_ends(FI_ICE40_HOLD));   /* told once */
    /* a reset ends it */
    CHECK(fi_arm("ice40-hold", "duration=5000") == NULL);
    fi_boot(false);
    CHECK(!armed(NULL));
    /* across the clock's wrap */
    s_now = 0xFFFFFFF0u;
    CHECK(fi_arm("ice40-hold", "duration=1000") == NULL);
    CHECK(!fi_on(FI_ICE40_HOLD));
    s_now += FI_START_DELAY_MS;
    CHECK(fi_on(FI_ICE40_HOLD));
    s_now += 1000;
    CHECK(!fi_on(FI_ICE40_HOLD));
}

static void test_persistent(void) {
    power_on();
    CHECK(fi_arm("ice40-hold", "persistent") == NULL);
    s_now = 20;
    fi_boot(false);                       /* a reset: active at once, no start delay */
    CHECK(fi_begins(FI_ICE40_HOLD) && fi_on(FI_ICE40_HOLD));
    CHECK(armed("ice40-hold persistent hits=2"));
    fi_clear();
    CHECK(!fi_on(FI_ICE40_HOLD) && fi_ends(FI_ICE40_HOLD) && !armed(NULL));
    /* the power goes: over, also when the RAM kept its content through a short cut */
    CHECK(fi_arm("adc-fail", "persistent") == NULL);
    fi_boot(true);
    CHECK(!armed(NULL));
    /* RAM that is not ours, or half overwritten by another firmware */
    CHECK(fi_arm("adc-fail", "persistent") == NULL);
    s_keep.left[FI_CRASH] ^= 1u;
    fi_boot(false);
    CHECK(!armed(NULL));
}

static void test_boot_faults(void) {
    power_on();
    CHECK(fi_arm("boot-net", "count=2") == NULL);
    fi_boot(false);
    CHECK(!fi_begins(FI_BOOT_HW));
    CHECK(fi_begins(FI_BOOT_NET) && !fi_begins(FI_BOOT_NET));   /* one crash a boot */
    CHECK(armed("boot-net count=1 hits=1"));
    fi_boot(false);
    CHECK(fi_begins(FI_BOOT_NET));
    fi_boot(false);
    CHECK(!fi_begins(FI_BOOT_NET) && !armed(NULL));
    /* safe mode ends the test before the count does */
    CHECK(fi_arm("boot-hw", "count=5") == NULL);
    fi_boot(false);
    fi_boot_faults_done();
    CHECK(!armed(NULL));
    CHECK(fi_arm("boot-hw", NULL) == NULL && armed("boot-hw count=1 hits=0"));
}

/* The clock stands still: what is armed starts at once. */
static void test_stopped_clock(void) {
    power_on();
    CHECK(fi_arm("clock-stop", NULL) == NULL && fi_arm("hang-hw", NULL) == NULL);
    s_now += FI_START_DELAY_MS - 1;
    CHECK(!fi_begins(FI_CLOCK_STOP));
    fi_no_delay();
    CHECK(fi_begins(FI_HANG_HW));
    fi_boot(false);
    CHECK(fi_arm("crash", NULL) == NULL && !fi_begins(FI_CRASH));
}

static void test_refused(void) {
    power_on();
    CHECK(fi_arm("nope", NULL) != NULL);
    CHECK(fi_arm("crash", "persistent") != NULL);      /* it would never come back */
    CHECK(fi_arm("hang-hw", "duration=100") != NULL);
    CHECK(fi_arm("boot-net", "persistent") != NULL);
    CHECK(fi_arm("boot-net", "count=11") != NULL && fi_arm("boot-net", "count=0") != NULL);
    CHECK(fi_arm("ice40-hold", "duration=") != NULL && fi_arm("ice40-hold", "duration=5s") != NULL);
    CHECK(fi_arm("ice40-hold", "count=2") != NULL && fi_arm("ice40-hold", "forever") != NULL);
    CHECK(!armed(NULL));
}

static void test_pattern(void) {
    power_on();
    CHECK(!fi_pattern());
    fi_set_pattern(true);
    fi_boot(false);
    CHECK(fi_pattern());
    CHECK(fi_arm("crash", NULL) == NULL);   /* arming leaves it alone */
    fi_clear();
    CHECK(fi_pattern());
    fi_boot(true);
    CHECK(!fi_pattern());
    fi_boot(false);
    CHECK(!fi_pattern());
}

static void test_latch(void) {
    power_on();
    CHECK(!fi_latched(FI_CAP_STUCK));
    fi_latch(FI_CAP_STUCK, true);
    CHECK(fi_latched(FI_CAP_STUCK) && !fi_latched(FI_ADC_FAIL));
    fi_clear();
    CHECK(!fi_latched(FI_CAP_STUCK));
    fi_latch(FI_CAP_STUCK, true);
    fi_boot(false);
    CHECK(!fi_latched(FI_CAP_STUCK));
}

static void test_skipped_writes(void) {
    power_on();
    fi_note_flash_skipped();
    CHECK(fi_flash_skipped() == 1);
    fi_boot(false);
    CHECK(fi_flash_skipped() == 0);
}

int main(void) {
    test_once();
    test_once_is_one_operation();
    test_hot();
    test_duration();
    test_persistent();
    test_boot_faults();
    test_stopped_clock();
    test_refused();
    test_pattern();
    test_latch();
    test_skipped_writes();
    printf("fault_inject: %s\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
