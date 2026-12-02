/* Host tests for vdd_sag.c: the 3.3 V sag record (levels, minimum, counts, the report after a reset). */
#include "vdd_sag.h"
#include <stdio.h>
#include <string.h>

static int g_fail, g_run;
#define CHECK(c) do { g_run++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static vdd_sag_t fresh(void) {
    vdd_sag_t r, prev;
    memset(&r, 0xA5, sizeof(r));   /* .noinit after power-on: random */
    CHECK(!vdd_sag_boot(&r, true, &prev));
    CHECK(prev.magic == 0);
    return r;
}

static void test_vrefint_to_mv(void) {
    CHECK(vdd_sag_mv(1500, 1500) == 3300);      /* the calibration condition itself */
    CHECK(vdd_sag_mv(1500, 1650) == 3000);      /* VREF+ down: the fixed VREFINT reads higher */
    CHECK(vdd_sag_mv(1500, 1793) == 2760);
    CHECK(vdd_sag_mv(0, 1500) == 0 && vdd_sag_mv(0xFFFF, 1500) == 0);   /* no calibration */
    CHECK(vdd_sag_mv(1500, 0) == 0 && vdd_sag_mv(1500, 4096) == 0);
    CHECK(vdd_sag_mv(1500, 1000) == 0);         /* 4950 mV: not VDD */
    CHECK(vdd_sag_mv(1500, 4095) == 0);         /* 1208 mV: not VDD */
}

static void test_levels(void) {
    CHECK(vdd_sag_level(0) == VDD_LEVEL_UNKNOWN);
    CHECK(vdd_sag_level(1) == VDD_LEVEL_LOW && vdd_sag_level(2999) == VDD_LEVEL_LOW);
    CHECK(vdd_sag_level(3000) == VDD_LEVEL_MARGINAL && vdd_sag_level(3049) == VDD_LEVEL_MARGINAL);
    CHECK(vdd_sag_level(3050) == VDD_LEVEL_OK && vdd_sag_level(3300) == VDD_LEVEL_OK);
}

static void test_minimum_is_the_lowest_reading(void) {
    vdd_sag_t r = fresh();
    CHECK(r.min_mv == 0);
    vdd_sag_step(&r, false, 0, 1);       /* no reading taken */
    CHECK(r.min_mv == 0);
    vdd_sag_step(&r, false, 3290, 2);
    vdd_sag_step(&r, false, 3310, 3);
    vdd_sag_step(&r, false, 0, 4);
    CHECK(r.min_mv == 3290 && r.sags == 0);
    vdd_sag_step(&r, false, 3020, 5);    /* marginal: the minimum moves, no sag */
    CHECK(r.min_mv == 3020 && r.sags == 0 && !r.low);
}

static void test_reading_starts_a_sag_with_hysteresis(void) {
    vdd_sag_t r = fresh();
    vdd_sag_step(&r, false, 2990, 1000);
    CHECK(r.sags == 1 && r.low && !r.pvd && r.pvd_trips == 0 && r.last_ms == 1000 && r.sag_mv == 2990);
    vdd_sag_step(&r, false, 3030, 1010);   /* in the band: still the same sag */
    vdd_sag_step(&r, false, 2950, 1020);
    vdd_sag_step(&r, false, 0, 1030);
    CHECK(r.sags == 1 && r.low && r.sag_mv == 2950 && r.last_ms == 1000);
    vdd_sag_step(&r, false, 3050, 1040);
    CHECK(!r.low && r.sag_mv == 2950 && r.min_mv == 2950);
    vdd_sag_step(&r, false, 2980, 5000);   /* a second one starts its own numbers */
    CHECK(r.sags == 2 && r.last_ms == 5000 && r.sag_mv == 2980 && r.min_mv == 2950);
}

static void test_short_dip_has_no_voltage(void) {
    vdd_sag_t r = fresh();
    vdd_sag_note_pvd(&r, 500);
    CHECK(r.sags == 1 && r.low && r.pvd && r.pvd_trips == 1);
    vdd_sag_step(&r, false, 0, 501);       /* not over without a fresh reading */
    CHECK(r.low);
    vdd_sag_step(&r, false, 3290, 502);    /* back to normal: that is not the depth of the sag */
    CHECK(!r.low && r.sags == 1 && r.sag_mv == 0 && r.min_mv == 3290);
}

static void test_chatter_is_one_sag(void) {
    vdd_sag_t r = fresh();
    for (uint32_t i = 0; i < 5; i++) vdd_sag_note_pvd(&r, 100 + i);
    CHECK(r.sags == 1 && r.pvd_trips == 5 && r.last_ms == 100);
    vdd_sag_step(&r, true, 3200, 110);     /* the PVD still low keeps it going */
    CHECK(r.low && r.pvd_trips == 5);
    vdd_sag_step(&r, false, 3200, 120);
    CHECK(!r.low);
    vdd_sag_note_pvd(&r, 200);
    CHECK(r.sags == 2 && r.pvd_trips == 6);
}

static void test_pvd_low_without_an_interrupt(void) {
    vdd_sag_t r = fresh();
    vdd_sag_step(&r, true, 0, 10);         /* low before the interrupt was on */
    vdd_sag_step(&r, true, 2700, 20);
    CHECK(r.sags == 1 && r.pvd_trips == 1 && r.pvd && r.sag_mv == 2700);
}

static void test_no_adc_still_ends_a_sag(void) {
    vdd_sag_t r = fresh();
    vdd_sag_note_pvd(&r, 0xFFFFFF00u);     /* across the tick wrap */
    vdd_sag_step(&r, false, 0, 0xFFFFFF00u + VDD_SAG_NO_ADC_MS - 1u);
    CHECK(r.low);
    vdd_sag_step(&r, false, 0, 0xFFFFFF00u + VDD_SAG_NO_ADC_MS);
    CHECK(!r.low && r.sags == 1);
}

static void test_input_voltage_belongs_to_its_sag(void) {
    vdd_sag_t r = fresh();
    vdd_sag_note_pvd(&r, 1);
    vdd_sag_note_vin(&r, 1, 4400);
    CHECK(r.vin_mv == 4400);
    vdd_sag_step(&r, false, 3300, 2);
    vdd_sag_note_pvd(&r, 3);               /* a newer sag: the old voltage is gone, a late one ignored */
    CHECK(r.vin_mv == 0);
    vdd_sag_note_vin(&r, 1, 4500);
    CHECK(r.vin_mv == 0);
}

static void test_brownout_after_reset(void) {
    vdd_sag_t r = fresh(), prev;
    vdd_sag_step(&r, false, 3290, 1000);
    vdd_sag_note_pvd(&r, 7000);
    vdd_sag_step(&r, true, 2650, 7001);
    vdd_sag_note_vin(&r, 1, 4100);
    CHECK(vdd_sag_boot(&r, true, &prev));  /* the BOR flag, and the record survived */
    CHECK(prev.sags == 1 && prev.low && prev.pvd && prev.min_mv == 2650 && prev.sag_mv == 2650 &&
          prev.vin_mv == 4100 && prev.last_ms == 7000);
    CHECK(r.brownouts == 1 && r.sags == 0 && r.min_mv == 0 && !r.low && r.pvd_trips == 0);
    /* A second brown-out adds up, a software reset in between keeps the count. */
    CHECK(!vdd_sag_boot(&r, false, &prev));
    CHECK(prev.magic != 0 && r.brownouts == 1);
    CHECK(vdd_sag_boot(&r, true, &prev) && r.brownouts == 2);
}

static void test_the_interrupt_alone_is_enough(void) {
    vdd_sag_t r = fresh(), prev;
    vdd_sag_note_pvd(&r, 42);              /* reset before any poll: the record must be sealed */
    CHECK(vdd_sag_boot(&r, true, &prev));
    CHECK(prev.sags == 1 && prev.pvd && prev.low && prev.sag_mv == 0);
}

static void test_lost_or_damaged_record_is_a_power_on(void) {
    vdd_sag_t r = fresh(), prev;
    CHECK(vdd_sag_boot(&r, true, &prev));
    for (size_t bit = 0; bit < sizeof(r) * 8u; bit++) {   /* any single lost bit is noticed */
        vdd_sag_t d = r;
        ((uint8_t *)&d)[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        if (vdd_sag_boot(&d, true, &prev) || prev.magic != 0 || d.brownouts != 0) { CHECK(0); break; }
    }
    memset(&r, 0, sizeof(r));
    CHECK(!vdd_sag_boot(&r, true, &prev));
    memset(&r, 0xFF, sizeof(r));
    CHECK(!vdd_sag_boot(&r, false, &prev) && r.brownouts == 0);
}

static const char *json(const vdd_sag_t *r, const vdd_sag_t *prev, bool bo, uint32_t now) {
    static char b[512];
    bp_emit_t e;
    bp_emit_init(&e, b, sizeof(b));
    vdd_sag_emit(&e, r, prev, bo, now);
    CHECK(bp_emit_ok(&e));
    return b;
}

static void test_json(void) {
    vdd_sag_t r = fresh(), prev;
    memset(&prev, 0, sizeof(prev));
    CHECK(strcmp(json(&r, &prev, false, 0),
                 "\"vdd\":{\"min_mv\":null,\"low\":false,\"sags\":0,"
                 "\"brownout\":false,\"brownouts\":0,\"prev\":null}") == 0);
    vdd_sag_note_pvd(&r, 7000);
    vdd_sag_step(&r, true, 2650, 7001);
    vdd_sag_note_vin(&r, 1, 4100);
    bool bo = vdd_sag_boot(&r, true, &prev);
    vdd_sag_step(&r, false, 3290, 10);
    vdd_sag_note_pvd(&r, 1000);
    vdd_sag_step(&r, false, 3295, 1001);
    const char *want =
        "\"vdd\":{\"min_mv\":3290,\"low\":false,\"sags\":1,\"sag_mv\":null,\"sag_vin_mv\":null,"
        "\"sag_pvd\":true,\"sag_s_ago\":4,\"brownout\":true,\"brownouts\":1,"
        "\"prev\":{\"min_mv\":2650,\"low\":true,\"sags\":1,\"sag_mv\":2650,\"sag_vin_mv\":4100,"
        "\"sag_pvd\":true,\"sag_uptime_s\":7}}";
    CHECK(strcmp(json(&r, &prev, bo, 5900), want) == 0);
}

int main(void) {
    test_vrefint_to_mv();
    test_levels();
    test_minimum_is_the_lowest_reading();
    test_reading_starts_a_sag_with_hysteresis();
    test_short_dip_has_no_voltage();
    test_chatter_is_one_sag();
    test_pvd_low_without_an_interrupt();
    test_no_adc_still_ends_a_sag();
    test_input_voltage_belongs_to_its_sag();
    test_brownout_after_reset();
    test_the_interrupt_alone_is_enough();
    test_lost_or_damaged_record_is_a_power_on();
    test_json();
    printf("test_vdd_sag: %d checks, %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
