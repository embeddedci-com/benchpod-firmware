/*
 * test_can_fault.c — the can_fault rule table (src/can_fault.c): matching, skip and corrupt,
 * count and every, the counters, and the table limits.
 */
#include <stdio.h>
#include <string.h>

#include "can_fault.h"

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static can_frame_t frame(uint32_t id, bool ext, uint8_t dlc)
{
    can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id; f.ext = ext; f.dlc = dlc;
    for (unsigned i = 0; i < dlc; i++) f.data[i] = (uint8_t)(0x10 + i);
    return f;
}

static can_fault_rule_t rule(uint32_t id, int action)
{
    can_fault_rule_t r = { .id = id, .mask = 0xFFFFFFFFu, .action = (uint8_t)action, .xor_ = 0xFF, .every = 1 };
    return r;
}

/* bench B1: corrupt byte 7 xor 1 count 3 on 10 replies, then skip every 2 */
static void test_corrupt_count_and_skip_every(void)
{
    can_fault_tab_t t;
    can_fault_clear(&t);
    can_frame_t f = frame(0x100, false, 8), out;
    CHECK(can_fault_tx(&t, &f, &out) == 0, "no rules: nothing");
    can_fault_rule_t r = rule(0x100, CAN_FAULT_CORRUPT);
    r.byte = 7; r.xor_ = 1; r.count = 3;
    CHECK(can_fault_add(&t, &r) == 0, "add");
    int corrupted = 0;
    for (int i = 0; i < 10; i++) {
        memset(&out, 0, sizeof(out));
        const int a = can_fault_tx(&t, &f, &out);
        if (a == 2) {
            corrupted++;
            CHECK(out.data[7] == (uint8_t)(0x17 ^ 1) && !memcmp(out.data, f.data, 7) && out.id == 0x100 && out.dlc == 8, "byte 7 only");
        } else CHECK(a == 0, "intact after the count: %d", a);
    }
    CHECK(corrupted == 3, "3 corrupted: %d", corrupted);
    CHECK(t.r[0].matched == 10 && t.r[0].applied == 3, "counters %u %u", t.r[0].matched, t.r[0].applied);
    CHECK(f.data[7] == 0x17, "the caller's frame is not changed");

    can_fault_clear(&t);
    r = rule(0x100, CAN_FAULT_SKIP); r.every = 2;
    can_fault_add(&t, &r);
    int skipped = 0;
    for (int i = 0; i < 10; i++) skipped += can_fault_tx(&t, &f, &out) == 1;
    CHECK(skipped == 5 && t.r[0].matched == 10 && t.r[0].applied == 5, "skip every 2: %d", skipped);
}

static void test_matching(void)
{
    can_fault_tab_t t;
    can_fault_clear(&t);
    can_fault_rule_t r = rule(0x100, CAN_FAULT_SKIP);
    can_fault_add(&t, &r);
    can_frame_t out, a = frame(0x101, false, 2), b = frame(0x100, true, 2);
    CHECK(can_fault_tx(&t, &a, &out) == 0 && can_fault_tx(&t, &b, &out) == 0 && t.r[0].matched == 0, "other id, ext frame");
    can_fault_clear(&t);
    r = rule(0x100, CAN_FAULT_SKIP); r.mask = 0x7F0;   /* 0x100..0x10F */
    can_fault_add(&t, &r);
    CHECK(can_fault_tx(&t, &a, &out) == 1, "masked match");
    /* corrupt past the frame's length, or a remote frame: matched, not applied */
    can_fault_clear(&t);
    r = rule(0x101, CAN_FAULT_CORRUPT); r.byte = 5;
    can_fault_add(&t, &r);
    CHECK(can_fault_tx(&t, &a, &out) == 0 && t.r[0].matched == 1 && t.r[0].applied == 0, "short frame");
    /* two rules: both count, the first that applies decides */
    can_fault_clear(&t);
    r = rule(0x101, CAN_FAULT_CORRUPT); r.byte = 0;
    can_fault_rule_t s = rule(0x101, CAN_FAULT_SKIP);
    can_fault_add(&t, &r); can_fault_add(&t, &s);
    CHECK(can_fault_tx(&t, &a, &out) == 2 && t.r[0].applied == 1 && t.r[1].matched == 1 && t.r[1].applied == 0, "first wins");
}

static void test_limits(void)
{
    can_fault_tab_t t;
    can_fault_clear(&t);
    can_fault_rule_t r = rule(1, CAN_FAULT_SKIP);
    for (unsigned i = 0; i < CAN_FAULT_MAX; i++) CHECK(can_fault_add(&t, &r) == (int)i, "slot %u", i);
    CHECK(can_fault_add(&t, &r) == -1 && t.n == CAN_FAULT_MAX, "full");
    CHECK(can_fault_remove(&t, 2) == 0 && t.n == CAN_FAULT_MAX - 1 && !t.r[2].action, "remove slot 2");
    CHECK(can_fault_remove(&t, 2) == -1 && can_fault_remove(&t, CAN_FAULT_MAX) == -1, "a free or bad slot");
    CHECK(can_fault_add(&t, &r) == 2, "the free slot is reused");
    can_fault_clear(&t);
    can_fault_rule_t c = rule(1, CAN_FAULT_CORRUPT), x = rule(1, CAN_FAULT_SKIP);
    x.ext = true;
    can_fault_add(&t, &r); can_fault_add(&t, &c); can_fault_add(&t, &x); can_fault_add(&t, &r);
    CHECK(can_fault_remove_match(&t, 1, false, CAN_FAULT_SKIP) == 1 && t.n == 3 && t.r[0].action == CAN_FAULT_SKIP && !t.r[3].action &&
          t.r[1].action == CAN_FAULT_CORRUPT && t.r[2].ext, "remove by match: the newest std skip (slot 3), not the one before it");
    CHECK(can_fault_remove_match(&t, 1, false, CAN_FAULT_SKIP) == 1 && t.n == 2 && !t.r[0].action, "then the older one");
    CHECK(can_fault_remove_match(&t, 1, false, CAN_FAULT_SKIP) == 0 && t.n == 2, "none left");
    /* L6: a rule the user added before a fault set's switch-on stays after its switch-off, even when the set's
       rule took a lower (freed) slot */
    can_fault_clear(&t);
    can_fault_add(&t, &c); can_fault_add(&t, &r);   /* slot 1: the user's */
    can_fault_remove(&t, 0);
    CHECK(can_fault_add(&t, &r) == 0, "the set's rule in slot 0");
    CHECK(can_fault_remove_match(&t, 1, false, CAN_FAULT_SKIP) == 1 && !t.r[0].action && t.r[1].action == CAN_FAULT_SKIP,
          "the switch-off removed the set's rule (slot 0), the user's (slot 1) stays");
    can_fault_clear(&t);
    r.action = 0;   CHECK(can_fault_add(&t, &r) == -2, "no action");
    r.action = CAN_FAULT_CORRUPT; r.byte = 64; CHECK(can_fault_add(&t, &r) == -2, "byte 64");
    r.byte = 0; r.every = 0; CHECK(can_fault_add(&t, &r) == -2, "every 0");
    CHECK(t.n == 0, "nothing added");
    CHECK(!strcmp(can_fault_names[CAN_FAULT_SKIP], "skip") && !strcmp(can_fault_names[CAN_FAULT_CORRUPT], "corrupt"), "names");
}

int main(void)
{
    test_corrupt_count_and_skip_every();
    test_matching();
    test_limits();
    if (fails) { printf("test_can_fault: %d FAILED\n", fails); return 1; }
    printf("test_can_fault: all checks passed\n");
    return 0;
}
