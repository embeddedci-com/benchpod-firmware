/* Host unit test for the clock arithmetic (time_math.h): the 64-bit microsecond count around a
   TIM2 wrap whose interrupt has not run, the tick offset, and the cycle-counter accumulator. */
#include "time_math.h"

#include <stdio.h>

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

/* A fake TIM2: the true time is `t` microseconds; the update interrupt (hi++) runs only when
   isr_enabled, else the wrap stays pending in the flag, like PRIMASK set on the real chip. */
typedef struct { uint64_t t; uint32_t hi; bool uif; bool isr_enabled; } fake_t;

static void fake_advance(fake_t *f, uint64_t us)
{
    while (us) {
        uint32_t lo = (uint32_t)f->t;
        uint64_t to_wrap = 0x100000000ull - lo;
        uint64_t step = us < to_wrap ? us : to_wrap;
        f->t += step; us -= step;
        if ((uint32_t)f->t == 0u) {   /* wrapped */
            f->uif = true;
            if (f->isr_enabled) { f->hi++; f->uif = false; }
        }
    }
}

static uint64_t fake_read(const fake_t *f)
{
    return time_ext_us64(f->hi, (uint32_t)f->t, f->uif);
}

static void test_wrap_with_irq_masked(void)
{
    fake_t f = { .t = 0xFFFFFF00u, .hi = 0, .uif = false, .isr_enabled = false };
    uint64_t prev = fake_read(&f);
    CHECK(prev == 0xFFFFFF00ull);
    /* Step across the wrap with the interrupt held off: the reading keeps climbing. */
    for (int i = 0; i < 1000; i++) {
        fake_advance(&f, 1);
        uint64_t now = fake_read(&f);
        CHECK(now == f.t);
        CHECK(now >= prev);
        prev = now;
    }
    /* The interrupt finally runs: same value as before it. */
    uint64_t before = fake_read(&f);
    f.hi++; f.uif = false;
    CHECK(fake_read(&f) == before);
}

static void test_high_lo_with_flag(void)
{
    /* The flag set while lo is still high: the wrap came after the counter was read. */
    CHECK(time_ext_us64(5u, 0xFFFFFFF0u, true) == ((5ull << 32) | 0xFFFFFFF0u));
    CHECK(time_ext_us64(5u, 0x00000010u, true) == ((6ull << 32) | 0x10u));
    CHECK(time_ext_us64(5u, 0x00000010u, false) == ((5ull << 32) | 0x10u));
    /* The half-way split is the boundary. */
    CHECK(time_ext_us64(1u, 0x7FFFFFFFu, true) == ((2ull << 32) | 0x7FFFFFFFu));
    CHECK(time_ext_us64(1u, 0x80000000u, true) == ((1ull << 32) | 0x80000000u));
}

static void test_long_run_monotonic(void)
{
    fake_t f = { .isr_enabled = true };
    uint64_t prev = 0;
    for (int i = 0; i < 20000; i++) {
        f.isr_enabled = (i % 7) != 0;          /* the interrupt is sometimes late */
        fake_advance(&f, 1000000ull * 3 + (uint64_t)i * 997u);
        uint64_t now = fake_read(&f);
        CHECK(now >= prev);
        prev = now;
        if (!f.isr_enabled && f.uif) { f.hi++; f.uif = false; }   /* it runs eventually */
    }
}

static void test_tick(void)
{
    CHECK(tick_ms_from_us(1234567ull, 0) == 1234u);
    /* The switch is continuous: the offset makes the next tick the cycle counter's plus elapsed. */
    uint32_t off = tick_offset_ms(5000u, 4200000ull);   /* 4200 ms of us clock, 5000 ms of ticks */
    CHECK(tick_ms_from_us(4200000ull, off) == 5000u);
    CHECK(tick_ms_from_us(4260000ull, off) == 5060u);
    /* A gap far beyond the 17 s of a 250 MHz cycle counter: no time lost. */
    CHECK(tick_ms_from_us(4200000ull + 3600ull * 1000000ull, off) == 5000u + 3600000u);
    /* 32-bit ms wrap, like any HAL tick. */
    CHECK(tick_ms_from_us(0x100000000ull * 1000ull + 7000ull, 0) == 7u);
    CHECK(tick_ms_from_us(10000ull, 0xFFFFFFFFu - 4u) == 5u);
}

static void test_dwt(void)
{
    dwt_tick_t t = {0};
    uint32_t cpm = 250000u;                          /* 250 MHz */
    CHECK(dwt_tick_advance(&t, 250000u, cpm) == 1u);
    CHECK(dwt_tick_advance(&t, 250000u + 125000u, cpm) == 1u);
    CHECK(dwt_tick_advance(&t, 250000u + 250000u, cpm) == 2u);
    /* Across the counter's own wrap, called often: exact. */
    t = (dwt_tick_t){ .last_cyc = 0xFFFFF000u };
    CHECK(dwt_tick_advance(&t, 0x00001000u, cpm) == 0x2000u / cpm);   /* 8192 cycles: 0 ms */
    uint32_t ms = t.ms;
    CHECK(dwt_tick_advance(&t, 0x00001000u + 250000u * 10u, cpm) == ms + 10u);
    /* Just under a wrap since the last read, plus a nearly full ms carried in. */
    t = (dwt_tick_t){ .last_cyc = 1000u, .rem = cpm - 1u };
    uint64_t total = (uint64_t)UINT32_MAX + cpm - 1u;
    CHECK(dwt_tick_advance(&t, 999u, cpm) == total / cpm);
    CHECK(t.rem == total % cpm);
    /* The documented limit: a gap over one counter wrap (2^32 cycles = ~17 s) loses whole wraps. */
    t = (dwt_tick_t){0};
    uint32_t got = dwt_tick_advance(&t, 100u, cpm);  /* 2^32 + 100 cycles elapsed, seen as 100 */
    CHECK(got == 0u);
}

int main(void)
{
    test_wrap_with_irq_masked();
    test_high_lo_with_flag();
    test_long_run_monotonic();
    test_tick();
    test_dwt();
    printf(fails ? "test_time_math: %d FAILED\n" : "test_time_math: all passed\n", fails);
    return fails ? 1 : 0;
}
