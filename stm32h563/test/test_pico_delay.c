/* Exercise the production delay loop at every phase of the scheduler tick. */
#include "pico_compat.h"
#include "task.h"
#include <assert.h>
#include <stdio.h>

static uint64_t now, spun;
static uint32_t late;
static unsigned yields;

uint64_t time_us_64(void) { return now; }
void busy_wait_us(uint64_t us) { now += us; spun += us; }

void vTaskDelay(TickType_t ticks)
{
    assert(ticks && ticks <= 1000000u);
    assert(++yields < 5000);
    now += ticks * 1000u - now % 1000u + late;
}

static void check(uint64_t us, bool ms)
{
    const uint64_t start = now;
    spun = yields = 0;
    if (ms) sleep_min_ms((uint32_t)(us / 1000u));
    else sleep_us(us);
    assert(now - start >= us);
    if (us < (ms ? 1000u : 2000u)) {
        assert(!yields && spun == us);
    } else {
        assert(yields && spun <= 1000u);
        if (!late) assert(now - start <= us + 1u);
        else assert(!spun);
    }
}

int main(void)
{
    for (unsigned phase = 0; phase < 1000; phase++) {
        now = 4294967000ull + phase;
        check(1000, true);
        now = 4294967000ull + phase;
        check(2999, false);
        check(0, true);
        check(1500, false);
        check(2000, false);
    }
    check(UINT32_MAX * 1000ull, true);
    late = 3000;
    check(5000, true);
    puts("test_pico_delay: all passed");
}
