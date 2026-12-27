/* adc_idle.h: the ADC's rate between captures. */
#include <stdio.h>
#include "../src/adc_idle.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main(void) {
    const uint32_t F = 60u;
    /* Slowed once the last capture is ADC_IDLE_AFTER_MS old, and only once. */
    CHECK(adc_idle_want(F, 0u, 100u, 100u) == 0u);
    CHECK(adc_idle_want(F, 0u, 104u, 100u) == 0u);
    CHECK(adc_idle_want(F, 0u, 105u, 100u) == ADC_IDLE_DIV);
    CHECK(adc_idle_want(ADC_IDLE_DIV, 0u, 9999u, 100u) == 0u);
    /* A capture at any other rate, or a rate not known (a new gateware image): slowed too. */
    CHECK(adc_idle_want(24000u, 0u, 200u, 100u) == ADC_IDLE_DIV);
    CHECK(adc_idle_want(0u, 0u, 200u, 100u) == ADC_IDLE_DIV);
    /* The loop: its rate at once, also after a capture at another one. */
    CHECK(adc_idle_want(ADC_IDLE_DIV, F, 100u, 100u) == F);
    CHECK(adc_idle_want(24000u, F, 100u, 100u) == F);
    CHECK(adc_idle_want(0u, F, 100u, 100u) == F);
    CHECK(adc_idle_want(F, F, 9999u, 100u) == 0u);
    /* What the loop needs: four conversions a tick, up to the full rate. */
    CHECK(adc_loop_div(true, true, 64u, F) == F);          /* the default tick, 640 kHz */
    CHECK(adc_loop_div(true, true, 8u, F) == F);
    CHECK(adc_loop_div(true, true, 1900u, F) == 238u);     /* 25 kHz tick: 100.8 kS/s */
    CHECK(adc_loop_div(true, true, 65535u, F) == 8193u);   /* 732 Hz tick: 2.9 kS/s */
    for (uint32_t t = 8u; t <= 65535u; t++) {
        const uint32_t d = adc_loop_div(true, true, t, F);
        CHECK(d >= F && d < ADC_IDLE_DIV);
        CHECK(d == F || 2u * d * ADC_LOOP_PER_TICK <= t + ADC_LOOP_TICK_CLK);
    }
    /* A fixed or sweep input, or no loop: it does not read the ADC, so the idle rate. */
    CHECK(adc_loop_div(true, false, 64u, F) == 0u);
    CHECK(adc_loop_div(false, true, 64u, F) == 0u);
    CHECK(adc_idle_want(F, adc_loop_div(true, false, 64u, F), 200u, 100u) == ADC_IDLE_DIV);
    CHECK(adc_idle_want(F, adc_loop_div(true, true, 1900u, F), 100u, 100u) == 238u);
    /* The millisecond counter wraps. */
    CHECK(adc_idle_want(F, 0u, 2u, 0xFFFFFFFEu) == 0u);
    CHECK(adc_idle_want(F, 0u, 3u, 0xFFFFFFFEu) == ADC_IDLE_DIV);
    CHECK(ADC_IDLE_DIV <= 65535u);   /* the wire field is 16 bits */
    if (!fails) printf("adc_idle: ok\n");
    return fails != 0;
}
