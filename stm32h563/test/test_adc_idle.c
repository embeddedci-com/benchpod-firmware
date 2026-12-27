/* adc_idle.h: the ADC's rate between captures. */
#include <stdio.h>
#include "../src/adc_idle.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main(void) {
    const uint32_t F = 60u;
    /* Slowed once the last capture is ADC_IDLE_AFTER_MS old, and only once. */
    CHECK(adc_idle_want(F, F, false, 100u, 100u) == 0u);
    CHECK(adc_idle_want(F, F, false, 104u, 100u) == 0u);
    CHECK(adc_idle_want(F, F, false, 105u, 100u) == ADC_IDLE_DIV);
    CHECK(adc_idle_want(ADC_IDLE_DIV, F, false, 9999u, 100u) == 0u);
    /* A capture at any other rate, or a rate not known (a new gateware image): slowed too. */
    CHECK(adc_idle_want(24000u, F, false, 200u, 100u) == ADC_IDLE_DIV);
    CHECK(adc_idle_want(0u, F, false, 200u, 100u) == ADC_IDLE_DIV);
    /* The loop: the full rate at once, also after a capture at a lower one. */
    CHECK(adc_idle_want(ADC_IDLE_DIV, F, true, 100u, 100u) == F);
    CHECK(adc_idle_want(24000u, F, true, 100u, 100u) == F);
    CHECK(adc_idle_want(0u, F, true, 100u, 100u) == F);
    CHECK(adc_idle_want(F, F, true, 9999u, 100u) == 0u);
    /* The millisecond counter wraps. */
    CHECK(adc_idle_want(F, F, false, 2u, 0xFFFFFFFEu) == 0u);
    CHECK(adc_idle_want(F, F, false, 3u, 0xFFFFFFFEu) == ADC_IDLE_DIV);
    CHECK(ADC_IDLE_DIV <= 65535u);   /* the wire field is 16 bits */
    if (!fails) printf("adc_idle: ok\n");
    return fails != 0;
}
