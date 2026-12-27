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
    /* A slow capture during a loop: the ADC keeps the loop's rate, and the capture's period is exact. */
    CHECK(adc_decim_for(24000u, F, F) == 400u);            /* 1 kS/s at the default tick */
    CHECK(adc_decim_for(24000u, 238u, F) == 120u);         /* 200-clock conversions */
    CHECK(adc_decim_for(60u, F, F) == 1u && adc_decim_for(240u, 8193u, F) == 1u);
    CHECK(adc_decim_for(24000u, 0u, F) == 1u);             /* no loop: the capture alone sets the rate */
    CHECK(adc_decim_period(100u, F, F) == 100u);           /* 240 kS/s asked: not halved for the loop */
    CHECK(adc_decim_for(150u, F, F) == 2u);                /* 75-clock conversions */
    CHECK(adc_decim_period(23993u, F, F) != 23993u);       /* a prime */
    for (uint32_t lt = 0; lt < 6u; lt++) {
        const uint32_t ticks[6] = { 8u, 64u, 500u, 1900u, 20000u, 65535u };
        const uint32_t ld = adc_loop_div(true, true, ticks[lt], F);
        for (uint32_t p = 54u; p <= 65535u; p++) {
            const uint32_t q = adc_decim_period(p, ld, F), n = adc_decim_for(q, ld, F);
            CHECK(q >= 54u && q <= 65535u && n >= 1u && n <= ADC_DECIM_MAX && q % n == 0u);
            CHECK((q > p ? q - p : p - q) * 100u <= p);
            CHECK(adc_decim_period(q, ld, F) == q);        /* what was reported is what runs */
            if (p <= ld) { CHECK(q == p && n == 1u); continue; }
            CHECK(q / n >= F && q / n < 2u * ld);          /* never below half the wanted rate */
            if (p >= 2u * ld) CHECK(2u * (q / n) <= 3u * ld);
        }
    }
    /* What the commands leave the ADC doing, and a failed one: not known, so it is sent again. */
    {
        adc_idle_t s = { .div = 60u };
        const uint8_t cap[10] = { 5, 0, 0, 0xF0, 0x00 }, la[10] = { 0, 0, 0, 0x70, 0x17, 5 };
        const uint8_t rate[2] = { 0x60, 0xEA }, skip[2] = { 0x8F, 0x01 }, none[2] = { 0, 0 };
        const uint8_t loop[8] = { 0, 0, 0, 0, 0, 0, 0x6C, 0x07 }, src[5] = { 1 };
        adc_idle_note(&s, CMD_CAPTURE, cap, 10u, true, 7u);
        CHECK(s.div == 240u && s.used_ms == 7u);
        adc_idle_note(&s, CMD_CAPTURE, la, 10u, true, 9u);          /* LA only: the ADC is left alone */
        CHECK(s.div == 240u && s.used_ms == 7u);
        adc_idle_note(&s, CMD_ADC_RATE, rate, 2u, true, 9u);
        CHECK(s.div == ADC_IDLE_DIV && s.used_ms == 7u);
        adc_idle_note(&s, CMD_ADC_RATE, rate, 2u, false, 9u);
        CHECK(s.div == 0u && adc_idle_want(s.div, 0u, 100u, s.used_ms) == ADC_IDLE_DIV);
        adc_idle_note(&s, CMD_CAPTURE, cap, 10u, false, 9u);
        CHECK(s.div == 0u && s.used_ms == 9u);
        adc_idle_note(&s, CMD_ADC_DECIM, skip, 2u, true, 9u);
        CHECK(s.skip == 399u);
        adc_idle_note(&s, CMD_ADC_DECIM, none, 2u, false, 9u);
        CHECK(s.skip != 0u && s.skip != 399u && s.skip >= ADC_DECIM_MAX);   /* equals no skip: sent again */
        adc_idle_note(&s, CMD_ADC_DECIM, none, 2u, true, 9u);
        CHECK(s.skip == 0u);
        adc_idle_note(&s, CMD_START_DAC_LOOP, loop, 8u, true, 9u);
        CHECK(s.loop && s.loop_src == 0u && s.loop_tick == 1900u);
        adc_idle_note(&s, CMD_DAC_LOOP_SRC, src, 5u, false, 9u);    /* may still read the ADC */
        CHECK(s.loop_src == 0u);
        adc_idle_note(&s, CMD_DAC_LOOP_SRC, src, 5u, true, 9u);
        CHECK(s.loop_src == 1u);
        adc_idle_note(&s, CMD_STOP_DAC, NULL, 0u, false, 9u);
        CHECK(s.loop);
        adc_idle_note(&s, CMD_STOP_DAC, NULL, 0u, true, 9u);
        CHECK(!s.loop);
    }
    /* The rates users ask for during the default loop: it keeps 2/3 of 400 kS/s or more. */
    {
        const uint32_t hz[] = { 1000, 2048, 8000, 10000, 11025, 16000, 22050, 32000, 44100, 48000, 50000, 96000,
                                100000, 128000, 192000, 200000 };
        for (size_t i = 0; i < sizeof hz / sizeof hz[0]; i++) {
            const uint32_t p = (24000000u + hz[i] / 2u) / hz[i], q = adc_decim_period(p, F, F);
            CHECK(3u * F * adc_decim_for(q, F, F) >= 2u * q);
        }
    }
    /* The millisecond counter wraps. */
    CHECK(adc_idle_want(F, 0u, 2u, 0xFFFFFFFEu) == 0u);
    CHECK(adc_idle_want(F, 0u, 3u, 0xFFFFFFFEu) == ADC_IDLE_DIV);
    CHECK(ADC_IDLE_DIV <= 65535u);   /* the wire field is 16 bits */
    if (!fails) printf("adc_idle: ok\n");
    return fails != 0;
}
