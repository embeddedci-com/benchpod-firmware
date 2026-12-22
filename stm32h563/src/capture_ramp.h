#pragma once
#include <stdint.h>

/* top_v2.v drives {adc_test_c, adc_test_c}. Both bytes roll over together
 * (FFFF -> 0000). The starting phase varies across captures. */
static inline int capture_ramp_bad_index(const uint16_t *samples, int n)
{
    if (n <= 0) return -1;
    uint8_t expected = (uint8_t)samples[0];
    for (int i = 0; i < n; ++i, ++expected) {
        if (samples[i] != expected * 0x0101u) return i;
    }
    return -1;
}
