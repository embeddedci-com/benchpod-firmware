#pragma once
#include <stdint.h>

#define PSRAM_MAX_BURST 64u
#define QREAD_DUMMY 6u

/* APS6404L-SN Table 10. Reserve at least half of tCEM for software.
 * QPI read has 2 opcode + 6 address + 6 wait clocks, then 2 per byte.
 * Writes omit the wait clocks. Keep the shared flash bus at or below 50 MHz. */
static inline uint32_t psram_limit(uint32_t hclk, uint32_t presc)
{
    if (presc < 4u || presc > 9u) return 0;
    uint32_t hz = hclk / (presc + 1u);
    if (hz < 20000000u || hz > 50000000u) return 0;
    uint32_t bytes = (hz / 250000u - 8u - QREAD_DUMMY) / 2u;
    return bytes < PSRAM_MAX_BURST ? bytes : PSRAM_MAX_BURST;
}

static inline uint32_t psram_chunk(uint32_t requested, uint32_t limit)
{
    if (!requested) requested = 1;
    return requested < limit ? requested : limit;
}
