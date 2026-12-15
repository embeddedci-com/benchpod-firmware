#include "psram_timing.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(psram_limit(250000000, 9) == 43);
    assert(psram_limit(210000000, 9) == 35);
    assert(psram_limit(250000000, 4) == 64);
    assert(!psram_limit(0, 4));
    assert(!psram_limit(250000000, UINT32_MAX));
    assert(!psram_chunk(512, 0));
    for (uint32_t h = 210000000; h <= 250000000; h += 1000000) {
        for (uint32_t p = 0; p <= 255; ++p) {
            uint32_t n = psram_limit(h, p);
            if (p < 4 || p > 9) {
                assert(!n);
                continue;
            }
            assert(n && n <= 64);
            assert(psram_chunk(UINT32_MAX, n) == n);
            assert(psram_chunk(0, n) == 1);
            for (uint32_t req = 1; req <= 1024; ++req) {
                uint32_t b = psram_chunk(req, n);
                assert(b == (req < n ? req : n));
                assert((14 + 2*b) * (p+1) * 1000000u <= 4*h);
            }
        }
    }
    puts("PSRAM burst limits passed");
}
