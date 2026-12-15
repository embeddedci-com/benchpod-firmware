#include "capture_ramp.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    uint16_t samples[256];
    for (unsigned start = 0; start < 256; ++start) {
        for (unsigned i = 0; i < 256; ++i) {
            unsigned b = (start + i) & 255u;
            samples[i] = (uint16_t)((b << 8) | b);
        }
        assert(capture_ramp_bad_index(samples, 256) == -1);
        for (int i = 0; i < 256; ++i) {
            samples[i] ^= 0x100;
            assert(capture_ramp_bad_index(samples, 256) == i);
            samples[i] ^= 0x100;
        }
    }
    uint16_t wrap[] = {0xfefe, 0xffff, 0, 0x0101};
    assert(capture_ramp_bad_index(wrap, 4) == -1);
    wrap[2] = 0xffff; /* duplicate */
    assert(capture_ramp_bad_index(wrap, 4) == 2);
    wrap[2] = 0x0101; /* skipped zero */
    assert(capture_ramp_bad_index(wrap, 4) == 2);
    wrap[2] = 0x0100; /* arithmetic +257, wrong for the FPGA */
    assert(capture_ramp_bad_index(wrap, 4) == 2);
    puts("capture ramp passed");
}
