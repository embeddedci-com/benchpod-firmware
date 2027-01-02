/* cap_crc.c: see cap_crc.h. */
#include "cap_crc.h"

#define OUT_OF_ORDER UINT32_MAX

static struct {
    uint32_t next;          /* the offset the next bytes must have */
    uint16_t run, want;
    bool     armed;         /* a capture writes it now */
    bool     known;         /* `want` is the FPGA's for the data there */
} s_r[2];

uint16_t cap_crc16(uint16_t crc, const uint8_t *p, uint32_t n) {
    while (n--) {
        uint8_t x = (uint8_t)((crc >> 8) ^ *p++);
        x ^= x >> 4;
        crc = (uint16_t)((crc << 8) ^ ((uint32_t)x << 12) ^ ((uint32_t)x << 5) ^ x);
    }
    return crc;
}

void cap_crc_arm(bool adc, bool la) {
    const bool on[2] = { adc, la };
    for (int r = 0; r < 2; r++) {
        s_r[r].armed = on[r];
        if (!on[r]) continue;
        s_r[r].known = false;
        s_r[r].next  = OUT_OF_ORDER;
    }
}

void cap_crc_set(uint16_t adc, uint16_t la) {
    const uint16_t v[2] = { adc, la };
    for (int r = 0; r < 2; r++)
        if (s_r[r].armed) { s_r[r].want = v[r]; s_r[r].known = true; s_r[r].armed = false; }
}

void cap_crc_feed(cap_crc_region_t r, uint32_t offset, const void *p, uint32_t n) {
    if (offset == 0u) { s_r[r].next = 0u; s_r[r].run = 0xFFFFu; }
    if (!s_r[r].known || offset != s_r[r].next) { s_r[r].next = OUT_OF_ORDER; return; }
    s_r[r].run = cap_crc16(s_r[r].run, (const uint8_t *)p, n);
    s_r[r].next += n;
}

bool cap_crc_known(cap_crc_region_t r) { return s_r[r].known; }

bool cap_crc_bad(cap_crc_region_t r, uint32_t total) {
    return s_r[r].known && total != 0u && s_r[r].next == total && s_r[r].run != s_r[r].want;
}
