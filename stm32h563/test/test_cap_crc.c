/* cap_crc.c: the read-back's CRC against the FPGA's. */
#include "../src/cap_crc.h"
#include <stdio.h>
#include <string.h>

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint16_t slow(const uint8_t *p, unsigned n) {   /* bit by bit, as ice40/sim has it */
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*p++ << 8);
        for (int i = 0; i < 8; i++) c = (uint16_t)((c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1);
    }
    return c;
}

int main(void) {
    uint8_t d[1000];
    for (unsigned i = 0; i < sizeof d; i++) d[i] = (uint8_t)(i * 37u + (i >> 3));
    CHECK(cap_crc16(0xFFFF, (const uint8_t *)"123456789", 9) == 0x29B1);   /* the standard's check value */
    CHECK(cap_crc16(0xFFFF, d, sizeof d) == slow(d, sizeof d));
    const uint16_t a = slow(d, 1000), l = slow(d, 600);

    cap_crc_arm(true, true);                                   /* older gateware: never a verdict */
    cap_crc_feed(CAP_CRC_ADC, 0, d, 1000);
    CHECK(!cap_crc_bad(CAP_CRC_ADC, 1000));

    cap_crc_arm(true, true);
    cap_crc_set(a, l);
    for (unsigned o = 0; o < 1000; o += 250) cap_crc_feed(CAP_CRC_ADC, o, d + o, 250);
    cap_crc_feed(CAP_CRC_LA, 0, d, 600);
    CHECK(!cap_crc_bad(CAP_CRC_ADC, 1000));
    CHECK(!cap_crc_bad(CAP_CRC_LA, 600));
    CHECK(!cap_crc_bad(CAP_CRC_LA, 800));            /* not at its end yet */
    CHECK(!cap_crc_bad(CAP_CRC_LA, 0));

    d[432] ^= 0x10;                                  /* one wrong bit, on a second read from the start */
    for (unsigned o = 0; o < 1000; o += 250) cap_crc_feed(CAP_CRC_ADC, o, d + o, 250);
    CHECK(cap_crc_bad(CAP_CRC_ADC, 1000));
    cap_crc_feed(CAP_CRC_ADC, 500, d + 500, 500);    /* a resumed read-back: no verdict */
    CHECK(!cap_crc_bad(CAP_CRC_ADC, 1000));
    cap_crc_feed(CAP_CRC_LA, 0, d, 600);
    CHECK(cap_crc_bad(CAP_CRC_LA, 600));
    cap_crc_arm(true, true);                                   /* the next capture forgets it */
    CHECK(!cap_crc_bad(CAP_CRC_LA, 600));

    cap_crc_set(a, l);                               /* an ADC capture leaves the LA region's value alone */
    cap_crc_arm(true, false);
    cap_crc_set(0x1234, 0xFFFF);
    d[432] ^= 0x10;
    cap_crc_feed(CAP_CRC_LA, 0, d, 600);
    CHECK(!cap_crc_bad(CAP_CRC_LA, 600));
    d[3] ^= 1;
    cap_crc_feed(CAP_CRC_LA, 0, d, 600);
    CHECK(cap_crc_bad(CAP_CRC_LA, 600));
    cap_crc_feed(CAP_CRC_ADC, 0, d, 1000);
    CHECK(cap_crc_bad(CAP_CRC_ADC, 1000));

    printf("test_cap_crc: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
