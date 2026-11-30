/* Host unit test for module_eeprom: the analog module's ID header round-trips, a blank or
   damaged chip is told apart, a later layout with a longer header still reads, and writes are
   split at page boundaries and kept out of the header area. */
#include "module_eeprom.h"
#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { \
        printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

int main(void)
{
    uint8_t hdr[64];
    module_id_t id = { 0 }, out;

    /* CRC-16/CCITT-FALSE check value. */
    CHECK(module_ee_crc16((const uint8_t *)"123456789", 9, 0xFFFFu) == 0x29B1u, "crc check value");
    CHECK(module_ee_crc16((const uint8_t *)"56789", 5, module_ee_crc16((const uint8_t *)"1234", 4, 0xFFFFu))
          == 0x29B1u, "crc in pieces");

    /* Round trip. */
    id.type = MOD_TYPE_ANALOG; id.rev_major = 1; id.rev_minor = 2;
    strcpy(id.serial, "AM-000123");
    id.cal_len = 300; id.cal_crc = 0xBEEF;
    memset(hdr, 0xFF, sizeof(hdr));
    module_ee_encode(&id, hdr);
    CHECK(memcmp(hdr, "BPMD", 4) == 0 && hdr[4] == 1 && hdr[5] == 32, "magic, version, length");
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_OK, "decode");
    CHECK(out.version == 1 && out.type == MOD_TYPE_ANALOG && out.rev_major == 1 && out.rev_minor == 2,
          "fields");
    CHECK(strcmp(out.serial, "AM-000123") == 0, "serial '%s'", out.serial);
    CHECK(out.cal_len == 300 && out.cal_crc == 0xBEEF, "cal fields");
    CHECK(hdr[26] == 0x2C && hdr[27] == 0x01, "little endian cal_len");

    /* A 16-character serial has no NUL in the chip but one in the struct. */
    strcpy(id.serial, "0123456789ABCDEF");
    module_ee_encode(&id, hdr);
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_OK && strcmp(out.serial, "0123456789ABCDEF") == 0,
          "full-length serial");

    /* Blank, wrong magic, flipped bit, short read. */
    memset(hdr, 0xFF, sizeof(hdr));
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_BLANK, "blank chip");
    module_ee_encode(&id, hdr);
    hdr[0] = 'X';
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_BAD_MAGIC, "bad magic");
    module_ee_encode(&id, hdr);
    hdr[12] ^= 0x01;
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_BAD_CRC, "flipped serial bit");
    module_ee_encode(&id, hdr);
    CHECK(module_ee_decode(hdr, 31, &out) == MOD_EE_BAD_LEN, "short read");
    hdr[5] = 16;
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_BAD_LEN, "header length below 32");

    /* A later layout: 48-byte header, new fields after byte 29, CRC in its last two bytes. */
    module_ee_encode(&id, hdr);
    hdr[4] = 2; hdr[5] = 48;
    memset(hdr + 30, 0xA5, 16);
    uint16_t c = module_ee_crc16(hdr, 46, 0xFFFFu);
    hdr[46] = (uint8_t)c; hdr[47] = (uint8_t)(c >> 8);
    CHECK(module_ee_decode(hdr, 64, &out) == MOD_EE_OK && out.version == 2 && out.rev_minor == 2,
          "version 2 header still reads");
    CHECK(module_ee_decode(hdr, 32, &out) == MOD_EE_BAD_LEN, "longer header than was read");

    /* Page split. */
    CHECK(module_ee_chunk(0x100, 100) == 32, "page-aligned");
    CHECK(module_ee_chunk(0x10F, 100) == 17, "mid-page");
    CHECK(module_ee_chunk(0x10F, 5) == 5, "fits");
    CHECK(module_ee_chunk(0x11F, 1) == 1, "last byte of a page");

    /* The calibration blob: magic, version, length, then the record as is. */
    {
        uint8_t rec[116], back[116], blob[200];
        for (unsigned i = 0; i < sizeof(rec); i++) rec[i] = (uint8_t)(i * 7 + 3);
        size_t n = module_ee_cal_encode(rec, sizeof(rec), 2, blob, sizeof(blob));
        CHECK(n == MOD_EE_CAL_HDR + sizeof(rec), "blob length %u", (unsigned)n);
        CHECK(blob[0] == 'A' && blob[1] == 'C' && blob[2] == 'A' && blob[3] == 'L', "blob magic");
        CHECK(blob[4] == 2 && blob[5] == 0 && blob[6] == 116 && blob[7] == 0, "blob version and length");
        memset(back, 0, sizeof(back));
        CHECK(module_ee_cal_decode(blob, n, 2, back, sizeof(back)) == 0 && memcmp(rec, back, sizeof(rec)) == 0,
              "blob round trip");
        CHECK(module_ee_cal_decode(blob, n, 3, back, sizeof(back)) != 0, "another record version");
        CHECK(module_ee_cal_decode(blob, n, 2, back, 32) != 0, "another record length");
        CHECK(module_ee_cal_decode(blob, n - 1, 2, back, sizeof(back)) != 0, "a short blob");
        blob[0] ^= 1;
        CHECK(module_ee_cal_decode(blob, n, 2, back, sizeof(back)) != 0, "bad magic");
        CHECK(module_ee_cal_encode(rec, sizeof(rec), 2, blob, 100) == 0, "does not fit");
    }

    /* Raw writes stay in the calibration area. */
    CHECK(module_ee_raw_write_ok(MOD_EE_CAL_ADDR, 32), "cal start");
    CHECK(module_ee_raw_write_ok(MOD_EE_SIZE - 1, 1), "last byte");
    CHECK(!module_ee_raw_write_ok(0, 32), "header");
    CHECK(!module_ee_raw_write_ok(MOD_EE_CAL_ADDR - 1, 2), "straddles into the header area");
    CHECK(!module_ee_raw_write_ok(MOD_EE_SIZE - 1, 2), "past the end");
    CHECK(!module_ee_raw_write_ok(MOD_EE_CAL_ADDR, 0), "empty");

    CHECK(strcmp(module_ee_result_str(MOD_EE_BLANK), "blank") == 0, "result string");
    CHECK(strcmp(module_ee_type_str(MOD_TYPE_ANALOG), "analog") == 0 &&
          strcmp(module_ee_type_str(7), "unknown") == 0, "type string");

    /* The ADC low range (K5) from analog module 3.4 on, and only from a decoded header. */
    {
        static const struct { uint8_t major, minor; bool low; } revs[] = {
            { 3, 3, false }, { 3, 4, true }, { 3, 5, true }, { 2, 9, false }, { 4, 0, true }, { 0, 0, false },
        };
        module_id_t m = { 0 };
        m.type = MOD_TYPE_ANALOG;
        for (unsigned i = 0; i < sizeof(revs) / sizeof(revs[0]); i++) {
            m.rev_major = revs[i].major; m.rev_minor = revs[i].minor;
            CHECK(module_ee_has_low_range(MOD_EE_OK, &m) == revs[i].low, "low range at rev %u.%u",
                  revs[i].major, revs[i].minor);
        }
        m.rev_major = 3; m.rev_minor = 4;
        CHECK(!module_ee_has_low_range(MOD_EE_BLANK, &m), "blank EEPROM: no low range");
        CHECK(!module_ee_has_low_range(MOD_EE_BAD_CRC, &m), "bad CRC: no low range");
        CHECK(!module_ee_has_low_range(MOD_EE_OK, NULL), "no header");
        m.type = 7;
        CHECK(!module_ee_has_low_range(MOD_EE_OK, &m), "not an analog module");
    }

    /* The 100 ohm sense resistor on the 4-20 mA input from analog module v4 (revision 4.0) on; everything else,
       and an unreadable header, is the 249 ohm of the boards before it. */
    {
        static const struct { uint8_t major, minor; bool r100; } revs[] = {
            { 3, 3, false }, { 3, 4, false }, { 3, 5, false }, { 3, 6, false }, { 2, 9, false }, { 4, 0, true },
            { 0, 0, false },
        };
        module_id_t m = { 0 };
        m.type = MOD_TYPE_ANALOG;
        for (unsigned i = 0; i < sizeof(revs) / sizeof(revs[0]); i++) {
            m.rev_major = revs[i].major; m.rev_minor = revs[i].minor;
            CHECK(module_ee_has_100r_shunt(MOD_EE_OK, &m) == revs[i].r100, "100 ohm at rev %u.%u",
                  revs[i].major, revs[i].minor);
            CHECK(!revs[i].r100 || module_ee_has_low_range(MOD_EE_OK, &m), "100 ohm without the low range at %u.%u",
                  revs[i].major, revs[i].minor);
        }
        m.rev_major = 4; m.rev_minor = 0;
        CHECK(!module_ee_has_100r_shunt(MOD_EE_BLANK, &m), "blank EEPROM: 249 ohm");
        CHECK(!module_ee_has_100r_shunt(MOD_EE_BAD_CRC, &m), "bad CRC: 249 ohm");
        CHECK(!module_ee_has_100r_shunt(MOD_EE_OK, NULL), "no header");
        m.type = 7;
        CHECK(!module_ee_has_100r_shunt(MOD_EE_OK, &m), "not an analog module");
    }

    /* The +5V5_ANA power-good on U58 P6 from analog module v4 (revision 4.0) on; older modules
       and an unreadable header leave P6 alone. */
    {
        static const struct { uint8_t major, minor; bool pg; } revs[] = {
            { 3, 3, false }, { 3, 4, false }, { 3, 5, false }, { 3, 9, false }, { 4, 0, true },
            { 4, 1, true }, { 5, 0, true }, { 0, 0, false },
        };
        module_id_t m = { 0 };
        m.type = MOD_TYPE_ANALOG;
        for (unsigned i = 0; i < sizeof(revs) / sizeof(revs[0]); i++) {
            m.rev_major = revs[i].major; m.rev_minor = revs[i].minor;
            CHECK(module_ee_has_5v5_pg(MOD_EE_OK, &m) == revs[i].pg, "5V5 PG at rev %u.%u",
                  revs[i].major, revs[i].minor);
        }
        m.rev_major = 4; m.rev_minor = 0;
        CHECK(!module_ee_has_5v5_pg(MOD_EE_BLANK, &m), "blank EEPROM: no 5V5 PG");
        CHECK(!module_ee_has_5v5_pg(MOD_EE_BAD_CRC, &m), "bad CRC: no 5V5 PG");
        CHECK(!module_ee_has_5v5_pg(MOD_EE_OK, NULL), "no header: no 5V5 PG");
        m.type = 7;
        CHECK(!module_ee_has_5v5_pg(MOD_EE_OK, &m), "not an analog module: no 5V5 PG");
    }

    if (fails) { printf("test_module_eeprom: %d failure(s)\n", fails); return 1; }
    printf("test_module_eeprom: all passed\n");
    return 0;
}
