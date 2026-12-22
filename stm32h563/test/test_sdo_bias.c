/* Exercise the actual release bytes and NOR commit path, including a torn write. */
#include "sdo_bias.h"
#include "module_eeprom.h"
#include "ice40_flash.h"
#include "mocks/mock_w25q.h"
#include "mbedtls/sha256.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static blob_manifest_t manifest[BLOB_SLOT_COUNT];
const blob_manifest_t *blob_manifest(blob_id_t id) { return &manifest[id]; }

static int read_image(void *ctx, uint32_t off, uint8_t *buf, uint32_t n)
{
    memcpy(buf, (uint8_t *)ctx + off, n);
    return 0;
}

static void check_image(blob_id_t source, blob_id_t cache, const char *kind)
{
    char path[1024];
#ifdef PARKED_QUALIFICATION
    const char *dir = PARKED_IMAGE_DIR;
#else
    const char *dir = "../../ice40/release";
#endif
    snprintf(path, sizeof(path), "%s/bench_pod_fpga_vbench_pod_%s.bin", dir, kind);
    FILE *f = fopen(path, "rb");
    static uint8_t data[104090];
    assert(f && fread(data, 1, sizeof(data), f) == sizeof(data) && fgetc(f) == EOF);
    fclose(f);
    blob_manifest_t *m = &manifest[source];
    m->len = sizeof(data);
#ifdef PARKED_QUALIFICATION
    m->version = 77;
#else
    /* Test the promoted image version, including future promotions. */
    snprintf(path, sizeof(path), "%s/MANIFEST", dir);
    f = fopen(path, "r");
    assert(f);
    unsigned version = 0;
    char line[256];
    while (fgets(line, sizeof(line), f))
        if (sscanf(line, "gateware_version=%u", &version) == 1) break;
    fclose(f);
    assert(version > 0);
    m->version = version;
#endif
    assert(mbedtls_sha256(data, sizeof(data), m->sha256, 0) == 0);
    assert(blob_store_write(source, m->len, m->version, m->sha256, read_image, data) == 0);
    int ops = mock_w25q_ops;
    assert(sdo_select(source, false) == source && ops == mock_w25q_ops);
    assert(!blob_listed(cache));
    assert(blob_slot_base(cache) == GW_BOOT_LIMIT + (cache - BLOB_SDO0) * 0x20000u);
    assert(blob_slot_base(cache) + BLOB_HDR_SIZE + blob_slot_capacity(cache) <= GW_IDENT_OFF);
    if (!setjmp(mock_w25q_power_jmp)) {
        mock_w25q_cut_after = 42;
        (void)sdo_select(source, true);
        assert(0);
    }
    mock_w25q_open_depth = 0;
    blob_store_load();
    assert(!blob_store_present(cache) && blob_store_verify(source) == 0);
    assert(sdo_select(source, true) == cache);
    assert(blob_store_verify(cache) == 0 && blob_store_verify(source) == 0);
    assert(blob_store_info(cache)->version == m->version);
    assert(memcmp(blob_store_info(cache)->sha256, m->sha256, 32));
    gw_ident_t ident;
    gw_ident_make(&ident, cache, m->len, blob_store_info(cache)->sha256);
    assert(sdo_boot_ready(&ident));
    assert(gw_ident_match(&ident, 1, source, m->len, m->sha256) == GW_IDENT_DIFFERS);
    gw_ident_make(&ident, cache, m->len, m->sha256);
    assert(!sdo_boot_ready(&ident));
    gw_ident_make(&ident, source, m->len, m->sha256);
    assert(!sdo_boot_ready(&ident) && !sdo_boot_ready(NULL));
    assert(gw_ident_match(&ident, 1, cache, m->len, blob_store_info(cache)->sha256) == GW_IDENT_DIFFERS);
    ops = mock_w25q_ops;
    blob_store_load();
    assert(sdo_select(source, true) == cache && sdo_select(source, false) == source);
    assert(mock_w25q_ops == ops);
    mock_w25q[blob_slot_base(cache) + BLOB_HDR_SIZE + 20] ^= 1;
    assert(sdo_select(source, true) == cache && mock_w25q_ops > ops);
    m->sha256[0] ^= 1;
    assert(sdo_select(source, true) == BLOB_SLOT_COUNT);
    m->sha256[0] ^= 1;
    assert(mock_w25q_open_depth == 0 && !mock_w25q_bad_programs);
}

int main(void)
{
    module_id_t m = {.type = MOD_TYPE_ANALOG, .version = 1};
    for (unsigned r = 0; r <= 65535; ++r) {
        m.rev_major = r >> 8;
        m.rev_minor = r & 255;
        assert(module_ee_has_sdo_bias(MOD_EE_OK, &m) == (r == 0x0401));
    }
    m.rev_major = 4;
    m.rev_minor = 1;
    assert(!module_ee_has_sdo_bias(MOD_EE_OK, NULL));
    assert(!module_ee_has_sdo_bias(MOD_EE_BLANK, &m));
    assert(!module_ee_has_sdo_bias(MOD_EE_BAD_CRC, &m));
    m.type = 2;
    assert(!module_ee_has_sdo_bias(MOD_EE_OK, &m));
    m.type = MOD_TYPE_ANALOG;
    m.version = 2;
    assert(!module_ee_has_sdo_bias(MOD_EE_OK, &m));
    mock_w25q_reset();
    blob_store_load();
    assert(sdo_select(BLOB_GW0, true) == BLOB_SLOT_COUNT);
    check_image(BLOB_GW0, BLOB_SDO0, "loop");
    check_image(BLOB_GW1, BLOB_SDO1, "deep");
    check_image(BLOB_GW2, BLOB_SDO2, "emu");
    puts("PASS R194 selection and flash recovery");
}
