/* Maintenance code in the second part of the xip slot. No retained state. */
#include "xip_image.h"
#include "lan_cert.h"
#include "cal_write.h"

static const char k_probe[] = "BenchPod XIP self-test: code and constants from the W25Q";

/* Internal flash (the veneer test): FNV-1a over a byte. */
uint32_t xip_core_fnv_step(uint32_t h, uint8_t b);

static uint32_t selftest(uint32_t seed)
{
    uint32_t h = 2166136261u ^ seed;
    for (unsigned i = 0; i < sizeof(k_probe) - 1u; i++) h = xip_core_fnv_step(h, (uint8_t)k_probe[i]);
    return h;
}

#if defined(BENCHPOD_EMI_TEST) || !defined(BENCHPOD_XIP_RAM)
static int unavailable(void *ctx) { (void)ctx; return -1; }
#endif

__attribute__((section(".xip_maint.table"), used))
const xip_table_t xip_maint_table = {
    XIP_TABLE_MAGIC, XIP_MAINT_ABI, XIP_MAINT_COUNT,
    { [XIP_MAINT_SELFTEST] = (const void *)selftest,
#if defined(BENCHPOD_EMI_TEST)
      [XIP_MAINT_CERT] = (const void *)unavailable,
#else
      [XIP_MAINT_CERT] = (const void *)lan_cert_write,
#endif
#if defined(BENCHPOD_XIP_RAM)
      [XIP_MAINT_CAL] = (const void *)cal_write_entry,
#else
      [XIP_MAINT_CAL] = (const void *)unavailable,
#endif
    },
};
