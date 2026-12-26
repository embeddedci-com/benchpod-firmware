/* xip_session.c — see xip_session.h. Internal flash. */
#include "xip_session.h"
#include "pico_compat.h"
#include "xip_image.h"
#include "xspi_guard.h"
#include "blob_store.h"
#include "w25q.h"
#include "psram.h"
#include "board_pins.h"
#include "bp_log.h"
#include "adc_pool.h"

#include "mbedtls/sha256.h"
#include "stm32h5xx_hal.h"

#include <string.h>

#define XIP_SLOT_DATA_ADDR   (BLOB_HDR_SIZE)   /* image offset inside the slot */
#define XIP_W25Q_READ        0x0Bu             /* fast read, 1-1-1, 8 dummy clocks */
#define XIP_W25Q_DUMMY       8u

static bool     s_active;
static xip_img_t s_img;
#if !defined(BENCHPOD_XIP_RAM)
static bool     s_mapped;
#endif
static uint32_t s_begin_us;
#if defined(BENCHPOD_XIP_RAM)
/* The image the pool held when the last session ended, and the pool generation then. A session of
   the same image with no new generation since tries the copy in RAM first: it is checked against
   the CRC taken right after its last full load and hash check; a mismatch (anything wrote the
   pool) costs a fresh load. Measured on 32 KB: 22 ms for a full session, 0.3 ms reused. */
static int      s_kept_img = -1;
static uint32_t s_kept_gen;
static uint32_t s_kept_crc;
static bool     s_last_reused;
static bool     s_trust;          /* xip_session_trust_kept */
static uint32_t s_kept_scratch;   /* adc_pool_scratch_n when the image was kept */

/* CRC-32 of the image in RAM with the CRC unit (no other user in this firmware): about 0.3 ms for
   42 KB, against 13 ms for a software SHA-256. It only has to notice that something wrote the pool
   since the image was loaded and hash-checked; a deliberate change of RAM needs code execution,
   which owns the pod anyway. */
static uint32_t ram_crc(const uint8_t *p, uint32_t len)
{
    __HAL_RCC_CRC_CLK_ENABLE();
    CRC->CR = CRC_CR_RESET;
    uint32_t i = 0;
    for (; i + 4u <= len; i += 4u) { uint32_t w; memcpy(&w, p + i, 4); CRC->DR = w; }
    for (; i < len; i++) *(volatile uint8_t *)&CRC->DR = p[i];
    return CRC->DR;
}
#endif

xip_mode_t xip_mode(void)
{
#if defined(BENCHPOD_XIP_RAM)
    return XIP_MODE_RAM;
#else
    return xip_supported() ? XIP_MODE_MAPPED : XIP_MODE_NONE;
#endif
}

const char *xip_mode_name(xip_mode_t m)
{
    return m == XIP_MODE_MAPPED ? "mapped" : m == XIP_MODE_RAM ? "ram" : "none";
}

const char *xip_err_text(xip_err_t e)
{
    switch (e) {
    case XIP_OK:              return "ok";
    case XIP_ERR_UNSUPPORTED: return "this board cannot run code from its W25Q";
    case XIP_ERR_NO_IMAGE:    return "this firmware was built without a W25Q image";
    case XIP_ERR_SLOT:        return "the xip blob slot does not hold this firmware's image: install the blobs";
    case XIP_ERR_BUS:         return "the W25Q could not be opened";
    case XIP_ERR_MAP:         return "the W25Q could not be memory-mapped";
    case XIP_ERR_HASH:        return "the W25Q image does not match its SHA-256";
    case XIP_ERR_TABLE:       return "the W25Q image has a bad table";
    case XIP_ERR_ACTIVE:      return "a W25Q code session is already running";
    case XIP_ERR_POOL_BUSY:   return "busy: a capture or upload is using the sample buffer; try again when it ends";
    }
    return "?";
}

/* The same with the image's slot named (the usb image's is "xip", the prog image's "xip_prog"). */
const char *xip_img_err_text(xip_img_t img, xip_err_t e)
{
    if (img == XIP_IMG_PROG) {
        if (e == XIP_ERR_SLOT) return "the xip_prog blob slot does not hold this firmware's image: install the blobs (benchpod install-blobs)";
        if (e == XIP_ERR_NO_IMAGE) return "this firmware was built without the xip_prog image";
    }
    if (img == XIP_IMG_SEQ || img == XIP_IMG_SEQP || img == XIP_IMG_SEQX || img == XIP_IMG_SEQT) {
        if (e == XIP_ERR_SLOT) return "the xip_seq blob slot does not hold this firmware's image: install the blobs (benchpod install-blobs)";
        if (e == XIP_ERR_NO_IMAGE) return "this firmware was built without the xip_seq image";
    }
    return xip_err_text(e);
}

bool     xip_session_active(void)        { return s_active; }
xip_img_t xip_session_image(void)        { return s_img; }
uint32_t xip_session_last_begin_us(void) { return s_begin_us; }
#if defined(BENCHPOD_XIP_RAM)
bool xip_session_last_reused(void) { return s_last_reused; }
void xip_session_trust_kept(bool on) { s_trust = on; }
#else
bool xip_session_last_reused(void) { return false; }
void xip_session_trust_kept(bool on) { (void)on; }
#endif

/* ---- memory-mapped mode (the guard's hooks) ------------------------------------------------ */
#if !defined(BENCHPOD_XIP_RAM)

static void flash_cs_gpio_high(void)
{
    GPIO_InitTypeDef g = {0};
    HAL_GPIO_WritePin(ICE_FLASH_CS_PORT, ICE_FLASH_CS_PIN, GPIO_PIN_SET);
    g.Pin = ICE_FLASH_CS_PIN; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(ICE_FLASH_CS_PORT, &g);
}

static int map_w25q(void)
{
    XSPI_HandleTypeDef *h = (XSPI_HandleTypeDef *)psram_xspi();
    /* The PSRAM stays deselected on its GPIO chip-select; the W25Q's is the controller's NCS. */
    HAL_GPIO_WritePin(PSRAM_CS_PORT, PSRAM_CS_PIN, GPIO_PIN_SET);
    GPIO_InitTypeDef g = {0};
    g.Pin = ICE_FLASH_CS_PIN; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate = GPIO_AF10_OCTOSPI1;   /* PB6: OCTOSPI1_NCS */
    HAL_GPIO_Init(ICE_FLASH_CS_PORT, &g);

    XSPI_RegularCmdTypeDef c = {0};
    c.OperationType      = HAL_XSPI_OPTYPE_READ_CFG;
    c.Instruction        = XIP_W25Q_READ;
    c.InstructionMode    = HAL_XSPI_INSTRUCTION_1_LINE;
    c.InstructionWidth   = HAL_XSPI_INSTRUCTION_8_BITS;
    c.AddressMode        = HAL_XSPI_ADDRESS_1_LINE;
    c.AddressWidth       = HAL_XSPI_ADDRESS_24_BITS;
    c.DataMode           = HAL_XSPI_DATA_1_LINE;
    c.DummyCycles        = XIP_W25Q_DUMMY;
    c.DQSMode            = HAL_XSPI_DQS_DISABLE;
    c.SIOOMode           = HAL_XSPI_SIOO_INST_EVERY_CMD;
    if (HAL_XSPI_Command(h, &c, HAL_XSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return -1;
    /* HAL_XSPI_MemoryMapped() wants the write command configured too, or it refuses the mode.
       Nothing writes through the map; page program without a write enable is ignored by the W25Q. */
    c.OperationType = HAL_XSPI_OPTYPE_WRITE_CFG;
    c.Instruction   = 0x02u;
    c.DummyCycles   = 0;
    if (HAL_XSPI_Command(h, &c, HAL_XSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return -1;
    XSPI_MemoryMappedTypeDef mm = {0};
    mm.TimeOutActivation  = HAL_XSPI_TIMEOUT_COUNTER_ENABLE;   /* release NCS when the CPU idles */
    mm.TimeoutPeriodClock = 0x20u;
    if (HAL_XSPI_MemoryMapped(h, &mm) != HAL_OK) return -1;
    return 0;
}

static int unmap_w25q(void)
{
    XSPI_HandleTypeDef *h = (XSPI_HandleTypeDef *)psram_xspi();
    int rc = HAL_XSPI_Abort(h) == HAL_OK ? 0 : -1;
    flash_cs_gpio_high();   /* indirect commands frame the W25Q with the GPIO again (w25q.c) */
    return rc;
}

static const xspi_guard_hooks_t k_hooks = { unmap_w25q, map_w25q };
#endif /* !BENCHPOD_XIP_RAM */

/* ---- the session --------------------------------------------------------------------------- */

#if defined(BENCHPOD_XIP_RAM)
/* Copy the image's part of the slot to where it was linked (a RAM region the linker reserved). */
static xip_err_t load_into_ram(const xip_image_t *im, uint32_t len)
{
    uint8_t *dst = (uint8_t *)(uintptr_t)im->table;
    if ((uint32_t)(im->region_end - dst) < len) return XIP_ERR_SLOT;
    for (uint32_t off = 0; off < len; off += 256u) {
        uint32_t n = len - off < 256u ? len - off : 256u;
        if (blob_store_read((void *)(uintptr_t)im->blob, im->offset + off, dst + off, n) != 0) return XIP_ERR_BUS;
    }
    return XIP_OK;
}
#endif

static xip_err_t check_image(const xip_image_t *im, uint32_t len)
{
    uint8_t sha[32];
    if (mbedtls_sha256((const uint8_t *)(uintptr_t)im->table, len, sha, 0) != 0 ||
        memcmp(sha, im->part->m.sha256, 32) != 0) return XIP_ERR_HASH;
    const xip_table_t *t = (const xip_table_t *)(uintptr_t)im->table;
    if (t->magic != XIP_TABLE_MAGIC || t->abi != im->abi || t->count != im->count) return XIP_ERR_TABLE;
    return XIP_OK;
}

xip_err_t xip_image_check_slot(xip_img_t img)
{
    const xip_image_t *im = xip_image(img);
    if (!im) return XIP_ERR_NO_IMAGE;
    const xip_mode_t mode = xip_mode();
    if (mode == XIP_MODE_NONE || !blob_listed(im->blob)) return XIP_ERR_UNSUPPORTED;
    const xip_hash_t *want = im->expected;
    if (want->magic != XIP_HASH_MAGIC || want->m.len == 0) return XIP_ERR_NO_IMAGE;
    const xip_hash_t *part = im->part;
    if (part->magic != XIP_HASH_MAGIC || part->m.len == 0 || im->offset > want->m.len || part->m.len > want->m.len - im->offset) return XIP_ERR_NO_IMAGE;
    const blob_info_t *have = blob_store_info(im->blob);
    if (!have || !have->present || have->len != want->m.len || memcmp(have->sha256, want->m.sha256, 32) != 0)
        return XIP_ERR_SLOT;
    return XIP_OK;
}

xip_err_t xip_session_begin(xip_img_t img)
{
    const uint32_t t0 = time_us_32();
    if (s_active) return XIP_ERR_ACTIVE;
    xip_err_t ce = xip_image_check_slot(img);
    if (ce != XIP_OK) return ce;
    const xip_image_t *im = xip_image(img);
    const xip_hash_t *want = im->part;   /* the session loads and checks only this image's part of the slot */

#if defined(BENCHPOD_XIP_RAM)
    /* The image runs from the adc_pool: refuse while a capture or upload uses it, and drop any kept
       trace (SCPI's scpi_trace_held() and the JSON replay see their trace gone). */
    const bool maybe_kept = s_kept_img == (int)img && adc_pool_holds(s_kept_gen);
    if (img == XIP_IMG_MAINT) {
        if (adc_pool_users_busy()) return XIP_ERR_POOL_BUSY;
        /* Maintenance is linked entirely in scratch. Preserve replay ownership. */
        _Static_assert(ADC_POOL_TRACE_BYTES == 8192u, "maintenance linker offset");
        if ((uintptr_t)im->table != (uintptr_t)adc_pool + ADC_POOL_TRACE_BYTES ||
            want->m.len > ADC_POOL_SCRATCH_BYTES) return XIP_ERR_SLOT;
    } else if (!adc_pool_overlay_begin()) return XIP_ERR_POOL_BUSY;
    s_kept_img = -1;
    s_last_reused = false;
    const xip_table_t *kt = (const xip_table_t *)(uintptr_t)im->table;
    const bool same = s_trust && adc_pool_scratch_n == s_kept_scratch;   /* nothing took the pool since */
    if (maybe_kept && (same || ram_crc((const uint8_t *)(uintptr_t)im->table, want->m.len) == s_kept_crc) &&
        kt->magic == XIP_TABLE_MAGIC && kt->abi == im->abi && kt->count == im->count) {
        s_active = true;
        s_img = img;
        s_last_reused = true;
        s_kept_img = (int)img;
        s_kept_gen = adc_pool_gen();
        s_kept_scratch = adc_pool_scratch_n;
        s_begin_us = time_us_32() - t0;
        return XIP_OK;
    }
#endif
    if (w25q_session_open() != 0) { w25q_session_close(); return XIP_ERR_BUS; }
    s_active = true;
    s_img = img;
    xip_err_t rc = XIP_OK;
#if defined(BENCHPOD_XIP_RAM)
    rc = load_into_ram(im, want->m.len);
    w25q_session_close();   /* the copy runs without the bus; the session keeps others off it */
#else
    if (map_w25q() != 0) {
        (void)unmap_w25q();
        rc = XIP_ERR_MAP;
    } else {
        s_mapped = true;
        xspi_guard_set_mapped(&k_hooks);
    }
#endif
    if (rc == XIP_OK) rc = check_image(im, want->m.len);
    if (rc != XIP_OK) {
        LOG_W("[xip] %s session refused: %s\n", im->name, xip_err_text(rc));
        xip_session_end();
        return rc;
    }
#if defined(BENCHPOD_XIP_RAM)
    s_kept_img = (int)img;
    s_kept_gen = adc_pool_gen();
    s_kept_scratch = adc_pool_scratch_n;
    s_kept_crc = ram_crc((const uint8_t *)(uintptr_t)im->table, want->m.len);
#endif
    s_begin_us = time_us_32() - t0;
    return XIP_OK;
}

uint32_t xip_session_call_u32(unsigned fn, uint32_t arg)
{
    const xip_table_t *t = (const xip_table_t *)(uintptr_t)xip_image(s_img)->table;
    if (!s_active || fn >= t->count) return 0;
    return ((xip_fn_u32_t)t->fn[fn])(arg);
}

int xip_session_call_ctx(unsigned fn, void *ctx)
{
    const xip_table_t *t = (const xip_table_t *)(uintptr_t)xip_image(s_img)->table;
    if (!s_active || fn >= t->count) return -1;
    return ((xip_fn_ctx_t)t->fn[fn])(ctx);
}

int xip_session_call_ctx2(unsigned fn, void *ctx, unsigned a, unsigned b)
{
    const xip_table_t *t = (const xip_table_t *)(uintptr_t)xip_image(s_img)->table;
    if (!s_active || fn >= t->count) return -1;
    return ((xip_fn_ctx2_t)t->fn[fn])(ctx, a, b);
}

void xip_session_end(void)
{
    if (!s_active) return;
#if !defined(BENCHPOD_XIP_RAM)
    if (s_mapped) {
        xspi_guard_set_mapped(NULL);
        (void)unmap_w25q();
        s_mapped = false;
    }
    w25q_session_close();
#endif
    s_active = false;
}
