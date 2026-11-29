/*
 * loader.c: the first-stage loader in internal flash sectors 0..2 (docs/design/ota-fallback.md,
 * "Decisions"; layout in src/fw_image.h).
 *
 * Runs from reset on the reset clock, no HAL, no interrupts. The boot log is a persistence sector
 * (bank 2, BL_REF_OFF); the app starts right after the loader, at 0x08006000. Every boot it checks the app (CRC
 * trailer, fw_info, vectors) and reads the boot log (src/boot_log.h); bl_loader_run decides.
 * Only an install or a restore touches the W25Q: the iCE40 is held in reset, the STM32 takes the
 * shared quad bus (PG0 high), and the flash is read one line wide through OCTOSPI1, with the
 * chip-selects driven as GPIOs. Whatever was used is reset to its reset state before the jump,
 * so the app starts from the state it would after a reset.
 *
 * Anything the loader copies from the W25Q must carry a good signed manifest (src/fw_sign.c, the
 * keys built in; a format 2 manifest needs its Ed25519 and its LMS signature), or be the copy of a firmware that already ran here whose sha256 the boot log
 * pins (an image installed by DFU has no manifest on the pod). It never writes its own sectors:
 * the app's loader_update does, from the running firmware's verified slot (src/loader_update.h).
 */
#include "stm32h5xx.h"
#include "boot_log.h"
#include "fw_image.h"
#include "fw_info.h"
#include "fw_sign.h"
#include "sig_lock_apply.h"
#include "blob_store.h"
#include "mbedtls/sha256.h"

#include <stddef.h>

#define SYSMEM_BOOT_ADDR   0x0BF97000u   /* ROM bootloader (USB DFU), dfu_boot.c */
#define RAM_START          0x20000000u
#define RAM_END            0x200A0000u
#define SECTOR             0x2000u
#define KEY1               0x45670123u
#define KEY2               0xCDEF89ABu
#define FLASH_ERRS         (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR)
#define FLASH_CLR          (FLASH_CCR_CLR_WRPERR | FLASH_CCR_CLR_PGSERR | FLASH_CCR_CLR_STRBERR | \
                            FLASH_CCR_CLR_INCERR | FLASH_CCR_CLR_EOP)
#define SPIN_LIMIT         4000000u       /* bounded waits: about a second at the reset clock */
#define TRIES              3u

/* ---- startup ---- */
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);

void Reset_Handler(void)
{
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss; d++) *d = 0;
    (void)main();
    for (;;) { }
}

static volatile uint32_t s_ecc_hit;

/* An ECC double error on a flash read (a quad-word torn by a power cut): note it and return to
   the read, which then fails its check. Anything else: start over. */
void NMI_Handler(void)
{
    if (FLASH->ECCDETR & FLASH_ECCR_ECCD) {
        FLASH->ECCDETR = FLASH_ECCR_ECCD;
        s_ecc_hit = 1u;
        return;
    }
    NVIC_SystemReset();
}

/* A fault in the loader itself: start over. A transient one (a bus glitch) is gone after the
   reset; a lasting one is a loader bug, found on the bench, and needs BOOT0 + DFU as before. */
void HardFault_Handler(void) { NVIC_SystemReset(); }

__attribute__((section(".isr_vector"), used))
const void *const g_loader_vectors[16] = {
    &_estack, (void *)Reset_Handler, (void *)NMI_Handler, (void *)HardFault_Handler,
    (void *)HardFault_Handler, (void *)HardFault_Handler, (void *)HardFault_Handler,
    (void *)HardFault_Handler,
};

/* The loader's version (reserved[1] of its fw_info; loaders before it carry 0). loader_update
   never writes a lower one (src/loader_update.h). Bump it with every change to the loader;
   `make LOADER_VERSION=n` builds a test loader that differs. */
#ifndef LOADER_VERSION
#define LOADER_VERSION 1u
#endif

/* The release file's fw_info: what a 4.0.x pod and the server read before installing it. */
__attribute__((section(".fw_info"), used))
const fw_info_t g_loader_fw_info = {
    FW_INFO_MAGIC, FW_IMAGE_LAYOUT, FW_INFO_MIN_FLASH_KB,
    { FW_INFO_FLAG_ENFORCES_SIG | FW_INFO_FLAG_LOADER_POLICY, LOADER_VERSION },
};

static void kick(void) { IWDG->KR = 0x0000AAAAu; }

/* Reads that may hit a torn quad-word: bus faults ignored (FAULTMASK + BFHFNMIGN), ECC errors
   absorbed by NMI_Handler. */
static void guard_on(void)
{
    __set_FAULTMASK(1u);
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    if (FLASH->ECCDETR & FLASH_ECCR_ECCD) FLASH->ECCDETR = FLASH_ECCR_ECCD;
    s_ecc_hit = 0u;
    __DSB(); __ISB();
}
static int guard_off(void)
{
    __DSB(); __ISB();
    int bad = s_ecc_hit != 0u;
    if (FLASH->ECCDETR & FLASH_ECCR_ECCD) { FLASH->ECCDETR = FLASH_ECCR_ECCD; bad = 1; }
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __set_FAULTMASK(0u);
    return bad ? -1 : 0;
}

/* ---- internal flash ---- */

static uint32_t bank_bytes(void)
{
    uint32_t kb = *(volatile const uint32_t *)FLASHSIZE_BASE & 0xFFFFu;   /* word read (flash_layout.c) */
    return kb == 1024u ? 0x80000u : 0x100000u;
}

static int fl_done(void)
{
    for (uint32_t n = 0; FLASH->NSSR & FLASH_SR_BSY; n++) {
        if (n > SPIN_LIMIT) return -1;
        if ((n & 0xFFFu) == 0u) kick();
    }
    uint32_t e = FLASH->NSSR & FLASH_ERRS;
    FLASH->NSCCR = FLASH_CLR;
    return e ? -1 : 0;
}

static void fl_unlock(void)
{
    if (FLASH->NSCR & FLASH_CR_LOCK) { FLASH->NSKEYR = KEY1; FLASH->NSKEYR = KEY2; }
    FLASH->NSCCR = FLASH_CLR;
}

static int fl_erase(uint32_t abs)
{
    uint32_t off = abs - FW_IMAGE_FLASH_BASE, bank = bank_bytes(), bk = 0;
    if (off >= bank) { off -= bank; bk = FLASH_CR_BKSEL; }
    if (fl_done() != 0) return -1;
    FLASH->NSCR &= ~(FLASH_CR_SNB | FLASH_CR_BKSEL | FLASH_CR_PG);
    FLASH->NSCR |= FLASH_CR_SER | bk | ((off / SECTOR) << FLASH_CR_SNB_Pos);
    FLASH->NSCR |= FLASH_CR_START;
    int rc = fl_done();
    FLASH->NSCR &= ~(FLASH_CR_SER | FLASH_CR_BKSEL);
    return rc;
}

/* Program 16-byte quad-words from a word-aligned buffer. */
static int fl_program(uint32_t abs, const uint32_t *src, uint32_t len)
{
    int rc = 0;
    for (uint32_t i = 0; i < len / 4u && rc == 0; i += 4) {
        volatile uint32_t *dst = (volatile uint32_t *)(abs + i * 4u);
        if (fl_done() != 0) return -1;
        FLASH->NSCR |= FLASH_CR_PG;
        dst[0] = src[i]; dst[1] = src[i + 1]; dst[2] = src[i + 2]; dst[3] = src[i + 3];
        rc = fl_done();
        FLASH->NSCR &= ~FLASH_CR_PG;
    }
    return rc;
}

/* Compare flash with `buf` (word-aligned, len a multiple of 4). 0 = equal and readable. */
static int fl_equal(uint32_t abs, const uint32_t *buf, uint32_t len)
{
    const volatile uint32_t *f = (const volatile uint32_t *)abs;
    uint32_t diff = 0;
    guard_on();
    for (uint32_t i = 0; i < len / 4u && !diff; i++) diff = f[i] ^ buf[i];
    return (guard_off() == 0 && diff == 0u) ? 0 : -1;
}

/* ---- boot log I/O ---- */

/* The log's sector: BL_REF_OFF mapped onto this chip like every persistence record (flash_layout.h). */
static uint32_t log_base(void) { return FW_IMAGE_FLASH_BASE + BL_REF_OFF - 0x200000u + 2u * bank_bytes(); }

static int log_read(void *ctx, uint16_t idx, bl_rec_t *out)
{
    (void)ctx;
    const volatile uint32_t *f = (const volatile uint32_t *)(log_base() + (uint32_t)idx * BL_REC_SIZE);
    uint32_t *o = (uint32_t *)out;
    guard_on();
    for (int i = 0; i < 4; i++) { o[i] = f[i]; __DSB(); }
    return guard_off();
}

static int log_program(void *ctx, uint16_t idx, const bl_rec_t *r)
{
    (void)ctx;
    uint32_t w[4];
    const uint32_t *s = (const uint32_t *)r;
    for (int i = 0; i < 4; i++) w[i] = s[i];
    uint32_t abs = log_base() + (uint32_t)idx * BL_REC_SIZE;
    fl_unlock();
    if (fl_program(abs, w, BL_REC_SIZE) != 0) return -1;
    return fl_equal(abs, w, BL_REC_SIZE);
}

static int log_erase(void *ctx)
{
    (void)ctx;
    fl_unlock();
    return fl_erase(log_base());
}

/* ---- the app ---- */

static uint32_t crc_words(const volatile uint32_t *p, uint32_t words)
{
    CRC->CR = CRC_CR_RESET;
    for (uint32_t i = 0; i < words; i++) {
        CRC->DR = p[i];
        if ((i & 0x3FFFu) == 0u) kick();
    }
    return CRC->DR;
}

static bool app_ok(void *ctx)
{
    (void)ctx;
    const volatile uint32_t *app = (const volatile uint32_t *)FW_IMAGE_APP_BASE;
    guard_on();
    fw_info_t fi;
    const volatile uint32_t *fiw = (const volatile uint32_t *)(FW_IMAGE_APP_BASE + FW_INFO_OFFSET);
    uint32_t *fo = (uint32_t *)&fi;
    for (unsigned i = 0; i < sizeof(fi) / 4u; i++) fo[i] = fiw[i];
    uint32_t sp = app[0], pc = app[1];
    bool ok = fi.magic == FW_INFO_MAGIC && fi.layout == FW_IMAGE_LAYOUT &&
              sp > RAM_START && sp <= RAM_END && (pc & 1u) &&
              pc > FW_IMAGE_APP_BASE && pc < FW_IMAGE_APP_END;
    uint32_t len = fw_image_app_len(fi.reserved[1]);
    ok = ok && len > FW_INFO_OFFSET && len <= FW_IMAGE_APP_MAX - sizeof(fw_image_trailer_t);
    if (ok) {
        const volatile fw_image_trailer_t *t = (const volatile fw_image_trailer_t *)(FW_IMAGE_APP_BASE + len);
        ok = t->magic == FW_TRAILER_MAGIC && t->len == len && t->crc == ~t->crc_inv &&
             crc_words(app, len / 4u) == t->crc;
    }
    return guard_off() == 0 && ok;
}

/* ---- W25Q over OCTOSPI1 ---- */

static uint16_t s_pins = BL_PINS_DEFAULT;
static bool s_bus_up;
static bool s_bus_ok;

static GPIO_TypeDef *port(uint8_t idx) { return (GPIO_TypeDef *)(GPIOA_BASE + 0x400u * (idx & 0xFu)); }

static void pin_mode(uint8_t p, uint32_t mode, uint32_t af)
{
    GPIO_TypeDef *g = port((uint8_t)(p >> 4));
    uint32_t n = p & 0xFu;
    RCC->AHB2ENR |= 1u << (p >> 4);
    __DSB();
    g->OSPEEDR |= 3u << (2u * n);
    g->AFR[n >> 3] = (g->AFR[n >> 3] & ~(0xFu << (4u * (n & 7u)))) | (af << (4u * (n & 7u)));
    g->MODER = (g->MODER & ~(3u << (2u * n))) | (mode << (2u * n));
}
static void pin_set(uint8_t p, int high)
{
    port((uint8_t)(p >> 4))->BSRR = high ? (1u << (p & 0xFu)) : (1u << ((p & 0xFu) + 16u));
}
static void pin_out(uint8_t p, int high) { pin_set(p, high); pin_mode(p, 1u, 0u); pin_set(p, high); }

#define P_FLASH_CS   ((uint8_t)(s_pins & 0xFFu))
#define P_PSRAM_CS   ((uint8_t)(s_pins >> 8))
#define P_CRESET     BL_PIN(5, 13)   /* PF13 /ICE_CRESET */
#define P_OWN        BL_PIN(6, 0)    /* PG0: the STM32 owns the bus */
#define P_CLK        BL_PIN(5, 10)   /* PF10 OCTOSPI1_CLK, AF9 */
#define P_IO0        BL_PIN(5, 8)    /* PF8, AF10 */
#define P_IO1        BL_PIN(5, 9)    /* PF9, AF10 */
#define P_IO2        BL_PIN(5, 7)    /* PF7: /WP, held high */
#define P_IO3        BL_PIN(5, 6)    /* PF6: /HOLD, held high */

static int xspi_wait(uint32_t flag)
{
    for (uint32_t n = 0; !(OCTOSPI1->SR & flag); n++)
        if (n > SPIN_LIMIT) return -1;
    return 0;
}

/* One single-line command: instruction, optional 24-bit address, `n` data bytes read. */
static int xfer(uint8_t instr, int has_addr, uint32_t addr, uint8_t *buf, uint32_t n)
{
    int rc = 0;
    pin_set(P_FLASH_CS, 0);
    for (uint32_t k = 0; OCTOSPI1->SR & XSPI_SR_BUSY; k++) if (k > SPIN_LIMIT) { rc = -1; break; }
    OCTOSPI1->FCR = XSPI_FCR_CTCF | XSPI_FCR_CTEF;
    if (n) OCTOSPI1->DLR = n - 1u;
    OCTOSPI1->CR = (OCTOSPI1->CR & ~XSPI_CR_FMODE) | (n ? XSPI_CR_FMODE_0 : 0u);
    OCTOSPI1->TCR &= ~XSPI_TCR_DCYC;
    OCTOSPI1->CCR = XSPI_CCR_IMODE_0 | (has_addr ? (XSPI_CCR_ADMODE_0 | XSPI_CCR_ADSIZE_1) : 0u) |
                    (n ? XSPI_CCR_DMODE_0 : 0u);
    if (has_addr) {
        OCTOSPI1->IR = instr;
        OCTOSPI1->AR = addr;                  /* starts the transfer */
    } else {
        OCTOSPI1->IR = instr;                 /* no address: the instruction write starts it */
    }
    for (uint32_t i = 0; i < n && rc == 0; i++) {
        if (xspi_wait(XSPI_SR_FTF | XSPI_SR_TCF) != 0) rc = -1;
        else buf[i] = *(volatile uint8_t *)&OCTOSPI1->DR;
    }
    if (rc == 0 && xspi_wait(XSPI_SR_TCF) != 0) rc = -1;
    if (OCTOSPI1->SR & XSPI_SR_TEF) rc = -1;
    OCTOSPI1->FCR = XSPI_FCR_CTCF | XSPI_FCR_CTEF;
    pin_set(P_FLASH_CS, 1);
    return rc;
}

static int w25q_read(uint32_t addr, void *dst, uint32_t n)
{
    uint8_t *b = (uint8_t *)dst;
    while (n) {
        uint32_t k = n > 256u ? 256u : n;
        if (xfer(0x03, 1, addr, b, k) != 0) return -1;
        addr += k; b += k; n -= k;
    }
    return 0;
}

static void bus_up(void)
{
    if (s_bus_up) return;
    s_bus_up = true;
    pin_out(P_CRESET, 0);         /* iCE40 in reset: its pins let go of the bus */
    pin_out(P_OWN, 1);
    pin_out(P_PSRAM_CS, 1);
    pin_out(P_FLASH_CS, 1);
    pin_out(P_IO2, 1);
    pin_out(P_IO3, 1);
    pin_mode(P_CLK, 2u, 9u);
    pin_mode(P_IO0, 2u, 10u);
    pin_mode(P_IO1, 2u, 10u);
    RCC->AHB4ENR |= RCC_AHB4ENR_OCTOSPI1EN;
    __DSB();
    OCTOSPI1->CR = 0;
    OCTOSPI1->DCR1 = (23u << XSPI_DCR1_DEVSIZE_Pos) | (3u << XSPI_DCR1_CSHT_Pos);
    OCTOSPI1->DCR2 = 1u << XSPI_DCR2_PRESCALER_Pos;   /* kernel clock / 2 */
    OCTOSPI1->CR = XSPI_CR_EN;
    for (volatile uint32_t d = 0; d < 20000u; d++) { }  /* iCE40 off the bus */
    (void)xfer(0xAB, 0, 0, NULL, 0);                    /* out of deep power-down */
    for (volatile uint32_t d = 0; d < 2000u; d++) { }   /* tRES1 3 us */
    uint8_t id[3] = { 0, 0, 0 };
    s_bus_ok = xfer(0x9F, 0, 0, id, 3) == 0 && id[0] == 0xEF && (id[2] == 0x17 || id[2] == 0x18);
}

/* Everything the W25Q path touched back to its reset state. */
static void bus_down(void)
{
    if (!s_bus_up) return;
    OCTOSPI1->CR = 0;
    RCC->AHB4RSTR |= RCC_AHB4RSTR_OCTOSPI1RST;
    RCC->AHB4RSTR &= ~RCC_AHB4RSTR_OCTOSPI1RST;
    RCC->AHB4ENR &= ~RCC_AHB4ENR_OCTOSPI1EN;
    const uint32_t ports = (1u << (P_FLASH_CS >> 4)) | (1u << (P_PSRAM_CS >> 4)) | (1u << 5) | (1u << 6);
    RCC->AHB2RSTR |= ports;
    RCC->AHB2RSTR &= ~ports;
    RCC->AHB2ENR &= ~ports;
    s_bus_up = false;
}

static uint32_t slot_base(uint8_t slot) { return slot == 0u ? FW_IMAGE_SLOT0_W25Q : FW_IMAGE_SLOT1_W25Q; }
static uint16_t slot_id(uint8_t slot)   { return slot == 0u ? (uint16_t)BLOB_FW : (uint16_t)BLOB_FW_B; }

static uint32_t s_buf[SECTOR / 4u];

/* The slot's committed header and data length, or 0. */
static uint32_t slot_len(uint8_t slot, blob_hdr_t *h)
{
    uint32_t commit = 0;
    uint32_t base = slot_base(slot);
    if (w25q_read(base, h, sizeof(*h)) != 0 || w25q_read(base + BLOB_COMMIT_OFF, &commit, 4) != 0) return 0;
    if (h->magic != BLOB_HDR_MAGIC || h->hdr_version != BLOB_HDR_VERSION || h->id != slot_id(slot) ||
        commit != BLOB_COMMIT_MAGIC || h->len <= FW_IMAGE_APP_OFF + FW_INFO_OFFSET ||
        h->len > FW_IMAGE_APP_OFF + FW_IMAGE_APP_MAX)
        return 0;
    return h->len;
}

/* The slot's data against its header sha256 and the app layout, then its signed manifest. An
   intact slot without a good signature is BL_SLOT_UNSIGNED: boot_log.c restores it only when it
   is the backup whose sha256 the log pins. */
static int slot_check(void *ctx, uint8_t slot, uint8_t out[BL_HASH_BYTES])
{
    (void)ctx;
    if (slot >= BL_SLOTS) return BL_SLOT_BAD;
    bus_up();
    if (!s_bus_ok) return BL_SLOT_BAD;
    blob_hdr_t h;
    uint32_t len = slot_len(slot, &h);
    if (len == 0) return BL_SLOT_BAD;
    uint32_t data = slot_base(slot) + BLOB_HDR_SIZE;

    uint8_t sha[32];
    mbedtls_sha256_context c;
    mbedtls_sha256_init(&c);
    mbedtls_sha256_starts(&c, 0);
    uint8_t *b = (uint8_t *)s_buf;
    for (uint32_t off = 0; off < len; off += SECTOR) {
        uint32_t n = len - off > SECTOR ? SECTOR : len - off;
        if (w25q_read(data + off, b, n) != 0) return BL_SLOT_BAD;
        if (off == FW_IMAGE_APP_OFF) {   /* the app part must be a loader-era app */
            const fw_info_t *fi = (const fw_info_t *)(b + FW_INFO_OFFSET);
            if (fi->magic != FW_INFO_MAGIC || fi->layout != FW_IMAGE_LAYOUT) return BL_SLOT_BAD;
        }
        mbedtls_sha256_update(&c, b, n);
        kick();
    }
    mbedtls_sha256_finish(&c, sha);
    for (int i = 0; i < 32; i++) if (sha[i] != h.sha256[i]) return BL_SLOT_BAD;
    for (unsigned i = 0; i < BL_HASH_BYTES; i++) out[i] = sha[i];

    /* The manifest: format 1 (Ed25519), or format 2 (Ed25519 + LMS, both must verify). s_buf is
       free again after the hash. */
    uint8_t *man = (uint8_t *)s_buf;
    size_t man_len = FW_SIGN_MANIFEST_LEN;
    if (w25q_read(slot_base(slot) + BLOB_EXTRA_OFF, man, FW_SIGN_MANIFEST_LEN) != 0) return BL_SLOT_BAD;
    if (man[4] == 2u && man[5] == 0u) {
        man_len = FW_SIGN_MANIFEST2_LEN;
        if (w25q_read(slot_base(slot) + BLOB_EXTRA_OFF + FW_SIGN_MANIFEST_LEN, man + FW_SIGN_MANIFEST_LEN,
                      FW_SIGN_PQ_TAIL_LEN) != 0)
            return BL_SLOT_BAD;
    }
    if (fw_sign_check(man, man_len, 0u /* firmware */, len, sha, NULL) != FW_SIG_OK)
        return BL_SLOT_UNSIGNED;
    return BL_SLOT_SIGNED;
}

/* The slot's app part into the app area, sector by sector: a sector that already holds the bytes
   is left alone (a copy cut by a power loss resumes quickly); every written sector is read back. */
static int copy(void *ctx, uint8_t slot)
{
    (void)ctx;
    blob_hdr_t h;
    bus_up();
    uint32_t len = s_bus_ok ? slot_len(slot, &h) : 0u;
    if (len == 0) return -1;
    uint32_t data = slot_base(slot) + BLOB_HDR_SIZE;
    fl_unlock();
    for (uint32_t off = FW_IMAGE_APP_OFF; off < len; off += SECTOR) {
        uint32_t n = len - off > SECTOR ? SECTOR : len - off;
        uint32_t dst = FW_IMAGE_FLASH_BASE + off;
        int done = 0;
        for (uint32_t t = 0; t < TRIES && !done; t++) {
            for (uint32_t i = 0; i < SECTOR / 4u; i++) s_buf[i] = 0xFFFFFFFFu;
            if (w25q_read(data + off, s_buf, n) != 0) continue;
            if (fl_equal(dst, s_buf, SECTOR) == 0) { done = 1; break; }
            if (fl_erase(dst) != 0) continue;
            if (fl_program(dst, s_buf, SECTOR) != 0) continue;
            done = fl_equal(dst, s_buf, SECTOR) == 0;
            kick();
        }
        if (!done) { FLASH->NSCR |= FLASH_CR_LOCK; return -1; }
    }
    FLASH->NSCR |= FLASH_CR_LOCK;
    return 0;
}

/* ---- hand-off ---- */

static void jump(uint32_t vectors)
{
    uint32_t sp = *(volatile uint32_t *)vectors, pc = *(volatile uint32_t *)(vectors + 4u);
    __disable_irq();
    SCB->VTOR = vectors;
    __set_MSP(sp);
    __DSB(); __ISB();
    __enable_irq();
    ((void (*)(void))pc)();
    for (;;) { }
}

static void rom_dfu(void)
{
    __set_FAULTMASK(0u);
    jump(SYSMEM_BOOT_ADDR);
}

static bl_io_t s_io = { NULL, log_read, log_program, log_erase, app_ok, slot_check, copy };

int main(void)
{
    kick();
    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
    __DSB();
    bl_state_t st;
    bl_replay(log_read, NULL, &st);
    if (st.board_set) s_pins = st.board_pins;
    /* The signature policy the app latched (sig_lock): what an install or a restore must pass. */
    sig_lock_apply(&st);

    bl_result_t r = bl_loader_run(&s_io);

    bus_down();
    FLASH->NSCR |= FLASH_CR_LOCK;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_CRCRST;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_CRCRST;
    RCC->AHB1ENR &= ~RCC_AHB1ENR_CRCEN;
    if (r.boot == BL_BOOT_DFU) rom_dfu();
    jump(FW_IMAGE_APP_BASE);
    return 0;
}
