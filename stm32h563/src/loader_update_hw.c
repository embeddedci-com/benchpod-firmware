/*
 * loader_update_hw.c: the flash side of loader_update (loader_update.h): internal flash bank 1,
 * sectors 0..2, by register, with interrupts off for the whole rewrite.
 *
 * The app runs from bank 1 too: during an erase or a program the CPU stalls on its next fetch
 * until the flash is done (no read-while-write within a bank), which is what we want. The ICACHE
 * is turned off for the rewrite and invalidated before it comes back, so no stale line of the old
 * loader survives. No logging, no RTOS call, no allocation between the first erase and the last
 * read-back; the watchdog is fed in every wait.
 */
#include "loader_update.h"
#include "loader_update_hw.h"
#include "flash_compat.h"
#include "fw_image.h"
#include "stm32h5xx.h"

#include <string.h>

#define KEY1        0x45670123u
#define KEY2        0xCDEF89ABu
#define FLASH_ERRS  (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR)
#define FLASH_CLR   (FLASH_CCR_CLR_WRPERR | FLASH_CCR_CLR_PGSERR | FLASH_CCR_CLR_STRBERR | \
                     FLASH_CCR_CLR_INCERR | FLASH_CCR_CLR_EOP)
#define SPIN_LIMIT  20000000u   /* bounded waits: a sector erase is milliseconds */

static void kick(void) { IWDG->KR = 0x0000AAAAu; }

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

static int hw_erase(void *ctx, unsigned sector)
{
    (void)ctx;
    kick();
    if (fl_done() != 0) return -1;
    FLASH->NSCR &= ~(FLASH_CR_SNB | FLASH_CR_BKSEL | FLASH_CR_PG);   /* bank 1 */
    FLASH->NSCR |= FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
    FLASH->NSCR |= FLASH_CR_START;
    int rc = fl_done();
    FLASH->NSCR &= ~FLASH_CR_SER;
    return rc;
}

static int hw_program(void *ctx, unsigned sector, const uint32_t *src)
{
    (void)ctx;
    uint32_t abs = FW_IMAGE_FLASH_BASE + sector * LU_SECTOR;
    int rc = 0;
    for (uint32_t i = 0; i < LU_SECTOR / 4u && rc == 0; i += 4) {
        volatile uint32_t *dst = (volatile uint32_t *)(abs + i * 4u);
        if (fl_done() != 0) return -1;
        FLASH->NSCR |= FLASH_CR_PG;
        dst[0] = src[i]; dst[1] = src[i + 1]; dst[2] = src[i + 2]; dst[3] = src[i + 3];
        rc = fl_done();
        FLASH->NSCR &= ~FLASH_CR_PG;
    }
    kick();
    return rc;
}

/* Reads go through flash_read_checked: a quad-word torn by a failed program reads as an error,
   not an NMI. */
int lu_hw_read(void *ctx, uint32_t off, uint8_t *dst, uint32_t n)
{
    (void)ctx;
    if (off + n > LU_SIZE) return -1;
    return flash_read_checked(off, dst, n);
}

static int hw_equal(void *ctx, unsigned sector, const uint32_t *src)
{
    uint8_t buf[256];
    const uint8_t *s = (const uint8_t *)src;
    for (uint32_t off = 0; off < LU_SECTOR; off += sizeof(buf)) {
        if (lu_hw_read(ctx, sector * LU_SECTOR + off, buf, sizeof(buf)) != 0) return -1;
        if (memcmp(buf, s + off, sizeof(buf)) != 0) return -1;
    }
    kick();
    return 0;
}

static int hw_crc(void *ctx, uint32_t *out)
{
    uint8_t buf[256];
    uint32_t c = 0;
    for (uint32_t off = 0; off < LU_SIZE; off += sizeof(buf)) {
        if (lu_hw_read(ctx, off, buf, sizeof(buf)) != 0) return -1;
        c = lu_crc32_more(c, buf, sizeof(buf));
    }
    *out = c;
    return 0;
}

static void icache_off(void)
{
    if (!(ICACHE->CR & ICACHE_CR_EN)) return;
    for (uint32_t n = 0; (ICACHE->SR & ICACHE_SR_BUSYF) && n < 100000u; n++) { }
    ICACHE->CR &= ~ICACHE_CR_EN;
    for (uint32_t n = 0; (ICACHE->CR & ICACHE_CR_EN) && n < 100000u; n++) { }
}

static void icache_on(void)
{
    ICACHE->FCR = ICACHE_FCR_CBSYENDF;
    ICACHE->CR |= ICACHE_CR_CACHEINV;
    for (uint32_t n = 0; !(ICACHE->SR & ICACHE_SR_BSYENDF) && n < 100000u; n++) { }
    ICACHE->FCR = ICACHE_FCR_CBSYENDF;
    ICACHE->CR |= ICACHE_CR_EN;
}

lu_write_t lu_hw_write(const uint32_t *img, uint32_t crc, unsigned *written, uint32_t *cycles)
{
    static const lu_flash_t io = { NULL, hw_erase, hw_program, hw_equal, hw_crc };
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool cache = (ICACHE->CR & ICACHE_CR_EN) != 0u;
    icache_off();
    if (FLASH->NSCR & FLASH_CR_LOCK) { FLASH->NSKEYR = KEY1; FLASH->NSKEYR = KEY2; }
    FLASH->NSCCR = FLASH_CLR;
    uint32_t t0 = DWT->CYCCNT;

    lu_write_t r = lu_write(&io, img, crc, written);

    uint32_t t1 = DWT->CYCCNT;
    FLASH->NSCR &= ~(FLASH_CR_SER | FLASH_CR_PG);
    FLASH->NSCR |= FLASH_CR_LOCK;
    if (cache) icache_on();
    __set_PRIMASK(primask);
    if (cycles) *cycles = t1 - t0;
    return r;
}
