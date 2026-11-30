/*
 * xip_mod_esp_rom.c — the ESP32 ROM-loader write as a non-blocking state machine (see
 * esp_rom_job.h).  Portable: everything hardware comes in through esp_rom_io_t.
 *
 * Runs from the W25Q (xip_image.h, the usb image): the job's state is in the esp_rom_job_t and the
 * esp_rom_work_t its caller owns, nothing is static.  esp_rom_run.c opens the session around a job
 * and calls begin and step through the image's table.
 */
#include "esp_rom_job.h"
#include "bp_log.h"

#include <string.h>
#include <stdio.h>

/* ---- ROM protocol constants ---------------------------------------------- */
#define OP_FLASH_BEGIN     0x02
#define OP_FLASH_DATA      0x03
#define OP_FLASH_END       0x04
#define OP_SYNC            0x08
#define OP_READ_REG        0x0A
#define OP_SPI_SET_PARAMS  0x0B
#define OP_SPI_ATTACH      0x0D
#define OP_CHANGE_BAUDRATE 0x0F
#define OP_SPI_FLASH_MD5   0x13

#define CHECKSUM_MAGIC     0xEF
#define CHIP_DETECT_MAGIC_REG 0x40001000u

#define SLIP_END           0xC0
#define SLIP_ESC           0xDB
#define SLIP_ESC_END       0xDC
#define SLIP_ESC_ESC       0xDD

#define REPLY_PENDING      1

#define W(j) ((j)->w)

/* The running MD5 of the data written (RFC 1321), checked against the ROM's own MD5 of the region.
   Here and not mbedTLS md5.c: mbedTLS's md.c and PSA hash code reference its MD5 whenever it is
   built, so the library's copy (about 2.3 KB with its dispatch) could not move into this image;
   with MBEDTLS_MD5_C off it is gone from internal flash and this one lives in the W25Q image.
   No mutable statics (the context is in esp_rom_work_t.md5); a flash-integrity check, not a
   security function. */
typedef struct {
    uint32_t st[4];
    uint64_t bytes;
    uint8_t  buf[64];
} md5_ctx_t;
_Static_assert(sizeof(md5_ctx_t) <= sizeof(((esp_rom_work_t *)0)->md5),
               "esp_rom_work_t.md5 is too small for an md5_ctx_t");
#define MD5(j) ((md5_ctx_t *)(void *)W(j)->md5)

static const uint8_t md5_shift[16] = { 7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21 };
/* K[i] = floor(2^32 * |sin(i + 1)|) */
static const uint32_t md5_k[64] = {
    0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
    0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
    0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
    0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
    0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
    0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
    0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
    0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391,
};

static void md5_block(uint32_t st[4], const uint8_t *p)
{
    uint32_t m[16], a = st[0], b = st[1], c = st[2], d = st[3];
    for (int i = 0; i < 16; i++)
        m[i] = (uint32_t)p[4 * i] | (uint32_t)p[4 * i + 1] << 8 | (uint32_t)p[4 * i + 2] << 16 | (uint32_t)p[4 * i + 3] << 24;
    for (int i = 0; i < 64; i++) {
        uint32_t f; int g;
        switch (i >> 4) {
        case 0:  f = (b & c) | (~b & d); g = i; break;
        case 1:  f = (d & b) | (~d & c); g = (5 * i + 1) & 15; break;
        case 2:  f = b ^ c ^ d;          g = (3 * i + 5) & 15; break;
        default: f = c ^ (b | ~d);       g = (7 * i) & 15; break;
        }
        uint32_t t = a + f + md5_k[i] + m[g];
        uint32_t r = md5_shift[(i >> 4) * 4 + (i & 3)];
        a = d; d = c; c = b;
        b += (t << r) | (t >> (32u - r));
    }
    st[0] += a; st[1] += b; st[2] += c; st[3] += d;
}

static void md5_starts(md5_ctx_t *x)
{
    x->st[0] = 0x67452301u; x->st[1] = 0xefcdab89u; x->st[2] = 0x98badcfeu; x->st[3] = 0x10325476u;
    x->bytes = 0;
}

static void md5_update(md5_ctx_t *x, const uint8_t *d, size_t n)
{
    size_t have = (size_t)(x->bytes & 63u);
    x->bytes += n;
    while (n) {
        size_t take = 64u - have < n ? 64u - have : n;
        memcpy(x->buf + have, d, take);
        have += take; d += take; n -= take;
        if (have == 64u) { md5_block(x->st, x->buf); have = 0; }
    }
}

static void md5_finish(md5_ctx_t *x, uint8_t out[16])
{
    uint64_t bits = x->bytes * 8u;
    static const uint8_t pad[64] = { 0x80 };
    size_t have = (size_t)(x->bytes & 63u);
    md5_update(x, pad, have < 56u ? 56u - have : 120u - have);
    uint8_t len[8];
    for (int i = 0; i < 8; i++) len[i] = (uint8_t)(bits >> (8 * i));
    md5_update(x, len, 8);
    for (int i = 0; i < 16; i++) out[i] = (uint8_t)(x->st[i >> 2] >> (8 * (i & 3)));
}

static void put_le32(uint8_t *p, uint32_t v)
{ p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static bool reached(uint32_t now, uint32_t deadline) { return (int32_t)(now - deadline) >= 0; }

/* ---- command out ------------------------------------------------------------ */

static void send_cmd(esp_rom_job_t *j, uint8_t op, const uint8_t *data, uint16_t dlen,
                     uint32_t checksum, uint32_t timeout_ms)
{
    /* SLIP-encode the 8-byte header and the data straight into s_slip (no unencoded copy). */
    uint8_t h[8];
    h[0] = 0x00; h[1] = op;
    h[2] = (uint8_t)dlen; h[3] = (uint8_t)(dlen >> 8);
    put_le32(h + 4, checksum);

    uint8_t *w = W(j)->slip;
    *w++ = SLIP_END;
    for (uint32_t i = 0; i < 8u + dlen; i++) {
        uint8_t b = (i < 8u) ? h[i] : data[i - 8u];
        if (b == SLIP_END)      { *w++ = SLIP_ESC; *w++ = SLIP_ESC_END; }
        else if (b == SLIP_ESC) { *w++ = SLIP_ESC; *w++ = SLIP_ESC_ESC; }
        else                    *w++ = b;
    }
    *w++ = SLIP_END;

    j->op = op;
    j->in_frame = false; j->esc = false; j->rn = 0;
    uint32_t wire_ms = j->io->send(W(j)->slip, (uint32_t)(w - W(j)->slip));
    j->deadline = j->io->now_ms() + wire_ms + timeout_ms;
}

/* ---- reply in ---------------------------------------------------------------- */

/* One complete frame in s_resp[0..rn): REPLY_PENDING if it is not the answer to the command in
   flight (a runt, a late reply to an earlier command, the extra SYNC replies), else 0 or the
   ROM's error as -(100 + code). */
static int eval_frame(esp_rom_job_t *j)
{
    uint32_t n = j->rn;
    const uint8_t *resp = W(j)->resp;
    if (n < 8 + 2 || resp[0] != 0x01 || resp[1] != j->op) return REPLY_PENDING;
    uint16_t size = (uint16_t)(resp[2] | (resp[3] << 8));
    if (8u + size > n) return REPLY_PENDING;
    if (j->status_len == 0)   /* the SYNC reply carries only the status: 4 bytes on the C3 ROM */
        j->status_len = (size == 4) ? 4 : 2;
    if (size < j->status_len) return REPLY_PENDING;
    const uint8_t *body = resp + 8;
    uint8_t status = body[size - j->status_len];
    if (status != 0) return -(100 + (int)body[size - j->status_len + 1]);
    W(j)->value   = (uint32_t)resp[4] | ((uint32_t)resp[5] << 8) |
                    ((uint32_t)resp[6] << 16) | ((uint32_t)resp[7] << 24);
    W(j)->payload = body;
    W(j)->plen    = (int)size - j->status_len;
    return 0;
}

/* Drain what arrived: 0 / -(100+code) once the answer is in, -1 past the deadline, else
   REPLY_PENDING. */
static int poll_reply(esp_rom_job_t *j)
{
    int c;
    while ((c = j->io->rx_byte()) >= 0) {
        if (c == SLIP_END) {
            if (j->in_frame && j->rn > 0) {
                int r = eval_frame(j);
                j->rn = 0; j->esc = false;
                if (r != REPLY_PENDING) return r;
            }
            j->in_frame = true;           /* an END also opens the next frame */
            continue;
        }
        if (!j->in_frame) continue;       /* noise before the first END */
        if (j->esc) {
            c = (c == SLIP_ESC_END) ? SLIP_END : (c == SLIP_ESC_ESC) ? SLIP_ESC : c;
            j->esc = false;
        } else if (c == SLIP_ESC) {
            j->esc = true;
            continue;
        }
        if (j->rn < sizeof(W(j)->resp)) W(j)->resp[j->rn++] = (uint8_t)c;
    }
    return reached(j->io->now_ms(), j->deadline) ? -1 : REPLY_PENDING;
}

/* ---- steps --------------------------------------------------------------------- */

static void finish(esp_rom_job_t *j, int result)
{
    if (result < 0) j->failed_phase = j->phase;
    j->result = result;
    j->phase  = ESP_ROM_DONE;
    if (W(j)) memset(MD5(j), 0, sizeof(*MD5(j)));
}

static void send_sync(esp_rom_job_t *j)
{
    uint8_t d[36];
    d[0] = 0x07; d[1] = 0x07; d[2] = 0x12; d[3] = 0x20;
    memset(d + 4, 0x55, 32);
    send_cmd(j, OP_SYNC, d, sizeof(d), 0, ESP_ROM_SYNC_TIMEOUT_MS);
}

static void send_pkt(esp_rom_job_t *j)
{
    send_cmd(j, OP_FLASH_DATA, W(j)->pkt, (uint16_t)sizeof(W(j)->pkt), W(j)->pkt_chk, ESP_ROM_DATA_TIMEOUT_MS);
}

/* Read block j->seq once (it is hashed once), pad it and send it. false = the source failed. */
static bool send_block(esp_rom_job_t *j)
{
    uint32_t off = j->seq * ESP_ROM_BLOCK;
    uint32_t n = (j->len - off < ESP_ROM_BLOCK) ? j->len - off : ESP_ROM_BLOCK;
    put_le32(W(j)->pkt + 0, ESP_ROM_BLOCK);   /* data length (padded) */
    put_le32(W(j)->pkt + 4, j->seq);
    put_le32(W(j)->pkt + 8, 0);
    put_le32(W(j)->pkt + 12, 0);
    if (!j->io->read) {
        memset(W(j)->pkt + 16, 0xFF, n);
    } else if (j->io->read(j->io->read_ctx, off, W(j)->pkt + 16, n) != 0) {
        LOG_E("[espflash] reading the image at %lu failed\n", (unsigned long)off);
        return false;
    }
    md5_update(MD5(j), W(j)->pkt + 16, n);
    if (n < ESP_ROM_BLOCK) memset(W(j)->pkt + 16 + n, 0xFF, ESP_ROM_BLOCK - n);
    uint32_t chk = CHECKSUM_MAGIC;        /* covers only the block bytes (esptool convention) */
    for (uint32_t i = 0; i < ESP_ROM_BLOCK; i++) chk ^= W(j)->pkt[16 + i];
    W(j)->pkt_chk = chk;
    j->attempt = 1;
    send_pkt(j);
    return true;
}

static void send_md5(esp_rom_job_t *j)
{
    uint8_t m[16];
    put_le32(m + 0, j->offset); put_le32(m + 4, j->len);
    put_le32(m + 8, 0);         put_le32(m + 12, 0);
    /* esptool allows 8 s per MB for the ROM's MD5; twice that, plus the reply. */
    uint32_t timeout = 5000u + (j->len / 1024u) * 16u;
    send_cmd(j, OP_SPI_FLASH_MD5, m, sizeof(m), 0, timeout);
}

static void send_end(esp_rom_job_t *j, int result)
{
    uint8_t e[4]; put_le32(e, 1);         /* stay in the loader: the caller resets the C3 */
    W(j)->pending_result = result;
    j->phase = ESP_ROM_END;
    send_cmd(j, OP_FLASH_END, e, sizeof(e), 0, 1000);
}

static void send_attach(esp_rom_job_t *j)
{
    /* SPI_ATTACH(0): default flash pins.  Non-fatal: the flash is usually attached already;
       FLASH_BEGIN/DATA and the MD5 are the real gates. */
    uint8_t a[8] = {0};
    j->phase = ESP_ROM_ATTACH;
    send_cmd(j, OP_SPI_ATTACH, a, sizeof(a), 0, 1000);
}

static void send_begin(esp_rom_job_t *j)
{
    /* The original ESP32's ROM takes 4 words.  Every later ROM sets
       SPI_FLASH_SUPPORTS_ENCRYPTED_FLASH, so esptool appends a 5th (encrypted=0). */
    uint8_t b[20];
    uint16_t n = (j->chip_magic == ESP_MAGIC_ESP32) ? 16 : 20;
    put_le32(b + 0, j->len);          /* erase size  */
    put_le32(b + 4, j->blocks);       /* packets     */
    put_le32(b + 8, ESP_ROM_BLOCK);   /* packet size */
    put_le32(b + 12, j->offset);
    put_le32(b + 16, 0);              /* not encrypted */
    log_printf("[espflash] FLASH_BEGIN (%lu blocks, erasing)...\n", (unsigned long)j->blocks);
    j->phase = ESP_ROM_BEGIN;
    send_cmd(j, OP_FLASH_BEGIN, b, n, 0, ESP_ROM_BEGIN_TIMEOUT_MS);
}

int esp_rom_job_begin(esp_rom_job_t *j)
{
    const esp_rom_io_t *io = j->io;
    if (!io || !io->send || !io->rx_byte || !io->now_ms || !j->w ||
        (!j->sync_only && j->len == 0)) {
        finish(j, ESP_ROM_ERR_ARGS);
        return 0;
    }
    memset(MD5(j), 0, sizeof(*MD5(j)));
    if (!j->sync_only) {
        j->blocks = (j->len + ESP_ROM_BLOCK - 1) / ESP_ROM_BLOCK;
        md5_starts(MD5(j));
        log_printf("[espflash] %s %lu bytes at 0x%06lx\n", io->read ? "programming" : "erasing",
                   (unsigned long)j->len, (unsigned long)j->offset);
    }
    j->phase = ESP_ROM_SYNC;
    j->attempt = 1;
    send_sync(j);
    return 1;
}

int esp_rom_job_step(esp_rom_job_t *j)
{
    if (j->phase == ESP_ROM_IDLE || j->phase == ESP_ROM_DONE) return 0;
    int r = poll_reply(j);
    if (r == REPLY_PENDING) return 1;

    switch (j->phase) {
    case ESP_ROM_SYNC:
        if (r == 0) {
            uint8_t d[4]; put_le32(d, CHIP_DETECT_MAGIC_REG);
            j->phase = ESP_ROM_MAGIC;
            send_cmd(j, OP_READ_REG, d, sizeof(d), 0, 200);
        } else if (j->attempt < ESP_ROM_SYNC_ATTEMPTS) {
            j->attempt++;
            send_sync(j);
        } else {
            LOG_E("[espflash] SYNC failed\n");
            finish(j, ESP_ROM_ERR_SYNC);
        }
        break;

    case ESP_ROM_MAGIC: {
        if (r == 0) j->chip_magic = W(j)->value;
        log_printf("[espflash] %s ROM synced (magic 0x%08lx)\n", esp_rom_chip_name(j->chip_magic),
                   (unsigned long)j->chip_magic);
        if (j->sync_only) { finish(j, ESP_ROM_OK); break; }
        if (r == 0 && j->chip_magic == ESP_MAGIC_ESP8266) {
            log_printf("[espflash] ESP8266: not supported\n");
            finish(j, ESP_ROM_ERR_CHIP);
            break;
        }
        if (j->opts.baud && j->io->set_baud) {
            /* CHANGE_BAUDRATE(new, 0): the second word is the old rate only for esptool's stub. */
            uint8_t d[8]; put_le32(d, j->opts.baud); put_le32(d + 4, 0);
            j->phase = ESP_ROM_BAUD;
            send_cmd(j, OP_CHANGE_BAUDRATE, d, sizeof(d), 0, 1000);
            break;
        }
        send_attach(j);
        break;
    }

    case ESP_ROM_BAUD:
        if (r == 0) {
            /* The answer came at the old rate; the ROM switches after sending it.  If our UART
               cannot follow, nothing more gets through: stop here, not 40 s later. */
            if (j->io->set_baud(j->opts.baud) != 0) {
                LOG_W("[espflash] could not switch our UART to %lu baud\n",
                      (unsigned long)j->opts.baud);
                finish(j, ESP_ROM_ERR_BAUD);
                break;
            }
            j->baud = j->opts.baud;
            log_printf("[espflash] baud rate now %lu\n", (unsigned long)j->opts.baud);
        } else {
            LOG_W("[espflash] CHANGE_BAUDRATE refused (rc %d): staying at the old rate\n", r);
        }
        send_attach(j);
        break;

    case ESP_ROM_ATTACH:
        if (r != 0) LOG_W("[espflash] SPI_ATTACH warning (continuing)\n");
        if (j->opts.flash_size) {
            /* SPI_SET_PARAMS(id, total size, 64 KB block, 4 KB sector, 256 B page, status mask):
               esptool sends it in ROM mode too, else the ROM refuses writes past its default. */
            uint8_t p[24];
            put_le32(p + 0, 0);
            put_le32(p + 4, j->opts.flash_size);
            put_le32(p + 8, 64u * 1024u);
            put_le32(p + 12, 4096u);
            put_le32(p + 16, 256u);
            put_le32(p + 20, 0xFFFFu);
            j->phase = ESP_ROM_PARAMS;
            send_cmd(j, OP_SPI_SET_PARAMS, p, sizeof(p), 0, 1000);
            break;
        }
        send_begin(j);
        break;

    case ESP_ROM_PARAMS:
        if (r != 0) LOG_W("[espflash] SPI_SET_PARAMS warning (rc %d, continuing)\n", r);
        send_begin(j);
        break;

    case ESP_ROM_BEGIN:
        if (r != 0) {
            LOG_E("[espflash] FLASH_BEGIN failed (rc %d)\n", r);
            finish(j, ESP_ROM_ERR_BEGIN);
            break;
        }
        j->phase = ESP_ROM_DATA;
        j->seq = 0;
        if (!send_block(j)) finish(j, ESP_ROM_ERR_READ);
        break;

    case ESP_ROM_DATA:
        if (r != 0) {
            LOG_W("[espflash] FLASH_DATA block %lu/%lu attempt %d failed (rc %d)\n",
                  (unsigned long)(j->seq + 1), (unsigned long)j->blocks, j->attempt, r);
            if (j->attempt >= ESP_ROM_DATA_ATTEMPTS) { finish(j, ESP_ROM_ERR_DATA); break; }
            if (j->attempt == 1) j->resends++;
            j->attempt++;
            send_pkt(j);                  /* the ROM accepts the same seq again (esptool) */
            break;
        }
        if ((j->seq & 0x3F) == 0 || j->seq == j->blocks - 1)
            log_printf("[espflash]  block %lu/%lu\n", (unsigned long)(j->seq + 1),
                       (unsigned long)j->blocks);
        if (++j->seq < j->blocks) {
            if (!send_block(j)) finish(j, ESP_ROM_ERR_READ);
            break;
        }
        {
            uint8_t want[16];
            md5_finish(MD5(j), want);
            for (int i = 0; i < 16; i++) snprintf(j->want_md5 + i * 2, 3, "%02x", want[i]);
        }
        j->phase = ESP_ROM_MD5;
        j->attempt = 1;
        send_md5(j);
        break;

    case ESP_ROM_MD5:
        if (r == 0 && W(j)->plen >= 32) {
            memcpy(j->got_md5, W(j)->payload, 32);
            j->got_md5[32] = '\0';
            if (memcmp(j->got_md5, j->want_md5, 32) != 0) {
                LOG_E("[espflash] MD5 MISMATCH: the chip does not hold the image\n");
                log_printf("[espflash]   want %s\n", j->want_md5);
                log_printf("[espflash]   got  %s\n", j->got_md5);
                finish(j, ESP_ROM_ERR_MD5);
                break;
            }
            log_printf("[espflash] MD5 verified (%s)\n", j->want_md5);
            send_end(j, ESP_ROM_OK);
            break;
        }
        LOG_W("[espflash] MD5 read attempt %d failed (rc %d)\n", j->attempt, r == 0 ? -2 : r);
        if (j->attempt < ESP_ROM_MD5_ATTEMPTS) {
            j->attempt++;
            j->md5_retries++;
            send_md5(j);
            break;
        }
        /* Every block was acknowledged, and the ROM checks each one's checksum before it writes
           it: the image is most likely there.  Report it unverified rather than failed and let
           the caller boot it; a C3 that does not come up is caught by its boot event. */
        log_printf("[espflash] MD5 never came back: every block was acknowledged, write unverified\n");
        send_end(j, ESP_ROM_UNVERIFIED);
        break;

    case ESP_ROM_END:
        finish(j, W(j)->pending_result);      /* FLASH_END's own answer does not matter */
        break;

    default:
        finish(j, ESP_ROM_ERR_ARGS);
        break;
    }
    return j->phase != ESP_ROM_DONE;
}
