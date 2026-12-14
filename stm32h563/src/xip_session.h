#ifndef XIP_SESSION_H
#define XIP_SESSION_H

/* xip_session — running code from the W25Q image (xip_image.h).
 *
 * A session owns the quad bus from begin to end: it quiesces the gateware's PSRAM masters and takes
 * the bus (w25q_session_open), so no capture, DAC replay, upload or update runs meanwhile
 * (heavy_in_flight() reports it, BP0048). It runs on the hw worker task only.
 *
 * Modes:
 *  - mapped: the W25Q's chip-select is on an OCTOSPI1 NCS pin (digital v4 PB6, or a dev build with
 *    XIP_BODGE_PB6=1 on a board with a wire to PB6). The controller maps the W25Q at 0x90000000 and
 *    the CPU runs the image in place. Indirect commands meanwhile go through xspi_guard, which
 *    unmaps and maps again around them.
 *  - ram: a build with XIP_RAM=1 (the release default) links the images over the adc_pool (the
 *    shared sample buffer, adc_pool.h) instead; begin takes the pool (XIP_ERR_POOL_BUSY while a
 *    capture or upload uses it, and any kept trace is gone except for scratch-only maintenance) and copies the slot there. Runs on any
 *    board: everything but the memory-mapped execution is the same.
 *
 * begin(img) checks the image's slot length and SHA-256 against the image this firmware was linked
 * with (xip_image_expected_of()) over the bytes it is about to run, and the table's magic, ABI and
 * count. One session at a time: the two images share the RAM region (ram mode) and the bus.
 */

#include <stdbool.h>
#include <stdint.h>
#include "xip_image.h"

typedef enum { XIP_MODE_NONE = 0, XIP_MODE_MAPPED, XIP_MODE_RAM } xip_mode_t;

typedef enum {
    XIP_OK = 0,
    XIP_ERR_UNSUPPORTED,   /* this board or build cannot run W25Q code */
    XIP_ERR_NO_IMAGE,      /* the firmware was linked without an image */
    XIP_ERR_SLOT,          /* the slot is empty or holds another build's image */
    XIP_ERR_BUS,           /* the bus could not be taken */
    XIP_ERR_MAP,           /* memory-mapped mode could not be entered */
    XIP_ERR_HASH,          /* the bytes read back do not match the expected SHA-256 */
    XIP_ERR_TABLE,         /* bad table magic, ABI or count */
    XIP_ERR_ACTIVE,        /* a session is already running */
    XIP_ERR_POOL_BUSY,     /* RAM mode: a capture or upload is using the adc_pool the image overlays */
} xip_err_t;

xip_mode_t  xip_mode(void);
const char *xip_mode_name(xip_mode_t m);
const char *xip_err_text(xip_err_t e);

/* Would a session for `img` find its image: the board and build can run it, the firmware was linked
   with it and the blob slot holds that image (length and SHA-256 as recorded at install time, not
   re-read)? XIP_OK or the error begin would answer for these. Takes nothing: for a caller that
   wants to refuse early (sensor_define, before the upload). */
xip_err_t xip_image_check_slot(xip_img_t img);

/* Start a session for image `img` (xip_image.h): XIP_ERR_ACTIVE while another session, of either
   image, runs (they share the RAM region (the adc_pool) and the bus). Release with xip_session_end on every path. */
xip_err_t xip_session_begin(xip_img_t img);
xip_img_t xip_session_image(void);   /* the image of the running session (meaningful while active) */
/* xip_err_text with the image's own slot named. */
const char *xip_img_err_text(xip_img_t img, xip_err_t e);
/* Call the running image's table entry `fn` (XIP_FN_* or XIP_PROG_FN_*) with one argument. Inside a session only. */
uint32_t  xip_session_call_u32(unsigned fn, uint32_t arg);
/* Call entry `fn` with a context pointer (heap memory the caller owns). -1 outside a session. */
int       xip_session_call_ctx(unsigned fn, void *ctx);
/* The same with two more arguments (the prog image's XIP_PROG_FN_CALL). */
int       xip_session_call_ctx2(unsigned fn, void *ctx, unsigned a, unsigned b);
void      xip_session_end(void);
bool      xip_session_active(void);

/* Timing of the last begin (us), for the command's reply. */
uint32_t  xip_session_last_begin_us(void);
/* Did the last session reuse the image still in RAM (XIP_RAM builds; hash checked, no W25Q copy)? */
bool      xip_session_last_reused(void);
/* XIP_RAM=1: while on, a session of the image kept in the pool skips the CRC of the copy when nothing took the pool
   since it was loaded and checked: no new generation (adc_pool_take: captures, uploads, SCPI traces) and no scratch
   (adc_pool_scratch: SCPI replies, sensor and I2C-LA reads, console diagnostics). A timeline's push, poll and close
   (seq_port.c) turn it on: they run every few ms, and the CRC was 0.3 ms of each. */
void      xip_session_trust_kept(bool on);

#endif /* XIP_SESSION_H */
