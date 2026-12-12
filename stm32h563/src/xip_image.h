#ifndef XIP_IMAGE_H
#define XIP_IMAGE_H

/* xip_image — code that runs straight from the W25Q (XIP), and how the firmware finds it.
 *
 * Rarely used code is linked into `.xip*` output sections and runs from the W25Q. There are three
 * images, each with its own table, expected hash and blob slot:
 *
 *   image   section     slot       code
 *   usb     .xip        xip        the USB flash protocols, the ESP32 ROM loader and the LAN TLS
 *                                  certificate writer (src/xip_mod_*.c, lan_cert.h)
 *   seq     .xip_seq    xip_seq    the timed-sequence compiler (xip_seq_mod.c, seq_compile.c, seq_lex.c,
 *                                  seq_eval_cc.c)
 *   seqp    .xip_seqp   xip_seq    the timed-sequence planner: prepare (xip_seqp_mod.c, seq_prep.c,
 *                                  seq_split.c, seq_split_pod.c, seq_frame.c, seq_cap.c, seq_eval.c),
 *                                  at XIP_SEQ_PART_OFF in the same slot
 *   seqx    .xip_seqx   xip_seq    the sequences' third part: a run's result (seq_result.c, seq_cap_json.c) and
 *                                  the capture's plan (seq_cap_plan.c), with its own copies of the evaluator
 *                                  and the frame helpers (seq_eval_x.c, seq_frame_x.c); later the 5c planner
 *                                  pass. At XIP_SEQX_PART_OFF in the same slot
 *   seqt    .xip_seqt   xip_seq    the sequences' fourth part: a timeline's ops (seq_tl.c, seq_split_t.c),
 *                                  with its own copies of what they share with seqx. At XIP_SEQT_PART_OFF
 *   prog    .xip_prog   xip_prog   the pin programmers of prog_flash (xip_prog_mod.c, prog_<proto>.c) and
 *                                  the sensor definition compiler (sensor_def_compile.c, sensor_def_expr.c)
 *
 * Memory-mapped (XIP_RAM=0, digital v4): OCTOSPI1 maps the W25Q at 0x90000000. The usb image runs
 * at 0x90201000 (slot "xip", W25Q 0x200000 + the 4 KB header) and the prog image at 0x90241000
 * (slot "xip_prog", W25Q 0x240000), each at its own address, no copy.
 * RAM (XIP_RAM=1, the release default): both images are linked at the SAME RAM region (an
 * overlay), the adc_pool (adc_pool.h: the 64 KB shared sample buffer, idle during a session; the
 * Makefile's XIP_RAM_KB and the linker script's POOL/XIP/XIP_PROG regions). A session names the
 * image it needs and begin copies that image's slot into the region (after
 * adc_pool_overlay_begin() took the pool). Only one session runs at a time, so one region is
 * enough, and each image must fit the region (up to 64 KB; the link asserts it).
 *
 * The post-link step (tools/xip_finish.py) extracts each image as build/blobs/blob-<slot>.bin,
 * installed like any blob, and patches its length and SHA-256 into the image's expected-hash
 * record in internal flash, so the firmware knows the one image it can run. A session
 * (xip_session.h) checks the slot against it before running any of it.
 *
 * Rules, checked after every link (tools/check_xip_refs.py):
 *  - Internal code reaches XIP code only through the table at the start of the image
 *    (xip_table_t): it reads the entry's address at run time, inside a session. No direct call,
 *    and no function pointer to XIP code in internal code or data.
 *  - XIP code passes no pointer to its own functions anywhere (a callback would be called from
 *    another task or an ISR, outside the session); only the table holds XIP function addresses.
 *  - XIP objects (src/xip_mod_*.c, and the prog_<proto>.c and sensor_def_{compile,expr}.c files of the
 *    prog image) have no .data or .bss: their state lives in the session's context.
 *  - An image never refers to the other one (they share one RAM region, the adc_pool, in XIP_RAM=1 builds).
 * XIP code may call internal functions freely: the linker adds long-branch veneers.
 * Internal code may hold the address of an XIP table and of the image's start; that is all.
 *
 * Parts: one slot may hold several images (xip_seq holds seq, seqp, seqx and seqt). Each image has an offset in
 * the slot's data and a hash of its own bytes (part); the slot's blob (expected: what the manifest,
 * OTA, signing and xip_keep see) is the images back to back, each padded to its offset. A session
 * loads (or maps) only its image's part, so each part has the whole 64 KB window to itself.
 */

#include <stdint.h>
#include <stdbool.h>
#include "blob_store.h"

typedef enum { XIP_IMG_USB = 0, XIP_IMG_PROG, XIP_IMG_SEQ, XIP_IMG_SEQP, XIP_IMG_SEQX, XIP_IMG_SEQT, XIP_IMG_COUNT } xip_img_t;

#define XIP_TABLE_MAGIC  0x50495842u   /* "BXIP" */
#define XIP_ABI          4u            /* the usb image: bump when its table's entries change meaning */
#define XIP_PROG_ABI     4u            /* the prog image */
#define XIP_SEQ_ABI      4u            /* the seq image (2: prepare and result moved to seqp; 3: the result back; 4: the result to seqx) */
#define XIP_SEQP_ABI     4u            /* the seqp image (2: the result moved to seq; 3: prepare in two parts; 4: the rest in seqx) */
#define XIP_SEQX_ABI     2u            /* the seqx image (2: prepare after the schedule, seq_prep_end.c) */
#define XIP_SEQT_ABI     2u            /* the seqt image (2: a timeline's ops) */
/* Where the seqp image starts in the xip_seq slot's data: the seq image may take up to this much
   (the linker script asserts it; the mapped build links seqp at 0x90501000 + this). */
#define XIP_SEQ_PART_OFF 0x10000u
/* And the seqx image: seqp may take up to 64 KB too. */
#define XIP_SEQX_PART_OFF 0x20000u
/* And the seqt image: seqx may take up to 64 KB; seqt the rest of the slot's 252 KB of data (60 KB). */
#define XIP_SEQT_PART_OFF 0x30000u
#define XIP_SEQS_PART_OFF 0x3A000u   /* the compiler's refusal texts (seq_far_copy), up to the slot's end; read, never run */

/* The usb image's entries, by index. */
enum {
    XIP_FN_SELFTEST = 0,   /* uint32_t (*)(uint32_t seed): checksum over the image's own data */
    XIP_FN_MSC_FLASH_STEP, /* int (*)(void *ctx): msc_flash_step, a USB drive flash (msc_flash.h) */
    XIP_FN_CTRL_FLASH_STEP,/* int (*)(void *ctx): ctrl_flash_step, DFU/DfuSe and Teensy (ctrl_flash.h) */
    XIP_FN_SER_FLASH_STEP, /* int (*)(void *ctx): ser_flash_step, Arduino AVR and SAMD bootloaders (ser_flash.h) */
    XIP_FN_ESP_ROM_BEGIN,  /* int (*)(void *job): esp_rom_job_begin, the ESP32 ROM loader write (esp_rom_job.h) */
    XIP_FN_ESP_ROM_STEP,   /* int (*)(void *job): esp_rom_job_step */
    XIP_FN_USB_CHECK_STEP, /* int (*)(void *job): uc_job_step, a usb_check run (usb_check_core.h); 0 in a USB_HOST=0 build */
    XIP_FN_LAN_CERT_MAKE,  /* int (*)(void *args): lan_cert_write, the LAN TLS key and certificate (lan_cert.h) */
    XIP_FN_COUNT
};

/* The prog image's entries. The selftest is the same function as the usb image's. */
enum {
    XIP_PROG_FN_SELFTEST = 0,  /* uint32_t (*)(uint32_t seed) */
    XIP_PROG_FN_CALL,          /* int (*)(prog_ctx_t *ctx, unsigned proto, unsigned op): prog_flash.h */
    XIP_PROG_FN_SD_COMPILE,    /* int (*)(sd_define_args_t *): sd_define_up, sensor_define after its upload (sensor_port.h) */
    XIP_PROG_FN_STIM_COMPILE,  /* int (*)(sd_stim_define_args_t *): sd_stim_define_up, sensor_stimulus after its upload */
    XIP_PROG_FN_COUNT
};

/* The seq image's entries: the timed-sequence compiler (seq_compile.c, seq_lex.c). */
enum {
    XIP_SEQ_FN_SELFTEST = 0,   /* uint32_t (*)(uint32_t seed) */
    XIP_SEQ_FN_COMPILE,        /* int (*)(seq_compile_args_t *): seq_compile (seq_prog.h) */
    XIP_SEQ_FN_COUNT
};

/* The seqp image's entries: the planner (seq_prep.c and the split). */
enum {
    XIP_SEQP_FN_SELFTEST = 0,  /* uint32_t (*)(uint32_t seed) */
    XIP_SEQP_FN_PREPARE,       /* int (*)(seq_prepare_args_t *): seq_prepare (seq_run.h), before t0 only; SEQ_PREP_MORE */
    XIP_SEQP_FN_COUNT
};

/* The seqx image's entries: prepare after the schedule and the result. */
enum {
    XIP_SEQX_FN_SELFTEST = 0,  /* uint32_t (*)(uint32_t seed) */
    XIP_SEQX_FN_PREPARE_X,     /* int (*)(seq_prepare_args_t *): seq_prep_x (seq_run.h), after XIP_SEQP_FN_PREPARE */
    XIP_SEQX_FN_RESULT,        /* int (*)(seq_result_args_t *): seq_result_json (seq_run.h), after the last step */
    XIP_SEQX_FN_COUNT
};

/* The seqt image's entries. */
enum {
    XIP_SEQT_FN_SELFTEST = 0,  /* uint32_t (*)(uint32_t seed) */
    XIP_SEQT_FN_TL,            /* int (*)(seq_tl_args_t *): seq_tl_op (seq_tl.h), a timeline's open, push, poll, close */
    XIP_SEQT_FN_COUNT
};

typedef uint32_t (*xip_fn_u32_t)(uint32_t);
typedef int      (*xip_fn_ctx_t)(void *);
typedef int      (*xip_fn_ctx2_t)(void *, unsigned, unsigned);

/* An image's table, at its start: the header, then `count` entries. */
typedef struct {
    uint32_t    magic;            /* XIP_TABLE_MAGIC */
    uint32_t    abi;              /* XIP_ABI or XIP_PROG_ABI */
    uint32_t    count;            /* XIP_FN_COUNT or XIP_PROG_FN_COUNT */
    const void *fn[];
} xip_table_t;

/* In internal flash: what the post-link step found in an image. len 0 = no image (not patched). */
#define XIP_HASH_MAGIC 0x48504958u      /* "XIPH" */
typedef struct {
    uint32_t        magic;
    blob_manifest_t m;           /* len and sha256 of the image (version 0): the blob's manifest entry */
} xip_hash_t;

/* What the firmware knows about an image (xip_image.c). */
typedef struct {
    const char        *name;       /* "usb", "prog", "seq", "seqp", "seqx", "seqt" */
    blob_id_t          blob;       /* the slot that holds it: BLOB_XIP, BLOB_XIP_PROG, BLOB_XIP_SEQ */
    const xip_table_t *table;      /* where it is linked: its table (also its first byte) */
    const uint8_t     *region_end; /* the most it may take */
    const xip_hash_t  *expected;   /* the slot's whole blob */
    uint32_t           abi, count; /* what the table must say */
    const xip_hash_t  *part;       /* this image's own bytes (== expected when it is the whole blob) */
    uint32_t           offset;     /* where they start in the slot's data */
} xip_image_t;

const xip_image_t *xip_image(xip_img_t img);
/* The expected hash of the usb image (the older call), or of any image. */
const xip_hash_t *xip_image_expected(void);
const xip_hash_t *xip_image_expected_of(xip_img_t img);

/* This board can run code from the W25Q: its chip-select is on an OCTOSPI1 NCS pin
   (board_caps()->qspi_cs_ncs_pins, digital v4), or the build runs the images from RAM. The xip
   and xip_prog blob slots are listed only then. */
bool xip_supported(void);

/* The tables (the first bytes of each image) and where the regions end. In RAM builds both images
   start at the same address. */
extern const xip_table_t xip_table, xip_prog_table, xip_seq_table, xip_seqp_table, xip_seqx_table, xip_seqt_table;
extern const uint8_t __xip_start[], __xip_end[], __xip_region_end[];
extern const uint8_t __xip_prog_start[], __xip_prog_end[], __xip_prog_region_end[];
extern const uint8_t __xip_seq_start[], __xip_seq_end[], __xip_seq_region_end[];
extern const uint8_t __xip_seqp_start[], __xip_seqp_end[], __xip_seqp_region_end[];
extern const uint8_t __xip_seqx_start[], __xip_seqx_end[], __xip_seqx_region_end[];
extern const uint8_t __xip_seqt_start[], __xip_seqt_end[], __xip_seqt_region_end[];

#endif /* XIP_IMAGE_H */
