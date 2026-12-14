/* xip_image.c — see xip_image.h. Internal flash. */
#include "xip_image.h"
#include "board_caps.h"

/* Patched after the link by tools/xip_finish.py (objcopy --update-section .xip_hash and
   .xip_prog_hash). */
__attribute__((section(".xip_hash"), used))
const xip_hash_t xip_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };
__attribute__((section(".xip_usb_hash"), used))
const xip_hash_t xip_usb_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };
__attribute__((section(".xip_maint_hash"), used))
const xip_hash_t xip_maint_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };
__attribute__((section(".xip_prog_hash"), used))
const xip_hash_t xip_prog_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };

__attribute__((section(".xip_seq_hash"), used))
const xip_hash_t xip_seq_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };   /* the slot's blob: all three parts */
__attribute__((section(".xip_seqc_hash"), used))
const xip_hash_t xip_seqc_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };  /* the compiler part */
__attribute__((section(".xip_seqp_hash"), used))
const xip_hash_t xip_seqp_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };  /* the planner part */
__attribute__((section(".xip_seqx_hash"), used))
const xip_hash_t xip_seqx_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };  /* the third part */
__attribute__((section(".xip_seqt_hash"), used))
const xip_hash_t xip_seqt_expected = { XIP_HASH_MAGIC, { 0u, 0u, { 0 } } };  /* the fourth part */

static const xip_image_t k_images[XIP_IMG_COUNT] = {
    [XIP_IMG_USB]  = { "usb",  BLOB_XIP,      &xip_table,      __xip_region_end,      &xip_expected,
                       XIP_ABI,      XIP_FN_COUNT,      &xip_usb_expected,  0u },
    [XIP_IMG_MAINT] = { "maint", BLOB_XIP, &xip_maint_table, __xip_maint_region_end, &xip_expected,
                        XIP_MAINT_ABI, XIP_MAINT_COUNT, &xip_maint_expected, XIP_MAINT_OFF },
    [XIP_IMG_PROG] = { "prog", BLOB_XIP_PROG, &xip_prog_table, __xip_prog_region_end, &xip_prog_expected,
                       XIP_PROG_ABI, XIP_PROG_FN_COUNT, &xip_prog_expected, 0u },
    [XIP_IMG_SEQ]  = { "seq",  BLOB_XIP_SEQ,  &xip_seq_table,  __xip_seq_region_end,  &xip_seq_expected,
                       XIP_SEQ_ABI,  XIP_SEQ_FN_COUNT,  &xip_seqc_expected, 0u },
    [XIP_IMG_SEQP] = { "seqp", BLOB_XIP_SEQ,  &xip_seqp_table, __xip_seqp_region_end, &xip_seq_expected,
                       XIP_SEQP_ABI, XIP_SEQP_FN_COUNT, &xip_seqp_expected, XIP_SEQ_PART_OFF },
    [XIP_IMG_SEQX] = { "seqx", BLOB_XIP_SEQ,  &xip_seqx_table, __xip_seqx_region_end, &xip_seq_expected,
                       XIP_SEQX_ABI, XIP_SEQX_FN_COUNT, &xip_seqx_expected, XIP_SEQX_PART_OFF },
    [XIP_IMG_SEQT] = { "seqt", BLOB_XIP_SEQ,  &xip_seqt_table, __xip_seqt_region_end, &xip_seq_expected,
                       XIP_SEQT_ABI, XIP_SEQT_FN_COUNT, &xip_seqt_expected, XIP_SEQT_PART_OFF },
};

const xip_image_t *xip_image(xip_img_t img) { return img < XIP_IMG_COUNT ? &k_images[img] : 0; }

const xip_hash_t *xip_image_expected(void) { return &xip_expected; }
const xip_hash_t *xip_image_expected_of(xip_img_t img) { return img < XIP_IMG_COUNT ? k_images[img].expected : 0; }

bool xip_supported(void)
{
#if defined(BENCHPOD_XIP_RAM) || defined(BENCHPOD_XIP_BODGE_PB6)
    return true;    /* dev builds that run the image on boards without the v4 chip-select */
#else
    return board_caps()->qspi_cs_ncs_pins;
#endif
}

uint32_t xip_core_fnv_step(uint32_t h, uint8_t b) { return (h ^ b) * 16777619u; }
