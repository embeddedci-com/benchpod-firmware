/* xip_seqt_mod.c — runs from the W25Q (xip_image.h): the seqt image's table and dispatch.
 *
 * The seqt image is the fourth part of the timed sequences, in the xip_seq slot at XIP_SEQT_PART_OFF, for a
 * timeline's ops (seq_tl.c, seq_split_t.c; the seqx image is full with the result and prepare's second half), with
 * its own copies of the evaluator, the frame helpers and the fault texts (seq_eval_t.c, seq_frame_t.c, seq_fm_t.c). A session loads one part at a
 * time, so nothing here calls into another part. It keeps no static state. */
#include "xip_image.h"
#include "seq_run.h"
#include "seq_tl.h"
#include "xip_session.h"
#include "seq_pod.h"

#include <stdint.h>

static const char k_probe[] = "BenchPod XIP self-test: code and constants from the W25Q";

/* Internal flash (the veneer test): FNV-1a over a byte. */
uint32_t xip_core_fnv_step(uint32_t h, uint8_t b);

static uint32_t selftest(uint32_t seed)
{
    uint32_t h = 2166136261u ^ seed;
    for (unsigned i = 0; i < sizeof(k_probe) - 1u; i++) h = xip_core_fnv_step(h, (uint8_t)k_probe[i]);
    return h;
}

/* A timeline's op (seq_tl.c), its items split by this image's copy of the pod's split (seq_split_pod_t.c):
   r->h.split_prep is NULL after prepare (the seqp image's) and again after the op. */
static int tl_entry(void *ctx)
{
    seq_tl_args_t *a = (seq_tl_args_t *)ctx;
    a->plan = seq_pod_tl_plan;
    a->xip_us = xip_session_last_begin_us();
    a->xip_reused = xip_session_last_reused();
    a->r->h.split_prep = seq_pod_split_prep_x;
    const int rc = seq_tl_op(a);
    a->plan = NULL;  /* no pointers into the overlay after session exit */
    a->r->h.split_prep = NULL;
    return rc;
}

__attribute__((section(".xip_seqt.table"), used))
const xip_table_t xip_seqt_table = {
    XIP_TABLE_MAGIC, XIP_SEQT_ABI, XIP_SEQT_FN_COUNT,
    { [XIP_SEQT_FN_SELFTEST] = (const void *)selftest,
      [XIP_SEQT_FN_TL] = (const void *)tl_entry },
};
