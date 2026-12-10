/* xip_seqx_mod.c — runs from the W25Q (xip_image.h): the seqx image's table and dispatch.
 *
 * The seqx image is the third part of the timed sequences, in the xip_seq slot at XIP_SEQX_PART_OFF: a run's
 * result (seq_result.c, seq_cap_json.c) and prepare after the schedule (seq_prep_end.c, seq_fset.c, seq_cap_plan.c),
 * linked into .xip_seqx by name and built with SEQ_EVAL_X: its own copies of the evaluator and the frame helpers
 * (seq_eval_x.c, seq_frame_x.c). It keeps no static state; the run's heap holds everything. */
#include "xip_image.h"
#include "seq_prog.h"
#include "seq_run.h"
#include "seq_tl.h"
#include "xip_session.h"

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

/* Prepare after the schedule (seq_prep_end.c, seq_run.h SEQ_PREP_MORE). */
static int prepare_x_entry(void *ctx)
{
    seq_prepare_args_t *a = (seq_prepare_args_t *)ctx;
    a->rc = seq_prep_x(a->r, a->err);
    return a->rc;
}

/* The result of a finished run. */
static int result_entry(void *ctx)
{
    seq_result_args_t *a = (seq_result_args_t *)ctx;
    a->n = seq_result_json(a->r, a->out, a->cap);
    return 0;
}

/* A timeline's op (seq_tl.c). Its items plan best effort here: the pod's split (the bounded level) is the seqp
   image's, r->h.split_prep is NULL after prepare. */
static int tl_entry(void *ctx)
{
    seq_tl_args_t *a = (seq_tl_args_t *)ctx;
    a->plan = NULL;
    a->xip_us = xip_session_last_begin_us();
    a->xip_reused = xip_session_last_reused();
    return seq_tl_op(a);
}

__attribute__((section(".xip_seqx.table"), used))
const xip_table_t xip_seqx_table = {
    XIP_TABLE_MAGIC, XIP_SEQX_ABI, XIP_SEQX_FN_COUNT,
    { [XIP_SEQX_FN_SELFTEST] = (const void *)selftest,
      [XIP_SEQX_FN_PREPARE_X] = (const void *)prepare_x_entry,
      [XIP_SEQX_FN_RESULT] = (const void *)result_entry,
      [XIP_SEQX_FN_TL] = (const void *)tl_entry },
};
