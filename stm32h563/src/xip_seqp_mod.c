/* xip_seqp_mod.c — runs from the W25Q (xip_image.h): the seqp image's table and dispatch.
 *
 * The seqp image is the planner of timed sequences: prepare (seq_prep.c, the static split seq_split.c
 * and the pod's split seq_split_pod.c), the evaluator (seq_eval.c) and the capture's plan (seq_cap.c), linked
 * into .xip_seqp by name. It sits in the xip_seq slot after the compiler (XIP_SEQ_PART_OFF) and runs
 * in its own session for prepare, before t0. A run with a capture is prepared in three sessions: this image
 * (PREPARE, SEQ_PREP_MORE), the seqx image (the capture's plan), this image again (FINISH). The result is the
 * seqx image (xip_seqx_mod.c). The body runs from internal flash with the image gone (the pool is free for the
 * steps that use it). */
#include "xip_image.h"
#include "seq_prog.h"
#include "seq_run.h"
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

static int prepare_entry(void *ctx)
{
    seq_prepare_args_t *a = (seq_prepare_args_t *)ctx;
    /* the pod's split of each step (seq_split_pod.c, this image): resident code may not refer to it */
    seq_hooks_t h = *a->h;
    h.split_prep = seq_pod_split_prep;
    h.split_session = seq_pod_split_session;
    h.wire_profile = seq_pod_wire;
    h.pin_before = seq_pod_pin_before;
    a->rc = seq_prepare(a->r, &h, a->prog, a->len, a->args_json, a->opts, a->err);
    a->r->h.split_prep = NULL;      /* this image's addresses: never called after prepare */
    a->r->h.split_session = NULL;
    a->r->h.wire_profile = NULL;
    a->r->h.pin_before = NULL;
    return a->rc;
}

/* Prepare's last part, after the seqx image planned the capture (seq_run.h). */
static int finish_entry(void *ctx)
{
    seq_prepare_args_t *a = (seq_prepare_args_t *)ctx;
    a->rc = seq_prepare_finish(a->r, a->err);
    return a->rc;
}

__attribute__((section(".xip_seqp.table"), used))
const xip_table_t xip_seqp_table = {
    XIP_TABLE_MAGIC, XIP_SEQP_ABI, XIP_SEQP_FN_COUNT,
    { [XIP_SEQP_FN_SELFTEST] = (const void *)selftest,
      [XIP_SEQP_FN_PREPARE] = (const void *)prepare_entry,
      [XIP_SEQP_FN_FINISH] = (const void *)finish_entry },
};
