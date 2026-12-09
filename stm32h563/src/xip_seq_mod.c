/* xip_seq_mod.c — runs from the W25Q (xip_image.h): the seq image's table and dispatch.
 *
 * The seq image holds the compiler of timed sequences (seq_compile.c and seq_lex.c, linked into
 * .xip_seq by name) and this file. It runs only when a sequence is uploaded (seq_port_compile in
 * seq_port.c, inside a session on the hw worker). It keeps no static state: its working memory is the
 * caller's buffer. The evaluator it folds constants with (seq_eval.c) and the number parser and
 * pow it uses (sensor_def_math.c) stay in internal flash as ordinary calls. */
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

static int compile_entry(void *ctx)
{
    seq_compile_args_t *a = (seq_compile_args_t *)ctx;
    return seq_compile(a->work, a->work_cap, a->src, a->len, a->line_offset, a->out, a->out_cap, a->out_len, a->err);
}

static int prepare_entry(void *ctx)
{
    seq_prepare_args_t *a = (seq_prepare_args_t *)ctx;
    /* the pod's split of each step (seq_split_pod.c, this image): resident code may not refer to it */
    seq_hooks_t h = *a->h;
    h.split_prep = seq_pod_split_prep;
    h.split_session = seq_pod_split_session;
    a->rc = seq_prepare(a->r, &h, a->prog, a->len, a->args_json, a->opts, a->err);
    a->r->h.split_prep = NULL;      /* this image's addresses: never called after prepare */
    a->r->h.split_session = NULL;
    return a->rc;
}

static int result_entry(void *ctx)
{
    seq_result_args_t *a = (seq_result_args_t *)ctx;
    a->n = seq_result_json(a->r, a->out, a->cap);
    return 0;
}

__attribute__((section(".xip_seq.table"), used))
const xip_table_t xip_seq_table = {
    XIP_TABLE_MAGIC, XIP_SEQ_ABI, XIP_SEQ_FN_COUNT,
    { [XIP_SEQ_FN_SELFTEST] = (const void *)selftest,
      [XIP_SEQ_FN_COMPILE] = (const void *)compile_entry,
      [XIP_SEQ_FN_PREPARE] = (const void *)prepare_entry,
      [XIP_SEQ_FN_RESULT] = (const void *)result_entry },
};
