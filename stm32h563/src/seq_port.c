/* seq_port.c — see seq_port.h. Internal flash. */
#include "seq_port.h"
#include "seq_cmd.h"
#include "command_handler_internal.h"   /* bus_busy_reason */
#include "bp_errors.h"
#include "hw_worker.h"
#include "xip_image.h"
#include "xip_session.h"
#include "seq_tl.h"
#include "blob_store.h"
#include "w25q.h"

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"

#if defined(BENCHPOD_EMI_TEST)
/* The EMC test build links no xip_seq image: it never compiles a sequence. */
int seq_port_compile(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                     seq_err_t *err)
{
    (void)src; (void)len; (void)line_offset; (void)out; (void)cap; (void)out_len;
    memset(err, 0, sizeof(*err));
    snprintf(err->msg, sizeof(err->msg), "sequences are not part of this build");
    return SEQ_PORT_NO_BLOB;
}
int seq_port_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                     const seq_opts_t *opts, seq_err_t *err)
{
    (void)r; (void)h; (void)prog; (void)len; (void)args_json; (void)opts;
    memset(err, 0, sizeof(*err));
    snprintf(err->msg, sizeof(err->msg), "sequences are not part of this build");
    return SEQ_PORT_NO_BLOB;
}
size_t seq_port_result(const seq_run_t *r, char *out, size_t cap) { (void)r; (void)out; (void)cap; return 0; }
int seq_port_tl(struct seq_tl_args *a) { (void)a; return 0; }
#else
/* One XIP session on the hw worker (xip_session.h): image `img`'s entry `fn` with `ctx` (the compiler is the
   seq image, prepare the seqp image, the capture's plan and the result the seqx image). SEQ_PORT_NO_BLOB when it cannot run (err->msg, if err,
   says why), else the entry's return value. */
static int xip_call(xip_img_t img, unsigned fn, void *ctx, seq_err_t *err)
{
    const char *why = NULL;
    bool busy = false;   /* in use (the bus, the pool, another session): SEQ_PORT_BUSY, a retry works */
    if (!hw_worker_is_current()) why = "internal error: sequence code off the hw worker";
    else if ((why = bus_busy_reason()) != NULL) busy = true;   /* the test every user of the W25Q bus makes first */
    else {
        xip_err_t xe = xip_image_check_slot(img);
        if (xe == XIP_OK) xe = xip_session_begin(img);
        if (xe == XIP_OK) {
            const int rc = xip_session_call_ctx(fn, ctx);
            xip_session_end();
            return rc;
        }
        busy = xe == XIP_ERR_POOL_BUSY || xe == XIP_ERR_ACTIVE || xe == XIP_ERR_BUS;
        why = xip_img_err_text(img, xe);
    }
    if (err) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "%s", why); }
    return busy ? SEQ_PORT_BUSY : SEQ_PORT_NO_BLOB;
}

int seq_port_compile(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                     seq_err_t *err)
{
    void *work = pvPortMalloc(SEQ_CC_WORK + 8u);
    if (!work) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "out of memory"); return SEQ_PORT_NO_BLOB; }
    seq_compile_args_t a = { (void *)(((uintptr_t)work + 7u) & ~(uintptr_t)7u), SEQ_CC_WORK, src, len, line_offset, out, cap, out_len, err };
    const int rc = xip_call(XIP_IMG_SEQ, XIP_SEQ_FN_COMPILE, &a, err);
    vPortFree(work);
    return rc;
}

int seq_port_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                     const seq_opts_t *opts, seq_err_t *err)
{
    seq_prepare_args_t a = { r, h, prog, len, args_json, err, 0, opts };
    int rc = xip_call(XIP_IMG_SEQP, XIP_SEQP_FN_PREPARE, &a, err);
    if (rc >= SEQ_PORT_NO_BLOB || a.rc != SEQ_PREP_MORE) return rc >= SEQ_PORT_NO_BLOB ? rc : a.rc;
    /* the rest after the schedule in the seqx image (seq_run.h SEQ_PREP_MORE) */
    a.rc = 0;
    rc = xip_call(XIP_IMG_SEQX, XIP_SEQX_FN_PREPARE_X, &a, err);
    if (rc >= SEQ_PORT_NO_BLOB || a.rc != 0) { seq_run_free(r); return rc >= SEQ_PORT_NO_BLOB ? rc : a.rc; }
    return 0;
}

size_t seq_port_result(const seq_run_t *r, char *out, size_t cap)
{
    seq_result_args_t a = { r, out, cap, 0 };
    return xip_call(XIP_IMG_SEQX, XIP_SEQX_FN_RESULT, &a, NULL) >= SEQ_PORT_NO_BLOB ? 0 : a.n;
}

int seq_port_tl(struct seq_tl_args *a)
{
    seq_err_t e;
    xip_session_trust_kept(a->op != SEQ_TL_OP_OPEN);   /* see xip_session_trust_kept */
    const int rc = xip_call(XIP_IMG_SEQT, XIP_SEQT_FN_TL, a, &e);
    xip_session_trust_kept(false);
    if (rc >= SEQ_PORT_NO_BLOB) snprintf(a->msg, sizeof(a->msg), "%.95s", e.msg);
    return rc;
}
#endif

/* The compiler's refusal texts (F() in seq_compile.c) are in the xip_seq slot's strings part, linked at its
   mapped W25Q address and never loaded into RAM. Copy one into dst (always ended) and return its length;
   SIZE_MAX when p is not one of them. The memory-mapped build reads it in place. */
extern const char __xip_seqs_start[], __xip_seqs_end[];
size_t seq_far_copy(char *dst, size_t cap, const char *p)
{
    if (p < __xip_seqs_start || p >= __xip_seqs_end) return SIZE_MAX;
    if (!cap) return 0;
    size_t n = (size_t)(__xip_seqs_end - p);
    if (n > cap - 1u) n = cap - 1u;
#if defined(BENCHPOD_XIP_RAM)
    const int bad = w25q_session_open() != 0 ||
                    blob_store_read((void *)(uintptr_t)BLOB_XIP_SEQ, XIP_SEQS_PART_OFF + (uint32_t)(p - __xip_seqs_start),
                                    (uint8_t *)dst, (uint32_t)n) != 0;
    w25q_session_close();
    if (bad) n = 0;
#else
    memcpy(dst, p, n);
#endif
    dst[n] = '\0';
    return strlen(dst);
}
