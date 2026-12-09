/* seq_port.c — see seq_port.h. Internal flash. */
#include "seq_port.h"
#include "seq_cmd.h"
#include "command_handler_internal.h"   /* bus_busy_reason */
#include "bp_errors.h"
#include "hw_worker.h"
#include "xip_image.h"
#include "xip_session.h"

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
#else
static int refused(seq_err_t *err, xip_err_t xe)
{
    memset(err, 0, sizeof(*err));
    const char *busy = bus_busy_reason();
    if ((xe == XIP_ERR_POOL_BUSY || xe == XIP_ERR_ACTIVE) && busy) snprintf(err->msg, sizeof(err->msg), "%s", busy);
    else snprintf(err->msg, sizeof(err->msg), "%s", xip_img_err_text(XIP_IMG_SEQ, xe));
    return SEQ_PORT_NO_BLOB;
}

int seq_port_compile(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                     seq_err_t *err)
{
    /* One XIP session at a time, on the hw worker only (xip_session.h): every sequence command runs there. */
    if (!hw_worker_is_current()) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "internal error: compile off the hw worker"); return SEQ_PORT_NO_BLOB; }
    const char *busy = bus_busy_reason();   /* the test every user of the W25Q bus makes first */
    if (busy) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "%s", busy); return SEQ_PORT_NO_BLOB; }
    xip_err_t xe = xip_image_check_slot(XIP_IMG_SEQ);
    if (xe != XIP_OK) return refused(err, xe);
    void *work = pvPortMalloc(SEQ_CC_WORK + 8u);
    if (!work) { memset(err, 0, sizeof(*err)); snprintf(err->msg, sizeof(err->msg), "out of memory"); return SEQ_PORT_NO_BLOB; }
    xe = xip_session_begin(XIP_IMG_SEQ);
    if (xe != XIP_OK) { vPortFree(work); return refused(err, xe); }
    seq_compile_args_t a = { (void *)(((uintptr_t)work + 7u) & ~(uintptr_t)7u), SEQ_CC_WORK, src, len, line_offset, out, cap, out_len, err };
    int rc = xip_session_call_ctx(XIP_SEQ_FN_COMPILE, &a);
    xip_session_end();
    vPortFree(work);
    return rc;
}
#endif
