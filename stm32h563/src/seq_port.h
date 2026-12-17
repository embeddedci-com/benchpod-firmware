/* seq_port.h — the pod's way into the sequence compiler. The compiler itself (seq_compile.c, seq_lex.c,
   seq_eval.c's constant folding is internal) runs from the W25Q image xip_seq (xip_image.h): one XIP
   session per compile, on the hw worker. */
#ifndef SEQ_PORT_H
#define SEQ_PORT_H
#include "seq_prog.h"
#include "seq_run.h"

/* seq_cmd's compile port: 0, SEQ_E_*, or SEQ_PORT_NO_BLOB (err.msg says why). Heap work memory. */
int seq_port_compile(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                     seq_err_t *err);
int seq_port_prepare(seq_run_t *r, const seq_hooks_t *h, const uint8_t *prog, size_t len, const char *args_json,
                     const seq_opts_t *opts, seq_err_t *err);
size_t seq_port_result(const seq_run_t *r, char *out, size_t cap);
/* The timeline ops (seq_tl.h), in the seqx image: seq_tl_op's return, or SEQ_PORT_NO_BLOB (a->msg says why). The
   EMC build: 0 (no timelines). */
struct seq_tl_args;
int seq_port_tl(struct seq_tl_args *a);
/* The hw worker's loop: one step of an async run. */
bool seq_poll(void);   /* true when a supply reading used the idle tick */

#endif
