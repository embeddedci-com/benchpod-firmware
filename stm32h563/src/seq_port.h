/* seq_port.h — the pod's way into the sequence compiler. The compiler itself (seq_compile.c, seq_lex.c,
   seq_eval.c's constant folding is internal) runs from the W25Q image xip_seq (xip_image.h): one XIP
   session per compile, on the hw worker. */
#ifndef SEQ_PORT_H
#define SEQ_PORT_H
#include "seq_prog.h"

/* seq_cmd's compile port: 0, SEQ_E_*, or SEQ_PORT_NO_BLOB (err.msg says why). Heap work memory. */
int seq_port_compile(const char *src, size_t len, int32_t line_offset, uint8_t *out, size_t cap, size_t *out_len,
                     seq_err_t *err);
/* The hw worker's loop: one step of an async run. */
void seq_poll(void);

#endif
