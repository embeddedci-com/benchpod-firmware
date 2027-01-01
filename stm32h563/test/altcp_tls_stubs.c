/* What altcp_tls_mbedtls_bp.c calls on a live connection: test_altcp_tls_config.c makes some, but sends and
   receives nothing. No lwIP header here, so the signatures do not matter. */
#include <stdlib.h>
#define STUB(n) void n(void); void n(void) { abort(); }
STUB(altcp_abort) STUB(altcp_accept) STUB(altcp_close) STUB(altcp_connect)
STUB(altcp_listen_with_backlog_and_err) STUB(altcp_mss) STUB(altcp_output) STUB(altcp_poll)
STUB(altcp_recved) STUB(altcp_sndbuf) STUB(altcp_write) STUB(altcp_default_bind) STUB(altcp_default_get_ip)
STUB(altcp_default_get_port) STUB(altcp_default_get_tcp_addrinfo) STUB(altcp_default_keepalive_disable)
STUB(altcp_default_keepalive_enable) STUB(altcp_default_nagle_disable) STUB(altcp_default_nagle_disabled)
STUB(altcp_default_nagle_enable) STUB(altcp_default_output) STUB(altcp_default_setprio) STUB(altcp_default_shutdown)
STUB(altcp_default_sndbuf) STUB(altcp_default_sndqueuelen) STUB(altcp_default_dealloc) STUB(pbuf_alloc) STUB(pbuf_cat)
STUB(pbuf_copy_partial) STUB(pbuf_free) STUB(pbuf_realloc) STUB(pbuf_remove_header)

/* Enough to make a connection and give it back. */
void *altcp_alloc(void); void *altcp_alloc(void) { return calloc(1, 256); }
void altcp_free(void *p); void altcp_free(void *p) { free(p); }
#define NOP(n) void n(void *p, void *q); void n(void *p, void *q) { (void)p; (void)q; }
NOP(altcp_arg) NOP(altcp_err) NOP(altcp_recv) NOP(altcp_sent)
