/*
 * mbedtls/ssl_internal.h: shim for our copy of LwIP's altcp_tls_mbedtls.c (mbedTLS 2.x era).
 * It needs mbedtls_ssl_flush_output(), an external symbol of library/ssl_msg.c that only the
 * library-private ssl_misc.h declares.
 */
#ifndef MBEDTLS_SSL_INTERNAL_H_SHIM
#define MBEDTLS_SSL_INTERNAL_H_SHIM
#include "mbedtls/ssl.h"
int mbedtls_ssl_flush_output(mbedtls_ssl_context *ssl);
#endif
