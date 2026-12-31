/* See tls13_hs_free.h. */
#define MBEDTLS_ALLOW_PRIVATE_ACCESS
#include "tls13_hs_free.h"
#include "mbedtls/platform.h"
#include "mbedtls/x509_crt.h"

/* Library-private (ssl_misc.h) but a normal external symbol (checked with 4.3.0); the same trick as
   mbedtls_ssl_flush_output in config/mbedtls/ssl_internal.h. */
void mbedtls_ssl_handshake_free(mbedtls_ssl_context *ssl);

void tls_peer_cert_release(mbedtls_ssl_context *ssl)
{
#if defined(MBEDTLS_SSL_KEEP_PEER_CERTIFICATE)
    if (ssl == NULL || ssl->state != MBEDTLS_SSL_HANDSHAKE_OVER) return;
    mbedtls_ssl_session *s = ssl->session;
    if (s == NULL || s->peer_cert == NULL) return;
    mbedtls_x509_crt_free(s->peer_cert);
    mbedtls_free(s->peer_cert);
    s->peer_cert = NULL;
#else
    (void)ssl;
#endif
}

void tls13_handshake_release(mbedtls_ssl_context *ssl)
{
#if defined(MBEDTLS_SSL_PROTO_TLS1_3)
    if (ssl == NULL || ssl->handshake == NULL || ssl->state != MBEDTLS_SSL_HANDSHAKE_OVER) return;
    if (mbedtls_ssl_get_version_number(ssl) != MBEDTLS_SSL_VERSION_TLS1_3) return;
    mbedtls_ssl_handshake_free(ssl);       /* also frees handshake->transform_handshake */
    mbedtls_free(ssl->handshake);
    ssl->handshake = NULL;
#else
    (void)ssl;
#endif
}

bool tls13_skip_session_ticket(mbedtls_ssl_context *ssl)
{
#if defined(MBEDTLS_SSL_PROTO_TLS1_3) && defined(MBEDTLS_SSL_SESSION_TICKETS)
    if (ssl == NULL || ssl->handshake != NULL || ssl->state != MBEDTLS_SSL_TLS1_3_NEW_SESSION_TICKET) return false;
    ssl->keep_current_message = 0;                /* the next read consumes the message */
    ssl->state = MBEDTLS_SSL_HANDSHAKE_OVER;
    return true;
#else
    (void)ssl;
    return false;
#endif
}
