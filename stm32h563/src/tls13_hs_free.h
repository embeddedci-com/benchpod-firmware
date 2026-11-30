#ifndef TLS13_HS_FREE_H
#define TLS13_HS_FREE_H
/*
 * Release a TLS 1.3 connection's handshake state once the handshake is over.
 *
 * mbedTLS 3.6 frees ssl->handshake and the handshake transform at the end of a TLS 1.2 handshake
 * (mbedtls_ssl_handshake_wrapup_free_hs_transform), but never for TLS 1.3: the state (~2 KB of
 * heap per connection: handshake parameters, transcript hashes, the handshake traffic keys) stays
 * until the connection is freed. Nothing reads it after the handshake:
 *   - the server has written its NewSessionTicket(s) and flushed them (the state machine reaches
 *     MBEDTLS_SSL_HANDSHAKE_OVER only after that);
 *   - this mbedTLS answers a received KeyUpdate with an unexpected_message alert, with or without
 *     the state;
 *   - a client only needs the state for a NewSessionTicket when it opted in with
 *     mbedtls_ssl_conf_tls13_enable_signal_new_session_tickets; otherwise it ignores the ticket.
 * Do not call this on a client that signals new session tickets.
 */
#include "mbedtls/ssl.h"

/* No-op unless the handshake is over, the version is TLS 1.3 and the state is still there. */
void tls13_handshake_release(mbedtls_ssl_context *ssl);

/* Free the peer certificate (chain) the session keeps (MBEDTLS_SSL_KEEP_PEER_CERTIFICATE), once the
   caller has taken what it needs from it. Only after the handshake: a TLS 1.3 server writes its
   NewSessionTicket during the handshake and seals the client certificate into it
   (lan_tls_resume.c), so call this after the first application data, not before. mbedtls_ssl_get_peer_cert()
   returns NULL afterwards. No-op without a certificate. */
void tls_peer_cert_release(mbedtls_ssl_context *ssl);

#endif
