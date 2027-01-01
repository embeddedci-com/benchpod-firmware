#ifndef TLS13_HS_FREE_H
#define TLS13_HS_FREE_H
/*
 * Release a TLS 1.3 connection's handshake state once the handshake is over.
 *
 * mbedTLS (3.6 and 4.3) frees ssl->handshake and the handshake transform at the end of a TLS 1.2 handshake
 * (mbedtls_ssl_handshake_wrapup_free_hs_transform), but never for TLS 1.3: the state (~2 KB of
 * heap per connection: handshake parameters, transcript hashes, the handshake traffic keys) stays
 * until the connection is freed. Nothing reads it after the handshake:
 *   - the server has written its NewSessionTicket(s) and flushed them (the state machine reaches
 *     MBEDTLS_SSL_HANDSHAKE_OVER only after that);
 *   - this mbedTLS answers a received KeyUpdate with an unexpected_message alert, with or without
 *     the state;
 *   - a client needs the state for a NewSessionTicket, and Mbed TLS 4.x always processes one (3.6
 *     ignored it unless asked). We resume nothing as a client, so the read loop drops the ticket
 *     instead: tls13_skip_session_ticket(). Without that the read fails and the link closes.
 */
#include "mbedtls/ssl.h"

#include <stdbool.h>

/* The name of the TLS 1.3 key exchange group ("X25519MLKEM768", "secp256r1", ...), "" when unknown. Only
   between the end of the handshake and tls13_handshake_release(). */
const char *tls13_kex_name(const mbedtls_ssl_context *ssl);

/* No-op unless the handshake is over, the version is TLS 1.3 and the state is still there. */
void tls13_handshake_release(mbedtls_ssl_context *ssl);

/* After mbedtls_ssl_read() returned MBEDTLS_ERR_SSL_WANT_READ: true when it stopped at a
   NewSessionTicket on a client whose handshake state is released. The ticket is dropped; read again. */
bool tls13_skip_session_ticket(mbedtls_ssl_context *ssl);

/* Free the peer certificate (chain) the session keeps (MBEDTLS_SSL_KEEP_PEER_CERTIFICATE), once the
   caller has taken what it needs from it. Only after the handshake: a TLS 1.3 server writes its
   NewSessionTicket during the handshake and seals the client certificate into it
   (lan_tls_resume.c), so call this after the first application data, not before. mbedtls_ssl_get_peer_cert()
   returns NULL afterwards. No-op without a certificate. */
void tls_peer_cert_release(mbedtls_ssl_context *ssl);

#endif
