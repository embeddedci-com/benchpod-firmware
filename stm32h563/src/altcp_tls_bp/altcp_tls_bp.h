#ifndef ALTCP_TLS_BP_H
#define ALTCP_TLS_BP_H
/* BenchPod additions to lwIP's altcp_tls_mbedtls (see altcp_tls_mbedtls_bp.c). */
#include <stdbool.h>
#include "lwip/altcp.h"
#include "mbedtls/x509_crt.h"

/* Offer plaintext the recv callback refused (its buffer was full) to it again, once it has room.
   lwIP context only (the net task). */
void altcp_tls_bp_kick(struct altcp_pcb *conn);

struct altcp_tls_config;
/* Give a listening TLS pcb another configuration: connections accepted from now on use it, open
   ones keep theirs. Lets the LAN TLS listener take a new certificate without closing and binding
   :8443 again, which lwIP refuses while a connection still has that local port. lwIP context. */
void altcp_tls_bp_set_listen_config(struct altcp_pcb *listen_conn, struct altcp_tls_config *conf);

/* Called by the listener's accept path before any TLS state is allocated, with the new inner
   (TCP) connection. Returning false refuses it: nothing is allocated and the connection is
   aborted. May close other connections to make room (the hook runs in lwIP context). */
typedef bool (*altcp_tls_bp_admit_fn)(struct altcp_pcb *accepted_inner);
void altcp_tls_bp_set_admit(altcp_tls_bp_admit_fn fn);

/* Narrow a client config (altcp_tls_create_config_client) to the given certificate verification
   profile and signature algorithms (the list must stay valid as long as the config does), and
   report each certificate of the server's chain to vrfy (mbedtls_ssl_conf_verify; NULL = none).
   Used for the cloud link's ECDSA-only trust (cloud_tls_policy.h). lwIP context. */
/* One more trust anchor (one DER certificate) for a client config created with a CA
   (altcp_tls_create_config_client with ca != NULL): 0, or mbedTLS's error. */
int altcp_tls_bp_client_add_ca(struct altcp_tls_config *conf, const u8_t *der, size_t len);

void altcp_tls_bp_client_restrict(struct altcp_tls_config *conf, const mbedtls_x509_crt_profile *profile,
                                  const uint16_t *sig_algs,
                                  int (*vrfy)(void *, mbedtls_x509_crt *, int, uint32_t *));

/* The hybrid post-quantum key exchange for new connections, both directions (PKA=1 builds with MLKEM=1). */
#include <stdbool.h>
void altcp_tls_bp_set_hybrid(bool on);

#endif
