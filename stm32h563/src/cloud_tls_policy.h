#ifndef CLOUD_TLS_POLICY_H
#define CLOUD_TLS_POLICY_H

/* Which certificates the outbound cloud TLS client accepts (docs/design/cloud-hardening.md,
 * "ECDSA-only cloud trust").
 *
 * The cloud server's chain is ECDSA from the leaf to the root, and every built-in trust anchor
 * (cloud_ca.h) is an elliptic-curve root. So for the built-in trust the handshake is held to the
 * same: certificate keys must be EC on P-256 or P-384, certificate signatures SHA-256 or SHA-384
 * (the verification profile), and the ClientHello offers ECDSA signature algorithms only (so a
 * server with both kinds of certificate sends its ECDSA one). No RSA certificate, RSA root or RSA
 * signature is accepted anywhere in the chain, so a forged RSA CA key cannot impersonate the server.
 *
 * Not applied when the user installed a company CA (cloud_extras.h): a TLS-inspecting proxy re-signs
 * with that CA, and that CA may be RSA. A CA the user put there explicitly is theirs to choose, so
 * such a config keeps mbedTLS's default profile and signature algorithms (RSA allowed). The
 * built-in roots stay in that config but are EC anyway.
 *
 * The same lists serve TLS 1.3 and TLS 1.2 (TLS12=1 builds): the 16-bit values of ECDSA with
 * P-256/SHA-256 (0x0403) and P-384/SHA-384 (0x0503) are the same code in both protocols.
 */
#include <stdbool.h>
#include <stdint.h>

#include "mbedtls/x509_crt.h"

/* True when the built-in trust alone anchors the connection: apply the restriction. company_ca =
   a company CA is part of the config. */
bool cloud_tls_ecdsa_only(bool company_ca);

/* The certificate verification profile (mbedtls_ssl_conf_cert_profile). Static, lives forever. */
const mbedtls_x509_crt_profile *cloud_tls_profile(void);

/* The signature algorithms the client offers (mbedtls_ssl_conf_sig_algs), terminated by 0. */
const uint16_t *cloud_tls_sig_algs(void);

/* mbedtls_ssl_conf_verify callback: notes when the server's chain holds an RSA key, so the reason
   for a refusal can be named. Changes no flag. Net task only. */
int cloud_tls_verify_cb(void *ctx, mbedtls_x509_crt *crt, int depth, uint32_t *flags);
/* Forget what the callback saw (a new connection attempt) / was an RSA certificate presented. */
void cloud_tls_peer_reset(void);
bool cloud_tls_peer_rsa(void);

#endif /* CLOUD_TLS_POLICY_H */
