/*
 * mbedtls_bench_config.h: the TLS and X.509 half of the pod's Mbed TLS 4.x configuration. The
 * cryptography half is tf_psa_crypto_bench_config.h.
 *
 * Scope: TLS 1.3 only (TLS12=1 adds TLS 1.2): the cloud client (cloud_client.c, through LwIP's
 * altcp_tls) and the LAN TLS listener (8443, lan_tls.c). No files, no POSIX sockets (the BIO is
 * LwIP's altcp). Selected with -DMBEDTLS_CONFIG_FILE (see Makefile).
 */
#ifndef MBEDTLS_BENCH_CONFIG_H
#define MBEDTLS_BENCH_CONFIG_H

#define MBEDTLS_CONFIG_VERSION 0x04000000

/* ---- X.509 (server cert chain parsing) ---- */
#define MBEDTLS_X509_USE_C
#define MBEDTLS_X509_CRT_PARSE_C
/* No human-readable certificate dumps (mbedtls_x509_crt_info and the OID descriptions):
   nothing calls them; mbedtls_x509_dn_gets (the subjects in cloud_ca and lan_tls) stays. */
#define MBEDTLS_X509_REMOVE_INFO
/* TLS 1.3 signs a CertificateVerify with RSA only as RSA-PSS, and mbedTLS offers the rsa_pss_rsae
   algorithms in its signature_algorithms only with this set. Without it an RSA server (a company
   TLS-inspecting proxy with an RSA CA) cannot finish a TLS 1.3 handshake with the pod. The built-in
   cloud trust stays ECDSA-only (cloud_tls_policy.c); this matters for a company CA. */
#define MBEDTLS_X509_RSASSA_PSS_SUPPORT
/* The LAN TLS server certificate (lan_cert_writer.c): a self-signed certificate */
#define MBEDTLS_X509_CREATE_C
#define MBEDTLS_X509_CRT_WRITE_C

/* ---- TLS client and server ----------------------------------------------- */
#define MBEDTLS_SSL_TLS_C
#define MBEDTLS_SSL_CLI_C
#define MBEDTLS_SSL_SRV_C                    /* the LAN API on 8443 (lan_tls.c, net_server.c) */
#define MBEDTLS_SSL_SESSION_TICKETS          /* and tickets (lwipopts.h) */
#define MBEDTLS_SSL_TICKET_C
#define MBEDTLS_SSL_SERVER_NAME_INDICATION   /* set SNI host on the ClientHello */
#define MBEDTLS_SSL_KEEP_PEER_CERTIFICATE

/* TLS 1.3: the base for a hybrid post-quantum key exchange, which exists only in TLS 1.3
   (docs/design/post-quantum.md). Every client of the pod (the SDK, the CLI, hwe2e) and the cloud
   (Cloudflare) speaks it. It needs the PSA crypto core (psa_crypto_init() runs in
   mbedtls_port_init()), HKDF, RSA-PSS for RSA certificates and X25519, the group every TLS 1.3 peer
   offers first. PSK_EPHEMERAL is resumption from a ticket (with a fresh key exchange): the SDK and
   the CLI open a connection per command. */
#define MBEDTLS_SSL_PROTO_TLS1_3
#define MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_EPHEMERAL_ENABLED
#define MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_PSK_EPHEMERAL_ENABLED
#define MBEDTLS_SSL_TLS1_3_COMPATIBILITY_MODE
/* The hybrid post-quantum key exchange X25519MLKEM768 (our addition to Mbed TLS; ML-KEM: src/mlkem768.c) */
#if defined(BENCHPOD_MLKEM)
#define MBEDTLS_SSL_TLS1_3_X25519MLKEM768
#endif
/* TLS 1.2 (TLS12=1 in the Makefile, off by default: 14.8 KB of flash): for a peer that has no
   TLS 1.3, such as an old TLS-inspecting proxy on the way to the cloud. Key exchanges: ECDHE with
   an RSA or ECDSA certificate. No static-RSA key exchange (no forward secrecy). */
#if defined(BENCHPOD_TLS12)
#define MBEDTLS_SSL_PROTO_TLS1_2
#define MBEDTLS_SSL_CACHE_C                  /* session-id resumption (TLS 1.2 only; lwipopts.h) */
#define MBEDTLS_KEY_EXCHANGE_ECDHE_RSA_ENABLED
#define MBEDTLS_KEY_EXCHANGE_ECDHE_ECDSA_ENABLED
#endif

/* TLS record buffers (per connection, from the FreeRTOS heap).  IN is large
   enough to receive a full server certificate flight in one record; OUT is
   small — we only ever send little JSON WS frames. */
#define MBEDTLS_SSL_IN_CONTENT_LEN   16384
#define MBEDTLS_SSL_OUT_CONTENT_LEN   4096


#endif /* MBEDTLS_BENCH_CONFIG_H */
