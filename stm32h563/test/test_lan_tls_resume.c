/*
 * test_lan_tls_resume.c — LAN TLS session resumption and pairing (src/lan_tls_resume.c,
 * docs/design/lan-pairing.md). A real mbedTLS server (the pod's configuration: client certificate
 * optional, no CA, session cache and tickets, KEEP_PEER_CERTIFICATE) and client talk through
 * memory pipes. The pairing verdict is computed like net_server.c does it: SHA-256 of the peer
 * certificate's public key, looked up in a lan_clients list, on every "command".
 */
#define MBEDTLS_ALLOW_PRIVATE_ACCESS
#include "lan_clients.h"
#include "lan_tls_resume.h"
#include "tls13_hs_free.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "mbedtls_test_keys.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include "mbedtls/ssl.h"
#if defined(MBEDTLS_SSL_CACHE_C)
#include "mbedtls/ssl_cache.h"
#endif
#include "mbedtls/ssl_ticket.h"
#include "mbedtls/x509_crt.h"
#include "mbedtls/x509_csr.h"
#if defined(MBEDTLS_PSA_CRYPTO_C)
#include "psa/crypto.h"
#endif

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

/* ---- platform hooks of mbedtls_bench_config.h ---- */
/* Counting allocator: a 16-byte header keeps the size, so a test can read the live heap bytes. */
static long heap_live;
void *bench_mbedtls_calloc(size_t n, size_t s) {
    unsigned char *p = calloc(1, 16 + n * s); if (!p) return NULL;
    memcpy(p, &(size_t){ n * s }, sizeof(size_t)); heap_live += (long)(n * s); return p + 16;
}
void bench_mbedtls_free(void *q) {
    if (!q) return;
    unsigned char *p = (unsigned char *)q - 16; size_t n; memcpy(&n, p, sizeof n); heap_live -= (long)n; free(p);
}
long bench_mbedtls_time(long *t) { long v = (long)time(NULL); if (t) *t = v; return v; }
int mbedtls_hardware_poll(void *d, unsigned char *o, size_t l, size_t *ol) {
    (void)d; for (size_t i = 0; i < l; i++) o[i] = (unsigned char)rand(); *ol = l; return 0;
}
mbedtls_ms_time_t mbedtls_ms_time(void) {
    struct timeval tv; gettimeofday(&tv, NULL); return (mbedtls_ms_time_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/* ---- memory pipes ---- */
typedef struct { unsigned char b[2][24000]; size_t n[2]; } pipe_t;
typedef struct { pipe_t *p; int rd; } io_t;   /* rd: the direction this side reads (1 = server->client) */
static int io_send(void *c, const unsigned char *b, size_t l) {
    io_t *i = c; int w = 1 - i->rd; memcpy(i->p->b[w] + i->p->n[w], b, l); i->p->n[w] += l; return (int)l;
}
static int io_recv(void *c, unsigned char *b, size_t l) {
    io_t *i = c; int d = i->rd; if (!i->p->n[d]) return MBEDTLS_ERR_SSL_WANT_READ;
    size_t k = l < i->p->n[d] ? l : i->p->n[d]; memcpy(b, i->p->b[d], k);
    memmove(i->p->b[d], i->p->b[d] + k, i->p->n[d] - k); i->p->n[d] -= k; return (int)k;
}

typedef struct { mbedtls_x509_crt crt; mbedtls_pk_context key; } ident_t;

static void make_ident(ident_t *id, const char *cn) {
    mbedtls_x509_crt_init(&id->crt);
    mbedtls_x509write_cert w; unsigned char serial[1] = { 7 }; unsigned char buf[2048]; char subj[64];
    if (test_gen_ec(&id->key, 256) != 0) { puts("keygen"); exit(1); }
    mbedtls_x509write_crt_init(&w);
    snprintf(subj, sizeof subj, "CN=%s", cn);
    mbedtls_x509write_crt_set_subject_key(&w, &id->key); mbedtls_x509write_crt_set_issuer_key(&w, &id->key);
    mbedtls_x509write_crt_set_subject_name(&w, subj); mbedtls_x509write_crt_set_issuer_name(&w, subj);
    mbedtls_x509write_crt_set_version(&w, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&w, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_serial_raw(&w, serial, sizeof serial);
    mbedtls_x509write_crt_set_validity(&w, "20260101000000", "20360101000000");
    int n = mbedtls_x509write_crt_der(&w, buf, sizeof buf);
    CHECK(n > 0, "cert write %d", n);
    mbedtls_x509_crt_parse_der(&id->crt, buf + sizeof buf - n, (size_t)n);
    mbedtls_x509write_crt_free(&w);
}

static void key_fp(const mbedtls_x509_crt *c, uint8_t fp[32]) {   /* as net_server.c conn_note_client_key */
    mbedtls_sha256(c->pk_raw.p, c->pk_raw.len, fp, 0);
}

/* ---- the pod's server configuration ---- */
static const uint16_t *groups;            /* NULL: the defaults of both sides */
static int kex_other;                     /* connections that did not use X25519MLKEM768 */
static mbedtls_ssl_config sconf;
#if defined(MBEDTLS_SSL_CACHE_C)
static mbedtls_ssl_cache_context cache;
#endif
static mbedtls_ssl_ticket_context tickets;
static int verify_calls;   /* the server parsed a client certificate: a full handshake with one */
static int vf(void *a, mbedtls_x509_crt *c, int d, uint32_t *f) { (void)a; (void)c; (void)d; (void)f; verify_calls++; return 0; }

static void server_setup(ident_t *srv, int use_cache, int use_tickets) {
    mbedtls_ssl_config_init(&sconf);
    mbedtls_ssl_config_defaults(&sconf, MBEDTLS_SSL_IS_SERVER, MBEDTLS_SSL_TRANSPORT_STREAM, 0);
    mbedtls_ssl_conf_own_cert(&sconf, &srv->crt, &srv->key);
    mbedtls_ssl_conf_ca_chain(&sconf, NULL, NULL);
    mbedtls_ssl_conf_authmode(&sconf, MBEDTLS_SSL_VERIFY_OPTIONAL);
    mbedtls_ssl_conf_verify(&sconf, vf, NULL);
    if (groups) mbedtls_ssl_conf_groups(&sconf, groups);
    mbedtls_ssl_ticket_init(&tickets);
#if defined(MBEDTLS_SSL_CACHE_C)
    mbedtls_ssl_cache_init(&cache);
    if (use_cache) mbedtls_ssl_conf_session_cache(&sconf, &cache, lan_tls_cache_get, mbedtls_ssl_cache_set);
#else
    (void)use_cache;   /* TLS 1.3 only: no session-id cache (lwipopts.h) */
#endif
    if (use_tickets) {
        mbedtls_ssl_ticket_setup(&tickets, PSA_ALG_GCM, PSA_KEY_TYPE_AES, 256, 3600);
        mbedtls_ssl_conf_session_tickets_cb(&sconf, lan_tls_ticket_write, lan_tls_ticket_parse, &tickets);
    }
}
static void server_free(void) {
    mbedtls_ssl_config_free(&sconf); mbedtls_ssl_ticket_free(&tickets);
#if defined(MBEDTLS_SSL_CACHE_C)
    mbedtls_ssl_cache_free(&cache);
#endif
}

/* Set: the next connect_once flips this byte (from the end) of the ticket it offers. */
static size_t tamper_from_end;

/* Set: connect_once releases the TLS 1.3 handshake state (tls13_hs_free.h) of the server after its
   handshake, and of the client too when it does not signal new session tickets (then its
   NewSessionTicket is ignored). server_saved: heap bytes that release freed on the last server. */
static int release_server_hs, release_client_hs, release_peer_cert;
static long server_saved, peer_saved;

/* What the server saw on one connection. */
typedef struct { int ok; int cert; uint8_t fp[32]; } seen_t;

/* One connection. `id` is the client's certificate (NULL: none); `resume` is a session to offer;
   `keep` receives the client's session afterwards. */
static seen_t connect_once(ident_t *id, mbedtls_ssl_session *resume, mbedtls_ssl_session *keep) {
    seen_t r = {0};
    mbedtls_ssl_config cconf; mbedtls_ssl_config_init(&cconf);
    mbedtls_ssl_config_defaults(&cconf, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM, 0);
    mbedtls_ssl_conf_authmode(&cconf, MBEDTLS_SSL_VERIFY_NONE);
    if (id) mbedtls_ssl_conf_own_cert(&cconf, &id->crt, &id->key);
    if (groups) mbedtls_ssl_conf_groups(&cconf, groups);
#if defined(RESUME_TEST_CLIENT_TLS12)
    mbedtls_ssl_conf_max_tls_version(&cconf, MBEDTLS_SSL_VERSION_TLS1_2);
#endif
    pipe_t *p = calloc(1, sizeof *p); io_t ci = { p, 1 }, si = { p, 0 };
    mbedtls_ssl_context c, s; mbedtls_ssl_init(&c); mbedtls_ssl_init(&s);
    mbedtls_ssl_setup(&c, &cconf); mbedtls_ssl_setup(&s, &sconf);
    mbedtls_ssl_set_bio(&c, &ci, io_send, io_recv, NULL); mbedtls_ssl_set_bio(&s, &si, io_send, io_recv, NULL);
    if (resume && tamper_from_end && resume->ticket && resume->ticket_len > tamper_from_end)
        resume->ticket[resume->ticket_len - tamper_from_end] ^= 0x01;
    tamper_from_end = 0;
    if (resume && mbedtls_ssl_set_session(&c, resume) != 0) { printf("set_session failed\n"); failures++; }
    int rc = 0, rs = 0;
    for (int i = 0; i < 100 && (c.state != MBEDTLS_SSL_HANDSHAKE_OVER || s.state != MBEDTLS_SSL_HANDSHAKE_OVER); i++) {
        if (c.state != MBEDTLS_SSL_HANDSHAKE_OVER) rc = mbedtls_ssl_handshake(&c);
        if (s.state != MBEDTLS_SSL_HANDSHAKE_OVER) { rs = mbedtls_ssl_handshake(&s); lan_tls_resume_attach(&s); }
        if ((rc && rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) ||
            (rs && rs != MBEDTLS_ERR_SSL_WANT_READ && rs != MBEDTLS_ERR_SSL_WANT_WRITE)) break;
    }
    if (c.state == MBEDTLS_SSL_HANDSHAKE_OVER && s.state == MBEDTLS_SSL_HANDSHAKE_OVER) {
        if (strcmp(tls13_kex_name(&s), "X25519MLKEM768") || strcmp(tls13_kex_name(&c), "X25519MLKEM768")) kex_other++;
        unsigned char x[4];   /* application data: the client also reads the server's last flight */
        if (release_server_hs) {
            long before = heap_live;
            tls13_handshake_release(&s);
            server_saved = before - heap_live;
        }
        if (release_client_hs) tls13_handshake_release(&c);
        mbedtls_ssl_write(&s, (const unsigned char *)"abc", 3);
        int rd;   /* a TLS 1.3 ticket arrives first: WANT_READ, then RECEIVED_NEW_SESSION_TICKET */
        for (int k = 0; k < 8; k++) {
            rd = mbedtls_ssl_read(&c, x, 3);
#if !defined(NO_TICKET_SKIP)   /* the read loop of altcp_tls_mbedtls_bp.c */
            if (rd == MBEDTLS_ERR_SSL_WANT_READ && tls13_skip_session_ticket(&c)) continue;
#endif
            if (rd != MBEDTLS_ERR_SSL_WANT_READ && rd != MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET) break;
        }
        /* the client's last flight carries the data whether or not it kept its handshake state */
        if (release_client_hs && rd != 3) { printf("client read after release: %d\n", rd); failures++; }
        /* and the data flows the other way, after the release */
        if (release_server_hs) {
            unsigned char y[4];
            mbedtls_ssl_write(&c, (const unsigned char *)"xyz", 3);
            int n = mbedtls_ssl_read(&s, y, 3);
            if (n != 3 || memcmp(y, "xyz", 3)) { printf("server read after release: %d\n", n); failures++; }
        }
        r.ok = 1;
        const mbedtls_x509_crt *peer = mbedtls_ssl_get_peer_cert(&s);
        if (peer) { r.cert = 1; key_fp(peer, r.fp); }
        if (release_peer_cert && peer) {
            long before = heap_live;
            tls_peer_cert_release(&s);
            peer_saved = before - heap_live;
            if (mbedtls_ssl_get_peer_cert(&s) != NULL) { printf("peer cert still there\n"); failures++; }
            /* the connection still carries data after it */
            unsigned char y[4];
            mbedtls_ssl_write(&c, (const unsigned char *)"pqr", 3);
            if (mbedtls_ssl_read(&s, y, 3) != 3) { printf("no data after the certificate release\n"); failures++; }
        }
        if (keep) { mbedtls_ssl_session_free(keep); mbedtls_ssl_session_init(keep); mbedtls_ssl_get_session(&c, keep); }
    }
    mbedtls_ssl_free(&c); mbedtls_ssl_free(&s); mbedtls_ssl_config_free(&cconf); free(p);
    return r;
}

/* The pairing verdict of net_conn_lan_paired(): a hash, looked up in the current list. */
static int paired(const seen_t *s, const lan_clients_t *l) { return s->ok && s->cert && lan_clients_find(l, s->fp) >= 0; }

static void run_mode(const char *name, int use_cache, int use_tickets) {
    ident_t srv, alice, bob; make_ident(&srv, "pod"); make_ident(&alice, "alice"); make_ident(&bob, "bob");
    server_setup(&srv, use_cache, use_tickets);
    lan_clients_t list; lan_clients_init(&list, 8);
    uint8_t fa[32]; key_fp(&alice.crt, fa);
    lan_clients_add(&list, fa, "alice");
    mbedtls_ssl_session ses; mbedtls_ssl_session_init(&ses);
    int v0, v1;

    /* 1. Full handshake with a paired certificate. */
    seen_t a = connect_once(&alice, NULL, &ses);
    CHECK(a.ok && a.cert && paired(&a, &list), "%s: full handshake, paired computer", name);
    v0 = verify_calls;

    /* 2. Resumed: no certificate is sent again, the server still has the original one, still paired. */
    seen_t b = connect_once(&alice, &ses, &ses);
    v1 = verify_calls;
    CHECK(b.ok && v1 == v0, "%s: the second connection resumed (no client certificate parsed)", name);
    CHECK(b.cert && !memcmp(b.fp, a.fp, 32), "%s: resumed session keeps the peer certificate", name);
    CHECK(paired(&b, &list), "%s: resumed session is paired", name);
    seen_t b2 = connect_once(&alice, &ses, &ses);   /* and a session that was itself resumed */
    CHECK(b2.ok && verify_calls == v1 && paired(&b2, &list), "%s: resumed twice, still paired", name);

    /* 3. The computer is removed: the same resumed session is unpaired on its next command. */
    CHECK(lan_clients_remove(&list, "alice") >= 0, "remove");
    CHECK(!paired(&b2, &list), "%s: removed computer is not paired (hash re-checked, not cached)", name);
    seen_t b3 = connect_once(&alice, &ses, &ses);
    CHECK(b3.ok && !paired(&b3, &list), "%s: resuming after removal: not paired", name);
    lan_clients_add(&list, fa, "alice");
    seen_t b4 = connect_once(&alice, &ses, &ses);
    CHECK(paired(&b4, &list), "%s: paired again after it is re-added", name);
    mbedtls_ssl_session_free(&ses);

    /* 4. A session made WITHOUT a certificate must not be resumed after the client got one: the
          server forces a full handshake, which carries the certificate. */
    mbedtls_ssl_session_init(&ses);
    seen_t n = connect_once(NULL, NULL, &ses);
    CHECK(n.ok && !n.cert && !paired(&n, &list), "%s: no certificate: connects, unpaired", name);
    v0 = verify_calls;
    seen_t c = connect_once(&alice, &ses, &ses);
    CHECK(c.ok && verify_calls == v0 + 1, "%s: certificate-less session not resumed (full handshake)", name);
    CHECK(c.cert && paired(&c, &list), "%s: the same client with a certificate is paired", name);
    /* and that session (with a certificate now) resumes and stays paired */
    v0 = verify_calls;
    seen_t d = connect_once(&alice, &ses, &ses);
    CHECK(d.ok && verify_calls == v0 && paired(&d, &list), "%s: later session resumes, paired", name);
    mbedtls_ssl_session_free(&ses);

    /* 5. A certificate that is not on the list: connects, never paired, resumed or not. */
    mbedtls_ssl_session_init(&ses);
    seen_t e = connect_once(&bob, NULL, &ses);
    seen_t e2 = connect_once(&bob, &ses, &ses);
    CHECK(e.ok && e2.ok && !paired(&e, &list) && !paired(&e2, &list), "%s: unknown key is never paired", name);
    mbedtls_ssl_session_free(&ses);

    /* 6. A ticket whose sealed part (TLS 1.3: the certificate and its tag at the end) was changed is
          refused: a full handshake, with the certificate. */
    if (use_tickets) {
        mbedtls_ssl_session_init(&ses);
        seen_t g = connect_once(&alice, NULL, &ses);
        v0 = verify_calls;
        tamper_from_end = 20;   /* inside the sealed certificate (TLS 1.3) or the inner tag (1.2) */
        seen_t g2 = connect_once(&alice, &ses, &ses);
        CHECK(g.ok && g2.ok && verify_calls == v0 + 1 && paired(&g2, &list),
              "%s: changed ticket: full handshake, still paired", name);
        mbedtls_ssl_session_free(&ses);
    }

#if defined(MBEDTLS_SSL_PROTO_TLS1_3) && !defined(RESUME_TEST_CLIENT_TLS12)
    if (use_tickets) {
        /* 6b. alice's ticket with a wrong resumption key: the binder fails after her certificate was
              parked, so it stays parked. bob's resume must still get bob's certificate, not hers. */
        mbedtls_ssl_session bs; mbedtls_ssl_session_init(&bs); mbedtls_ssl_session_init(&ses);
        seen_t ga = connect_once(&alice, NULL, &ses), gb = connect_once(&bob, NULL, &bs);
        ses.secret[0] ^= 0x01;
        seen_t bad = connect_once(&alice, &ses, NULL);
        v0 = verify_calls;
        seen_t gb2 = connect_once(&bob, &bs, NULL);
        CHECK(ga.ok && gb.ok && !bad.ok, "%s: wrong resumption key: refused", name);
        CHECK(gb2.ok && verify_calls == v0 && gb2.cert && !memcmp(gb2.fp, gb.fp, 32) && !paired(&gb2, &list),
              "%s: a certificate left parked never goes to another client's session", name);
        mbedtls_ssl_session_free(&bs);
        mbedtls_ssl_session_free(&ses);

        /* 6c. The same through a HelloRetryRequest (the server takes only P-384, not the client's first
              key share): mbedTLS drops the state of the first ClientHello, the certificate with it. */
        static const uint16_t p384[] = { MBEDTLS_SSL_IANA_TLS_GROUP_SECP384R1, MBEDTLS_SSL_IANA_TLS_GROUP_NONE };
        mbedtls_ssl_conf_groups(&sconf, p384);
        mbedtls_ssl_session_init(&ses);
        seen_t h = connect_once(&alice, NULL, &ses);
        v0 = verify_calls;
        seen_t h2 = connect_once(&alice, &ses, &ses);
        CHECK(h.ok && paired(&h, &list), "%s: HelloRetryRequest: full handshake, paired", name);
        CHECK(h2.ok && verify_calls == v0 && !memcmp(h2.fp, h.fp, 32) && paired(&h2, &list),
              "%s: HelloRetryRequest: resumed, still paired", name);
        mbedtls_ssl_session_free(&ses);
    }
#endif

    /* 7. A client with no certificate at all: always works, always unpaired. */
    mbedtls_ssl_session_init(&ses);
    seen_t f = connect_once(NULL, NULL, &ses);
    seen_t f2 = connect_once(NULL, &ses, &ses);
    CHECK(f.ok && f2.ok && !paired(&f, &list) && !paired(&f2, &list), "%s: no certificate: unpaired", name);
    mbedtls_ssl_session_free(&ses);
    server_free();
}

int main(void) {
#if defined(MBEDTLS_PSA_CRYPTO_C)
    if (psa_crypto_init() != PSA_SUCCESS) { puts("psa"); return 1; }
#endif
    run_mode("tickets+cache", 1, 1);
    long h0 = heap_live;
    run_mode("tickets", 0, 1);
    long leak_plain = heap_live - h0;   /* the test leaves its own identities allocated */
    (void)leak_plain;
#if defined(MBEDTLS_SSL_PROTO_TLS1_3) && !defined(RESUME_TEST_CLIENT_TLS12)
    /* The same scenarios with the handshake state released after every handshake (TLS 1.3): the
       connection, resumption and pairing must not notice. */
    release_server_hs = 1;
    h0 = heap_live;
    run_mode("tickets, hs released", 0, 1);
    /* The leftovers are the test's own fresh identities, whose ECDSA signatures (DER) vary by a few
       bytes from run to run; a real leak would be kilobytes (a handshake state per connection). */
    CHECK(heap_live - h0 <= leak_plain + 64, "the release leaks: %ld B vs %ld B without it", heap_live - h0, leak_plain);
    CHECK(server_saved > 1000, "the release freed %ld B on the server", server_saved);
    printf("TLS 1.3 handshake state released: %ld B per server connection (host build)\n", server_saved);
    /* All of it again with the post-quantum key exchange, as the pod prefers it: full and resumed connections, pairing,
       and a HelloRetryRequest (6c: the server then takes only P-384, which is why it is in the list). */
    {
        static const uint16_t pod[] = { MBEDTLS_SSL_IANA_TLS_GROUP_X25519MLKEM768, MBEDTLS_SSL_IANA_TLS_GROUP_SECP256R1,
                                        MBEDTLS_SSL_IANA_TLS_GROUP_SECP384R1, MBEDTLS_SSL_IANA_TLS_GROUP_NONE };
        static const uint16_t hybrid[] = { MBEDTLS_SSL_IANA_TLS_GROUP_X25519MLKEM768, MBEDTLS_SSL_IANA_TLS_GROUP_NONE };
        groups = pod;
        run_mode("tickets, hybrid", 0, 1);
        /* every resumed connection makes a new hybrid key exchange, never P-256 and never the ticket alone */
        ident_t srv, alice; make_ident(&srv, "pod"); make_ident(&alice, "alice");
        groups = hybrid; server_setup(&srv, 0, 1); kex_other = 0;
        mbedtls_ssl_session ses; mbedtls_ssl_session_init(&ses);
        seen_t r = connect_once(&alice, NULL, &ses); int full = verify_calls;
        for (int i = 0; i < 4; i++) { r = connect_once(&alice, &ses, &ses); CHECK(r.ok && r.cert && verify_calls == full, "hybrid: resumed %d", i); }
        CHECK(kex_other == 0, "hybrid: %d of 5 connections used another key exchange", kex_other);
        mbedtls_ssl_session_free(&ses); server_free(); groups = NULL;
    }
    /* Freeing the client certificate once the pairing hash is read (net_server.c): resumed
       connections still get the certificate back from the ticket and stay paired. */
    release_peer_cert = 1;
    run_mode("tickets, peer cert released", 0, 1);
    CHECK(peer_saved > 300, "the certificate release freed %ld B", peer_saved);
    printf("peer certificate released: %ld B per connection (host build)\n", peer_saved);
    release_server_hs = release_peer_cert = 0;
    /* A client that releases its state cannot process a ticket (the cloud client): the server's
       NewSessionTicket arrives after the release and tls13_skip_session_ticket() drops it; data still flows both ways. */
    {
        ident_t srv, alice; make_ident(&srv, "pod"); make_ident(&alice, "alice");
        server_setup(&srv, 0, 1);
        release_server_hs = release_client_hs = 1;
        seen_t r = connect_once(&alice, NULL, NULL);
        CHECK(r.ok && r.cert, "client released its handshake state: connected");
        release_server_hs = release_client_hs = 0;
        server_free();
    }
#endif
#if defined(MBEDTLS_SSL_PROTO_TLS1_2)
    run_mode("cache", 1, 0);   /* session-id resumption: TLS 1.2 only */
#endif
#if defined(RESUME_TEST_CLIENT_TLS12)
#define RESUME_TEST_NAME "test_lan_tls_resume_tls12"
#else
#define RESUME_TEST_NAME "test_lan_tls_resume"
#endif
    if (failures) { printf(RESUME_TEST_NAME ": %d FAILED\n", failures); return 1; }
    puts(RESUME_TEST_NAME ": PASS");
    return 0;
}
