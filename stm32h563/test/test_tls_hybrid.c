/* test_tls_hybrid.c: what our fork adds to Mbed TLS (docs/design/mbedtls4.md). First the TLS 1.3 key exchange X25519MLKEM768 (our addition to Mbed TLS,
 * library/ssl_tls13_hybrid.c, with src/mlkem768.c) with the pod's own configuration: both sides, the
 * fallbacks through a HelloRetryRequest, damaged shares, and memory given back.
 *
 *   test_tls_hybrid                the test
 *   test_tls_hybrid serve PORT     one connection as the server, against another implementation
 *   test_tls_hybrid connect PORT   one connection as the client
 */
#define MBEDTLS_ALLOW_PRIVATE_ACCESS
#include "ssl_misc.h"
#include "mbedtls_test_keys.h"
#include "unknown_cert.h"
#include "../src/lan_cert.h"
void *mlkem768_alloc(size_t len, size_t align);
void mlkem768_free(void *p);

#include <arpa/inet.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static long live, count, fail_at;      /* fail_at: this allocation fails (0: none) */
/* Like the pod's heap: aligned to 8 bytes and, on purpose, never to 16. */
void *bench_mbedtls_calloc(size_t n, size_t s) {
    if (++count == fail_at) return NULL;
    unsigned char *p = calloc(1, n * s + 16); if (!p) return NULL;
    live++; return p + 8;
}
void bench_mbedtls_free(void *p) { if (p) { live--; free((unsigned char *)p - 8); } }
long bench_mbedtls_time(long *t) { long v = (long)time(NULL); if (t) *t = v; return v; }
mbedtls_ms_time_t mbedtls_ms_time(void) { return (mbedtls_ms_time_t)time(NULL) * 1000; }

static int failures;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); puts(""); failures++; } } while (0)

#define HY  MBEDTLS_SSL_IANA_TLS_GROUP_X25519MLKEM768
#define X   MBEDTLS_SSL_IANA_TLS_GROUP_X25519
#define P2  MBEDTLS_SSL_IANA_TLS_GROUP_SECP256R1
#define P3  MBEDTLS_SSL_IANA_TLS_GROUP_SECP384R1
static const uint16_t pod_groups[] = { HY, P2, P3, X, 0 }, classic[] = { P2, P3, 0 }, p384_first[] = { P3, HY, 0 }, only_hy[] = { HY, 0 };

typedef struct { unsigned char b[65536]; size_t r, w; } dir_t;
typedef struct { dir_t *in, *out; int is_server; } io_t;
static int flip_server_at;     /* flip this byte of the server's first flight */
static int spoil_x25519;       /* 1: the client's, 2: the server's X25519 key becomes 0, a point of low order */
static int spoil_mlkem;        /* the client's encapsulation key gets a value out of range */
static int dup_extension;      /* repeat the supported_versions extension of the client's first flight */
static int fd_send(void *c, const unsigned char *b, size_t n) { return (int)write(*(int *)c, b, n); }
static int fd_recv(void *c, unsigned char *b, size_t n) { int k = (int)read(*(int *)c, b, n); return k == 0 ? MBEDTLS_ERR_SSL_CONN_EOF : k; }
/* The X25519MLKEM768 key share in a flight: group, length (1216 from the client, 1120 from the server), share */
static unsigned char *find_share(unsigned char *b, size_t n, size_t len) {
    const unsigned char h[4] = { 0x11, 0xec, (unsigned char)(len >> 8), (unsigned char)len };
    for (size_t i = 0; i + 4 + len <= n; i++) if (!memcmp(b + i, h, 4)) return b + i + 4;
    return NULL;
}
/* A fatal illegal_parameter alert, in plaintext as it is before the handshake keys */
static int has_illegal_parameter(const dir_t *d) {
    static const unsigned char a[7] = { 21, 3, 3, 0, 2, 2, 47 };
    for (size_t i = 0; i + 7 <= d->w; i++) if (!memcmp(d->b + i, a, 7)) return 1;
    return 0;
}
static int p_send(void *c, const unsigned char *b, size_t n) {
    io_t *io = c;
    memcpy(io->out->b + io->out->w, b, n);
    unsigned char *sh;
    if (spoil_x25519 == 1 && !io->is_server && (sh = find_share(io->out->b + io->out->w, n, 1216))) { memset(sh + 1184, 0, 32); spoil_x25519 = 0; }
    if (spoil_x25519 == 2 && io->is_server && (sh = find_share(io->out->b + io->out->w, n, 1120))) { memset(sh + 1088, 0, 32); spoil_x25519 = 0; }
    if (spoil_mlkem && !io->is_server && (sh = find_share(io->out->b + io->out->w, n, 1216))) { memset(sh, 0xff, 3); spoil_mlkem = 0; }
    if (io->is_server && flip_server_at && io->out->w == 0 && n > (size_t)flip_server_at) { io->out->b[flip_server_at] ^= 1; flip_server_at = 0; }
    if (!io->is_server && dup_extension && io->out->w == 0) {
        /* record (5) | handshake (4) | version (2), random (32), session id, suites, compression | extensions */
        unsigned char *b0 = io->out->b, *q = b0 + 5 + 4 + 34; size_t m = n;
        q += 1 + q[0]; q += 2 + (q[0] << 8 | q[1]); q += 1 + q[0];
        static const unsigned char ext[7] = { 0x00, 0x2b, 0x00, 0x03, 0x02, 0x03, 0x04 };
        memcpy(b0 + m, ext, 7); dup_extension = 0; n += 7;
        unsigned v = (unsigned)(q[0] << 8 | q[1]) + 7; q[0] = (unsigned char)(v >> 8); q[1] = (unsigned char)v;
        v = (unsigned)(b0[7] << 8 | b0[8]) + 7; b0[7] = (unsigned char)(v >> 8); b0[8] = (unsigned char)v;
        v = (unsigned)(b0[3] << 8 | b0[4]) + 7; b0[3] = (unsigned char)(v >> 8); b0[4] = (unsigned char)v;
        io->out->w += n; return (int)m;
    }
    io->out->w += n; return (int)n;
}
static int p_recv(void *c, unsigned char *b, size_t n) {
    dir_t *d = ((io_t *)c)->in; size_t k = d->w - d->r; if (!k) return MBEDTLS_ERR_SSL_WANT_READ;
    if (k > n) k = n; memcpy(b, d->b + d->r, k); d->r += k; return (int)k;
}

static mbedtls_x509_crt crt; static mbedtls_pk_context key;
static void conf(mbedtls_ssl_config *c, int server, const uint16_t *groups) {
    mbedtls_ssl_config_init(c);
    mbedtls_ssl_config_defaults(c, server, MBEDTLS_SSL_TRANSPORT_STREAM, 0);
    mbedtls_ssl_conf_authmode(c, MBEDTLS_SSL_VERIFY_NONE);
    mbedtls_ssl_conf_groups(c, groups);
    if (server) mbedtls_ssl_conf_own_cert(c, &crt, &key);
}

typedef struct { int ok, group, hrr, rc, rs, c_alert, s_alert; } res_t;
static res_t run(const uint16_t *cg, const uint16_t *sg) {
    static dir_t a, b; a.r = a.w = b.r = b.w = 0;
    mbedtls_ssl_config cc, sc; conf(&cc, MBEDTLS_SSL_IS_CLIENT, cg); conf(&sc, MBEDTLS_SSL_IS_SERVER, sg);
    mbedtls_ssl_context c, s; mbedtls_ssl_init(&c); mbedtls_ssl_init(&s);
    mbedtls_ssl_setup(&c, &cc); mbedtls_ssl_setup(&s, &sc); mbedtls_ssl_set_hostname(&c, NULL);
    io_t ci = { &a, &b, 0 }, si = { &b, &a, 1 };
    mbedtls_ssl_set_bio(&c, &ci, p_send, p_recv, NULL); mbedtls_ssl_set_bio(&s, &si, p_send, p_recv, NULL);
    res_t r = {0};
    for (int i = 0; i < 40; i++) {
        if (c.state != MBEDTLS_SSL_HANDSHAKE_OVER && (r.rc = mbedtls_ssl_handshake(&c)) != 0 && r.rc != MBEDTLS_ERR_SSL_WANT_READ) break;
        if (s.state != MBEDTLS_SSL_HANDSHAKE_OVER && (r.rs = mbedtls_ssl_handshake(&s)) != 0 && r.rs != MBEDTLS_ERR_SSL_WANT_READ) break;
    }
    if (c.state == MBEDTLS_SSL_HANDSHAKE_OVER && s.state == MBEDTLS_SSL_HANDSHAKE_OVER) {
        unsigned char x[4] = {0};
        r.group = s.handshake->offered_group_id; r.hrr = s.handshake->hello_retry_request_flag;
        CHECK(!s.handshake->mlkem_dk && !s.handshake->mlkem_peer_ek && !s.handshake->mlkem_secret_set &&
              !c.handshake->mlkem_dk && !c.handshake->mlkem_secret_set, "the ML-KEM secrets are gone after the handshake");
        r.ok = mbedtls_ssl_write(&c, (const unsigned char *)"abc", 3) == 3 && mbedtls_ssl_read(&s, x, 3) == 3 && !memcmp(x, "abc", 3);
    }
    r.c_alert = has_illegal_parameter(&b); r.s_alert = has_illegal_parameter(&a);
    mbedtls_ssl_free(&c); mbedtls_ssl_free(&s); mbedtls_ssl_config_free(&cc); mbedtls_ssl_config_free(&sc);
    return r;
}

static int over_socket(int server, int port) {
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = inet_addr("127.0.0.1") };
    int l = socket(AF_INET, SOCK_STREAM, 0), one = 1, fd = l; setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (server) { if (bind(l, (void *)&sa, sizeof sa) || listen(l, 1)) { perror("listen"); return 1; } fd = accept(l, NULL, NULL); }
    else if (connect(fd, (void *)&sa, sizeof sa)) { perror("connect"); return 1; }
    mbedtls_ssl_config c; conf(&c, server, only_hy);
    mbedtls_ssl_context s; mbedtls_ssl_init(&s); mbedtls_ssl_setup(&s, &c); mbedtls_ssl_set_hostname(&s, NULL);
    mbedtls_ssl_set_bio(&s, &fd, fd_send, fd_recv, NULL);
    int rc = mbedtls_ssl_handshake(&s);
    printf("handshake %d, group 0x%04x\n", rc, rc ? 0 : s.handshake->offered_group_id);
    if (rc == 0) { mbedtls_ssl_write(&s, (const unsigned char *)"hello from mbedtls\n", 19); mbedtls_ssl_close_notify(&s); }
    close(fd); return rc != 0;
}

int main(int argc, char **argv) {
    if (psa_crypto_init() != PSA_SUCCESS) return 1;
    static const uint8_t serial[8] = { 0x41, 1, 2, 3, 4, 5, 6, 7 }; char kp[300], cp[1200];
    lan_cert_args_t a = { "CN=t", "t", "t.local", serial, sizeof serial, kp, sizeof kp, cp, sizeof cp };
    mbedtls_x509_crt_init(&crt); mbedtls_pk_init(&key);
    if (lan_cert_write(&a) || mbedtls_x509_crt_parse(&crt, (void *)cp, strlen(cp) + 1) || mbedtls_pk_parse_key(&key, (void *)kp, strlen(kp) + 1, NULL, 0)) return 1;
    if (argc == 3) return over_socket(!strcmp(argv[1], "serve"), atoi(argv[2]));

    (void)run(pod_groups, pod_groups);   /* first use allocates */
    long before = live;
    res_t r = run(pod_groups, pod_groups);
    CHECK(r.ok && r.group == HY && !r.hrr, "pod to pod: X25519MLKEM768 at once (ok %d group %04x)", r.ok, r.group);
    r = run(classic, pod_groups);
    CHECK(r.ok && r.group == P2 && !r.hrr, "a client without it: P-256 as before");
    r = run(pod_groups, classic);
    CHECK(r.ok && r.group == P2 && r.hrr, "a server without it: P-256 after a HelloRetryRequest (ok %d group %04x rc %d rs %d)", r.ok, r.group, r.rc, r.rs);
    /* Switched off on the pod (bp_conf_groups: no hybrid in the list): a client's hybrid share, even a broken one,
       is never looked at. The server goes on and waits. (The handshake cannot finish: the share was damaged on
       its way, so the two transcripts differ.) */
    spoil_mlkem = 1; r = run(pod_groups, classic);
    CHECK(!spoil_mlkem && !r.s_alert && r.rs == MBEDTLS_ERR_SSL_WANT_READ, "switched off: a broken hybrid share is not read (alert %d rs %d)", r.s_alert, r.rs);
    r = run(only_hy, classic);
    CHECK(!r.ok, "switched off: a client with only the hybrid is refused");
    r = run(p384_first, only_hy);
    CHECK(r.ok && r.group == HY && r.hrr, "a HelloRetryRequest asks for it (ok %d group %04x rc %d rs %d)", r.ok, r.group, r.rc, r.rs);
    /* one bit of the ciphertext, then of the X25519 key, in the ServerHello (5 + 4 + 2 + 32 + 33 + 3 bytes and
       the extensions come first; the share is the last 1120 bytes or followed by supported_versions) */
    flip_server_at = 400;  r = run(only_hy, only_hy); CHECK(!r.ok, "a damaged ML-KEM ciphertext: no connection");
    flip_server_at = 1190; r = run(only_hy, only_hy); CHECK(!r.ok, "a damaged X25519 key: no connection");
    CHECK(flip_server_at == 0, "the damage was applied");

    /* Mbed-TLS/mbedtls#10579: an extension that appears twice is refused, not parsed twice */
    dup_extension = 1; r = run(pod_groups, pod_groups);
    CHECK(!r.ok && r.rs == MBEDTLS_ERR_SSL_ILLEGAL_PARAMETER && !dup_extension, "a repeated extension (ok %d rs %d)", r.ok, r.rs);
    /* Mbed-TLS/mbedtls#11126: a last certificate of an unknown algorithm in the server's chain is skipped */
    {
        mbedtls_x509_crt extra; mbedtls_x509_crt_init(&extra);
        CHECK(mbedtls_x509_crt_parse_der(&extra, unknown_der, sizeof unknown_der) != 0, "this build does not know Ed25519");
        mbedtls_x509_crt_init(&extra); extra.raw.p = unknown_der; extra.raw.len = sizeof unknown_der;
        crt.next = &extra; r = run(pod_groups, pod_groups); crt.next = NULL;
        CHECK(r.ok, "a chain that ends in an unknown certificate (ok %d rc %d rs %d)", r.ok, r.rc, r.rs);
    }

    /* RFC 10024, sections 4.2 and 4.3: these end the connection with an illegal_parameter alert */
    spoil_mlkem = 1; r = run(only_hy, only_hy);
    CHECK(!r.ok && r.rs == MBEDTLS_ERR_SSL_ILLEGAL_PARAMETER && r.s_alert && !spoil_mlkem, "an encapsulation key out of range (rs %d alert %d)", r.rs, r.s_alert);
    spoil_x25519 = 1; r = run(only_hy, only_hy);
    CHECK(!r.ok && r.rs == MBEDTLS_ERR_SSL_ILLEGAL_PARAMETER && r.s_alert && !spoil_x25519, "the client's X25519 key is 0 (rs %d alert %d)", r.rs, r.s_alert);
    spoil_x25519 = 2; r = run(only_hy, only_hy);
    CHECK(!r.ok && r.rc == MBEDTLS_ERR_SSL_ILLEGAL_PARAMETER && r.c_alert && !spoil_x25519, "the server's X25519 key is 0 (rc %d alert %d)", r.rc, r.c_alert);

    /* Memory runs out at any point of a handshake: everything comes back, and the next one works */
    {
        psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT; mbedtls_svc_key_id_t held;   /* keeps the key store's first slice */
        psa_set_key_type(&at, PSA_KEY_TYPE_AES); psa_set_key_bits(&at, 256); psa_set_key_algorithm(&at, PSA_ALG_GCM);
        psa_set_key_usage_flags(&at, PSA_KEY_USAGE_ENCRYPT);
        CHECK(psa_generate_key(&at, &held) == PSA_SUCCESS, "key");
        (void)run(only_hy, only_hy);
        long base = live; count = 0; r = run(only_hy, only_hy); long total = count; int failed = 0;
        CHECK(r.ok && live == base, "before");
        /* every one of the first 300, then a sample: the big-number math allocates thousands of times */
        int tried = 0;
        for (long i = 1; i <= total; i += i < 300 ? 1 : 29, tried++) {
            count = 0; fail_at = i; r = run(only_hy, only_hy); fail_at = 0;
            if (!r.ok) failed++;
            CHECK(live == base, "allocation %ld of %ld failed: %ld blocks leaked", i, total, live - base); base = live;
        }
        CHECK(failed > tried / 2, "most failures end the handshake (%d of %d)", failed, tried);
        r = run(only_hy, only_hy); CHECK(r.ok, "works again afterwards");
        printf("handshake with one of its %ld allocations failing: %d tried, %d refused\n", total, tried, failed);
        psa_destroy_key(held);
    }
    /* The buffers ML-KEM gets are aligned as it wants, whatever the heap does */
    for (size_t n = 1; n < 20000; n += 37) {
        unsigned char *p = mlkem768_alloc(n, 32); CHECK(p && ((uintptr_t)p & 31u) == 0, "buffer of %zu", n);
        if (p) { memset(p, 0xa5, n); mlkem768_free(p); }
    }
    CHECK(mlkem768_alloc(SIZE_MAX - 8, 32) == NULL, "a size that overflows");

    unsigned char ek[1184], dk[2400], ct[1088], s1[32], s2[32];
    CHECK(mbedtls_ssl_mlkem768_keypair(ek, dk) == 0 && mbedtls_ssl_mlkem768_encaps(ct, s1, ek) == 0 &&
          mbedtls_ssl_mlkem768_decaps(s2, ct, dk) == 0 && !memcmp(s1, s2, 32), "ML-KEM round trip");
    ct[7] ^= 1;
    CHECK(mbedtls_ssl_mlkem768_decaps(s2, ct, dk) == 0 && memcmp(s1, s2, 32), "implicit rejection: another secret, no error");
    memset(ek, 0xff, 3);
    CHECK(mbedtls_ssl_mlkem768_encaps(ct, s1, ek) == MBEDTLS_ERR_SSL_ILLEGAL_PARAMETER, "a key with a value out of range is refused");
    CHECK(live == before, "memory: %ld blocks not given back", live - before);
    printf("test_tls_hybrid: %s\n", failures ? "FAILED" : "PASS");
    return failures != 0;
}
