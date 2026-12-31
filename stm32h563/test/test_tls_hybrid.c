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
#include "../src/lan_cert.h"

#include <arpa/inet.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static long live;
void *bench_mbedtls_calloc(size_t n, size_t s) { void *p = calloc(n, s); if (p) live++; return p; }
void bench_mbedtls_free(void *p) { if (p) live--; free(p); }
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
static int dup_extension;      /* repeat the supported_versions extension of the client's first flight */
static int fd_send(void *c, const unsigned char *b, size_t n) { return (int)write(*(int *)c, b, n); }
static int fd_recv(void *c, unsigned char *b, size_t n) { int k = (int)read(*(int *)c, b, n); return k == 0 ? MBEDTLS_ERR_SSL_CONN_EOF : k; }
static int p_send(void *c, const unsigned char *b, size_t n) {
    io_t *io = c;
    memcpy(io->out->b + io->out->w, b, n);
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
/* A certificate with a key and signature this configuration does not know (Ed25519) */
static unsigned char unknown_der[] = {
    0x30,0x82,0x01,0x21,0x30,0x81,0xd4,0xa0,0x03,0x02,0x01,0x02,0x02,0x14,0x27,0x3a,0xe2,0x6a,0x09,0x1e,
    0x82,0x84,0x4a,0x8a,0x89,0x1b,0x3e,0xe9,0x57,0xb9,0x47,0x19,0xe8,0x82,0x30,0x05,0x06,0x03,0x2b,0x65,
    0x70,0x30,0x16,0x31,0x14,0x30,0x12,0x06,0x03,0x55,0x04,0x03,0x0c,0x0b,0x75,0x6e,0x6b,0x6e,0x6f,0x77,
    0x6e,0x2d,0x61,0x6c,0x67,0x30,0x20,0x17,0x0d,0x32,0x36,0x31,0x32,0x33,0x31,0x32,0x31,0x32,0x35,0x30,
    0x30,0x5a,0x18,0x0f,0x32,0x31,0x32,0x36,0x31,0x32,0x30,0x37,0x32,0x31,0x32,0x35,0x30,0x30,0x5a,0x30,
    0x16,0x31,0x14,0x30,0x12,0x06,0x03,0x55,0x04,0x03,0x0c,0x0b,0x75,0x6e,0x6b,0x6e,0x6f,0x77,0x6e,0x2d,
    0x61,0x6c,0x67,0x30,0x2a,0x30,0x05,0x06,0x03,0x2b,0x65,0x70,0x03,0x21,0x00,0xcd,0x29,0x02,0xef,0x73,
    0xb4,0x91,0x07,0x24,0x0b,0xac,0x57,0xba,0x48,0x8e,0x96,0x03,0xe5,0x45,0xb7,0x29,0xd2,0xef,0x99,0xe7,
    0x1b,0xda,0x30,0x6c,0x32,0x24,0x5c,0xa3,0x32,0x30,0x30,0x30,0x1d,0x06,0x03,0x55,0x1d,0x0e,0x04,0x16,
    0x04,0x14,0xbd,0x56,0x13,0x26,0x06,0x9e,0x6d,0xd0,0x1d,0x73,0x7c,0xf7,0x53,0x9e,0x9e,0xd0,0x4a,0x4f,
    0x17,0xea,0x30,0x0f,0x06,0x03,0x55,0x1d,0x13,0x01,0x01,0xff,0x04,0x05,0x30,0x03,0x01,0x01,0xff,0x30,
    0x05,0x06,0x03,0x2b,0x65,0x70,0x03,0x41,0x00,0xad,0x02,0x45,0xee,0x93,0x43,0x88,0xd7,0x40,0xae,0x02,
    0xd4,0x7e,0xc1,0x76,0x76,0x4b,0xb2,0x5b,0x74,0x47,0x85,0x52,0x6c,0xc9,0xd5,0x06,0x56,0x14,0xbf,0x38,
    0x13,0xc1,0x13,0x3e,0x9a,0xf7,0x2d,0x72,0x27,0xa0,0x72,0xe5,0x26,0xbd,0x31,0xfc,0x64,0xf3,0xb2,0xec,
    0xec,0xe1,0x4a,0xb9,0x6c,0x25,0x5e,0xb7,0x4b,0x27,0xb7,0x27,0x0c };
static void conf(mbedtls_ssl_config *c, int server, const uint16_t *groups) {
    mbedtls_ssl_config_init(c);
    mbedtls_ssl_config_defaults(c, server, MBEDTLS_SSL_TRANSPORT_STREAM, 0);
    mbedtls_ssl_conf_authmode(c, MBEDTLS_SSL_VERIFY_NONE);
    mbedtls_ssl_conf_groups(c, groups);
    if (server) mbedtls_ssl_conf_own_cert(c, &crt, &key);
}

typedef struct { int ok, group, hrr, rc, rs; } res_t;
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
