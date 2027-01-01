/*
 * test_cloud_tls_policy.c: the certificate policy of the outbound cloud TLS client
 * (src/cloud_tls_policy.c, docs/design/cloud-hardening.md "ECDSA-only cloud trust").
 *
 *  1. The built-in trust anchors (cloud_ca.c) are all elliptic-curve roots on P-256/P-384.
 *  2. The verification profile accepts an ECDSA chain and refuses RSA keys, RSA signatures,
 *     SHA-512 signatures and a chain that mixes them; mbedTLS's default profile (what a config with
 *     a company CA keeps) accepts the RSA chain.
 *  3. A real mbedTLS client with the policy applied exactly as cloud_client.c does it, against a
 *     real mbedTLS server: an ECDSA server connects, an RSA-only server is refused (and noted as
 *     RSA), a server holding both sends its ECDSA chain; the default client still reaches the RSA
 *     server. TLS 1.3 always, TLS 1.2 as well in the TLS12=1 build.
 */
#define MBEDTLS_ALLOW_PRIVATE_ACCESS
#include "cloud_ca.h"
#include "cloud_tls_policy.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "mbedtls_test_keys.h"
#include "unknown_cert.h"
#include "../src/tls13_hs_free.h"
#include "../src/lan_key_kind.h"
#include "../src/lan_cert.h"
#include "mbedtls/ecp.h"
#include "mbedtls/private/pk_private.h"
#include "mbedtls/pk.h"
#include "mbedtls/ssl.h"
#include "mbedtls/x509_crt.h"
#include "mbedtls/sha256.h"
#if defined(MBEDTLS_PSA_CRYPTO_C)
#include "psa/crypto.h"
#endif

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

/* ---- platform hooks of mbedtls_bench_config.h ---- */
void *bench_mbedtls_calloc(size_t n, size_t s) { return calloc(n, s); }
void bench_mbedtls_free(void *p) { free(p); }
long bench_mbedtls_time(long *t) { long v = (long)time(NULL); if (t) *t = v; return v; }
int mbedtls_hardware_poll(void *d, unsigned char *o, size_t l, size_t *ol) {
    (void)d; for (size_t i = 0; i < l; i++) o[i] = (unsigned char)rand(); *ol = l; return 0;
}
mbedtls_ms_time_t mbedtls_ms_time(void) {
    struct timeval tv; gettimeofday(&tv, NULL); return (mbedtls_ms_time_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}


/* A throwaway RSA-2048 test key (openssl genrsa), used for every RSA certificate below. */
static const char rsa_key_pem[] =
    "-----BEGIN RSA PRIVATE KEY-----\n"
    "MIIEowIBAAKCAQEAs/07cUyXwbFaf/wMydJwI7kNX6omPTRshPzUaLvEftIZMlEH\n"
    "m9NbRKCv3C6yU4pJ8gvJDc01+ApagPLurHMMp/YqQVsMKP3WGsM4qQgheIGB0RC+\n"
    "kDXNuYf8zTwE+vQcO+jSiP0CHMNergeuMhX+/EbfL4YxSj7JfnymyDeVIMId1aI+\n"
    "K3+2YoLNnainlH7cgOTDidEfyhpxAutZdLPnb/3LGB99H3w8gW+kFRjCNpGFyZDP\n"
    "NnhXbE/A6Pm7sVS82qdBsHshti2aewRe02rZASKTr4yM3xYDk91dwJN5RshRF+xe\n"
    "wc+jGahegsHLOkfiq3eS8zfhR+k4IfGH2jHWdQIDAQABAoIBAChAOUrdFhL61oJI\n"
    "m5OGvA1BFPyP0H1fe+VBpT7GvuqdkYTvGgR+/6oZRTq4Nqj4BBFdEVlEywztQ9AS\n"
    "g82M7QeixVBYTB/epELX5ZPnfZS1YZKfa/5UCe2zu5UqFvMIJEhBiNOZwR8tkb7Z\n"
    "eNs6kAtazg6Ss/Mml2jx91pPE8p/PlAP14KyezlJZIDwtLQGzDrU2iJfXsdMyuta\n"
    "9CdPuHhl+BHw7hxfsyYkTCHX26T/jaX0FG/5bfWWOq5eie8qS3cQdBdGD7tnuTQK\n"
    "yV/qCHHFgmdaq5CdlPvoM+DIHsuZmGZyd5idO+YbOKi14rgK3AUoCaq0Yl1z+ADC\n"
    "o8sWHwECgYEA6eUrYfNcd2MqwXCsDAGHsLACSCmsHvKGNCTGlh5DGCGStR9cQvv+\n"
    "i6kCPa1yyobaxX1RcStwo3r+iMWk6a4BmSkj/nyIgWnTCcJEjVtjDFi1rEKlKf8K\n"
    "DJpTiai20XednBS+XyGqrPFOPohvsGjbq/WfNDRfexB3zrBk2n3LBeMCgYEAxP/e\n"
    "IlLK984TVcbjE6qFI/ZQycg5Gv8QAcGI0vLhKbb4NohBjKGSqOsFrLm+mvSMgQpC\n"
    "0aziSgnWhk+bYfu0fakzIzUq9Tu8BZ3Zkz0AYxbaqkZjJKJm+eIcjqBQ7MZbRBp3\n"
    "QWNp6c1l4mym3aYlb3GVCXUZAmlbzAQWqKZKIccCgYBEAzivPeXobXS0VUAiKZu8\n"
    "XCH9u+hqA1nU9dCtPFWEQdb4Rgs9CyvEjruxFauoirg47yzsfJY/Y3d6bAZ9UPT0\n"
    "BYuK58mF4DDWyJ/Ifwd5Qp5pXePLJ3dTnNin0eB/Xon9JecJoK+RpIV9F41qvcMK\n"
    "6NyHgKc3EN3Vw2NASY3swwKBgQCiNj3m7V2LpvhszRP2AZcYAZ6MSH4dKKE5kO7l\n"
    "JHEbNDo2TQQMlI564OsPSvMUDQIUzyouFLlQVcF7XtmHWQdJ4aTl/MWeoM01osCh\n"
    "aL2E2jC7vLGuXLuGTxVMq9122e4UqeZAxWdUyXh3dRgBsuloVpJt8yngvniECWnO\n"
    "/P5VyQKBgHX+Dfe0P3giTnVfx4OZ6cOkgqHMCUIENgzIuIJFH0Ko/yqPDbDPx9Xl\n"
    "XJfty8QXcEHNh/KGqiFV7x8hmbErk+OENhoN6tEFbYNFE5oMkD/YDGnC3MlyahkZ\n"
    "ZfOjzW37uJBaQcoDnOOeHHy6t8FdoG4cGtMaglG3KIuD9OmWgD/J\n"
    "-----END RSA PRIVATE KEY-----\n";
typedef struct {
    mbedtls_pk_context key;
    unsigned char der[2048];
    size_t der_len;
    char subject[48];
} ident_t;

static void gen_ec(mbedtls_pk_context *k, mbedtls_ecp_group_id g) {
    CHECK(test_gen_ec(k, g == MBEDTLS_ECP_DP_SECP384R1 ? 384 : 256) == 0, "ec keygen");
}
static void load_rsa(mbedtls_pk_context *k) {
    mbedtls_pk_init(k);
    int rc = mbedtls_pk_parse_key(k, (const unsigned char *)rsa_key_pem, sizeof(rsa_key_pem), NULL, 0);
    CHECK(rc == 0, "rsa key parse: -0x%04x", -rc);
}

/* Make certificate `subject` for the key `id->key`, signed by `issuer_key` as `issuer` with `md`. */
static void issue(ident_t *id, const char *subject, const char *issuer, mbedtls_pk_context *issuer_key,
                  mbedtls_md_type_t md, int ca) {
    mbedtls_x509write_cert w; unsigned char serial[1] = { 7 }; unsigned char buf[2048]; char s[64], i[64];
    snprintf(id->subject, sizeof id->subject, "%s", subject);
    snprintf(s, sizeof s, "CN=%s", subject); snprintf(i, sizeof i, "CN=%s", issuer);
    mbedtls_x509write_crt_init(&w);
    mbedtls_x509write_crt_set_subject_key(&w, &id->key);
    mbedtls_x509write_crt_set_issuer_key(&w, issuer_key);
    mbedtls_x509write_crt_set_subject_name(&w, s);
    mbedtls_x509write_crt_set_issuer_name(&w, i);
    mbedtls_x509write_crt_set_version(&w, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&w, md);
    mbedtls_x509write_crt_set_serial_raw(&w, serial, sizeof serial);
    mbedtls_x509write_crt_set_validity(&w, "20260101000000", "20360101000000");
    mbedtls_x509write_crt_set_basic_constraints(&w, ca, -1);
    int n = mbedtls_x509write_crt_der(&w, buf, sizeof buf);
    CHECK(n > 0, "cert write %d", n);
    if (n > 0) { memcpy(id->der, buf + sizeof buf - n, (size_t)n); id->der_len = (size_t)n; }
    mbedtls_x509write_crt_free(&w);
}

static void add(mbedtls_x509_crt *chain, const ident_t *id) {
    CHECK(mbedtls_x509_crt_parse_der(chain, id->der, id->der_len) == 0, "parse %s", id->subject);
}

#define HOST "test.example"

/* Verify leaf[+inter] against root under profile (NULL = mbedTLS's default). */
static uint32_t verify(const ident_t *leaf, const ident_t *inter, const ident_t *root,
                       const mbedtls_x509_crt_profile *profile) {
    mbedtls_x509_crt chain, trust; uint32_t flags = 0;
    mbedtls_x509_crt_init(&chain); mbedtls_x509_crt_init(&trust);
    add(&chain, leaf);
    if (inter) add(&chain, inter);
    add(&trust, root);
    cloud_tls_peer_reset();
    int rc = mbedtls_x509_crt_verify_with_profile(&chain, &trust, NULL,
                 profile ? profile : &mbedtls_x509_crt_profile_default, HOST, &flags, cloud_tls_verify_cb, NULL);
    if (rc == 0) flags = 0;
    mbedtls_x509_crt_free(&chain); mbedtls_x509_crt_free(&trust);
    return flags;
}

static void test_decision(void) {
    CHECK(cloud_tls_ecdsa_only(false), "built-in trust only: restricted");
    CHECK(!cloud_tls_ecdsa_only(true), "company CA installed: not restricted");
    const uint16_t *a = cloud_tls_sig_algs();
    CHECK(a[0] == 0x0403 && a[1] == 0x0503 && a[2] == 0, "sig algs: ecdsa_secp256r1_sha256, ecdsa_secp384r1_sha384");
    CHECK(a[0] == ((MBEDTLS_SSL_HASH_SHA256 << 8) | MBEDTLS_SSL_SIG_ECDSA) && a[1] == ((MBEDTLS_SSL_HASH_SHA384 << 8) | MBEDTLS_SSL_SIG_ECDSA),
          "same code in TLS 1.2 and 1.3");
    const mbedtls_x509_crt_profile *p = cloud_tls_profile();
    CHECK(!(p->allowed_pks & MBEDTLS_X509_ID_FLAG(MBEDTLS_PK_RSA)), "no RSA keys");
    CHECK(!(p->allowed_pks & MBEDTLS_X509_ID_FLAG(MBEDTLS_PK_RSASSA_PSS)), "no RSA-PSS keys");
    CHECK(p->allowed_mds == (MBEDTLS_X509_ID_FLAG(MBEDTLS_MD_SHA256) | MBEDTLS_X509_ID_FLAG(MBEDTLS_MD_SHA384)), "SHA-256/384 only");
}

/* The embedded roots: all EC, P-256/P-384, each one anchors itself under the profile. They are DER (cloud_ca.h), one
   after the other; the same certificates the PEM bundle held before (fingerprints as tools/gen_cloud_ca.sh pins them). */
static void test_builtin_roots(void) {
    static const struct { const char *cn, *sha256; } want[] = {
        { "ISRG Root X2", "69729b8e15a86efc177a57afb7171dfc64add28c2fca8cf1507e34453ccb1470" },
        { "GTS Root R4", "349dfa4058c5e263123b398ae795573c4e1313c83fe68f93556cd5e8031b3c7d" },
        { "SSL.com TLS ECC Root CA 2022", "c32ffd9f46f936d16c3673990959434b9ad60aafbb9e7cf33654f144cc1ba143" },
    };
    CHECK(CLOUD_CA_PRIMARY == 1 && CLOUD_CA_COUNT == 3, "1 primary + 2 fallback roots (got %d + %d)", CLOUD_CA_PRIMARY,
          CLOUD_CA_COUNT - CLOUD_CA_PRIMARY);
    mbedtls_x509_crt prim, fb;
    mbedtls_x509_crt_init(&prim); mbedtls_x509_crt_init(&fb);
    const unsigned char *der = cloud_ca_der;
    for (int i = 0; i < CLOUD_CA_COUNT; der += cloud_ca_der_len[i++]) {
        /* as cloud_client.c loads them: the first with mbedtls_x509_crt_parse (altcp's create), the rest added as DER */
        int rc = i == 0 ? mbedtls_x509_crt_parse(&prim, der, cloud_ca_der_len[i])
                        : mbedtls_x509_crt_parse_der(i < CLOUD_CA_PRIMARY ? &prim : &fb, der, cloud_ca_der_len[i]);
        CHECK(rc == 0, "root %d parses (%d)", i, rc);
        unsigned char d[32];
        mbedtls_sha256(der, cloud_ca_der_len[i], d, 0);
        char hex[65];
        for (int k = 0; k < 32; k++) snprintf(hex + 2 * k, 3, "%02x", d[k]);
        CHECK(!strcmp(hex, want[i].sha256), "root %d fingerprint %s", i, hex);
    }
    int n = 0;
    for (mbedtls_x509_crt *lists[2] = { &prim, &fb }, **l = lists; l < lists + 2; l++)
        for (const mbedtls_x509_crt *c = *l; c && c->raw.len; c = c->next) {
            char subj[160];
            mbedtls_x509_dn_gets(subj, sizeof(subj), &c->subject);
            CHECK(n < 3 && strstr(subj, want[n].cn) != NULL, "root %d subject %s", n, subj);
            n++;
            CHECK(mbedtls_pk_get_type(&c->pk) == MBEDTLS_PK_ECKEY, "root %d is an EC key", n);
            size_t bits = mbedtls_pk_get_bitlen(&c->pk);
            CHECK(c->pk.MBEDTLS_PRIVATE(ec_family) == PSA_ECC_FAMILY_SECP_R1 && (bits == 256 || bits == 384), "root %d curve", n);
            uint32_t flags = 0;
            mbedtls_x509_crt one; mbedtls_x509_crt_init(&one);
            mbedtls_x509_crt_parse_der(&one, c->raw.p, c->raw.len);
            int rc = mbedtls_x509_crt_verify_with_profile(&one, &one, NULL, cloud_tls_profile(), NULL, &flags, NULL, NULL);
            CHECK(rc == 0 && flags == 0, "root %d verifies against itself under the profile (flags 0x%x)", n, (unsigned)flags);
            mbedtls_x509_crt_free(&one);
        }
    int p = 0, f = 0;
    for (const mbedtls_x509_crt *c = &prim; c && c->raw.len; c = c->next) p++;
    for (const mbedtls_x509_crt *c = &fb; c && c->raw.len; c = c->next) f++;
    CHECK(p == 1 && f == 2, "1 primary + 2 fallback roots in the chains (got %d + %d)", p, f);
    mbedtls_x509_crt_free(&prim); mbedtls_x509_crt_free(&fb);
}

static void test_profile(void) {
    const mbedtls_x509_crt_profile *P = cloud_tls_profile();
    ident_t ecroot, ecint, ecleaf, rsaroot, rsaleaf, ec256root, sha512leaf, xleaf;
    gen_ec(&ecroot.key, MBEDTLS_ECP_DP_SECP384R1);
    gen_ec(&ecint.key, MBEDTLS_ECP_DP_SECP384R1);
    gen_ec(&ecleaf.key, MBEDTLS_ECP_DP_SECP256R1);
    load_rsa(&rsaroot.key); load_rsa(&rsaleaf.key);
    gen_ec(&ec256root.key, MBEDTLS_ECP_DP_SECP256R1);
    gen_ec(&sha512leaf.key, MBEDTLS_ECP_DP_SECP256R1);
    gen_ec(&xleaf.key, MBEDTLS_ECP_DP_SECP256R1);
    issue(&ecroot, "EC Root", "EC Root", &ecroot.key, MBEDTLS_MD_SHA384, 1);
    issue(&ecint, "EC Int", "EC Root", &ecroot.key, MBEDTLS_MD_SHA384, 1);
    issue(&ecleaf, HOST, "EC Int", &ecint.key, MBEDTLS_MD_SHA256, 0);
    issue(&rsaroot, "RSA Root", "RSA Root", &rsaroot.key, MBEDTLS_MD_SHA256, 1);
    issue(&rsaleaf, HOST, "RSA Root", &rsaroot.key, MBEDTLS_MD_SHA256, 0);
    issue(&ec256root, "EC256 Root", "EC256 Root", &ec256root.key, MBEDTLS_MD_SHA512, 1);
    issue(&sha512leaf, HOST, "EC256 Root", &ec256root.key, MBEDTLS_MD_SHA512, 0);
    issue(&xleaf, HOST, "RSA Root", &rsaroot.key, MBEDTLS_MD_SHA256, 0);   /* EC leaf signed by an RSA CA */

    /* the live server's shape: P-256 leaf <- P-384 intermediate <- P-384 root */
    CHECK(verify(&ecleaf, &ecint, &ecroot, P) == 0, "ECDSA chain accepted");
    CHECK(verify(&ecleaf, &ecint, &ecroot, NULL) == 0, "ECDSA chain accepted by the default profile too");
    CHECK(!cloud_tls_peer_rsa(), "an ECDSA chain is not reported as RSA");

    /* an RSA-2048 chain: fine under the default profile (a company CA), refused by ours */
    CHECK(verify(&rsaleaf, NULL, &rsaroot, NULL) == 0, "RSA chain accepted by the default profile");
    cloud_tls_peer_reset();
    uint32_t f = verify(&rsaleaf, NULL, &rsaroot, P);
    CHECK(f & (MBEDTLS_X509_BADCERT_BAD_PK | MBEDTLS_X509_BADCERT_BAD_KEY), "RSA chain refused (flags 0x%x)", (unsigned)f);
    CHECK(cloud_tls_peer_rsa(), "the RSA chain was noted");
    cloud_tls_peer_reset();
    CHECK(!cloud_tls_peer_rsa(), "reset clears the note");

    /* an EC leaf under an RSA CA: the RSA signature and root key are refused */
    f = verify(&xleaf, NULL, &rsaroot, P);
    CHECK(f & (MBEDTLS_X509_BADCERT_BAD_PK | MBEDTLS_X509_BADCERT_BAD_KEY), "RSA-signed EC leaf refused (flags 0x%x)", (unsigned)f);

    /* SHA-512 signatures are outside the profile (the live chain uses SHA-256/384) */
    CHECK(verify(&sha512leaf, NULL, &ec256root, NULL) == 0, "SHA-512 chain accepted by the default profile");
    f = verify(&sha512leaf, NULL, &ec256root, P);
    CHECK(f & MBEDTLS_X509_BADCERT_BAD_MD, "SHA-512 chain refused (flags 0x%x)", (unsigned)f);

    /* an RSA root cannot anchor an ECDSA-only config: the built-in list has none, but a chain
       that reaches it is refused as well */
    mbedtls_pk_free(&ecroot.key); mbedtls_pk_free(&ecint.key); mbedtls_pk_free(&ecleaf.key);
    mbedtls_pk_free(&rsaroot.key); mbedtls_pk_free(&rsaleaf.key); mbedtls_pk_free(&ec256root.key);
    mbedtls_pk_free(&sha512leaf.key); mbedtls_pk_free(&xleaf.key);
}

/* ---- handshakes ---- */
typedef struct { unsigned char b[2][24000]; size_t n[2]; } pipe_t;
typedef struct { pipe_t *p; int rd; } io_t;
static int io_send(void *c, const unsigned char *b, size_t l) {
    io_t *i = c; int w = 1 - i->rd; memcpy(i->p->b[w] + i->p->n[w], b, l); i->p->n[w] += l; return (int)l;
}
static int io_recv(void *c, unsigned char *b, size_t l) {
    io_t *i = c; int d = i->rd; if (!i->p->n[d]) return MBEDTLS_ERR_SSL_WANT_READ;
    size_t k = l < i->p->n[d] ? l : i->p->n[d]; memcpy(b, i->p->b[d], k);
    memmove(i->p->b[d], i->p->b[d] + k, i->p->n[d] - k); i->p->n[d] -= k; return (int)k;
}

typedef struct { int ok; int peer_ec; int data; char kex[20]; uint32_t flags; } hs_t;

/* One handshake. restricted = the cloud client's built-in-trust configuration, exactly as
   cloud_client.c builds it (trust list, profile, signature algorithms, verify callback);
   otherwise the defaults a company CA config keeps. tls12 = the client offers TLS 1.2 only. */
static const char *hs_host = HOST;            /* the name the client expects */
static const uint16_t *hs_groups;             /* the client's groups, NULL: the defaults */
static hs_t handshake(mbedtls_ssl_config *sconf, mbedtls_x509_crt *trust, int restricted, int tls12) {
    hs_t r = {0};
    mbedtls_ssl_config cconf; mbedtls_ssl_config_init(&cconf);
    mbedtls_ssl_config_defaults(&cconf, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM, MBEDTLS_SSL_PRESET_DEFAULT);
    mbedtls_ssl_conf_authmode(&cconf, MBEDTLS_SSL_VERIFY_REQUIRED);   /* a refusal ends the handshake */
    mbedtls_ssl_conf_ca_chain(&cconf, trust, NULL);
    if (restricted) {
        mbedtls_ssl_conf_cert_profile(&cconf, cloud_tls_profile());
        mbedtls_ssl_conf_sig_algs(&cconf, cloud_tls_sig_algs());
        mbedtls_ssl_conf_verify(&cconf, cloud_tls_verify_cb, NULL);
    }
#if defined(MBEDTLS_SSL_PROTO_TLS1_2)
    if (tls12) mbedtls_ssl_conf_max_tls_version(&cconf, MBEDTLS_SSL_VERSION_TLS1_2);
#else
    (void)tls12;
#endif
    if (hs_groups) mbedtls_ssl_conf_groups(&cconf, hs_groups);
    pipe_t *p = calloc(1, sizeof *p); io_t ci = { p, 1 }, si = { p, 0 };
    mbedtls_ssl_context c, s; mbedtls_ssl_init(&c); mbedtls_ssl_init(&s);
    mbedtls_ssl_setup(&c, &cconf); mbedtls_ssl_setup(&s, sconf);
    mbedtls_ssl_set_hostname(&c, hs_host);
    mbedtls_ssl_set_bio(&c, &ci, io_send, io_recv, NULL); mbedtls_ssl_set_bio(&s, &si, io_send, io_recv, NULL);
    cloud_tls_peer_reset();
    int rc = 0, rs = 0;
    for (int i = 0; i < 100 && (c.state != MBEDTLS_SSL_HANDSHAKE_OVER || s.state != MBEDTLS_SSL_HANDSHAKE_OVER); i++) {
        if (c.state != MBEDTLS_SSL_HANDSHAKE_OVER) rc = mbedtls_ssl_handshake(&c);
        if (s.state != MBEDTLS_SSL_HANDSHAKE_OVER) rs = mbedtls_ssl_handshake(&s);
        if ((rc && rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) ||
            (rs && rs != MBEDTLS_ERR_SSL_WANT_READ && rs != MBEDTLS_ERR_SSL_WANT_WRITE)) break;
    }
    if (getenv("POLICY_TEST_DEBUG")) printf("  handshake: client -0x%04x server -0x%04x verify 0x%x\n", -rc, -rs, (unsigned)mbedtls_ssl_get_verify_result(&c));
    r.ok = c.state == MBEDTLS_SSL_HANDSHAKE_OVER && s.state == MBEDTLS_SSL_HANDSHAKE_OVER;
    const mbedtls_x509_crt *peer = mbedtls_ssl_get_peer_cert(&c);
    if (r.ok && peer) r.peer_ec = mbedtls_pk_get_type(&peer->pk) == MBEDTLS_PK_ECKEY;
    r.flags = mbedtls_ssl_get_verify_result(&c);
    if (r.ok && !tls12) {
        unsigned char x[6] = {0};
        snprintf(r.kex, sizeof r.kex, "%s", tls13_kex_name(&c));
        r.data = mbedtls_ssl_write(&c, (const unsigned char *)"hello", 5) == 5 && mbedtls_ssl_read(&s, x, 5) == 5 && !memcmp(x, "hello", 5) &&
                 !strcmp(r.kex, tls13_kex_name(&s));
    }
    mbedtls_ssl_free(&c); mbedtls_ssl_free(&s); mbedtls_ssl_config_free(&cconf); free(p);
    return r;
}

static void test_handshakes(int tls12) {
    const char *ver = tls12 ? "TLS 1.2" : "TLS 1.3";
    ident_t ecroot, ecleaf, rsaroot, rsaleaf;
    gen_ec(&ecroot.key, MBEDTLS_ECP_DP_SECP384R1);
    gen_ec(&ecleaf.key, MBEDTLS_ECP_DP_SECP256R1);
    load_rsa(&rsaroot.key); load_rsa(&rsaleaf.key);
    issue(&ecroot, "EC Root", "EC Root", &ecroot.key, MBEDTLS_MD_SHA384, 1);
    issue(&ecleaf, HOST, "EC Root", &ecroot.key, MBEDTLS_MD_SHA256, 0);
    issue(&rsaroot, "RSA Root", "RSA Root", &rsaroot.key, MBEDTLS_MD_SHA256, 1);
    issue(&rsaleaf, HOST, "RSA Root", &rsaroot.key, MBEDTLS_MD_SHA256, 0);

    /* The client trusts both roots here, so the policy alone decides (the built-in list has no RSA
       root, which test_builtin_roots checks). */
    mbedtls_x509_crt trust, ecchain, rsachain;
    mbedtls_x509_crt_init(&trust); mbedtls_x509_crt_init(&ecchain); mbedtls_x509_crt_init(&rsachain);
    add(&trust, &ecroot); add(&trust, &rsaroot);
    add(&ecchain, &ecleaf); add(&rsachain, &rsaleaf);

    mbedtls_ssl_config ec_srv, rsa_srv, both_srv;
    mbedtls_ssl_config *cfgs[3] = { &ec_srv, &rsa_srv, &both_srv };
    for (int i = 0; i < 3; i++) {
        mbedtls_ssl_config_init(cfgs[i]);
        mbedtls_ssl_config_defaults(cfgs[i], MBEDTLS_SSL_IS_SERVER, MBEDTLS_SSL_TRANSPORT_STREAM, MBEDTLS_SSL_PRESET_DEFAULT);
    }
    mbedtls_ssl_conf_own_cert(&ec_srv, &ecchain, &ecleaf.key);
    mbedtls_ssl_conf_own_cert(&rsa_srv, &rsachain, &rsaleaf.key);
    mbedtls_ssl_conf_own_cert(&both_srv, &rsachain, &rsaleaf.key);   /* RSA first: the default order picks it */
    mbedtls_ssl_conf_own_cert(&both_srv, &ecchain, &ecleaf.key);

    hs_t h = handshake(&ec_srv, &trust, 1, tls12);
    CHECK(h.ok && h.peer_ec, "%s: restricted client, ECDSA server: connects", ver);
    h = handshake(&rsa_srv, &trust, 1, tls12);
    /* The server finds no signature algorithm in common and ends the handshake before it sends a
       certificate, so nothing is noted here (the cloud client reports a plain "tls handshake
       failed"). A server that sends its RSA chain anyway is noted: test_profile. */
    CHECK(!h.ok, "%s: restricted client, RSA-only server: refused", ver);
    h = handshake(&both_srv, &trust, 1, tls12);
    CHECK(h.ok && h.peer_ec, "%s: restricted client, server with both: sent the ECDSA chain", ver);

    /* a company CA config keeps the defaults: an RSA server works (the CA may be RSA) */
    if (tls12) {   /* the pod's PSA build cannot sign RSA-PSS as a TLS 1.3 server: no RSA server for 1.3 here */
        h = handshake(&rsa_srv, &trust, 0, tls12);
        CHECK(h.ok && !h.peer_ec, "%s: default client, RSA server: connects", ver);
    }
    h = handshake(&ec_srv, &trust, 0, tls12);
    CHECK(h.ok && h.peer_ec, "%s: default client, ECDSA server: connects", ver);

    /* The cloud link as it runs in production, all at once: only X25519MLKEM768, the certificate policy, the
       chain and the host name checked, and data. Then the same with one thing wrong at a time. */
    if (!tls12) {
        static const uint16_t hybrid[] = { MBEDTLS_SSL_IANA_TLS_GROUP_X25519MLKEM768, MBEDTLS_SSL_IANA_TLS_GROUP_NONE };
        mbedtls_x509_crt wrong; mbedtls_x509_crt_init(&wrong); add(&wrong, &rsaroot);
        hs_groups = hybrid; mbedtls_ssl_conf_groups(&ec_srv, hybrid); mbedtls_ssl_conf_groups(&rsa_srv, hybrid);
        h = handshake(&ec_srv, &trust, 1, 0);
        CHECK(h.ok && h.data && h.flags == 0 && !strcmp(h.kex, "X25519MLKEM768"), "hybrid, verified: connects (ok %d data %d kex %s)", h.ok, h.data, h.kex);
        h = handshake(&ec_srv, &wrong, 1, 0);
        CHECK(!h.ok && (h.flags & MBEDTLS_X509_BADCERT_NOT_TRUSTED), "hybrid, untrusted root: refused (0x%x)", (unsigned)h.flags);
        hs_host = "other.example"; h = handshake(&ec_srv, &trust, 1, 0); hs_host = HOST;
        CHECK(!h.ok && (h.flags & MBEDTLS_X509_BADCERT_CN_MISMATCH), "hybrid, another host name: refused (0x%x)", (unsigned)h.flags);
        h = handshake(&rsa_srv, &trust, 1, 0);
        CHECK(!h.ok, "hybrid, RSA server: refused by the policy");
        static const uint16_t p256[] = { MBEDTLS_SSL_IANA_TLS_GROUP_SECP256R1, MBEDTLS_SSL_IANA_TLS_GROUP_NONE };
        mbedtls_ssl_conf_groups(&ec_srv, p256); h = handshake(&ec_srv, &trust, 1, 0);
        CHECK(!h.ok, "a client with only the hybrid does not fall back to P-256");
        hs_groups = NULL; mbedtls_x509_crt_free(&wrong);
        static const uint16_t all[] = { MBEDTLS_SSL_IANA_TLS_GROUP_SECP256R1, MBEDTLS_SSL_IANA_TLS_GROUP_X25519, MBEDTLS_SSL_IANA_TLS_GROUP_NONE };
        mbedtls_ssl_conf_groups(&ec_srv, all); mbedtls_ssl_conf_groups(&rsa_srv, all);
    }

    /* A chain that ends in a certificate of an unknown algorithm (Mbed-TLS/mbedtls#11126): what comes before it
       still has to lead to a trusted root, and the unknown one never makes up for that. */
    {
        mbedtls_x509_crt extra, *last = &ecchain, other;
        mbedtls_x509_crt_init(&extra); extra.raw.p = unknown_der; extra.raw.len = sizeof unknown_der;
        last->next = &extra;
        h = handshake(&ec_srv, &trust, 1, tls12);
        CHECK(h.ok && h.peer_ec, "%s: restricted client, trusted chain + unknown certificate: connects", ver);
        mbedtls_x509_crt_init(&other); add(&other, &rsaroot);      /* does not vouch for the server */
        h = handshake(&ec_srv, &other, 1, tls12);
        CHECK(!h.ok, "%s: restricted client, untrusted chain + unknown certificate: refused", ver);
        last->next = NULL;
        h = handshake(&ec_srv, &other, 1, tls12);
        CHECK(!h.ok, "%s: restricted client, untrusted chain: refused", ver);
        mbedtls_x509_crt_free(&other);
    }

    for (int i = 0; i < 3; i++) mbedtls_ssl_config_free(cfgs[i]);
    mbedtls_x509_crt_free(&trust); mbedtls_x509_crt_free(&ecchain); mbedtls_x509_crt_free(&rsachain);
    mbedtls_pk_free(&ecroot.key); mbedtls_pk_free(&ecleaf.key); mbedtls_pk_free(&rsaroot.key); mbedtls_pk_free(&rsaleaf.key);
}

/* The pod's own certificate (lan_cert_writer.c), and what lan_tls.c asks of a stored one at every boot. */
static void lan_cert_roundtrip(void) {
    static const uint8_t serial[8] = { 0x41, 1, 2, 3, 4, 5, 6, 7 };
    char key[300], crt[1200];
    lan_cert_args_t a = { "CN=benchpod-test", "benchpod-test", "benchpod-test.local", serial, sizeof serial,
                          key, sizeof key, crt, sizeof crt };
    CHECK(lan_cert_write(&a) == 0, "the pod's certificate is written");
    mbedtls_x509_crt c; mbedtls_x509_crt_init(&c);
    mbedtls_pk_context k, r; mbedtls_pk_init(&k);
    CHECK(mbedtls_x509_crt_parse(&c, (const unsigned char *)crt, strlen(crt) + 1) == 0, "it parses");
    CHECK(mbedtls_pk_parse_key(&k, (const unsigned char *)key, strlen(key) + 1, NULL, 0) == 0, "its key parses");
    CHECK(mbedtls_pk_check_pair(&c.pk, &k) == 0, "they belong together");
    CHECK(lan_key_is_ec(&k) && !lan_key_is_rsa(&k) && lan_key_is_ec(&c.pk), "an EC key");
    load_rsa(&r);
    CHECK(lan_key_is_rsa(&r) && !lan_key_is_ec(&r), "an RSA key");
    mbedtls_pk_free(&r); mbedtls_pk_free(&k); mbedtls_x509_crt_free(&c);
}

int main(void) {
#if defined(MBEDTLS_PSA_CRYPTO_C)
    if (psa_crypto_init() != PSA_SUCCESS) { puts("psa"); return 1; }
    lan_cert_roundtrip();
#endif
    test_decision();
    test_builtin_roots();
    test_profile();
    test_handshakes(0);
#if defined(MBEDTLS_SSL_PROTO_TLS1_2)
    test_handshakes(1);
#endif
#if defined(MBEDTLS_SSL_PROTO_TLS1_2)
#define POLICY_TEST_NAME "test_cloud_tls_policy_tls12"
#else
#define POLICY_TEST_NAME "test_cloud_tls_policy"
#endif
    if (failures) { printf(POLICY_TEST_NAME ": %d FAILED\n", failures); return 1; }
    puts(POLICY_TEST_NAME ": PASS");
    return 0;
}
