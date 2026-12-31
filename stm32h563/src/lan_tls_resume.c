#define MBEDTLS_ALLOW_PRIVATE_ACCESS
#include "lan_tls_resume.h"
#include "mbedtls/platform.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/ssl_cache.h"
#include "mbedtls/ssl_ticket.h"
#include "mbedtls/x509_crt.h"
#include "psa/crypto.h"

#include <string.h>

/* The session carries a client certificate (what the pairing check needs after the resume). */
static int has_peer_cert(const mbedtls_ssl_session *s)
{
#if defined(MBEDTLS_X509_CRT_PARSE_C) && defined(MBEDTLS_SSL_KEEP_PEER_CERTIFICATE)
    return s->peer_cert != NULL;
#else
    (void)s;
    return 0;
#endif
}

#if defined(MBEDTLS_SSL_CACHE_C)
int lan_tls_cache_get(void *data, const unsigned char *session_id, size_t session_id_len,
                      mbedtls_ssl_session *session)
{
    int ret = mbedtls_ssl_cache_get(data, session_id, session_id_len, session);
    if (ret == 0 && !has_peer_cert(session)) return 1;   /* 1: not found */
    return ret;
}
#endif

/* ---- Tickets: our wrapper around mbedTLS's ticket ----------------------------------------------
 *
 *   0x01 || mbedTLS ticket                                    (TLS 1.2: its session keeps the cert)
 *   0x02 || inner length (2, BE) || mbedTLS ticket || IV (12) || sealed cert DER || tag (16)
 *                                                             (TLS 1.3 with a client certificate)
 *
 * The cert is sealed with AES-256-GCM under a key made at the first ticket of this boot, with the
 * header and the inner ticket as additional data, so a client cannot swap in another computer's
 * certificate, and nobody can read it from the ClientHello (TLS 1.3 sends the ticket in the clear).
 */
#define TKT_PLAIN   0x01
#define TKT_SEALED  0x02
#define TKT_IV_LEN  12
#define TKT_TAG_LEN 16

static mbedtls_svc_key_id_t s_seal_key = MBEDTLS_SVC_KEY_ID_INIT;
static int s_seal_key_ok;

static int seal_key(void)
{
    if (s_seal_key_ok) return 0;
    psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&at, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&at, 256);
    psa_set_key_algorithm(&at, PSA_ALG_GCM);
    psa_set_key_usage_flags(&at, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    if (psa_generate_key(&at, &s_seal_key) != PSA_SUCCESS) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    s_seal_key_ok = 1;
    return 0;
}

static int seal(int decrypt, const unsigned char *iv, const unsigned char *aad, size_t aad_len,
                const unsigned char *in, size_t len, unsigned char *out, unsigned char *tag)
{
    /* The tag follows the certificate in the ticket (out + len == tag when sealing, in + len == tag
       when opening), which is how PSA wants it. */
    size_t n = 0;
    psa_status_t st = decrypt
        ? psa_aead_decrypt(s_seal_key, PSA_ALG_GCM, iv, TKT_IV_LEN, aad, aad_len, in, len + TKT_TAG_LEN, out, len, &n)
        : psa_aead_encrypt(s_seal_key, PSA_ALG_GCM, iv, TKT_IV_LEN, aad, aad_len, in, len, out, len + TKT_TAG_LEN, &n);
    if (st == PSA_SUCCESS && (decrypt ? in + len : out + len) != tag) st = PSA_ERROR_CORRUPTION_DETECTED;
    return (int)st;
}

int lan_tls_ticket_write(void *p_ticket, const mbedtls_ssl_session *session, unsigned char *start,
                         const unsigned char *end, size_t *tlen, uint32_t *lifetime)
{
    size_t ilen = 0;
    int ret;
#if defined(MBEDTLS_SSL_PROTO_TLS1_3) && defined(MBEDTLS_SSL_KEEP_PEER_CERTIFICATE)
    if (session->tls_version == MBEDTLS_SSL_VERSION_TLS1_3 && session->peer_cert != NULL) {
        const mbedtls_x509_crt *crt = session->peer_cert;
        size_t extra = 3 + TKT_IV_LEN + crt->raw.len + TKT_TAG_LEN;
        if ((size_t)(end - start) < extra) return MBEDTLS_ERR_SSL_BUFFER_TOO_SMALL;
        if ((ret = seal_key()) != 0) return ret;
        ret = mbedtls_ssl_ticket_write(p_ticket, session, start + 3, end - (extra - 3), &ilen, lifetime);
        if (ret != 0) return ret;
        if (ilen > 0xFFFF) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
        start[0] = TKT_SEALED;
        start[1] = (unsigned char)(ilen >> 8);
        start[2] = (unsigned char)ilen;
        unsigned char *iv = start + 3 + ilen, *ct = iv + TKT_IV_LEN, *tag = ct + crt->raw.len;
        if (psa_generate_random(iv, TKT_IV_LEN) != PSA_SUCCESS) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
        ret = seal(0, iv, start, 3 + ilen, crt->raw.p, crt->raw.len, ct, tag);
        if (ret != 0) return ret;
        *tlen = 3 + ilen + TKT_IV_LEN + crt->raw.len + TKT_TAG_LEN;
        return 0;
    }
#endif
    if (end - start < 1) return MBEDTLS_ERR_SSL_BUFFER_TOO_SMALL;
    ret = mbedtls_ssl_ticket_write(p_ticket, session, start + 1, end, &ilen, lifetime);
    if (ret != 0) return ret;
    start[0] = TKT_PLAIN;
    *tlen = 1 + ilen;
    return 0;
}

/* ---- TLS 1.3: certificates waiting for their handshake ----------------------------------------
 *
 * mbedTLS's TLS 1.3 server copies only the ticket's own fields from the parsed session
 * (ssl_tls13_session_copy_ticket), not the peer certificate. So the parse callback parks the
 * opened certificate here under the ticket's resumption key, and lan_tls_resume_attach() (called
 * by the altcp glue after every handshake step) hangs it on the handshake's session before the
 * handshake ends. The resumption key is secret, per ticket, and copied into session_negotiate.
 * Since mbedTLS 3.6.8 it is in session->secret (resumption_key_len bytes); the old field is still
 * there as resumption_key_unused, always zero: comparing that would match any parked entry. */
#if defined(MBEDTLS_SSL_PROTO_TLS1_3) && defined(MBEDTLS_SSL_KEEP_PEER_CERTIFICATE)
#define PARKED_MAX 4
typedef struct {
    unsigned char key[MBEDTLS_SSL_TLS1_3_TICKET_RESUMPTION_KEY_LEN];
    uint8_t key_len;
    unsigned char *der;   /* mbedtls_calloc'd, NULL: free slot */
    size_t der_len;
} parked_t;
static parked_t s_parked[PARKED_MAX];
static unsigned s_parked_next;

static void parked_free(parked_t *p)
{
    if (p->der) { mbedtls_platform_zeroize(p->der, p->der_len); mbedtls_free(p->der); }
    mbedtls_platform_zeroize(p, sizeof *p);
}

static void park(const mbedtls_ssl_session *s, unsigned char *der, size_t der_len)
{
    parked_t *p = &s_parked[s_parked_next++ % PARKED_MAX];   /* the oldest goes */
    parked_free(p);
    memcpy(p->key, s->secret, s->resumption_key_len);
    p->key_len = s->resumption_key_len;
    p->der = der;
    p->der_len = der_len;
}

static int open_sealed(void *p_ticket, mbedtls_ssl_session *session, unsigned char *buf, size_t len)
{
    if (len < 3) return MBEDTLS_ERR_SSL_INVALID_MAC;
    size_t ilen = ((size_t)buf[1] << 8) | buf[2];
    if (len < 3 + ilen + TKT_IV_LEN + TKT_TAG_LEN) return MBEDTLS_ERR_SSL_INVALID_MAC;
    size_t clen = len - 3 - ilen - TKT_IV_LEN - TKT_TAG_LEN;
    if (!s_seal_key_ok || clen == 0) return MBEDTLS_ERR_SSL_SESSION_TICKET_EXPIRED;
    unsigned char *iv = buf + 3 + ilen, *ct = iv + TKT_IV_LEN, *tag = ct + clen;
    unsigned char *der = mbedtls_calloc(1, clen);
    if (!der) return MBEDTLS_ERR_SSL_ALLOC_FAILED;
    /* The additional data (header + inner ticket) must be read before mbedTLS decrypts the inner
       ticket in place. */
    int ret = seal(1, iv, buf, 3 + ilen, ct, clen, der, tag);
    if (ret == 0) ret = mbedtls_ssl_ticket_parse(p_ticket, session, buf + 3, ilen);
    if (ret == 0 && session->tls_version != MBEDTLS_SSL_VERSION_TLS1_3) ret = MBEDTLS_ERR_SSL_INVALID_MAC;
    if (ret != 0) { mbedtls_platform_zeroize(der, clen); mbedtls_free(der); return ret; }
    park(session, der, clen);
    return 0;
}

void lan_tls_resume_attach(mbedtls_ssl_context *ssl)
{
    if (ssl->conf == NULL || ssl->conf->endpoint != MBEDTLS_SSL_IS_SERVER) return;
    mbedtls_ssl_session *s = ssl->session_negotiate;
    if (s == NULL || s->peer_cert != NULL || s->resumption_key_len == 0) return;
    for (unsigned i = 0; i < PARKED_MAX; i++) {
        parked_t *p = &s_parked[i];
        if (!p->der || p->key_len != s->resumption_key_len ||
            memcmp(p->key, s->secret, p->key_len) != 0) continue;
        mbedtls_x509_crt *crt = mbedtls_calloc(1, sizeof *crt);
        if (crt) {
            mbedtls_x509_crt_init(crt);
            if (mbedtls_x509_crt_parse_der(crt, p->der, p->der_len) == 0) s->peer_cert = crt;
            else { mbedtls_x509_crt_free(crt); mbedtls_free(crt); }
        }
        parked_free(p);
        return;
    }
}
#else
void lan_tls_resume_attach(mbedtls_ssl_context *ssl) { (void)ssl; }
#endif

/* The caller frees `session` on any non-zero return, so a refusal needs no cleanup here. */
int lan_tls_ticket_parse(void *p_ticket, mbedtls_ssl_session *session, unsigned char *buf, size_t len)
{
    if (len < 1) return MBEDTLS_ERR_SSL_INVALID_MAC;
#if defined(MBEDTLS_SSL_PROTO_TLS1_3) && defined(MBEDTLS_SSL_KEEP_PEER_CERTIFICATE)
    if (buf[0] == TKT_SEALED) return open_sealed(p_ticket, session, buf, len);
#endif
    if (buf[0] != TKT_PLAIN) return MBEDTLS_ERR_SSL_INVALID_MAC;
    int ret = mbedtls_ssl_ticket_parse(p_ticket, session, buf + 1, len - 1);
    /* A plain ticket is a TLS 1.2 session with its certificate inside, or one without a
       certificate (then refused: a full handshake asks for one). A TLS 1.3 session from a plain
       ticket never has one. */
    if (ret == 0 && !has_peer_cert(session)) return MBEDTLS_ERR_SSL_SESSION_TICKET_EXPIRED;
    return ret;
}
