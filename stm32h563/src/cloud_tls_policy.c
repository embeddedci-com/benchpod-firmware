/* The certificate policy of the outbound cloud TLS client: see cloud_tls_policy.h. */
#include "cloud_tls_policy.h"

#include "mbedtls/ecp.h"          /* the curve numbers of a certificate profile */
#include "mbedtls/private/pk_private.h" /* the key type numbers of a certificate profile */
#include "mbedtls/ssl.h"

bool cloud_tls_ecdsa_only(bool company_ca) { return !company_ca; }

static const mbedtls_x509_crt_profile s_profile = {
    /* signatures: SHA-256 and SHA-384 only */
    MBEDTLS_X509_ID_FLAG(MBEDTLS_MD_SHA256) | MBEDTLS_X509_ID_FLAG(MBEDTLS_MD_SHA384),
    /* keys and signature algorithms: ECDSA only (an EC key reads as ECKEY, a signature as ECDSA) */
    MBEDTLS_X509_ID_FLAG(MBEDTLS_PK_ECKEY) | MBEDTLS_X509_ID_FLAG(MBEDTLS_PK_ECDSA),
    /* curves: NIST P-256 and P-384 */
    MBEDTLS_X509_ID_FLAG(MBEDTLS_ECP_DP_SECP256R1) | MBEDTLS_X509_ID_FLAG(MBEDTLS_ECP_DP_SECP384R1),
    /* no RSA key is allowed at all */
    0,
};

const mbedtls_x509_crt_profile *cloud_tls_profile(void) { return &s_profile; }

static const uint16_t s_sig_algs[] = {
    MBEDTLS_TLS1_3_SIG_ECDSA_SECP256R1_SHA256,
    MBEDTLS_TLS1_3_SIG_ECDSA_SECP384R1_SHA384,
    MBEDTLS_TLS1_3_SIG_NONE,
};

const uint16_t *cloud_tls_sig_algs(void) { return s_sig_algs; }

static volatile bool s_peer_rsa;

int cloud_tls_verify_cb(void *ctx, mbedtls_x509_crt *crt, int depth, uint32_t *flags) {
    (void)ctx; (void)depth; (void)flags;
    mbedtls_pk_type_t t = mbedtls_pk_get_type(&crt->pk);
    if (t == MBEDTLS_PK_RSA || t == MBEDTLS_PK_RSASSA_PSS) s_peer_rsa = true;
    return 0;
}

void cloud_tls_peer_reset(void) { s_peer_rsa = false; }
bool cloud_tls_peer_rsa(void)   { return s_peer_rsa; }
