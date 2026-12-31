/* mbedtls_test_keys.h: EC test keys for the suites that run a real TLS handshake. */
#ifndef MBEDTLS_TEST_KEYS_H
#define MBEDTLS_TEST_KEYS_H
#include "mbedtls/pk.h"
#include "psa/crypto.h"

/* A new P-256 or P-384 key pair in k (initialized here). 0 or a PSA error. */
__attribute__((unused)) static int test_gen_ec(mbedtls_pk_context *k, size_t bits)
{
    psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT;
    mbedtls_svc_key_id_t id = MBEDTLS_SVC_KEY_ID_INIT;
    mbedtls_pk_init(k);
    psa_set_key_type(&at, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&at, bits);
    psa_set_key_algorithm(&at, PSA_ALG_ECDSA(PSA_ALG_ANY_HASH));
    psa_set_key_usage_flags(&at, PSA_KEY_USAGE_SIGN_HASH | PSA_KEY_USAGE_EXPORT | PSA_KEY_USAGE_COPY);
    int rc = (int)psa_generate_key(&at, &id);
    if (rc == 0) rc = mbedtls_pk_copy_from_psa(id, k);
    (void)psa_destroy_key(id);
    return rc;
}
#endif
