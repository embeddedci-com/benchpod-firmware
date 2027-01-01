#ifndef LAN_KEY_KIND_H
#define LAN_KEY_KIND_H
/*
 * The kind of a parsed key, public or private. A wrong "neither" makes the pod throw away its stored
 * LAN certificate and make a new one, which breaks every computer that pinned it: tested in
 * test/test_cloud_tls_policy.c with both kinds. (mbedtls_pk_can_do_psa() is not the way to ask: it says
 * no to a wildcard hash.)
 */
#include "mbedtls/pk.h"

#include <stdbool.h>

static inline bool lan_key_is_ec(const mbedtls_pk_context *k)  { return PSA_KEY_TYPE_IS_ECC(k->MBEDTLS_PRIVATE(psa_type)); }
static inline bool lan_key_is_rsa(const mbedtls_pk_context *k) { return PSA_KEY_TYPE_IS_RSA(k->MBEDTLS_PRIVATE(psa_type)); }
#endif
