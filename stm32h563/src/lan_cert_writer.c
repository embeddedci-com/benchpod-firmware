/* lan_cert_writer.c — runs from the W25Q (xip_image.h): the LAN TLS key and certificate writer.
 *
 * lan_cert.h. It and the mbedTLS code only it uses (the certificate, key and PEM writers, EC key
 * generation and the ASN.1 writers nothing else calls: linked into .xip_maint by name in the linker
 * script, lines marked XIP_LAN_CERT) run at the first boot and on `lan_tls regenerate` only. No
 * static state; the rest of mbedTLS (bignum, EC, SHA-256, the DRBG) stays in internal flash and is
 * called as usual. */
#include "lan_cert.h"

#include "mbedtls/oid.h"
#include "mbedtls/pk.h"
#include "mbedtls/x509_crt.h"
#include "psa/crypto.h"

#include <string.h>

int lan_cert_write(lan_cert_args_t *a)
{
    mbedtls_pk_context pk;
    mbedtls_x509write_cert w;
    mbedtls_pk_init(&pk);
    mbedtls_x509write_crt_init(&w);
    /* The key is made in PSA and copied out: pk then holds its own copy, which the PEM writer exports. */
    psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&at, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&at, 256);
    psa_set_key_algorithm(&at, PSA_ALG_ECDSA(PSA_ALG_ANY_HASH));
    psa_set_key_usage_flags(&at, PSA_KEY_USAGE_SIGN_HASH | PSA_KEY_USAGE_EXPORT | PSA_KEY_USAGE_COPY);
    mbedtls_svc_key_id_t id = MBEDTLS_SVC_KEY_ID_INIT;
    int ret = (int)psa_generate_key(&at, &id);
    if (ret == 0) ret = mbedtls_pk_copy_from_psa(id, &pk);
    (void)psa_destroy_key(id);
    if (ret != 0) goto out;

    mbedtls_x509_san_list san2 = { .node = { .type = MBEDTLS_X509_SAN_DNS_NAME,
        .san.unstructured_name = { .p = (unsigned char *)a->dns2, .len = strlen(a->dns2) } }, .next = NULL };
    mbedtls_x509_san_list san1 = { .node = { .type = MBEDTLS_X509_SAN_DNS_NAME,
        .san.unstructured_name = { .p = (unsigned char *)a->dns1, .len = strlen(a->dns1) } }, .next = &san2 };
    mbedtls_asn1_sequence eku = { .buf = { .tag = MBEDTLS_ASN1_OID,
        .len = MBEDTLS_OID_SIZE(MBEDTLS_OID_SERVER_AUTH), .p = (unsigned char *)MBEDTLS_OID_SERVER_AUTH }, .next = NULL };

    mbedtls_x509write_crt_set_version(&w, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&w, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&w, &pk);
    mbedtls_x509write_crt_set_issuer_key(&w, &pk);
    if ((ret = mbedtls_x509write_crt_set_subject_name(&w, a->subject)) != 0 ||
        (ret = mbedtls_x509write_crt_set_issuer_name(&w, a->subject)) != 0 ||
        (ret = mbedtls_x509write_crt_set_serial_raw(&w, (unsigned char *)a->serial, a->serial_len)) != 0 ||
        (ret = mbedtls_x509write_crt_set_validity(&w, "20250101000000", "99991231235959")) != 0 ||
        (ret = mbedtls_x509write_crt_set_basic_constraints(&w, 0, -1)) != 0 ||
        (ret = mbedtls_x509write_crt_set_key_usage(&w, MBEDTLS_X509_KU_DIGITAL_SIGNATURE)) != 0 ||
        (ret = mbedtls_x509write_crt_set_ext_key_usage(&w, &eku)) != 0 ||
        (ret = mbedtls_x509write_crt_set_subject_alternative_name(&w, &san1)) != 0)
        goto out;
    if ((ret = mbedtls_x509write_crt_pem(&w, (unsigned char *)a->crt_pem, a->crt_cap)) != 0)
        goto out;
    ret = mbedtls_pk_write_key_pem(&pk, (unsigned char *)a->key_pem, a->key_cap);
out:
    mbedtls_x509write_crt_free(&w);
    mbedtls_pk_free(&pk);
    return ret;
}
