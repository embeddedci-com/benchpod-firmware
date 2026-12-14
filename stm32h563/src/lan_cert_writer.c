/* lan_cert_writer.c — runs from the W25Q (xip_image.h): the LAN TLS key and certificate writer.
 *
 * lan_cert.h. It and the mbedTLS code only it uses (the certificate, key and PEM writers, EC key
 * generation and the ASN.1 writers nothing else calls: linked into .xip_maint by name in the linker
 * script, lines marked XIP_LAN_CERT) run at the first boot and on `lan_tls regenerate` only. No
 * static state; the rest of mbedTLS (bignum, EC, SHA-256, the DRBG) stays in internal flash and is
 * called as usual. */
#include "lan_cert.h"

#include "mbedtls/ecp.h"
#include "mbedtls/oid.h"
#include "mbedtls/pk.h"
#include "mbedtls/x509_crt.h"

#include <string.h>

int lan_cert_write(lan_cert_args_t *a)
{
    mbedtls_pk_context pk;
    mbedtls_x509write_cert w;
    mbedtls_pk_init(&pk);
    mbedtls_x509write_crt_init(&w);
    int ret = mbedtls_pk_setup(&pk, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY));
    if (ret == 0) ret = mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(pk), a->f_rng, a->p_rng);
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
    if ((ret = mbedtls_x509write_crt_pem(&w, (unsigned char *)a->crt_pem, a->crt_cap, a->f_rng, a->p_rng)) != 0)
        goto out;
    ret = mbedtls_pk_write_key_pem(&pk, (unsigned char *)a->key_pem, a->key_cap);
out:
    mbedtls_x509write_crt_free(&w);
    mbedtls_pk_free(&pk);
    return ret;
}
