#ifndef LAN_CERT_H
#define LAN_CERT_H
/*
 * lan_cert — the pod's own LAN TLS key and self-signed certificate (lan_tls.c).
 *
 * The writer (mbedTLS's key, certificate and PEM writers, lan_cert_writer.c) runs from the usb XIP
 * image (xip_image.h, XIP_FN_LAN_CERT_MAKE): it runs at the first boot and on `lan_tls regenerate`
 * only, so its 7.7 KB stay out of internal flash. lan_cert_make() runs it in an XIP session on the
 * hw worker. The EMC test build links it into internal flash and calls it directly.
 */
#include <stddef.h>
#include <stdint.h>

/* What the writer needs: the names, a serial and the output buffers. */
typedef struct {
    int (*f_rng)(void *, unsigned char *, size_t);   /* internal flash: mbedtls_ctr_drbg_random */
    void *p_rng;
    const char *subject;                              /* "CN=benchpod-xxxxxx" */
    const char *dns1, *dns2;                          /* the subject alternative names */
    const uint8_t *serial;
    size_t serial_len;
    char *key_pem;  size_t key_cap;
    char *crt_pem;  size_t crt_cap;
} lan_cert_args_t;

/* The writer itself: a P-256 key and a self-signed certificate as PEM. 0 or an mbedTLS error. */
int lan_cert_write(lan_cert_args_t *a);

/* lan_cert_write in an XIP session (on the hw worker only). 0 when written; else NULL-terminated
   reason in why (a busy bus, a missing xip blob, or a writer error). */
int lan_cert_make(lan_cert_args_t *a, char *why, size_t why_cap);

#endif
