#ifndef TLS_REC_STATS_H
#define TLS_REC_STATS_H
/*
 * Telemetry for the size of the TLS records the LAN server receives (status lan_tls).
 *
 * The receive buffer holds MBEDTLS_SSL_IN_CONTENT_LEN bytes (16384) per connection. A client that
 * never sends a record over 4096 bytes would let the pod use a smaller buffer; these two numbers
 * say whether any client still does. Only the LAN server counts (the cloud client does not).
 */
#include <stddef.h>
#include <stdint.h>

#define TLS_REC_SMALL 4096u   /* the record size a 4 KB receive buffer would still take */

typedef struct {
    uint32_t peak;         /* largest plaintext record seen since boot, bytes */
    uint32_t over_small;   /* records with more than TLS_REC_SMALL bytes of plaintext */
} tls_rec_stats_t;

/* Count one received application-data record of `len` plaintext bytes. */
static inline void tls_rec_note(tls_rec_stats_t *s, size_t len) {
    if (len > s->peak) {
        s->peak = (uint32_t)len;
    }
    if (len > TLS_REC_SMALL) {
        s->over_small++;
    }
}

/* Pod-wide since boot (altcp_tls_mbedtls_bp.c); status reads them. */
uint32_t lan_tls_rx_record_max(void);     /* the compile-time limit, MBEDTLS_SSL_IN_CONTENT_LEN */
uint32_t lan_tls_rx_record_peak(void);
uint32_t lan_tls_rx_records_over_4k(void);

#endif
