#ifndef MBEDTLS_PORT_H
#define MBEDTLS_PORT_H

/* Start the PSA crypto core (mutexes, random generator). Once, in main(), before any task runs: from
   Mbed TLS 4.x every key, certificate and TLS call needs it. */
void mbedtls_crypto_init(void);

/* The TLS part, before any TLS configuration (net_init()): the PKA. */
void mbedtls_port_init(void);

#endif /* MBEDTLS_PORT_H */
