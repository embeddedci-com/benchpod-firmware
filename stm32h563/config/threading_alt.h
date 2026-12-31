/* threading_alt.h: Mbed TLS's mutexes on FreeRTOS (MBEDTLS_THREADING_ALT, src/mbedtls_port.c).
 *
 * Mbed TLS 4.x runs all cryptography through the PSA core, whose key slots and random generator are
 * shared: the net task (TLS), the hw worker (certificates, signatures of updates) and the console use
 * them at the same time. */
#ifndef THREADING_ALT_H
#define THREADING_ALT_H
#include "FreeRTOS.h"
#include "semphr.h"
typedef struct { SemaphoreHandle_t h; } mbedtls_platform_mutex_t;
typedef int mbedtls_platform_condition_variable_t;    /* the library has them, nothing here waits on one */
#endif
