/*
 * mbedtls_port.c — bare-metal glue for mbedTLS on the STM32H563:
 *   - heap routed to the FreeRTOS allocator (thread-safe; the tiny newlib
 *     linker heap is nowhere near big enough for a TLS handshake), and
 *   - entropy from the STM32H5 hardware TRNG (MBEDTLS_PSA_DRIVER_GET_ENTROPY), and
 *   - the PSA core's mutexes (MBEDTLS_THREADING_ALT, config/threading_alt.h).
 *
 * mbedtls_crypto_init() runs once in main(), before any task: Mbed TLS 4.x refuses to parse a key or
 * a certificate until it has, and the hw worker loads the company CA (cloud_extras_load) while the
 * net task is still starting. mbedtls_port_init() is the TLS part (see net_init()).
 */
#include "mbedtls_port.h"

#include "mbedtls/platform.h"
#include "mbedtls/platform_time.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "mbedtls/threading.h"
#include "rng.h"            /* rng_fill — STM32H5 TRNG with error reporting */
#include "pico/time.h"      /* time_us_64 — monotonic uptime for bench_mbedtls_time */

#include <string.h>

#if defined(BENCHPOD_PKA)
#include "pka_ecc.h"
#endif

#include "psa/crypto.h"
#include "bp_log.h"

/* ---- mutexes for the PSA core ---- */
static int mtx_init(mbedtls_platform_mutex_t *m)
{
    m->h = xSemaphoreCreateMutex();
    return m->h ? 0 : MBEDTLS_ERR_THREADING_USAGE_ERROR;
}
static void mtx_free(mbedtls_platform_mutex_t *m)
{
    if (m->h) vSemaphoreDelete(m->h);
    m->h = NULL;
}
/* Before the scheduler runs there is one thread of execution and a mutex cannot be taken. */
static int mtx_lock(mbedtls_platform_mutex_t *m)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) return 0;
    return xSemaphoreTake(m->h, portMAX_DELAY) == pdTRUE ? 0 : MBEDTLS_ERR_THREADING_USAGE_ERROR;
}
static int mtx_unlock(mbedtls_platform_mutex_t *m)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) return 0;
    return xSemaphoreGive(m->h) == pdTRUE ? 0 : MBEDTLS_ERR_THREADING_USAGE_ERROR;
}
/* Condition variables: the library declares them for multi-threaded key destruction and never waits. */
static int  cv_ok(mbedtls_platform_condition_variable_t *c)   { (void)c; return 0; }
static void cv_free(mbedtls_platform_condition_variable_t *c) { (void)c; }
static int  cv_wait(mbedtls_platform_condition_variable_t *c, mbedtls_platform_mutex_t *m)
{
    (void)c; (void)m;
    return MBEDTLS_ERR_THREADING_USAGE_ERROR;
}

/* mbedtls_calloc/free replacement: FreeRTOS heap_4 + zero-fill (pvPortMalloc does
   not clear).  Bound to mbedTLS via MBEDTLS_PLATFORM_CALLOC_MACRO/FREE_MACRO in
   mbedtls_bench_config.h (compile-time), so EVERY mbedTLS allocation lands on the
   256 KB FreeRTOS heap — NOT the 64 KB lwIP MEM_SIZE (which altcp_tls would otherwise
   commandeer, blocking a 2nd concurrent TLS session). Non-static: referenced by the
   macro from mbedTLS headers across translation units. */
void *bench_mbedtls_calloc(size_t n, size_t size)
{
    if (n == 0 || size == 0) return NULL;
    if (n > (size_t)-1 / size) return NULL;     /* overflow */
    size_t total = n * size;
    void *p = pvPortMalloc(total);
    if (p) memset(p, 0, total);
    return p;
}

void bench_mbedtls_free(void *p)
{
    if (p) vPortFree(p);
}

void mbedtls_crypto_init(void)
{
    /* The mutexes first: psa_crypto_init() creates them. It seeds PSA's random generator from the TRNG. */
    mbedtls_threading_set_alt(mtx_init, mtx_free, mtx_lock, mtx_unlock,
                              cv_ok, cv_free, cv_ok, cv_ok, cv_wait);
    psa_status_t st = psa_crypto_init();
    if (st != PSA_SUCCESS) LOG_W("[tls] psa_crypto_init failed: %d\n", (int)st);
}

void mbedtls_port_init(void)
{
#if defined(BENCHPOD_PKA)
    /* The P-256/P-384 math of every TLS handshake runs on the PKA (pka_ecc.c); a failure here makes
       those operations fail loudly, there is no software fallback. */
    if (pka_ecc_init() != 0) LOG_W("[tls] PKA init failed: TLS elliptic-curve operations will fail\n");
#endif
}

/* MBEDTLS_PLATFORM_TIME_MACRO target: monotonic uptime seconds (no RTC).  Used
   only for session bookkeeping; cert validity dates are not enforced. */
long bench_mbedtls_time(long *timer)
{
    long t = (long)(time_us_64() / 1000000ull);
    if (timer) *timer = t;
    return t;
}

/* MBEDTLS_PLATFORM_MS_TIME_ALT target: monotonic uptime milliseconds. */
mbedtls_ms_time_t mbedtls_ms_time(void)
{
    return (mbedtls_ms_time_t)(time_us_64() / 1000ull);
}

/* Entropy for the PSA core's random generator (MBEDTLS_PSA_DRIVER_GET_ENTROPY): the TRNG. On a TRNG
   failure (seed/clock error that survives rng.c's retries) report an error, so seeding and the TLS
   handshake fail instead of running on zeros. */
int mbedtls_platform_get_entropy(psa_driver_get_entropy_flags_t flags, size_t *estimate_bits,
                                 unsigned char *output, size_t output_size)
{
    if (flags != 0) return PSA_ERROR_NOT_SUPPORTED;
    *estimate_bits = 0;
    if (rng_fill(output, output_size) != 0) return PSA_ERROR_INSUFFICIENT_ENTROPY;
    *estimate_bits = 8u * output_size;
    return 0;
}
