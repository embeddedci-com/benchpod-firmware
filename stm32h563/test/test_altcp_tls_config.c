/* test_altcp_tls_config.c: making a TLS server configuration (src/altcp_tls_bp) when memory runs out. Every
 * allocation fails in turn; each time the configuration must be refused and everything given back: the
 * certificate, the PSA keys of the tickets, the private key. Then it must work again. */
#include "lwip/altcp_tls.h"
#include "altcp_tls_bp.h"
#include "altcp_tls_mbedtls_structs.h"
#include "lwip/altcp.h"
#include "lwip/priv/altcp_priv.h"
#include "mbedtls/ssl.h"
#include "../src/lan_cert.h"
#include "psa/crypto.h"
#include "mbedtls/platform_time.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static long live, count, fail_at;      /* fail_at: this allocation fails (0: none) */
void *bench_mbedtls_calloc(size_t n, size_t s) { if (++count == fail_at) return NULL; void *p = calloc(n, s); if (p) live++; return p; }
void bench_mbedtls_free(void *p) { if (p) live--; free(p); }
long bench_mbedtls_time(long *t) { long v = (long)time(NULL); if (t) *t = v; return v; }
mbedtls_ms_time_t mbedtls_ms_time(void) { return (mbedtls_ms_time_t)time(NULL) * 1000; }
void log_printf(const char *f, ...) { (void)f; }

static int failures;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); puts(""); failures++; } } while (0)

static char key[300], crt[1200];
static struct altcp_tls_config *make(void)
{
    return altcp_tls_create_config_server_privkey_cert((const u8_t *)key, strlen(key) + 1, NULL, 0, (const u8_t *)crt, strlen(crt) + 1);
}

int main(void)
{
    static const uint8_t serial[8] = { 0x41, 1, 2, 3, 4, 5, 6, 7 };
    lan_cert_args_t a = { "CN=t", "t", "t.local", serial, sizeof serial, key, sizeof key, crt, sizeof crt };
    if (psa_crypto_init() != PSA_SUCCESS || lan_cert_write(&a) != 0) { puts("setup"); return 1; }

    /* A key held all along keeps the key store's first slice allocated, so the counts compare. */
    psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT; mbedtls_svc_key_id_t held;
    psa_set_key_type(&at, PSA_KEY_TYPE_AES); psa_set_key_bits(&at, 256); psa_set_key_algorithm(&at, PSA_ALG_GCM);
    psa_set_key_usage_flags(&at, PSA_KEY_USAGE_ENCRYPT);
    if (psa_generate_key(&at, &held) != PSA_SUCCESS) { puts("key"); return 1; }

    struct altcp_tls_config *c = make();
    CHECK(c != NULL, "a configuration with enough memory");
    if (c) altcp_tls_free_config(c);
    long base = live;
    count = 0; c = make(); long total = count; altcp_tls_free_config(c);
    CHECK(live == base, "made and freed: %ld blocks left", live - base);

    /* The post-quantum switch: off unless asked for, then first in the list. The configuration starts the struct. */
    const uint16_t hy = MBEDTLS_SSL_IANA_TLS_GROUP_X25519MLKEM768, p256 = MBEDTLS_SSL_IANA_TLS_GROUP_SECP256R1;
    for (int on = 0; on < 3; on++) {
        if (on) altcp_tls_bp_set_hybrid(on == 1);
        c = make();
        const uint16_t *g = ((const mbedtls_ssl_config *)(const void *)c)->group_list;
        int has = 0; for (int i = 0; g[i]; i++) has |= g[i] == hy;
        CHECK(has == (on == 1) && g[has] == p256, "step %d: hybrid %d, first group %04x", on, has, g[0]);
        altcp_tls_free_config(c);
    }

    /* Mbed TLS: a configuration must not change while a connection uses it. So the switch gives a new connection
       its own list and leaves the shared configuration and the connections already open alone. */
    c = make();
    const mbedtls_ssl_config shared = *(const mbedtls_ssl_config *)(const void *)c;
    struct altcp_pcb inner[3], *conn[3]; const uint16_t *list[3];
    memset(inner, 0, sizeof inner);
    for (int i = 0; i < 3; i++) {
        altcp_tls_bp_set_hybrid(i == 1);
        conn[i] = altcp_tls_wrap(c, &inner[i]);
        CHECK(conn[i] != NULL, "connection %d", i);
        if (!conn[i]) return 1;
        list[i] = ((altcp_mbedtls_state_t *)conn[i]->state)->ssl_context.conf->group_list;
        for (int k = 0; k <= i; k++) {
            const uint16_t *g = ((altcp_mbedtls_state_t *)conn[k]->state)->ssl_context.conf->group_list;
            CHECK(g == list[k] && g[0] == (k == 1 ? hy : p256), "connection %d after %d: first group %04x", k, i, g[0]);
        }
        CHECK(!memcmp(&shared, c, sizeof shared), "connection %d changed the shared configuration", i);
    }
    for (int i = 0; i < 3; i++) { conn[i]->fns->dealloc(conn[i]); altcp_free(conn[i]); }
    altcp_tls_bp_set_hybrid(false);
    altcp_tls_free_config(c);
    CHECK(live == base, "three connections made and freed: %ld blocks left", live - base);

    int refused = 0;
    for (long i = 1; i <= total; i++) {
        count = 0; fail_at = i;
        c = make();
        fail_at = 0;
        if (c) altcp_tls_free_config(c); else refused++;
        CHECK(live == base, "allocation %ld of %ld failed: %ld blocks leaked", i, total, live - base);
        base = live;     /* report each leak once */
    }
    CHECK(refused > 5, "most failures refuse the configuration (%d of %ld)", refused, total);
    c = make();
    CHECK(c != NULL, "works again afterwards");
    if (c) altcp_tls_free_config(c);
    printf("test_altcp_tls_config: %s (%ld allocations, %d refused)\n", failures ? "FAILED" : "PASS", total, refused);
    return failures != 0;
}
