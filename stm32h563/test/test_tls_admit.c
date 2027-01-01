/* Host unit test for the LAN TLS admission check (tls_admit.h): free total and largest block. */
#include "tls_admit.h"

#include <stdio.h>

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

int main(void)
{
    /* Plenty of both: admitted. */
    CHECK(tls_admit_ok(120u * 1024u, 60u * 1024u));
    /* Total above the floor but split into small blocks: refused (the cloud link needs 16 KB). */
    CHECK(!tls_admit_ok(80u * 1024u, 12u * 1024u));
    CHECK(!tls_admit_ok(80u * 1024u, TLS_ADMIT_BLOCK_FLOOR - 1u));
    /* Big block but little total: refused (the old check). */
    CHECK(!tls_admit_ok(TLS_ADMIT_FREE_FLOOR - 1u, 40u * 1024u));
    /* Exactly at both floors: admitted. */
    CHECK(tls_admit_ok(TLS_ADMIT_FREE_FLOOR, TLS_ADMIT_BLOCK_FLOOR));
    /* Before the session exists the free total must also cover the session itself. */
    CHECK(tls_admit_pre_ok(TLS_ADMIT_FREE_FLOOR + TLS_ADMIT_SESSION_BYTES, TLS_ADMIT_BLOCK_FLOOR, false));
    CHECK(!tls_admit_pre_ok(TLS_ADMIT_FREE_FLOOR + TLS_ADMIT_SESSION_BYTES - 1u, 60u * 1024u, false));
    CHECK(!tls_admit_pre_ok(200u * 1024u, TLS_ADMIT_BLOCK_FLOOR - 1u, false));
    CHECK(!tls_admit_pre_ok(TLS_ADMIT_FREE_FLOOR, 60u * 1024u, false));
    /* A post-quantum handshake needs more. */
    CHECK(tls_admit_pre_ok(TLS_ADMIT_FREE_FLOOR + TLS_ADMIT_SESSION_BYTES_HYBRID, TLS_ADMIT_BLOCK_FLOOR, true));
    CHECK(!tls_admit_pre_ok(TLS_ADMIT_FREE_FLOOR + TLS_ADMIT_SESSION_BYTES, 60u * 1024u, true));
    printf(fails ? "test_tls_admit: %d FAILED\n" : "test_tls_admit: all passed\n", fails);
    return fails ? 1 : 0;
}
