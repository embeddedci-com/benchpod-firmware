#ifndef TLS_ADMIT_H
#define TLS_ADMIT_H
/*
 * tls_admit — may a new LAN TLS client stay (docs/design/memory-budget.md)?
 *
 * Total free heap is not enough: heap_4 can hold 60 KB in blocks of 8 KB, and the cloud link's
 * reconnect needs one 16 KB block for its TLS record buffer. A client is admitted only while
 * both the free total and the largest free block stay above their floors. Pure logic;
 * net_server.c passes the heap_4 numbers (vPortGetHeapStats).
 */
#include <stdbool.h>
#include <stddef.h>

#define TLS_ADMIT_FREE_FLOOR   (48u * 1024u + 2u * 1024u)   /* cloud reconnect room + a handshake */
#define TLS_ADMIT_BLOCK_FLOOR  (18u * 1024u)                /* one 16 KB record buffer + its header, with slack */

static inline bool tls_admit_ok(size_t free_total, size_t largest_block)
{
    return free_total >= TLS_ADMIT_FREE_FLOOR && largest_block >= TLS_ADMIT_BLOCK_FLOOR;
}

/* The most heap one LAN TLS session takes: its handshake. Measured on a v4 pod with Mbed TLS 4.3.0 and
   X25519MLKEM768, 2027-01-01: 37,440 B at the peak of the handshake, 21,448 B while open, all freed on
   close. (P-256 there: 28,232 B at the peak; firmware 4.2.9: 27,456 B and 22,592 B.) Plus 2 KB: the ML-KEM buffers have since been
   aligned to 32 bytes, and a longer certificate takes more. */
#define TLS_ADMIT_SESSION_BYTES  39500u

/* The same check before the session is allocated: the free total must cover the session as well
   as the floor. The block floor stays as it is (the allocator may split a bigger block, so it can
   only be checked exactly after); srv_accept runs tls_admit_ok once the session exists. */
static inline bool tls_admit_pre_ok(size_t free_total, size_t largest_block)
{
    return free_total >= TLS_ADMIT_FREE_FLOOR + TLS_ADMIT_SESSION_BYTES &&
           largest_block >= TLS_ADMIT_BLOCK_FLOOR;
}

#endif /* TLS_ADMIT_H */
