#ifndef LAN_TLS_LOAD_H
#define LAN_TLS_LOAD_H
/*
 * lan_tls_load: what to do about the stored LAN certificate at boot (lan_tls.c). Pure logic.
 *
 * Every computer that used this pod pinned its certificate, and the record also holds the paired
 * computers. So the pod makes a new one only when there is nothing to lose: no record, or one whose
 * content is damaged. A record that is intact but cannot be used now (out of memory, or a fault in this
 * firmware) is kept and tried again. The pod has no TLS meanwhile; USB and the cloud still work, and
 * `benchpod lan-tls regenerate` replaces it on purpose.
 */
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LAN_LOAD_USED,       /* the stored certificate is in use */
    LAN_LOAD_GENERATE,   /* none, or a damaged one: make one */
    LAN_LOAD_RETRY,      /* keep what is stored and try again later */
} lan_load_t;

/* memory: the buffers to read it with were there. found: a record with a good checksum. well_formed: its
   layout is right. used: the TLS configuration was built from it. */
static inline lan_load_t lan_load_next(bool memory, bool found, bool well_formed, bool used)
{
    if (!memory) return LAN_LOAD_RETRY;           /* we do not know what is stored */
    if (!found || !well_formed) return LAN_LOAD_GENERATE;
    return used ? LAN_LOAD_USED : LAN_LOAD_RETRY;
}

/* Milliseconds before try number `tries` + 1: 5 s, doubling to 5 minutes. */
static inline uint32_t lan_load_delay_ms(uint32_t tries)
{
    uint32_t d = tries >= 6u ? 300000u : 5000u << tries;
    return d > 300000u ? 300000u : d;
}
#endif
