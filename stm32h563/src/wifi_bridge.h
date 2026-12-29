#ifndef WIFI_BRIDGE_H
#define WIFI_BRIDGE_H
/*
 * wifi_bridge — the pod's side of the Wi-Fi bridge control channel (EtherType 0x88B5).
 *
 * BenchPod v4 has no radio; a small external box bridges the pod's Ethernet port to Wi-Fi
 * (benchpod-firmware/wifi-bridge, protocol in wifi-bridge/docs/PROTOCOL.md). This module is the
 * protocol client: it tracks the bridge's HELLO, pairs with it on first contact (X25519: the key is
 * computed on both sides and never sent), signs every request (HMAC-SHA256, per-bridge-boot nonce,
 * counter), seals the Wi-Fi passphrase, retries, and polls STATUS every 10 s.
 * The frame codec and the HMAC are the bridge's own code (wifi-bridge/components/bridge_core),
 * linked into this firmware, so both ends encode the same bytes.
 *
 * Plain C with no lwIP, HAL or RTOS: the caller passes frames in (wb_rx), calls wb_poll with the
 * time, and supplies send() and the pairing-key derivation. wifi_bridge_net.c is that glue on
 * the net task. Host-tested in test/test_wifi_bridge.c against the bridge's pairing logic.
 *
 * Built only when BENCHPOD_WIFI_BRIDGE is defined (see the Makefile).
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bwp.h"
#include "bwp_crypto.h"
#include "bwp_id.h"

#define WB_HELLO_TIMEOUT_MS   6000u   /* bridge gone after three missed HELLOs */
#define WB_STATUS_EVERY_MS    10000u  /* background STATUS while paired */
#define WB_PAIR_RETRY_MS      5000u   /* auto-pair attempts at most this often */
#define WB_VERIFY_RETRY_MS    30000u  /* identity check of an already paired bridge at most this often */
#define WB_COUNTER_MAX        0x7FFFFFFFu  /* an unsigned REPLAY counter above this is not believed */
#define WB_TRIES              3       /* sends per request (each re-signed with a new counter) */
#define WB_MSG_MAX            64
#define WB_SCAN_MAX           BWP_SCAN_MAX_APS
/* Small request bodies (PAIR, SET_WIFI...) are copied into the client; larger ones (OTA_BEGIN with
   its manifest, 1 KB OTA_DATA) are borrowed from the caller (wb_request_ext), so RAM stays low. */
#define WB_REQ_MAX            128
#define WB_TRAILER_LEN        (7 + 3 + BWP_AUTH_LEN)   /* COUNTER + AUTH */
#define WB_BODY_MAX           (BWP_MAX_BODY - WB_TRAILER_LEN)

typedef struct {
    /* Send one Ethernet frame on the pod's wired port: head || body || tail, zero-padded to 60. */
    void (*send)(const uint8_t *head, size_t head_len, const uint8_t *body, size_t body_len,
                 const uint8_t *tail, size_t tail_len, void *ctx);
    /* The pod's X25519 secret for a bridge: deterministic per pod and bridge MAC, so the pairing
       key can be recomputed after a reboot without storing it. 0 = ok. */
    int (*derive_secret)(const uint8_t bridge_mac[6], uint8_t secret[32], void *ctx);
    /* Bridge identity (firmware 3.10.7+, bwp_id.h). check_cert: true when cert is a certificate
       signed by a key this firmware trusts, for identity key id_pub. random: n fresh random bytes
       (the PAIR nonce), 0 = ok. load_pin/save_pin: the last bridge whose identity was verified
       (MAC and pairing public key), kept in the pod's flash so a reboot needs no new proof; any
       of these may be NULL in tests (no certificate is then valid). */
    bool (*check_cert)(const uint8_t cert[BWP_ID_CERT_LEN], const uint8_t id_pub[BWP_ID_PUB_LEN], void *ctx);
    int (*random)(uint8_t *buf, size_t n, void *ctx);
    bool (*load_pin)(uint8_t mac[6], uint8_t pub[BWP_PUBKEY_LEN], void *ctx);
    void (*save_pin)(const uint8_t mac[6], const uint8_t pub[BWP_PUBKEY_LEN], void *ctx);
    void *ctx;
} wb_io_t;

typedef enum {
    WB_REQ_IDLE = 0,
    WB_REQ_PENDING,
    WB_REQ_DONE,     /* answered: see wb_reply_t.result */
    WB_REQ_TIMEOUT,  /* no (valid) answer after WB_TRIES sends */
} wb_req_state_t;

typedef struct {
    uint8_t result;              /* bwp_result_t */
    char message[WB_MSG_MAX];    /* MESSAGE from the bridge, or our own explanation */
    uint32_t offset;             /* OTA_DATA: next expected offset */
    bwp_ap_t aps[WB_SCAN_MAX];   /* SCAN */
    uint8_t n_aps;
} wb_reply_t;

/* What the pod knows about the bridge, for wifi_status / console / caps. */
typedef struct {
    bool present;                /* a HELLO within WB_HELLO_TIMEOUT_MS */
    uint8_t mac[6];
    char fw_version[16];
    char hw_rev[8];
    uint8_t hello_flags;         /* BWP_F_* from the HELLO that carried fw_version: a STATUS has
                                    no version, so its flags can be the next boot's (OTA relay) */
    uint8_t state;               /* bwp_state_t, from the latest HELLO or STATUS */
    uint8_t flags;               /* BWP_F_* */
    bool paired;                 /* the bridge accepts our key (a signed request succeeded) */
    const char *problem;         /* NULL, or why pairing / requests fail */
    bool have_status;            /* fields below come from a signed STATUS */
    uint8_t status_state;        /* the state that STATUS reported: rssi/channel go with it */
    char ssid[33];
    uint8_t channel;
    int8_t rssi;
    uint8_t reason;
    uint32_t uptime_s;
    uint32_t status_age_ms;
    bwp_counters_t counters;
    uint8_t reset;               /* bwp_reset_t of the bridge's current boot, 0: not reported */
    uint8_t emc;                 /* bwp_emc_t: the EMC test build's radio, 0: not an EMC build */
    uint32_t reboots;            /* boots of this bridge the pod saw (a new HELLO nonce), since it
                                    first saw it */
    uint8_t mode;                /* bwp_mode_t from the latest HELLO, 0: older firmware */
    bool genuine;                /* its identity certificate and pairing signature checked out:
                                    only then does wifi_set go to it (firmware 3.10.7+) */
} wb_info_t;

/* True when rssi and channel describe the current connection: HELLO and the unsolicited STATUS
   refresh only the state, so right after a join the last signed STATUS may still be from
   before it (rssi 0). */
static inline bool wb_rssi_known(const wb_info_t *i)
{
    return i->have_status && i->state == BWP_ST_CONNECTED && i->status_state == BWP_ST_CONNECTED;
}

typedef struct {
    wb_io_t io;
    uint8_t pod_mac[6];
    bool link_up;

    /* bridge */
    bool seen;
    uint32_t last_hello;
    uint8_t mac[6];
    uint8_t nonce[BWP_NONCE_LEN];
    bool have_nonce;
    bool nonce_known;            /* nonce holds one of this bridge's boots (kept over link drops) */
    uint8_t secret[32];          /* ours, for this bridge */
    bool have_secret;
    uint8_t bridge_pub[BWP_PUBKEY_LEN];
    uint8_t key[BWP_KEY_LEN];    /* the pairing key, from X25519(secret, bridge_pub) */
    bool have_key;
    uint32_t counter;            /* last COUNTER sent with this nonce */
    uint16_t seq;
    wb_info_t info;
    uint32_t status_at;          /* when info.have_status was refreshed */
    uint32_t next_status;
    uint32_t next_pair;          /* also the next identity check of an unverified paired bridge */

    /* identity (firmware 3.10.7+) */
    bool genuine;                /* verified for the key in use (PAIR proof, or the stored pin) */
    bool pinned;                 /* the stored pin is this bridge and key: nothing to save */
    bool have_id;
    uint8_t id_pub[BWP_ID_PUB_LEN];  /* from HELLO, for display */

    /* the one request in flight */
    wb_req_state_t req_state;
    bool req_internal;           /* our own PAIR / STATUS, not a caller's */
    uint8_t req_type;
    uint16_t req_seq;
    uint32_t req_counter;        /* counter of the latest send (to check the signed reply) */
    bool req_signed;
    uint8_t req_tlvs[WB_REQ_MAX];
    const uint8_t *req_ext;      /* borrowed body (wb_request_ext), NULL: req_tlvs */
    uint16_t req_len;
    uint32_t req_timeout;
    uint32_t req_sent;
    uint8_t req_tries;
    bool req_resynced;           /* already retried after a REPLAY resync */
    wb_reply_t reply;
} wb_t;

void wb_init(wb_t *b, const uint8_t pod_mac[6], const wb_io_t *io);
void wb_set_link(wb_t *b, bool up, uint32_t now);
/* One received frame (any EtherType; non-BWP frames are ignored). */
void wb_rx(wb_t *b, const uint8_t *frame, size_t len, uint32_t now);
/* Timeouts, retries, auto-pair and the STATUS poll. Call often (every few ms is fine). */
void wb_poll(wb_t *b, uint32_t now);

/* Start a caller's request (body = TLVs, without COUNTER/AUTH). 0: started; -1: another one is in
   flight (retry shortly); -2: no bridge present; -3: not usable (not paired, see info.problem). */
int wb_request(wb_t *b, uint8_t type, const uint8_t *tlvs, size_t len, uint32_t timeout_ms, uint32_t now);
/* The same with a body of up to WB_BODY_MAX bytes that the caller keeps unchanged until the request
   is no longer pending (retries resend it). */
int wb_request_ext(wb_t *b, uint8_t type, const uint8_t *tlvs, size_t len, uint32_t timeout_ms, uint32_t now);
/* SET_WIFI with the passphrase sealed under the pairing key (seal_nonce: 24 fresh random bytes).
   Same return values as wb_request; -4: SSID or passphrase invalid. */
int wb_request_set_wifi(wb_t *b, const char *ssid, const char *pass, const uint8_t seal_nonce[BWP_SEAL_NONCE_LEN],
                        uint32_t timeout_ms, uint32_t now);
wb_req_state_t wb_request_state(const wb_t *b);
const wb_reply_t *wb_request_reply(const wb_t *b);
/* The caller has read the reply: free the slot. */
void wb_request_release(wb_t *b);

void wb_get_info(const wb_t *b, uint32_t now, wb_info_t *out);
/* The bridge's identity key from its HELLO (false: none seen, older bridge firmware). */
bool wb_identity(const wb_t *b, uint8_t id_pub[BWP_ID_PUB_LEN]);
const char *wb_state_str(uint8_t state);
/* "power-on", "brownout", ... for wb_info_t.reset; "pod frames", "failing", ... for .emc. */
const char *wb_reset_str(uint8_t reset);
const char *wb_emc_str(uint8_t emc);
const char *wb_mode_str(uint8_t mode);   /* "pod", "generic"; NULL: not known or not decided */
const char *wb_result_str(uint8_t result);

#endif /* WIFI_BRIDGE_H */
