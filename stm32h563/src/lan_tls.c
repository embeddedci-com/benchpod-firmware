/*
 * lan_tls.c — the LAN TLS server certificate: store, generate, check, and the listener's
 * mbedTLS configuration (lan_tls.h, docs/design/lan-tls.md).
 */
#include "lan_tls.h"
#include "lan_tls_pem.h"
#include "lan_clients.h"
#include "config_store.h"
#include "device_identity.h"
#include "net_server.h"
#include "ota.h"
#include "bp_log.h"
#include "hw_worker.h"
#include "lan_cert.h"
#include "lan_key_kind.h"
#include "lan_tls_load.h"
#include "xip_image.h"
#include "xip_session.h"
#include "command_handler_internal.h"   /* bus_busy_reason */

#include "lwip/altcp_tls.h"

#include "mbedtls/pk.h"
#include "psa/crypto.h"
#include "mbedtls/sha256.h"
#include "mbedtls/x509_crt.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <string.h>

/* ---- the record ---------------------------------------------------------------------------- */

#define ORIGIN_GENERATED 1u
#define ORIGIN_USER      2u

typedef struct {
    uint8_t  origin;      /* ORIGIN_* */
    uint8_t  reserved;
    uint16_t key_len;     /* key PEM bytes, including its NUL */
    uint16_t cert_len;    /* certificate PEM bytes, including its NUL */
    uint16_t clients_len; /* version 2: the paired computers' bytes (lan_clients_pack); version 1: 0 */
} rec_hdr_t;              /* followed by the key PEM, the certificate PEM, then (version 2) the
                             paired computers */

/* Version 2 (firmware 4.0.1+) adds the paired computers (lan_clients.h). Every save writes it and
   then a version 1 copy (the same key and certificate, no computers) as the newest record, so
   firmware 4.0.0, which reads only the newest record and only version 1, keeps the pod's
   certificate after a rollback; it forgets the paired computers. Whatever older firmware saves
   goes into the older slot, which holds the version 2 record: from then on there is none, and
   this firmware starts from the version 1 record with no paired computers. */
static const ab_store_t k_store = {
    .tag = "tls",
    .slot_off = { LAN_TLS_SLOT_A_OFFSET, LAN_TLS_SLOT_B_OFFSET },
    .magic = LAN_TLS_RECORD_MAGIC,
    .version = 2,
    .max_len = LAN_TLS_RECORD_MAX,
};
static const ab_store_t k_store_v1 = {
    .tag = "tls",
    .slot_off = { LAN_TLS_SLOT_A_OFFSET, LAN_TLS_SLOT_B_OFFSET },
    .magic = LAN_TLS_RECORD_MAGIC,
    .version = 1,
    .max_len = LAN_TLS_RECORD_MAX,
};

/* ---- state (net task) ---------------------------------------------------------------------- */

#define RETIRED_MAX 3
typedef struct {
    struct altcp_tls_config *cfg;
    int refs;
} cfg_slot_t;

static cfg_slot_t        s_cur;                    /* new connections get this one */
static cfg_slot_t        s_retired[RETIRED_MAX];   /* replaced, freed when refs reach 0 */
static volatile uint32_t s_gen;

/* The paired computers (heap, from lan_tls_init). Changed on the net task only (the jobs below);
   read from any task inside a critical section. */
static lan_clients_t    *s_clients;

static lan_tls_info_t    s_info;
static volatile uint32_t s_info_seq;               /* odd while s_info is being written */

static void info_publish(const lan_tls_info_t *in)
{
    s_info_seq++;
    __asm volatile("" ::: "memory");
    s_info = *in;
    __asm volatile("" ::: "memory");
    s_info_seq++;
}

void lan_tls_get_info(lan_tls_info_t *out)
{
    for (int tries = 0; tries < 100; tries++) {
        uint32_t a = s_info_seq;
        __asm volatile("" ::: "memory");
        if (a & 1u) { vTaskDelay(1); continue; }
        *out = s_info;
        __asm volatile("" ::: "memory");
        if (s_info_seq == a) return;
    }
    memset(out, 0, sizeof(*out));
    snprintf(out->error, sizeof(out->error), "busy");
}

/* ---- helpers ------------------------------------------------------------------------------- */

static void pod_name(char out[24])
{
    char id[DEVICE_ID_SHORT_LEN + 1];
    device_identity_short_id(id);
    snprintf(out, 24, "benchpod-%s", id[0] ? id : "unknown");
}

/* The info for a parsed leaf certificate and key. */
static void info_from(lan_tls_info_t *in, const mbedtls_x509_crt *crt, const mbedtls_pk_context *key,
                      uint8_t origin)
{
    memset(in, 0, sizeof(*in));
    in->ready = true;
    snprintf(in->origin, sizeof(in->origin), "%s", origin == ORIGIN_GENERATED ? "generated" : "user");
    if (lan_key_is_ec(key))
        snprintf(in->key, sizeof(in->key), "EC P-%u", (unsigned)mbedtls_pk_get_bitlen(key));
    else
        snprintf(in->key, sizeof(in->key), "RSA %u", (unsigned)mbedtls_pk_get_bitlen(key));
    if (mbedtls_x509_dn_gets(in->subject, sizeof(in->subject), &crt->subject) < 0) in->subject[0] = '\0';
    for (const mbedtls_x509_sequence *s = &crt->subject_alt_names; s && s->buf.p && in->nsan < 3; s = s->next) {
        mbedtls_x509_subject_alternative_name san;
        if (mbedtls_x509_parse_subject_alt_name(&s->buf, &san) != 0) continue;
        if (san.type == MBEDTLS_X509_SAN_DNS_NAME) {
            size_t n = san.san.unstructured_name.len;
            if (n >= sizeof(in->san[0])) n = sizeof(in->san[0]) - 1;
            memcpy(in->san[in->nsan], san.san.unstructured_name.p, n);
            in->san[in->nsan][n] = '\0';
            in->nsan++;
        }
        mbedtls_x509_free_subject_alt_name(&san);
    }
    snprintf(in->not_after, sizeof(in->not_after), "%04d-%02d-%02d",
             crt->valid_to.year, crt->valid_to.mon, crt->valid_to.day);
    uint8_t h[32];
    mbedtls_sha256(crt->raw.p, crt->raw.len, h, 0);
    for (int i = 0; i < 32; i++) snprintf(in->sha256 + 2 * i, 3, "%02x", h[i]);
}

/* Parse key + certificate and check they belong together. NULL = fine; info filled when given. */
static const char *check_pair(const char *key, size_t key_len, const char *cert, size_t cert_len,
                              uint8_t origin, lan_tls_info_t *info)
{
    mbedtls_x509_crt crt;
    mbedtls_pk_context pk;
    mbedtls_x509_crt_init(&crt);
    mbedtls_pk_init(&pk);
    const char *why = NULL;
    if (mbedtls_x509_crt_parse(&crt, (const unsigned char *)cert, cert_len) != 0)
        why = "the certificate does not parse";
    else if (mbedtls_pk_parse_key(&pk, (const unsigned char *)key, key_len, NULL, 0) != 0)
        why = "the private key does not parse";
    else if (!lan_key_is_ec(&pk) && !lan_key_is_rsa(&pk))
        why = "the key must be EC or RSA";
    else if (mbedtls_pk_check_pair(&crt.pk, &pk) != 0)
        why = "the private key does not match the certificate";
    if (!why && info) info_from(info, &crt, &pk, origin);
    mbedtls_x509_crt_free(&crt);
    mbedtls_pk_free(&pk);
    return why;
}

/* The record goes through a heap buffer of LAN_TLS_RECORD_MAX bytes while it is built, stored or
   parsed (static RAM is short; mbedTLS copies what it keeps). */
static uint8_t *rec_alloc(void) { return pvPortMalloc(LAN_TLS_RECORD_MAX); }

static void rec_free(uint8_t *rec)
{
    if (!rec) return;
    memset(rec, 0, LAN_TLS_RECORD_MAX);   /* it held a private key */
    vPortFree(rec);
}

/* How many paired computers fit next to a key and certificate of these sizes. */
static uint8_t clients_cap(size_t key_len, size_t cert_len)
{
    size_t used = sizeof(rec_hdr_t) + key_len + cert_len + 1u;
    if (used >= LAN_TLS_RECORD_MAX) return 0;
    size_t n = (LAN_TLS_RECORD_MAX - used) / sizeof(lan_client_t);
    return (uint8_t)(n > LAN_CLIENTS_MAX ? LAN_CLIENTS_MAX : n);
}

/* A version 2 record: key, certificate and the paired computers `cl` (NULL = none). 0 when it
   does not fit. */
static size_t rec_build(uint8_t *rec, uint8_t origin, const char *key, size_t key_len,
                        const char *cert, size_t cert_len, const lan_clients_t *cl)
{
    size_t cn = lan_clients_packed_size(cl ? cl->n : 0);
    rec_hdr_t h = { .origin = origin, .key_len = (uint16_t)key_len, .cert_len = (uint16_t)cert_len,
                    .clients_len = (uint16_t)cn };
    size_t n = sizeof(h) + key_len + cert_len + cn;
    if (n > LAN_TLS_RECORD_MAX) return 0;
    memcpy(rec, &h, sizeof(h));
    memcpy(rec + sizeof(h), key, key_len);
    memcpy(rec + sizeof(h) + key_len, cert, cert_len);
    uint8_t *cp = rec + sizeof(h) + key_len + cert_len;
    if (cl) lan_clients_pack(cl, cp, cn);
    else cp[0] = 0;
    return n;
}

/* The parts of a stored record (version 1 or 2). NULL = fine. */
typedef struct {
    rec_hdr_t   h;
    const char *key;
    const char *cert;
    const uint8_t *clients;   /* NULL in a version 1 record */
} rec_view_t;

static const char *rec_parse(const uint8_t *rec, size_t n, bool v2, rec_view_t *v)
{
    if (n < sizeof(v->h)) return "the stored record is damaged";
    memcpy(&v->h, rec, sizeof(v->h));
    size_t cn = v2 ? v->h.clients_len : 0;
    if (!v2) v->h.clients_len = 0;
    if (sizeof(v->h) + (size_t)v->h.key_len + v->h.cert_len + cn != n || !v->h.key_len || !v->h.cert_len ||
        (v2 && cn < 1))
        return "the stored record is damaged";
    v->key = (const char *)rec + sizeof(v->h);
    v->cert = v->key + v->h.key_len;
    v->clients = v2 ? (const uint8_t *)v->cert + v->h.cert_len : NULL;
    if (v->key[v->h.key_len - 1] != '\0' || v->cert[v->h.cert_len - 1] != '\0') return "the stored record is damaged";
    return NULL;
}

/* Store rec (a version 2 record of n bytes): version 2, then the version 1 copy (net task). rec's
   header is changed for the copy and put back. 0 = saved. */
static int rec_save(uint8_t *rec, size_t n)
{
    if (ab_store_save(&k_store, rec, n) != 0) return -1;
    rec_hdr_t h, h1;
    memcpy(&h, rec, sizeof(h));
    h1 = h;
    h1.clients_len = 0;
    memcpy(rec, &h1, sizeof(h1));
    int rc = ab_store_save(&k_store_v1, rec, sizeof(h) + (size_t)h.key_len + h.cert_len);
    memcpy(rec, &h, sizeof(h));
    if (rc != 0) LOG_W("[tls] could not write the copy for older firmware\n");
    return 0;   /* the version 2 record is what this firmware needs */
}

/* Load the stored record into rec: version 2 when there is one, else version 1 (*v2 false). */
static int rec_load(uint8_t *rec, size_t *n, bool *v2)
{
    if (ab_store_load_var_version(&k_store, 2, rec, LAN_TLS_RECORD_MAX, n, NULL) == 0) { *v2 = true; return 0; }
    *v2 = false;
    return ab_store_load_var(&k_store_v1, rec, LAN_TLS_RECORD_MAX, n);
}

/* Replace the paired computers in RAM (net task). */
static void clients_set(const lan_clients_t *cl)
{
    taskENTER_CRITICAL();
    *s_clients = *cl;
    taskEXIT_CRITICAL();
}

/* Make cfg the listener's configuration; the old one retires. */
static void cfg_swap(struct altcp_tls_config *cfg)
{
    if (s_cur.cfg) {
        int i;
        for (i = 0; i < RETIRED_MAX; i++) if (!s_retired[i].cfg) break;
        if (i == RETIRED_MAX) {
            /* No free retire slot: four changes while old sessions linger. Keep the oldest
               (leak rather than free under a live session); this does not happen in practice. */
            log_printf("[tls] too many retired configurations, one is leaked\n");
            i = 0;
        }
        s_retired[i] = s_cur;
    }
    s_cur.cfg = cfg;
    s_cur.refs = 0;
    s_gen++;
}

static volatile bool s_gen_wanted;   /* none stored: lan_tls_poll() makes one on the hw worker */
static volatile bool s_load_retry;   /* an intact one that could not be used: tried again (lan_tls_load.h) */

/* Use a stored record (rec, n bytes): build a configuration and publish its info. */
static const char *apply_record(const uint8_t *rec, size_t n, bool v2)
{
    rec_view_t v;
    const char *bad = rec_parse(rec, n, v2, &v);
    if (bad) return bad;
    rec_hdr_t h = v.h;
    const char *key = v.key, *cert = v.cert;
    lan_clients_t *cl = pvPortMalloc(sizeof(*cl));
    if (!cl) return "out of memory";
    lan_clients_init(cl, clients_cap(h.key_len, h.cert_len));
    if (v.clients && !lan_clients_unpack(cl, v.clients, h.clients_len)) {
        vPortFree(cl);
        return "the stored record is damaged";
    }

    lan_tls_info_t in;
    const char *why = check_pair(key, h.key_len, cert, h.cert_len, h.origin, &in);
    struct altcp_tls_config *cfg = NULL;
    if (!why) {
        cfg = altcp_tls_create_config_server_privkey_cert(
            (const u8_t *)key, h.key_len, NULL, 0, (const u8_t *)cert, h.cert_len);
        if (!cfg) why = "out of memory for the TLS configuration";
    }
    if (!why) {
        cfg_swap(cfg);
        info_publish(&in);
        clients_set(cl);
        s_load_retry = false;     /* whatever is in use now is what was wanted */
        s_gen_wanted = false;
    }
    vPortFree(cl);
    return why;
}

/* A copy of the paired computers as they are now (net task: no other writer). */
static void clients_copy(lan_clients_t *out)
{
    taskENTER_CRITICAL();
    *out = *s_clients;
    taskEXIT_CRITICAL();
}

/* Generate a P-256 key and a self-signed certificate as PEM (hw worker: the writer runs in an XIP
   session, lan_cert.h). key_pem has KEY_PEM_MAX bytes, crt_pem CRT_PEM_MAX. NULL or the reason. */
enum { KEY_PEM_MAX = 300, CRT_PEM_MAX = 1200 };
static const char *generate_pem(char *key_pem, char *crt_pem, char *why, size_t why_cap)
{
    char name[24], cn[32], local[32];
    pod_name(name);
    snprintf(cn, sizeof(cn), "CN=%s", name);
    snprintf(local, sizeof(local), "%s.local", name);
    TickType_t t0 = xTaskGetTickCount();
    uint8_t serial[8];
    const char *ret = NULL;
    if (psa_generate_random(serial, sizeof(serial)) != PSA_SUCCESS) ret = "the random generator failed";
    if (!ret) {
        serial[0] = (uint8_t)((serial[0] & 0x7Fu) | 0x40u);   /* positive, full length */
        lan_cert_args_t a = { cn, name, local, serial, sizeof(serial),
                              key_pem, KEY_PEM_MAX, crt_pem, CRT_PEM_MAX };
        if (lan_cert_make(&a, why, why_cap) != 0) ret = why;
    }
    if (!ret)
        log_printf("[tls] generated an EC P-256 key and a certificate for %s in %lu ms\n", name,
                   (unsigned long)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS));
    return ret;
}

static void publish_error(const char *why)
{
    lan_tls_info_t in;
    memset(&in, 0, sizeof(in));
    snprintf(in.error, sizeof(in.error), "%s", why);
    info_publish(&in);
}

/* Store and use a generated key and certificate, keeping the paired computers (net task). */
static const char *apply_generated(const char *key_pem, const char *crt_pem)
{
    if (!s_clients) return "out of memory";
    uint8_t *rec = rec_alloc();
    if (!rec) return "out of memory";
    const char *why = NULL;
    size_t n = rec_build(rec, ORIGIN_GENERATED, key_pem, strlen(key_pem) + 1, crt_pem, strlen(crt_pem) + 1,
                         s_clients);
    if (!n) why = "could not build the certificate record";
    else if (rec_save(rec, n) != 0) why = "could not save the certificate";
    else why = apply_record(rec, n, true);
    rec_free(rec);
    return why;
}

/* None stored at boot (or a damaged one): lan_tls_poll() makes one on the hw worker. */
static uint32_t s_gen_retry_at;
static bool s_gen_failed_logged;

static uint32_t s_load_at, s_load_tries;

/* ---- the writer, from the W25Q (lan_cert.h) ---- */

int lan_cert_make(lan_cert_args_t *a, char *why, size_t why_cap)
{
#if defined(BENCHPOD_EMI_TEST)
    int rc = lan_cert_write(a);   /* the EMC test build links it into internal flash */
#else
    if (!hw_worker_is_current()) { snprintf(why, why_cap, "internal error: certificate off the hw worker"); return -1; }
    const char *busy = bus_busy_reason();
    if (busy) { snprintf(why, why_cap, "%s", busy); return -1; }
    xip_err_t xe = xip_image_check_slot(XIP_IMG_MAINT);
    if (xe == XIP_OK) xe = xip_session_begin(XIP_IMG_MAINT);
    if (xe != XIP_OK) {
        if (xe == XIP_ERR_SLOT || xe == XIP_ERR_NO_IMAGE)
            snprintf(why, why_cap, "making a certificate needs the xip blob, which is missing or from another "
                     "build: install the blobs (benchpod install-blobs)");
        else snprintf(why, why_cap, "%s", xip_img_err_text(XIP_IMG_MAINT, xe));
        return -1;
    }
    int rc = xip_session_call_ctx(XIP_MAINT_CERT, a);
    xip_session_end();
#endif
    if (rc != 0) snprintf(why, why_cap, "could not generate a key and certificate (-0x%04x)", (unsigned)-rc);
    return rc;
}

/* ---- public -------------------------------------------------------------------------------- */

/* The stored record into use (net task). *why: the reason when it is not. */
static lan_load_t load_stored(const char **why)
{
    *why = "out of memory";
    if (!s_clients) {
        s_clients = pvPortMalloc(sizeof(*s_clients));
        if (!s_clients) return lan_load_next(false, false, false, false);
        lan_clients_init(s_clients, LAN_CLIENTS_MAX);
    }
    uint8_t *rec = rec_alloc();
    if (!rec) return lan_load_next(false, false, false, false);
    size_t n = 0;
    bool v2 = false;
    /* Version 1 alone: from firmware 4.0.0 or older, no paired computers yet. The next save writes
       version 2. */
    bool found = rec_load(rec, &n, &v2) == 0, formed = false;
    rec_view_t v;
    if (!found) *why = "none stored";
    else if ((*why = rec_parse(rec, n, v2, &v)) == NULL) {
        formed = true;
        /* The paired computers first: a certificate made on purpose while this one cannot be used keeps them. */
        lan_clients_t *cl = pvPortMalloc(sizeof(*cl));
        if (!cl) *why = "out of memory";
        else {
            lan_clients_init(cl, clients_cap(v.h.key_len, v.h.cert_len));
            if (v.clients && lan_clients_unpack(cl, v.clients, v.h.clients_len)) clients_set(cl);
            vPortFree(cl);
            *why = apply_record(rec, n, v2);
        }
    }
    rec_free(rec);
    return lan_load_next(true, found, formed, *why == NULL);
}

static void log_in_use(void)
{
    lan_tls_info_t in;
    lan_tls_get_info(&in);
    log_printf("[tls] port %d: %s %s, %s, sha256 %.16s...\n", LAN_TLS_PORT, in.origin, in.key, in.subject, in.sha256);
}

/* Act on a load (net task). */
static void load_result(lan_load_t r, const char *why)
{
    if (r == LAN_LOAD_USED) { s_load_retry = false; log_in_use(); return; }
    if (r == LAN_LOAD_GENERATE) {
        /* The writer runs from the W25Q, so the hw worker makes it once the bus is up (lan_tls_poll). */
        log_printf("[tls] no certificate (%s): generating one\n", why);
        publish_error("generating a certificate");
        s_load_retry = false;
        s_gen_wanted = true;
        return;
    }
    uint32_t wait = lan_load_delay_ms(s_load_tries++);
    s_load_at = (xTaskGetTickCount() * portTICK_PERIOD_MS + wait) | 1u;
    log_printf("[tls] the stored certificate cannot be used now (%s): kept, next try in %lu s\n", why, (unsigned long)(wait / 1000u));
    char msg[sizeof(((lan_tls_info_t *)0)->error)];
    snprintf(msg, sizeof(msg), "kept the stored one, retrying: %s", why);
    publish_error(msg);
    s_load_retry = true;
}

void lan_tls_init(void)
{
    const char *why = NULL;
    lan_load_t r = load_stored(&why);
    load_result(r, why);
}

struct altcp_tls_config *lan_tls_config(void) { return s_cur.cfg; }
uint32_t lan_tls_generation(void) { return s_gen; }

void lan_tls_ref(struct altcp_tls_config *cfg)
{
    if (cfg && cfg == s_cur.cfg) { s_cur.refs++; return; }
    for (int i = 0; i < RETIRED_MAX; i++) if (cfg && s_retired[i].cfg == cfg) { s_retired[i].refs++; return; }
}

void lan_tls_unref(struct altcp_tls_config *cfg)
{
    if (cfg && cfg == s_cur.cfg) { if (s_cur.refs > 0) s_cur.refs--; return; }
    for (int i = 0; i < RETIRED_MAX; i++)
        if (cfg && s_retired[i].cfg == cfg) { if (s_retired[i].refs > 0) s_retired[i].refs--; return; }
}

/* Not from the connection callbacks: lwIP frees the TLS state (which still points at its
   configuration) right after the error callback returns. net_poll calls this. */
void lan_tls_collect(void)
{
    for (int i = 0; i < RETIRED_MAX; i++) {
        if (s_retired[i].cfg && s_retired[i].refs == 0) {
            altcp_tls_free_config(s_retired[i].cfg);
            s_retired[i].cfg = NULL;
        }
    }
}

/* net_call_sync glue */
typedef struct {
    const uint8_t *pem;
    size_t len;
    bool store;
    const char *why;
} job_t;

#define KEY_BUF_MAX 3300u   /* an RSA 4096 key PEM is ~3.2 KB */

static void install_job(void *arg)
{
    job_t *j = arg;
    size_t kl = 0, cl = 0;
    if (!s_clients) { j->why = "out of memory"; return; }
    /* key | certificates | record, one allocation */
    uint8_t *mem = pvPortMalloc(KEY_BUF_MAX + LAN_TLS_UPLOAD_MAX + LAN_TLS_RECORD_MAX);
    if (!mem) { j->why = "out of memory"; return; }
    char *key = (char *)mem, *crt = key + KEY_BUF_MAX;
    uint8_t *rec = mem + KEY_BUF_MAX + LAN_TLS_UPLOAD_MAX;
    j->why = lan_tls_pem_split((const char *)j->pem, j->len, key, KEY_BUF_MAX, &kl, crt, LAN_TLS_UPLOAD_MAX, &cl);
    if (!j->why) j->why = check_pair(key, kl, crt, cl, ORIGIN_USER, NULL);
    if (!j->why && j->store) {
        size_t n = 0;
        if (s_clients->n > clients_cap(kl, cl))
            j->why = "the certificate leaves too little room for the paired computers: remove some first";
        else if (!(n = rec_build(rec, ORIGIN_USER, key, kl, crt, cl, s_clients)))
            j->why = "the key and certificates are too large";
        if (!j->why && rec_save(rec, n) != 0) j->why = "could not save the certificate";
        else if (!j->why) j->why = apply_record(rec, n, true);
        if (!j->why) log_printf("[tls] installed a user certificate\n");
    }
    memset(mem, 0, KEY_BUF_MAX + LAN_TLS_UPLOAD_MAX + LAN_TLS_RECORD_MAX);
    vPortFree(mem);
}

static void apply_job(void *arg)
{
    job_t *j = arg;
    j->why = apply_generated((const char *)j->pem, (const char *)j->pem + KEY_PEM_MAX);
}

static const char *run(void (*fn)(void *), job_t *j)
{
    if (!net_call_sync(fn, j, 15000)) return "the network task did not answer";
    return j->why;
}

static char s_regen_why[96];

const char *lan_tls_regenerate(void)
{
    if (!hw_worker_is_current()) return "internal error: lan_tls_regenerate off the hw worker";
    char *pem = pvPortMalloc(KEY_PEM_MAX + CRT_PEM_MAX);
    if (!pem) return "out of memory";
    memset(pem, 0, KEY_PEM_MAX + CRT_PEM_MAX);
    const char *why = generate_pem(pem, pem + KEY_PEM_MAX, s_regen_why, sizeof(s_regen_why));
    if (!why) {
        job_t j = { .pem = (const uint8_t *)pem };
        why = run(apply_job, &j);
    }
    memset(pem, 0, KEY_PEM_MAX + CRT_PEM_MAX);
    vPortFree(pem);
    if (!why) s_gen_wanted = false;
    return why;
}

static void load_job(void *arg)
{
    (void)arg;
    if (!s_load_retry) return;      /* replaced on purpose meanwhile */
    const char *why = NULL;
    lan_load_t r = load_stored(&why);
    load_result(r, why);
}

void lan_tls_poll(void)
{
    if (s_load_retry) {
        if ((int32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS - s_load_at) >= 0) (void)net_call_sync(load_job, NULL, 15000);
        return;
    }
    if (!s_gen_wanted) return;
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if (s_gen_retry_at && (int32_t)(now - s_gen_retry_at) < 0) return;
    const char *why = lan_tls_regenerate();
    if (!why) {
        log_in_use();
        return;
    }
    /* A busy bus clears soon; a missing xip blob only when the blobs are installed. */
    s_gen_retry_at = (now + 5000u) | 1u;
    if (!s_gen_failed_logged) { log_printf("[tls] no certificate yet: %s (retrying)\n", why); s_gen_failed_logged = true; }
    publish_error(why);
}

const char *lan_tls_install(const uint8_t *pem, size_t len)
{
    if (len > LAN_TLS_UPLOAD_MAX) return "the upload is too large";
    job_t j = { .pem = pem, .len = len, .store = true };
    return run(install_job, &j);
}

const char *lan_tls_check(const uint8_t *pem, size_t len)
{
    if (len > LAN_TLS_UPLOAD_MAX) return "the upload is too large";
    job_t j = { .pem = pem, .len = len, .store = false };
    return run(install_job, &j);
}

/* ---- the upload path (ota.h, worker task) -------------------------------------------------- */

/* The staged bundle into a heap buffer (NULL with why filled on failure). */
static uint8_t *read_staged(uint32_t size, char *why, size_t cap)
{
    if (size == 0 || size > LAN_TLS_UPLOAD_MAX) { snprintf(why, cap, "lan_tls: upload larger than %u bytes", (unsigned)LAN_TLS_UPLOAD_MAX); return NULL; }
    uint8_t *buf = pvPortMalloc(size);
    if (!buf) { snprintf(why, cap, "lan_tls: out of memory"); return NULL; }
    if (ota_read_staged(0, buf, size) != 0) {
        vPortFree(buf);
        snprintf(why, cap, "lan_tls: psram read failed");
        return NULL;
    }
    return buf;
}

static void drop_staged(uint8_t *buf, uint32_t size)
{
    memset(buf, 0, size);   /* it held a private key */
    vPortFree(buf);
}

int lan_tls_validate_staged(uint32_t size, char *why, size_t cap)
{
    uint8_t *buf = read_staged(size, why, cap);
    if (!buf) return -1;
    const char *bad = lan_tls_check(buf, size);
    drop_staged(buf, size);
    if (bad) { snprintf(why, cap, "lan_tls: %s", bad); return -1; }
    return 0;
}

int ota_install_staged_config(ota_target_t t, uint32_t size, char *why, size_t cap)
{
    if (t != OTA_TARGET_TLS) { snprintf(why, cap, "not supported"); return -1; }
    uint8_t *buf = read_staged(size, why, cap);
    if (!buf) return -1;
    const char *bad = lan_tls_install(buf, size);
    drop_staged(buf, size);
    if (bad) { snprintf(why, cap, "lan_tls: %s", bad); return -1; }
    return 0;
}

/* ---- paired computers (lan_clients.h) ------------------------------------------------------ */

bool lan_tls_client_known(const uint8_t fp[LAN_CLIENT_FP_LEN])
{
    if (!s_clients) return false;
    taskENTER_CRITICAL();
    bool known = lan_clients_find(s_clients, fp) >= 0;
    taskEXIT_CRITICAL();
    return known;
}

void lan_tls_clients_get(lan_clients_t *out)
{
    if (!s_clients) { lan_clients_init(out, 0); return; }
    taskENTER_CRITICAL();
    *out = *s_clients;
    taskEXIT_CRITICAL();
}

typedef enum { CJ_ADD, CJ_REMOVE, CJ_CLEAR } cj_op_t;
typedef struct {
    cj_op_t     op;
    uint8_t     fp[LAN_CLIENT_FP_LEN];
    const char *text;      /* CJ_ADD: the name; CJ_REMOVE: the name or fingerprint prefix */
    int         result;    /* lan_clients_add_t, or how many were removed (-2: ambiguous) */
    const char *why;
} cjob_t;

/* Change the list and store it with the certificate (net task). */
static void clients_job(void *arg)
{
    cjob_t *j = arg;
    uint8_t *rec = rec_alloc();
    lan_clients_t *cl = pvPortMalloc(sizeof(*cl));
    size_t n = 0;
    bool v2 = true;
    rec_view_t v;
    if (!rec || !cl) { j->why = "out of memory"; goto out; }
    if (rec_load(rec, &n, &v2) != 0) { j->why = "the pod has no TLS certificate"; goto out; }
    if ((j->why = rec_parse(rec, n, v2, &v)) != NULL) goto out;
    clients_copy(cl);
    cl->cap = clients_cap(v.h.key_len, v.h.cert_len);
    bool changed = false;
    if (j->op == CJ_ADD) {
        j->result = lan_clients_add(cl, j->fp, j->text);
        changed = j->result == LAN_CLIENTS_ADDED || j->result == LAN_CLIENTS_RENAMED;
    } else if (j->op == CJ_REMOVE) {
        j->result = lan_clients_remove(cl, j->text);
        changed = j->result > 0;
    } else {
        changed = cl->n > 0;
        lan_clients_clear(cl);
    }
    if (!changed) goto out;
    {
        /* rec_build writes into a second buffer: the key and certificate are read from rec. */
        uint8_t *out_rec = rec_alloc();
        if (!out_rec) { j->why = "out of memory"; goto out; }
        size_t m = rec_build(out_rec, v.h.origin, v.key, v.h.key_len, v.cert, v.h.cert_len, cl);
        if (!m) j->why = "the paired computers do not fit";
        else if (rec_save(out_rec, m) != 0) j->why = "could not save the paired computers";
        else clients_set(cl);   /* the certificate is the same: the listener keeps its configuration */
        rec_free(out_rec);
        if (!j->why)
            log_printf("[tls] paired computers: %u (%s)\n", (unsigned)cl->n,
                       j->op == CJ_ADD ? "added" : j->op == CJ_REMOVE ? "removed" : "cleared");
    }
out:
    if (cl) { memset(cl, 0, sizeof(*cl)); vPortFree(cl); }
    rec_free(rec);
}

static const char *clients_run(cjob_t *j)
{
    if (!s_clients) return "the pod has no TLS certificate";
    if (!net_call_sync(clients_job, j, 15000)) return "the network task did not answer";
    return j->why;
}

const char *lan_tls_clients_add(const uint8_t fp[LAN_CLIENT_FP_LEN], const char *name, lan_clients_add_t *res)
{
    cjob_t j = { .op = CJ_ADD, .text = name };
    memcpy(j.fp, fp, LAN_CLIENT_FP_LEN);
    const char *why = clients_run(&j);
    if (res) *res = (lan_clients_add_t)j.result;
    return why;
}

const char *lan_tls_clients_remove(const char *what, int *removed)
{
    cjob_t j = { .op = CJ_REMOVE, .text = what };
    const char *why = clients_run(&j);
    if (removed) *removed = j.result;
    return why;
}

const char *lan_tls_clients_clear(void)
{
    cjob_t j = { .op = CJ_CLEAR };
    return clients_run(&j);
}
