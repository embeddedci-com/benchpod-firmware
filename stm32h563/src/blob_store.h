/*
 * blob_store.h — the ESP32-C3 image and the iCE40 gateware images, kept in slots of the W25Q
 * (the iCE40 config flash) instead of in the STM32's internal flash.
 *
 * W25Q layout (8 MB W25Q64; a 16 MB W25Q128 has the same layout plus free space):
 *
 *   0x000000  the gateware the iCE40 boots from (ice40_flash.c rewrites it)
 *   0x0FF000  the identity of that image: the slot it was copied from, its sha256 and length
 *             (gw_ident_t in boot_policy.h, GW_IDENT_OFF in ice40_flash.h)
 *   0x100000  slot GW0: gateware image 0 (closed loop)     256 KB
 *   0x140000  slot GW1: gateware image 1 (deep replay)     256 KB
 *   0x180000  slot CA: the company CA for the cloud link (PEM, cloud_extras.h)      64 KB
 *   0x190000  slot PROXY: the HTTP proxy for the cloud link (cloud_extras.h)        8 KB
 *   0x192000  free
 *   0x1A0000  slot GW2: gateware image 2 (sensor emulation, gateware v54+)  256 KB
 *   0x1E0000  slots WIRING-A and WIRING-B: the pod's wiring profiles, two copies so a power
 *             loss during a save keeps the previous ones (wiring_store.h)        2 x 32 KB
 *   0x1F0000  free
 *   0x200000  slot ESP, retired: older firmware kept a copy of the ESP32-C3 image here (4 MB). The
 *             C3's image now goes straight into the C3; `esp` in blob_status describes what the C3
 *             runs (c3_image.h). The old image is read-only
 *             for migration. The C3 record sector at 0x5FF000 remains writable by c3_image.
 *   0x200000  slot XIP, inside the old ESP slot: code that runs straight from the W25Q
 *             (xip_image.h), 256 KB. On every board that can run W25Q code
 *             (blob_store_set_xip_listed), with or without a C3.
 *   0x240000  slot XIP_PROG, the second code image (the pin programmers of prog_flash, the sensor definition
 *             compiler), 256 KB,
 *             listed with the XIP slot.
 *   0x400000  XIP and XIP_PROG rollback copies for FW (two 256 KB slots)
 *   0x480000  XIP and XIP_PROG rollback copies for FW_B (two 256 KB slots)
 *   0x500000  slot XIP_SEQ, the third code image (the timed-sequence compiler), 256 KB, listed with
 *             the XIP slot; its copies for the firmware slots at 0x540000 and 0x580000.
 *   0x280000  the EMI test build's run log (emi_log.h), 440 KB up to 0x2EE000, in the free space
 *             before slot FW_B. Not a blob slot: only `make EMI_TEST=1` builds write it, and
 *             test_blob_store.c checks that no slot overlaps it.
 *   0x300000  slot FW_B: the second firmware slot, 1 MB, inside the retired esp slot.
 *   0x600000  slot FW: firmware slot, 1 MB. An update goes into the slot that does not hold the
 *             confirmed firmware, with its signed manifest in the header sector; the loader
 *             installs it from there (docs/design/ota-fallback.md). Not release blobs:
 *             listings (blob_status, the console, the manifest) stop at BLOB_COUNT. Only on a
 *             W25Q of at least 7 MB.
 *   0x700000  slot BRIDGE: the Wi-Fi bridge's firmware, 1 MB, with the pod's signed manifest kept
 *             in its header sector (BLOB_EXTRA_OFF): wifi_bridge_ota.c relays both to the bridge.
 *             A release blob, listed (blob_status, the console) in builds with
 *             BENCHPOD_WIFI_BRIDGE: every pod keeps it ready in case a bridge is plugged in.
 *
 * A slot is a 4 KB header sector followed by the data. A write erases the slot (header first,
 * so it reads as empty from that moment), programs and read-back-hashes the data, then programs
 * the header and, last, a commit word. Power lost anywhere before the commit word leaves an
 * empty slot, never a half-written one that looks valid.
 *
 * Headers are read once at boot (blob_store_init) and cached, so asking what a slot holds never
 * touches the shared bus. Everything that reads or writes slot data needs the bus held
 * (w25q_open), on the hw worker task.
 */
#ifndef BLOB_STORE_H
#define BLOB_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef enum {
    BLOB_GW0 = 0,     /* gateware image 0: closed loop */
    BLOB_GW1 = 1,     /* gateware image 1: deep replay */
    BLOB_ESP = 2,     /* ESP32-C3 esp-hosted slave image */
    BLOB_COUNT,       /* the release blobs above; listings and the manifest stop here */
    BLOB_FW = BLOB_COUNT,   /* internal: STM32 firmware copy written at OTA commit */
    BLOB_CA,                /* internal: the company CA for the cloud link (cloud_extras.h) */
    BLOB_PROXY,             /* internal: the HTTP proxy for the cloud link (cloud_extras.h) */
    BLOB_BRIDGE,            /* the Wi-Fi bridge's firmware: a release blob in BENCHPOD_WIFI_BRIDGE
                               builds (blob_listed), after the internal slots so their ids, stored in
                               the W25Q headers, do not move */
    BLOB_GW2,               /* gateware image 2: sensor emulation (v54+). A release blob like gw0/gw1,
                               listed by blob_listed, but numbered after the internal slots for the
                               same reason as BLOB_BRIDGE */
    BLOB_WIRING_A,          /* internal: the wiring profiles, copy A (wiring_store.h) */
    BLOB_WIRING_B,          /* internal: the wiring profiles, copy B (wiring_store.h) */
    BLOB_XIP,               /* code that runs from the W25Q (xip_image.h): a release blob on boards
                               that list it (blob_store_set_xip_listed), at the start of the old ESP
                               slot */
    BLOB_XIP_PROG,          /* the second W25Q image: the prog_flash pin programmers and the sensor_define compiler. Listed like
                               BLOB_XIP, at W25Q 0x240000, the next 256 KB of the old ESP slot */
    BLOB_FW_B,              /* internal: the second firmware slot (W25Q 0x300000, 1 MB), see BLOB_FW and
                               docs/design/ota-fallback.md: an update goes into whichever of the two
                               does not hold the confirmed firmware */
    BLOB_XIP_K0,            /* internal: the xip and xip_prog images that go with firmware slot fw */
    BLOB_XIP_PROG_K0,       /*   (W25Q 0x400000 / 0x440000), and with fw-b (0x480000 / 0x4C0000), */
    BLOB_XIP_K1,            /*   so a rollback gets its own W25Q code back (xip_keep.h). Inside the */
    BLOB_XIP_PROG_K1,       /*   retired esp slot. */
    BLOB_XIP_SEQ,           /* the third W25Q image: the timed-sequence compiler. Listed like BLOB_XIP, at W25Q 0x500000 */
    BLOB_XIP_SEQ_K0,        /* internal: its copies with firmware slot fw (0x540000) and fw-b (0x580000) */
    BLOB_XIP_SEQ_K1,
    BLOB_SLOT_COUNT
} blob_id_t;

#define BLOB_HDR_SIZE      0x1000u
#define BLOB_HDR_MAGIC     0x4C425042u   /* "BPBL" */
#define BLOB_HDR_VERSION   1u
#define BLOB_COMMIT_OFF    0x80u         /* commit word, inside the header sector */
#define BLOB_COMMIT_MAGIC  0x544D4F43u   /* "COMT" */
#define BLOB_EXTRA_OFF     0x100u        /* optional extra bytes in the header sector (a manifest) */
#define BLOB_EXTRA_MAX     0xD00u        /* a format 2 manifest is 3,100 bytes (fw_sign.h) */

typedef struct {
    uint32_t magic;          /* BLOB_HDR_MAGIC */
    uint16_t hdr_version;    /* BLOB_HDR_VERSION */
    uint16_t id;             /* blob_id_t */
    uint32_t len;            /* data bytes */
    uint32_t version;        /* gateware version for GW slots, 0 when not known */
    uint8_t  sha256[32];     /* of the data */
    uint32_t reserved[4];
} blob_hdr_t;

/* What a slot holds, from the cached header. */
typedef struct {
    bool     present;        /* a committed header */
    uint32_t len;
    uint32_t version;
    uint8_t  sha256[32];
} blob_info_t;

/* Slot geometry. */
uint32_t    blob_slot_base(blob_id_t id);
uint32_t    blob_slot_capacity(blob_id_t id);    /* data bytes the slot can hold */
const char *blob_name(blob_id_t id);             /* "gw0", "gw1", "gw2", "esp" */
int         blob_from_name(const char *name);    /* blob_id_t of a listed blob, or -1 */
/* The blobs a release carries and listings show: gw0, gw1, esp, gw2, plus bridge in
   BENCHPOD_WIFI_BRIDGE builds. esp only on a board with the ESP32-C3. */
bool        blob_listed(blob_id_t id);
/* Whether this board has the ESP32-C3, so lists and accepts the esp blob (default true; set at
   boot from board_has_wifi_module). */
void        blob_store_set_esp_listed(bool listed);
/* Whether this board lists and accepts the xip and xip_prog blobs (default false; set at boot from
   xip_supported(), and never while the esp blob is listed: the two share sectors). */
void        blob_store_set_xip_listed(bool listed);

/* Read the headers into the cache. Bus held by the caller. Returns the number of slots present,
   or -1 when no usable W25Q answers (then every slot reads as empty). */
int  blob_store_load(void);
/* blob_store_load inside w25q_open/close; call where the bus is free (boot, the hw worker). */
int  blob_store_init(void);

/* Cached slot state. */
const blob_info_t *blob_store_info(blob_id_t id);
bool blob_store_present(blob_id_t id);

/* Where a write's data comes from: n <= 256 bytes at offset `off`. */
typedef int (*blob_src_fn)(void *ctx, uint32_t off, uint8_t *buf, uint32_t n);

/* Write a whole slot from `src`, hash the written data back against `sha256`, then commit the
   header. Bus held by the caller. 0 = ok; <0 = failed, slot left empty. Updates the cache. */
int  blob_store_write(blob_id_t id, uint32_t len, uint32_t version, const uint8_t sha256[32],
                      blob_src_fn src, void *ctx);
/* The same, also keeping `extra` (<= BLOB_EXTRA_MAX bytes, e.g. the signed manifest) in the header
   sector, written before the commit so it is there whenever the slot reads as present. */
int  blob_store_write_ext(blob_id_t id, uint32_t len, uint32_t version, const uint8_t sha256[32],
                          blob_src_fn src, void *ctx, const uint8_t *extra, size_t extra_len);
/* Read those extra bytes of a present slot. Bus held. 0 = ok. */
int  blob_store_read_extra(blob_id_t id, uint8_t *buf, size_t len);

/* Empty a slot: erase its header sector, so it reads as absent from now on (and after a reboot).
   Bus held by the caller. 0 = ok. Updates the cache. */
int  blob_store_clear(blob_id_t id);

/* Read slot data. Bus held by the caller. Same shape as blob_src_fn and ice40_src_read_fn, with
   ctx = (void *)(uintptr_t)id, so a slot can feed ice40_flash_program_src directly. */
int  blob_store_read(void *ctx, uint32_t off, uint8_t *buf, uint32_t n);

/* Hash a present slot's data against its header. Bus held. 0 = intact. */
int  blob_store_verify(blob_id_t id);

/* The blob a firmware build goes with (tools/blob_manifest.py -> blob_manifest.c): gw0, gw1, esp
   and gw2; NULL for the other slots. len 0 = the build had no such blob, so nothing is expected. */
typedef struct {
    uint32_t len;
    uint32_t version;
    uint8_t  sha256[32];
} blob_manifest_t;

const blob_manifest_t *blob_manifest(blob_id_t id);
/* GATEWARE_VERSION of the gateware this firmware was built with, 0 = unknown. */
uint32_t blob_manifest_gw_version(void);

typedef enum {
    BLOB_STATE_OK,         /* the slot holds exactly the blob this firmware expects */
    BLOB_STATE_OUTDATED,   /* the slot holds a different blob */
    BLOB_STATE_MISSING,    /* the slot is empty */
    BLOB_STATE_UNKNOWN,    /* this firmware expects nothing in particular (built without it) */
} blob_state_t;

blob_state_t blob_state_of(const blob_info_t *have, const blob_manifest_t *want);
blob_state_t blob_state(blob_id_t id);
const char  *blob_state_str(blob_state_t s);

/* A blob was just installed into its slot (OTA): put it to use. Defined by the firmware
   (blob_hooks.c): a gateware slot may update the running gateware, an ESP slot lets Wi-Fi retry
   flashing a blank C3. */
void blob_store_on_installed(blob_id_t id);

#endif /* BLOB_STORE_H */
