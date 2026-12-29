// Small pure helpers shared by the firmware and the host tests: console line tokenizer, Wi-Fi
// disconnect-reason mapping, OTA chunk sequencing and image identification.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Splits a console line in place. Words are separated by spaces or tabs; "double quotes" group
// words, and a backslash escapes the next character (\" \\ \ ). Returns argc, or -1 for an
// unterminated quote, -2 for more than max_args words.
int bu_tokenize(char *line, char **argv, int max_args);

// Maps an ESP-IDF Wi-Fi disconnect reason to a bridge state (bwp_state_t): AUTH_FAILED for a
// wrong passphrase, NO_AP when the SSID is not found, JOINING for everything else (retry).
uint8_t bu_state_for_reason(uint16_t reason);

// OTA chunk sequencing: chunks must arrive in order. A chunk at the previous offset is a
// retransmission (the pod lost our ack) and is acknowledged again without writing.
typedef struct {
    bool active;
    uint32_t size;      // announced image size
    uint32_t next;      // next expected offset
    uint32_t last_off;  // offset of the last chunk written
    uint32_t last_len;
} bu_ota_seq_t;

typedef enum {
    BU_OTA_WRITE = 0,   // new chunk: write it
    BU_OTA_DUPLICATE,   // repeat of the last chunk: ack, do not write
    BU_OTA_BAD_OFFSET,  // gap or rewind: reply with the expected offset
    BU_OTA_TOO_LARGE,   // past the announced size
    BU_OTA_INACTIVE,
} bu_ota_chunk_t;

void bu_ota_begin(bu_ota_seq_t *s, uint32_t size);
bu_ota_chunk_t bu_ota_check(const bu_ota_seq_t *s, uint32_t offset, uint32_t len);
void bu_ota_advance(bu_ota_seq_t *s, uint32_t offset, uint32_t len);
bool bu_ota_complete(const bu_ota_seq_t *s);

// Reads the project name and version from the start of an ESP32 app image (image header,
// first segment header, esp_app_desc_t). Needs the first BU_IMG_DESC_END bytes.
#define BU_IMG_DESC_END 112
bool bu_image_ident(const uint8_t *img, size_t len, char project[33], char version[33]);

// HELLO pacing: every interval while the Ethernet link is up, and at once when it comes up. A
// HELLO carries this boot's nonce; the pod signs nothing after a link drop until it has one, so
// the first HELLO after a reboot must not wait for the timer.
typedef struct {
    bool link;       // the link as of the last call
    int64_t next_us; // when the next HELLO is due
} bu_hello_timer_t;

// True when a HELLO is due now (and schedules the next one). Never while the link is down.
bool bu_hello_due(bu_hello_timer_t *t, bool link_up, int64_t now_us, int64_t interval_us);

// "0.1.2" (an optional "-suffix" is ignored) -> 0x000102, as fwsign.py packs versions. False when
// it is not X.Y.Z.
bool bu_version_pack(const char *text, uint32_t *out);
// Rollback protection (security review 2026-11, M7): true when a signed update of asset version
// `image` would put a bridge running `running` on an older version. Version 0 is a test image
// (EMC builds, sent only with `bridge update`): not refused here. An unparsable running version
// refuses nothing.
bool bu_ota_is_downgrade(uint32_t image, const char *running);

// Which images a standalone bridge (its own Wi-Fi uplink, no pod) takes over the LAN: `version` is
// the image's own version, `manifest` the asset version in its signed manifest.
//   release "X.Y.Z":        0.1.7 or newer (older images cannot restore LAN management), and the
//                           manifest must name the same version.
//   EMC test "X.Y.Z-emc":   0.1.8 or newer (older ones have no way back to the normal firmware
//                           without the pads), and the manifest's version must be 0, the mark of a
//                           test image that is only ever sent on request.
#define BU_STANDALONE_MIN 0x000107u
#define BU_STANDALONE_EMC_MIN 0x000108u
bool bu_is_emc_version(const char *version);
bool bu_standalone_image_ok(const char *version, uint32_t manifest);

// The setup network's DNS: turns the query in q (n bytes, room for cap) into its answer and returns the length,
// 0 to stay silent. Every name has the address 192.168.4.1 and no other record, so a phone that also asks for
// AAAA or HTTPS gets an empty answer at once instead of waiting. *type is the record type asked for.
size_t bu_dns_answer(uint8_t *q, size_t n, size_t cap, uint16_t *type);

// Escapes text for HTML, in a double-quoted value too. Cuts what does not fit, never inside an entity.
void bu_html_escape(const char *in, char *out, size_t cap);

// Formats a MAC as aa:bb:cc:dd:ee:ff (out: 18 bytes).
void bu_mac_str(const uint8_t mac[6], char out[18]);

#ifdef __cplusplus
}
#endif
