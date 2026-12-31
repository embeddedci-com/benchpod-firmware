# Wi-Fi bridge control protocol (BWP v1)

How the BenchPod (or a laptop, for bring-up) talks to the Wi-Fi bridge over the Ethernet cable
between them. This is the bridge's only management path once it is flashed: its USB-C is power
only, and the UART is on factory pads. The bridge implements it in `components/bridge_core/bwp.c`; the pod's client is
`stm32h563/src/wifi_bridge.c`, which links the same codec. `tools/bridgectl.py` is a reference client for Linux.

## Transport

- Raw Ethernet frames, **EtherType 0x88B5** (IEEE 802 "local experimental"). No IP.
- Accepted **only on the bridge's Ethernet port**, only from the pod (the learned MAC, see
  "Forwarding"), and only when sent to the bridge's own Ethernet MAC or to a group address
  (broadcast works before the pod knows the bridge's MAC). Never forwarded to Wi-Fi in either
  direction; 0x88B5 frames arriving from Wi-Fi are dropped.
- The bridge's Ethernet MAC is its factory `ESP_MAC_ETH` address. It is in every HELLO
  (`BRIDGE_MAC` and the frame source). It is *not* the MAC the bridge uses on Wi-Fi.
- One message per frame, at most 1514 bytes (no FCS). Frames under 60 bytes are zero-padded; the
  body length field says where the message ends.
- Request/response: the pod sends a request with a sequence number of its choice; the bridge
  answers with `type | 0x80` and the same `seq`, to the request's source MAC. Requests are
  handled one at a time, in order. A lost frame is the pod's to retry (suggested timeout 1 s,
  10 s for SCAN, 30 s for OTA_BEGIN which erases flash). Every request is idempotent, or made
  so by the OTA offset rule below. When paired, a retry is signed again with a new COUNTER (a
  repeated counter is refused as a replay).
- Unsolicited messages from the bridge use `seq = 0`: HELLO every 2 s while the Ethernet link
  is up and at once when it comes up (before anything else), and STATUS (0x82) whenever the
  state changes.

## Frame layout

```
offset size
 0     6   destination MAC
 6     6   source MAC
12     2   EtherType 0x88B5
14     2   magic 0x42 0x57 ("BW")
16     1   version = 1
17     1   type
18     2   seq, big-endian
20     2   body length, big-endian
22     n   body: TLVs
```

The magic tells our frames apart from anyone else's 0x88B5 experiments; frames without it are
ignored silently. A frame with another `version` is ignored too (a future v2 adds a new magic
or version and keeps v1 working). Malformed frames (body length past the frame end, a TLV running
past the body) are dropped without an answer.

**TLV:** `tag` (1 byte), `length` (2 bytes, big-endian), `value`. All integers are big-endian.
Strings are UTF-8 without a terminating NUL. Unknown tags must be ignored, so new fields can
be added without a version bump. A tag that appears twice: the first one counts.

## Tags

| Tag | Name | Value |
|---|---|---|
| 0x01 | RESULT | u8, see "Result codes" |
| 0x02 | MODEL | string, `benchpod-wifi-bridge` |
| 0x03 | FW_VERSION | string, e.g. `0.1.0` |
| 0x04 | HW_REV | string, e.g. `3`; empty while the firmware cannot tell the board revisions apart |
| 0x05 | STATE | u8, see "States" |
| 0x06 | BRIDGE_MAC | 6 bytes |
| 0x07 | POD_MAC | 6 bytes, the learned pod MAC (also the bridge's Wi-Fi MAC) |
| 0x08 | SSID | 1..32 bytes |
| 0x09 | PASSPHRASE | reserved: a cleartext passphrase is refused on the wire (use ENC_PASSPHRASE) |
| 0x0A | CHANNEL | u8 |
| 0x0B | RSSI | i8, dBm |
| 0x0C | BSSID | 6 bytes |
| 0x0D | AUTHMODE | u8: 0 open, 1 WEP, 2 WPA-PSK, 3 WPA2-PSK, 4 WPA/WPA2-PSK, 5 WPA2-Enterprise, 6 WPA3-PSK, 7 WPA2/WPA3-PSK, 255 other |
| 0x0E | AP | nested TLVs: SSID, RSSI, CHANNEL, AUTHMODE, BSSID |
| 0x0F | IMAGE_SIZE | u32, bytes |
| 0x10 | OFFSET | u32, bytes |
| 0x11 | DATA | 1..1024 bytes |
| 0x12 | UPTIME | u32, seconds since boot |
| 0x13 | REASON | u8, last Wi-Fi disconnect reason (ESP-IDF `wifi_err_reason_t`, low byte) |
| 0x14 | COUNTERS | 7 x u32: eth_rx, wifi_tx, wifi_tx_err, wifi_rx, eth_tx, eth_tx_err, dropped |
| 0x15 | MESSAGE | string, human-readable detail for an error |
| 0x16 | FLAGS | u8: 0x01 credentials stored, 0x02 Ethernet link up, 0x04 OTA in progress, 0x08 pod MAC learned, 0x10 new image on trial (not confirmed yet), 0x20 paired, 0x40 a valid identity certificate is stored (0.1.3+), 0x80 phone setup is open (0.1.10+) |
| 0x17 | NONCE | 8 bytes, random, new on every boot of the bridge (HELLO, refusals) |
| 0x18 | PUBKEY | 32 bytes, X25519 public key: the pod's in PAIR, the bridge's in the PAIR answer and in HELLO while paired |
| 0x19 | COUNTER | u32, request counter, strictly increasing for one NONCE |
| 0x1A | AUTH | 16 bytes, truncated HMAC-SHA256; always the last TLV, see "Pairing" |
| 0x1B | ENC_PASSPHRASE | 89 bytes, the sealed passphrase, see "Encrypted passphrase" |
| 0x1C | SIGNATURE | 128 bytes, the pod's signed manifest of an OTA image (`tools/fwsign.py`, target `bridge`), or the first 128 bytes of its `.sig2` (0.1.11+) |
| 0x1D | RESET | u8: why the bridge last booted: 1 power-on, 2 reset pin, 3 software, 4 panic, 5 watchdog, 6 brownout, 7 other (STATUS) |
| 0x1E | EMC | u8, the EMC test build only: 1 transmitting the pod's frames, 2 transmitting its pattern, 3 stopped, 4 not transmitting (STATUS) |
| 0x1F | POD_NONCE | 16 random bytes from the pod in PAIR, part of the identity transcript (0.1.3+) |
| 0x20 | ID_PUB | 32 bytes, the bridge's Ed25519 identity key (HELLO, PAIR answer; 0.1.3+) |
| 0x21 | ID_CERT | 128 bytes, its certificate (PAIR answer when it has one, SET_ID_CERT; 0.1.3+) |
| 0x22 | ID_SIG | 64 bytes, the identity key's signature over the pairing transcript (PAIR answer; 0.1.3+) |
| 0x23 | MODE | u8: 1 pod ("BenchPod" in the apps), 2 generic, 3 not decided yet (HELLO, SET_MODE; 0.1.10+). Missing: older firmware, or a board without a setup label |

## States

| Value | State | Meaning |
|---|---|---|
| 0 | UNCONFIGURED | no Wi-Fi credentials stored |
| 1 | WAIT_POD | credentials stored, no frame from the pod yet (its MAC is unknown, so the bridge cannot join) |
| 2 | JOINING | associating / authenticating, or retrying after a disconnect |
| 3 | CONNECTED | associated; frames flow |
| 4 | AUTH_FAILED | the AP rejected the passphrase; the bridge keeps retrying with backoff |
| 5 | NO_AP | SSID not found; the bridge keeps retrying with backoff |

## Result codes

| Value | Name | When |
|---|---|---|
| 0 | OK | |
| 1 | BAD_REQUEST | missing or invalid TLV |
| 2 | UNSUPPORTED | unknown request type |
| 3 | BUSY | e.g. SCAN while another scan runs, SET_WIFI during OTA |
| 4 | STORAGE | writing NVS failed |
| 5 | OTA_NOT_STARTED | OTA_DATA/END without OTA_BEGIN |
| 6 | OTA_BAD_OFFSET | chunk not at the expected offset; the response carries the expected OFFSET |
| 7 | OTA_VERIFY | image hash or signature check failed at OTA_END |
| 8 | OTA_TOO_LARGE | image larger than the OTA slot, or a chunk past IMAGE_SIZE |
| 9 | INTERNAL | anything else; see MESSAGE |
| 10 | OTA_WRONG_IMAGE | the image is not a `benchpod-wifi-bridge` app |
| 11 | NOT_PAIRED | the request needs pairing: send PAIR first |
| 12 | AUTH | paired, and AUTH is missing or wrong, or COUNTER did not increase; the response carries NONCE |
| 13 | ALREADY_PAIRED | PAIR from a pod that is not the paired one: the user must hold the bridge's PAIR button for 10 seconds (before 0.1.10: press it) |

## Messages

| Type | Name | Direction | Request body | Response body |
|---|---|---|---|---|
| 0x01 | HELLO | bridge → pod, every 2 s, seq 0 | MODEL, FW_VERSION, HW_REV, STATE, FLAGS, BRIDGE_MAC, POD_MAC (if learned), NONCE, PUBKEY (if paired), ID_PUB (0.1.3+), MODE (0.1.10+) | (none) |
| 0x02 | STATUS | pod → bridge | (empty) | RESULT, STATE, FLAGS, SSID (if configured), CHANNEL + RSSI + BSSID (if connected), REASON (if any), UPTIME, POD_MAC (if learned), COUNTERS |
| 0x03 | SCAN | pod → bridge | (empty) | RESULT, up to 20 AP, strongest first |
| 0x04 | SET_WIFI | pod → bridge | SSID, ENC_PASSPHRASE (omit for an open network) | RESULT, after the credentials are stored |
| 0x05 | CLEAR_WIFI | pod → bridge | (empty) | RESULT, after the credentials are erased; Wi-Fi disconnects |
| 0x06 | OTA_BEGIN | pod → bridge | IMAGE_SIZE, SIGNATURE | RESULT, after the manifest checks out and the slot is erased (can take seconds) |
| 0x0F | OTA_SIG | pod → bridge (0.1.11+) | OFFSET, DATA | RESULT. The rest of a `.sig2` (2,972 bytes), in order from offset 0, before the OTA_BEGIN that uses it |
| 0x07 | OTA_DATA | pod → bridge | OFFSET, DATA | RESULT, OFFSET = next expected offset |
| 0x08 | OTA_END | pod → bridge | (empty) | RESULT, after hash + signature verification; the new image boots on the next REBOOT |
| 0x09 | REBOOT | pod → bridge | (empty) | RESULT, then the bridge restarts after ~200 ms |
| 0x0A | FACTORY_RESET | pod → bridge | (empty) | RESULT, then credentials and pairing are erased and the bridge restarts |
| 0x0B | OTA_ABORT | pod → bridge | (empty) | RESULT; drops a partial transfer |
| 0x0C | PAIR | pod → bridge | PUBKEY (the pod's), POD_NONCE (pod 3.10.7+) | RESULT, PUBKEY (the bridge's), after the key is stored; ID_PUB, ID_CERT (if stored), ID_SIG (0.1.3+) |
| 0x0D | SET_ID_CERT | pod → bridge | ID_CERT | RESULT, after the bridge checked it (trusted key, target `bridge-id`, its own identity key) and stored it (0.1.3+) |
| 0x0E | SET_MODE | pod → bridge | MODE (1 or 2) | RESULT; a changed mode takes effect at the restart about 0.5 s later. BUSY during an update or while new Wi-Fi settings are on trial. Older firmware answers UNSUPPORTED, as does a board without a setup label (0.1.10+) |

Every request except HELLO carries COUNTER + AUTH once the bridge is paired (FLAGS 0x20), and
the bridge then signs its response the same way (echoing the COUNTER). Before pairing only
STATUS, SCAN and PAIR are accepted; anything else gets NOT_PAIRED.

Notes:

- **HELLO destination:** the learned pod MAC, or broadcast until the bridge has seen a frame
  from the pod. The pod learns the bridge's MAC from it.
- **Modes** (0.1.10+, [STANDALONE.md](STANDALONE.md#the-two-modes)): a paired bridge keeps this control channel
  in both modes, and serves every request from its pod in both. In generic mode the pod's other frames are
  bridged like any device's. STATE CONNECTED then means that the bridge has an address of its own.
  SET_WIFI in generic mode is tried for a minute after a restart; settings that fail are dropped.
  A generic bridge that knows no pod sends no HELLO and ignores every request.
- **Phone setup** (0.1.10+): FLAGS 0x80, and STATE UNCONFIGURED because the station is idle, even when settings
  are stored. The control channel, pairing included, runs as usual. SET_WIFI ends phone setup and wins,
  except in the moment after a phone has saved: then it gets BUSY. CLEAR_WIFI and FACTORY_RESET
  end in a restart with phone setup open. SCAN takes the radio away from a phone for some seconds.
- **Undecided bridge** (0.1.10+): the first HELLO comes at least five seconds after a link-up, and three after
  the first frame, instead of at once. No HELLO comes, and requests are ignored without an answer, while the
  bridge hears more than one device or a switch
  ([STANDALONE.md](STANDALONE.md#direct-cable-or-switch)). A press of the PAIR button lifts both. While it listens it
  sends an ICMPv6 echo request to ff02::1 every 1.5 seconds from its Ethernet MAC. A PAIR that is itself the
  first frame, or comes from a second device, is ignored; the pod asks again after the next HELLO.
- **STATUS** with `seq = 0` is also sent unsolicited when the state changes, so the pod does not
  have to poll.
- **SET_WIFI** replaces the stored network and reconnects. The passphrase is never sent back by
  any message or console command.
- **SCAN** briefly interrupts traffic while the radio leaves the AP's channel (a few hundred
  milliseconds per channel set). If the bridge is retrying a failing network, it pauses the
  retries for the scan.
- **OTA:** chunks must arrive in order. OTA_DATA at the offset of the previous chunk with the
  same length is a retransmission (our ack was lost): acknowledged again, not written. Any other
  offset gets OTA_BAD_OFFSET with the expected OFFSET, so the pod can resume. The first chunk
  must hold at least the first 112 bytes of the image: the bridge checks the app descriptor's
  project name (`benchpod-wifi-bridge`) and refuses anything else. OTA_BEGIN must carry the pod's
  signed manifest (SIGNATURE): an Ed25519 signature by one of the pod's own release keys over
  target `bridge`, size, SHA-256 and version (the format of `tools/fwsign.py`); anything else is
  answered OTA_VERIFY with `signature: <reason>`. From 0.1.11 a release image takes only a format 2
  manifest (`.sig2`), whose HSS signature must verify too: OTA_SIG first, then OTA_BEGIN with its
  head. A missing second half, or a `.sig`, is `signature: format`. OTA_END compares the received image's SHA-256
  with the manifest (and, in production builds, secure boot checks its RSA-3072 signature, see
  [SECURITY.md](SECURITY.md)) before it marks it bootable.
  After REBOOT the new image is **on trial** (FLAGS 0x10): the first valid request from the pod
  (any type) confirms it. Without one within 120 s, or if it crashes first, the bridge reboots
  into the previous image. So after REBOOT the pod waits for HELLO, sends STATUS, and compares
  FW_VERSION: the old version means the update rolled back. A request is handled only after
  the confirmation, so an OTA_BEGIN to a bridge on trial confirms the running image first and
  never erases the fallback slot.
- **Who may send requests:** only the paired pod (next section), only from the Ethernet side,
  never from Wi-Fi. No secret crosses the cable in the clear: the pairing key is computed on both
  sides (X25519) and the Wi-Fi passphrase travels encrypted. OTA images are signed on top, so
  even the paired pod cannot install its own firmware.

## Pairing

The bridge obeys one pod. The pod proves it is that pod with a 32-byte key they share. The key
is agreed with X25519 and never sent: someone recording the cable learns nothing from PAIR.

```
 unpaired --PAIR(PUBKEY), unsigned, from any pod----------> paired     (trust on first use)
 paired   --PAIR(PUBKEY), signed with the current key-----> paired     (key rotation)
 paired   --PAIR held / FACTORY_RESET / power-up restore--> unpaired (next pod that offers wins)
```

- **First contact:** a pod that sees a HELLO without FLAGS 0x20 sends PAIR with its X25519 public
  key `pod_pub`. The bridge makes a fresh key pair (`bridge_secret` from its RNG,
  `bridge_pub`), computes the key, stores it and `bridge_pub` in NVS (encrypted in production
  builds), forgets `bridge_secret`, and answers OK with `bridge_pub`. Both sides then hold

  ```
  key = BLAKE2b-256(key = X25519(own secret, other side's public key),
                    "BWP pairing v1" || pod_pub || bridge_pub)
  ```

  An all-zero X25519 result (a bogus public key) is refused. A rotation (signed PAIR from the
  paired pod) is answered under the old key, then the new one applies.
- **The pod's secret** is derived, not stored: `SHA-256(Ed25519 signature by the pod's device key
  over "benchpod-wifi-bridge-pair:v1" || 0x00 || bridge MAC)` (`device_identity_sign_ctx`).
  Ed25519 signatures are deterministic, so the pod gets the same secret after every reboot
  without writing flash, a different one for every bridge, and nobody without the pod's device
  key can compute it. With `bridge_pub` from HELLO (sent while paired) it computes the key again.
- **Requests while paired:** the pod adds `COUNTER` (u32) and then `AUTH` as the last TLV:

  ```
  AUTH = HMAC-SHA256(key, NONCE || frame[14 .. start of the AUTH TLV])[0..16]
  ```

  i.e. over the bridge's current NONCE (from HELLO) and every byte from the magic up to the
  AUTH TLV's tag, with the header's body length already counting the AUTH TLV (19 bytes).
  Ethernet addresses and padding are not covered. COUNTER must be higher than the last one the
  bridge accepted for this NONCE; the pod starts again at 1 whenever HELLO shows a new NONCE
  (the bridge rebooted). Gaps are fine. When its Ethernet link drops (a bridge reboot resets
  the PHY), the pod signs nothing until the next HELLO tells it the current NONCE: the same one
  (a cable flap; the counter carries on) or a new one (the counter starts over).
- **Responses to signed requests** are signed the same way by the bridge, with the request's
  COUNTER, so the pod knows the answer came from its bridge. HELLO and unsolicited STATUS are
  not signed (HELLO has to be readable to learn the NONCE).
- **Refusals** (NOT_PAIRED, AUTH, ALREADY_PAIRED) are unsigned and carry NONCE and a MESSAGE.
  When the AUTH was right but the COUNTER was not above the last accepted one (a replay, or a
  pod that rebooted and started again at 1), the refusal also carries COUNTER = the last
  accepted value, and the pod continues above it. On AUTH with a NONCE it did not know (it
  missed a reboot) the pod resyncs its nonce and counter and sends again, once more even when
  that was its last try; if that fails too, its key is not the paired one (the bridge was
  re-paired with another pod) and it tells the user to hold PAIR on the bridge.
- **PAIR button** (GPIO35), held for 10 seconds (0.1.10+): the same as FACTORY_RESET. The bridge forgets the key, the
  Wi-Fi settings (they belonged to the pod it was paired with), the computers and the mode, and restarts into
  phone setup. The next HELLO has no FLAGS 0x20, and the next PAIR is accepted from whichever pod sends it, on a
  direct cable. A short press opens phone setup and keeps the pairing. Before 0.1.10 a short press forgot the
  key and the Wi-Fi settings.
- **Pod MAC while paired** (0.1.3+): learned only from a request with a valid AUTH (or the PAIR
  the bridge accepted), never from the source address of an unsigned frame, so a device on the
  cable cannot make the bridge forward its traffic by sending a control frame after a link drop.
- **Unsigned STATUS** (to an unpaired request, and the unsolicited one) carries the state and
  flags but no SSID or BSSID (0.1.3+).
- **Downgrades** (0.1.3+): a signed update whose version is below the running one is refused
  (`ota-wrong-image`, "older than X"). Version 0 is a test image and passes.
- The FACTORY button does nothing while the bridge runs (0.1.10+). The power-up factory restore
  erases NVS and with it the key (and the identity key and certificate, see below).
- **Identity** (bridge 0.1.3+, pod 3.10.7+; `components/bridge_core/include/bwp_id.h`). Each
  bridge makes an Ed25519 identity key on its first boot of 0.1.3 (NVS, encrypted in
  production) and sends the public half as ID_PUB. A certificate is the pod's signed manifest
  format (`tools/fwsign.py sign-bridge-id`) with target 8 `bridge-id`, size 32 and the SHA-256 of
  ID_PUB, signed with one of the pod's release keys (plus the developer key in development
  builds). Target 8 is no update target on either side, so a certificate is never an image and
  an image manifest is never a certificate. The MAC is not in the certificate: it can be copied
  and proves nothing. The PAIR answer carries ID_PUB, ID_CERT and ID_SIG, an Ed25519 signature
  by the identity key over

  ```
  "benchpod-bridge-pair:v1" || 0x00 || pod_pub || bridge_pub || NONCE || POD_NONCE
  ```

  so an answer cannot be replayed into another pairing (POD_NONCE is fresh per PAIR) or bound to
  another key. The pod sends secrets (SET_WIFI) and stores the bridge only after the certificate
  and the signature check out; a bridge without them still pairs (STATUS, SCAN and signed updates
  need no secret), with a problem that says why. A bridge already paired when the pod meets it
  (the pod restarted, or was updated from older firmware) proves itself with a signed PAIR, a key
  rotation, as soon as its HELLO shows FLAGS 0x40; the pod stores the last genuine bridge's MAC
  and `bridge_pub`, so after a reboot a HELLO with that key needs no new proof. While its genuine
  bridge is present, the pod ignores HELLOs from other MACs. The pod pairs on its own with any
  bridge that sends a HELLO without FLAGS 0x20, with or without an address on Ethernet: only a
  genuine one gets anything secret. It treats unsigned refusals as hints: an unsigned REPLAY
  COUNTER above 2^31 is ignored (it would wrap the counter), an AUTH refusal only counts when every
  send of a request was refused, and an unsigned NOT_PAIRED to a genuine bridge's signed request,
  or the FLAGS of an unsolicited STATUS, change nothing (HELLO says whether it is paired).
  SET_ID_CERT installs a certificate (signed, so from the paired pod); the bridge checks it first.
- **Trust on first use** means a device on the cable before the pod (or right after the
  bridge was erased) could pair instead, or sit in the middle of the first pairing (an active attack; just
  recording is not enough). The pod notices the first case: its PAIR gets ALREADY_PAIRED, which
  it reports. After pairing, a device on the cable can no longer change settings, reboot the
  bridge or start an update; it can still read HELLO and disturb the link physically.

## Encrypted passphrase

SET_WIFI carries the passphrase only as ENC_PASSPHRASE (89 bytes); a cleartext PASSPHRASE TLV is
answered BAD_REQUEST. The sender picks 24 random bytes `seal_nonce` (a fresh value per message) and
sends

```
seal_nonce (24) || XChaCha20(pass_key, seal_nonce, [len] || passphrase || zero padding)   (65 bytes)
pass_key = BLAKE2b-256(key = pairing key, "BWP passphrase v1")
```

The padding to 64 hides the passphrase's length. XChaCha20 is Monocypher's `crypto_chacha20_x`
(HChaCha20 sub-key, then ChaCha20 with a 64-bit block counter starting at 0). There is no separate
tag: the request's AUTH covers the ciphertext, so it cannot be changed unnoticed, and the bridge
only decrypts after AUTH has passed. An open network has no ENC_PASSPHRASE at all. Code:
`components/bridge_core/bwp_crypto.c` (both sides) and `tools/bridgectl.py` (pure Python).

## Forwarding (data frames, for reference)

The bridge is a layer-2 pipe for one MAC:

- **Learning:** the source of the first valid control frame (EtherType 0x88B5, sent to the bridge
  or a group address) becomes the pod MAC. Other frames never count, so a switch or router on the
  port gets nothing onto Wi-Fi. Multicast and all-zero sources and the bridge's own MAC never
  count. After an Ethernet link-down the next control frame's source replaces it (another pod was
  plugged in); the Wi-Fi station then restarts with the new MAC.
- **Ethernet → Wi-Fi:** frames from the pod MAC, not addressed to the bridge, while Wi-Fi is
  connected. Everything else is dropped.
- **Link-local:** frames to 01-80-C2-00-00-00 through -0F (IEEE 802.1: STP, pause, LACP, 802.1X,
  LLDP, ...) are never forwarded, in either direction, as no 802.1 bridge forwards them. The pod's
  EMI test build sends its 20 Mbit/s stream to 01-80-C2-00-00-0F so it loads the pod's cable and
  stops at the bridge.
- **Wi-Fi → Ethernet:** nothing after a link-down until the pod's next control frame. Then frames
  to the pod MAC or to a group address, except frames whose source
  is the pod MAC (the AP echoing the pod's own broadcasts, which would break IPv6 duplicate
  address detection).
- **No pod:** 30 s after an Ethernet link-down without a control frame from a pod, the bridge leaves
  Wi-Fi and turns the radio off (state WAIT_POD). The pod's next control frame turns it back on.
- The Wi-Fi station uses the pod MAC, so DHCP, ARP, mDNS and the cloud connection see the pod.
  The bridge itself has no IP address and no open ports on either side.

## Example frames

From `test/build/test_bridge --dump`. The C and Python tests check the HELLO, SET_WIFI and
CLEAR_WIFI bytes (the Python side with its own HMAC, BLAKE2b, X25519 and XChaCha20).

```
HELLO, bridge 02:bb:00:00:00:01 → broadcast, state WAIT_POD, flags 0x0b, pod 00:80:e1:12:34:56,
nonce 01 02 03 04 05 06 07 08
ff ff ff ff ff ff 02 bb 00 00 00 01 88 b5 42 57
01 01 00 00 00 48 02 00 14 62 65 6e 63 68 70 6f
64 2d 77 69 66 69 2d 62 72 69 64 67 65 03 00 05
30 2e 31 2e 30 04 00 01 41 05 00 01 01 16 00 01
0b 06 00 06 02 bb 00 00 00 01 07 00 06 00 80 e1
12 34 56 17 00 08 01 02 03 04 05 06 07 08

SET_WIFI, pod → bridge, seq 0x0102, SSID "lab", passphrase "secret12" sealed (key 00 01 .. 1f,
seal_nonce 01 .. 18), COUNTER 6, AUTH with bridge nonce 01 .. 08
02 bb 00 00 00 01 00 80 e1 12 34 56 88 b5 42 57
01 04 01 02 00 7c 08 00 03 6c 61 62 1b 00 59 01
02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e 0f 10 11
12 13 14 15 16 17 18 e7 ad e5 fd 4e 5a 39 fe 31
09 ac d1 36 c8 43 9e 42 6b 3b fc 20 83 65 69 84
87 81 83 25 23 0a aa 59 c2 cf c7 63 e0 12 f3 61
e2 94 3a 04 00 37 fc 02 ab 33 f0 d1 28 f8 4a 3b
21 0a 1e 9b 1b d8 7a 9b 19 00 04 00 00 00 06 1a
00 10 e4 47 0d d1 19 d1 59 70 a7 7b 3f 6e 31 50
ea 3f

Response: SET_WIFI | 0x80, seq 0x0102, RESULT OK, signed with the request's COUNTER
00 80 e1 12 34 56 02 bb 00 00 00 01 88 b5 42 57
01 84 01 02 00 1e 01 00 01 00 19 00 04 00 00 00
06 1a 00 10 05 59 f3 f4 95 76 80 62 54 b3 5a e6
86 cc 2d 9c 00 00 00 00 00 00 00 00

CLEAR_WIFI, seq 0x0103, paired: key 00 01 .. 1f, nonce 01 .. 08, COUNTER 5, AUTH
02 bb 00 00 00 01 00 80 e1 12 34 56 88 b5 42 57
01 05 01 03 00 1a 19 00 04 00 00 00 05 1a 00 10
8c 32 e6 4d 4c 63 82 df c6 53 ef fe e8 5b 08 37
00 00 00 00 00 00 00 00 00 00 00 00
```

Pairing vectors (X25519 secrets 10 11 .. 2f for the pod, 80 81 .. 9f for the bridge): pod_pub
`d89e3bad…67ff66`, bridge_pub `493e82fc…0d531d`, key `dc8611ac…34fce541` (full values in
`tools/test_bridgectl.py`).

## The pod's side

`stm32h563/src/wifi_bridge.c` (protocol client, host-tested against this repo's pairing code)
and `wifi_bridge_net.c` (lwIP `LWIP_HOOK_UNKNOWN_ETH_PROTOCOL` on the Ethernet netif, frames
out through `netif->linkoutput`). What it does:

- Tracks HELLO (bridge MAC, NONCE, state, flags); the bridge counts as present while HELLOs keep
  coming on a live Ethernet link (6 s).
- Pairs on first contact (X25519, secret derived as above), checks the bridge's identity (see
  Pairing), seals the passphrase in SET_WIFI (genuine bridges only),
  signs every request, verifies every signed answer, retries three times with a new COUNTER,
  and resyncs after either side reboots.
- Polls STATUS every 10 s (which also confirms a bridge firmware update on trial).
- `wifi_set` / `wifi_clear` / `wifi_status` (JSON) and `wifi-set` / `wifi-show` / `net-reset`
  (USB console) go to the bridge while one is present and no built-in Wi-Fi is configured;
  built-in Wi-Fi wins, and the pod then takes no address over Ethernet while a bridge is present
  (`wifi_bridge_ignored`; pairing and updates carry on); `wifi-scan` lists networks for a picker;
  the console's `bridge` command shows it and runs `scan`, `update`, `reboot` and
  `factory-reset yes`.
- Reports `"uplink":"wifi-bridge"` with `"uplink_rssi_dbm"` in the cloud capabilities when the
  cloud link runs over Ethernet into a connected bridge.
- Keeps the bridge firmware in its W25Q blob slot `bridge` with the signed manifest, and updates
  the bridge by itself when that image is newer than HELLO's FW_VERSION
  (`stm32h563/src/wifi_bridge_ota.c`): OTA_BEGIN with SIGNATURE, 1 KB OTA_DATA in order, OTA_END,
  REBOOT, then HELLO with the new version (its STATUS poll confirms the trial). A failed or
  rolled-back version is not retried until the pod restarts or `bridge update` forces it.

Still to do on the pod:

- Power control of the always-on USB-A port (v4 board) to power-cycle a bridge that stops
  sending HELLO.
