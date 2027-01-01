# Post-quantum cryptography

Status: plan. First step shipped: TLS 1.3 only by default (#294, firmware 4.0.8), LAN resumption
with pairing fixed for TLS 1.3. Written against
main `7968bc49` (firmware 4.0.7).

## Why, and what is urgent

A large quantum computer breaks every elliptic-curve and RSA scheme the pod uses. Two threats,
with different deadlines:

| Threat | What it hits | When it matters |
|---|---|---|
| Harvest now, decrypt later | Key exchange: TLS ECDHE, the bridge's X25519 pairing | Today. Recorded traffic is decrypted later. |
| Forged signatures | Firmware and blob signing, device identity, certificates | Only once a quantum computer exists. But a pod trusts the signing key built into its firmware, so the post-quantum key must be in the field first, while an Ed25519-signed update can still be trusted. |

So the work has two tracks: a hybrid key exchange in TLS (ML-KEM next to X25519), and a hybrid
firmware signature (Ed25519 and a post-quantum signature). Certificates and the device identity
come last.

Hybrid everywhere: the classical and the post-quantum part must both be broken. A flaw in a new
algorithm or its implementation leaves us no worse off than today.

## What the pod uses today

| Use | Algorithm | Code |
|---|---|---|
| Cloud link (pod to embeddedci.com, through Cloudflare) | TLS 1.2, ECDHE P-256/P-384, AES-GCM | `cloud_client.c`, mbedTLS 3.6.8 (`config/mbedtls_bench_config.h`) |
| LAN API (8443) | TLS 1.2 server, same suites, self-signed P-256 certificate | `lan_tls.c` |
| Firmware and blob signing | Ed25519, 128-byte `.sig` manifest, `format = 1` | `fw_sign.c`, [firmware-signing.md](firmware-signing.md) |
| Device identity | Ed25519 | `device_identity.c` (Monocypher) |
| Wi-Fi bridge pairing | X25519 + BLAKE2b, XChaCha20 for the sealed passphrase | `bwp_crypto.c` |

The host side is mostly done by others: browsers and Cloudflare already negotiate
X25519MLKEM768, Go's `crypto/tls` offers it by default since Go 1.24, and Python's `ssl` does with
OpenSSL 3.5 or later. The server, SDK and CLI need a check, not new code (step 1).

## Steps

### 1. Host side: check and test

- Turn on post-quantum from Cloudflare to the origin, and keep the server on a current Go.
- Recommend Python with OpenSSL 3.5 or later for the SDK and CLI.
- A test that reads the negotiated group (`tls.ConnectionState().CurveID` in Go,
  `openssl s_client` for the Python side) so a regression shows up.

### 2. Pod: TLS 1.3 only (started)

A hybrid key exchange exists only in TLS 1.3, so this comes first. The firmware speaks TLS 1.3
only, on both the cloud client and the LAN server; `make -C stm32h563 TLS12=1` adds TLS 1.2 back
for a peer without 1.3 (an old TLS-inspecting proxy on the way to the cloud, say).

Every client of the pod already speaks TLS 1.3: the Python SDK (`ssl.PROTOCOL_TLS_CLIENT`, no
maximum), the CLI and hwe2e (Go, `MinVersion: tls.VersionTLS12`, no maximum), and Cloudflare on
the cloud side. They keep TLS 1.2 for pods on older firmware. Third-party tools on 8443 (SCPI over
TLS) need OpenSSL 1.1.1 or later; plaintext SCPI on 8080 is unchanged.

What it takes in mbedTLS 3.6 (`mbedtls_bench_config.h`): `MBEDTLS_SSL_PROTO_TLS1_3`, the ephemeral
and PSK-ephemeral (resumption) key exchange modes, the PSA crypto core (TLS 1.3 runs its key
exchange and key schedule through PSA; `psa_crypto_init()` runs in `mbedtls_port_init()`), HKDF,
RSA-PSS (TLS 1.3 signs with PSS when the peer has an RSA certificate) and X25519.

Measured 2026-11-28, dev build (`make -C stm32h563`), "flash left" as the build prints it:

| Build | Flash left | Change | Static RAM (bss) |
|---|---|---|---|
| main `7968bc49` (TLS 1.2 only) | 67,588 B | | 648,768 B |
| TLS 1.3 only (the default on this branch) | 41,180 B | -26,408 | +2,048 B |
| TLS 1.3 + 1.2 (`TLS12=1`) | 26,340 B | -41,248 | +2,048 B |
| TLS 1.3 only, with resumption and the certificate writer in XIP (below) | 47,324 B | -20,264 | |
| the same with `TLS12=1` | 32,492 B | -35,096 | |

Where the TLS 1.3-only build's flash goes, from the link map: the TLS 1.3 protocol code
(`ssl_tls13_*.o`) 17.7 KB, the PSA core (`psa_crypto*.o`) 14.3 KB, the rest is HKDF, RSA-PSS and
X25519, less the TLS 1.2 code it drops. TLS 1.2 next to 1.3 costs 14.8 KB more (`ssl_tls12_*.o`
6.9 KB, shared code in `ssl_tls.o` 4.8 KB, the rest spread out). The release build has about 13 KB
more room than the dev build. mbedTLS 4.x is PSA-only, so the PSA cost comes with any later
mbedTLS upgrade too.

**LAN resumption with pairing.** The SDK and the CLI open a connection per command and rely on
resumption (`lan_tls_resume.c`). TLS 1.3 broke it twice: it has no session-id resumption, and a
resumption carries no client certificate while mbedTLS 3.6 keeps none in a TLS 1.3 server ticket
(and its TLS 1.3 server copies only the ticket's own fields from a parsed ticket,
`ssl_tls13_session_copy_ticket`). Pairing is the SHA-256 of the client's public key, so a resumed
connection without the certificate would be unpaired.

Fix (no change to mbedTLS):

- The ticket callbacks are ours. `lan_tls_ticket_write` writes `0x02 || inner length || mbedTLS
  ticket || IV || client certificate sealed with AES-256-GCM || tag` for a TLS 1.3 session with a
  certificate (`0x01 || mbedTLS ticket` otherwise: TLS 1.2 keeps the certificate inside). The key is
  made at the first ticket of a boot; the header and the inner ticket are the additional data, so a
  client cannot swap in another computer's certificate, and the certificate is not readable from
  the ClientHello (TLS 1.3 sends the ticket in the clear).
- `lan_tls_ticket_parse` opens it and parks the certificate under the ticket's resumption key (secret,
  per ticket, copied into the handshake's session). `lan_tls_resume_attach()`, called by the altcp
  glue after every `mbedtls_ssl_handshake()`, hangs it on the resumed handshake's session before the
  handshake ends. `net_conn_lan_paired()` and the ticket re-issued after a resumption then see it as
  before.
- `test_lan_tls_resume` (TLS 1.3) and `test_lan_tls_resume_tls12` (`TLS12=1`, a TLS 1.2 client) pass:
  resumption without a certificate, pairing kept and re-checked, a certificate-less session not
  resumed, a changed ticket refused. Cost: 960 B of flash.

Clients: Go's `crypto/tls` keeps TLS 1.3 tickets in its `ClientSessionCache`. Python's ssl gets a TLS
1.3 ticket only after the handshake, so the SDK must take `tls.session` after its first read.

**Bench results** (2026-11-28, benchpod-30a9f1, dev build of this branch, over the USB link
10.237.x.y:8443 because the Ethernet was unplugged):

- hwe2e `TestHW_LANTLS13Resume`: TLS 1.3, TLS_AES_128_GCM_SHA256, X25519; later connections
  resume. `TestHW_LANTLS13Regenerate`: a new certificate from the XIP writer in 296 ms, served over
  TLS 1.3, pairing kept.
- hwe2e `TestHW` over TLS 1.3: 73 pass, 8 skip, 2 fail. `TestHW_Connectivity` fails on 4.0.7 too (no
  network on the bench). `TestHW_LAChange_PulseWidths` passes on 4.0.7 and over plaintext 8080 on this
  build, and fails over TLS 1.3: it starts a 160 ms pulse train, then opens a new connection to
  capture it, and that connection now takes longer than the train (below).
- SDK `test_e2e_pod.py` over TLS 1.3 (with the SDK change above): 75 pass, 20 skip, 0 fail.
- Heap after the suite: 159 KB free, lowest 120 KB (4.0.7: 163 KB, 124 KB).

**Per-connection time, and how clients now connect.** One connection plus a `status` round trip,
with the client certificate, medians of 8:

| Firmware | Group | Full handshake | Resumed |
|---|---|---|---|
| 4.0.7 (TLS 1.2) | P-256 | 292 ms | 23 ms |
| this branch (TLS 1.3) | X25519 | 328 ms | 173 ms |
| this branch (TLS 1.3) | P-256 (client offers only P-256) | 283 ms | 128 ms |

**Elliptic-curve math on the PKA.** The STM32H563 has a public key accelerator. With `PKA=1` (the
default; `PKA=0` is the all-software build of before) the P-256 and P-384 math of mbedTLS runs on it
(`src/pka_ecc.c`): every `mbedtls_ecp_mul` and `mbedtls_ecp_mul_restartable` on those curves (ECDHE
key generation and shared secret, the k*G of an ECDSA signature) through a linker wrap, and ECDSA
verification as a whole (`MBEDTLS_ECDSA_VERIFY_ALT`). X25519 stays in software, so the pod now
prefers P-256: the LAN server does not offer X25519 (a TLS 1.3 server takes the first key share of
the ClientHello it supports, whatever its own order, so a client that sent only an X25519 share gets
a HelloRetryRequest and answers with P-256), and the cloud client sends its P-256 key share first.
Peer points are checked on the curve before the PKA sees them, the PKA RAM is cleared after every
operation, one operation runs at a time (a mutex), and a PKA error is a TLS error: no software retry.
Measured: on this STM32H563 the PKA reports limited mode (SR bit 1) after `HAL_PKA_Init` with the RNG
running. In that mode ECC scalar multiplication and ECDSA signing never start, so those stay in
software (a boot log line says so) and only ECDSA verification runs on the PKA. The RNG must be
running before `HAL_PKA_Init`, or the PKA does not initialize.
`pka-selftest` (a build made with `PKA_SELFTEST=1`) cross-checks it against software on the pod.

A TLS 1.3 resumption repeats the key exchange (Go and Python offer only `psk_dhe_ke`), so opening a
connection per command, which TLS 1.2's cheap resumption had hidden, cost about 150 ms a command.
Embedded and instrument clients normally keep one session open (MQTT, SCPI raw socket, HiSLIP), and
so do ours now:

- **SDK** (`TcpTransport`): one kept command connection. Commands from every thread are pipelined on
  it: each is sent as soon as the send lock is free and waits for its own reply; the pod answers a
  connection's requests in order. A connection the pod closed is dialed again before the next
  command; a lone request on a reused connection lost before any reply byte is sent again once.
  Captures, uploads, UART and DAP keep their own connections. `test_e2e_pod.py` over TLS 1.3: 211 s
  with a connection per command, 38 s kept. 4 threads x 25 commands: 100 commands in 0.42 s.
- **Why not more connections for more parallel commands:** one hw worker task runs every command on
  the pod, whatever connection it came in on, so a second command connection runs nothing sooner; it
  costs a handshake and one of the 3 TLS sessions. Pipelining gives the same throughput on one. A
  request id in the protocol (replies out of order) is only worth adding once the pod runs long
  commands without holding the worker; until then replies are in order and need no id.
- **Pod** (`net_evict.c`): a command connection idle for 120 s is closed, and a TLS client that finds
  all 3 TLS sessions taken closes the one idle the longest (2 s or more; JSON mode, nothing to send,
  last request answered). A refusal is counted in `status` `lan_tls.refused`; the SDK retries a
  refused handshake 3 times with jitter, then names the reason. Bench-checked on benchpod-30a9f1.

The other clients and the rest of the 2026-11-28 connection audit (cloud transport, CLI, server, web
app, cloud backoff, SCPI worker blocking) are fixed in their own PRs.

Still to do before this can be released:

- With the Ethernet plugged in: pairing over resumed connections on the LAN (the USB link does not
  require pairing), and the cloud link through Cloudflare.
- The boot path (a pod with no certificate record makes one on the hw worker) on hardware.
- A release build measurement.

#### LAN certificate generation runs from XIP

The XIP images (memory-budget.md) are copied over the adc_pool for one session at a time, on the hw
worker, and internal code reaches them only through their function table. The TLS handshake runs
any time (every SDK command, cloud reconnects), also during captures and `prog_flash` jobs, so no
handshake code can move. The one cold path is the pod's own certificate: the first boot and
`lan_tls regenerate`. The link map's cross reference shows its code is used by nothing else, and it
now runs from the usb image (`XIP_FN_LAN_CERT_MAKE`, `XIP_ABI` 4):

| Code | Size |
|---|---|
| `x509_create.o` | 2,028 B |
| `x509write_crt.o` | 1,768 B |
| `pkwrite.o` | 1,444 B |
| `x509write.o` | 432 B |
| the writer (`lan_cert_writer.c`, was `generate()` in `lan_tls.c`) | about 0.6 KB |
| `mbedtls_pem_write_buffer`, `mbedtls_ecp_gen_key` and 10 write-only `mbedtls_asn1_*` functions (placed by section name) | 1,408 B |

Internal flash: 40,220 B left before, 47,324 B after (+7.1 KB); the usb image grew from 24,056 to
32,536 B of its 64 KB. `check_xip_refs.py` checks that nothing internal calls into it and that these
objects keep no static state. Shared code stays: `asn1write.o`'s length/tag/integer writers (ECDSA,
RSA), the PEM reader, base64 (the cloud proxy header), `mbedtls_ecp_gen_privkey` (PSA, ECDH).

How it runs: `lan_tls_regenerate()` runs on the hw worker (every caller already does: the JSON and
console commands), makes the PEM key and certificate in an XIP session (`lan_cert_make`), then hands
them to the net task to store and use, as before. At boot `lan_tls_init()` (net task) finds no
certificate, marks it wanted, and the hw worker's loop makes it once the bus is up (`lan_tls_poll`),
retrying every 5 s while the bus is busy or the `xip` blob is missing. The LAN API has no TLS until
then, which only happens on a pod's first boot or after its certificate record was damaged. The EMC
test build keeps the writer in internal flash (linker script lines marked `XIP_LAN_CERT`).

### 3. Pod: ML-KEM (hybrid X25519MLKEM768)

**Built 2027-01-01 on Mbed TLS 4.1.2, experimental and off by default: [mbedtls4.md](mbedtls4.md).** What follows is
how we got there.

mbedTLS 3.6 has no ML-KEM. Options:

| Option | For | Against |
|---|---|---|
| Wait for ML-KEM in mbedTLS 4.x / TF-PSA-Crypto | Upstream, no glue to keep | Not released as of this writing; 4.x is a large upgrade |
| mlkem-native (PQ Code Package) as a PSA driver or a key-share hook | Small, formally verified C, Cortex-M code | We keep the TLS integration ourselves until upstream has it |
| wolfSSL | Has ML-KEM, ML-DSA and X25519MLKEM768 now | Replaces the TLS stack and the altcp glue |

Costs to budget: an ML-KEM-768 public key is 1,184 B and a ciphertext 1,088 B, so the ClientHello
no longer fits one TCP segment; a few KB more heap per handshake; the computation is faster than
an elliptic-curve multiply. Decision after step 2's hardware test, depending on upstream.


**Rule (2026-11-30): ML-KEM only as the hybrid X25519MLKEM768, never alone.** A hybrid shared secret is
as strong as the stronger half, so it holds even if lattices fall: a claimed quantum attack on module
lattices over power-of-two cyclotomic rings (the structure behind ML-KEM and ML-DSA) was announced in
late 2026, unreviewed at the time of writing. The same reason keeps firmware signing on hash-based
schemes (LMS/HSS today, SLH-DSA-SHA2 as the fallback) and off ML-DSA.

**Decision 2026-11-29: wait for upstream, revisit each mbedTLS / TF-PSA-Crypto release.** ML-KEM is not
in a released mbedTLS or TF-PSA-Crypto: the maintainers integrate ML-DSA first (through a PSA driver,
not yet exposed to applications in TF-PSA-Crypto 1.2.0) and plan ML-KEM after it, with no date. Adding
X25519MLKEM768 ourselves means patching the vendored TLS 1.3 key-share code in mbedTLS 3.6 and
keeping that patch; switching to wolfSSL means replacing the TLS stack and the altcp glue. Neither is
worth it before the firmware-signing step below, which is the part that cannot be done late. The
exposure meanwhile: the cloud link (pod to Cloudflare, X25519 today) and the LAN API; both peers
already speak X25519MLKEM768, so the pod is the only side to change. Room for it is there: TLS 1.3
plus everything since leaves about 54 KB of flash in the release build (55.8 KB on 2026-11-30, main
`41370ca8` plus the headroom changes: cold code at `-Os`; CI fails a release under 24 KB, `FLASH_FLOOR_KB`).
Re-check when TF-PSA-Crypto
publishes ML-KEM, or when mlkem-native has a stable release with a Cortex-M backend.

### 4. Firmware signing: hybrid Ed25519 + LMS

The step that cannot be done late. Add `format = 2` to the manifest: the format 1 fields and the
Ed25519 signature unchanged, followed by a post-quantum signature. A pod accepts an update only if
both verify.

Algorithm: LMS (NIST SP 800-208, hash-based, the choice of CNSA 2.0 for firmware). Verification
needs only SHA-256 and little code; mbedTLS 3.6 has an LMS verifier (`MBEDTLS_LMS_C`,
`LMS_SHA256_M32_H10` with `LMOTS_SHA256_N32_W8`, 1,452 B signatures). The cost is on the signing
side: LMS is stateful, a one-time key must never be used twice, so signing runs in one place (the
release CI job) with a persistent counter that is advanced before each signature. H10 gives 1,024
signatures per key: sign one release manifest (the hashes of all assets) per release rather than
each asset, which is one signature per release. ML-DSA-65 (FIPS 204) is stateless but has 3,309 B
signatures, a 1,952 B public key and needs more RAM to verify; keep it for step 5.

Rollout, in the same pattern as format 1:

1. Firmware ships the LMS public key and accepts format 2 (Ed25519 alone still enough).
2. Releases publish both formats for a few releases.
3. The bootloader (ota-fallback.md) verifies both.
4. A later release requires the LMS signature.

Status (2026-11-29): steps 1 and 3 are built; the loader that verifies both shipped in 4.0.9 (#298). Format 2 and its transport are in [firmware-signing.md](firmware-signing.md)
("Format 2"). One signature per asset rather than one per release manifest: the pod checks each
asset on its own (a blob update comes without the firmware), and about seven signatures a release
still gives a release key more than 140 releases. Two-level HSS (RFC 8554 section 6): the
built-in root key signs release keys (1,024 of them), so one root lasts for good and a release key
is replaced, or revoked, without a firmware change; a `.sig2` is 3,100 bytes. The root key in the
repo is the owner's real key (made offline, private half and counter kept offline). Cost: the loader grew by 2.4 KB (20,456 of its 24,576 B); the app
by about 2.8 KB, paid back by moving cold command and setup code to -Os (release build 25,548 B
left, static RAM unchanged). Host side still to do: the SDK, CLI and server send `.sig2` when the
pod lists format 2 support (head in `sig`, the LMS part after the image) and check it; a feature
flag for that is part of the same follow-up.

### 5. Certificates, device identity, bridge pairing

- Certificates and the device identity can move to ML-DSA (or hybrid) once the certificate
  ecosystem settles. A post-quantum chain is several KB; no harvest-now risk, so this waits.
- The bridge pairing is a local link (pod to bridge), so a recorded exchange needs physical
  access. Hybrid X25519 + ML-KEM there when ML-KEM is in the firmware anyway.

### 6. Crypto agility

Every format is versioned (the manifest, pairing, identity records) and every key slot can hold
more than one algorithm, so a later algorithm change is a firmware update, not a new board. The
next board revision should budget flash and SRAM for it.
