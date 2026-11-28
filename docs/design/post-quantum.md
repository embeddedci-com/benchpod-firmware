# Post-quantum cryptography

Status: plan, first step started (TLS 1.3 as a `TLS13=1` development build). Written against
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
| Cloud link (pod to embeddedci.com, through Cloudflare) | TLS 1.2, ECDHE P-256/P-384, AES-GCM | `cloud_client.c`, mbedTLS 3.6.6 (`config/mbedtls_bench_config.h`) |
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

### 2. Pod: TLS 1.3 (started)

A hybrid key exchange exists only in TLS 1.3, so this comes first. `make -C stm32h563 TLS13=1`
turns on TLS 1.3 next to 1.2, on both the cloud client and the LAN server.

What it takes in mbedTLS 3.6 (all in the `BENCHPOD_TLS13` block of `mbedtls_bench_config.h`):
`MBEDTLS_SSL_PROTO_TLS1_3`, the ephemeral key exchange mode, the PSA crypto core (TLS 1.3 runs its
key exchange and key schedule through PSA; `psa_crypto_init()` now runs in `mbedtls_port_init()`),
HKDF, RSA-PSS (TLS 1.3 signs with PSS when the peer has an RSA certificate) and X25519.

Measured 2026-11-28, dev build (`make -C stm32h563`), "flash left" as the build prints it:

| Build | Flash left | Change | Static RAM (bss) |
|---|---|---|---|
| main `7968bc49` | 67,588 B | | 648,768 B |
| `TLS13=1` | 29,748 B | -37,840 | 650,816 B (+2,048) |
| `TLS13=1` without RSA-PSS | 32,380 B | -35,208 | |
| `TLS13=1` without compatibility mode | 29,996 B | -37,592 | |

Nearly all of it is the PSA core. The release build has about 13 KB more room than the dev build,
so a release with TLS 1.3 would have about 46 KB left, above the 24 KB floor in
[memory-budget.md](memory-budget.md) but with little room for ML-KEM on top. mbedTLS 4.x is
PSA-only, so this cost comes with any future mbedTLS upgrade too.

Still to do before `TLS13=1` can become the default:

- Hardware test: the cloud link negotiates TLS 1.3 through Cloudflare, the LAN API with Python and
  Go clients, both versions still work, heap per session (22 KB under TLS 1.2, see
  `LAN_TLS_MAX_SESSIONS`) and handshake time (cold boot about 2 s today).
- Session resumption: the LAN server's cache and tickets (`lan_tls_resume.c`) are TLS 1.2 code;
  check TLS 1.3 tickets.
- Find flash: candidates are moving cold TLS code (certificate generation, `lan_tls.c` setup) into
  an XIP image, and switching the TLS 1.2 code to PSA (`MBEDTLS_USE_PSA_CRYPTO`) to drop
  duplicated legacy code.

### 3. Pod: ML-KEM (hybrid X25519MLKEM768)

mbedTLS 3.6 has no ML-KEM. Options:

| Option | For | Against |
|---|---|---|
| Wait for ML-KEM in mbedTLS 4.x / TF-PSA-Crypto | Upstream, no glue to keep | Not released as of this writing; 4.x is a large upgrade |
| mlkem-native (PQ Code Package) as a PSA driver or a key-share hook | Small, formally verified C, Cortex-M code | We keep the TLS integration ourselves until upstream has it |
| wolfSSL | Has ML-KEM, ML-DSA and X25519MLKEM768 now | Replaces the TLS stack and the altcp glue |

Costs to budget: an ML-KEM-768 public key is 1,184 B and a ciphertext 1,088 B, so the ClientHello
no longer fits one TCP segment; a few KB more heap per handshake; the computation is faster than
an elliptic-curve multiply. Decision after step 2's hardware test, depending on upstream.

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

### 5. Certificates, device identity, bridge pairing

- Certificates and the device identity can move to ML-DSA (or hybrid) once the certificate
  ecosystem settles. A post-quantum chain is several KB; no harvest-now risk, so this waits.
- The bridge pairing is a local link (pod to bridge), so a recorded exchange needs physical
  access. Hybrid X25519 + ML-KEM there when ML-KEM is in the firmware anyway.

### 6. Crypto agility

Every format is versioned (the manifest, pairing, identity records) and every key slot can hold
more than one algorithm, so a later algorithm change is a firmware update, not a new board. The
next board revision should budget flash and SRAM for it.
