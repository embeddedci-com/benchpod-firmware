# LAN API over TLS (port 8443) and the HTTPS-only setting

Status: shipped (3.9.3: port 8443 with TLS; 4.0.0: HTTPS-only by default; 4.0.1: pairing, see
[lan-pairing.md](lan-pairing.md)). Written 2026-10-16 as a design, on branch `lan-tls`. Motivation: Wi-Fi moves out of the pod into a
separate Ethernet-to-Wi-Fi bridge. The
bridge must only ever carry encrypted traffic. The cloud link already is (TLS + Ed25519 device
key); the LAN JSON/SCPI API on TCP 8080 is plaintext with no authentication. This closes the
plaintext part. It does not add client authentication (see "Not in scope").

**Firmware 4.0.0:** HTTPS-only is on by default (stored as `lan_plain`, 1 = plaintext on, so every
older record means on; the `https_only` byte is kept in step for older firmware), SCPI is off by
default (`scpi_on`, `lan_tls` `"scpi"`, console `lan-tls scpi on|off`, same gate as HTTPS-only),
and the TXT record carries `api=<n>`. With SCPI on, plaintext 8080 takes LAN connections for SCPI
only (a JSON line gets BP0075). The USB network adapter keeps plaintext 8080. See API.md `lan_tls`.

## What the pod does

- A second listener, **TCP 8443**, speaks TLS 1.2 and carries exactly the same protocol as 8080
  (JSON lines, SCPI, the raw DAP/UART/bulk modes). Same 5 connection slots, same LAN policy
  (`off` refuses it on Ethernet/Wi-Fi, `locked` limits it to T0/T1), same USB rules.
- Both listeners are on by default. **HTTPS-only** (default off) turns plaintext 8080 off for the
  external LAN (Ethernet, Wi-Fi): new connections are refused and open ones closed. 8080 keeps
  answering on the USB network adapter, which is physical presence and never crosses the bridge;
  that is also the way back if a TLS client is lost.
- At most **3 TLS sessions at once** (each takes 22,000 B of FreeRTOS heap once open: 16 KB IN
  record buffer, 4 KB OUT, context). Three because the SDK opens a connection per command and keeps
  one for a UART session or a capture, so a UART console, a capture and one command run together.
  A fourth TLS client is refused at accept, and so is any TLS client that would take the heap below
  a floor that keeps the cloud link's room (48 KB, plus 24 KB for the new session). Plaintext slots
  are unaffected. (Firmware 3.9.3 to 3.9.6 allowed 2.)
- mDNS: the `_benchpod._tcp` TXT gains `tls=8443` and `https_only=0|1`. The service port stays
  8080 (old clients). `_scpi-raw` stays on 8080.

### Certificate

- Generated on the pod the first time the TLS listener starts without a stored one (first boot of
  this firmware): ECDSA P-256 key from the TRNG-seeded CTR_DRBG, self-signed X.509 v3 cert,
  SHA-256 signature, random 64-bit serial, subject `CN=benchpod-xxxxxx`, SAN
  `DNS:benchpod-xxxxxx`, `DNS:benchpod-xxxxxx.local` (the mDNS name). Validity 2025-01-01 to
  9999-12-31 (RFC 5280 "no expiry"; the pod has no wall clock). basicConstraints CA:false,
  keyUsage digitalSignature, extKeyUsage serverAuth.
- Replaceable by the user: a PEM private key (EC P-256/P-384 or RSA 2048-4096) plus a PEM
  certificate (optionally followed by its chain). The pod checks that both parse and that the key
  matches the certificate before it stores anything.
- Never replaced on its own while an intact one is stored: when it cannot be used (out of memory, a firmware fault)
  the pod keeps it, runs without LAN TLS and tries again after 5 s, doubling to 5 minutes (`lan_tls_load.h`).
  `lan_tls` reports `kept the stored one, retrying: ...`. Before, such a pod made a new certificate, which broke
  every pin and lost the paired computers.
- Regenerate on request (new key, new cert).
- Stored in **internal config flash**, a new A/B record store (the same power-loss-safe layout as
  the other records) at **0x1E0000 / 0x1E2000** (sectors 112, 113), below the pod policy. The
  persistence area grows by 16 KB: `FLASH_LAYOUT_STORE_BASE` 0x1E4000 -> 0x1E0000, linker FLASH
  912K -> 896K, `OTA_MAX_SIZE` follows. The image is ~560 KB. The record is a small header
  (origin, key length, cert length) followed by the key PEM and the cert PEM, at most 7.5 KB.
  The A/B store gets a variable-length variant for this (the existing records are <= 240 B).
- On a 1 MB part the same 16 KB come off the code area (0x0E0000).

### JSON (LAN, cloud command channel, cloud tunnel)

    {"cmd":"lan_tls"}
      -> {"port":8443,"https_only":false,"sessions":0,"origin":"generated","key":"EC P-256",
          "subject":"CN=benchpod-baea06","san":["benchpod-baea06","benchpod-baea06.local"],
          "not_after":"9999-12-31","sha256":"<64 hex of the DER cert>"}
    {"cmd":"lan_tls","https_only":true|false}   -> same reply
    {"cmd":"lan_tls","regenerate":true}         -> same reply, new cert
    upload: ota_begin/ota_data/ota_end/ota_commit with "target":"tls"; the payload is the PEM
            certificate (chain) followed by the PEM key. ota_end checks it, ota_commit stores it
            and the TLS listener uses it for new connections (open TLS sessions keep the old one).

`status` gains `"lan_tls":{"port":8443,"https_only":false,"sha256":"..."}` and the capability
`lan_tls`. USB console: `lan-tls`, `lan-tls https-only on|off`, `lan-tls regenerate`, and the existing upload
path with target `tls`.

### Who may change what

Reading works from anywhere. Changes (`https_only` on or off, `regenerate`, the upload):

| From | May change |
|---|---|
| USB console, USB network adapter | yes |
| Cloud (command channel, tunnel) | yes (T2: organization owner/admin on the server) |
| LAN over TLS (8443) | no (firmware 3.10.7+; yes in 3.9.3 to 3.10.6) |
| LAN plaintext (8080, Ethernet/Wi-Fi) | no: `lan_tls: change it from the cloud or over USB` |

Firmware 3.9.3 to 3.10.6 let a LAN connection over TLS make these changes and allowed turning
`https_only` on from anywhere. The 2026-11 security review (M10, L14) showed why that was wrong:
8443 has no client authentication, so any LAN host can open a TLS session and swap the
certificate (clients that do not pin it then trust the attacker's) or turn HTTPS-only off, and a
plaintext LAN host could turn it on and cut off every plaintext client. From 3.10.7 only the USB
console, the USB network adapter and the cloud may change them. The USB network adapter counts
because packets for its subnet are only accepted on the USB interface (net_route.h).

The setting lives in the pod policy record (a reserved byte, `https_only`). A record from older
firmware reads as off.

## Clients (CLI, Python SDK, MCP)

- Connection `host` or `host:8080` = **auto**: try TLS on 8443 first; if the port is refused
  (older firmware) and the client has no pin for this host, use plaintext 8080. With a pin, a
  refused or failing TLS connection is an error, never a silent downgrade.
- `host:8443` = TLS only. Any other explicit port = plaintext as given (port forwards).
- `usb` / USB network adapter connections stay plaintext (physical link).
- Trust: trust on first use, pinned by the SHA-256 of the pod's certificate (DER) per address in a
  file the CLI and the SDK share: `~/.config/benchpod/known_pods.json` (the CLI's config dir). A
  mismatch is an error that names both fingerprints and how to accept the new one
  (`benchpod lan-tls trust <host>`). When the CLI or SDK replaces or regenerates the cert itself, it
  updates the pin from the reply. With a CA bundle (`--tls-ca`, `BENCHPOD_TLS_CA`), the client
  verifies chain and host name instead of pinning (for user certificates signed by a company CA).
- A pod that refuses plaintext (https_only) with the client on an explicit `:8080` gets a clear
  error that says to use `host` or `host:8443`.

CLI commands (named like `benchpod lan-policy`):

    benchpod lan-tls [show]                     cert subject, SAN, origin, SHA-256, https-only, port
    benchpod lan-tls set-cert --cert x.pem --key y.key
    benchpod lan-tls regenerate
    benchpod lan-tls https-only on|off
    benchpod lan-tls trust [<host>]                 pin the pod's current cert (after a deliberate change)
    benchpod lan-tls forget [<host>]                drop the pin

SDK: `BenchPod.lan_tls()`, `set_lan_tls_https_only()`, `set_lan_tls_cert()`, `regenerate_lan_tls()`;
TLS transport options `tls=None|True|False`, `tls_ca=`. MCP: `connect` follows the SDK; a `lan_tls`
tool shows and changes the setting.

## Web app

Pod Settings tab: an "HTTPS-only API" switch next to "Network access without sign-in", plus the
certificate fingerprint (read-only). Shown only when the pod advertises `lan_tls`. Driven through
the cloud command channel (`lan_tls`), T2 like `lan_policy`.

## VISA / raw socket

8080 stays the raw-socket port. With HTTPS-only on, raw-socket tools need a TLS wrapper on the
computer, for example `socat TCP-LISTEN:5025,reuseaddr,fork OPENSSL:benchpod-xxxxxx.local:8443,cafile=pod.pem`
with `pod.pem` from `benchpod lan-tls show --pem`.

## Measured on hardware (benchpod-a1f6f2, 2026-10-16)

- Flash 621 KB of 896 KB; static RAM +1.4 KB. Heap per TLS session ~22 KB (187.5 KB free with
  none, 165.5 with one, 143.6 with two); a third is reset.
- Full handshake 0.46 s (EC P-256), 1.07 s (RSA 2048); resumed ~20 ms. Clients open a connection
  per command, so the pod resumes TLS 1.2 sessions (tickets + a 4-entry cache, server side only;
  the cloud client is unchanged) and the CLI and SDK keep the last session per pod. Without it the
  SDK's LA rate e2e failed: the 0.46 s handshake outlasted its pulse train.
- A new certificate is swapped into the open listener (altcp_tls_bp_set_listen_config): closing
  and binding :8443 again fails in lwIP while a connection still has that local port.
- HTTPS-only: plaintext 8080 on Ethernet completes the TCP handshake and is then reset (as LAN
  policy off does), since the check runs at accept.

## Resource budget (design estimate)

- Flash: + mbedTLS server side (ssl_srv), x509write, pk_write, PEM write, ECDSA sign paths.
- RAM: static +~1 KB; heap per TLS session ~25-30 KB, parsed cert + key ~2 KB while listening.
- Handshake CPU on the net task (ECDHE P-256 + ECDSA sign): measure; session tickets if it hurts
  per-command connections.

## Not in scope

- Client authentication (API key or client certificates) on the LAN API. TLS here gives
  confidentiality and integrity against the network path (the bridge), not access control; the
  LAN policy remains the access control.
- TLS 1.3.
