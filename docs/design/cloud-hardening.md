# Cloud hardening: bound login, LAN yields to cloud jobs, company CA and proxy

Status: built and released in firmware 3.6.0 (2026-10-07), with the server and CLI changes.
Firmware 3.7.0 fixed a proxy double free on a failed TLS setup, falls back to the built-in roots
when the stored company CA is damaged, and replies to cloud-made proxy and CA changes before it
reconnects. This was the spec for branch `cloud-hardening` in benchpod-firmware,
embeddedci-server and benchpod-cli, 2026-10-06. Findings F2 and F3 are from [access-control.md](access-control.md).

Every part is backward compatible: a pod only gets a new frame when it advertises the matching
capability, and a server that does not know a new field ignores it.

## 1. Cloud login bound to the server name (F2)

Today the pod signs `benchpod-ws-auth:v1 || 0x00 || nonce`. A LAN attacker who points the pod at
their own host (with a valid certificate for it) can fetch a real challenge for the pod from
embeddedci.com, hand it to the pod, and log in as the pod with the signature.

**v2 message:** `benchpod-ws-auth:v2 || 0x00 || host || 0x00 || nonce`, where `host` is the cloud
host the pod connected to, exactly as stored in its cloud config (lowercase, no port), the same
name it used for SNI and the certificate check.

**Firmware:** signs v2 and adds `&auth=v2` to the WS URL query. Capabilities: `"ws_auth_v2":true`.
Device-identity context constant `DEVICE_ID_CTX_WS_AUTH_V2 "benchpod-ws-auth:v2"`.

**Server:**

- `auth=v2`: rebuild the message with each of the server's own host names and accept if any
  verifies. The names come from config, never from the request (an attacker controls the relayed
  request's Host header): env `BENCHPOD_WS_AUTH_HOSTS` (comma-separated), defaulting to the host of
  `BASE_URL` plus its `www.` / apex twin.
- No `auth` or `auth=v1`: verify v1 as today, unless the device has logged in with v2 before
  (device parameter `ws_auth.v2 = true`, set on the first v2 success). Then refuse: HTTP 401 with
  `this pod logged in with the host-bound signature before; v1 is refused`.
- Audit-log a refused v1 attempt from a v2 device (action `ws_auth`, denied).

**Firmware 3.10.7 (security review 2026-11, L13):** release firmware no longer falls back to v1
after a 401/403 to its v2 login, so a pod that never logged in with v2 cannot be talked into a
v1 signature either. Dev builds keep the fallback for old local servers.

**Also in this release (F2 quick fix):** release firmware refuses `cloud_set` with `tls=false` (and
verification off). Dev builds keep allowing plain ws for local servers.

## 2. LAN yields to cloud jobs (F3)

Always on, no setting. While a cloud consumer (CI run, web UI, SDK) holds the device lease, a LAN
client cannot drive outputs or compete for the hardware.

**Server -> pod frame** (only to pods with `"lease_state":true` in their capabilities):

    {"type":"lease.state","held":true,"holder":"CI: org/repo","expires_in_s":118}
    {"type":"lease.state","held":false}

Sent on acquire, on every renew, on release, and right after a pod (re)connects (current state).
`holder` is a short human label (<= 40 chars, ASCII), never a secret. `expires_in_s` is capped at
600.

**Firmware:**

- Keeps `held` and a local deadline (now + `expires_in_s`). Held ends at `held:false`, at the
  deadline (a vanished server cannot lock the LAN forever), or when the cloud link drops.
- While held, LAN TCP connections may only run *light reads*: tier T0 verbs that are not
  observational (`ping`, `status`, `*_status`, `la_pins`, `identity_public`, `blob_status`,
  `ota_status`, ...). Captures (they own the PSRAM bus), T1, T2 and T3 get
  `busy: a cloud job holds this pod (<holder>, <N> s left)`.
- Pod administration passes the lease (firmware 4.0.2, `CMD_F_ADMIN` in `cmd_table.h`):
  `lan_clients`, `lan_policy` and `lan_tls`, so a computer can be unpaired or paired while a job
  runs. Pairing, the LAN policy tier gate and the handlers' USB-or-cloud check still apply.
- SCPI on the LAN: queries pass, setters get the same busy error.
- The cloud's own connections and the USB console are unaffected. Connections over the USB network
  adapter (firmware 3.9.0) are LAN connections here and are gated like the LAN.
- Capabilities and status: `"lease_state":true`; status also shows `"lease":{"held":..,"holder":..,"left_s":..}`.

## 3. Company CA certificate and HTTP proxy

### Company CA

Corporate TLS-inspecting proxies re-sign HTTPS with a company root. The pod trusts only the
embedded roots (ISRG Root X2, and GTS Root R4 and SSL.com TLS ECC Root CA 2022 as a fallback), so
the cloud link fails there.

- Stored in a new W25Q slot `ca` at 0x180000 (64 KB slot, PEM up to 16 KB), outside the release
  blob list (like the `fw` copy slot). Written with the existing upload path: OTA target `ca`
  (`ota_begin` `"target":"ca"`, WS `ota.begin`; the console's `upload-begin ca <size> <sha256>` until
  firmware 3.9.0, which moved uploads to the JSON API over the USB network adapter). No
  signature needed (it is configuration, not code); T2. Never from the LAN (see "Who may change
  the CA and proxy" below).
- Accepted only if it parses as one or more X.509 CA certificates; refused otherwise.
- Used in addition to the embedded roots (hostname and chain checks stay on).
- The company CA is the one place RSA stays allowed: see "ECDSA-only cloud trust" below.
- JSON `{"cmd":"cloud_ca"}` -> `{"present":true,"certs":[{"subject":"...","sha256":"<hex>"}]}`;
  `{"cmd":"cloud_ca","clear":true}` removes it. Console (up to firmware 3.10.13): `ca` (show), `ca-clear`.
- Takes effect at the next cloud connect (the pod reconnects after a change).

### HTTP proxy

- Config: host, port, optional user/password, stored in a W25Q slot `proxy` at 0x190000 (4 KB).
- JSON `{"cmd":"cloud_proxy"}` -> `{"host":"...","port":3128,"auth":true}` (never the password);
  `{"cmd":"cloud_proxy","set":"proxy.corp:3128","user":"u","password":"p"}`;
  `{"cmd":"cloud_proxy","clear":true}`. Console (up to firmware 3.10.13): `proxy`, `proxy-set <host:port> [user password]`,
  `proxy-clear`. T2 (so a locked LAN refuses it).
- When set, the cloud client opens TCP to the proxy, sends
  `CONNECT <host>:<port> HTTP/1.1` (+ `Proxy-Authorization: Basic` when set), requires a `200`
  reply, then starts TLS over the same connection (lwIP `altcp_tls_wrap`). Both the challenge
  request and the WS go through it.
- Capabilities and status: `"cloud_ca":true`, `"cloud_proxy":true`.

### Who may change the CA and proxy

Like `sig_policy`, only the USB console and the cloud (WS `ota.begin` target `ca`, the cloud
command channel and cloud tunnels) may install or clear the CA or set or clear the proxy, and from
firmware 3.9.0 also a connection over the USB network adapter (physical presence). An Ethernet or
Wi-Fi connection is refused whatever the LAN policy (`open` included), before anything changes:
`cloud_ca: change it from the cloud or over USB` (for `ota_begin` target `ca` and `cloud_ca`
`clear`) and `cloud_proxy: change it from the cloud or over USB` (`set`, `clear`). Firmware before
3.9.0 says `... or the USB console`. Reads (`cloud_ca`, `cloud_proxy` without `set`/`clear`) stay allowed on the LAN.

Why: with both, a LAN attacker can point the pod at their own proxy and present a certificate for
the real server name signed by their own CA. The pod then does a v2 login over the attacker's TLS,
and the attacker relays the challenge and signature to the real server: the host binding of
section 1 no longer helps, even with signatures `required`.

### CLI

`benchpod cloud ca show|set <file.pem>|clear` and `benchpod cloud proxy show|set <host:port>
[--user U --password P]|clear`, over USB (the console, or the USB network adapter on firmware
3.9.0 and later) or the cloud. Over Ethernet or Wi-Fi only `show` works; the pod refuses `set` and
`clear` there. `benchpod usb-bridge` uses this: it sets the pod's proxy to the computer's end of
the USB link, so the pod's cloud connection rides the USB cable.

## 4. ECDSA-only cloud trust (firmware 4.0.10)

The pod's own cloud trust is elliptic-curve only, so an RSA certificate or an RSA CA key can never
stand in for the server. The cloud server's chain is ECDSA from the leaf (P-256) through the Let's
Encrypt intermediate (P-384) to ISRG Root X2 (P-384), and Cloudflare sends its ECDSA certificate
when the client offers ECDSA signature algorithms.

- **Trust anchors** (`cloud_ca.c`, generated by `tools/gen_cloud_ca.sh`): primary ISRG Root X2;
  fallback GTS Root R4 and SSL.com TLS ECC Root CA 2022, loaded only after the primary refused a
  chain ("not trusted"). ISRG Root X1, GTS Root R1 and DigiCert Global Root G2 (all RSA) are gone.
  The script checks each extracted root against a pinned SHA-256 fingerprint and refuses a
  non-EC one.
- **Handshake** (`cloud_tls_policy.c`): the client config for the built-in trust sets a certificate
  verification profile (EC keys on P-256/P-384 only, SHA-256/SHA-384 signatures only, no RSA key of
  any size, checked for every certificate of the chain and the root) and offers only
  `ecdsa_secp256r1_sha256` and `ecdsa_secp384r1_sha384` as signature algorithms. mbedTLS applies both
  to TLS 1.3 and TLS 1.2 (`TLS12=1` builds): the 16-bit values are the same in both protocols.
  `altcp_tls_bp_client_restrict()` (`altcp_tls_mbedtls_bp.c`) applies them to the config.
- **Company CA exception**: when a company CA is installed (`cloud_extras_ca_pem()` returned a
  PEM; `s_conf_company_ca` in `cloud_client.c`), the restriction is not applied at all: mbedTLS's
  default profile and signature algorithms stay, so a TLS-inspecting proxy that re-signs with an RSA
  company CA keeps working. The built-in roots stay in that trust list (they are EC anyway). An HTTP
  proxy without TLS inspection (CONNECT only) does not touch the certificates, so it keeps the
  ECDSA-only rule. The `verify` field of `cloud_set` is ignored (verification is always on); a
  self-hosted server selected with `cloud_set host` is held to the same rule as the cloud: ECDSA
  chain to a built-in root, or a company CA the user installed.
- **Fallback**: a rebuilt config (primary + fallback roots) gets the same restriction. A refused RSA
  chain does not trigger the fallback (no fallback root is RSA, so it could not help).
- **What the user sees**: if the peer sends an RSA certificate (a forged or misconfigured
  server, or a TLS-inspecting proxy whose company CA was not installed), `status` shows `last_error`
  `server sent an RSA certificate: pod trusts ECDSA only`. A server that has only an RSA
  certificate and honors the signature algorithms ends the handshake before sending it, which shows
  as `tls handshake failed` (a server whose certificate is not RSA but fails otherwise keeps
  `tls certificate not trusted (flags 0x...)`). The fix for an inspecting proxy is to install its
  CA (`benchpod cloud ca set`).
- RSA code stays in the build: a company CA may be RSA, and the LAN TLS server accepts a user's RSA
  key. Only the built-in trust no longer uses it.
