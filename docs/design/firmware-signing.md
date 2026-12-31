# Signed firmware and blobs

Status (firmware 3.7.0): built and released. Firmware 3.6.0 is the first signed release and
ships the enforcement too (`sig_policy`, default `audit`, so nothing is refused until a pod is
moved to `permissive` or `required`); 3.7.0 is signed the same way. See "Built" at the end. Expands option D of
[access-control.md](access-control.md) and adds the rollout order within the access-control work.
Written against firmware 3.5.1 (`bcad10d`).

**Firmware 4.0.0** changes this: the signature policy is always `required`, on every OTA path
(Ethernet, Wi-Fi, the USB network adapter, the cloud), and no command (JSON, console or SCPI)
loosens it; `lan_unsigned` and the console's `lan-ota` are gone, and `dfu` is always allowed:
USB DFU is the way to install self-built firmware. Dev builds also trust the dev key. See
[API.md, `sig_policy`](../API.md#sig_policy--which-firmware-and-blob-updates-the-pod-accepts).

## Why

Every install path checks only a SHA-256 that the same client sends: cloud WS `ota.*`, LAN JSON
`ota_*` on TCP 8080, USB console `upload-*`, and the server's release install
(`api/benchpod_ota.go`). So any LAN host, or anyone who controls the server or an org account,
can install arbitrary firmware (access-control.md F1, F4). That firmware then owns the device
identity key and the cloud link, and it survives any later policy change. Signing is the only
control that covers the LAN and the cloud path at once.

The pod already links Monocypher's RFC 8032 Ed25519 for the device identity
(`device_identity.c`), so a verify costs about a millisecond and almost no flash.

## Hard requirement: backward compatible

- Pods on 3.5.1 and older keep updating from the new server and CLI as they do today.
- New firmware keeps updating from an old server or CLI until a pod is deliberately switched to
  `required`.
- Image bytes do not change: DFU, SWD and old firmware's SHA-256 check see the same file.
- Dev builds, hwe2e and self-built firmware keep a path.

## Format: a detached signed manifest (128 bytes per asset)

Published as `<asset>.sig` next to `bench_pod_stm32.bin`, `blob-gw0.bin`, `blob-gw1.bin` and
`blob-esp.bin`. All fields little-endian.

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `BPSG` |
| 4 | 2 | format = 1 |
| 6 | 1 | target: 0 firmware, 1 gw0, 2 gw1, 3 esp, 6 bridge, 7 gw2, 8 a bridge identity (never an update), 9 xip, 10 xip_prog (same numbering as `ota_target_t`) |
| 7 | 1 | flags (0) |
| 8 | 4 | image size in bytes |
| 12 | 32 | SHA-256 of the image |
| 44 | 4 | version, packed `major<<16 \| minor<<8 \| patch` (gateware: its version) |
| 48 | 4 | release: packed firmware version of the release the asset belongs to (the rollback floor will use it) |
| 52 | 2 | fw_info layout (firmware only, else 0) |
| 54 | 2 | fw_info min_flash_kb (firmware only, else 0) |
| 56 | 8 | key_id: first 8 bytes of SHA-512(public key) (Monocypher already has SHA-512) |
| 64 | 64 | Ed25519 signature over `"benchpod-fw-sign:v1" \|\| 0x00 \|\| bytes 0..63` |

The context string follows the `DEVICE_ID_CTX_*` convention in `device_identity.h`. Binding the
target means a signed gateware blob can never be installed as firmware. Bump `:v1` and `format`
together on any breaking change.

## Format 2: hybrid Ed25519 + HSS/LMS (3,100 bytes per asset)

Published as `<asset>.sig2` next to the format 1 `<asset>.sig`, for a few releases both (a pod
that knows only format 1 refuses format 2: the format field is under the Ed25519 signature).
Plan and reasons: [post-quantum.md](post-quantum.md), step 4.

| Offset | Size | Field |
|---|---|---|
| 0 | 128 | the format 1 manifest above, with format = 2; its Ed25519 signature covers bytes 0..63 as before |
| 128 | 8 | lms_key_id: first 8 bytes of SHA-256(the HSS **root** public key) |
| 136 | 4 | Nspk = 1 (u32 big-endian): two levels |
| 140 | 1,452 | the root's LMS signature over the release key's 56-byte public key |
| 1,592 | 56 | the release (level-1) LMS public key |
| 1,648 | 1,452 | the release key's LMS signature over `"benchpod-fw-sign:v2-lms" \|\| 0x00 \|\| bytes 0..63 \|\| lms_key_id` |

Bytes 136..3,099 are an HSS signature (RFC 8554 section 6, L = 2) under the root's HSS public key.

- Parameters (RFC 8554, NIST SP 800-208): both levels `LMS_SHA256_M32_H10` with
  `LMOTS_SHA256_N32_W8`. The pod verifies with mbedTLS (`MBEDTLS_LMS_C`, verify only), once per
  level: the release key under the root, then the message under the release key. No new crypto
  code. An LMS public key is 56 bytes: type, LMOTS type, the 16-byte identifier I and the 32-byte
  root.
- **Two keys.** The root keys are the trust anchors: `keys/lms-release-N.pub` (and the dev root on
  a non-release build), compiled into the loader and the app, never read from the W25Q. A root key
  signs only release keys: 1,024 of them. A release key signs manifests: 1,024 signatures, about
  140 releases at seven assets a release. So one root lasts for good, and a leaked release key is
  revoked by its id (`sig_lock`, kind `lms-release`) without a firmware or loader change.
- Hybrid: a format 2 manifest passes only if both signatures verify and both keys are built in
  (the Ed25519 key and the HSS root). Format 1 stays accepted until `sig_lock` latches format 2.
- Results use the format 1 words: an unknown root key is `unknown-key`, a bad signature at either
  level (or Nspk not 1) is `signature`, a revoked root or release key is `revoked-key`, a format 2
  manifest without its whole post-quantum part is `format`.

**Transport.** `ota_begin` (LAN, USB, console) and the cloud's `ota.begin` keep their 128-byte
`sig`: for format 2 that is the first 128 bytes. The client sends the remaining 2,972 bytes as data
right after the image (offset = image size), in the same `ota_data` / `ota.data` stream; `size`
and `sha256` stay the image's own. The pod checks Ed25519 at the begin (nothing is staged after a
bad one), then at `ota_end` the image's SHA-256 and both signatures over the whole manifest; a
missing or bad post-quantum part fails the end (`incomplete image: format 2 LMS part missing`,
`signature: signature (the post-quantum part)`). The firmware slot keeps the whole manifest
(`BLOB_EXTRA_MAX` is 3,328 bytes, in the slot's 4 KB header sector), and the loader checks both
signatures again before it installs or restores the image. The Wi-Fi bridge checks its own
images: a release image from bridge 0.1.11 takes only format 2, an older one only format 1, so releases
need both files (`wifi-bridge/docs/SECURITY.md`). The pod's target 6 stays format 1.

**Keys.** LMS is stateful: each signature uses one of a key's 1,024 one-time keys, and signing two
messages with the same one breaks the key. `tools/fwlms.py` keeps a private key (a 32-byte seed
and I, file mode 0600) apart from its counter (`<key>.state`). The signer advances the counter and
syncs it to disk before it makes a signature (a crash can skip a one-time key, never reuse one),
refuses to sign without the state file or past the last one-time key, and checks every signature
before writing it.

- `python3 tools/fwsign.py keygen-lms <root>`: a new root key and `<root>.state`; prints the
  public key (what goes in `keys/lms-release-N.pub`).
- `fwsign.py hss-new-release-key <root> <release>`: a new release key (`<release>`,
  `<release>.state`) and `<release>.cert`, the root's signature over its public key (one of the
  root's one-time keys).
- `fwsign.py sign` and `sign-blobs` with `--lms-key <release>` also write the `.sig2` files (the
  release key with its `.cert` next to it).
- `fwsign.py verify --lms-pub <root public key>` checks a `.sig2`.
- `fwsign.py lms-recover-state <key> --from-releases` works for both: for the root it counts the
  root's signatures over release keys, for a release key its signatures over manifests.
- Dev builds: `make dev-key` also makes the dev root `~/.config/benchpod/fw-signing-dev.lms` (which
  non-release builds trust) and its release key `fw-signing-dev-release.lms` (+ `.cert`). Builds sign
  format 2 only with `SIGN_LMS=1`, so everyday builds do not use up one-time keys.
- Release: two HSS roots, both built into the loader and the app from 4.0.9.
  `keys/lms-release-1.pub` (lms_key_id `b8941b336ef346a2`) certifies the release keys.
  `keys/lms-release-2.pub` (lms_key_id `9b902e4dd4421157`) is the backup: it signs nothing until
  root 1 is lost or must be retired, and it is kept apart from root 1 (another place, another
  secret), so one loss or leak never takes both. If root 1 goes, certify a release key with root 2
  and sign with it: every 4.0.9+ pod installs that, then revoke root 1 (`sig_lock`). A new root 3
  reaches pods through `loader_update` (below). The owner keeps each root offline: its seed is kept in a password manager, and its `.state` counter
  lives only with the private key and is never restored from a backup (a restored older counter
  would reuse one-time keys; rebuild a lost one with `lms-recover-state`). Never commit a private
  key or a `.state` file.

**Workflow.** The root comes out once per release key: `hss-new-release-key` on the offline
machine, then the release key (with its `.state` and `.cert`) signs releases with
`LMS_KEY=<release key> tools/sign_published_release.sh <tag> <ed25519 key>`, which first checks
its counter against what is published (the CI release job keeps signing format 1: a counter
cannot safely live in CI). `fwsign.py pubkey-lms <release key>` shows the one-time keys left; make
the next release key well before it runs out (about every 140 releases), or at once when one may
have leaked, and then revoke the old one's id on pods that lock their policy.

Test vectors: `tools/fwsign.py vectors --format 2` writes `stm32h563/test/vectors/fwsign2_vectors.json`
and `.h` (a fixed test root and release key), kept apart from the format 1 vectors that other
checkers read. `test_fw_sign2` runs them through mbedTLS, a separate RFC 8554 implementation from
the Python signer; `test_ota_pq` runs format 2 through the OTA state machine.

## Locking the signature policy (`sig_lock`)

Two locks for a pod whose owner wants it, both kept in the loader's boot log
(`stm32h563/src/boot_log.h`) and enforced by the loader and the app alike. No network command
undoes them; only the USB console clears them: `sig-lock clear confirm` (the USB serial console, so someone at
the pod; never Ethernet, Wi-Fi, the USB network API or the cloud). It rewrites the boot log like a
compaction, keeping the install state, and a power cut leaves the locks either all there or gone.
A USB DFU install does **not** clear them: the MCU's ROM DFU maps bank 1 only
(`@Internal Flash /0x08000000/128*08Kg`), and the boot log is in bank 2. A chip erase would, but
it also wipes the device identity, certificates and calibration there. The console clear adds no
hole: someone at the pod can already install an unsigned app by DFU, which could erase the log. Not OTP, not config_store: the
records live in the boot log the loader reads.

- **Format 2 required** (record `POLICY`, bit `BL_POLICY_PQ`): `fw_sign` refuses format 1
  manifests for the pod's own targets, so OTA takes only `.sig2` and the loader installs or
  restores only images whose slot holds a format 2 manifest (and the unsigned copy of the running
  firmware the app saved itself before an update, whose sha256 the boot log pins:
  [ota-fallback.md](ota-fallback.md)). The bridge's targets (6, 8) have no
  format 2 and stay format 1. Set only when the running firmware came from a format 2 manifest
  that still verifies (else `force`), so a pod does not lock itself out before `.sig2` releases
  exist.
- **Revoked keys** (records `REVOKE` + `REVOKE_X`, the kind and the 8-byte key id): a manifest
  signed by a revoked Ed25519 key, HSS root or HSS release key is `revoked-key`, for every target but the bridge
  identity certificates (made once in the factory). Only a built-in key (never the last one of
  its kind), or any release key id (kind `lms-release`: those are not built in), at most 8. A firmware still signed by a revoked key no longer installs or restores,
  including the confirmed rollback image: revoke a key after a release signed by another one is
  installed.

The records only ever add a restriction. At boot the loader and the app replay the log and hand
the policy to `fw_sign` (`sig_lock_apply.h`). The app sets them only above a loader that reads
them (`FW_INFO_FLAG_LOADER_POLICY` in the loader's `fw_info`). Commands: JSON `sig_lock` (tier T3,
a `confirm` word; the USB link, a paired LAN computer or the cloud) and the console's `sig-lock`;
`ota_status` reports `sig_policy`.

**Power cuts and locked units.** Automatic compaction refuses to erase a sector
with a signature requirement or revoked key, even when its header is damaged.
The current app and loader both need this protection. Older loaders can still
compact during recovery. Check the loader version during fleet upgrades.
Near capacity, a locked unit continues running its current firmware but refuses
new installs. Schedule physical maintenance before the log fills. Record the
required policy and key IDs, isolate the unit, use the authorized USB policy
clear, restore the restrictions and verify them before reconnecting. A power
cut during an explicit clear requires rechecking all restrictions. USB DFU
remains available for development. See test_boot_log for the capacity tests.

**Recovering an LMS counter.** `fwsign.py lms-recover-state <key> --from-releases` reads `q` from
every published `.sig2` of `embeddedci-com/benchpod-firmware` whose signature by that key (the
root's over a release key, or the release key's over a manifest) verifies, and writes
`max + 1 + 50` into `<key>.state`, never lower than what is there.
`tools/sign_published_release.sh` refuses to sign when the local counter is behind what is
published.

## Pod side

- `sig_verify.c`: key table, `crypto_ed25519_check`, manifest parse. Host-tested with vectors
  produced by the signing tool.
- `ota_begin_target` gets an optional manifest. It checks magic, format, key_id against the
  table, the signature, then that `size`, `sha256` and `target` equal the begin arguments, and for
  firmware that layout and min_flash_kb fit this pod. All of that runs **before staging**, so a
  refusal never touches PSRAM or flash. The existing hash check at `ota_end` and the re-verify
  before the flash write then bind the received bytes to the signed hash. No new code runs over
  the image.
- Transports:
  - WS `ota.begin` and LAN `ota_begin`: new field `"sig":"<b64url>"` (`b64url.c` exists).
    `bp_json_get` and `cl_json_str` look fields up by name, so old firmware ignores it.
  - USB console: `CONSOLE_LINE_MAX` is 128 and `upload-begin` already uses about 95 characters,
    so the 171-character manifest goes on its own lines first: `upload-sig 0 <b64>`,
    `upload-sig 1 <b64>`. `upload-begin` uses it when present. Clients send these only when the
    pod reports `ota_sig`.
- Keys: release builds embed two public keys (current and an offline spare for rotation).
  Builds without `RELEASE=1` also trust a developer key from `make dev-key`
  (`~/.config/benchpod/`), and `make` signs its own output. Release firmware never trusts it.
- Policy, persisted in the config sector:
  - `audit` (the default of the preparation release, not persisted): every image is accepted
    and the result is only reported.
  - `permissive`: unsigned accepted (reported `sig:"none"`), a bad signature always refused.
  - `required`: unsigned refused.
  - **Ratchet:** the cloud and the USB console may set `required`; only the USB console may go
    back to `permissive`. A compromised server or LAN host can therefore never loosen it. The
    LAN cannot change it at all.
  - The default comes from the build: `permissive` in the first release.
- Downgrade guard: fw_info `reserved[0]` bit 0 = "this image verifies signatures". A `required`
  pod refuses firmware without that bit, so installing 3.5.1 cannot silently drop verification.
  Going back on purpose stays possible over USB DFU.
- Reporting: capabilities `ota_sig:1` and `sig_policy`; `ota.status` and the JSON status carry
  the last install's `sig: ok|none|bad` and key_id.
- Blobs in the W25Q: the signature is checked at install time like firmware. Store the manifest
  in the slot header's reserved bytes so the boot loader (shipped in 4.0.9, ota-fallback.md) can check the `fw` slot at boot.

## Firmware 3.10.7: LAN updates, C3 images, rollback floor (security review 2026-11)

- **H3, the LAN needs a signature.** With the defaults (`audit`, LAN `open`) any host on the LAN
  could install any firmware, gateware or C3 image, and that firmware could read the device
  identity key. From 3.10.7 an OTA that arrives over Ethernet or Wi-Fi needs `FW_SIG_OK`
  whatever the policy (`ota_begin_owned_from(..., external_lan, ...)`, decided in
  `command_handler_ota.c` from the connection: LAN source and not the USB link). The USB console,
  the USB network adapter and the cloud keep the policy. Published releases are signed (every
  release since 3.6.0 has `.sig` files for the firmware and all blobs), so updates of released
  firmware are unchanged; only unsigned or developer-signed images from the LAN are refused.
  `lan_unsigned` (policy record byte, `sig_policy` `"lan_unsigned":true`, console `lan-ota any`)
  brings the old behavior back; only the device may turn it on.
  The default signature policy stays `audit`: `permissive` would add nothing against an attacker
  (who sends no signature) and would refuse developer-signed builds on release pods. Making
  `required` the factory default is a product decision (it stops developer builds everywhere
  except through the console's `sig-policy`, up to firmware 3.10.13).
- **M6, C3 images.** `esp` needs `FW_SIG_OK` from every transport, like `bridge`. Gateware is
  covered by the LAN rule; over USB or the cloud it follows the policy, so gateware development
  keeps working. Blobs are still only checked against their header hash when they are loaded:
  the signature is checked once, at install. Re-checking a stored manifest at load time would
  need room for it in the blob slot header (a format change, left for later).
- **M7, rollback floor.** Manifest flag bit 0 (`FW_SIG_FLAG_FLOOR`, `fwsign.py sign --floor`)
  marks a firmware as a floor release. Committing a signed image with it raises the pod's floor
  (policy record bytes 12..15, packed release) to its release; a signed firmware below the floor is
  refused at `ota_begin`. Unsigned images carry no trustworthy version, so the floor does not
  apply to them (the policy and the LAN rule decide). The floor only goes up; the USB console
  clears it (`rollback-floor clear`; from firmware 4.0.0 JSON `sig_policy` `clear_floor` over the USB link). No release sets the flag yet: which release becomes the
  first floor is a release decision (`release-stm32.yml` would pass `--floor` for that tag).
- The policy record keeps its 16 bytes: the new fields live in what were reserved bytes, which
  older firmware keeps as they are when it saves, so a downgrade and an upgrade keep them.

## Compatibility matrix

| Combination | Result |
|---|---|
| Old firmware (<=3.5.1) + new server | `sig` field ignored, install works as today |
| Old firmware + new CLI over USB | no `ota_sig` capability, so no `upload-sig`; works as today |
| New firmware + old server or CLI | no signature: `permissive` accepts, `required` refuses at begin with a clear error (nothing staged, no brick risk) |
| New firmware + tampered image or unknown key | refused at begin in both policies |
| Installing an older release | 3.5.0 and 3.5.1 get `.sig` files afterwards: installable on `permissive`, refused on `required` (no verify bit) |
| USB DFU, SWD | unchanged. `flash-self` checks the signature on the host and accepts developer files by default. Use `--require-signature` for local release images |
| Web app "Upload a file" | optional `.sig` field; without one it works on `permissive` pods only |
| Dev builds, hwe2e | dev key on dev builds; bench pods on release firmware set to `permissive` over USB |

The first update *into* the signing release is installed by the old firmware's code, without a
signature check. That is unavoidable and happens once per pod.

## Keys and CI

- Recommended: the Ed25519 private key in a protected GitHub Environment `release` with the
  owner as required reviewer; the spare key generated offline and kept offline (for example
  1Password), never in CI.
- Stronger option: a cloud key service with Ed25519 (Google Cloud KMS; AWS KMS, to be
  confirmed) reached through GitHub OIDC, so no private key exists in GitHub at all. Worth it if
  the server already lives in that cloud.
- `release-stm32.yml` signs all four assets after the "Checksum" step and uploads `*.sig`.
- Add `.sig` files to the 3.5.0 and 3.5.1 releases afterwards with `gh release upload`. Their
  `release` field is their own version (`tools/sign_published_release.sh`).
- Rotation: a release adds the next key and can drop a revoked one; the pod persists a minimum
  key generation once it boots a release that raises it.

### Rotating an HSS root (4.0.9 on)

The loader checks every install and every rollback with the keys built into it, so a root the
loader does not have signs nothing a pod can install, however many firmware builds carry it. From
4.0.9 a new loader reaches pods without DFU ([`loader_update`](../API.md#loader_update--replace-the-boot-loader),
[ota-fallback.md](ota-fallback.md#loader-update)). Adding root 3 and retiring root 1:

Roots 1 and 2 are both in every 4.0.9+ loader, so losing root 1 needs no loader change: switch to
root 2 and revoke root 1. A loader change is needed only to add a root, for example a new backup
once root 2 is in use:

1. Generate root 3 offline (`fwsign.py keygen-lms`, kept like the other roots) and commit
   `keys/lms-release-3.pub`. Bump `LOADER_VERSION` in `loader/loader.c`. The release built from
   that has roots 1, 2 and 3 in the loader and in the app.
2. Sign that release with a release key certified by a root every pod still has (1 or 2), and
   install it over the air as usual. The app now trusts root 3; the loader on the pods does not
   yet (`sig_lock` shows `"in_loader":false` for it).
3. On each pod, once it is confirmed: `loader_update` with `"confirm":"update-loader"`. The
   loader from step 1 replaces the old one (it has every key the app trusts, its version is
   higher, and it came from the signed release). `sig_lock` then shows `"in_loader":true`.
4. Sign later releases with release keys under root 3. When every pod has the new loader,
   revoke root 1 (`sig_lock` `"revoke":"<root 1 id>","kind":"lms"`): the boot log keeps it, and
   the loader and the app refuse anything under root 1 from then on. A later release may drop
   `lms-release-1.pub`; `loader_update` accepts a loader without a revoked key.

Order matters: never revoke a root before the pod's loader trusts the next one (the last
unrevoked root of a kind cannot be revoked anyway), and never ship a release whose loader lacks a
root the app still trusts (`loader_update` refuses such a loader: `missing-key`).

## Server and CLI

- Server: `FirmwareReleaseWatcher` downloads the `.sig` files and verifies them itself before it
  lists a release as installable (a release without valid signatures stays visible but cannot be
  installed on a `required` pod). `ota.begin` forwards `sig` for firmware and blobs. The web app
  upload takes an optional `.sig`. After a pod reports its first `sig:"ok"` install, the server
  may push `sig_policy required` (org setting, on by default for new orgs).
- CLI: `flash-self` checks the signature before DFU; `install-blobs` and the post-DFU blob
  install send `upload-sig` when the pod has `ota_sig`.
- hwe2e: synthetic OTA images signed with the dev key; a new test for each refusal.

## Implementation order within the access-control work

The principle: **firmware integrity first.** Every other pod-side control (LAN policy, tiers,
TLS-only cloud) is enforced by firmware, so as long as anyone with LAN or cloud access can
replace that firmware, those controls can be removed by whoever they are meant to stop. And an
implant installed before the controls land survives them. Server-only fixes go even earlier
because they cost no firmware release.

| Step | What | Ships as | Needs |
|---|---|---|---|
| 1 | Server role gate: OTA routes and T2/T3 verbs need org owner/admin or a new `benchpod:admin` scope, plus an audit log (access-control.md section 5) | server deploy, days | nothing |
| 2 | Signing infrastructure: format spec + vectors, signing tool, Go verify package, keys, CI signing, `.sig` files added to 3.5.0/3.5.1 | CI + release assets | nothing; runs in parallel with step 1 |
| 3 | Server + CLI forward and check signatures (both are no-ops for old firmware) | server deploy, CLI release | step 2 |
| 4 | **Firmware release N**, commits in this order: (a) command tier table, (b) signature check + policy + ratchet + downgrade bit + `upload-sig`, (c) release builds refuse `cloud_set tls=false` (F2 quick fix), (d) `lan_policy open\|locked\|off`, default `open` | one firmware release | step 3 deployed **before** the tag |
| 5 | Server turns it on: pushes `sig_policy required` to pods after their first verified install, pushes the org's `lan_policy` default, UI toggles | server deploy | step 4 |
| 6 | Bootloader (ota-fallback.md): installed as a signed combined image, then verifies the W25Q `fw` slot manifest at boot | next firmware release | step 4 |
| 7 | WS-auth v2 (`host \|\| nonce`, F2), LAN credential (option B), lease mirroring (F3), rollback floor on the release field | next release(s) | steps 4, 5 |
| 8 | H5 secure boot / RDP for physical attackers; customer-owned signing keys if asked | later | step 6 |

Notes on the order:

- Within release N the tier table comes first because it decides which verbs `sig_policy`,
  `lan_policy` and `cloud_set` belong to (all T3). Signing comes before `lan_policy` because
  `lan_policy` alone leaves the cloud path open (F4), while signing closes both.
- Thanks to the ratchet, enforcement does not need a second firmware release: release N ships
  `permissive`, and the server switches each pod to `required` once that pod has proven it
  accepts signed images. If the verify code had a bug, pods stay `permissive` and keep updating.
- Steps 2 and 3 must be live before step 4 is tagged, so the first verifying firmware already
  receives signed images. Restart the server after tagging so its release list picks up N.
- The bootloader goes after signing so that the one risky combined-image install, and every
  bootloader-driven restore after it, is signed.

## Effort

| Part | Days |
|---|---|
| Spec, signing tool, Go verify package, keys | 2 |
| Release CI + `.sig` files added to old releases | 1 |
| Server (watcher, forward, upload, policy push) | 2 to 3 |
| CLI (`flash-self` check, `upload-sig`) | 2 |
| Firmware (verify, policy, ratchet, console, fw_info bit, host tests) | 4 |
| hwe2e + hardware runs (cloud, LAN, USB; good and bad signatures) | 1 to 2 |
| **Total** | **12 to 14** |

## Open decisions

1. Key storage: GitHub Environment secret (recommended) or a cloud key service.
2. Default `sig_policy required` for existing orgs too, or only new orgs with opt-in for the rest.
3. Self-built firmware over the network: is "set `permissive` over USB once" enough, or should
   users be able to enroll their own public key (over USB only)?
4. Add `.sig` files only to 3.5.0 and 3.5.1 (blobs in the W25Q), or to every 3.x release?

## Built

The preparation (report only) came from branch `fw-signing` in benchpod-firmware,
embeddedci-server and benchpod-cli (hwe2e on `fw-signing-hwe2e` in embeddedci-server); the
enforcement below it from `policy-enforce`. Both are in firmware 3.6.0 and later.

| Step | What | Where |
|---|---|---|
| 1 | Format, `tools/fwsign.py` (keygen, sign, sign-blobs, verify, keys-header, vectors), vectors in `stm32h563/test/vectors/` | firmware |
| 2 | Go verify packages tested against the same vectors | server `internal/fwsign`, CLI `internal/fwsign` |
| 3 | Release key `keys/release-1.pub`, offline spare `keys/release-2.pub`; private seeds in `~/.config/benchpod/release-signing/` on the machine that made them | firmware |
| 4 | `make dev-key`; dev builds trust it and sign `build/*.sig`; `RELEASE=1` builds trust only the release keys | firmware Makefile |
| 5 | Release CI signs when the `release` environment has `FW_SIGNING_KEY`, else publishes unsigned; `tools/sign_published_release.sh <tag> <key> [--upload]` for old releases | firmware CI |
| 6 | Server lists, checks and forwards signatures (only to pods with `ota_sig`), records the pod's result | server |
| 7 | CLI checks `flash-self` and blob signatures and sends `upload-sig` to pods that take it | CLI |
| 8 | Server audit log with a "would deny" flag, nothing enforced | server |
| 9 | `cmd_tier.c`: every JSON verb has a tier, logged with each command | firmware |
| 10 | `fw_sign.c` + OTA: `sig` on `ota_begin`/`ota.begin`, `upload-sig` on USB, results in the status replies, `ota_sig`/`sig_policy` capabilities, fw_info `FW_INFO_FLAG_ENFORCES_SIG` (set from 3.6.0) | firmware |
| 11 | `hwe2e/benchpod_ota_sig_hw_test.go` | server hwe2e |

Enforcement (branch `policy-enforce`, docs/design/policy-commands.md, released in 3.6.0): the persisted
`sig_policy` command (cloud may tighten, USB may set anything, LAN nothing), the fw_info
`FW_INFO_FLAG_ENFORCES_SIG` flag, release CI refusing to publish unsigned, and the server's
"Require signed firmware" org setting that pushes `required` after a pod's first `sig: ok`
install.
