# Mbed TLS 4.x on the pod

The pod runs Mbed TLS 4.1.2, the long-term support branch (maintained until March 2029), plus the commits of our fork
(below), with an unchanged TF-PSA-Crypto (its submodule, all the cryptography). The 3.6 branch is maintained until March
2027. We stay on the LTS: security fixes come without other changes. The port also builds on 4.3.0 (fork branch
`embeddedci-4.3.0`).

## Post-quantum key exchange

**Experimental, in every build and off by default.** `lan-tls post-quantum on` on the USB console, or
`{"cmd":"lan_tls","post_quantum":true}` over USB or from the cloud, switches it on for new connections; it is kept in the
policy record. Off, the group is in no list (`bp_conf_groups()`), so a peer's hybrid key share is never read and no
ML-KEM code runs. It stays off by default until someone who knows TLS has reviewed our handshake commit.

Mbed TLS wants a configuration unchanged while a connection uses it. So each connection gets its own copy when it is made,
with the groups of that moment (`bp_conf` in `altcp_mbedtls_state_t`), and the switch never touches an open one. A build
without ML-KEM keeps the saved choice, treats it as off and leaves the option out of the `lan_tls` reply.

On, TLS offers and accepts X25519MLKEM768 first ([RFC 10024](https://www.rfc-editor.org/rfc/rfc10024.html)), on the
LAN and the cloud link. A peer without it gets P-256 as before: a client straight away, a server after a
HelloRetryRequest. `MLKEM=0` builds without it, as do `TLS12=1` and the EMC lab build (`EMI_TEST=1`) by default: no room in flash.

- **The handshake** is our commit on Mbed TLS (fork [embeddedci-com/mbedtls](https://github.com/embeddedci-com/mbedtls)): `library/ssl_tls13_hybrid.c` and about 135 lines at the places
  that decide on groups (`MBEDTLS_SSL_TLS1_3_X25519MLKEM768`). To move to a new release, rebase that commit on
  its tag and run `test_tls_hybrid`. Drop it when upstream has the group.
- **ML-KEM-768** is [mlkem-native](https://github.com/pq-code-package/mlkem-native) 2.1.0 (`lib/mlkem-native`),
  built into `src/mlkem768.c`. Its buffers come from the heap, aligned to 32 bytes: the library requires it, and `heap_4`
  aligns to 8 (`mlkem768_alloc()`). A community driver for TF-PSA-Crypto exists; it
  keeps about 5 KB more on the stack, and the net task has 10 KB in all.

Measured on benchpod-30a9f1 (v3-r2) over the USB network, 2026-12-31, Go client, handshake plus one `status`,
median of 15: P-256 178 ms, X25519MLKEM768 215 ms. 30 hybrid connections, 3 at a time: none failed. The net
task's stack had 6,024 B left. The TLS configuration and connection
state moved from the lwIP heap to the FreeRTOS heap, because 4.x makes them 1 KB bigger: before that, hwe2e's lwIP
peak reached 25,704 B of its 24,576 B limit. Since then the hardware suite passes on a v4 pod with peaks of 21,940
and 20,400 B (4.2.9 there: 22,412 B). With the aligned ML-KEM buffers: 80 tests passed on a second v4 pod, peak 20,340 B, and
the pod answers an invalid ML-KEM or X25519 share with the alert the RFCs require. A certificate made on 3.6.8 is kept by the update. The cloud link through Cloudflare uses the hybrid
too: TLS up in 330 ms, connected after 763 ms (the console logs `[tls] cloud link: key exchange ...`).

On 4.1.2 (benchpod-30a9f1, 2027-01-01): the certificate made on 3.6.8 is kept; off, a client that only has the hybrid is
refused and others get P-256; on, both the LAN and the cloud link use it, also after a restart. Two restarts with three
hybrid LAN connections open while the cloud link connected: nothing refused, at least 102,880 B of heap free. hwe2e, switched
off: 70 passed, 12 skipped, none failed (without the tests that drive pins), lwIP heap peak 20,400 B.

## Configuration and build

- `config/mbedtls_bench_config.h`: TLS and X.509. `config/tf_psa_crypto_bench_config.h`: the cryptography.
- `lib/mbedtls4_gen/`: files Mbed TLS generates and leaves out of its git tags. After a bump run
  `tools/gen_mbedtls4.sh` (Python with jinja2 and jsonschema); `--check` says whether they are current.
- `config/mbedtls/*.h` and `loader/include/`: small headers for what 4.x moved to `mbedtls/private/` and we
  still call: SHA-256 (hashing before the crypto core runs, and in the boot loader), the bignum and EC
  functions behind the PKA (`src/pka_ecc.c`), MD5 (the ESP32-C3 ROM loader). Check them at every bump.

## Our fork

[embeddedci-com/mbedtls](https://github.com/embeddedci-com/mbedtls), branch `embeddedci-<version>`: the release tag
and a few commits. `test_tls_hybrid` has a test for each. For a new release, rebase them on its tag and drop
what it already has.

| Commit | Why |
|---|---|
| Hybrid key exchange X25519MLKEM768 | Not in Mbed TLS yet |
| Alerts for an invalid key share | RFC 8446 and RFC 10024 require `illegal_parameter` for an invalid X25519 or EC share. Mbed TLS sends `handshake_failure` as a client, and nothing as a server |
| [#10579](https://github.com/Mbed-TLS/mbedtls/pull/10579) (open, approved upstream) | A ClientHello with the same extension twice is refused, not parsed twice. Anyone on the LAN can send one |
| [#11126](https://github.com/Mbed-TLS/mbedtls/pull/11126) (open, not reviewed upstream) | A server chain that ends in a certificate of an unknown algorithm no longer fails the handshake: one such certificate from Cloudflare would cut every pod off the cloud |

Open and merged pull requests of both projects were read on 2026-12-31. Of what else touches our code: merged
[TF-PSA-Crypto#960](https://github.com/Mbed-TLS/TF-PSA-Crypto/pull/960) wipes a freed buffer of the ECDSA signature
math, and comes with the next release. The remaining TLS 1.3 ones correct alerts or refuse malformed messages
that already end the connection.

## What differs from 3.6

| Topic | 4.x | What we do |
|---|---|---|
| Start | Parsing a key or certificate fails until `psa_crypto_init()` ran | `mbedtls_crypto_init()` in `main()`, before any task: the hw worker loads the company CA while the net task starts |
| Shared state | Key slots and the random generator are used by every task | Mutexes on FreeRTOS (`config/threading_alt.h`, `src/mbedtls_port.c`) |
| Key slots | An open TLS connection keeps its traffic keys in the key store | The store grows on the heap (`MBEDTLS_PSA_KEY_STORE_DYNAMIC`); a fixed 16 slots refused connections in the host test |
| Session tickets | A TLS 1.3 client always processes a NewSessionTicket, and fails without its handshake state, which we free early | `tls13_skip_session_ticket()` in the read loop. Without it the cloud link closes at the first ticket |
| PKA | `MBEDTLS_ECDSA_VERIFY_ALT` is gone | A linker wrap like the other two. `tools/check_pka_wrap.py` fails the link when a wrapped call is not reached |
| Random numbers | One generator in the PSA core | `psa_generate_random()`; the TRNG feeds it through `mbedtls_platform_get_entropy()` |

`test_lan_tls_resume` and `test_cloud_tls_policy` run real handshakes with the pod's configuration, also with only
X25519MLKEM768 allowed: certificate chain, policy and host name checked, resumption (each resumed connection makes a
new hybrid key exchange) and pairing. `test_tls_hybrid` covers invalid shares and their alerts, and a handshake in
which memory runs out at any point.

## What we can say about it

Switched on, every connection prefers the hybrid, and none requires it: a peer without it still connects with P-256. Resumed
connections are as protected as full ones. Certificates, pairing keys and the device identity are still
classical, so this protects recorded traffic, not against someone who can forge those signatures. Nothing here is
FIPS 140 validated.

## Size

Release build, arm-none-eabi-gcc 15.2.1, 2027-01-01 (first two columns 2026-12-31):

| | 3.6.8 | 4.3.0 | 4.3.0 with ML-KEM | 4.1.2 with ML-KEM and the switch |
|---|---|---|---|---|
| Flash left (floor: 24,576 B) | 33,856 B | 36,296 B | 25,464 B | 24,824 B |
| Static RAM used | 569,840 B | 569,432 B | 569,432 B | 569,448 B |

Merged with main the same day: 22,072 B, under the floor, so the network server, the command dispatch, UDP and a few
handlers went to `-Os` (`COLD_OS_OBJS8`): 25,372 B. On a v4 pod a 1.45 MB capture download stays at 0.53 MB/s and a small
command at 1.6 ms.
