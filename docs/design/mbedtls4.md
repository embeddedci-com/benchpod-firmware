# Mbed TLS 4.x on the pod

The pod runs Mbed TLS 4.3.0 with TF-PSA-Crypto 1.3.0 (its submodule, all the cryptography). The 3.6 branch
is maintained until March 2027. ML-KEM ([post-quantum.md](post-quantum.md)) builds on 4.x.

## Configuration and build

- `config/mbedtls_bench_config.h`: TLS and X.509. `config/tf_psa_crypto_bench_config.h`: the cryptography.
- `lib/mbedtls4_gen/`: files Mbed TLS generates and leaves out of its git tags. After a bump run
  `tools/gen_mbedtls4.sh` (Python with jinja2 and jsonschema); `--check` says whether they are current.
- `config/mbedtls/*.h` and `loader/include/`: small headers for what 4.x moved to `mbedtls/private/` and we
  still call: SHA-256 (hashing before the crypto core runs, and in the boot loader), the bignum and EC
  functions behind the PKA (`src/pka_ecc.c`), MD5 (the ESP32-C3 ROM loader). Check them at every bump.

## What differs from 3.6

| Topic | 4.x | What we do |
|---|---|---|
| Start | Parsing a key or certificate fails until `psa_crypto_init()` ran | `mbedtls_crypto_init()` in `main()`, before any task: the hw worker loads the company CA while the net task starts |
| Shared state | Key slots and the random generator are used by every task | Mutexes on FreeRTOS (`config/threading_alt.h`, `src/mbedtls_port.c`) |
| Key slots | An open TLS connection keeps its traffic keys in the key store | The store grows on the heap (`MBEDTLS_PSA_KEY_STORE_DYNAMIC`); a fixed 16 slots refused connections in the host test |
| Session tickets | A TLS 1.3 client always processes a NewSessionTicket, and fails without its handshake state, which we free early | `tls13_skip_session_ticket()` in the read loop. Without it the cloud link closes at the first ticket |
| PKA | `MBEDTLS_ECDSA_VERIFY_ALT` is gone | A linker wrap like the other two. `tools/check_pka_wrap.py` fails the link when a wrapped call is not reached |
| Random numbers | One generator in the PSA core | `psa_generate_random()`; the TRNG feeds it through `mbedtls_platform_get_entropy()` |

`test_lan_tls_resume` and `test_cloud_tls_policy` run real handshakes with the pod's configuration.

## Size

Release build, arm-none-eabi-gcc 15.2.1, 2026-12-31:

| | 3.6.8 | 4.3.0 |
|---|---|---|
| Flash left | 33,856 B | 36,296 B |
| Static RAM used | 569,840 B | 569,432 B |
