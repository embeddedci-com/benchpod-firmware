# Dependencies

Everything the STM32H563 firmware and the iCE40 gateware are built from, where each one is
pinned, and whether Dependabot sees it. Update this file in the same change as a bump.

Dependabot (`.github/dependabot.yml`) checks the git submodules monthly, the workflow actions
weekly and the calibration scripts' Python requirements monthly. It opens security updates on its
own. A submodule bump needs a firmware build, the host tests and a bench run before it merges.

Pin releases, not the newest commit: Dependabot follows a library's main branch, so before taking its
PR look for a release tag and pin that (the newest patch of the LTS line where we follow one). The HAL is the
exception, see its row.

## Firmware libraries (git submodules, seen by Dependabot)

| Library | Path | Pinned at | Notes |
|---|---|---|---|
| STM32H5 HAL | `stm32h563/lib/stm32cube/stm32h5xx_hal_driver` | v1.7.0+19 (`0970b7c`) | 18 untagged commits past the one STM32CubeH5 v1.7.0 pins (`56e28db`), for the Ethernet fixes (receive descriptor race, RMII at 10 Mbit/s). Go back to a commit a STM32CubeH5 release pins when one includes them. |
| CMSIS device (STM32H5) | `stm32h563/lib/stm32cube/cmsis_device_h5` | v1.7.0 (`884b8dc`) | The commit STM32CubeH5 v1.7.0 pins. |
| CMSIS core | `stm32h563/lib/stm32cube/cmsis_core` | v5.9.0_20250520 | `Include/` is byte-identical to STM32CubeH5 v1.6.0's and v1.7.0's `Drivers/CMSIS/Include` (Core 5.6). Dependabot ignores it: bump it by hand with the HAL. |
| LAN8742 PHY driver | `stm32h563/lib/stm32cube/stm32-lan8742` | v1.0.4 (`9f365d0`) | The commit STM32CubeH5 v1.6.0 and v1.7.0 pin. |
| Mbed TLS | `stm32h563/lib/stm32cube/stm32-mw-mbedtls` | v4.1.2 (LTS until March 2029) plus our commits: our fork [embeddedci-com/mbedtls](https://github.com/embeddedci-com/mbedtls), branch `embeddedci-4.1.2`. TF-PSA-Crypto is its unchanged submodule | TLS for the cloud link and the LAN TLS server, SHA-256 for OTA and blobs. What they do: [mbedtls4.md](design/mbedtls4.md). Dependabot ignores this one. For a new 4.1.x: rebase them on its tag as `embeddedci-<version>`, run `stm32h563/tools/gen_mbedtls4.sh` and the host tests, then bench it. |
| mlkem-native | `stm32h563/lib/mlkem-native` | v2.1.0 | ML-KEM-768 for the TLS key exchange (`src/mlkem768.c`). Apache-2.0, ISC or MIT. |
| FreeRTOS kernel | `stm32h563/lib/FreeRTOS-Kernel` | V11.3.4 | Port `GCC/ARM_CM33_NTZ`. The newest release of the 11.3 line. FreeRTOS LTS 202604 (until April 2028) is on that line too; its latest patch pins V11.3.1, older than the fixes here. |
| lwIP (ST package) | `stm32h563/lib/stm32_mw_lwip` | v2.2.1_20260817 | Patched altcp TLS glue lives in `src/altcp_tls_bp/`. Dependabot ignores it: ST publishes 2.1.x and 2.2.x releases on the same branch, so the newest commit can be a downgrade (`a2e5da4` is 2.1.2). Bump it by hand. |
| TinyUSB | `stm32h563/lib/tinyusb` | 0.22.0 | CDC + NCM device; host with CDC, MSC and HID. |
| scpi-parser | `stm32h563/lib/scpi-parser` | v3.0.0 | Options in the Makefile's `DEFS` (`SCPI_LINE_ENDING`, `USE_UNITS_*`): the library and our code need the same ones. |
| Monocypher | `stm32h563/lib/monocypher` | 4.0.3 | Ed25519 firmware and blob signatures. |

Until firmware 3.9.6 the HAL, CMSIS, LAN8742 and mbedTLS came from a separate STM32CubeH5 v1.6.0
checkout (`CUBE=`), which Dependabot could not see. `STM32CUBE=<dir>` still points the build at
another copy laid out like `lib/stm32cube/`.

## Not seen by Dependabot (check by hand)

| What | Pinned in | Pinned at | How to check |
|---|---|---|---|
| ESP-IDF image: ESP32-C3 slave and Wi-Fi bridge | `esp32-hosted-slave/idf-image`, `wifi-bridge/idf-image` (keep them the same), and `idf: version:` in both `dependencies.lock` files | `espressif/idf:v5.5.7@sha256:aa17bee0...` | ESP-IDF release notes and security advisories. Pin a release tag by digest, not the moving `release-v5.5`: that one is a snapshot between two releases and still calls itself the older one. Bump `PROJECT_VER` in `wifi-bridge/CMakeLists.txt` in the same change. |
| ESP32-C3 esp-hosted slave: components | `esp32-hosted-slave/dependencies.lock` | see the lock file | `idf.py update-dependencies` in the pinned image. |
| ESP32-C3 esp-hosted slave: `esp_hosted` | `esp32-hosted-slave/build.sh` | 2.12.9 | Espressif's component registry. The wire headers in `stm32h563/lib/esp_hosted` come from the same version. 3.x is a rewrite that Espressif does not support with a host older than 3.x: treat it as a port with a bench test, not a version bump. |
| Wi-Fi bridge: components | `wifi-bridge/dependencies.lock` | mdns 1.16.0 | `idf.py update-dependencies` in the pinned image. |
| ESP32-C3 slave image | `esp32-hosted-slave/prebuilt/*.sha256` | the hash of the last build | Rebuild with `make -C stm32h563 fetch` after either row above changes. |
| ARM GCC (CI, release) | `.github/workflows/stm32-build.yml`, `release-stm32.yml` | 13.3.Rel1 | Arm GNU Toolchain releases. |
| OSS CAD Suite (yosys, nextpnr) | `.github/workflows/test.yml`, `ice40-seed-sweep.yml` | 2026-11-14 (Yosys 0.71+34) | Local iCE40 builds use Homebrew Yosys 0.71 and nextpnr-ice40 0.10. Keep ABC9 and sweep all three images locally and on Linux before updating either tool. |

## Open

Nothing pending. Firmware 3.10.0 moved to STM32CubeH5 v1.7.0's components (HAL, CMSIS device,
mbedTLS 3.6.6); the HAL has since moved past it (see the table). The v1.7.0 HAL changes for the H563 are new flash lock functions, RCC, UART and RNG
additions, and Ethernet fixes for PTP and L3 filters (neither used); the Ethernet init, start and
transmit paths are the same as v1.6.0.

## RAM and flash

How full each memory pool gets and where to find room: [design/memory-budget.md](design/memory-budget.md).
