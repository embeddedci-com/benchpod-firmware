# Dependencies

Everything the STM32H563 firmware and the iCE40 gateware are built from, where each one is
pinned, and whether Dependabot sees it. Update this file in the same change as a bump.

Dependabot (`.github/dependabot.yml`) checks the git submodules monthly, the workflow actions
weekly and the calibration scripts' Python requirements monthly. It opens security updates on its
own. A submodule bump needs a firmware build, the host tests and a bench run before it merges.

## Firmware libraries (git submodules, seen by Dependabot)

| Library | Path | Pinned at | Notes |
|---|---|---|---|
| STM32H5 HAL | `stm32h563/lib/stm32cube/stm32h5xx_hal_driver` | v1.7.0+18 (`d38485c`) | 17 untagged commits past the one STM32CubeH5 v1.7.0 pins (`56e28db`), for the Ethernet fixes (receive descriptor race, RMII at 10 Mbit/s). Go back to a commit a STM32CubeH5 release pins when one includes them. |
| CMSIS device (STM32H5) | `stm32h563/lib/stm32cube/cmsis_device_h5` | v1.7.0 (`884b8dc`) | The commit STM32CubeH5 v1.7.0 pins. |
| CMSIS core | `stm32h563/lib/stm32cube/cmsis_core` | v5.9.0_20250520 | `Include/` is byte-identical to STM32CubeH5 v1.6.0's and v1.7.0's `Drivers/CMSIS/Include` (Core 5.6). Dependabot ignores it: bump it by hand with the HAL. |
| LAN8742 PHY driver | `stm32h563/lib/stm32cube/stm32-lan8742` | v1.0.4 (`9f365d0`) | The commit STM32CubeH5 v1.6.0 and v1.7.0 pin. |
| mbedTLS | `stm32h563/lib/stm32cube/stm32-mw-mbedtls` | v4.3.0, with its TF-PSA-Crypto 1.3.0 submodule (generated files: `lib/mbedtls4_gen`, `tools/gen_mbedtls4.sh`) | TLS for the cloud link and the LAN TLS server, SHA-256 for OTA and blobs. Upstream `Mbed-TLS/mbedtls` since firmware 4.2.3: ST's package stopped at v3.6.6_20260511, without the 3.6.7 and 3.6.8 security fixes (the path keeps its old name). ST changed nothing we build except code style. The 3.6 branch gets fixes until March 2027. Dependabot follows the default branch, which is 4.x: it ignores this one, so bump it by hand to the newest `mbedtls-3.6.x` tag. |
| mlkem-native | `stm32h563/lib/mlkem-native` | v2.1.0 | ML-KEM-768 for the TLS key exchange (`src/mlkem768.c`). Apache-2.0, ISC or MIT. |
| FreeRTOS kernel | `stm32h563/lib/FreeRTOS-Kernel` | `c47de1b` (main) | Port `GCC/ARM_CM33_NTZ`. |
| lwIP (ST package) | `stm32h563/lib/stm32_mw_lwip` | v2.2.1_20250804 | Patched altcp TLS glue lives in `src/altcp_tls_bp/`. Dependabot ignores it: ST publishes 2.1.x and 2.2.x releases on the same branch, so the newest commit can be a downgrade (`a2e5da4` is 2.1.2). Bump it by hand. v2.2.1_20260817 changes only `system/OS/sys_arch.c`, which we do not build. |
| TinyUSB | `stm32h563/lib/tinyusb` | `55ed782` (master) | CDC + NCM device. |
| scpi-parser | `stm32h563/lib/scpi-parser` | `8866159` | |
| Monocypher | `stm32h563/lib/monocypher` | 4.0.3+ (`ab2b16d`) | Ed25519 firmware and blob signatures. |

Until firmware 3.9.6 the HAL, CMSIS, LAN8742 and mbedTLS came from a separate STM32CubeH5 v1.6.0
checkout (`CUBE=`), which Dependabot could not see. `STM32CUBE=<dir>` still points the build at
another copy laid out like `lib/stm32cube/`.

## Not seen by Dependabot (check by hand)

| What | Pinned in | Pinned at | How to check |
|---|---|---|---|
| ESP32-C3 esp-hosted slave: ESP-IDF image | `stm32h563/Makefile` (`fetch`) | `espressif/idf:release-v5.5@sha256:cb51f786...` | ESP-IDF release notes and security advisories. The image is pinned by digest, so a rebuild is reproducible. |
| ESP32-C3 esp-hosted slave: components | `esp32-hosted-slave/dependencies.lock` | see the lock file | `idf.py update-dependencies` in the pinned image. |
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
