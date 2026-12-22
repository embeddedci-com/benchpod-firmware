# bench-pod-firmware

Firmware and gateware for the **EmbeddedCI BenchPod** — a network-attached
bench instrument that exposes a calibrated DAC/ADC, a logic analyzer, digital
IO, an I²C sensor bench, CAN, and an SWD debug probe over a JSON/SCPI API, on
the LAN and through the EmbeddedCI cloud.

The board ("vbench-pod": analog v3r2 or digital v3r3/v3r4, and the v4 pair digital v3r4 + analog v3r5) is a **two-chip** system:

- An **STM32H563ZIT6** runs the C firmware (FreeRTOS + LwIP): Ethernet + optional
  ESP32-C3 Wi-Fi, a cloud WebSocket control channel + byte-tunnel (TLS), a
  JSON-over-TCP / SCPI command server (also over USB: the pod's USB port is a
  CDC-NCM network adapter next to the USB-CDC console), and an on-pod
  CMSIS-DAP SWD probe.
- A **Lattice iCE40UltraPlus (iCE40UP5K-SG48)** FPGA is an SPI slave to the
  STM32 and owns the timing-critical analog + digital datapath: it drives the
  16-bit serial DAC (DAC8551) and samples the 16-bit serial ADC (MCP33131D-10)
  and the 14-channel logic-analyzer bank, streaming captures into an APS6404L
  PSRAM that the STM32 reads back over its memory-mapped XSPI.

The two chips are joined by an SPI link (SPI1) plus a shared quad bus to the
PSRAM. Analog front-end, power (INA238 + eFuse), I²C mux (TCA9554), and CAN
(FDCAN1 + TCAN1044) are on the STM32 side.

```
bench-pod-firmware/
├── stm32h563/   ← STM32H563 firmware (C, FreeRTOS + LwIP + TinyUSB) — THE firmware
├── ice40/       ← iCE40 gateware (Verilog, IceStorm toolchain) — v2
├── docs/        ← protocol + design docs (API.md, datapath reviews, …)
├── errors/      ← error catalog (catalog.toml is the source; the rest is generated)
├── features/    ← feature map: which firmware and gateware have which feature
├── tools/       ← generators, signing and release scripts
├── esp32-hosted-slave/ ← prebuilt ESP32-C3 esp-hosted image and its build
├── wifi-bridge/ ← ESP32 Ethernet-to-Wi-Fi bridge box for v4 pods (ESP-IDF)
├── motor-emulator/ ← ECP5 motor emulator design
├── sdr-m2-gateware/ ← FPGA gateware for the SDR M.2 card
└── calibration/ ← per-board DAC/ADC cal (measured against a 34401A DMM)
```

> **History:** the original BenchPod ran on an **RP2350** (Raspberry Pi Pico 2)
> with a parallel-ADC "v1" iCE40 gateware. That firmware and the v1 gateware were
> **retired (2026-07-09)**; the STM32H563 port + v2 gateware are the only
> supported build. See the git history and `docs/` for the migration record.

## Firmware — `stm32h563/`

Bare-metal-ish C on **FreeRTOS**, with **LwIP** for networking and **TinyUSB**
for the USB device (the console plus a CDC-NCM network adapter). Highlights:

- **Connectivity.** Ethernet (LAN8742 PHY, DHCP-only) is primary; an on-board
  **ESP32-C3** provides Wi-Fi over `esp-hosted` (SPI4), unified with the eth
  netif (eth-priority). Without Wi-Fi configured, the USB port is a network
  adapter too (a /30 with its own DHCP server), so one cable carries the API. The pod also flashes its own blank C3 over the ROM
  bootloader.
- **Cloud.** A direct **WSS** control channel to the EmbeddedCI server (LwIP
  `altcp_tls` + mbedTLS, server chain verified) carries commands, plus a **byte-tunnel**
  that streams the full capture API (scope / analyzer / flash) through the cloud
  exactly as a local TCP client would.
- **Command API.** JSON-over-TCP (port 8080) and SCPI, dispatched by a
  worker-task transport (`hw_worker` owns command execution + hardware; the net
  task owns LwIP). See [`docs/API.md`](docs/API.md).
- **Instruments.** Calibrated DAC out + ADC read (v2 `dac_out` / `adc_read` / `analog_path`, see [`docs/API.md`](docs/API.md)),
  deep ADC/LA capture to PSRAM, arbitrary DAC replay, I²C sensor emulation +
  logic-analyzer decode, stepper/GPIO, CAN, and a network **CMSIS-DAP** SWD probe
  (`dap.c` + the iCE40 `swd_engine`).
- **OTA.** PSRAM-staged, SHA-256-verified firmware images over WS/LAN
  (`ota.c`) into a W25Q slot; the first-stage loader (`stm32h563/loader/`) installs them and
  rolls back to the previous slot if the new image fails its boot checks
  ([`docs/design/ota-fallback.md`](docs/design/ota-fallback.md)).

Build + flash (needs `arm-none-eabi-gcc`, `dfu-util`):

```
cd stm32h563
make all                       # build .elf/.hex/.bin (~0.5 MB) + build/blobs/
make fetch                     # one-time: fetch the ESP32-C3 esp-hosted slave blob
printf 'dfu\r\n' > <usb-cdc>   # console cmd → ROM DFU  (or hold BOOT0 on a blank board)
make flash-dfu                 # dfu-util writes flash and reboots into the app
benchpod install-blobs --dir build/blobs   # gateware into the W25Q, the ESP32-C3 image into the C3
```

One image fits both the 2 MB STM32H563ZIT6 and the 1 MB ZGT6 (24 KB loader + 872 KB app;
the persistence records sit in the top 128 KB of whichever flash the chip has). The iCE40
gateware images and the ESP32-C3 image are not in the firmware. The gateware lives in slots of
the W25Q config flash (`src/blob_store.h`) and the STM32 reprograms the iCE40 from there
(`flash-ice40`, image swap). The C3 image is not kept on the pod: an update stages it in PSRAM and
writes it straight into the C3 (`src/c3_update.c`), and `src/c3_image.h` records which one the C3
runs. Both go in with `benchpod install-blobs` / `benchpod flash-self` over USB or with any OTA.
`blobs` on the console lists them. Boards without the C3 (digital v3r3 and later) list no `esp`.

### Status LED

The RGB LED next to the iCE40 shows what the pod is doing (`src/status_led.h`):

| LED | Meaning |
|---|---|
| off while booting, then 3 green blinks | booted: the iCE40 and the PSRAM passed the boot self-test |
| solid red | the iCE40 or PSRAM self-test failed, or the pod is in safe mode |
| blinking red | a target-power eFuse reports a fault |
| blue, slow blink (0.5 s on, 0.5 s off) | a firmware or gateware update is staging or verifying |
| blue | a capture, upload or other job on the PSRAM bus is running |
| short cyan flash | a command that drives the pod ran (polled reads such as `status` do not flash) |
| green | target power is on, nothing else running |
| off | idle |

The LED has no diffuser and its red die sits apart from green and blue, so mixed colors other
than cyan show as separate dots: the states use red, green, blue and cyan only.

The STM32 drives the LED through the iCE40, so a pod whose iCE40 never configured stays dark.
`led <colour>` on the console lights one colour for 5 s to check the LED.

## Gateware — `ice40/`

The v2 iCE40 design (`src/top_v2.v`) is the SPI slave that owns the analog +
digital datapath. Two producers (ADC and the 14-ch LA) capture off a shared
trigger into per-stream SPRAM rings, a single 48 MHz DDR writer drains both into
two PSRAM regions, and the STM32 reads the result back over XSPI. A separate
concurrent path shares the PSRAM bus between DAC replay, ADC capture and LA
capture at once. See [`ice40/README.md`](ice40/README.md) (its "Capture datapath" section describes the shipped
design). [`docs/tri-capture-unified-psram.md`](docs/tri-capture-unified-psram.md) is a shelved
alternative.

## Security

The **LAN command API** is encrypted and needs pairing. From firmware 4.0.0 plaintext port 8080
and SCPI are off on Ethernet and Wi-Fi by default and the API is served over TLS on port 8443.
From 4.0.1 a computer must be paired before it may run commands other than reading status (on by
default). The USB
network adapter is the trusted physical channel. Exact rules:
[`docs/API.md` § Security model](docs/API.md#security-model).

The **cloud channel is authenticated and encrypted**: outbound-only TLS with the
server chain verified against ECDSA roots embedded in the firmware (ISRG Root X2 plus fallbacks), and the
pod authenticating itself by Ed25519 challenge–response with a key generated
on-device that never leaves it. LAN and cloud signatures are domain-separated, so a
proof obtained over the LAN cannot be replayed as a cloud login.

Full detail — including the certificate-expiry caveat — is in
[`docs/API.md` § Security model](docs/API.md#security-model).

To report a vulnerability, see [SECURITY.md](SECURITY.md).

## Docs

- [`docs/API.md`](docs/API.md) — the JSON/SCPI command protocol.
- [`ice40/README.md`](ice40/README.md) — the gateware and its capture datapath. [`docs/tri-capture-unified-psram.md`](docs/tri-capture-unified-psram.md) is a shelved design.
- [`docs/dac-control-loop.md`](docs/dac-control-loop.md) — in-fabric DAC closed-loop control.
- [`docs/dap-over-tunnel.md`](docs/dap-over-tunnel.md) — CMSIS-DAP over the cloud tunnel.
- [`docs/usb-serial-interface.md`](docs/usb-serial-interface.md) — the USB CDC-ACM console and the USB network adapter.
- [`docs/solarpanel-simulation.md`](docs/solarpanel-simulation.md) — analog front-end calibration.
