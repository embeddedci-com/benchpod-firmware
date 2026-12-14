# BenchPod Wi-Fi bridge firmware

Firmware for the small Ethernet-to-Wi-Fi box that gives a BenchPod v4 (which has no radio) a
Wi-Fi uplink: an **ESP32-WROOM-32E-N8** with a **LAN8742A** PHY, clipped to the pod, powered from
its USB-A port. The bridge's USB-C is **power only**; everything else goes through the pod.
Hardware and design files live in a private repo.
The board revisions so far (tags `wifi-bridge-rev1`, `wifi-bridge-rev2`) differ only in Ethernet
protection parts: same pins, same firmware, and the firmware cannot tell them apart, so it reports
no hardware revision (`CONFIG_BRIDGE_HW_REV` is empty) until a revision it can identify.

> **Status: build-verified, host-tested, and bench-tested on a first rev 2 board** (2026-10-29/30:
> boot, pairing, Wi-Fi join, OTA relay with cut-off and rollback, PAIR and FACTORY gestures,
> throughput, power). See [`docs/BRINGUP-REV2.md`](docs/BRINGUP-REV2.md) and "What is verified".

## What it does

```
 pod ==RJ45== [LAN8742A]--RMII--[ESP32 EMAC]   l2fwd   [Wi-Fi STA, MAC = pod MAC] ))) AP
                                    |  EtherType 0x88B5: control channel (never forwarded)
                          UART0 -- Tag-Connect TC2030 pads: factory flashing, debug console
 USB-C: 5 V only
```

- **Layer-2 bridge for one MAC.** The source of the first Ethernet frame becomes the pod MAC.
  The Wi-Fi station takes that MAC and joins the stored network, so the router sees the pod
  itself: DHCP, ARP, mDNS and the cloud connection behave as on a wire. Frames to and from any
  other MAC are dropped. After an Ethernet link-down a different device may take over.
- **No IP address, no open ports, no SoftAP.** No esp_netif or lwIP interface exists; frames go
  through the raw Wi-Fi path (`esp_wifi_internal_tx` / `esp_wifi_internal_reg_rxcb`) and the EMAC
  in promiscuous mode.
- **Managed by the pod, over the network.** Once the bridge is flashed, Wi-Fi setup, status and
  firmware updates all go through the control channel on EtherType 0x88B5 (Ethernet side
  only): HELLO every 2 s, STATUS, SCAN, SET_WIFI / CLEAR_WIFI, signed OTA, REBOOT,
  FACTORY_RESET. Spec: [docs/PROTOCOL.md](docs/PROTOCOL.md). The user sets Wi-Fi with the pod's
  `set-wifi` / web Settings, never on the bridge itself.
- **Paired with one pod.** The first pod that pairs is trusted (trust on first use); the key is
  agreed with X25519 and never sent. After that the bridge only obeys requests signed with that
  key (HMAC-SHA256, per-boot nonce, replay counter), and the Wi-Fi passphrase only arrives
  encrypted (XChaCha20). A separate **PAIR button** makes it forget the pod and pair with the next
  one.
- **Robust OTA:** two OTA app slots plus a read-only factory image, signed images only, and a
  trial boot: a new image keeps itself only after it has handled a control request from the
  pod; otherwise it reboots after 120 s and the bootloader returns to the previous image (see
  "Firmware updates").
- **FACTORY button** as the last resort: held 5 s at power-up, the bootloader wipes the
  settings and pairing and boots the factory image, even if both OTA images are broken (see
  "Buttons and recovery").
- **Minimal UART console** on the TC2030 pads, for factory test and debugging (below).
- **Security:** encrypted passphrase storage and secure boot in production builds:
  [docs/SECURITY.md](docs/SECURITY.md).

## Layout

| Path | |
|---|---|
| `components/bridge_core/` | Pure C, no ESP-IDF: protocol codec (`bwp.c`), forwarding rules (`l2fwd.c`), console tokenizer, OTA sequencing, reason mapping (`bridge_util.c`) |
| `main/` | ESP-IDF app: `eth.c` (EMAC + PHY), `wifi.c` (station), `control.c` (0x88B5), `console.c` (UART0 debug), `ota.c`, `creds.c` (NVS), `board.c` (clock, buttons, STATUS pad), `emc_test.c` (EMC test build only) |
| `test/` | Host unit tests for `bridge_core` |
| `tools/bridgectl.py` | Reference control-channel client (Linux raw socket), stands in for the pod during bring-up |
| `build.sh`, `flash.sh` | Build in Docker; flash from the host with an ESP-Prog or Olimex ESP-PROG |
| `bringup.sh` | New boards in one go: builds and flashes the bridge, then a pod build with the bridge client and this image |
| `partitions.csv` | 8 MB: nvs, otadata, phy_init, nvs_keys, factory (2 MB), ota_0 and ota_1 (2.9 MB each); table at 0x10000 |
| `sdkconfig.defaults`, `sdkconfig.defaults.production`, `sdkconfig.defaults.emc` | dev (unlocked), production and EMC test overlays |

## Build

ESP-IDF v5.5 in Docker, the same pinned image as `../esp32-hosted-slave` (`idf-image`, by
digest). Docker is Colima on the Mac.

```sh
./build.sh                # dev build -> build/benchpod-wifi-bridge.bin + .sig (the pod's dev key)
./build.sh production     # secure boot v2 + flash encryption -> build-prod/ (unsigned, see SECURITY.md)
./build.sh emc            # EMC test build -> build-emc/ (development only, see "EMC test build")
./build.sh menuconfig     # any other idf.py command
```

Updates are signed with the **pod's** signing keys: the bridge installs an image only with the
pod's signed manifest (`tools/fwsign.py`, target `bridge`), by one of the pod's release keys
(`stm32h563/keys`) or, in a development build, the pod's developer key
(`~/.config/benchpod/fw-signing-dev.key`, from `make -C ../stm32h563 dev-key`). `build.sh` compiles
those keys in (`main/fw_keys_gen.h`; `RELEASE=1 ./build.sh` leaves the dev key out) and signs a
dev image with the dev key (`build/benchpod-wifi-bridge.bin.sig`, needs `pip3 install
cryptography`). Production builds also use ESP32 secure boot (RSA-3072), see
[docs/SECURITY.md](docs/SECURITY.md).

Build-time options (`idf.py menuconfig` → *BenchPod Wi-Fi bridge*): RMII clock source
(oscillator on GPIO0, or the GPIO17 output option with R15 fitted and X1 not fitted), PHY
address (0), Wi-Fi country (`US`, channels 1-11), HELLO interval, the run-time factory-reset hold
time, and how long a new image waits for the pod before it rolls back. The power-up factory
reset is the bootloader's (`CONFIG_BOOTLOADER_FACTORY_RESET*`, `CONFIG_BOOTLOADER_HOLD_TIME_GPIO`
in `sdkconfig.defaults`).

## Tests

```sh
make -C test                      # C: codec, forwarding/learning rules, tokenizer, OTA sequencing
python3 tools/test_bridgectl.py   # Python client codec against the same example frames
```

## Flash (factory and bench)

The bridge has no USB data and no BOOT/RESET buttons: UART0, EN and GPIO0 are only on the
**Tag-Connect TC2030** pads (J2). J2 follows the Espressif ESP-Prog program header pin order
(1 EN, 2 3V3, 3 TXD0, 4 GND, 5 RXD0, 6 IO0). You need a **Tag-Connect TC2030-IDC** cable (the
legged version: its legs fit the footprint one way only; the red wire is pin 1) and a USB-UART
programmer with DTR/RTS auto-reset, which puts the ESP32 into the ROM loader and back by itself:

- **Espressif ESP-Prog**: plug the IDC into its **PROG** header (not JTAG), pin 1 to pin 1. Power
  the bridge from the ESP-Prog (PROG VDD jumper on 3.3 V) with USB-C unplugged, **or** from USB-C
  with the VDD jumper removed, never both.
- **Olimex ESP-PROG** (CH340, 0.1" header 5V, EN, 3.3V, GND, TX, DCM, RX): wire the IDC to it
  with jumper wires. TX and RX are named from the programmer's side, so they cross. Its 3.3 V
  regulator is always on, so leave 3.3V open and power the bridge from USB-C (plug USB-C in
  before or together with the programmer's USB).

  | IDC pin (J2) | Olimex header |
  |---|---|
  | 1 EN (red wire) | EN |
  | 2 3V3 | not connected |
  | 3 TXD0 | RX |
  | 4 GND | GND |
  | 5 RXD0 | TX |
  | 6 IO0 | DCM |

  On macOS its port is `/dev/cu.wchusbserial<n>` with WCH's driver, `/dev/cu.usbserial-<n>`
  with Apple's. If esptool fails with "Invalid head of packet (serial noise)", use `-b 115200`
  (seen once at 460800 on the bench).

```sh
brew install esptool        # once (or: pip3 install esptool); esptool runs on the host
./build.sh                  # in Docker
./flash.sh                  # finds the programmer's UART port, flashes, opens the log
./flash.sh --erase          # same, but erase everything first (no Wi-Fi settings, no pairing)
./flash.sh -p /dev/cu.usbserial-XXXX1 --no-monitor
```

The ESP-Prog shows up as two ports (an FT2232H). Channel A is JTAG; the UART is channel B, the
second one (`/dev/cu.usbserial-<serial>1` on macOS, `/dev/ttyUSB1` on Linux). `flash.sh` picks
it when the ESP-Prog is the only adapter plugged in; the Olimex's single port likewise. Without `flash.sh`:

```sh
cd build && esptool --chip esp32 -p /dev/cu.usbserial-XXXX1 -b 460800 write_flash @flash_args
```

Offsets: bootloader 0x1000, partition table 0x10000, otadata 0x17000, app 0x20000 (the
**factory** partition). The factory image is written only here and never by OTA, so flash the
release you want users to fall back to. After the factory flash every update goes over the
network into ota_0/ota_1 (below).

Without either programmer, any 3.3 V USB-UART on TXD0/RXD0/GND works for the log. For flashing you
then have to pull IO0 (pad 6) to GND while pulsing EN (pad 1) to GND by hand, because there are
no buttons.

A dev image trusts the pod's release keys and your dev key: a bridge flashed from here accepts
updates from release CI and from any dev build signed with the same dev key.

## New boards: bringup.sh

`bringup.sh` runs the flashing for a new bridge and the pod it goes with, in order. It needs
esptool, dfu-util, Docker and `benchpod` 0.8.3 or later (older versions install the pod's
`bridge` blob without its signature, which the pod refuses):

```sh
./bringup.sh                 # bridge + pod
./bringup.sh bridge          # bridge only: ./build.sh, ./flash.sh --erase
./bringup.sh pod             # pod only: a dev build of ../stm32h563 with this image, then benchpod flash-self
./bringup.sh -n              # print the commands without running them
./bringup.sh pod --connection usb:benchpod-baea06   # pick one of several pods
```

Options: `--no-build` flashes what is already built, `--no-erase` keeps the bridge's settings and
pairing, `-p PORT` picks the programmer port. The pod part needs the bridge build first (its image
goes into the pod's blob slot `bridge`) and sets up what CI sets up for a pod build: the
submodules, the released gateware (`make -C ../ice40 release-images`) and the ESP32-C3 image (if
it is missing it stops and asks for `make -C ../stm32h563 fetch`). It then insists that the pod
build has all four blobs (gw0, gw1, esp, bridge) and flashes with `benchpod flash-self
../stm32h563/build/bench_pod_stm32.bin --blobs-dir ../stm32h563/build/blobs --enter-dfu`, which
writes the firmware over USB DFU and installs the blobs. Release pod firmware has the bridge client
too, and carries the bridge's firmware as a release blob (slot "bridge"), ready for when a bridge
is plugged in.

Wiring for the bridge as in "Flash" above. When it finishes, cable the bridge to the pod's RJ45
and follow the checklist below from step 3.

## Bring-up checklist (first boards)

Nothing below has been tried on hardware yet. Go in order: each step needs the one before. Log
lines are what the firmware prints at 115200 (`./flash.sh --monitor`); the debug console takes
commands on the same port (`help`, `status`). Steps 5-12 use a Linux laptop on the RJ45 as the
"pod" (`tools/bridgectl.py`); step 13 swaps in a real pod.

1. **Power.** USB-C only, no programmer power: 3V3 test pad 3.3 V, about 0.15 A from USB on
   Wi-Fi, 0.2 A under traffic, 0.06 A with Wi-Fi off (no pod).
2. **ROM loader and flash.** `./flash.sh --erase`. If esptool cannot connect: check the pin 1
   orientation of the TC2030, the PROG (not JTAG) header, and that GPIO0 reaches the ROM loader
   (R11 pull-up, R12 470 ohm in series).
3. **Boot.** Expect `bridge: benchpod-wifi-bridge 0.1.0` and
   `ota: running benchpod-wifi-bridge 0.1.0 from factory`. A boot loop or download mode on a
   normal reset means GPIO0 is held low: X1 must be tri-state while OE (GPIO32) is low.
4. **RMII clock and PHY.** Expect `eth: started, bridge MAC …, PHY addr 0`. `EMAC init failed
   (no RMII clock?)` means no 50 MHz on GPIO0: scope PHY_CLKIN and OE (GPIO32 high after boot).
   A PHY timeout means a wrong address (pad MDC/MDIO) or nRST (GPIO4) not released.
5. **Link.** Plug in the laptop: `eth: link up`, RJ45 LEDs on, then `eth: pod MAC learned:
   <laptop MAC>`. `status` on the console shows `ethernet: up` and the `pod-mac`.
6. **Control channel and pairing.** On the laptop: `sudo tools/bridgectl.py -i eth0 hello`
   (HELLO every 2 s, flags without 0x20), then `pair` (`ctl: paired with pod …`), then
   `status`. TP8 stops toggling at 10 Hz once paired.
7. **Wi-Fi join with the pod MAC.** `bridgectl.py -i eth0 set-wifi "<ssid>" "<pass>"`.
   Expect `wifi: station MAC -> <laptop MAC>`, `wifi: state joining`, `wifi: state connected`,
   TP8 high. The router's client list must show the laptop's MAC, not an Espressif one.
8. **Forwarding.** The laptop gets a DHCP lease from the router through the bridge; ping, then
   mDNS (`dns-sd -B _services._dns-sd._udp` or `avahi-browse -a`) to check multicast both ways.
   `status` counters: `wifi_tx` and `eth_tx` climbing, `wifi_tx_err` and `eth_tx_err` near 0.
9. **Throughput.** iperf3 from the laptop to a wired host behind the AP, both directions. The
   target is at least 10 Mbit/s; tune the buffer counts in `sdkconfig.defaults` if it is short.
10. **OTA and rollback.** Bump `PROJECT_VER`, `./build.sh`, `bridgectl.py -i eth0 ota
    build/benchpod-wifi-bridge.bin`. Expect `ota: image verified`, a reboot, `ota: new image
    on trial`, then `ota: new image confirmed by the pod` after the next `bridgectl status`.
    Then repeat without sending anything for 120 s: `rebooting to roll back`, and the old
    version comes back. An image built with a different key must fail with `ota-verify`.
11. **Buttons.** PAIR: `ctl: pairing forgotten`, TP8 at 10 Hz, `bridgectl pair` works again.
    FACTORY held 5 s while running: `creds: Wi-Fi credentials cleared`. FACTORY held while
    plugging in USB-C for 5 s: the bootloader log shows the factory reset, and the bridge
    comes up from `factory`, unpaired, without Wi-Fi.
12. **Recovery paths.** Unplug the cable (`eth: link down`) and plug in a second laptop
    (`pod MAC changed to …`, Wi-Fi restarts with the new MAC). Reboot the AP: the bridge
    reconnects on its own.

13. **With a pod.** Flash the pod firmware (`./bringup.sh pod`, or
    `make -C stm32h563` with the default `WIFI_BRIDGE=1` and `benchpod flash-self`), press PAIR on the bridge (it is paired with the laptop), and cable
    it to the pod. Pod log: `[bridge] Wi-Fi bridge found: …`; the pod's JSON `wifi_status`
    shows `"paired":true`, then `wifi_set` and `wifi_status` (`"via":"wifi-bridge"`), for
    example with `benchpod set-wifi` or the console's `wifi-set` and `wifi-show` (pod firmware
    up to 3.10.13 also had the console's `bridge`). The pod
    gets its DHCP lease, mDNS name and cloud connection over Wi-Fi.

Record results, and anything changed, in this section or in the PR that fixes it.

## Firmware updates

The pod keeps the bridge's firmware in its W25Q blob slot `bridge` (installed like its other
blobs: `blob-bridge.bin` with its signed manifest, OTA target `bridge`). When that image is newer
than what the bridge reports in HELLO, the pod updates the bridge by itself (JSON `{"cmd":"wifi_bridge","action":"update"}` forces it; the console's `bridge update` up to pod firmware 3.10.13): OTA_BEGIN with the manifest (the bridge
checks the Ed25519 signature, target and size, then erases the inactive slot), 1024-byte
OTA_DATA chunks in order (a lost ack is safe to retry, a gap is answered with the expected
offset), OTA_END (SHA-256 against the manifest, the project name and, in production, the secure
boot signature; then the new slot is selected), REBOOT.

```
ota_0 [running, confirmed] --OTA--> ota_1 [new] --reboot--> ota_1 on trial (FLAGS 0x10 in HELLO)
   pod sends any request within 120 s  -> ota_1 confirmed, ota_0 kept as the fallback
   no request (Ethernet or control path broken, crash loop) -> reboot -> bootloader runs ota_0
(the first update after the factory flash goes factory -> ota_0, with the factory image as fallback)
```

A crash or watchdog reset during the trial also falls back, because the bootloader only gives a
pending image one boot. The pod confirms simply by talking to the bridge after the reboot (it
sends STATUS anyway to read the new version); if HELLO still shows the old FW_VERSION, the
update rolled back. The trial timeout is `CONFIG_BRIDGE_CONFIRM_TIMEOUT_S`.

`tools/bridgectl.py -i eth0 ota build/benchpod-wifi-bridge.bin` does the same from a Linux
machine wired to the bridge (it sends `build/benchpod-wifi-bridge.bin.sig` as the manifest). A
version that failed or rolled back is not retried by the pod until it restarts or is forced.

## EMC test build

For the EMC lab (benchpod-compliance `emc/test-plan.md`): a development-only image that runs the
bridge's worst case from boot, with no access point. A shielded chamber has none, and the normal
firmware only transmits while it has joined a network. Like the pod's `EMI_TEST=1` build, it is
never released: `RELEASE=1 ./build.sh emc` and the production overlay (secure boot, flash
encryption) both refuse it. `build.sh` signs it with the developer key only, which release
images do not trust; the manual workflow `sign-bridge-emc.yml` signs it with the release key.
It takes signed updates like a dev image (the pod's release keys and the
dev key), so the pod can put a newer EMC build or the normal firmware on it. After an update it
confirms itself as soon as Ethernet has started and its first frame went out, without waiting
for the pod, so it never rolls back on its own (an image whose Ethernet or radio does not come
up still rolls back after 120 s). It reports its version as `<version>-emc` (`version`, HELLO), and its
signature carries asset version 0, so the pod never installs or replaces it on its own: a bridge
that reports `-emc` is never updated automatically, even when the pod holds a newer release image
(`bridge` shows "no automatic update: the bridge runs an EMC test build"); `bridge update` still
replaces it.

```sh
./build.sh emc                 # -> build-emc/ (sdkconfig.defaults + sdkconfig.defaults.emc)
./flash.sh --emc               # TC2030 pads, as in "Flash"; opens the console
./flash.sh                     # afterwards: back to the normal dev build
```

Without a programmer, through the pod: the pod must run a dev build too if you use a dev-signed
image (release pod firmware refuses it with `unknown-key`; the pod's EMI build, `make EMI_TEST=1`,
is one), and the bridge must be paired with that pod. A bridge that runs a **release** image trusts
only the release keys, so it needs the release-signed EMC image: push a tag
`bridge-emc-<bridge version>-<n>` (for example `bridge-emc-0.1.3-1`), which starts
`.github/workflows/sign-bridge-emc.yml`; a reviewer approves it in the `release` environment. Then
download the artifact `bridge-emc-<version>`. The repo is public, so the artifact is encrypted with
age to the keys in `emc-artifact-recipients.txt`; decrypt it on a machine that holds one (below)
and use that folder instead of `build-emc/blobs`. A
dev-signed image from `./build.sh emc` works only on a bridge that runs a dev image (it trusts the
dev key) and is paired with a pod that trusts the dev key too. The pod's EMI loop keeps it busy, so
`emi stop` on the pod console first and `emi start` after. Put the image into the pod's blob slot
`bridge` and force the update; a release `benchpod flash-self` puts the pod's release firmware and
bridge blob back. The pod confirms the new image by talking to it, and an EMC image also confirms
itself, so either stays after reboots.

```sh
# release-signed image: decrypt the artifact first
age -d -i ~/.config/benchpod/bridge-emc-artifact.agekey bridge-emc.tar.gz.age | tar -xz -C bridge-emc
benchpod install-blobs --dir build-emc/blobs --only bridge --force   # (or bridge-emc) slot "bridge" := EMC build
# pod JSON: {"cmd":"wifi_bridge","action":"update"}, then wifi_status until bridge.fw is 0.1.1-emc
benchpod install-blobs --only bridge --force                        # afterwards: the release blob
# pod JSON: {"cmd":"wifi_bridge","action":"update"} again
```

What it does (`main/emc_test.c`):

- **Radio from boot, no join.** Station mode with the production country code
  (`CONFIG_BRIDGE_COUNTRY`, `US`: channels 1-11) and the PHY init data's power limits, as in
  normal use, so the pre-certified module runs as designed. It sends raw 802.11 data frames with
  `esp_wifi_80211_tx` back to back on one channel: broadcast (no ACKs, no retries), from the
  bridge's own station MAC, 1500 bytes. A full driver queue just waits a tick, so the
  transmitter never idles.
- **Ethernet as in normal use.** EMAC and LAN8742A up, the 50 MHz RMII clock running, the
  control channel answering (HELLO every 2 s, pairing). The pod's other frames, normally bridged,
  go on the air instead: each 802.11 frame carries the newest frame from the pod (its EtherType
  and payload in LLC/SNAP, cut to 1468 bytes). The pod's EMI build streams EtherType 0x88B6 at
  about 20 Mbit/s, more than 1 Mbit/s can carry, so most are skipped
  (`eth_skipped`) and the radio stays busy. Without frames from the pod it sends a generated
  0x88B6 pattern.
- **Defaults:** channel 6, 1 Mbit/s DSSS (the ESP32's highest TX power and longest time on the
  air per frame), power at the module's normal maximum. Build-time: `idf.py menuconfig` →
  *BenchPod Wi-Fi bridge* → `BRIDGE_EMC_CHANNEL`, `BRIDGE_EMC_RATE`, `BRIDGE_EMC_TX_POWER` (only
  shown with `BRIDGE_EMC_TEST`). Run time: the console below.
- **Recovers by itself.** A radio that sent nothing for 10 s is restarted; after 3 restarts in a
  row that did not help, the bridge reboots. STATUS tells the pod why the bridge last booted and
  what the radio does (`BWP_T_RESET`, `BWP_T_EMC`), so the pod's EMI build logs a bridge restart
  with its reason and counts a radio that is not transmitting as a failure (LED).
- **Power never above the normal maximum.** The cap starts at what the radio has after start
  (the same as in production, which never changes it) and `emc power` can only lower it.

Seeing it run without a shell: TP8 (the board has no LEDs) shows the state, the console on the
TC2030 pads prints a line every 5 s, and the pod's `bridge` shows the counts in its STATUS
fields: `channel` is the transmit channel, `wifi_tx` frames sent, `err` failed sends, `wifi_rx`
sent frames that carried the pod's frames, `dropped` the pod's frames skipped.

| TP8 | Meaning |
|---|---|
| 3 pulses (100 ms) every second | transmitting the pod's frames |
| 2 pulses every second | transmitting the pattern (no frames from the pod in the last second) |
| 1 pulse every second | stopped (`emc stop`) |
| 5 Hz square wave | not transmitting: radio did not start or every send fails (see the console) |
| 10 Hz square wave | a button acted (PAIR, FACTORY), as in the normal build |

```
I (90717) emc: TX ch 6 1m 19.50 dBm | 74 frames/s, air 91% | eth rx 42791, on air 1967, pattern 4902, busy 90004, err 0
> emc
emc: pod frames
emc-radio: channel 6, rate 1m, power 19.50 dBm (maximum 19.50), country US
emc-air: 92% of the time since boot (estimate, without gaps)
emc-counters: sent=6502 sent_eth=1600 sent_pattern=4902 eth_rx=34694 eth_skipped=33092 busy=85099 errors=0
OK
```

(Bench, 2026-11-03: the pod's EMI build streaming 20 Mbit/s, about 1650 frames/s, of which
the radio carries about 75 at 1 Mbit/s.) `air` is the time on the air from the frame sizes and
the rate (preamble included, inter-frame gaps not), so it can read a little high, and above
100 % in the first report after boot, while the driver's queue fills; use a spectrum analyser in
zero span for the real duty cycle. `busy` counts sends
the driver's full queue refused (normal); `err` other failures.

| Command | |
|---|---|
| `emc` | state, channel, rate, power, counters (also at the end of `status`) |
| `emc stop`, `emc start` | stop and resume transmitting (Ethernet keeps running) |
| `emc channel <n>` | the country's channels only |
| `emc rate <name>` | `1m 2m 5.5m 11m` (DSSS, long preamble), `2ms 5.5ms 11ms` (short), `6m 9m 12m 18m 24m 36m 48m 54m` (OFDM), `mcs0`-`mcs7` (HT20, long GI); restarts the radio |
| `emc power max` or `emc power <dBm>` | power cap in 0.25 dB steps, from 2 dBm up to the maximum; the driver rounds to its steps |

Not used: Espressif's certification test mode (`esp_phy_cert_test.h`, `esp_phy_wifi_tx`; ESP-IDF
v5.5 supports it on the ESP32). It replaces the Wi-Fi driver with a PHY test mode, so it cannot
send the pod's frames, and it sets channel and power outside the driver's country checks.

Limits: the radio is not on a live link, so it does not show receive behaviour (EN 301 489
immunity judges the radio by a live link; for that the lab needs an access point and the normal
firmware). Build-verified only: not yet run on a bridge.

## Buttons and recovery

Two buttons, so pairing a new pod can never wipe settings by accident:

| Button | Gesture | Done by | Effect |
|---|---|---|---|
| PAIR (GPIO35) | a press | app (`main/board.c`) | Forgets the paired pod; the next pod that sends PAIR is trusted. Wi-Fi settings stay. TP8 toggles at 10 Hz until a pod pairs. For "new or replaced pod". |
| FACTORY (SW3, GPIO34) | hold 5 s **while running** | app (`main/board.c`) | Clears the Wi-Fi credentials, keeps the pairing and the firmware, no reboot. TP8 toggles at 10 Hz from 1 s of holding until 2 s after the clear. For "wrong network / moved house". |
| FACTORY (SW3, GPIO34) | hold while **powering up** (plug in USB-C, keep holding 5 s) | bootloader (`CONFIG_BOOTLOADER_FACTORY_RESET`) | Erases `nvs` (Wi-Fi credentials **and pairing**) and `otadata`, then boots the **factory** image. Works when both OTA images are broken, as long as the bootloader and the factory image are intact. |

Pairing in normal use needs no button: plug the bridge into the pod and the pod pairs on first
contact. Press PAIR only when the bridge should obey a different pod (the old one is gone or
broken); the new pod then pairs on its next HELLO. The FACTORY_RESET control message and the
console `factory-reset` also clear the pairing; `clear-wifi` and the running FACTORY gesture do
not.

Recovery flow when the bridge stops working (no HELLO, no Wi-Fi):

1. Power-cycle it (the pod can switch its USB-A port). A broken new image rolls back by itself.
2. Still dead: hold FACTORY, plug in power, keep holding 5 s, release. The bridge boots the
   factory firmware with no Wi-Fi settings and no pairing; the pod sees HELLO without the paired
   flag.
3. The pod pairs again on its own (first contact). Set Wi-Fi again from the pod (`set-wifi` /
   Settings). The pod then offers the current bridge firmware, which goes into ota_0 as a
   normal, rollback-protected update.

Notes: the bootloader samples FACTORY on every boot, so holding it through a software reboot
also triggers it. The board has no LEDs, so the user gets no feedback on the bridge itself: the
pod shows the result (old firmware version, not paired, no Wi-Fi), and TP8 shows it to a scope. GPIO34 is input-only with no internal pull: the bootloader's pull-up
call does nothing there and R20 (10k to 3V3) keeps the line high; an open or missing R20 would
read low at every boot and reset the bridge each time, so check R20 in production test. PAIR
(GPIO35) is also input-only and relies on R41; C27 debounces it, and the firmware needs it low
for 50 ms. A stuck-low PAIR would unpair once per press-and-release cycle, never in a loop.

## Pins

| Function | GPIO | Notes |
|---|---|---|
| RMII TXD0/TXD1/TX_EN | 19/22/21 | fixed |
| RMII RXD0/RXD1/CRS_DV | 25/26/27 | fixed |
| RMII REF_CLK in | 0 | from X1; also the boot strap (R11 pulls it high while X1 is off) |
| Oscillator OE | 32 | pulled down; firmware enables it before the EMAC starts |
| PHY nRST | 4 | pulled down; released by the driver after the clock runs |
| MDC / MDIO | 23 / 18 | PHY address 0 |
| STATUS test pad TP8 | 13 | output, see "STATUS test pad" |
| unused | 14, 33 | no LEDs on the board (Ethernet link/activity: the RJ45's own LEDs) |
| FACTORY button | 34 | active low, external pull-up R20; hold 5 s running (Wi-Fi) or at power-up (factory image) |
| PAIR button | 35 | active low, external pull-up R41 + 100 nF C27; a press forgets the paired pod |
| UART0 TX / RX | 1 / 3 | TC2030 pads only (with EN, BOOT = GPIO0, 3V3, GND) |
| Alternative clock out | 17 | only with R15 fitted and X1 not fitted |

Before every reboot the firmware stops the oscillator and holds the PHY in reset, so GPIO0 reads
high if the straps are sampled again.

## STATUS test pad (TP8, GPIO13)

The board has no status LEDs (Ethernet link and activity are on the RJ45). GPIO13 drives test
pad TP8 for a scope or logic analyser; the first matching row wins:

| TP8 | Meaning |
|---|---|
| 10 Hz square wave | a button acted (2 s after a PAIR press or a FACTORY Wi-Fi clear), FACTORY held for more than 1 s, or not paired (waiting for a pod's PAIR) |
| 2 Hz square wave | OTA transfer in progress |
| high | Wi-Fi connected |
| 1 Hz, 50 % | joining |
| 1 Hz, 10 % (100 ms high) | wrong passphrase or SSID not found, retrying |
| 100 ms high every 2 s | credentials stored, waiting for the first frame from the pod |
| low | no Wi-Fi credentials (or the app is not running) |

## Debug console (UART0 on the TC2030 pads, 115200 8N1)

For factory test and debugging, not for users: they configure Wi-Fi through the pod. Line-based;
every command ends with `OK` or `ERR <message>`, data lines first. Quote values with spaces
(`"my network"`). `log off` hides log lines and `echo off` the character echo, for a factory
test script.

```
> version
benchpod-wifi-bridge 0.1.0 hw A
OK
> status
state: connected
ssid: lab net
channel: 6
rssi: -58
bssid: 60:00:00:00:00:01
ethernet: up
pod-mac: 00:80:e1:12:34:56
bridge-mac: 24:0a:c4:00:00:03
ota: idle
paired: yes
image: confirmed
uptime: 125
counters: eth_rx=812 wifi_tx=790 wifi_tx_err=0 wifi_rx=1204 eth_tx=1150 eth_tx_err=0 dropped=76
OK
```

Commands: `help`, `version`, `status`, `scan`, `set-wifi <ssid> [passphrase]` and `clear-wifi`
(bench bring-up without a pod), `unpair` (same as the PAIR button), `reboot`, `factory-reset`,
`identity` (the identity key and whether a certificate is stored, 0.1.3+), `id-cert <256 hex
digits>` (store the identity certificate, checked first; [docs/SECURITY.md](docs/SECURITY.md),
Bridge identity), `log on|off`, `echo on|off`. The console is not subject to pairing: it is on the internal pads. There is
no firmware update over the console: updates are network-only, and the pads plus esptool are the
factory path.

## Control protocol

[docs/PROTOCOL.md](docs/PROTOCOL.md): frame layout, TLVs, states, result codes, every message,
example frames, and what the pod needs to implement. From a Linux laptop wired to the bridge:

```sh
sudo tools/bridgectl.py -i eth0 pair      # first contact (or after PAIR was pressed)
sudo tools/bridgectl.py -i eth0 status    # signed with the key kept in ~/.config/benchpod-bridge/
sudo tools/bridgectl.py -i eth0 set-wifi "lab net" "correct horse battery"
sudo tools/bridgectl.py -i eth0 ota build/benchpod-wifi-bridge.bin
```

## What is verified

| | Status |
|---|---|
| Builds with ESP-IDF v5.5 (pinned image), no warnings in our code | yes: app 0xB1000 bytes (35% of the 2 MB factory slot), IRAM 78%, DRAM 21% static |
| Production overlay (secure boot v2, flash encryption, NVS encryption) builds; bootloader fits before 0x10000 | yes (bootloader 0xC000 with the factory-reset code, 0x3000 to spare) |
| Protocol codec, forwarding and learning rules, tokenizer, OTA sequencing, image check, pairing state machine, request signing (HMAC-SHA256 against RFC 4231 vectors, tampering, replay, reboot, rotation) | host tests (`make -C test`, 297 checks, ASan/UBSan) |
| Python client codec and signing match the C encoder byte for byte | `tools/test_bridgectl.py` |
| RMII clock and PHY bring-up, link, forwarding, Wi-Fi join, throughput, OTA relay with cut-off and rollback, the PAIR button and both FACTORY gestures (bootloader factory reset included), pairing with a real pod | yes, on a rev 2 board with a pod (results in [`docs/BRINGUP-REV2.md`](docs/BRINGUP-REV2.md)) |
| Not recorded there: OTA signature check on a production image, multicast (mDNS) delivery through the station, console on the TC2030 pads, TP8 patterns | **not tested** |
| eFuse flows (secure boot, flash encryption): irreversible, try on a sacrificial board | **not tested** |
| EMC test build (`./build.sh emc`) builds; the production overlay and `RELEASE=1` refuse it; dev and production images unchanged apart from line numbers in `ESP_ERROR_CHECK` | yes (build only) |
| EMC test build on a bridge (rev 2, 2026-11-03): round trip through the pod (EMC to normal, normal to EMC, reboot stays EMC, EMC to normal), the EMC image confirming itself 2 s after boot, TC2030 flash into factory, continuous TX (about 75 frames/s at 1 Mbit/s, 92 % air estimate, 0 errors), the pod's 20 Mbit/s 0x88B6 frames on the air, channel/rate/power/stop/start (channel 13 refused under US, power capped at 19.5 dBm) | yes, from the counters; not yet seen on a spectrum analyser; TP8 not probed |

Things to watch at bring-up:

- **EMAC init needs the clock.** `esp_eth_mac_new_esp32` fails ("EMAC init failed (no RMII
  clock?)") if X1 does not run: check OE on GPIO32 and that X1 is a tri-state part.
- **PHY address and strap.** The LAN8742A must come up in REF_CLK In mode (nINTSEL high, R29).
- **Multicast through the station.** mDNS discovery of the pod over Wi-Fi depends on the AP
  delivering group frames to the station and the driver passing them up the raw rx path.
- **Throughput.** The target is >= 10 Mbit/s; buffer counts in `sdkconfig.defaults` follow
  ESP-IDF's iperf example, untuned. `esp_eth_transmit` is serialised by a mutex shared by the
  Wi-Fi rx path and the control task.
- **Scan while connected** drops traffic briefly while the radio leaves the channel.

## Credits

Written for this project; no code copied. The raw-frame approach (registering a station rx
callback with `esp_wifi_internal_reg_rxcb` and transmitting with `esp_wifi_internal_tx`) follows
ESP-IDF's former `examples/ethernet/eth2ap` example and Espressif's
[esp-iot-bridge](https://github.com/espressif/esp-iot-bridge) (both Apache-2.0), which were used as
references for the API calls only. ESP-IDF itself is Apache-2.0.
