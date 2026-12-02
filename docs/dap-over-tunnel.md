# CMSIS-DAP over the cloud tunnel (fast SWD/flash over the internet)

## Problem (the retired per-bit path)

The original flash/debug path tunnelled OpenOCD `remote_bitbang` over TCP: the
host (OpenOCD) emitted **one command byte per SWCLK edge** and **blocked on every
`c` sample** to read the SWD `ACK` before deciding the next bit. Each of those
read-backs was a full internet round-trip. Over a 30–100 ms link a single 32-bit
transfer cost several RTTs, so flashing tens of KB was effectively unusable. That
`swd_start` path has since been **retired** in favour of the CMSIS-DAP transport
described below.

Batching the *bytes* doesn't help: the round-trips are data-dependent (OpenOCD
must see each ACK), so the bits and the decisions both have to cross the wire.

## Fix: raise the protocol boundary to the DAP transfer

Stop shipping wire bits. Ship **DAP transfers**, and execute the SWD line
protocol — including ACK/WAIT retries — **on the pod**, microseconds from the
pins. The host batches a list of transfers; the pod runs them all locally and
returns one response. That is exactly what **CMSIS-DAP** is (`DAP_Transfer` /
`DAP_TransferBlock`), so we make the pod a real CMSIS-DAP probe and let pyOCD
drive it. pyOCD brings every vendor's flash algorithm (via CMSIS-Packs), so
multi-vendor support comes for free and lives *above* our transport.

```
pytest / CI
  └─ pyOCD                         vendor flash algos, DAP batching, posted-read/RDBUFF
       └─ BenchPodDAPInterface     a pyOCD Interface: ships CMSIS-DAP packets over our transport
            └─ length-framed tunnel (our transport)   [len_lo][len_hi][CMSIS-DAP packet]
                 └─ embeddedci cloud relay            transparent byte pipe — NO server change
                      └─ RP2350 firmware
                           ├─ PROTO_DAP reassembly    (command_handler.c)
                           ├─ dap_process()           CMSIS-DAP command processor (dap.c)
                           └─ swd_ll                   SWD line protocol over remote_bitbang
                                └─ fpga_swd_feed()      EXISTING path → iCE40 swd_engine.v → SWD wire
```

Nothing in the iCE40 gateware or the server changes. The pod drives the wire
through the *existing* `fpga_swd_feed`/`fpga_swd_read` SPI path; only the RP
firmware gains a CMSIS-DAP brain, and the host gains a thin pyOCD probe.

## Wire transport (ours)

A connection enters DAP mode exactly like SWD mode does today:

1. Host sends JSON `{"cmd":"dap_start","swclk":<la>,"swdio":<la>}` for SWD, or
   `{"cmd":"dap_start","tck":<la>,"tms":<la>,"tdi":<la>,"tdo":<la>}` for JTAG (optional
   `"trst":<la>`, see [JTAG](#jtag)), or both sets, optionally with
   `"packet_size":1024,"packet_count":4` (see [Packet size](#packet-size)) and `"wait_ms":N`
   (up to 10000): before acking, the pod repeats a line reset + DP IDR read until the target
   answers or N ms pass, and logs `[dap] target answered after <ms> ms`.  Send it right after
   switching the target's rail on: an STM32 NUCLEO answers ~2.1 s after power-on (its on-board
   ST-LINK boots first), which no fixed settle delay covers for every board.  The benchpod CLI
   and the Python SDK send 5000 when they powered the target.

   With gateware v65 and later the emulation image has no SWD or JTAG engine. On that image
   `dap_start` switches to the loop image before it answers (2 to 3 seconds) when no emulated I2C,
   SPI or UART sensor runs, and fails with BP0059 (`fpga_image_sensors_first`) while one does: stop
   the sensors first, or flash before starting them. See
   [the emulation image](API.md#the-emulation-image).

   > Since rev3 there is **no `nreset` field**. nRESET is the pod's own
   > `/NRST_CONTROL` pin (J1 pin 22 — see the [DUT header pinout](API.md#dut-header)),
   > driven by `swd_ll_nreset()` → `nrst_ctrl.c`, not by an LA channel. CMSIS-DAP
   > `SWJ_PINS` reaches it directly, so connect-under-reset needs no extra setup.
   > An `nreset` sent by an older client is accepted and ignored rather than
   > rejected, so a stale call still flashes. Host-side tooling keeps an `nreset`
   > *flag* (is the target's reset wired to that pin?) to gate
   > connect-under-reset — it just never reaches the pod.
2. Firmware arms the SWD engine (`fpga_swd_arm`, the shared FPGA SWD engine),
   acks `{"status":"ok","data":"dap ready"}\n` **while still in JSON mode**, then
   flips the connection to `PROTO_DAP`.
3. From then on the byte stream carries **length-framed CMSIS-DAP packets**:

   ```
   request   (host → pod):  [len_lo][len_hi][ CMSIS-DAP command bytes (len) ]
   response  (pod → host):  [len_lo][len_hi][ CMSIS-DAP response bytes (len) ]
   ```

   `len` is little-endian u16, ≤ the advertised packet size. A **zero-length frame**
   (`00 00`) leaves DAP mode and disarms — the connection returns to JSON.

   Every response goes out whole. Before running a packet the pod waits for room for the
   largest response in the connection's send ring; if the host stops reading for 5 s, the pod
   does not run the packet: it closes the LAN connection (a cloud tunnel is reset), which
   disarms SWD.

The frame length is the only thing we add on top of standard CMSIS-DAP; the
payload is a verbatim CMSIS-DAP v1 command/response. So the same firmware could
later be exposed to OpenOCD's `cmsis-dap` driver or probe-rs.

## Firmware: supported CMSIS-DAP commands

| ID | Command | Notes |
|----|---------|-------|
| 0x00 | `DAP_Info` | caps: SWD and/or JTAG, as `dap_start` armed pins for them; packet size 256 and count 1 unless `dap_start` asked for more, empty strings |
| 0x01 | `DAP_HostStatus` | LED — acked, ignored |
| 0x02 | `DAP_Connect` | port 1 SWD, 2 JTAG, 0 the one armed; a port without pins fails (0); switching re-arms the engine |
| 0x03 | `DAP_Disconnect` | |
| 0x04 | `DAP_TransferConfigure` | idle cycles, wait-retry, match-retry |
| 0x05 | `DAP_Transfer` | posted AP reads + trailing RDBUFF, match value/mask |
| 0x06 | `DAP_TransferBlock` | block read primes + final RDBUFF; block write |
| 0x08 | `DAP_WriteABORT` | JTAG: the ABORT instruction of the device given |
| 0x09 | `DAP_Delay` | |
| 0x0A | `DAP_ResetTarget` | returns "no device-specific sequence" |
| 0x10 | `DAP_SWJ_Pins` | nRESET (bit7) on the pod's reset pin; JTAG: nTRST (bit5) on the `trst` channel |
| 0x11 | `DAP_SWJ_Clock` | SWCLK of the SWD queue; JTAG: TCK, 24 MHz / (2 x half), 190 kHz to 6 MHz |
| 0x12 | `DAP_SWJ_Sequence` | SWD: line reset / JTAG→SWD select; JTAG: the bits on TMS, TDI high |
| 0x13 | `DAP_SWD_Configure` | turnaround period, data phase |
| 0x14 | `DAP_JTAG_Sequence` | JTAG: run in the gateware as sent, TDO bytes back |
| 0x15 | `DAP_JTAG_Configure` | the chain: up to 8 devices, their IR lengths (device 0 nearest TDO) |
| 0x16 | `DAP_JTAG_IDCODE` | JTAG: loads the ARM IDCODE instruction (0xE) and reads the device's DR |
| 0x1D | `DAP_SWD_Sequence` | SWD only: generic in/out sequences |

DAP_Transfer and DAP_TransferBlock over JTAG are JTAG-DP scans (`dap_jtag.c`, after ARM's
CMSIS-DAP reference): DPACC/APACC 35-bit DR scans, every other device in BYPASS, reads posted
and flushed through RDBUFF, a packet that ends with a write checks it with an RDBUFF read, WAIT
retried as DAP_TransferConfigure says.

## JTAG

Firmware 4.0.4 and later (feature `jtag`), with gateware v61 or later, has a JTAG master in the loop and deep images (not in the emulation
image, which has no room for it; from gateware v65 `dap_start` switches to the loop image when no
emulated sensor runs, and refuses with BP0059 while one does; before v65 it refuses there with BP0059
or BP0058).
`dap_start` takes four LA channels, `tck`, `tms`, `tdi` and `tdo`, and an optional `trst`
(nTRST, driven as an output, released high); nRESET stays on the pod's own reset pin. With both
the SWD and the JTAG pins, the pod arms SWD first (or JTAG with `"port":"jtag"`), and
DAP_Connect switches; a pin both use (SWCLK = TCK, SWDIO = TMS on an ARM part) is claimed once.
`wait_ms` with JTAG first waits for the chain's first IDCODE after Test-Logic-Reset.

The gateware runs DAP_JTAG_Sequence sequences as the host sends them (info byte, TDI bytes):
TDI and TMS change while TCK is low, TDO is taken at the end of TCK high, TCK rests low. A DAP
packet's sequences go to the gateware in runs of up to 512 bytes. OpenOCD's cmsis-dap driver
does everything with DAP_JTAG_Sequence; pyOCD and Keil use DAP_JTAG_Configure, IDCODE and the
JTAG-DP transfers. Each JTAG-DP scan is one gateware run (its ACK decides what comes next), so
ARM over JTAG is slower than over SWD, whose transfers queue in the gateware.

Measured on a NUCLEO-F446RE (2026-11-23, USB network adapter, OpenOCD cmsis-dap): the chain reads
0x4BA00477 (Cortex-M4 JTAG-DP) and 0x06421041 (boundary scan); OpenOCD programs and verifies a
52 KB image in 8.2 s over JTAG against 3.4 s over SWD. The JTAG time does not change with TCK
(1 to 6 MHz): OpenOCD's JTAG path is bound by packet round trips. SVF playback (OpenOCD `svf`)
works on the same sequences, TDO compares included.

Unknown commands return `0xFF` (DAP_Invalid), matching the spec.

The SWD line layer (`swd_ll.c`) implements one transfer as **two** `fpga_swd_feed`
phases, because the FPGA's feed→sample model can't branch mid-feed:

- **Phase 1**: packet request + turnaround + 3 ACK samples → read ACK.
- **Phase 2** (branch on ACK): read 32+parity, or write 32+parity, or the
  WAIT/FAULT dummy/data phase per `DAP_SWD_Configure`.

This keeps WAIT handling correct (no spurious data phase) and matches the ARM
CMSIS-DAP `SWD_Transfer` reference, just emitting `remote_bitbang` bytes
(`d/e/f/g/O/o/c/s/r`) instead of toggling GPIO.

## Target ID read

`dap_start` with `"op":"id"` reads which chip is on the wire and answers one JSON object. The
connection stays JSON (it does not become a DAP connection): the pod arms the engine on the pins,
reads, disarms, releases the pins and replies. Firmware with the `dap_id` feature only. It takes
the same pins and gates as a DAP session (LA voltage, bus masters and the emulation image switch,
`prog_flash` busy, pin claims, an open SWD session) and the same errors.
From firmware 4.0.11 the cloud command channel runs it too (older firmware answers
`command not supported over cloud channel` there; use a byte tunnel or the LAN).

```json
{"cmd":"dap_start","op":"id","swclk":11,"swdio":12}
{"cmd":"dap_start","op":"id","swclk":11,"swdio":12,"read":["0xE0042000","0x5C001000"],"wait_ms":2000}
{"cmd":"dap_start","op":"id","tck":11,"tms":12,"tdi":9,"tdo":10,"trst":0}
```

With both pin sets, `"port":"swd"` (the default) or `"port":"jtag"` picks one. `wait_ms` is how
long a missing answer is retried (default 200, up to 10000).

SWD: line reset, JTAG-to-SWD, line reset, then the DPIDR. When the DP is version 2 or later it
also reads TARGETID. It then requests debug power (CDBGPWRUPREQ and CSYSPWRUPREQ), reads AP 0's
IDR and, on a MEM-AP, sets CSW to 32-bit with no increment, reads the Cortex CPUID (0xE000ED00) and
each address in `read` (at most 8; more is refused). A read that faults or is not acknowledged
gives `null` and the sticky error is cleared. At the end the power-up request is given back. The
pod halts nothing, resets nothing and writes nothing but DP and AP registers.

```json
{"port":"swd","found":true,"dpidr":"0x2ba01477","targetid":null,"apidr":"0x24770011","cpuid":"0x410fc241","reads":[{"addr":"0xe0042000","value":"0x10006421"}]}
{"port":"swd","found":false}
```

JTAG: Test-Logic-Reset, then up to 8 x 32 bits shifted out of the data register with TDI held high.
A device whose first bit is 1 gives a 32-bit IDCODE; a first bit of 0 is a 1-bit BYPASS device
(skipped). The scan ends at an all-ones word or a run of zeros. IDCODEs come TDO-nearest first.

```json
{"port":"jtag","found":true,"idcodes":["0x4ba00477","0x06421041"]}
{"port":"jtag","found":false}
```

## Host: pyOCD probe

`embeddedci.benchpod.dap`:

- `BenchPodDAPInterface(pyocd…Interface)` — `write(cmd)` length-frames the packet
  onto the transport `RawLink`; `read()` reads one framed response. Reports
  `is_bulk=True`, `packet_size=256`, `packet_count=1` (strict request/response).
- `dap_session(transport, swclk, swdio, target=…)` — constructs
  `DAPAccessCMSISDAP(None, interface=…)` → `CMSISDAPProbe` → pyOCD `Session`.
  pyOCD's whole CMSIS-DAP stack (DAP_TransferBlock batching, posted reads,
  WAIT retries, flash loaders) rides on top **unchanged**.
- A `pyocd.probe` entry-point plugin (`benchpod:<connection>`) so the `pyocd`
  CLI works too.

Pytest usage:

```python
def test_flash(benchpod):
    benchpod.flash_pyocd(firmware="fw.elf", target="stm32h5",
                         swclk=11, swdio=12, nreset=True)
```

GitHub Actions is unchanged: the existing OIDC → cloud-tunnel path carries the
framed packets; CI just `pip install 'embeddedci[pyocd]'` and calls the above.

## Performance

The internet now sees **one round-trip per DAP command**, not per bit:

- `DAP_TransferBlock` writes ~250 words (≈1 KB) of flash in **one** packet →
  one RTT instead of thousands.
- Writes have no return data, so the host can keep several block packets in
  flight (future: raise `packet_count`) to hide RTT almost entirely.

### Packet size

`dap_start` takes optional `packet_size` (64..1024) and `packet_count` (1..4); `DAP_Info`
advertises them and OpenOCD follows.  The default stays 256 x 1 because the benchpod CLI's
bridge (<= 0.1.5) breaks on larger packets; the Python SDK asks for 1024 x 4.

### Where the time goes

The pod logs one line per session on its console:

```
[dap] session: 401 packets, 62874 bytes, 9969 ms executing of 12883 ms (77%)
```

Measured on the LAN (rev3 pod, STM32F446 DUT, 40 KB program + verify with OpenOCD):

| Firmware | Packets | Executing on the pod | Session |
|---|---|---|---|
| before (256 x 1, armed check per feed, request in its own feed) | ~600 | - | 16.2 s |
| armed check every 50 ms, request merged with the ACK (not for AP reads) | 596 | 10.0 s | 15.1 s |
| + 1024 x 4 packets (Python SDK) | 401 | 10.0 s | 13.2 s |

Most packets are small (flash-algorithm status polls), so bigger packets help less than the
payload math suggests on the LAN; over the cloud each saved packet is a full round trip.

The floor is **local, on the pod**: remote_bitbang over the 1.95 MHz STM32 -> iCE40 link,
about 0.65 ms per 32-bit transfer (~140 link bytes for a write).  Going faster means doing the
SWD transfer in the gateware (request, ACK, data, parity from a queued word) or a faster
STM32 -> iCE40 link; neither affects internet latency.

## What this is NOT

- SWD/DAP is ARM-Cortex (CoreSight) only. Other JTAG targets (RISC-V, the classic ESP32, FPGAs,
  boundary scan) go through OpenOCD's JTAG layer, which only needs DAP_JTAG_Sequence.
