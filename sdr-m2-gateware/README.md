# SDR M.2 card gateware

FPGA gateware for the SDR M.2 card: XC7A35T-2CSG325I with an AD9363 RF transceiver, PCIe Gen2 x1
over M.2. First version: written before the board exists, to check the hardware against what the
gateware needs. Not tested on hardware.

## What is here

| Path | What |
|---|---|
| `src/ad9363_cmos_phy.v` | AD9363 data port, CMOS dual port full duplex, DDR, 12 bits each way. DATA_CLK in on an MRCC pin through a fixed IDELAYE2 into a BUFG (or a BUFR, no delay), P0/RX_FRAME through IDELAYE2 (VAR_LOAD) into IDDR, P1/TX_FRAME out through ODDR, FB_CLK forwarded with an ODDR |
| `src/ad9363_rx_deframer.v` | Finds the frame start from RX_FRAME (on either DATA_CLK edge), 1R1T or 2R2T, 50 % or pulse frames |
| `src/ad9363_tx_framer.v` | 64-bit words to P1 words and TX_FRAME; zeros and an underflow count when empty |
| `src/ad9363_prbs.v` | PRBS-15 generator for P1 and a self-synchronising checker on P0, for delay tuning through the AD9363 digital loopback |
| `src/ad9363_core.v` | The data path: PHY, deframer, framer, per-channel saturating negation (RX A / TX A balun polarity), packing, counters |
| `src/ad9363_spi.v` | SPI master, 1 to 32 bits per transfer, CS held across transfers, CPOL/CPHA at run time (AD936x: mode 1) |
| `src/ad9363_ctrl.v` | RESET_N (released only while PG_ALL is high), ENABLE, TXNRX, EN_AGC, SYNC_IN (high-Z unless enabled) |
| `src/sx1262_spi.v` | SX1262: SPI frame engine (512-byte buffer, one command per frame), BUSY handshake, NRESET with a minimum low time, DIO1 edge to MSI |
| `src/sdr_timebase.v` | The card's one timebase: 64-bit RX sample counter on DATA_CLK, load now or at the next PPS, PPS latch and DATA_CLK-per-PPS meter, PPS_OUT (off, PPS copy, periodic, TX start, RX start, trigger) |
| `src/sdr_timebase_sys.v` | The same time on the sys clock: follows the RX counter, free-runs at the sample rate when RX words stop (the RX counter then follows it); two timed triggers, two edge captures, PPS latch |
| `src/sdr_rx_stamp.v`, `src/sdr_rx_framer.v` | RX: tag each word with its sample index, cut the stream into DMA-buffer frames with a 16-byte header (timestamp, sequence, overflow flag), timed RX start |
| `src/sdr_tx_deframer.v`, `src/sdr_tx_sched.v` | TX: read frame headers from the DMA reader, start each burst at a sample index of the RX counter, drop late bursts (never sent late), count underflow inside bursts |
| `src/clk_meter.v` | Frequency of DATA_CLK and CLK_OUT in kHz (0 when the clock is stopped) |
| `litex/sdr_m2.py` | LiteX SoC without CPU: LitePCIe on the 7-series hard block (`S7PCIEPHY`, Gen2 x1, 64-bit), one DMA channel with MSI, CSRs over BAR0; the blocks above; QSPI flash (W25Q32JV, 32 Mbit, x1 through STARTUPE2, experimental host-selected MultiBoot), XADC, DNA, ICAP reload, JTAGBone (the card has no debug UART), SX1262 LoRa (`src/sx1262_spi.v`), one user LED (blinks until the PCIe link is up), fan PWM |
| `litex/sdr_m2_platform.py` | LiteX platform. Reads the ball assignments from `constraints/pin-plan.xdc` |
| `constraints/pin-plan.xdc` | Copy of the hardware repo's `docs/sdr-m2-card/pin-plan.xdc` (2026-12-04: I2C, TCXO_EN, RF_CTL0-3 removed as unconnected spares; 9 bank-34 swaps from PCB routing: P0_D3/D4/D5/D7/D10/D11, P1_D7, TX_FRAME, TXNRX; debug header removed, SX1262 on bank 14; 2026-12-06 routed board: 46 pins moved within their banks, clock pins unchanged). `make check-pins` diffs them |
| `constraints/ad9363_timing.xdc` | AD9363 interface timing (data sheet Rev. D CMOS numbers) and false paths on slow pins |
| `sim/` | iverilog testbenches, an AD9363 CMOS interface model and minimal models of the 7-series primitives |
| `vivado/` | Remote build script for the build server and the post-route report script |

## Data format

DMA words are 64 bits: `{Q_b, I_b, Q_a, I_a}`, 16 bits each, 12-bit two's complement
(sign-extended on RX, bits 11:0 used on TX). 1R1T: `a`, `b` are two consecutive samples of channel 0.
2R2T: `a` is channel 0, `b` channel 1. One word per two DATA_CLK cycles in both modes.

## DMA frames and timestamps

With the headers on (`ad9363_stream.rx_hdr`, `.tx_hdr`, both 1 by default) the streams are cut into
frames of `ad9363_frame_words` 64-bit words (default 1024 = 8 KiB = one LitePCIe DMA buffer), each
starting with a 16-byte header. Words are little-endian.

| Word | RX (card to host) | TX (host to card) |
|---|---|---|
| 0, bits 15:0 | magic `0x5352` | magic `0x5354` |
| 0, bits 31:16 | flags: 0 overflow (RX words lost since the previous header), 1 2R2T, 9:2 PPS count low 8 bits, 15:10 counter loads low 6 bits | flags: 0 timed (the burst starting in this frame waits for word 1), 1 end of burst (after the valid words of this frame) |
| 0, bits 63:32 | sequence number, 0 after `rx_en` rises | bits 47:32 valid sample words in this frame (0: all), 63:48 zero |
| 1 | sample index of the first sample of the frame | start sample index of the burst (timed only) |
| 2 to N-1 | samples | samples (words after the valid count are skipped) |

Sample index = the RX sample counter (`timebase_count`): +2 per word in 1R1T, +1 in 2R2T. One counter for
RX and TX (D6): a TX burst with timestamp T starts when the RX sample with index T arrives (to one word;
the fixed latency to the antenna is measured through the loopback). A burst whose time has passed when
it reaches the scheduler is dropped whole and counted (`ad9363_tx_late`, sticky `tx_status.late`).
A TX frame without end of burst continues the burst; a burst without end is a continuous stream (GNSS
replay). Inside a burst a missing word sends zeros and counts `ad9363_tx_burst_uf`; between bursts the
framer sends zeros and counts nothing. Queue timed bursts at least two DMA buffers ahead.

Order: enable the DMA writer, then `rx_en`; stop: clear `rx_en`, then the DMA. Timed RX start:
`rx_timed` = 1 and `rx_start_ts`. TX: `tx_en`, then the DMA reader; the AD9363 framer needs
`ad9363_phy.tx_en` = 1 and `tx_src` = 0.

## Timebase, PPS, triggers and captures

- Two copies of one time, in samples of one channel. The RX counter (DATA_CLK) advances with the
  RX words, with or without DMA; RX headers and timed TX use it. The sys time follows it within a
  few samples (it never steps back; it may lead by up to 12 samples).
- When no RX words arrive for 1 ms (`status.alive` = 0: AD9363 idle, in reset, or RX_FRAME not
  locked), the sys time runs on at `timebase_inc` = sample rate / 125 MHz * 2^32 (set it with the
  rate; after reset it is 1 MHz, so time counts microseconds until the AD9363 runs) and the RX
  counter follows the sys time while DATA_CLK runs. When RX words come back, the
  RX counter goes on from the sys time. Triggers, captures, loads and the PPS latch keep working.
- Load: `timebase_set_value`, then `timebase_ctrl.load` (with `at_pps` = 1 the load happens on the next
  PPS edge, as UHD's set_time_next_pps).
  Loads may go forward or back while RX runs. The sys time drops the RX counter snapshots taken
  before the load, and may lead by up to 32 samples until the next one arrives.
  A PPS load can be armed at any time, also while RX is idle: both counters load on the same edge
  if RX words are back by then. If the RX counter could not be armed in time (RX words return, or
  the load is written, a few DATA_CLK before the edge), `status.alive` drops for a moment and the
  RX counter takes the sys time, so the two agree within a few samples.
  `status.set_count` and the RX header flags count a load once, also when RX was idle. While
  DATA_CLK is off the RX counter sees loads only when the clock returns, and may miss some.
- Reading: write `timebase_latch`, then read `timebase_count` (sys time), `_pps_ts` (the RX
  counter's while alive, else the sys time's), `_pps_cnt`, `_pps_clks`, `_cap*_ts`, `_cap_cnt`,
  `_status` (one snapshot; 64-bit registers are two CSR words). `_pps_clks` and `status.spw` come
  from DATA_CLK and hold their last value while it stops.
- Reference: `pps_ts` steps give samples per PPS, `pps_clks` DATA_CLK cycles per PPS.
- PPS_OUT (`timebase_pps_out.mode`): 0 off, 1 copy of PPS_IN, 2 every `pps_out_period` samples from the
  last load, 3 at each TX burst start, 4 at RX stream start, 5/6 when trigger 0/1 fires, 7 high.
  `pps_out_width` in DATA_CLK cycles. Mode 3 or 4 puts the RF start on a BenchPod LA timeline.
- Triggers (for other blocks, such as a timed SPI command): write `timebase_cmp<i>`, then
  `timebase_ctrl.arm<i>`. `TimeBase.trig[i]` pulses one sys cycle when the sys time reaches the
  value; armed 2 or more samples after its time it does not fire and `status.late` is set.
- Captures: a rising edge on `TimeBase.cap_in[i]` latches the sys time into `timebase_cap<i>_ts`
  (resolution one sample).
- In the SoC: trigger 0 starts the SX1262 frame (`LoRa.timed_start`), capture 0 is SX1262 DIO1,
  capture 1 is SX1262 NSS. Trigger 1 is free.

## Clocks

| Clock | Source | Use |
|---|---|---|
| `sys` 125 MHz | 80 MHz CLK_FPGA (P14, MRCC) through an MMCM | CSRs, DMA, SPI |
| `idelay` 200 MHz | same MMCM | IDELAYCTRL |
| `rfic` | AD9363 DATA_CLK (P4, MRCC) through a fixed IDELAY (20 taps) and a BUFG, no MMCM (DATA_CLK goes below 10 MHz and stops in reset) | the whole data port and data path up to the async FIFOs |
| `pcie` | LitePCIe/AMD core, from the 100 MHz host reference clock | PCIe |

## AD9363 bring-up notes

- RESET_N: write `ad9363_ctrl.reset_n = 1` only after PG_ALL is high (`ad9363_ctrl_status.pg_ok`; PG_ALL is on
  R1, bank 34, 1.8 V since 2026-12-05).
- SPI: defaults to mode 1 (data launched on SCLK rise, sampled on fall, UG-570) at 12.5 MHz.
  Divider settings 0 through 4 all give 12.5 MHz at 125 MHz sys.
- RX timing with reg 0x006 at its default (0x00): the fixed DATA_CLK delay in the FPGA
  (`--ad-clk-dly`, 20 taps) puts the sampling point in the eye. Each word is captured by the clock
  edge that launched it.
- TX timing: FB_CLK leaves the FPGA edge aligned with P1 (HR banks have no ODELAY; a second,
  undelayed DATA_CLK BUFG for the TX ODDRs does not route once the pin feeds an IDELAY). The driver
  must write reg 0x007 = 0x70 (FB_CLK delay 7 steps, about 2.1 ns; device tree
  `adi,tx-fb-clock-delay = <7>`, `adi,tx-data-delay = <0>`). The constraints assume that value.
- RX: reg 0x006 stays at its default 0x00 (device tree `adi,rx-data-clock-delay = <0>`,
  `adi,rx-data-delay = <0>`).
- Tuning: the RX data IDELAY taps (`ad9363_dly_val` / `ad9363_dly_ld`, 78 ps per tap; more taps =
  later data = less setup), reg 0x006 (RX) and reg 0x007 (TX), with the PRBS generator through the
  AD9363 digital loopback and the RX PRBS checker.
- TX_FRAME is captured on FB_CLK rising edges: keep `fb_clk_inv` at 0 (1 swaps I and Q).
- FPGA outputs to the AD9363 (P1, TX_FRAME, FB_CLK, SPI, control) are SLEW SLOW, DRIVE 4 mA
  (`--ad-drive` to change). The data buses have no series resistors; the clocks do (R27 on FB_CLK,
  R30 on DATA_CLK).
- Keep the AD9363 CLK_OUT disabled in the driver config unless the clock meter (`clk_out_khz`)
  is needed: it has no series resistor.
- RX A and TX A are inverted at the baluns: set `rx_neg` / `tx_neg` for those channels (or take the
  180 degrees up in calibration).

## SX1262 LoRa

SPI on bank 14 (3.3 V): NSS V11, SCK V13, MOSI V9, MISO U14, BUSY V16, DIO1 U11, NRESET U15
(`constraints/pin-plan.xdc` is the reference; the schematic netlist matches it net for net).
`src/sx1262_spi.v` sends one SX1262 command as one SPI frame (NSS low, up to 511 bytes, NSS high), so
the largest commands (WriteBuffer of 256 bytes: 258 bytes, ReadBuffer: 259) go out in one piece.
Mode 0, about 7.8 MHz by default (`lora_ctrl.div`; 3 gives 15.6 MHz, the fastest setting under the
16 MHz limit). Numbers from Semtech DS_SX1261-2 Rev 2.2.

CSRs `lora_*`:

| CSR | Use |
|---|---|
| `ctrl` | `nreset` (0 at power-up: the radio stays in reset until the driver releases it; a release takes effect 200 us after NRESET fell), `div` |
| `buf_ptr`, `buf_wdata`, `buf_rdata` | 512-byte frame buffer, 128 big-endian words (frame byte 0 = bits 31:24 of word 0). Set `buf_ptr`, then each `buf_wdata` write or `buf_rdata` read moves it one word on |
| `xfer` | `len` (bytes), `start`; `wait_busy` (1 by default), `wake` |
| `status` | `xfer_busy`, `timeout`, `busy`, `dio1`, `irq_pending`, `nreset` |
| `irq` | `ack`: clears `irq_pending` |
| `frames` | frames sent |

A frame: write the command bytes into the buffer, write `xfer` (len, start), wait for
`status.xfer_busy` = 0, read the reply from the same offsets (the byte clocked in while byte i went
out replaces byte i). The engine handles BUSY: after each frame it waits 1 us (BUSY rises up to
600 ns after NSS), then for BUSY low before NSS falls. If BUSY stays high for 100 ms the frame is not
sent and `status.timeout` is set (a sleeping chip, or one held in reset). `wake` drops NSS first and
then waits for BUSY low (the NSS edge wakes the chip from SLEEP). The falling edge consumes MISO through a
two-stage synchronizer. At divider 3 the return path gets six sys cycles (48 ns).

A DIO1 rising edge sets `status.irq_pending` and raises MSI vector `SX1262_INTERRUPT` (2; the DMA MSIs
stay at 0 and 1). DIO1 stays high until ClearIrqStatus: clear only the IRQ bits that were read, then
check `status.dio1`, since an IRQ that arrives in between gives no new edge.

- The 32 MHz TCXO (1.8 V) is powered from DIO3: send `SetDIO3AsTCXOCtrl(0x02, delay)` first after reset,
  then `Calibrate(0x7F)` (the power-on calibration fails without the clock) and clear the device errors.
- DIO2 drives the RF switch (PE4259, RF1 = TX path): send `SetDIO2AsRfSwitchCtrl(1)`.
- LDO mode (DCC_SW not connected): keep `SetRegulatorMode(0)`, the default.
- The gateware drives none of DIO2/DIO3: they only reach the TCXO and the RF switch.

Timed TX: timebase trigger 0 drives `LoRa.timed_start`, which starts the loaded frame like `xfer.start`.
To send SetTx when the RX sample counter reaches T:
1. Write 0 to `lora_buf_ptr`.
2. Write one word to `lora_buf_wdata`: 0x83 and the 24-bit timeout, big-endian.
3. Write `lora_xfer` with len = 4 and start = 0.
4. Write T to `timebase_cmp0`, then set `timebase_ctrl.arm0`.

The engine still waits for the 1 us hold-off and BUSY low, so the radio must be idle (STDBY_XOSC) when
the compare fires. Capture 1 stamps the NSS rise that ends SetTx (about 4.4 us after the trigger at
7.8 MHz SCK), and capture 0 stamps DIO1 (TxDone, RxDone). Trigger and stamps use the sys time, so they
also work with the AD9363 idle (set `timebase_inc` for the time base's rate).

## Debug access

The card has no debug UART (header removed 2026-12-04). The CSR bus is reachable over JTAG
(JTAGBone, BSCANE2 USER1): `litex_server --jtag --jtag-config <openocd cfg>` through the JTAG pins
(F8/R8/T9/T8: single pins of a 2.0 mm-family part (C2882852) on a 2.54 mm spacing), then `litex_cli` / `RemoteClient`.

PCIE_PERST_N (L18) has no FPGA pull: the host's pull-down holds the PCIe core in reset until the host
releases it. On the bench without a host PERST# floats, so only the PCIe core may drop in and out of
reset; everything else (JTAGBone, AD9363, LoRa) runs on the `sys` clock from CLK_FPGA and does not use it.

## Build

Simulation (iverilog only):

    make sim

LiteX (Python 3, in a venv):

    pip install -r requirements-gateware.txt
    make sim-reset PYTHON=<venv>/bin/python # generate the PCIe design and exercise reset paths
    make gen PYTHON=<venv>/bin/python       # writes build/sdr_m2/gateware (Vivado Tcl, Verilog, XDC)

Tested with migen e19524c, litex 9feb39a, litepcie 2d7377a.

Vivado (2026.2, on the build server):

    sh vivado/run_remote.sh sdr_m2           # synth, impl, bitstream, reports -> build/sdr_m2/reports

Set `VIVADO_HOST` and, if needed, `VIVADO_SSH_KEY` and `VIVADO_RUN` as described
in the script. Each build uses its own server directory under `~/sdr-m2-pincheck`.
Set `VIVADO_FETCH_IMAGE=1` to retrieve both images alongside the reports.
The previous report directory is retained with a suffix. The script fails
on build or timing failure, absent or incomplete CDC detail and any critical
CDC finding. The report script also checks for a 6 ns requirement at each
SPI clock output and MISO input. Review warnings and constraints separately.

### Timed DMA build, 2026-12-20 UTC

Vivado 2026.2 routed the design and wrote the bitstream and flash binary.
The first run missed setup by 2.193 ns. Computing the timebase limit in
parallel with the increment, defining the DNA and ICAP clocks and buffering
CLK_FPGA gave these final post-route results.

| Check | Result |
|---|---|
| Worst setup / hold / pulse-width slack | +0.308 / +0.050 / 0.000 ns |
| Unclocked pins / unconstrained internal endpoints | 0 / 0 |
| Slice LUTs / registers / BRAM tiles | 8,155 / 10,693 / 34 |
| Pin plan / host CSR map | Match, except generated timestamps in the CSR file |

The final run added synchronized load and snapshot data with a delayed
request and acknowledgment in both directions, coherent PPS output
settings and TX state, and a common RF mode and reset release. Hold the
load value stable until both domains have accepted the load. Keep RX
start time stable from before arming until RX stops. Change the PPS
period and width with output disabled and allow for CDC latency.
The unused LiteX sys/PCIe clock group was removed because the IP clock
does not exist yet when that XDC is read. The build retains individual
synchronizer constraints and generated PCIe IP constraints.

### Reset and SPI follow-up

The earlier four routes reduced critical clock-domain crossing (CDC) entries
from 602 to 13. The next changes address the remaining paths without waivers.

* Register the reboot request in sys and capture it with asynchronous assertion
  and synchronous release at 80 MHz. This catches an 8 ns pulse between
  oscillator edges. Keep the eight reference-clock delay stages ahead of the
  MMCM so the requesting register can clear before sys stops.
* For two JTAGBone and three PCIe stream FIFOs, synchronize each reset source
  once per destination clock, then combine the synchronized releases locally.
  Reuse JTAGBone's existing sys-to-TCK reset. Per-FIFO synchronizers caused
  CDC-11 fanout on an intermediate route. Generation checks the pinned LiteX
  topology and fails if the expected FIFO pairs or JTAG reset disappear.
* Both SPI masters consume a two-stage MISO synchronizer. At 125 MHz the
  minimum launch-to-first-capture times are 24 ns for AD9363 and 48 ns for
  SX1262. Allowing 6 ns each for FPGA SCK output and MISO input leaves 12 ns
  and 36 ns respectively for board propagation and chip response. These are
  budgets. Measure the real round trip at the fastest supported settings.

Run `make sim-reset` to test the generated reset primitives in isolation.
The test models the request register, FDPE and FDCE behavior and forces
upstream clocks and resets. It checks stopped TCK, overlapping resets and
a short reboot pulse. It excludes the PCIe hard block and analog MMCM
behavior. The AD9363 bench exercises all four SPI modes with a 22 ns
simulated return and divider writes of 0, 4 and 7.

Vivado 2026.2 post-route results for the shared reset design follow.

| Check | Result |
|---|---|
| Critical CDC findings | 0 |
| CDC warnings | 34 CDC-6 multi-bit crossings and 16 CDC-26 LUTRAM collision checks |
| Worst setup / hold / pulse-width slack | +0.329 / +0.009 / 0.000 ns |
| AD9363 SCK / MISO slack against 6 ns | +1.834 / +4.229 ns |
| SX1262 SCK / MISO slack against 6 ns | +0.438 / +3.874 ns |
| Unclocked pins / unconstrained internal endpoints | 0 / 0 |
| Slice LUTs / registers / BRAM tiles | 8,084 / 10,694 / 34 |

The hold margin is small. Recheck timing on every route. Review multi-bit
coherence and FIFO memory access assumptions separately. The build log
still contains nine constraint override critical warnings and one synth_ip
critical warning. The routed DRC also flags RTSTAT-10.

### Time loads while RX runs

A load that sets time back while RX ran left the sys time at the old value:
an RX counter snapshot taken before the load arrived after it. The sys block
now drops the first four snapshots after a load. `make sim` loads forward
and back at many handshake phases, at once and at a PPS edge. It has not run on
a card.

### PPS loads armed while RX is idle

A PPS load armed while RX was idle missed the RX counter when RX words came
back before the edge. It now reaches both counters. Vivado 2026.2 post-route:
setup / hold / pulse-width slack +0.088 / +0.053 / 0.000 ns, no critical CDC
findings, 8,170 LUTs, 10,713 registers, 34 BRAM tiles. It has not run on a card.

**Unqualified image.** Confirm clock startup and restart, PCIe reset and DMA,
SPI readback, AD9363 digital loopback, delay calibration and timestamp
alignment on the physical card. No board has been programmed.

### Host-selected images

The companion `sdr-m2/tools/sdrm2_image.py` uses the existing flash and
ICAP CSRs. The proposed 4 MiB layout keeps a power-on recovery image at
zero and a replaceable application at 0x200000. The final compressed
SPI image is 1,312,156 bytes. Check each build against its 2 MiB limit.
Host storage holds other builds. Verify recovery and link re-enumeration
in hardware before relying on reload. This is full reconfiguration and
interrupts PCIe. It does not preserve active radio streams.

### NB-IoT simulation

`make sim` includes a queued TX burst skipped by a forward time load. The
scheduler drops the stale burst and accepts the next one. A full 1 ms
1R1T subframe at 3.84 MS/s uses 1,022 + 898 payload words across two DMA
frames. The bench accelerates the sample clock and checks word order and
continuity. To substitute a real NPSS vector with the Python dependencies
from the sibling `benchpod-rf/nbiot` project installed, run

    PYTHONPATH=../../benchpod-rf/nbiot/src make sim-nbiot PYTHON=python3

The optional check compares all 3,840 scheduler output samples to the
modulator and every second sample to the 1.92 MS/s reference. This tests
an isolated burst. Continuous DMA conversion has separate offline tests
in `benchpod-rf/nbiot`. Live transport and latency remain open.

### Historical build before timebase and DMA framing

Vivado results (2026-12-07 17:38 UTC, routed-board pin plan, no PERST# pull-up, 2026.2, DRIVE 4 / SLEW SLOW, 20-tap DATA_CLK delay,
AD9363 reg 0x006 = 0x00, reg 0x007 = 0x70): routed, bitstream written, every setup, hold and pulse-width
check met. RX P0 setup / hold at other DATA_CLK delays (2026-12-04 pin plan; the RX paths are IOB-local,
so the routed board gives the same to a few ps): 24 taps 1.079 / 1.598 ns, 28 taps 1.372 / 1.257 ns
(more centred; `--ad-clk-dly 28`).

| Clock / path | Setup WNS (ns) | Hold WHS (ns) |
|---|---|---|
| AD9363 RX P0 data (port) | 0.785 | 1.921 |
| AD9363 RX_FRAME (port) | 1.314 | 1.951 |
| AD9363 TX P1 / TX_FRAME (port) | 0.724 | 4.843 |
| ad_data_clk, internal | 0.785 | 0.090 |
| sys 125 MHz | 0.354 | 0.048 |
| idelay 200 MHz | 1.368 | 0.130 |
| jtag_tck (JTAGBone, 20 MHz) | 1.409 | 0.094 |
| PCIe core clocks (incl. the PIPECLK 125/250 mux) | 0.682 | 0.003 |
| ad_clk_out | 13.038 | 0.264 |

PCIe hard block: PIPECLK/USERCLK max skew 0.504 ns (limit 0.560), USERCLK/USERCLK2 0.502 ns; PIPECLK
min period 4.000 ns at 250 MHz (slack 0, the block's limit). This needs `pclk_mux_direct_from_mmcm`: with
the PIPECLK mux fed from the clk125/clk250 BUFGs the skew was 0.579 ns (-0.019). 5,825 LUT (28.0 %),
6,079 FF (14.6 %), 32 BRAM tiles (64 %), 0 DSP, 2 MMCM, 12 BUFG, 56 IOB, 14 IDELAYE2, about 0.74 W.
This historical bitstream was 1.28 MB compressed.

`S7PCIEPHY` generates AMD's `pcie_7x` core with `create_ip` during the Vivado run. Nothing generated by
Vivado (core, bitstream, checkpoints, logs) is committed: `build/` is ignored.

### RX DMA replay

`make sim` also runs `tb_sdr_rx_dma` with generated words. It checks
timestamping across a 32-bit counter rollover, the asynchronous FIFO
model and 8 KiB frames with periodic backpressure. The bench compares
each payload word, header, sequence number, timestamp and last signal.

For the paired NESDR recording, build `make build/tb_sdr_rx_dma.vvp`
and run the private session replay in `benchpod-rf/nbiot/tools/makerdiary`
as described there. The recorded run passed 691,200 active complex
samples across 339 frames including final zero fill. The replay joins
eight isolated bursts and injects packed words after the RF interface.
It does not model the gaps, AD9363 sampling, physical PCIe transfers or
metastability. This bench changes simulation only.
