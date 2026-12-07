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
| `src/clk_meter.v` | Frequency of DATA_CLK and CLK_OUT in kHz (0 when the clock is stopped) |
| `litex/sdr_m2.py` | LiteX SoC without CPU: LitePCIe on the 7-series hard block (`S7PCIEPHY`, Gen2 x1, 64-bit), one DMA channel with MSI, CSRs over BAR0; the blocks above; QSPI flash (W25Q32JV, 32 Mbit: one bitstream, no fallback or multiboot; x1 through STARTUPE2), XADC, DNA, ICAP reload, JTAGBone (the card has no debug UART), SX1262 LoRa SPI and GPIOs, one user LED (blinks until the PCIe link is up), fan PWM |
| `litex/sdr_m2_platform.py` | LiteX platform. Reads the ball assignments from `constraints/pin-plan.xdc` |
| `constraints/pin-plan.xdc` | Copy of the hardware repo's `docs/sdr-m2-card/pin-plan.xdc` (2026-12-04: I2C, TCXO_EN, RF_CTL0-3 removed as unconnected spares; 9 bank-34 swaps from PCB routing: P0_D3/D4/D5/D7/D10/D11, P1_D7, TX_FRAME, TXNRX; debug header removed, SX1262 on bank 14; 2026-12-06 routed board: 46 pins moved within their banks, clock pins unchanged). `make check-pins` diffs them |
| `constraints/ad9363_timing.xdc` | AD9363 interface timing (data sheet Rev. D CMOS numbers) and false paths on slow pins |
| `sim/` | iverilog testbenches, an AD9363 CMOS interface model and minimal models of the 7-series primitives |
| `vivado/` | Remote build script for the build server and the post-route report script |

## Data format

DMA words are 64 bits: `{Q_b, I_b, Q_a, I_a}`, 16 bits each, 12-bit two's complement
(sign-extended on RX, bits 11:0 used on TX). 1R1T: `a`, `b` are two consecutive samples of channel 0.
2R2T: `a` is channel 0, `b` channel 1. One word per two DATA_CLK cycles in both modes.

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
(`constraints/pin-plan.xdc` is the reference).
CSRs `lora_*`: an SPI master (the same `ad9363_spi.v`, mode 0, about 7.8 MHz by default, up to 32 bits
per transfer with `hold_cs` for longer commands), `lora_ctrl.nreset` (0 at power-up: the radio stays
in reset until the driver releases it) and `lora_status.busy` / `.dio1`. A DIO1 rising edge raises
MSI vector `SX1262_INTERRUPT` (2; the DMA MSIs stay at 0 and 1).

- Wait for BUSY low before every command.
- The 32 MHz TCXO is powered from DIO3: send `SetDIO3AsTCXOCtrl` first after reset (then recalibrate).
- DIO2 drives the RF switch: send `SetDIO2AsRfSwitchCtrl(1)`.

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

    pip install git+https://github.com/m-labs/migen git+https://github.com/enjoy-digital/litex \
                git+https://github.com/enjoy-digital/litepcie
    make gen PYTHON=<venv>/bin/python       # writes build/sdr_m2/gateware (Vivado Tcl, Verilog, XDC)

Tested with migen e19524c, litex 9feb39a, litepcie 2d7377a.

Vivado (2026.2, on the build server):

    sh vivado/run_remote.sh sdr_m2           # synth, impl, bitstream, reports -> build/sdr_m2/reports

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
Bitstream 1.28 MB (compressed): fits the 4 MB W25Q32JV once.

`S7PCIEPHY` generates AMD's `pcie_7x` core with `create_ip` during the Vivado run. Nothing generated by
Vivado (core, bitstream, checkpoints, logs) is committed: `build/` is ignored.
