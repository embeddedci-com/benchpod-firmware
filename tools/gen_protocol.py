#!/usr/bin/env python3
"""Single source of truth for the bench-pod SPI command protocol.

OPCODES below is the ONE authoritative table.  This script generates:
  - ice40/src/cmd_opcodes.vh        Verilog  `localparam OP_<NAME> = 8'h..;`
  - stm32h563/src/cmd_opcodes.h     C  `#define CMD_<NAME> 0x..`
  - ice40/src/sys_config.vh         the logic clock and PSRAM regions (gateware side)
  - stm32h563/src/fpga_config.h     the same constants (firmware side)
  - ice40/PROTOCOL.md               human-readable command table

Edit OPCODES, then run `python3 tools/gen_protocol.py` (or `make check-protocol`
in ice40/, which fails if the committed outputs are stale).  Never hand-edit the
generated files: the banner says so.  Opcodes the gateware no longer decodes stay out of
OPCODES and are listed as comments below and in RETIRED, so their values are not reused.

The gateware uses the OP_ prefix and the firmware the CMD_ prefix, but the bare
NAME and the value are shared, so the two can never disagree again.
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# (NAME, value, payload, reply): payload/reply are doc-only.  Multi-byte fields are little-endian.
# "vNN" is the GATEWARE_VERSION (VERSION reply) a command or behavior first appeared in; the
# firmware gates every newer command on the version it reads at boot (signal_engine.h *_MIN_GW).
OPCODES = [
    ("PING",            0x01, "none",                                           "0xA5"),
    ("VERSION",         0x02, "none",                                           "version byte (GATEWARE_VERSION in top_v2.v)"),
    ("STATUS",          0x03, "none",                                           "flag byte: bit0 DAC running, bit1 capture busy, bit2 capture done, bit3 step train busy, bit4 SWD armed, bit5 sticky capture overflow (dropped bytes, an overlapping arm, or from v43 a writer burst cut because the STM32 took the bus; cleared by the next arm), bit6 control loop tripped (v30), bit7 always 0 (a 1 means the iCE40 is not driving MISO)"),
    ("LOAD_WAVE",       0x10, "len(2) + N data bytes",                          "none (fills the 4 KB waveform BRAM: up to 2048 16-bit samples for START_DAC, or the control loop's curve)"),
    ("START_DAC",       0x11, "period(2) + divider(2)",                         "none (shallow: loops the LOAD_WAVE BRAM, period in samples, <= 2048. A DAC sample takes max(divider, 4) + 75 clk48 on v67+ (16 MHz SCLK; v68+ at 24 MHz, set by DAC_CTRL: + 51; + 63 on v66, + 51 up to v65): v59+ floors the divider at 4 for the DAC8554's frame-gap timing (t9 >= 130 ns), v34-v58 at 3 (the DAC8551's 100 ns), earlier gateware at 0. v40+: the wire carries divider - 1 (the reload), and the gateware floors it at 3 (2 before v59))"),
    ("STOP_DAC",        0x12, "none",                                           "none (also leaves deep replay and the control loop, and cancels a start staged by DAC_ARM_ON_CAPTURE)"),
    ("START_DAC_PSRAM", 0x13, "base(3) + count(3) + divider(2)",                "none (v17+; DEEP replay: the iCE40 streams the waveform straight out of PSRAM, up to the full 8 MB / 4,194,304 16-bit samples; the MCU stages it into PSRAM over XSPI first; divider as START_DAC. Deep image only (FPGA_FEATURES bit1)). v52+: sent over a running replay it restarts the stream at the new base and length; until v51 the reader kept its old position, so STOP_DAC had to come first"),
    ("SET_DAC_STOP_AFTER", 0x14, "cycles(4)",                                    "none (v21+; arms the iCE40 to cut a concurrently running DAC `cycles` of the 24 MHz clk after the NEXT capture's t0, so the captured window shows the DAC switch off; cycles=0 disarms; send BEFORE the capture arm. v40+: one-shot, the capture's end clears it; until v39 it re-applied to every later capture)"),
    ("DAC_ARM_ON_CAPTURE", 0x19, "none",                                         "none (v27+; CO-TRIGGER: defer the NEXT DAC start (START_DAC / START_DAC_PSRAM) so it fires on the SAME hardware cycle as the next capture's t0 instead of immediately: DAC sample 0 == capture t0, sample-exact and jitter-free. The deep reader still prefills its FIFO at the (suppressed) start, so the first PSRAM sample pops at t0 with zero latency. Consumed by that one arm; STOP_DAC cancels a staged but uncaptured start. Sequence: [stage waveform], DAC_ARM_ON_CAPTURE, START_DAC(_PSRAM), SET_DAC_STOP_AFTER, CAPTURE)"),
    ("DAC_PROBE",       0x16, "none",                                           "v(2): the control loop's current DAC output (telemetry; pair with DAC_LOOP_IN_PROBE for the input it came from). Only meaningful on the loop image: the deep image has no loop engine and returns a tied-off 0, indistinguishable from 'the loop is holding 0 V'. Check FPGA_FEATURES bit0 first (the firmware refuses dac_loop_probe otherwise)"),
    ("DAC_LOOP_SRC",    0x1A, "src(1: 0=ADC, 1=fixed, 2=sweep) + fixed(2) + step(2)", "none (v29+; selects WHERE THE CONTROL LOOP'S INPUT COMES FROM. 0 = the live ADC (closed loop, the pre-v29 behavior and the power-on default). 1 = the `fixed` register (OPEN loop: the host holds one point of the curve so the DAC output can be metered against curve[fixed] with the ADC and analog front end out of the picture; the first bring-up test of a curve or output path). 2 = an internal accumulator that adds `step` to the input every control tick, mod 65536 (OPEN loop function of TIME: walks the whole curve at a deterministic rate, again with no ADC). `fixed` is also the sweep's START value. Legal whether or not the loop is armed: a RUNNING loop picks the new source/value up on its next tick, so the host can step through curve points without re-arming or re-uploading the curve. Registers persist across arms)"),
    ("DAC_LOOP_IN_PROBE", 0x1B, "none",                                         "in(2): the input value the control loop's LAST TICK actually indexed the curve with, whatever the source. In a fixed/sweep run there is no ADC in the path at all, so this (not ADC_PROBE) is the loop's input. (v29+; same image gate as DAC_PROBE)"),
    ("FPGA_FEATURES",   0x18, "none",                                           "features(1): which optional blocks THIS image carries: bit0 = closed-loop DAC (loop image), bit1 = deep DAC PSRAM replay (deep image), bit2 = sensor emulation (emulation image, v54), bit3 = the JTAG master (SPI_ARM flags bit 3; loop and deep images, v61), bit4 = the SWIM master (SPI_ARM flags bit 4; deep image only in v62-v64, no image since v65), bit5 = the bus masters (v65+: SWD, the SPI master and the I2C master, the SWD_*/SPI_* commands and SPI_ARM; loop and deep images. Clear on the emulation image, which has no bus-master engine: there the SWD/SPI commands are ignored and SPI_STATUS reads 0, so the firmware refuses them or swaps images first; up to v64 every image carried them and the bit reads 0). The images report the same VERSION, so gate on this, never on the version. The firmware swaps images by rewriting the iCE40 config flash and reconfiguring (JSON `fpga_image`), not with SB_WARMBOOT"),
    ("DAC_LOOP_INMAP",  0x1C, "in_zero(2) + in_gain(2, signed Q15) + in_trip(2) + flags(1: b0=map_en, b1=trip_en)", "none (v30+; AFFINE MAP FROM THE RAW INPUT COUNT ONTO THE CURVE INDEX, plus an over-range trip. The loop indexes the curve with the raw input value, which on an inverting/offset/wrapping analog front end means a real measurement window lands backwards inside a few percent of the curve. This makes the index idx = sat_0_2047(((in - in_zero) * in_gain) >> 15), where the subtract is 16-bit MODULAR (for a window under 32768 counts that is exactly the unwrapped distance, so an ADC that wraps mid-range costs nothing) and in_gain is SIGNED so an inverting front end is just a negative gain. Saturation is the physical clamp: below the window = index 0 (source unloaded), above = 2047 (past short-circuit). abs(in_gain) <= 1.0 (32767) is all that is useful: one curve entry per input count is the hardware limit. flags b0=0 restores the legacy idx = in>>5 exactly. b1 arms the trip: at an index >= in_trip the loop LATCHES tripped, forces the output to vmin until disarmed, and raises STATUS bit 6, the guard for a loop driving a real pass device into a shorted DUT. Registers persist across arms; the map describes the BENCH, not the curve. Loop image only: the deep image does not decode it)"),
    ("ADC_DECIM",       0x1D, "skip(2)",                                          "none (v79+; an ADC capture stores one conversion and drops the next skip ones (0..4095; bits 15..12 ignored). Persistent, 0 at power-up; it counts from the capture's t0, so send it before CAPTURE and never while an ADC capture runs (the spacing would change from the next stored sample on). CAPTURE's adc_div is then the CONVERSION period, and with n = skip + 1 the stored sample i is converted at t0 + (i+1) * n * adc_div, exactly where a capture at period n * adc_div puts it. For a slow capture while the control loop reads the ADC: the loop keeps getting a sample every adc_div clocks. Loop image only: the others do not decode it)"),
    ("ADC_RATE",        0x06, "period(2)",                                      "none (v79+; the free-running ADC converts every `period` clocks of 24 MHz from now on, the first time `period` clocks after this command: what ADC_PROBE and the control loop read. No capture is armed, so capture status, trigger, a staged co-trigger and PSRAM are untouched. Reset value 60. A later CAPTURE with an ADC count replaces it. Do not send it while an ADC capture runs: it would move the rest of its samples)"),
    ("START_DAC_LOOP",  0x15, "k(2) + vmin(2) + vmax(2) + tick_div(2)",          "none (v23+; IN-FABRIC CONTROL LOOP: each tick it takes an INPUT (the live ADC by default; see DAC_LOOP_SRC 0x1A for the fixed/sweep open-loop sources, v29), indexes the LOAD_WAVE curve as a LUT (target = curve[index], index from DAC_LOOP_INMAP, in>>5 without a map), damps v += k*(target-v) [k Q15], clamps [vmin,vmax] and drives the DAC: a deterministic transfer function with no host in the control path (a solar-panel/MPPT emulator is one curve you can load). Load the curve with LOAD_WAVE first; stop with STOP_DAC. Uses NO PSRAM so an LA capture can run alongside. PRESENT ONLY IN THE LOOP IMAGE (FPGA_FEATURES bit0): the deep image ties the engine off and both images report the SAME version, so gate on FPGA_FEATURES, never on the version; arming on the wrong image otherwise looks like it worked and drives nothing. vmin must be <= vmax: the clamp tests vmin first, so an inverted window pins the output at vmin. k is used as k[14:0] (>32767 wraps to a small gain); tick_div < 8 outruns the pipelined tick. v79+: the loop's DAC takes frames at its highest rate (divider 4) whatever the last START_DAC or replay used; before, it kept that one's divider)"),
    ("DAC_CTRL",        0x38, "flags(1: bit0 = set the stream control byte, bit1 = send one frame now, v68: bit2 = set the SCLK mode from bit3, v69: bit4 = set module lines low from bit5) + ctrl(1) + code(2)", "none (v49+; the CONTROL BYTE of the 24-bit DAC frame, for the quad DAC8554 on the analog v3r2 board. bit0: every later DAC start (START_DAC, START_DAC_PSRAM, START_DAC_LOOP) streams {ctrl, sample} instead of {0x00, sample}; persistent, 0 at power-up, so a DAC8551 board that never sends this is unchanged. DAC8554: ctrl = 0x10 | channel << 1 (LD1:LD0 = 01, update that channel). bit1: one {ctrl, code} frame goes out at the next sample slot of a running stream (that sample and the rest of the stream play one slot later), or right away when the DAC is idle, so another channel can be set while one streams. A second frame sent before the first went out replaces it: with a stream running, wait one sample period between frames. ctrl 0x00 on a DAC8554 writes channel A's buffer without updating any output. v68+: flags bit2 sets the DAC SCLK mode from bit3 (0 = 16 MHz, 3 clk48 per bit, the reset default; 1 = 24 MHz, 2 clk48 per bit), taken at the next DAC start like the control byte; a static frame on an idle engine always runs at 16 MHz. A DAC sample takes max(divider, 4) + 75 clk48 at 16 MHz, + 51 at 24 MHz. v69+: flags bit4 sets module lines low from bit5, at once; 0 at power-up. While it is 1, DAC_SCLK, DAC_DIN, DAC_SYNC, ADC_SCLK, ADC_SDI and ADC_CNVST are low, and the DAC and ADC engines are in reset: a DAC stream or frame is dropped, not resumed, and an ADC capture never finishes, except CAPTURE_TEST ramps, which run with the pins low. Read it back in TRIGGER_STATUS bit2. Older gateware ignores both bits)"),
    ("START_CAPTURE",   0x20, "count(2) + divider(2)",                          "none. RETIRED in v40 (ignored): send CAPTURE 0x31 with la_cnt=0; the firmware sends 0x20 only to gateware <= v39. (16-bit shallow ADC. CAPTURE DIVIDERS (here, START_MEASURE cap_div, CAPTURE adc_div/la_div, LA_CAPTURE) are the sample PERIOD in 24 MHz clk: rate = 24 MHz / divider EXACTLY on v32+; ADC floors it at 60, LA at 2. Gateware <= v31 sampled every divider+1 clk, so the firmware sends divider-1 there. v40+: the LA divider is period - 2 on the wire, and the ADC one is not floored in gateware: the firmware floors it at 60)"),
    ("ADC_PROBE",       0x21, "none",                                           "sample(2): live ADC, no PSRAM/CDC"),
    ("CAPTURE_TEST",    0x23, "mode(1: 1=ramp self-test, 0=real ADC)",          "none (persistent: while 1, every capture records a known ramp (+0x0101 per sample) instead of the ADC, which tests capture, writer, PSRAM and XSPI read-back without the analog path)"),
    ("PSRAM_CS",        0x25, "drive(1: 1=force PSRAM /CS low, 0=release)",      "none (boot self-test: does the iCE40 reach the /CE net?)"),
    ("START_MEASURE",   0x30, "count(2) + dac_div(2) + cap_div(2)",             "none. RETIRED in v40 (ignored): DAC_ARM_ON_CAPTURE + START_DAC + CAPTURE (ADC only); the firmware sends 0x30 only to gateware <= v39. (DAC preloaded; 16-bit count; cap_div is a capture divider, see START_CAPTURE; dac_div is not: a DAC sample takes max(dac_div, 4) + 51 clk48 on the v39 and older gateware that use it (3 before v59), see START_DAC)"),
    ("CAPTURE",         0x31, "adc_cnt(3) + adc_div(2, minimum 54 from v75 or 60 on v40–74) + la_cnt(3) + la_div(2)", "none (unified ADC+LA arm: one t0 for both producers, two PSRAM regions; both counts 24-bit; divider = sample period, see START_CAPTURE. v40+: the only capture arm; a count of 0 leaves that producer off and keeps its divider. v50+: la_div = 0xFFFF selects the LA CHANGE capture: 48 MS/s, only the ticks where a channel changed are stored, 3 bytes each = {delta(10), state(14)} LE, la_cnt in units of 256 ticks (5.33 us); the first event has delta 0 (state at t0), a keep-alive event at least every 1022 ticks, an event on the last tick, then END = a later event with delta 0. The stream stops at the ADC base (SET_CAPTURE_BASES, latched at the arm): the firmware sets it to the end of the free LA space before a change capture. A full ring, or that end, stops the capture early with CAP_OVF; the stream up to END stays exact, and END's state field says why it ended: 0 the full duration, 1 the ring was full, 2 the region end). v52+: sample i of each stream is taken at t0 + (i+1) * its divider - 3 clk, so ADC and LA samples with the same divider share a clk edge; until v51 the ADC's sample 0 was the conversion in flight at t0 (up to one period early, or up to the previous capture's period late). v53+: a raw LA at divider 2 runs with the ADC; until v52 the ADC overflowed (CAP_OVF) as soon as both ran with the LA at divider 2"),
    ("SET_CAPTURE_BASES", 0x32, "la_base(3) + adc_base(3)",                     "none (v22+; latches the PSRAM byte base of the ADC region for the next CAPTURE, so the firmware can place it below a resident deep-replay waveform; send BEFORE CAPTURE. la_base is ignored: the LA region always starts at 0)"),
    ("SET_TRIGGER",     0x33, "channel(1: LA wire index 0..13 = LA1..LA14) + mode(1: 0=off, 1=rising, 2=falling, 3=high, 4=low) + flags(1: bit0 = pre-trigger, v50+; other bits reserved, send 0)", "none (v35+; CAPTURE TRIGGER, gated start. Persistent until changed; applies to every later CAPTURE arm. With a mode set, the arm loads the producers but they start sampling only on the first clk cycle the condition holds on the synchronized LA levels; that cycle is t0, and the DAC co-trigger (DAC_ARM_ON_CAPTURE) fires and SET_DAC_STOP_AFTER counts from it. Re-arming with count 0 aborts a waiting capture. Mode 0 (and 5..7) = untriggered, identical to <= v34. Channels 14 and 15 read as 0. The firmware sends mode 0 after each triggered capture. Without flags bit0 there is no pre-trigger: the window is entirely POST-trigger, so the first sample is at t0. v50+: flags bit0 on an LA change capture (CAPTURE la_div = 0xFFFF) records from the arm and keeps the newest pre-trigger window in the LA ring (8192 words); only the post-trigger ticks count toward la_cnt, and the host finds the trigger la_cnt * 256 ticks before the stream's last tick)"),
    ("TRIGGER_STATUS",  0x34, "none",                                           "status(1): bit0 = waiting for the trigger (armed, condition not seen yet), bit1 = a triggered capture fired since the last arm (v35+), bit2 = module lines low (DAC_CTRL, v69+; 0 before), other bits 0"),
    ("CAPTURE_CRC_ADC", 0x35, "none",                                           "crc(2, LE): CRC-16 (poly 0x1021, init 0xFFFF, MSB first) of the bytes the last capture wrote to the ADC region, valid from CAP_DONE to the next arm; 0xFFFF when it wrote none (v80)"),
    ("CAPTURE_CRC_LA",  0x36, "none",                                           "crc(2, LE): the same for the LA region: raw samples, or a change capture's whole 6-byte words up to the one with END (v80)"),
    ("GPIO_SET",        0x40, "channel(0..13) + mode(0=low, 1=high, 2=hi-Z)",   "none"),
    ("GPIO_STEP",       0x41, "channel + steps(2) + delay_us(2)",               "none (v40+: the wire carries the half-phase in us minus 1)"),
    ("SET_LED",         0x42, "mask (bit0=green, bit1=yellow, bit2=red)",       "none"),
    ("GPIO_GET",        0x43, "none",                                           "levels(2): live LA1..LA14 pin levels (bit n = LA n+1) through a 2-flop synchronizer, bits 15:14 = 0 (v35+)"),
    ("STROBE_EDGE",     0x48, "cfg: bits 3:0 = LA wire (channel - 1), bits 5:4 = 0 off / 1 rising / 2 falling / 3 either, bit 6 = also replay the armed frames on that edge, bit 7 = include edge phase (v75)", "none (v70: the edge latch; the first matching edge of the synchronized level after this write latches the timestamp, STROBE_STATUS flags bit5, b2..b3. v71: a bit-6 replay that the MCU's chip select deferred keeps the edge's timestamp (flags bit3 says it was deferred), and while bit 6 is set the BUSY line (PG1) shows the latch, high once it fired, instead of the capture busy; a write without bit 6, or 0, gives BUSY back)"),
    ("STROBE_STATUS",   0x49, "none",                                           "4 bytes, repeating (v70): flags (bit0 unarmed edge*, bit1 armed, bit2 replaced*, bit3 deferred*, bit4 collision*, bit5 edge latched, bit6 capture started*, bit7 replay running, but a read during replay is dropped so wait for completion and check the count; * sticky, cleared by this read, not by an arm's reply), apply_count (bits 3:0, bit4 = rejected arm until next arm from v72, bit6 = valid edge phase and bit5 = early half from v75 when requested), timestamp(2, LE): the free-running 16-bit counter on the 24 MHz clk at the last replay start, unarmed edge or edge-latch edge"),
    ("STROBE_ARM",      0x4A, "frames until CSn rises: each [n][n bytes] (a 0 length ends them), at most 64 bytes (v72 rejects incomplete or oversized lists before replay). The sender must never include STROBE_ARM as a replayed command", "the STROBE_STATUS bytes, one per payload byte (v70: on the next rising edge of mcu_strobe, STM32 PF15 / iCE40 pin 48, the frames are replayed into the command decoder, one byte every 8 clk, each as its own frame; a new STROBE_ARM replaces an armed one)"),
    ("SWD_ARM",         0x50, "swclk_ch + swdio_ch + nreset_ch(ignored since v37, send 0xFF)", "none (nRESET is the pod's own pin, not an LA channel)"),
    ("SWD_FEED",        0x51, "len(2) + N remote_bitbang bytes",                "none (in SPI mode: data bytes to shift out, <= 512 per feed)"),
    ("SWD_READ",        0x52, "len(2)",                                         "N sample bytes (SWD), or the bytes clocked in (SPI mode), or 4 bytes per queued read (SWD_QFEED)"),
    ("SWD_DISARM",      0x53, "none",                                           "none (releases the pins, SWD and SPI mode)"),
    # SPI master (v44): the SWD engine's second job.  SPI_ARM takes over the engine; SWD_FEED
    # then queues data bytes (<= 512 per feed) that the engine shifts out, and SWD_READ returns
    # the bytes it clocked in.  SWD_DISARM releases the pins.  v45: bit 0 goes out first and the
    # first bit clocked in lands in bit 0 (the SWD sequencer's order): send bytes bit-reversed
    # for an MSB-first device and reverse the reply.
    ("SPI_ARM",         0x55, "sck_ch + mosi_ch + miso_ch + cs_ch + half(24 MHz clk per half period, 2..63; v55+: 2..127, bit 7 ignored) + flags(bit0 = CPOL; v55+: bit1 = invert SCK for SPI modes 1 and 2, flags = CPOL | (CPOL xor CPHA) << 1; bit2 = I2C master; v61+: bit3 = JTAG master; v62+: bit4 = SWIM master)", "none (v44+; CS starts released, driven high. v45+: bit 0 first on the wire, see the comment above. v55+ I2C master: sck_ch = SCL, mosi_ch = miso_ch = SDA, cs_ch = SCL again (read back for clock stretching), both open drain; SWD_FEED bytes are tokens 1 START, 2 STOP, 3 WRITE (the next byte is the data; reply {0, nack}), 4 READ+ACK, 5 READ+NACK (reply = the byte), MSB first on the wire, see i2c_master.v. v61+ JTAG master (flags 0x08): sck_ch = TCK, mosi_ch = TDI, miso_ch = TDO, cs_ch = TMS, all driven, TCK rests low; SWD_FEED bytes are CMSIS-DAP DAP_JTAG_Sequence sequences (info byte: bits 5:0 cycles, 0 = 64, bit6 TMS, bit7 capture TDO; then ceil(n/8) TDI bytes, bit 0 first) and a capturing sequence appends ceil(n/8) TDO bytes to the reply buffer; SPI_STATUS covers it, see jtag_seq.v. v62+ SWIM master (flags 0x10; the STM8's one-wire debug interface, ST UM0470): mosi_ch = miso_ch = the SWIM wire, OPEN DRAIN (pulled low or released, never driven high; sck_ch and cs_ch are not driven), SWD_FEED bytes are tokens 1 ENTRY (entry pulse train, then measures the chip's sync pulse; reply: its length in clk, 2 bytes LE), 2 CMD (bits 5:3 = command), 3 TXB (the next byte is the data), 4 RXB (reply = the byte), 5 CFG (the next 3 bytes: speed + retries, timeout, line-high wait), 6 REPORT (reply: ACK count, NACK count, flags), ROTF and WOTF are composed from them (CMD, TXB for N and the address, then RXB or TXB per byte); SWD_QSTATUS flags: bit7 timeout, bit5 NACK retries used up, bits4:2 NACK count, bit1 stopped, bit0 busy; see swim_engine.v and docs/swim-gateware.md)"),
    ("SPI_CS",          0x56, "level (1 = assert CS low, 0 = release high)",    "none (v44+; only change it while SPI_STATUS says idle)"),
    # SWD transfer queue (v45): whole SWD transfers run by the fabric (see swd_engine.v).
    ("SWD_QFEED",       0x58, "len(2) + transfers: request byte (the 8-bit SWD packet), + 4 data bytes for a write", "none (v45+; needs SWD_ARM; the reply buffer gets 4 bytes per read, read back with SWD_READ)"),
    ("SWD_QCONFIG",     0x59, "half(clk per SWCLK half period, 2..63) + idle(cycles after each transfer, 0..31)", "none (v45+)"),
    ("SWD_QSTATUS",     0x5A, "none",                                           "qptr_lo(1) + flags(1): bit0 busy, bit1 stopped, bits4:2 the ACK of the last transfer, bit5 read parity error, bit6 qptr bit 8 (queue bytes consumed; a stopped transfer consumed its request byte only) (v45+); v55+: bit7 = the I2C master lost arbitration (its queue stopped; SPI_ARM clears it)"),
    ("SPI_STATUS",      0x57, "none",                                           "status(1): bit0 = SPI mode armed (v55+: or the I2C master), bit1 = busy (bytes queued or shifting; v55+: or I2C tokens, v79+ not those left after a lost arbitration) (v44+)"),
    ("I2C_CONFIG",      0x60, "target(0..3) + addr7 + sda_ch + scl_ch + flags + page + mask + drdy", "none (v54+, emulation image only (FPGA_FEATURES bit2), like every I2C_*/EMU_*/SPIT_* command and UART2. Configures one of the 4 emulated I2C targets (sda_ch/scl_ch: LA wire index 0..13; targets may share a bus). flags: bit0 enable, bit1 16-bit register addressing (two pointer bytes, high byte first; the image is the 256-byte window whose high address byte is `page`, outside it reads 0x00 and writes are ignored), bits3:2 while_busy (0 flag: reads go on and BUSY registers OR in `mask`; 1 nack: a read address is not acknowledged while converting; 2 stretch: the read address is acknowledged, then SCL is held low until the conversion ends), bit4 mute fault (the address is not acknowledged), bit5 bus_stuck fault (SDA held low until a config clears it; the firmware bounds it). page: the high address byte of the 16-bit window; with 8-bit addressing (bit1 clear) its bits 1:0 select the pointer mode (v54, from firmware 3.10.2; earlier firmware sends 0): 0 bytes, 1 word registers (pointer p addresses image bytes 2p and 2p+1, MSB first, so 16-bit registers at consecutive pointers do not overlap and reads and writes run on into the next register; p bit7 is ignored, so 0x80..0xFF alias 0x00..0x7F), 2 command map (two pointer bytes h, l, high byte first: image byte h holds a base and the command points at image byte base XOR l, so 16-bit commands with any high bytes share the 256-byte image; the firmware lays out the bases and answers, and an unmapped h reads whatever its byte points at); 3 is the command map. drdy: bits1:0 data-ready mode (0 off, 1 pulse, 2 level), bit2 active high, bit3 assert at the end of each conversion; the pin is chosen with EMU_PINMAP. Rewriting the config of a running target keeps its bus state, so faults can be toggled mid-transfer. Until v53: one target, addr7 + sda_ch + scl_ch + flags + trig_reg + busy_reg + busy_mask + conv(2))"),
    ("I2C_DISABLE",     0x61, "target(0..3)",                                    "none (v54+: clears that target's enable bit only; until v53 no payload, the one target)"),
    ("I2C_LOAD_REGS",   0x62, "target(0..4) + start_addr + len(2) + N data bytes", "none (v54+: the register image of a target; target 4 is the SPI target. Each byte = the DATA byte of an image word; I2C_LOAD_ATTRS sets the attribute byte)"),
    ("I2C_READ_REGS",   0x63, "target(0..4) + start_addr + len(2)",              "N bytes (v54+: read back the data bytes, DUT writes included)"),
    ("I2C_STATUS",      0x64, "target(0..4)",                                    "pad(1) + flags(1) + wr_count(1) (v54+). The pad byte is sent while the target's snapshot loads. I2C targets: flags bit7 enabled, bit6 busy (converting), bit5 data ready asserted, bits4:2 bus state (0 idle, 1 address, 2 ack, 3 write, 4 stretching, 5 read, 6 read ack, 7 not addressed), bit1 the pointer is inside the image window. SPI target (4): flags bit7 enabled, bit6 CS asserted; v79+: bit4 CS was asserted at any time since the last status of this target (an I2C_READ_REGS in between can have returned stale bytes), bits1:0 how often wr_count went round since then (3 = three or more, it stays there). This status read takes bit4, bits1:0 and wr_count in one clk and starts bit4 and bits1:0 again, so the DUT's writes since the last one are (wr_count - the last) mod 256, plus 256 for each time round beyond the one that a smaller wr_count shows. A reply that got lost took them too: count the writes as missed. wr_count counts the DUT's data bytes inside the window (mod 256; read-only registers included, pointer bytes not); it is also the write pointer of the target's write log (I2C_READ_LOG). Until v53: 7 bytes armed, xfer count(2), write count(2), last register, last value"),
    ("I2C_LOAD_ATTRS",  0x6A, "target(0..4) + start_addr + len(2) + N attribute bytes", "none (v54+; the attribute byte of each image word: bit0 TRIG (a DUT write here starts a conversion), bit1 CMD (the DUT setting the pointer here starts one: commanded sensors), bit2 BUSY (while converting, reads OR in the target's mask), bit3 FIFO (reads pop the shared FIFO; the pointer does not advance past it), bit4 CLR (reading it clears a data-ready level), bit5 RO (DUT writes are not stored, still counted), bits7:6 TIME (which of the target's 4 conversion times TRIG/CMD start). The SPI target honours FIFO and RO only)"),
    ("I2C_READ_ATTRS",  0x6B, "target(0..4) + start_addr + len(2)",              "N attribute bytes (v54+)"),
    ("I2C_TIMES",       0x6C, "target(0..3) + index(0..3) + time_us(2)",         "none (v54+; conversion time `index` of a target, 0..65535 us; a TRIG/CMD register's TIME bits pick the index. A conversion reads as busy from the DUT's write until the time has passed)"),
    ("I2C_DRDY",        0x6D, "target(0..3) + action(1: 1 assert, 0 deassert)",  "none (v54+; firmware data-ready command: assert starts a pulse of EMU_CONFIG's width in pulse mode, or raises the level in level mode (a CLR register read or deassert drops it))"),
    ("EMU_PINMAP",      0x6E, "7 bytes: per LA wire 2c (low nibble) and 2c+1 (high nibble), a driver code", "none (v54+; which emulated output owns each LA wire: 0 none, 1 I2C bus line (open drain: pulled low by any target configured on it, else released), 2..5 data ready of target 0..3, 6 the SPI target's MISO, 7 UART2 TX. Priority under SWD/SPI master and the stepper, over the UART proxy and GPIO_SET. Inputs (SCL, CS, SCK, MOSI, UART2 RX) need no entry. Power-up: all 0)"),
    ("EMU_CONFIG",      0x6F, "dr_width_us(1) + flags(1: bit0 flush the FIFO)",  "none (v54+; the data-ready pulse width of every target, 1..255 us, power-up 50; bit0 empties the shared FIFO)"),
    ("LA_CAPTURE",      0x69, "count(3) + divider(2)  (24-bit samples; 2 B/sample)", "none. RETIRED in v40 (ignored): send CAPTURE 0x31 with adc_cnt=0; the firmware sends 0x69 only to gateware <= v39. (Deep PSRAM stream up to 8 MB, the MCU reads it back over XSPI; divider = sample period, see START_CAPTURE)"),
    ("UART_CONFIG",     0x70, "rx_ch + tx_ch + div(3) + flags",                 "none (div = 24 MHz clk per bit, 2 .. 2^18-1; v40+ takes it as sent, the firmware clamps). flags: bit0 enable; v56+: bit1 parity bit after the 8 data bits, bit2 odd parity (else even), bit3 two stop bits (all 0 = 8N1); v57+: bit4 half duplex (TX open drain: 0 drives low, 1 releases; rx_ch may equal tx_ch; RX ignores the line while TX sends a frame, so no echo); v58+: bit5 DE: drive an RS-485 transceiver's DE + /RE on the LA channel in rx_ch's high nibble (rx_ch bits 3:0 stay the RX channel), push-pull, active while a byte is queued or a frame is being sent (from before the first start bit to the end of the last stop bit), bit6 DE active low. The receiver checks parity and the first stop bit"),
    ("UART_DISABLE",    0x71, "none",                                           "none (v79+: a disabled UART, this one or UART2, drops the bytes still in its two FIFOs)"),
    ("UART_WRITE",      0x72, "len(2) + N data bytes",                          "none (TX FIFO)"),
    ("UART_READ",       0x73, "len(2)",                                         "N bytes (RX FIFO)"),
    ("UART_STATUS",     0x74, "none",                                           "3 bytes: rx_avail(2) (the second byte's bit0 is rx_avail bit 8; v56+: its bit1 is a sticky parity error, the byte itself kept), flags: bit0 tx_full, bit1 tx_empty, bit2 rx_overflow (sticky; reading the status clears it), bit3 armed; v48+: bit4 UART2 tx_full, bit5 UART2 tx_empty, bit6 UART2 armed; v52+: bit7 rx framing error (sticky like rx_overflow: a frame's stop bit read low, a break or the wrong baud; that byte is dropped, and a held-low line is one error). v56+: the sticky flags clear after the block's last byte is read; until v55 they cleared before bytes 1 and 2 went out, so they always read 0. v79+: the count and the sticky flags are one snapshot taken with the opcode, and the flags clear with it: an error after that shows in the next status"),
    ("UART_CONFIG2",    0x7D, "ext + de_ch + rx_ch + tx_ch + div(3) + flags",  "none (v60+; UART_CONFIG with two bytes in front, so the next UART options have room: flags is UART_CONFIG's (bits 0-6, bit7 reserved, send 0), rx_ch is the RX channel only (its high nibble is ignored), de_ch is DE's LA channel (bits 3:0) when flags bit5 is set, ext is reserved for the next UART option (send 0). The firmware sends it from gateware v60 on and keeps UART_CONFIG for older gateware; UART_CONFIG stays decoded)"),
    ("UART2_CONFIG",    0x75, "rx_ch + tx_ch + div(3) + flags",                 "none (v48+; a second UART, for streams the pod sends the DUT while the UART proxy keeps its console, e.g. NMEA sentences of an emulated GPS receiver. Payload laid out as UART_CONFIG; flags bit0 = enable, so a config with enable 0 disarms it. v54+: emulation image only; RX on rx_ch (UART2_READ / UART2_STATUS), and TX reaches its pin through EMU_PINMAP code 7; until v53 TX only, rx_ch ignored and tx_ch driven directly)"),
    ("UART2_WRITE",     0x76, "len(2) + N data bytes",                          "none (v48+; UART2's 256-byte TX FIFO. UART_STATUS bit4 reports it full)"),
    ("UART2_READ",      0x77, "len(2)",                                         "N bytes (v54+; UART2's 256-byte RX FIFO, like UART_READ)"),
    ("UART2_STATUS",    0x78, "none",                                           "rx_avail_lo(1) + flags(1) (v54+): flags bit0 rx_avail bit 8, bit3 tx_full, bit4 tx_empty, bit5 armed, bit6 rx overflow, bit7 rx framing error (both sticky; reading the status clears them)"),
    ("EMU_FIFO_WRITE",  0x7A, "len(2) + N data bytes",                          "none (v54+; push bytes into the shared 2048-byte sensor FIFO that FIFO registers pop; bytes beyond a full FIFO are dropped and set the overflow flag)"),
    ("EMU_FIFO_STATUS", 0x7B, "none",                                           "stat(2) (v54+), little-endian: bit0 the head byte is loaded, bits11:1 the bytes behind it (level = the two added, 0..2048), bit14 overflow (a push into a full FIFO), bit15 underflow (a FIFO register read while empty, which reads 0x00; v79+: the SPI target takes a byte when the DUT samples its first bit, until v78 modes 0 and 2 also took the byte after each read); both sticky, reading the status clears them"),
    ("I2C_READ_LOG",    0x79, "target(0..4) + start(1) + len(2)",                "len bytes (v54+): the target's write log, a ring of 32 entries {address, value} (2 bytes each; address = the offset inside the window) at entry index wr_count mod 32: entry k holds the DUT's data byte number k (mod 32, counted like I2C_STATUS wr_count). start = 2 x the first entry index (mod 64, the ring wraps); like I2C_READ_REGS the first reply byte repeats, so ask for 2n + 1 bytes and drop the first. The firmware keeps its own count per target, reads the entries between it and wr_count, and has lost entries when wr_count moved by more than 32 since its last read (the rules of a sensor definition then see only the last 32 writes)"),
    ("SPIT_CONFIG",     0x7C, "cs_ch + sck_ch + mosi_ch + flags + read_bit + inc_bit + addr_mask", "none (v54+; the emulated SPI target (register image, attributes, status and write log = target 4 of the I2C_* commands; only the FIFO and RO attributes apply). flags: bit0 enable, bit1 CPHA, bit2 CPOL (mode = CPOL*2 + CPHA), bit3 mute fault (MISO stays released), bits5:4 dummy bytes between the address and the data (0..3). The first byte of a transfer is the address byte: read_bit = bit position (bits2:0) + the value that means read (bit7); inc_bit = the same for an auto-increment flag, bit6 set when there is one (without one the address always increments); addr_mask = the address bits. CS active low; MISO goes out through EMU_PINMAP code 6, driven only while CS is low (0 during the address and dummy bytes and for writes). SCK up to about 2 MHz)")
]

# Opcodes the gateware no longer decodes (an incoming one is ignored until CSn rises).  They are
# not emitted into the headers; the table keeps their values from being reused.
# (value, name, removed in, why)
RETIRED = [
    (0x17, "WARMBOOT",     "v24", "SB_WARMBOOT cannot work on this board: the iCE40 config flash shares the PSRAM bus. The loop and deep images are swapped by rewriting the config flash (JSON `fpga_image`)."),
    (0x22, "READ_CAPTURE", "v17", "captures are read back from PSRAM over XSPI, never through a BRAM read-back opcode."),
    (0x54, "SWD_STATUS",   "v17", "never sent by the STM32 firmware."),
    (0x65, "I2C_LA_START", "v24", "the on-FPGA I2C-bus sampler was removed; `sensor_la` captures the two I2C pins through CAPTURE and the firmware repacks them."),
    (0x66, "I2C_LA_READ",  "v24", "as I2C_LA_START."),
    (0x67, "LA_START",     "v17", "the shallow BRAM LA sampler is not built; deep LA captures go to PSRAM."),
    (0x68, "LA_READ",      "v17", "as LA_START."),
]

# System logic-clock frequency — the SINGLE source for both the gateware
# (engine CLK_MHZ params, divider math) and the firmware (FPGA_HFOSC_HZ used to
# turn requested rates/baud into dividers).  They must match the silicon; keeping
# them in one place stops the gateware and firmware clocks from drifting apart.
SYS_CLK_MHZ = 24

# clk48, the external 48 MHz clock that feeds the PSRAM serializers and the DAC engine.
# No divider is computed against it: the ADC engine and the whole capture datapath run on
# the 24 MHz SYS_CLK (clk = clk48 / 2) since the single-clock collapse, so ADC and LA
# dividers use FPGA_HFOSC_HZ (signal_engine.c adc_capture_hz).  Kept for reference only.
CAPTURE_CLK_MHZ = 48

# DAC8551 waveform-sequencer clock.  In the v2 gateware (>= v13) the DAC engine runs
# on clk48 (48 MHz) for a ~2x update rate; the STM32 firmware turns requested DAC
# rates into dividers against THIS clock.  (The retired v1/RP2350 gateware kept its DAC
# on the 24 MHz HFOSC; gen_sys_h(dac48=False) is that variant.)
DAC_CLK_MHZ = 48

# PSRAM regions (v2 gateware).  The 8 MB APS6404L is shared by three streams that
# now TIME-MULTIPLEX the one quad bus via psram_bus_arbiter (>=v18), so a deep DAC
# replay can run at the same time as an ADC/LA capture as long as their regions do
# not overlap.  Layout:
#
#     0x000000  +-----------------+  LA_BASE   — LA capture grows UP from the front
#               |  LA capture     |
#     0x400000  +-----------------+  ADC_BASE  — ADC capture (fixed base)
#               |  ADC capture    |
#   dac_base -> + - - - - - - - - +  <- DYNAMIC: TOTAL - dac_bytes (firmware-computed,
#               |  DAC replay     |            sent per-command in CMD_START_DAC_PSRAM;
#     0x800000  +-----------------+  TOTAL      the reader base is the one dynamic knob)
#
# Why this arrangement: the DAC replay base is ALREADY a per-command knob (the reader
# takes base_addr from the 0x13 payload), while the capture writer bases are compile-
# time gateware params — so we anchor the fixed thing (LA) at 0 and float the dynamic
# thing (DAC) down from the top.  Both LA and DAC are 2 B/sample, giving the clean
# budget max_LA_samples = (dac_base - LA_BASE)/2 = (TOTAL - dac_bytes)/2 when ADC is
# idle.  ADC+LA dual capture still uses the static 4 MB / 4 MB split below.  Nothing in
# the gateware bounds a stream to its region (addresses just increment / loop), so the
# firmware sample-count caps (static below + the dynamic guard in signal_engine) are
# the authoritative guard against a stream overrunning its neighbour.
PSRAM_TOTAL    = 0x800000   # APS6404L: 8 MB total
PSRAM_LA_BASE  = 0x000000   # LA region: FRONT of memory (grows up; ceiling = dac_base)
PSRAM_ADC_BASE = 0x400000   # ADC region: 4 MB (fixed base; ADC+LA dual uses [4MB,8MB))

# DEEP DAC replay (v2 >= v17 gateware, OP_START_DAC_PSRAM 0x13).  No fixed base: the
# waveform is placed at the TOP of PSRAM, base = TOTAL - dac_bytes, computed by the
# STM32 (which knows the total length from load_bin `total`) and sent in the 0x13
# payload.  DAC-only use can still fill all 4,194,304 sample slots (base -> 0).
PSRAM_DAC_TOP  = 0x800000   # DAC replay grows DOWN from here (= TOTAL)

BANNER_V = "// GENERATED by tools/gen_protocol.py — DO NOT EDIT.  Edit the table there.\n"
BANNER_C = "/* GENERATED by tools/gen_protocol.py — DO NOT EDIT.  Edit the table there. */\n"

def gen_vh():
    w = max(len(n) for n, *_ in OPCODES)
    lines = [BANNER_V, "// Bench-pod SPI command opcodes (gateware side).\n\n"]
    for name, val, *_ in OPCODES:
        lines.append(f"    localparam OP_{name.ljust(w)} = 8'h{val:02X};\n")
    return "".join(lines)

def gen_h():
    w = max(len(n) for n, *_ in OPCODES)
    lines = [BANNER_C,
             "/* Bench-pod SPI command opcodes (firmware side). */\n",
             "#ifndef CMD_OPCODES_H\n#define CMD_OPCODES_H\n\n"]
    for name, val, *_ in OPCODES:
        lines.append(f"#define CMD_{name.ljust(w)} 0x{val:02X}u\n")
    lines.append("\n#endif /* CMD_OPCODES_H */\n")
    return "".join(lines)

MD_INTRO = """\
The STM32H563 is the SPI master and the iCE40 the slave (`spi_slave.v`, decoded by
`cmd_dispatch.v`). One transaction is one command: CSn falls, the first byte is the opcode,
the payload follows, and reply bytes shift out on MISO while the master clocks dummy bytes.
CSn rising ends the command; an unknown opcode is ignored until then. Multi-byte fields are
little-endian. Bulk data does not go over this link: captures and deep-replay waveforms move
through the shared PSRAM, which the STM32 reads and writes over its own XSPI port.

"vNN" is the gateware version (the VERSION reply) a command or behavior first appeared in.
The firmware reads it at boot and gates newer commands on it (`*_MIN_GW` in
`stm32h563/src/signal_engine.h`). The three images (loop, deep and, from v54, emulation)
report the same version, so image-specific commands are gated on FPGA_FEATURES instead. v54
moved the emulated sensors (every I2C_*, EMU_*, SPIT_* and UART2_* command) into the emulation
image only; the loop and deep images ignore those opcodes.

"""

def gen_md():
    lines = ["<!-- GENERATED by tools/gen_protocol.py. DO NOT EDIT: edit the tables there. -->\n",
             "# Bench-pod SPI command protocol\n\n",
             MD_INTRO,
             "| Opcode | Command | Payload (master to FPGA) | Reply (MISO) |\n",
             "|---|---|---|---|\n"]
    for name, val, payload, reply in OPCODES:
        lines.append(f"| 0x{val:02X} | {name} | {payload} | {reply} |\n")
    lines.append("""
**v75 edge timing.** Write STROBE_EDGE with bit 7 set for 20.83 ns resolution. The
timestamp still wraps every 65536 control clocks. Relative to a matched reference
strobe, center a valid early half one quarter tick before the coarse timestamp
and a valid late half one quarter tick after it. The preceding 48 MHz pair's
second sample disambiguates the two halves. Detection and replay stay at 24 MHz.
Deferred replay keeps the edge phase. A new edge configuration or replacement
timestamp clears phase metadata. Earlier images ignore the request and clear both
bits. Always check the low four count bits and the rejection flag separately.

**v75 ADC capture.** Periods of 54–59 clocks select an 18-cycle conversion wait.
At 60 or more the wait remains 24 cycles. Both use the same 12 MHz serial clock,
and the first conversion still starts at the capture origin plus divider minus
three control clocks.
""")
    lines += ["\n## Retired opcodes\n\n",
              "The gateware ignores these. Their values stay reserved.\n\n",
              "| Opcode | Command | Removed in | Why |\n",
              "|---|---|---|---|\n"]
    for val, name, gone, why in RETIRED:
        lines.append(f"| 0x{val:02X} | {name} | {gone} | {why} |\n")
    return "".join(lines)

def gen_sys_vh():
    # NB: no PSRAM_DAC_BASE — the DAC reader takes its base from the 0x13 command
    # (dynamic, top-anchored by firmware), so the gateware needs no DAC constant.
    return (BANNER_V + "// System logic-clock frequency + PSRAM capture regions (gateware side).\n\n"
            f"`define SYS_CLK_MHZ {SYS_CLK_MHZ}\n"
            f"`define PSRAM_LA_BASE  24'h{PSRAM_LA_BASE:06X}\n"
            f"`define PSRAM_ADC_BASE 24'h{PSRAM_ADC_BASE:06X}\n")

def gen_sys_h(dac48=False):
    # v2 (stm32h563) runs the DAC on clk48 (48 MHz) and computes DAC dividers against
    # DAC_CLK_HZ; v1 (rp2350) keeps the DAC on the 24 MHz HFOSC and omits DAC_CLK_HZ.
    hfosc_uses = "UART / I2C-LA / LA / ADC" if dac48 else "DAC / UART / I2C-LA"
    dac_block = (
        "/* DAC8551 waveform-sequencer clock.  Gateware >= 13 runs the DAC engine on clk48\n"
        "   (48 MHz) for a ~2x update rate (smoother output), so the DAC divider maths use\n"
        "   this, NOT FPGA_HFOSC_HZ.  Older gateware ran the DAC at FPGA_HFOSC_HZ (24 MHz).\n"
        "   One sample takes divider + 75 clocks on gateware v67+, + 63 on v66, + 51 before (la_rate.h dac_seq_overhead_clk). */\n"
        f"#define DAC_CLK_HZ {DAC_CLK_MHZ}000000u\n\n"
    ) if dac48 else ""
    return (BANNER_C + "#ifndef FPGA_CONFIG_H\n#define FPGA_CONFIG_H\n\n"
            "/* iCE40 control-plane logic-clock frequency — match the gateware\n"
            f"   (see top*.v).  {hfosc_uses} dividers are computed against this. */\n"
            f"#define FPGA_HFOSC_HZ {SYS_CLK_MHZ}000000u\n\n"
            + dac_block +
            "/* clk48, the PSRAM serializer and DAC clock.  Not used for ADC or LA dividers:\n"
            "   the capture datapath runs on FPGA_HFOSC_HZ (signal_engine.c adc_capture_hz). */\n"
            f"#define FPGA_CAPTURE_HZ {CAPTURE_CLK_MHZ}000000u\n\n"
            "/* PSRAM regions (>=v18: LA at the FRONT, ADC fixed at 4 MB, DAC replay\n"
            "   floating down from the TOP).  psram_bus_arbiter time-multiplexes the one\n"
            "   quad bus so DAC replay + an ADC/LA capture can run concurrently in disjoint\n"
            "   regions.  Read each capture region back over XSPI at these bases. */\n"
            f"#define FPGA_PSRAM_LA_BASE  0x{PSRAM_LA_BASE:06X}u   /* LA: front of memory   */\n"
            f"#define FPGA_PSRAM_ADC_BASE 0x{PSRAM_ADC_BASE:06X}u   /* ADC: fixed 4 MB base   */\n"
            f"#define FPGA_PSRAM_TOTAL    0x{PSRAM_TOTAL:06X}u   /* 8 MB APS6404L          */\n"
            f"#define FPGA_PSRAM_DAC_TOP  0x{PSRAM_DAC_TOP:06X}u   /* DAC grows DOWN from here */\n\n"
            "/* STATIC per-region caps (2 B/sample) for ADC+LA DUAL capture (no DAC resident):\n"
            "   LA lives in [LA_BASE, ADC_BASE), ADC in [ADC_BASE, TOTAL) — each 4 MB / 2 M\n"
            "   samples.  These are the authoritative guard for the dual-capture case; the\n"
            "   DYNAMIC single-capture + DAC-resident caps are computed in signal_engine.c. */\n"
            f"#define FPGA_LA_PSRAM_MAX_SAMPLES ((FPGA_PSRAM_ADC_BASE - FPGA_PSRAM_LA_BASE) / 2u)\n"
            f"#define FPGA_ADC_CAP_MAX_SAMPLES  ((FPGA_PSRAM_TOTAL    - FPGA_PSRAM_ADC_BASE) / 2u)\n\n"
            "/* DEEP DAC replay (>=v17 gateware, CMD_START_DAC_PSRAM 0x13).  base is TOP-\n"
            "   anchored: FPGA_DAC_BASE_FOR(bytes) = TOTAL - bytes.  DAC-only use can still\n"
            "   span the whole chip (base -> 0).  When a waveform is resident the LA/ADC caps\n"
            "   shrink to keep the capture below dac_base (see signal_engine.c). */\n"
            f"#define FPGA_DAC_REPLAY_MAX_SAMPLES (FPGA_PSRAM_TOTAL / 2u)\n"
            f"#define FPGA_DAC_BASE_FOR(bytes)    ((uint32_t)FPGA_PSRAM_DAC_TOP - (uint32_t)(bytes))\n"
            "\n#endif /* FPGA_CONFIG_H */\n")

TARGETS = {
    "ice40/src/cmd_opcodes.vh":      gen_vh,
    "ice40/src/sys_config.vh":       gen_sys_vh,
    "stm32h563/src/cmd_opcodes.h":   gen_h,
    "stm32h563/src/fpga_config.h":   lambda: gen_sys_h(dac48=True),
    "ice40/PROTOCOL.md":             gen_md,
}

def main():
    live = [v for _, v, *_ in OPCODES]
    reused = sorted(set(live) & {v for v, *_ in RETIRED})
    if len(set(live)) != len(live) or reused:
        sys.stderr.write(f"gen_protocol: duplicate or retired opcode values in OPCODES: {reused}\n")
        return 1
    check = "--check" in sys.argv
    stale = []
    for rel, fn in TARGETS.items():
        path = os.path.join(REPO, rel)
        want = fn()
        have = open(path).read() if os.path.exists(path) else None
        if check:
            if have != want:
                stale.append(rel)
        else:
            with open(path, "w") as f:
                f.write(want)
            print(f"wrote {rel}")
    if check:
        if stale:
            sys.stderr.write("STALE (run tools/gen_protocol.py): " + ", ".join(stale) + "\n")
            return 1
        print("protocol files up to date")
    return 0

if __name__ == "__main__":
    sys.exit(main())
