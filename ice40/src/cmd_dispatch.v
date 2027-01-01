// ============================================================================
// cmd_dispatch.v — command FSM sitting between spi_slave and the engines.
//                  Decodes one SPI transaction at a time.
//
// Protocol:
//   First byte received after CSn↓ is CMD.  Subsequent bytes are arguments
//   or payload depending on CMD.  Responses are presented on tx_byte so the
//   spi_slave shifts them out on MISO during the next read cycles.
//   CSn↑ resets back to IDLE.
//
// Commands: the opcode values come from cmd_opcodes.vh and the payload/reply of each
// one is documented in ice40/PROTOCOL.md, both generated from the single table in
// tools/gen_protocol.py (the firmware's cmd_opcodes.h comes from the same table).  This
// header used to repeat that list and drifted from it; the case items below carry the
// per-command notes.  Since v40 CAPTURE (0x31) is the only capture arm: START_CAPTURE
// 0x20, START_MEASURE 0x30 and LA_CAPTURE 0x69 fall to `default` and are ignored, as
// are the retired opcodes listed at the end of PROTOCOL.md.
// ============================================================================

module cmd_dispatch #(
    parameter ADDR_W           = 12,
    parameter REPLY_AW         = 9,
    parameter GATEWARE_VERSION = 8'd5,  // fallback only — each top overrides this
    parameter [7:0] FEATURES = 8'h01    // FPGA_FEATURES: bit0=closed-loop, bit1=deep-replay
                                        // via engine_block (v1 -> 5, v2 -> 9)
)(
    input  wire              clk,
    input  wire              rst,

    // SPI slave interface
    input  wire [7:0]        rx_byte,
    input  wire              rx_valid,
    output reg  [7:0]        tx_byte,
    input  wire              cs_active,

    // Waveform BRAM write port (LOAD_WAVE drives this)
    output reg               wave_we,
    output wire [ADDR_W-1:0] wave_waddr,
    output wire [7:0]        wave_wdata,

    // DAC engine control
    output reg               dac_start,
    output reg               dac_stop,
    // Co-trigger arm (OP_DAC_ARM_ON_CAPTURE 0x19, v2 >= v27): 1-cycle strobe that tells the top
    // to defer the NEXT dac_start until the next capture arm (dac_pend), so the DAC and the
    // capture start on the same cycle.  See top_v2.v.
    output reg               dac_cotrig_stb,
    output reg  [ADDR_W:0]   dac_period,    // 0..1<<ADDR_W (needs ADDR_W+1 bits)
    output reg  [15:0]       dac_divider,

    // DEEP DAC replay from PSRAM (OP_START_DAC_PSRAM 0x13, v2 >= v17).  dac_psram_mode
    // is a LEVEL: 1 from START_DAC_PSRAM until STOP_DAC.  The top-level latches base/
    // len at the arm and streams the waveform out of PSRAM (see dac_psram_reader).
    output reg               dac_psram_mode,
    output reg  [23:0]       dac_psram_base,   // byte base in PSRAM
    output reg  [23:0]       dac_psram_len,    // waveform length in SAMPLES (top => *2 bytes)

    // Capture-tied DAC auto-stop (OP_SET_DAC_STOP_AFTER 0x14, v2 >= v21): the number of 24 MHz
    // clk cycles after the NEXT capture's t0 at which the top cuts a concurrently-running DAC.
    // 0 = disarmed.  v40: a strobe + payload wires that load the top's countdown directly (it
    // was a persistent 32-bit copy the top re-loaded at every arm); see top_v2.
    output reg               stop_after_stb,
    output wire [31:0]       stop_after_cfg,

    // DAC frame control byte (OP_DAC_CTRL 0x38, v2 >= v49), for the quad DAC8554 on the analog
    // v3r2 board.  dac_ctrl is the top byte of every streamed frame (0 = the DAC8551 frame), a
    // persistent register the top carries into clk48 with each DAC start.  dac_wr_stb asks for
    // ONE static frame {ctrl, code}, payload as wires off arg_buf like the loop strobes below.
    output reg  [7:0]        dac_ctrl,
    // v68: DAC SCLK mode, flags bit2 = set it from flags bit3 (0 = 16 MHz, 1 = 24 MHz); persistent,
    // taken at the next DAC start like dac_ctrl.  Reset: 16 MHz.
    output reg               dac_sclk24,
    // v69: module lines low (the analog module has no power), flags bit4 = set it from flags bit5
    // (1 = low).  Persistent, at once; reset: 0 (active).  Read back in TRIGGER_STATUS bit2.
    output reg               lines_low,
    output reg               dac_wr_stb,
    output wire [23:0]       dac_wr_cfg,      // {ctrl, code_hi, code_lo}

    // In-fabric DAC control loop (OP_START_DAC_LOOP 0x15, v2 >= v23).  dac_loop_mode is a
    // LEVEL (1 while the loop runs); cleared by STOP_DAC or any normal DAC start.  The curve is
    // the LOAD_WAVE BRAM, indexed by the loop input.
    //
    // The loop PARAMETERS are not held here (v38).  The loop runs on clk48, and a clk register
    // read straight from clk48 logic is an untimed crossing that a live write can tear.  Each
    // loop opcode instead pulses a strobe with its payload as WIRES off arg_buf (the same
    // strobe-qualified pattern as the I2C/UART config below), and top_v2 carries both through a
    // cdc_pulse_payload whose clk48 registers ARE the parameters.  The payload stays valid long
    // enough: arg_buf only changes in S_COLLECT, and rx_byte holds until the next SPI byte
    // (>= 16 clk), while the crossing latches it within 2 clk.
    output reg               dac_loop_mode,
    output wire              loop_arm_stb,    // OP_START_DAC_LOOP payload valid
    output wire [63:0]       loop_arm_cfg,    // {tick_div, vmax, vmin, k_q15}

    // Loop INPUT SOURCE (OP_DAC_LOOP_SRC 0x1A, v2 >= v29).  Separate from the arm opcode so
    // the host can step the input of a RUNNING loop (the open-loop bring-up test: hold a
    // point, meter the DAC, move on) without re-arming or re-uploading the curve.  Persistent
    // across arms; 0 = live ADC (closed loop) is the power-on default, so a client that never
    // sends this behaves exactly as it did before v29.
    output wire              loop_src_stb,
    output wire [33:0]       loop_src_cfg,    // {step, fixed, src}: src 0 = ADC, 1 = fixed, 2 = sweep

    // Loop INPUT MAP + safety bounds (OP_DAC_LOOP_INMAP 0x1C, v2 >= v30).  Also persistent
    // across arms and separate from the arm opcode, for the same reason: the map describes
    // the BENCH (what the ADC is wired to), which does not change when a curve does.  All
    // zero = the v29 behaviour (legacy `in >> SHIFT` index, no trip, no slew bound), so a
    // client that never sends this is bit-for-bit unchanged.
    // ADC_DECIM (0x1D, v79): [skip(2)], on loop_arm_cfg[63:48] (the last two payload bytes).
    output wire              adc_decim_stb,
    output wire              loop_inmap_stb,
    output wire [44:0]       loop_inmap_cfg,  // {trip_en, map_en, in_trip(11), in_gain (signed Q15), in_zero}

    // ADC engine control
    output reg               cap_start,
    output wire [23:0]       cap_count,     // 24-bit: deep ADC capture spanning the multi-MB PSRAM ADC region (up to 2,097,152 samples). Decoupled from ADDR_W (the DAC/BRAM width). Mirrors the 24-bit deep-LA count.
    output reg  [15:0]       cap_divider,
    output reg               adc_rate_stb,  // ADC_RATE (v79): cap_divider is new, restart the ADC's period
    // Runtime ADC PSRAM region base for dynamic tri-capture zone allocation
    // (SET_CAPTURE_BASES 0x32, v2 >= v22).  Latched before a CAPTURE; defaults to the
    // legacy fixed 4 MB base so behaviour is unchanged if never set.  (LA is ALWAYS
    // packed at 0 by the firmware allocator, so its base stays a top-level constant —
    // the 0x32 payload still carries la_base but the gateware ignores it.)
    output wire [23:0]       adc_cap_base,
    // CAPTURE_TEST (0x23): when 1, the capture datapath sources a known +0x0101
    // ramp instead of the real ADC, so the whole capture->writer->PSRAM->readback
    // path is verifiable end-to-end (cap-selftest).  Persistent (set until cleared).
    output reg               cap_test_ramp,
    // PSRAM_CS (0x25) boot self-test: force the iCE40's PSRAM /CS output LOW so the
    // STM32 can check (PE4 as input) whether the iCE40 actually reaches the shared
    // /CE net — pins the "iCE40 can't write PSRAM" fault on the pad45->/CE joint.
    output reg               psram_cs_force = 1'b0,   // v52: power-up value (the PSRAM pads read it before the first reset edge)
    // Capture trigger (OP_SET_TRIGGER 0x33, v2 >= v35).  Persistent; the mode byte is decoded
    // here at SET time so the top's per-cycle test is one mux and two compares.  trig_en = 0 is
    // an untriggered capture (the <= v34 behaviour).  trig_pol = the level that fires (1 for
    // rising/high); trig_edge = the previous synced level must also be the opposite one.
    output reg  [3:0]        trig_ch,
    output reg               trig_en,
    output reg               trig_edge,
    output reg               trig_pol,
    output reg               trig_pre,         // SET_TRIGGER flags bit0 (v50): change capture keeps a pre-trigger window
    input  wire              trig_wait,     // TRIGGER_STATUS (0x34) bit0: armed, condition not seen yet
    input  wire              trig_fired,    // TRIGGER_STATUS (0x34) bit1: fired since the last arm
    // Status inputs (for STATUS cmd)
    input  wire              dac_running,
    input  wire              cap_busy,
    input  wire              cap_done,
    // Sticky "a PSRAM-path capture lost bytes" flag (OR of the ADC/LA writer and ring
    // overflow diagnostics; cleared when the next capture is armed).  Surfaced as
    // STATUS bit 5 so firmware can tell a
    // truncated/corrupt capture from a clean one.
    input  wire              cap_overflow,
    // Latched control-loop over-range trip (v30).  Surfaced as STATUS bit 6 rather than a
    // new opcode: it is one bit, it is a SAFETY state, and STATUS is the thing a host
    // already polls.  Cleared when the loop is disarmed.
    input  wire              loop_tripped,

    // ADC_PROBE (0x21) diagnostic: the LIVE 16-bit ADC sample straight off the
    // free-running adc_mcp33131 engine (24 MHz domain, same as this FSM).  Read
    // directly over SPI, bypassing the capture orchestrator, the 24->48 MHz CDC,
    // and the PSRAM datapath — isolates whether a bad ADC read comes from the
    // engine/silicon or from the streaming path.
    input  wire [15:0]       adc_dbg_sample,
    input  wire [15:0]       dac_loop_v_dbg,   // DAC_PROBE (0x16): live loop output
    input  wire [15:0]       cap_crc_adc,      // CAPTURE_CRC_ADC / _LA (v80): still while they are read
    input  wire [15:0]       cap_crc_la,
    input  wire [15:0]       dac_loop_in_dbg,  // DAC_LOOP_IN_PROBE (0x1B): live loop INPUT
    input  wire [13:0]       la_levels,        // GPIO_GET (0x43, v35): 2-flop-synced LA1..LA14

    // ---- LA static GPIO control (GPIO_SET) ----
    output reg               gpio_set_stb,
    output wire [3:0]        gpio_set_ch,
    output wire [1:0]        gpio_set_mode,

    // ---- hard timing (strobe_apply, v70): STROBE_EDGE 0x48 / STROBE_STATUS 0x49 / STROBE_ARM 0x4A ----
    output reg               strobe_arm_begin,   // STROBE_ARM opcode: a new armed frame set starts
    output reg               strobe_ld_we,       // one per STROBE_ARM payload byte (rx_byte still holds it)
    output reg               strobe_edge_stb,    // STROBE_EDGE: its payload is strobe_edge_cfg, valid in this clk
    output wire [7:0]        strobe_edge_cfg,
    output reg               strobe_rd_adv,      // tx_byte took strobe_rd_byte: the next status byte
    input  wire [7:0]        strobe_rd_byte,

    // SET_LED (0x42): persistent status-LED mask driven by the host — bit0=green,
    // bit1=yellow, bit2=red.  Not a 1-cycle strobe; holds until the next SET_LED.
    output reg  [7:0]        led_ctrl,

    // ---- stepper engine (GPIO_STEP) ----
    output reg               step_start,
    output wire [3:0]        step_channel,
    output wire [15:0]       step_steps,
    output wire [15:0]       step_delay,
    input  wire              step_busy,

    // ---- SWD engine ----
    output reg               swd_arm_stb,
    output wire [3:0]        swd_clk_ch,
    output wire [3:0]        swd_dio_ch,
    output reg               swd_disarm_stb,
    output reg               swd_feed_begin,
    output reg               swd_feed_stb,
    output wire [7:0]        swd_feed_byte,
    output wire [REPLY_AW-1:0] swd_rd_addr,
    input  wire [7:0]        swd_rd_data,
    input  wire              swd_armed,
    input  wire [15:0]       swd_reply_count,

    // ---- SPI master (v44): same engine; SWD_FEED / SWD_READ carry its data ----
    output reg               spi_arm_stb,
    output wire [3:0]        spi_sck_ch,
    output wire [3:0]        spi_mosi_ch,
    output wire [3:0]        spi_miso_ch,
    output wire [3:0]        spi_cs_ch,
    output wire [6:0]        spi_half,
    output wire [4:0]        spi_flags,       // {swim, jtag, i2c, inv, cpol} (v55: I2C master, SPI modes 1/2; v61: JTAG; v62: SWIM)
    output reg               spi_cs_stb,
    output wire              spi_cs_assert,
    input  wire              spi_mode,
    input  wire              spi_busy,

    // ---- SWD transfer queue (v45) ----
    output wire              swd_feed_q,      // the current feed is SWD_QFEED
    output reg               q_cfg_stb,
    output wire [5:0]        q_cfg_half,
    output wire [4:0]        q_cfg_idle,
    input  wire [7:0]        q_done,
    input  wire [7:0]        q_flags,

    // ---- emulated sensors (v54, emulation image; tied off in the loop and deep images) ----
    // emu_t is the target the I2C_* commands address: 0..3 the I2C targets (i2c_emu), 4 the SPI
    // target.  Every strobe below is qualified like the config wires above: the consumer samples
    // its payload within a few clk, long before the next SPI byte changes arg_buf or rx_byte.
    output wire [2:0]        emu_t,
    output wire              i2c_cfg_stb,      // I2C_CONFIG / I2C_DISABLE
    output wire              i2c_cfg_en_only,  // I2C_DISABLE: write the enable bit only (to 0)
    output wire [40:0]       i2c_cfg_data,     // i2c_emu's configuration fields
    output reg               i2c_reg_we,       // I2C_LOAD_REGS / I2C_LOAD_ATTRS byte
    output wire              i2c_reg_attr,     // the attribute byte (LOAD/READ_ATTRS)
    output wire              i2c_reg_log,      // I2C_READ_LOG: the read-back is the write log
    output wire [7:0]        i2c_reg_addr,     // load address (with the strobe) and read-back address
    output wire [7:0]        i2c_reg_wdata,
    input  wire [7:0]        i2c_reg_rdata,    // the image byte at i2c_reg_addr, kept fresh by the target
    output wire              i2c_tt_we,        // I2C_TIMES
    output wire [1:0]        i2c_tt_idx,
    output wire [15:0]       i2c_tt_val,
    output wire              i2c_fire_stb,     // I2C_DRDY
    output wire              i2c_fire_set,
    input  wire [31:0]       i2c_status,       // emu_t's {flags, wr_count, last addr, last value}
    output wire [7:0]        emu_dr_width,     // EMU_CONFIG
    output wire              emu_fifo_flush,
    output wire [41:0]       emu_pinmap,       // EMU_PINMAP: 3 bits per LA wire
    output reg               emu_fifo_we,      // EMU_FIFO_WRITE byte (rx_byte)
    input  wire [11:0]       emu_fifo_level,    // {bytes in the FIFO memory, head valid}
    input  wire              emu_fifo_ovf,
    input  wire              emu_fifo_unf,
    output reg               emu_fifo_stat_clr,
    output wire              spit_cfg_stb,     // SPIT_CONFIG (payload on the wires below)
    output wire              spit_stat_stb,    // v79: an I2C_STATUS of the SPI target starts: take its snapshot
    output wire [55:0]       spit_cfg,         // the 7 payload bytes, first byte lowest

    // (The on-FPGA I2C-bus logic-analyzer capture — OP_I2C_LA_START 0x65 / OP_I2C_LA_READ
    //  0x66 → i2c_la_capture + la_capture_buf — was removed in v24 to reclaim ~150 LC + an
    //  SPRAM block.  The `sensor_la` feature now samples the two I2C pins via the general
    //  LA capture path (OP_CAPTURE 0x31) and the firmware re-packs them into the same
    //  4-samples/byte layout, so the server/python decoder is unchanged.)

    // ---- LA producer arm, from OP_CAPTURE's la_cnt/la_div: its own 24-bit sample
    //      count (depth bounded by PSRAM) + divider; top_v2 streams it through the
    //      LA ring into psram_dual_writer. ----
    output reg               la_cap_start,
    output wire [23:0]       la_cap_count,     // 24-bit: deep LA up to the full 8 MB PSRAM
    output reg  [15:0]       la_cap_divider,

    // ---- UART proxy: configuration ----
    output reg               uart_cfg_stb,
    output wire [3:0]        uart_cfg_rx_ch,
    output wire [3:0]        uart_cfg_tx_ch,
    output wire [23:0]       uart_cfg_div,
    output wire              uart_cfg_enable,
    output wire [3:0]        uart_cfg_frame,      // v56: UART_CONFIG flags bits 3..1 {stop2, odd, parity}; v57 bit 4 half duplex
    output wire [1:0]        uart_cfg_de,         // v58: flags bits 6..5 {DE active low, DE enable}
    output wire [3:0]        uart_cfg_de_ch,      // v58: the rx_ch byte's high nibble (UART_CONFIG); v60: its own byte (UART_CONFIG2)
    output wire [5:0]        uart_cfg_gap,        // v78: UART_CONFIG2's ext byte: the TX inter-byte gap in bit times
    output reg               uart_disable_stb,

    // ---- UART proxy: TX FIFO write / RX FIFO read ----
    output reg               uart_tx_we,
    output wire [7:0]        uart_tx_wdata,
    output reg               uart_rx_re,
    input  wire [7:0]        uart_rx_rdata,
    output reg               uart_rx_ovf_clr,

    // ---- UART proxy: status ----
    input  wire [8:0]        uart_rx_avail,
    input  wire              uart_tx_full,
    input  wire              uart_tx_empty,
    input  wire              uart_rx_overflow,
    input  wire              uart_rx_frame_err,   // v52: UART_STATUS flags bit7
    input  wire              uart_rx_parity_err,  // v56: UART_STATUS byte 1 bit 1
    input  wire              uart_armed,

    // ---- UART2: a second UART (v48 TX; v54 RX too, emulation image; config payload = UART_CONFIG's) ----
    output reg               uart2_cfg_stb,
    output reg               uart2_tx_we,
    input  wire              uart2_tx_full,
    input  wire              uart2_tx_empty,
    input  wire              uart2_armed,
    output reg               uart2_rx_re,
    input  wire [7:0]        uart2_rx_rdata,
    input  wire [8:0]        uart2_rx_avail,
    input  wire              uart2_rx_overflow,
    input  wire              uart2_rx_frame_err,
    output reg               uart2_rx_ovf_clr
);

    // Opcodes — generated from tools/gen_protocol.py (single source of truth).
    `include "cmd_opcodes.vh"
    `include "image_config.vh"

    // ------------------------------------------------------------------------
    // FSM state-flow.  One SPI transaction (CSn low..high) walks one path:
    //
    //   S_IDLE ── opcode byte ──┬─ instant (PING/VERSION/STATUS/STOP_DAC/
    //                           │   *_DISABLE/SWD_DISARM) ─► S_DONE
    //                           │
    //                           ├─ fixed-len collect (START_DAC/START_DAC_PSRAM/
    //                           │   START_DAC_LOOP, CAPTURE, SET_TRIGGER, GPIO_SET/STEP,
    //                           │   SWD_ARM, SPI_ARM, I2C_CONFIG, UART_CONFIG, ...)
    //                           │   ─► S_COLLECT (decode on last byte) ─► S_DONE
    //                           │
    //                           ├─ length-prefixed stream ─► S_READ_LEN0→1, then
    //                           │   IN  : S_LOAD_DATA / S_SWD_FEED / S_REG_LOAD /
    //                           │         S_UART_WRITE   (write each rx byte)
    //                           │   OUT : S_READ_CAP / S_SWD_READ / S_REG_READ /
    //                           │         S_LA_READ / S_UART_READ  (present each
    //                           │         tx byte; read paths preload byte 0 in
    //                           │         S_READ_LEN1 to hide BRAM/FIFO latency)
    //                           │
    //                           └─ status stream (I2C_STATUS/UART_STATUS) ─►
    //                               S_I2C_STATUS / S_UART_STATUS (emit the block)
    //
    //   any state ── CSn↑ (cs_release) ─► S_IDLE.   S_DONE parks until CSn↑.
    //
    // The IN/OUT/status streaming states share the arg_count (addressing) +
    // arg_rem (down-counter) machinery and the `last_byte` terminal; they differ
    // only in source/sink.  See tb_dispatch_args / tb_measure for coverage.
    // ------------------------------------------------------------------------
    localparam S_IDLE       = 5'd0;
    localparam S_READ_LEN0  = 5'd1;
    localparam S_READ_LEN1  = 5'd2;
    localparam S_LOAD_DATA  = 5'd3;
    localparam S_DONE       = 5'd8;
    localparam S_COLLECT    = 5'd10;  // fixed-length arg collector (GPIO_SET/STEP, SWD_ARM, I2C_CONFIG)
    localparam S_SWD_FEED   = 5'd11;  // stream remote_bitbang bytes to swd_engine
    localparam S_SWD_READ   = 5'd12;  // stream sample bytes back from swd_engine
    localparam S_REG_ADDR   = 5'd13;  // capture start_addr for I2C_LOAD_REGS/READ_REGS
    localparam S_REG_LOAD   = 5'd14;  // stream bytes into the I2C register file
    localparam S_REG_READ   = 5'd15;  // stream register file back out
    localparam S_I2C_STATUS = 5'd16;  // stream the I2C/SPI target status block (v54: pad + 4 bytes)
    localparam S_REG_TGT    = 5'd4;   // v54: the target byte of I2C_LOAD/READ_REGS/ATTRS
    localparam S_STAT_TGT   = 5'd5;   // v54: the target byte of I2C_STATUS
    // (S_LA_READ 5'd17 retired with OP_I2C_LA_READ in v24)
    localparam S_UART_WRITE = 5'd18;  // stream bytes into the UART TX FIFO
    localparam S_UART_READ  = 5'd19;  // stream bytes back from the UART RX FIFO
    localparam S_UART_STATUS= 5'd20;  // stream the 3-byte UART status block
    localparam S_ADC_PROBE_HI=5'd21;  // ADC_PROBE: emit the high byte of the live sample
    localparam S_STROBE_RD  = 5'd22;  // STROBE_STATUS: stream strobe_apply's status bytes
    localparam S_STROBE_ARM = 5'd23;  // STROBE_ARM: every byte to strobe_apply's buffer, status bytes out

    localparam I2C_STATUS_LEN  = 16'd3;
    localparam UART_STATUS_LEN = 16'd3;

    // ------------------------------------------------------------------------
    // Masked opcode decode for S_COLLECT and S_READ_LEN1.
    //
    // current_cmd only changes in S_IDLE, so in S_COLLECT it is always one of the opcodes S_IDLE
    // sends there, and in S_READ_LEN1 one of the length-prefixed stream opcodes.  Each case item
    // below therefore only compares the bits that tell its opcode apart from the OTHER opcodes of
    // the same set ('?' = not compared): 2-5 bits instead of 8 per strobe decode.  S_IDLE still
    // compares all 8 bits, so an unknown opcode is still ignored.  (swd_feed_q likewise is just
    // bit 3: swd_engine samples it only with swd_feed_begin, i.e. for SWD_FEED 0x51 / QFEED 0x58.)
    //
    // ADDING AN OPCODE THAT ENTERS S_COLLECT OR S_READ_LEN0: add it to the table and to the
    // *_OPS/*_PATS lists below, and re-derive the patterns so every one of them still matches
    // exactly one opcode of its set.  The sim-only checks below fail every bench otherwise.
`define CD_START_DAC           8'b?00?_?00?    // 0x11
`define CD_DAC_LOOP_SRC        8'b?0??_1?1?    // 0x1A
`define CD_DAC_LOOP_INMAP      8'b?0??_11?0    // 0x1C (loop image only)
`define CD_ADC_DECIM           8'b?0??_11?1    // 0x1D (v79, loop image only)
`define CD_ADC_RATE            8'b?000_????    // 0x06 (v79)
`define CD_START_DAC_LOOP      8'b?0?1_01?1    // 0x15
`define CD_GPIO_SET            8'b??00_0?00    // 0x40 (bit 3 apart from STROBE_EDGE)
`define CD_STROBE_EDGE         8'b??00_1???    // 0x48 (v70)
`define CD_SET_LED             8'b?1??_?01?    // 0x42
`define CD_CAPTURE_TEST        8'b?0?0_?0??    // 0x23
`define CD_PSRAM_CS            8'b?01?_?1??    // 0x25
`define CD_SWD_ARM             8'b??01_?000    // 0x50
`define CD_SPI_ARM             8'b?10?_?1?1    // 0x55
`define CD_SPI_CS              8'b?1?1_??1?    // 0x56
`define CD_SWD_QCONFIG         8'b?101_1???    // 0x59
`define CD_GPIO_STEP           8'b??00_???1    // 0x41
`define CD_CAPTURE             8'b?011_0?0?    // 0x31
`define CD_SET_CAPTURE_BASES   8'b?01?_0??0    // 0x32
`define CD_START_DAC_PSRAM     8'b??0?_??11    // 0x13
`define CD_SET_DAC_STOP_AFTER  8'b????_0100    // 0x14
`define CD_SET_TRIGGER         8'b??11_??11    // 0x33
`define CD_DAC_CTRL            8'b?01?_1???    // 0x38
`define CD_I2C_CONFIG          8'b??10_0??0    // 0x60 (emulation image only, like the rest of 0x6x/0x7C)
`define CD_UART_CONFIG         8'b?111_?0??    // 0x70
`define CD_UART2_CONFIG        8'b?111_0??1    // 0x75
`define CD_UART_CONFIG2        8'b??11_1??1    // 0x7D (v60)
`define CD_I2C_DISABLE         8'b?11?_?0?1    // 0x61
`define CD_I2C_TIMES           8'b??10_1?00    // 0x6C
`define CD_I2C_DRDY            8'b??10_1?01    // 0x6D
`define CD_EMU_PINMAP          8'b?11?_??10    // 0x6E
`define CD_EMU_CONFIG          8'b?1??_??11    // 0x6F
`define CD_SPIT_CONFIG         8'b?111_1??0    // 0x7C

`define CD_LOAD_WAVE           8'b?0??_????    // 0x10
`define CD_SWD_FEED            8'b??0?_???1    // 0x51
`define CD_SWD_QFEED           8'b??0?_1???    // 0x58
`define CD_SWD_READ            8'b??0?_??1?    // 0x52
`define CD_I2C_LOAD_REGS       8'b???0_0??0    // 0x62
`define CD_I2C_READ_REGS       8'b???0_0??1    // 0x63
`define CD_I2C_LOAD_ATTRS      8'b???0_1??0    // 0x6A
`define CD_I2C_READ_ATTRS      8'b???0_1??1    // 0x6B
`define CD_UART_WRITE          8'b??11_00?0    // 0x72
`define CD_UART_READ           8'b???1_?011    // 0x73
`define CD_UART2_WRITE         8'b????_?1?0    // 0x76
`define CD_UART2_READ          8'b????_?1?1    // 0x77
`define CD_EMU_FIFO_WRITE      8'b???1_1?1?    // 0x7A
`define CD_I2C_READ_LOG        8'b??1?_??0?    // 0x79

`ifndef SYNTHESIS
    localparam N_COLLECT = 32, N_STREAM = 14;
    localparam [N_COLLECT*8-1:0] COLLECT_OPS = {
        OP_START_DAC, OP_DAC_LOOP_SRC, OP_DAC_LOOP_INMAP, OP_ADC_DECIM, OP_ADC_RATE, OP_START_DAC_LOOP, OP_GPIO_SET, OP_STROBE_EDGE, OP_SET_LED,
        OP_CAPTURE_TEST, OP_PSRAM_CS, OP_SWD_ARM, OP_SPI_ARM, OP_SPI_CS, OP_SWD_QCONFIG, OP_GPIO_STEP,
        OP_CAPTURE, OP_SET_CAPTURE_BASES, OP_START_DAC_PSRAM, OP_SET_DAC_STOP_AFTER, OP_SET_TRIGGER,
        OP_DAC_CTRL, OP_I2C_CONFIG, OP_UART_CONFIG, OP_UART2_CONFIG, OP_UART_CONFIG2,
        OP_I2C_DISABLE, OP_I2C_TIMES, OP_I2C_DRDY, OP_EMU_PINMAP, OP_EMU_CONFIG, OP_SPIT_CONFIG };
    localparam [N_COLLECT*8-1:0] COLLECT_PATS = {
        `CD_START_DAC, `CD_DAC_LOOP_SRC, `CD_DAC_LOOP_INMAP, `CD_ADC_DECIM, `CD_ADC_RATE, `CD_START_DAC_LOOP, `CD_GPIO_SET, `CD_STROBE_EDGE, `CD_SET_LED,
        `CD_CAPTURE_TEST, `CD_PSRAM_CS, `CD_SWD_ARM, `CD_SPI_ARM, `CD_SPI_CS, `CD_SWD_QCONFIG, `CD_GPIO_STEP,
        `CD_CAPTURE, `CD_SET_CAPTURE_BASES, `CD_START_DAC_PSRAM, `CD_SET_DAC_STOP_AFTER, `CD_SET_TRIGGER,
        `CD_DAC_CTRL, `CD_I2C_CONFIG, `CD_UART_CONFIG, `CD_UART2_CONFIG, `CD_UART_CONFIG2,
        `CD_I2C_DISABLE, `CD_I2C_TIMES, `CD_I2C_DRDY, `CD_EMU_PINMAP, `CD_EMU_CONFIG, `CD_SPIT_CONFIG };
    localparam [N_STREAM*8-1:0] STREAM_OPS = {
        OP_LOAD_WAVE, OP_SWD_FEED, OP_SWD_QFEED, OP_SWD_READ,
        OP_I2C_LOAD_REGS, OP_I2C_READ_REGS, OP_I2C_LOAD_ATTRS, OP_I2C_READ_ATTRS,
        OP_UART_WRITE, OP_UART_READ, OP_UART2_WRITE, OP_UART2_READ, OP_EMU_FIFO_WRITE, OP_I2C_READ_LOG };
    localparam [N_STREAM*8-1:0] STREAM_PATS = {
        `CD_LOAD_WAVE, `CD_SWD_FEED, `CD_SWD_QFEED, `CD_SWD_READ,
        `CD_I2C_LOAD_REGS, `CD_I2C_READ_REGS, `CD_I2C_LOAD_ATTRS, `CD_I2C_READ_ATTRS,
        `CD_UART_WRITE, `CD_UART_READ, `CD_UART2_WRITE, `CD_UART2_READ, `CD_EMU_FIFO_WRITE, `CD_I2C_READ_LOG };

    function pat_hit(input [7:0] c, input [7:0] p);   // casez semantics: z bits don't care
        integer b;
        begin
            pat_hit = 1'b1;
            for (b = 0; b < 8; b = b + 1) if (p[b] !== 1'bz && p[b] !== c[b]) pat_hit = 1'b0;
        end
    endfunction

    // Static: each pattern matches its own opcode and no other opcode of its set.
    initial begin : masked_decode_static
        integer a, b;
        for (a = 0; a < N_COLLECT; a = a + 1) for (b = 0; b < N_COLLECT; b = b + 1)
            if (pat_hit(COLLECT_OPS[a*8 +: 8], COLLECT_PATS[b*8 +: 8]) != (a == b))
                $display("FAIL cmd_dispatch: S_COLLECT pattern of %02h vs opcode %02h", COLLECT_OPS[b*8 +: 8], COLLECT_OPS[a*8 +: 8]);
        for (a = 0; a < N_STREAM; a = a + 1) for (b = 0; b < N_STREAM; b = b + 1)
            if (pat_hit(STREAM_OPS[a*8 +: 8], STREAM_PATS[b*8 +: 8]) != (a == b))
                $display("FAIL cmd_dispatch: S_READ_LEN1 pattern of %02h vs opcode %02h", STREAM_OPS[b*8 +: 8], STREAM_OPS[a*8 +: 8]);
        if (OP_UART_CONFIG[3] !== 1'b0 || OP_UART_CONFIG2[3] !== 1'b1)
            $display("FAIL cmd_dispatch: uart_cfg_de_ch's select (current_cmd[3]) no longer separates UART_CONFIG/CONFIG2");
        if (OP_SWD_FEED[3] !== 1'b0 || OP_SWD_QFEED[3] !== 1'b1)
            $display("FAIL cmd_dispatch: swd_feed_q = current_cmd[3] no longer separates SWD_FEED/QFEED");
        // v54 single-bit selects (see their assigns)
        if (OP_I2C_CONFIG[0] !== 1'b0 || OP_I2C_DISABLE[0] !== 1'b1)
            $display("FAIL cmd_dispatch: i2c_cfg_en_only = current_cmd[0] no longer separates I2C_CONFIG/DISABLE");
        if (OP_I2C_LOAD_REGS[3] | OP_I2C_READ_REGS[3] | ~OP_I2C_LOAD_ATTRS[3] | ~OP_I2C_READ_ATTRS[3])
            $display("FAIL cmd_dispatch: i2c_reg_attr = current_cmd[3] no longer separates REGS/ATTRS");
        if (OP_I2C_READ_REGS[4] | OP_I2C_READ_ATTRS[4] | ~OP_I2C_READ_LOG[4])
            $display("FAIL cmd_dispatch: i2c_reg_log = current_cmd[4] no longer picks READ_LOG");
        if (OP_UART_WRITE[3:2] !== 2'b00 || OP_UART2_WRITE[3:2] !== 2'b01 || OP_EMU_FIFO_WRITE[3:2] !== 2'b10 ||
            OP_UART_READ[2] !== 1'b0 || OP_UART2_READ[2] !== 1'b1)
            $display("FAIL cmd_dispatch: the S_UART_WRITE/READ sink select bits moved");
    end
`endif

    reg [4:0]  state;
    reg [7:0]  current_cmd;
    wire [11:0] arg_count;   // the payload ADDRESS pointer, and itself the address outputs
                            // (wave_waddr, swd_rd_addr, i2c_reg_waddr/raddr are wires off it).
                            // Cleared at the opcode; S_REG_ADDR loads it with the register
                            // file start address.  12-bit: the widest address is the 4 KB
                            // wave buffer; arg_rem (16-bit) is the sole terminal.
                            // Read streams advance it on each rx_valid but the last (the
                            // registered BRAM/regfile read then presents the next byte);
                            // write streams advance it in their write-strobe cycle, so the
                            // strobe sees the address of the byte it writes.  Streams that
                            // never address (COLLECT, SWD_FEED, UART, status blocks) leave it alone.
    reg [15:0] arg_rem;     // bytes still to process (= payload length - arg_count).
                            // Down-counter loaded with the payload length at each
                            // payload entry and decremented in lockstep with arg_count
                            // (v37: it also stages the length's low byte in
                            // S_READ_LEN0, replacing a separate arg_len register);
                            // replaces the per-state `arg_count + 1 >= arg_len`
                            // 16-bit add+magnitude-compare carry chain that used
                            // to cap fmax (see last_byte below).
    reg [7:0]  arg_buf [0:8];   // 9 slots: the deepest S_COLLECT payload is the 10-byte
                                // OP_CAPTURE, which stores bytes 0..8 here (byte 9 = rx_byte).
    // Capture sample counts: top_v2 reads cap_count only with cap_start (producer load, run_adc)
    // and la_cap_count only with la_cap_start (la_psram_capture load, run_la), so they are also
    // decoded straight off the payload of the command that pulsed the strobe.
    // OP_CAPTURE (0x31) is the only capture arm since v40, so each count has one source.
    assign cap_count         = {arg_buf[2], arg_buf[1], arg_buf[0]};
    assign la_cap_count      = {arg_buf[7], arg_buf[6], arg_buf[5]};
    // Strobe-qualified config fields (GPIO_SET / GPIO_STEP / SWD_ARM / I2C_CONFIG / UART_CONFIG)
    // are WIRES straight off the collected payload, not registered copies.  Every consumer
    // (la_bank, stepper_engine, swd_engine, i2c_target, uart_engine) samples them ONLY in the
    // 1-cycle strobe after the last payload byte, when arg_buf[] and rx_byte (held by spi_slave
    // until the next byte completes, >= 16 clk later) still carry this command's bytes.  A
    // registered copy cost 1 LC per bit for ~145 bits.
    assign gpio_set_ch       = arg_buf[8][3:0];
    assign gpio_set_mode     = rx_byte[1:0];
    assign strobe_edge_cfg   = rx_byte;    // STROBE_EDGE's one payload byte
    assign step_channel      = arg_buf[5][3:0];
    assign step_steps        = {arg_buf[7], arg_buf[6]};
    assign step_delay        = {rx_byte, arg_buf[8]};
    assign swd_clk_ch        = arg_buf[7][3:0];
    assign swd_dio_ch        = arg_buf[8][3:0];
    assign spi_sck_ch        = arg_buf[4][3:0];
    assign spi_mosi_ch       = arg_buf[5][3:0];
    assign spi_miso_ch       = arg_buf[6][3:0];
    assign spi_cs_ch         = arg_buf[7][3:0];
    assign spi_half          = arg_buf[8][6:0];
    assign spi_flags         = rx_byte[4:0];
    assign spi_cs_assert     = rx_byte[0];
    assign swd_feed_q        = current_cmd[3];
    assign q_cfg_half        = arg_buf[8][5:0];
    assign q_cfg_idle        = rx_byte[4:0];
    // I2C_CONFIG [target][addr7][sda][scl][flags][page][mask][drdy(=rx_byte)] as i2c_emu's fields
    // {en, addr7, a16, while_busy, mute, stuck, page, mask, sda, scl, drdy mode, active high, on
    // conversion}.  I2C_DISABLE (bit0 of the opcode) writes only the enable bit, as 0.
    assign i2c_cfg_en_only   = current_cmd[0];
    assign i2c_cfg_data      = {arg_buf[6][0] & ~current_cmd[0], arg_buf[3][6:0], arg_buf[6][1],
                                arg_buf[6][3:2], arg_buf[6][4], arg_buf[6][5], arg_buf[7], arg_buf[8],
                                arg_buf[4][3:0], arg_buf[5][3:0], rx_byte[1:0], rx_byte[2], rx_byte[3]};
    assign i2c_reg_attr      = current_cmd[3];        // LOAD/READ_ATTRS 0x6A/0x6B vs REGS 0x62/0x63
    assign i2c_reg_log       = current_cmd[4];        // READ_LOG 0x79
    assign i2c_tt_idx        = arg_buf[7][1:0];       // I2C_TIMES [target][index][time_lo][time_hi]
    assign i2c_tt_val        = {rx_byte, arg_buf[8]};
    assign i2c_fire_set      = rx_byte[0];            // I2C_DRDY [target][action]
    assign spit_cfg          = {rx_byte, arg_buf[8], arg_buf[7], arg_buf[6], arg_buf[5], arg_buf[4],
                                arg_buf[3]};
    assign uart_cfg_rx_ch    = arg_buf[4][3:0];
    assign uart_cfg_tx_ch    = arg_buf[5][3:0];
    assign uart_cfg_div      = {arg_buf[8], arg_buf[7], arg_buf[6]};
    assign uart_cfg_enable   = rx_byte[0];
    assign uart_cfg_frame    = rx_byte[4:1];
    assign uart_cfg_de       = rx_byte[6:5];
    // v58 UART_CONFIG: DE rides in rx_ch's high nibble; v60 UART_CONFIG2 has its own byte in front
    // ([ext][de_ch][rx_ch][tx_ch][div(3)][flags], so every other field sits where UART_CONFIG has it).
    // v78: ext (arg_buf[2]) bits 5..0 = idle bit times after each sent frame (bits 7..6 reserved).
    assign uart_cfg_de_ch    = current_cmd[3] ? arg_buf[3][3:0] : arg_buf[4][7:4];
    assign uart_cfg_gap      = current_cmd[3] ? arg_buf[2][5:0] : 6'd0;
    // Streamed write data (LOAD_WAVE / SWD_FEED / I2C_LOAD_REGS / UART_WRITE) is rx_byte itself:
    // each sink (sample_buf, swd_engine, i2c_regfile, uart FIFO) takes it only under its 1-cycle
    // write strobe, the cycle after rx_valid, and spi_slave holds rx_byte until the next byte.
    // A registered copy was 32 FF-only LCs.
    assign wave_wdata        = rx_byte;
    assign wave_waddr        = arg_count[ADDR_W-1:0];
    assign swd_rd_addr       = arg_count[REPLY_AW-1:0];
    assign i2c_reg_addr      = arg_count[7:0];
    assign swd_feed_byte     = rx_byte;
    assign i2c_reg_wdata     = rx_byte;
    assign uart_tx_wdata     = rx_byte;
    assign stop_after_cfg    = {rx_byte, arg_buf[8], arg_buf[7], arg_buf[6]};
    // DAC_CTRL [flags][ctrl][code_lo][code_hi(=rx_byte)] -> the frame {ctrl, code_hi, code_lo}.
    assign dac_wr_cfg        = {arg_buf[7], rx_byte, arg_buf[8]};
    // Control-loop payloads (v38), in wire order [k(2)][vmin(2)][vmax(2)][tick(2)] /
    // [src][fixed(2)][step(2)] / [in_zero(2)][in_gain(2)][in_trip(2)][flags]; see the port list.
    assign loop_arm_cfg      = {rx_byte, arg_buf[8], arg_buf[7], arg_buf[6],
                                arg_buf[5], arg_buf[4], arg_buf[3], arg_buf[2]};
    assign loop_src_cfg      = {rx_byte, arg_buf[8], arg_buf[7], arg_buf[6], arg_buf[5][1:0]};
    assign loop_inmap_cfg    = {rx_byte[1:0], arg_buf[8][2:0], arg_buf[7],
                                arg_buf[6], arg_buf[5], arg_buf[4], arg_buf[3]};
    // The ADC region base: {rx_byte, arg_buf[8:7]} the clk after the command's last byte; 4 MB (the
    // legacy fixed map) until SET_CAPTURE_BASES.  v79: in the loop image, which is short of logic
    // cells and has block RAMs to spare, a hold_ram keeps it.
    reg  cap_base_stb;
    wire [23:0] cap_base_cfg = {rx_byte, arg_buf[8], arg_buf[7]};
`ifdef HAS_DAC_LOOP
    hold_ram #(.INIT(16'h0000)) cap_base_lo (.clk(clk), .we(cap_base_stb), .d(cap_base_cfg[15:0]), .q(adc_cap_base[15:0]));
    wire [7:0] cap_base_nc;
    hold_ram #(.INIT(16'h0040)) cap_base_hi (.clk(clk), .we(cap_base_stb), .d({8'd0, cap_base_cfg[23:16]}),
                                             .q({cap_base_nc, adc_cap_base[23:16]}));
`else
    reg  [23:0] cap_base_r;
    always @(posedge clk) if (rst) cap_base_r <= 24'h400000; else if (cap_base_stb) cap_base_r <= cap_base_cfg;
    assign adc_cap_base = cap_base_r;
`endif
    reg [15:0] adc_dbg_latch;  // ADC_PROBE: sample latched at opcode so both bytes
                               // come from ONE conversion (engine free-runs)

    // Terminal predicate: the byte being processed this beat is the last of the
    // payload.  A shallow zero-compare on the down-counter (one shared net for
    // all 12 streaming/collect states) instead of an open-coded carry chain.
    //   arg_count + 1 >= arg_len   <=>   arg_rem <= 1   (=  last_byte)
    //   arg_count + 1 <  arg_len   <=>   arg_rem >  1   (= !last_byte)
    wire last_byte = (arg_rem <= 16'd1);



    // Status blocks (combinational, no BRAM latency).  Byte 0 goes out from S_IDLE; each later
    // beat presents the NEXT byte, picked by the down-counter (arg_rem = LEN - index of the byte
    // being clocked, so the next index is LEN + 1 - arg_rem) instead of arg_count + 1.
    // I2C (v54, after the pad byte): flags, wr_count (the DUT's writes are in the write log).
    function [7:0] i2c_status_next;
        input [2:0] rem;
        begin
            case (rem)
                3'd3:    i2c_status_next = i2c_status[31:24];
                default: i2c_status_next = i2c_status[23:16];      // rem 2
            endcase
        end
    endfunction

    // UART (LEN 3): rx_avail(2) + flags.  flags bit0=tx_full, bit1=tx_empty, bit2=rx_overflow,
    // bit3=armed; v48: bit4-6 = UART2 tx_full, tx_empty, armed.
    function [7:0] uart_status_next;
        input [1:0] rem;
        begin
            case (rem)
                2'd3:    uart_status_next = {6'b0, adc_dbg_latch[9:8]};   // byte 1: parity error (v56), avail bit 8
                default: uart_status_next = {adc_dbg_latch[15], uart2_armed, uart2_tx_empty, uart2_tx_full, uart_armed, adc_dbg_latch[14],
                                             uart_tx_empty, uart_tx_full};   // byte 2 (rem 2)
            endcase
        end
    endfunction

    // Detect CS deassert as state reset
    reg cs_active_d;
    wire cs_release = (cs_active_d && !cs_active);

    // ------------------------------------------------------------------------
    // v60: per-image command groups.  The loop image's control-loop strobes (START_DAC_LOOP,
    // DAC_LOOP_SRC, DAC_LOOP_INMAP: their payloads are the loop_*_cfg wires above) and the
    // emulation image's collect decodes (I2C_CONFIG,
    // I2C_DISABLE, I2C_TIMES, I2C_DRDY, EMU_PINMAP, EMU_CONFIG, SPIT_CONFIG) and the target byte
    // of I2C_LOAD/READ_*/STATUS are a submodule, so one `ifdef takes the whole group out of the
    // other images.  col_last / tgt_byte are the clk edges the FSM below acts on: the last byte of
    // an S_COLLECT payload, and the S_REG_TGT / S_STAT_TGT byte.
    // ------------------------------------------------------------------------
    wire fsm_step = ~rst & ~cs_release & rx_valid;
    // Increment reads on a non-final byte and writes on the subsequent
    // strobe. CS release takes priority over either, including a final write.
    wire read_next = (state == S_SWD_READ || state == S_REG_READ) && !last_byte;
    wire addr_step = rx_valid ? read_next : (wave_we || i2c_reg_we);
    lc_counter #(.W(12), .UP(1)) payload_addr (
        .clk(clk), .rst(rst || cs_release || (rx_valid && state == S_IDLE)),
        .load(rx_valid && state == S_REG_ADDR), .val({4'd0, rx_byte}),
        .en(addr_step), .hold0(1'b0), .q(arg_count), .co()
    );

    wire col_last = fsm_step & (state == S_COLLECT) & last_byte;
    wire tgt_byte = fsm_step & ((state == S_REG_TGT) | (state == S_STAT_TGT));
`ifdef HAS_DAC_LOOP
    cmd_loop_decode loop_dec_i (
        .clk(clk), .rst(rst), .col_last(col_last), .cmd(current_cmd),
        .loop_arm_stb(loop_arm_stb), .loop_src_stb(loop_src_stb), .loop_inmap_stb(loop_inmap_stb), .adc_decim_stb(adc_decim_stb));
`else
    assign loop_arm_stb = 1'b0;  assign loop_src_stb = 1'b0;  assign loop_inmap_stb = 1'b0;  assign adc_decim_stb = 1'b0;
`endif
`ifdef HAS_EMULATION
    cmd_emu_decode emu_dec_i (
        .clk(clk), .rst(rst), .col_last(col_last), .tgt_byte(tgt_byte), .cmd(current_cmd),
        .a2(arg_buf[2]), .a3(arg_buf[3]), .a4(arg_buf[4]), .a5(arg_buf[5]), .a6(arg_buf[6]),
        .a7(arg_buf[7]), .a8(arg_buf[8]), .rx_byte(rx_byte),
        .emu_t(emu_t), .i2c_cfg_stb(i2c_cfg_stb), .i2c_tt_we(i2c_tt_we), .i2c_fire_stb(i2c_fire_stb),
        .emu_dr_width(emu_dr_width), .emu_fifo_flush(emu_fifo_flush), .emu_pinmap(emu_pinmap),
        .spit_cfg_stb(spit_cfg_stb), .stat_tgt(fsm_step & (state == S_STAT_TGT)), .spit_stat_stb(spit_stat_stb));
`else
    assign emu_t = 3'd0;  assign i2c_cfg_stb = 1'b0;  assign i2c_tt_we = 1'b0;  assign i2c_fire_stb = 1'b0;
    assign emu_dr_width = 8'd50;  assign emu_fifo_flush = 1'b0;  assign emu_pinmap = 42'd0;
    assign spit_cfg_stb = 1'b0;  assign spit_stat_stb = 1'b0;
`endif

    integer i;

    always @(posedge clk) begin
        if (rst) begin
            state       <= S_IDLE;
            current_cmd <= 8'h00;
            arg_rem     <= 16'd0;
            for (i = 0; i < 9; i = i + 1) arg_buf[i] <= 8'h00;

            tx_byte     <= 8'h00;
            wave_we     <= 1'b0;

            dac_start   <= 1'b0;
            dac_stop    <= 1'b0;
            dac_cotrig_stb <= 1'b0;
            dac_period  <= {(ADDR_W+1){1'b0}};
            dac_divider <= 16'd2;
            dac_psram_mode <= 1'b0;
            dac_psram_base <= 24'd0;
            dac_psram_len  <= 24'd0;
            stop_after_stb <= 1'b0;
            dac_ctrl       <= 8'h00;   // DAC8551 frame until DAC_CTRL says otherwise
            dac_sclk24     <= 1'b0;    // v68: 16 MHz SCLK until DAC_CTRL asks for 24 MHz
            lines_low      <= 1'b0;    // v69: the DAC and ADC pins are driven as before until asked
            dac_wr_stb     <= 1'b0;
            dac_loop_mode <= 1'b0;
            cap_start     <= 1'b0;
            cap_divider   <= 16'd60;   // the ADC's floor (v40: the engine no longer clamps)
            cap_base_stb  <= 1'b0;
            adc_rate_stb  <= 1'b0;
            cap_test_ramp <= 1'b0;   /* persistent — reset only, not per-cycle */
            psram_cs_force <= 1'b0;
            trig_ch   <= 4'd0;  trig_en  <= 1'b0;   /* untriggered until SET_TRIGGER */
            trig_edge <= 1'b0;  trig_pol <= 1'b0;  trig_pre <= 1'b0;
            cs_active_d <= 1'b0;

            gpio_set_stb     <= 1'b0;
            strobe_arm_begin <= 1'b0;
            strobe_ld_we     <= 1'b0;
            strobe_edge_stb  <= 1'b0;
            strobe_rd_adv    <= 1'b0;
            led_ctrl         <= 8'd0;   /* persistent — reset only, not per-cycle */
            step_start       <= 1'b0;
            swd_arm_stb      <= 1'b0;
            swd_disarm_stb   <= 1'b0;
            swd_feed_begin   <= 1'b0;
            swd_feed_stb     <= 1'b0;
            spi_arm_stb      <= 1'b0;
            spi_cs_stb       <= 1'b0;
            q_cfg_stb        <= 1'b0;

            i2c_reg_we        <= 1'b0;
            emu_fifo_we       <= 1'b0;
            emu_fifo_stat_clr <= 1'b0;
            uart2_rx_re       <= 1'b0;
            uart2_rx_ovf_clr  <= 1'b0;
            la_cap_start      <= 1'b0;
            la_cap_divider    <= 16'd2;

            uart_cfg_stb      <= 1'b0;
            uart2_cfg_stb     <= 1'b0;
            uart2_tx_we       <= 1'b0;
            uart_disable_stb  <= 1'b0;
            uart_tx_we        <= 1'b0;
            uart_rx_re        <= 1'b0;
            uart_rx_ovf_clr   <= 1'b0;
        end else begin
            // 1-cycle defaults
            wave_we        <= 1'b0;
            dac_start      <= 1'b0;
            dac_stop       <= 1'b0;
            dac_cotrig_stb <= 1'b0;
            cap_start      <= 1'b0;
            gpio_set_stb   <= 1'b0;
            strobe_arm_begin <= 1'b0;
            strobe_ld_we   <= 1'b0;
            strobe_edge_stb <= 1'b0;
            strobe_rd_adv  <= 1'b0;
            step_start     <= 1'b0;
            swd_arm_stb    <= 1'b0;
            swd_disarm_stb <= 1'b0;
            swd_feed_begin <= 1'b0;
            swd_feed_stb   <= 1'b0;
            spi_arm_stb    <= 1'b0;
            spi_cs_stb     <= 1'b0;
            q_cfg_stb      <= 1'b0;
            i2c_reg_we      <= 1'b0;
            emu_fifo_we     <= 1'b0;
            emu_fifo_stat_clr <= 1'b0;
            uart2_rx_re     <= 1'b0;
            uart2_rx_ovf_clr <= 1'b0;
            la_cap_start    <= 1'b0;
            uart_cfg_stb     <= 1'b0;
            uart2_cfg_stb    <= 1'b0;
            uart2_tx_we      <= 1'b0;
            uart_disable_stb <= 1'b0;
            uart_tx_we       <= 1'b0;
            uart_rx_re       <= 1'b0;
            uart_rx_ovf_clr  <= 1'b0;
            stop_after_stb   <= 1'b0;
            dac_wr_stb       <= 1'b0;
            cap_base_stb     <= 1'b0;
            adc_rate_stb     <= 1'b0;

            cs_active_d <= cs_active;

            // CSn↑ resets the FSM
            if (cs_release) begin
                state     <= S_IDLE;
                arg_rem   <= 16'd0;
                tx_byte   <= 8'h00;
            end else if (rx_valid) begin
                case (state)
                    S_IDLE: begin
                        current_cmd <= rx_byte;
                        // Load on every opcode. Only the low nibble needs
                        // decoding for fixed-length argument collection.
                        arg_rem <= 16'd0;
                        case (rx_byte)
                            OP_PING:    begin tx_byte <= 8'hA5;            state <= S_DONE; end
                            OP_VERSION: begin tx_byte <= GATEWARE_VERSION; state <= S_DONE; end
                            OP_FPGA_FEATURES: begin tx_byte <= FEATURES; state <= S_DONE; end
                            OP_STATUS:  begin
                                tx_byte <= { 1'b0, loop_tripped, cap_overflow, swd_armed,
                                             step_busy, cap_done, cap_busy, dac_running };
                                state   <= S_DONE;
                            end
                            OP_STOP_DAC: begin
                                dac_stop       <= 1'b1;
                                dac_psram_mode <= 1'b0;   // leave PSRAM-streaming replay
                                dac_loop_mode  <= 1'b0;   // leave closed-loop control
                                state          <= S_DONE;
                            end
                            // Co-trigger: defer the NEXT DAC start until the next capture
                            // arm (top latches dac_pend).  Instant, no args.  The DAC start
                            // opcode that follows still latches period/divider/base/len and
                            // primes the deep reader — only the engine-start pulse is held.
                            OP_DAC_ARM_ON_CAPTURE: begin
                                dac_cotrig_stb <= 1'b1;
                                state          <= S_DONE;
                            end
                            OP_LOAD_WAVE:    state <= S_READ_LEN0;
                            // 4-byte [count(2)][div(2)] payloads share the uniform
                            // S_COLLECT collector (was a dedicated S_ARG0..3 chain).
                            // (OP_START_CAPTURE 0x20, OP_START_MEASURE 0x30 and OP_LA_CAPTURE 0x69
                            //  retired in v40: an ADC-only or LA-only capture is OP_CAPTURE with the
                            //  other count 0, and MEASURE is DAC_ARM_ON_CAPTURE + START_DAC +
                            //  OP_CAPTURE, whose co-trigger starts the DAC on the capture's t0.  An
                            //  incoming 0x20/0x30/0x69 falls to `default` and is ignored.  Dropping
                            //  them left every capture/DAC config field with one source, which
                            //  removed their input muxes.)
                            OP_ADC_RATE:  begin arg_rem[3:0] <= 4'd2; state <= S_COLLECT; end   // v79
                            OP_START_DAC: begin arg_rem[3:0] <= 4'd4; state <= S_COLLECT; end
`ifdef HAS_DAC_LOOP
                            // The control-loop group, loop image only (v60: all three opcodes; until
                            // v59 only INMAP, and the other images armed a loop they do not have):
                            // the deep and emulation images ignore them like any unknown opcode.
                            // Control loop arm: 8-byte [k(2)][vmin(2)][vmax(2)][tick_div(2)].
                            OP_START_DAC_LOOP: begin arg_rem[3:0] <= 4'd8; state <= S_COLLECT; end
                            // Loop INPUT SOURCE (v29): 5-byte [src][fixed(2)][step(2)].  Legal
                            // whether or not the loop is armed — a running loop picks the new
                            // source/value up on its next tick.
                            OP_DAC_LOOP_SRC: begin arg_rem[3:0] <= 4'd5; state <= S_COLLECT; end
                            // Loop INPUT MAP (v30): 7-byte, see cmd_loop_decode.
                            OP_DAC_LOOP_INMAP: begin arg_rem[3:0] <= 4'd7; state <= S_COLLECT; end
                            OP_ADC_DECIM:    begin arg_rem[3:0] <= 4'd2; state <= S_COLLECT; end   // v79
`endif
                            // DEEP DAC replay: 8-byte payload [base(3)][count(3)][div(2)];
                            // the waveform streams straight from PSRAM (up to 8 MB).
                            OP_START_DAC_PSRAM: begin arg_rem[3:0] <= 4'd8; state <= S_COLLECT; end
                            // Capture-tied DAC auto-stop threshold: 4-byte payload
                            // [cyc_lo][cyc_1][cyc_2][cyc_hi] (24 MHz clk cycles; 0 = disarm).
                            OP_SET_DAC_STOP_AFTER: begin arg_rem[3:0] <= 4'd4; state <= S_COLLECT; end
                            // DAC frame control byte (v49): [flags][ctrl][code(2)].
                            OP_DAC_CTRL: begin arg_rem[3:0] <= 4'd4; state <= S_COLLECT; end
                            // ADC_PROBE: latch the live sample and shift out its 2
                            // bytes (LE) with NO PSRAM/CDC/orchestrator in the path.
                            OP_ADC_PROBE: begin
                                adc_dbg_latch <= adc_dbg_sample;
                                tx_byte       <= adc_dbg_sample[7:0];   // low byte first
                                state         <= S_ADC_PROBE_HI;
                            end
                            // DAC_PROBE: live closed-loop DAC output (reuses the latch +
                            // high-byte shift state).  Pair with ADC_PROBE for (I,V) polling.
                            OP_DAC_PROBE: begin
                                adc_dbg_latch <= dac_loop_v_dbg;
                                tx_byte       <= dac_loop_v_dbg[7:0];
                                state         <= S_ADC_PROBE_HI;
                            end
                            // DAC_LOOP_IN_PROBE (v29): the value the loop's last tick actually
                            // indexed the curve with.  In a fixed/sweep run there is no ADC in
                            // the path at all, so this — not ADC_PROBE — is the loop's input.
                            OP_DAC_LOOP_IN_PROBE: begin
                                adc_dbg_latch <= dac_loop_in_dbg;
                                tx_byte       <= dac_loop_in_dbg[7:0];
                                state         <= S_ADC_PROBE_HI;
                            end
                            OP_CAPTURE_CRC_ADC: begin
                                adc_dbg_latch <= cap_crc_adc;
                                tx_byte       <= cap_crc_adc[7:0];
                                state         <= S_ADC_PROBE_HI;
                            end
                            OP_CAPTURE_CRC_LA: begin
                                adc_dbg_latch <= cap_crc_la;
                                tx_byte       <= cap_crc_la[7:0];
                                state         <= S_ADC_PROBE_HI;
                            end
                            // GPIO_GET (v35): the live LA1..LA14 levels through the 2-flop
                            // synchroniser, LE, latched here so both bytes are one snapshot.
                            // v70 hard timing (strobe_apply): the status block, and the armed frames
                            // (every payload byte to strobe_apply's buffer, the status out on MISO).
                            OP_STROBE_STATUS: begin
                                tx_byte       <= strobe_rd_byte;
                                strobe_rd_adv <= 1'b1;
                                state         <= S_STROBE_RD;
                            end
                            OP_STROBE_ARM: begin
                                tx_byte          <= strobe_rd_byte;
                                strobe_rd_adv    <= 1'b1;
                                strobe_arm_begin <= 1'b1;
                                state            <= S_STROBE_ARM;
                            end
                            OP_STROBE_EDGE: begin arg_rem[3:0] <= 4'd1; state <= S_COLLECT; end
                            OP_GPIO_GET: begin
                                adc_dbg_latch <= {2'b00, la_levels};
                                tx_byte       <= la_levels[7:0];
                                state         <= S_ADC_PROBE_HI;
                            end
                            // TRIGGER_STATUS (v35): bit0 waiting for the trigger, bit1 fired since
                            // the arm.  v69: bit2 = module lines low (DAC_CTRL bits 4 and 5).
                            // Not in STATUS: the firmware takes its bit 7, the only free one, as a
                            // stuck-high MISO.  One reply byte, like STATUS.
                            OP_TRIGGER_STATUS: begin
                                tx_byte <= {5'b0, lines_low, trig_fired, trig_wait};
                                state   <= S_DONE;
                            end
                            // Capture trigger (v35): [channel][mode][flags(reserved)].
                            OP_SET_TRIGGER: begin arg_rem[3:0] <= 4'd3; state <= S_COLLECT; end
                            // 10-byte payload: [adc_cnt(3)][adc_div(2)][la_cnt(3)][la_div(2)]
                            // — both counts 24-bit so a single unified capture can span
                            // the multi-MB ADC region AND the multi-MB LA region.
                            OP_CAPTURE: begin arg_rem[3:0] <= 4'd10; state <= S_COLLECT; end
                            // Runtime PSRAM bases for tri-capture (0x32): 6-byte payload.
                            OP_SET_CAPTURE_BASES: begin arg_rem[3:0] <= 4'd6; state <= S_COLLECT; end

                            // ---- LA GPIO bank ----
                            OP_GPIO_SET:  begin arg_rem[3:0] <= 4'd2; state <= S_COLLECT; end
                            OP_SET_LED:   begin arg_rem[3:0] <= 4'd1; state <= S_COLLECT; end
                            // OP_WARMBOOT (0x17) removed in v24 — SB_WARMBOOT is HW-dead on this
                            // board (config-SPI = shared PSRAM bus).  An incoming 0x17 now falls
                            // through to `default: state <= S_DONE` and is safely ignored.
                            OP_CAPTURE_TEST: begin arg_rem[3:0] <= 4'd1; state <= S_COLLECT; end
                            OP_PSRAM_CS:     begin arg_rem[3:0] <= 4'd1; state <= S_COLLECT; end
                            OP_GPIO_STEP: begin arg_rem[3:0] <= 4'd5; state <= S_COLLECT; end

                            // ---- SWD ----
                            OP_SWD_ARM:    begin arg_rem[3:0] <= 4'd3; state <= S_COLLECT; end
                            OP_SWD_FEED,
                            OP_SWD_QFEED:  begin swd_feed_begin <= 1'b1; state <= S_READ_LEN0; end
                            // (reply BRAM addr 0 = arg_count, cleared above, is preloaded
                            //  from here on: same 1-cycle latency trick as READ_CAPTURE)
                            OP_SWD_READ:   state <= S_READ_LEN0;
                            OP_SWD_DISARM: begin swd_disarm_stb <= 1'b1; state <= S_DONE; end

                            // ---- SPI master (v44) ----
                            OP_SPI_ARM:    begin arg_rem[3:0] <= 4'd6; state <= S_COLLECT; end
                            OP_SPI_CS:     begin arg_rem[3:0] <= 4'd1; state <= S_COLLECT; end
                            OP_SPI_STATUS: begin
                                tx_byte <= {6'b0, spi_busy, spi_mode};
                                state   <= S_DONE;
                            end

                            // ---- SWD transfer queue (v45) ----
                            OP_SWD_QCONFIG: begin arg_rem[3:0] <= 4'd2; state <= S_COLLECT; end
                            // [qptr_lo][flags], one snapshot (the ADC_PROBE 2-byte path)
                            OP_SWD_QSTATUS: begin
                                adc_dbg_latch <= {q_flags, q_done};
                                tx_byte       <= q_done;
                                state         <= S_ADC_PROBE_HI;
                            end

`ifdef HAS_EMULATION
                            // ---- emulated sensors (emulation image only, v54) ----
                            OP_I2C_CONFIG:   begin arg_rem[3:0] <= 4'd8; state <= S_COLLECT; end
                            OP_I2C_DISABLE:  begin arg_rem[3:0] <= 4'd1; state <= S_COLLECT; end
                            OP_I2C_LOAD_REGS, OP_I2C_READ_REGS,
                            OP_I2C_LOAD_ATTRS, OP_I2C_READ_ATTRS,
                            OP_I2C_READ_LOG: state <= S_REG_TGT;
                            OP_I2C_STATUS:   state <= S_STAT_TGT;
                            OP_I2C_TIMES:    begin arg_rem[3:0] <= 4'd4; state <= S_COLLECT; end
                            OP_I2C_DRDY:     begin arg_rem[3:0] <= 4'd2; state <= S_COLLECT; end
                            OP_EMU_PINMAP:   begin arg_rem[3:0] <= 4'd7; state <= S_COLLECT; end
                            OP_EMU_CONFIG:   begin arg_rem[3:0] <= 4'd2; state <= S_COLLECT; end
                            OP_SPIT_CONFIG:  begin arg_rem[3:0] <= 4'd7; state <= S_COLLECT; end
                            OP_EMU_FIFO_WRITE: state <= S_READ_LEN0;
                            // [level_lo][flags], one snapshot (the ADC_PROBE 2-byte path); clears the sticky flags
                            OP_EMU_FIFO_STATUS: begin
                                adc_dbg_latch     <= {emu_fifo_unf, emu_fifo_ovf, 2'b00, emu_fifo_level};
                                tx_byte           <= emu_fifo_level[7:0];
                                emu_fifo_stat_clr <= 1'b1;
                                state             <= S_ADC_PROBE_HI;
                            end
                            OP_UART2_CONFIG: begin arg_rem[3:0] <= 4'd6; state <= S_COLLECT; end
                            OP_UART2_WRITE,
                            OP_UART2_READ:   state <= S_READ_LEN0;
                            OP_UART2_STATUS: begin
                                adc_dbg_latch    <= {uart2_rx_frame_err, uart2_rx_overflow, uart2_armed, uart2_tx_empty,
                                                     uart2_tx_full, 2'b00, uart2_rx_avail};
                                tx_byte          <= uart2_rx_avail[7:0];
                                uart2_rx_ovf_clr <= 1'b1;
                                state            <= S_ADC_PROBE_HI;
                            end
`endif

                            // ---- UART proxy ----
                            OP_UART_CONFIG:  begin arg_rem[3:0] <= 4'd6; state <= S_COLLECT; end
                            OP_UART_CONFIG2: begin arg_rem[3:0] <= 4'd8; state <= S_COLLECT; end
                            OP_UART_DISABLE: begin uart_disable_stb <= 1'b1; state <= S_DONE; end
                            OP_UART_WRITE,
                            OP_UART_READ:    state <= S_READ_LEN0;
                            OP_UART_STATUS: begin
                                arg_rem         <= UART_STATUS_LEN;
                                tx_byte         <= uart_rx_avail[7:0];   // byte 0
                                // v79: avail bit 8 and the sticky flags in one snapshot with byte 0, and
                                // the flags clear with it, as UART2_STATUS.  Read per byte, the count
                                // could step 255 -> 256 between its two bytes and read 511, and an error
                                // between a byte and the clear after the last one was lost.
                                {adc_dbg_latch[15:14], adc_dbg_latch[9:8]} <=
                                    {uart_rx_frame_err, uart_rx_overflow, uart_rx_parity_err, uart_rx_avail[8]};
                                uart_rx_ovf_clr <= 1'b1;
                                state           <= S_UART_STATUS;
                            end

                            default: state <= S_DONE; // unknown cmd -> wait for CSn↑
                        endcase
                    end

                    S_READ_LEN0: begin
                        arg_rem[7:0] <= rx_byte;   // low byte holds through S_READ_LEN1
                        state        <= S_READ_LEN1;
                    end

                    S_READ_LEN1: begin
                        // arg_count: still 0 from S_IDLE, or the I2C start address.
                        // Full 16-bit length is the byte just received (hi) with
                        // the low byte latched in S_READ_LEN0.  Loading arg_rem
                        // here covers every length-prefixed streaming state.
                        arg_rem[15:8] <= rx_byte;
                        // Dispatch on the latched command.  Empty-payload reads
                        // (len==0) skip straight to S_DONE.  The read paths preload
                        // their first BRAM/FIFO byte here to hide the 1-cycle read
                        // latency before the streaming state shifts it out.
                        (* parallel_case *) casez (current_cmd)
                            `CD_LOAD_WAVE: state <= S_LOAD_DATA;
                            `CD_SWD_FEED, `CD_SWD_QFEED:
                                state <= ({rx_byte, arg_rem[7:0]} == 16'd0)
                                           ? S_DONE : S_SWD_FEED;
                            `CD_SWD_READ:
                                if ({rx_byte, arg_rem[7:0]} == 16'd0) state <= S_DONE;
                                else begin
                                    tx_byte     <= swd_rd_data;
                                    state       <= S_SWD_READ;
                                end
                            // arg_count = start address (S_REG_ADDR) is the write/read
                            // port address in S_REG_LOAD/S_REG_READ.
                            `CD_I2C_LOAD_REGS, `CD_I2C_LOAD_ATTRS:
                                state <= ({rx_byte, arg_rem[7:0]} == 16'd0)
                                           ? S_DONE : S_REG_LOAD;
                            `CD_I2C_READ_REGS, `CD_I2C_READ_ATTRS, `CD_I2C_READ_LOG:
                                if ({rx_byte, arg_rem[7:0]} == 16'd0) state <= S_DONE;
                                else begin
                                    tx_byte <= i2c_reg_rdata;   // i2c_reg_addr = start address
                                    state   <= S_REG_READ;
                                end
                            `CD_UART_WRITE, `CD_UART2_WRITE, `CD_EMU_FIFO_WRITE:
                                state <= ({rx_byte, arg_rem[7:0]} == 16'd0)
                                           ? S_DONE : S_UART_WRITE;
                            `CD_UART_READ, `CD_UART2_READ:
                                if ({rx_byte, arg_rem[7:0]} == 16'd0) state <= S_DONE;
                                else begin
                                    // preload head byte + pop so the FIFO advances (opcode bit2: UART2).
                                    tx_byte     <= current_cmd[2] ? uart2_rx_rdata : uart_rx_rdata;
                                    uart_rx_re  <= ~current_cmd[2];
                                    uart2_rx_re <=  current_cmd[2];
                                    state       <= S_UART_READ;
                                end
                            default: state <= S_DONE;
                        endcase
                    end

                    S_LOAD_DATA: begin
                        wave_we    <= 1'b1;         // arg_count advances with it (below)
                        if (last_byte) state <= S_DONE;
                        arg_rem   <= arg_rem   - 16'd1;
                    end

                    // ---- fixed-length argument collector ----
                    // Stores bytes into arg_buf; on the final byte it dispatches
                    // using rx_byte for the last slot (which isn't latched yet).
                    S_COLLECT: begin
                        // v40: a SHIFT register, not an indexed write.  Each byte but the last
                        // shifts in at arg_buf[8], so byte i of an n-byte payload sits at
                        // arg_buf[10-n+i] and the last is rx_byte: a trailing field lands in
                        // the same slot whatever the payload length (START_DAC and
                        // START_DAC_PSRAM share one dac_divider source), and there is no
                        // per-slot write decode.  The last byte does not shift, so registered
                        // decodes (at this edge) and strobe-qualified wires (the next cycle)
                        // see the same positions.
                        if (!last_byte) begin
                            for (i = 0; i < 8; i = i + 1) arg_buf[i] <= arg_buf[i+1];
                            arg_buf[8] <= rx_byte;
                        end
                        if (last_byte) begin
                            (* parallel_case *) casez (current_cmd)
                                // 4-byte [count(2)][div(2)] arming opcodes: the
                                // last byte (div_hi) is rx_byte, the rest are in
                                // arg_buf[0..2].  (Was the dedicated S_ARG0..3 chain.)
                                `CD_START_DAC: begin
                                    dac_period  <= {arg_buf[7][ADDR_W-8:0], arg_buf[6]};
                                    dac_divider <= {rx_byte, arg_buf[8]};
                                    dac_start   <= 1'b1;
                                    // A BRAM-waveform start must SELECT the BRAM waveform.  The
                                    // mode registers are LEVELS, so leaving either set here armed
                                    // the engine with a DIFFERENT source than the caller loaded:
                                    // dac_psram_mode kept the deep reader as the source, which in
                                    // the deep image also keeps it CONTENDING FOR THE SHARED QUAD
                                    // BUS against the ADC/LA capture writer (corrupt capture), and
                                    // in the loop image starves the engine (rd_strm_valid tied 0 ->
                                    // the DAC holds a constant level).  Only OP_STOP_DAC used to
                                    // clear it, so a `generate` after a deep `replay` was silently
                                    // still replaying.  Both cleared unconditionally now (v31).
                                    dac_loop_mode  <= 1'b0;   // normal replay exits the loop
                                    dac_psram_mode <= 1'b0;   // ...and exits deep PSRAM streaming
                                end
`ifdef HAS_DAC_LOOP
                                // Control loop arm: [k(2)][vmin(2)][vmax(2)][tick_div(2)].  The loop's
                                // strobes are in cmd_loop_decode; the DAC source and start stay here
                                // with the other DAC starts.
                                `CD_START_DAC_LOOP: begin
                                    dac_loop_mode <= 1'b1;
                                    // v79: the DAC's highest rate (reload = divider 4 - 1), not the
                                    // divider the last START_DAC or replay left here.
                                    dac_divider   <= 16'd3;
                                    dac_start     <= 1'b1;   // kick the DAC8551 into streaming
                                end
`endif
                                `CD_GPIO_SET: begin
                                    gpio_set_stb  <= 1'b1;
                                end
                                `CD_STROBE_EDGE: strobe_edge_stb <= 1'b1;   // v70: the edge latch
                                `CD_SET_LED: begin
                                    led_ctrl <= rx_byte;   // 1 arg: the LED mask
                                end
                                `CD_CAPTURE_TEST: begin
                                    cap_test_ramp <= rx_byte[0];    // 0=real ADC, 1=ramp self-test
                                end
                                `CD_PSRAM_CS: begin
                                    psram_cs_force <= rx_byte[0];   // 1=force PSRAM /CS low
                                end
                                `CD_SWD_ARM: begin
                                    swd_arm_stb      <= 1'b1;
                                end
                                // [sck][mosi][miso][cs][half][flags(=rx_byte)] / [level(=rx_byte)]
                                `CD_SPI_ARM: spi_arm_stb <= 1'b1;
                                `CD_SPI_CS:  spi_cs_stb  <= 1'b1;
                                `CD_SWD_QCONFIG: q_cfg_stb <= 1'b1;   // [half][idle(=rx_byte)]
                                `CD_GPIO_STEP: begin
                                    // [channel][steps_lo][steps_hi][delay_lo][delay_hi(=rx_byte)]
                                    step_start   <= 1'b1;
                                end
                                // Unified capture: arm the ADC and the raw 14-ch LA
                                // producers on the SAME cycle (shared t0), each with
                                // its own count+divider -> two independent PSRAM
                                // regions.  adc_cnt=0 => ADC not captured; la_cnt=0 =>
                                // LA not captured.  See top_v2.v / psram_dual_writer.
                                `CD_CAPTURE: begin
                                    // [adc_cnt_lo][adc_cnt_mid][adc_cnt_hi][adc_div_lo][adc_div_hi]
                                    // [la_cnt_lo][la_cnt_mid][la_cnt_hi][la_div_lo][la_div_hi(=rx_byte)]
                                    // BOTH counts are now full 24-bit so a single unified
                                    // capture spans the multi-MB ADC region AND the multi-MB
                                    // LA region (each read back chunked from PSRAM — no longer
                                    // bounded by the old shared 32768-sample RAM buffer).
                                    // A producer that is not in this capture (count 0) keeps its
                                    // divider: cap_divider also paces the free-running ADC that
                                    // ADC_PROBE and the control loop read, and an LA-only capture
                                    // (the retired 0x69) never touched it.  Same for the LA.
                                    if (cap_count    != 24'd0) cap_divider    <= {arg_buf[4], arg_buf[3]};
                                    if (la_cap_count != 24'd0) la_cap_divider <= {rx_byte,    arg_buf[8]};
                                    cap_start      <= 1'b1;   // arm ADC producer
                                    la_cap_start   <= 1'b1;   // arm LA producer (same cycle)
                                end
                                // v79: the free-running ADC's period, without a capture: [period(2)].
                                `CD_ADC_RATE: begin
                                    cap_divider  <= {rx_byte, arg_buf[8]};
                                    adc_rate_stb <= 1'b1;
                                end
                                // Latch runtime PSRAM region bases (6-byte payload):
                                // [la_base_lo,mid,hi][adc_base_lo,mid,hi(=rx_byte)].
                                `CD_SET_CAPTURE_BASES: begin
                                    /* payload [la_base(3)][adc_base(3)]; LA base ignored
                                       (always 0), only the ADC base is programmable. */
                                    cap_base_stb <= 1'b1;
                                end
                                // DEEP DAC replay from PSRAM: [base_lo][base_mid][base_hi]
                                // [cnt_lo][cnt_mid][cnt_hi][div_lo][div_hi(=rx_byte)].  Set
                                // the streaming mode LEVEL and pulse the DAC engine start;
                                // the top latches base/len into the DAC clock domain and
                                // the reader streams the waveform out of PSRAM.
`ifdef USE_DEEP_REPLAY
                                // v60: decoded only in the deep image.  The others have no reader to
                                // stream from (the firmware sends it to the deep image only), so they
                                // collect its payload and ignore it: no mode, no DAC start.
                                `CD_START_DAC_PSRAM: begin
                                    dac_psram_base <= {arg_buf[4], arg_buf[3], arg_buf[2]};  // 24-bit byte base
                                    dac_psram_len  <= {arg_buf[7], arg_buf[6], arg_buf[5]};  // 24-bit SAMPLE count
                                    dac_divider    <= {rx_byte,    arg_buf[8]};
                                    dac_psram_mode <= 1'b1;
                                    dac_start      <= 1'b1;
                                end
`endif
                                // Capture-tied DAC auto-stop for the NEXT capture (v40: one-shot,
                                // loads the top's countdown).  0 disarms.
                                //   [cyc_lo][cyc_1][cyc_2][cyc_hi(=rx_byte)]
                                `CD_SET_DAC_STOP_AFTER: begin
                                    stop_after_stb <= 1'b1;
                                end
                                // DAC frame control (v49): [flags][ctrl][code_lo][code_hi(=rx_byte)].
                                // flags bit0 = ctrl becomes the stream control byte (taken at the
                                // next DAC start), bit1 = send {ctrl, code} once (dac_wr_cfg),
                                // v68: bit2 = the SCLK mode becomes bit3 (taken at the next start).
                                // v69: bit4 = module lines low becomes bit5 (at once).
                                `CD_DAC_CTRL: begin
                                    if (arg_buf[6][0]) dac_ctrl <= arg_buf[7];
                                    if (arg_buf[6][2]) dac_sclk24 <= arg_buf[6][3];
                                    if (arg_buf[6][4]) lines_low  <= arg_buf[6][5];
                                    dac_wr_stb <= arg_buf[6][1];
                                end
                                // Capture trigger (persistent; the top applies it at every later
                                // arm): [channel][mode][flags(reserved, =rx_byte)].  The mode is
                                // decoded here so the top's per-cycle test is a mux + two compares.
                                `CD_SET_TRIGGER: begin
                                    trig_ch   <= arg_buf[7][3:0];
                                    trig_en   <= (arg_buf[8] != 8'd0) && (arg_buf[8] <= 8'd4);
                                    trig_edge <= (arg_buf[8] == 8'd1) || (arg_buf[8] == 8'd2);
                                    trig_pol  <= (arg_buf[8] == 8'd1) || (arg_buf[8] == 8'd3);
                                    trig_pre  <= rx_byte[0];   // flags: the last byte
                                end
                                // (v60: the emulation image's I2C_* / EMU_* / SPIT_CONFIG decodes are in
                                //  cmd_emu_decode below, fed col_last.)
                                // [rx_ch][tx_ch][div_lo][div_mid][div_hi][flags(=rx_byte)]: rx_ch is arg_buf[4],
                                // div_hi arg_buf[8].  flags: bit0 enable, v56 bit1 parity, bit2 odd, bit3 two
                                // stop bits, v57 bit4 half duplex, v58 bit5 DE, bit6 DE active low.
                                // v60 UART_CONFIG2: the same with [ext][de_ch] in front (uart_cfg_de_ch above).
                                `CD_UART_CONFIG,
                                `CD_UART_CONFIG2: uart_cfg_stb <= 1'b1;
                                // UART_CONFIG's payload; the uart wires above carry it (rx_ch unused).
                                `CD_UART2_CONFIG: uart2_cfg_stb <= 1'b1;
                                default: ;
                            endcase
                            state <= S_DONE;
                        end
                        arg_rem   <= arg_rem   - 16'd1;
                    end

                    S_SWD_FEED: begin
                        swd_feed_stb  <= 1'b1;
                        if (last_byte) state <= S_DONE;
                        arg_rem   <= arg_rem   - 16'd1;
                    end

                    S_SWD_READ: begin
                        // Mirror of the length-prefixed read-back loop for the SWD reply buffer.
                        if (!last_byte) begin
                            tx_byte     <= swd_rd_data;   // swd_rd_addr = arg_count + 1 next
                            arg_rem     <= arg_rem   - 16'd1;
                        end else begin
                            state <= S_DONE;
                        end
                    end

                    // ---- emulated sensors: register image load / read (v54: target byte first) ----
                    S_REG_TGT: begin              // the target byte: cmd_emu_decode takes emu_t
                        state <= S_REG_ADDR;
                    end
                    // I2C_STATUS: the target byte; the reply starts with a pad byte while the target's
                    // status snapshot (refreshed every 5 clk) catches up.
                    S_STAT_TGT: begin             // the target byte: cmd_emu_decode takes emu_t
                        tx_byte <= 8'h00;
                        arg_rem <= I2C_STATUS_LEN;
                        state   <= S_I2C_STATUS;
                    end
                    S_REG_ADDR: begin
                        state         <= S_READ_LEN0;
                    end

                    S_REG_LOAD: begin
                        i2c_reg_we    <= 1'b1;      // arg_count advances with it (below)
                        if (last_byte) state <= S_DONE;
                        arg_rem   <= arg_rem   - 16'd1;
                    end

                    S_REG_READ: begin
                        if (!last_byte) begin
                            tx_byte       <= i2c_reg_rdata;   // i2c_reg_raddr = arg_count + 1 next
                            arg_rem       <= arg_rem   - 16'd1;
                        end else begin
                            state <= S_DONE;
                        end
                    end

                    S_I2C_STATUS: begin
                        if (!last_byte) begin
                            tx_byte   <= i2c_status_next(arg_rem[2:0]);
                            arg_rem   <= arg_rem   - 16'd1;
                        end else begin
                            state <= S_DONE;
                        end
                    end

                    // ADC_PROBE second byte: low byte already shifted out (loaded in
                    // S_IDLE); this rx_valid clocks the high byte, then park.
                    S_STROBE_RD, S_STROBE_ARM: begin
                        tx_byte       <= strobe_rd_byte;
                        strobe_rd_adv <= 1'b1;
                        strobe_ld_we  <= (state == S_STROBE_ARM);
                    end

                    S_ADC_PROBE_HI: begin
                        tx_byte <= adc_dbg_latch[15:8];
                        state   <= S_DONE;
                    end

                    // (S_LA_READ — the I2C-LA read-back stream — removed in v24.)

                    // ---- UART proxy: stream bytes into the TX FIFO ----
                    S_UART_WRITE: begin
                        // opcode bits 3:2 pick the FIFO: 0x72 UART_WRITE, 0x76 UART2_WRITE,
                        // 0x7A EMU_FIFO_WRITE (v54).
                        uart_tx_we    <= ~current_cmd[2] & ~current_cmd[3];
                        uart2_tx_we   <= current_cmd[2];
                        emu_fifo_we   <= current_cmd[3];
                        if (last_byte) state <= S_DONE;
                        arg_rem   <= arg_rem   - 16'd1;
                    end

                    // ---- UART proxy: stream bytes out of the RX FIFO ----
                    // head byte was preloaded + popped in S_READ_LEN1; each
                    // subsequent padding byte sends the new head and pops again.
                    S_UART_READ: begin
                        if (!last_byte) begin
                            tx_byte     <= current_cmd[2] ? uart2_rx_rdata : uart_rx_rdata;
                            uart_rx_re  <= ~current_cmd[2];
                            uart2_rx_re <=  current_cmd[2];
                            arg_rem     <= arg_rem   - 16'd1;
                        end else begin
                            state <= S_DONE;
                        end
                    end

                    S_UART_STATUS: begin
                        if (!last_byte) begin
                            tx_byte   <= uart_status_next(arg_rem[1:0]);
                            arg_rem   <= arg_rem   - 16'd1;
                        end else begin
                            state <= S_DONE;
                        end
                    end

                    S_DONE: begin
                        // Stay here until CSn↑; ignore further bytes.
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

`ifndef SYNTHESIS
    // Dynamic half of the masked-decode check: whatever opcode a bench drives into S_COLLECT or
    // S_READ_LEN1 must be in that state's table, or its patterns were never checked against it.
    always @(posedge clk) begin : masked_decode_dynamic
        integer a;  reg known;
        if (!rst && rx_valid && !cs_release && (state == S_COLLECT || state == S_READ_LEN1)) begin
            known = 1'b0;
            if (state == S_COLLECT) begin
                for (a = 0; a < N_COLLECT; a = a + 1) if (current_cmd == COLLECT_OPS[a*8 +: 8]) known = 1'b1;
            end else begin
                for (a = 0; a < N_STREAM; a = a + 1)  if (current_cmd == STREAM_OPS[a*8 +: 8])  known = 1'b1;
            end
            if (!known)
                $display("FAIL cmd_dispatch: opcode %02h reached state %0d but is not in its masked-decode table",
                         current_cmd, state);
        end
    end
`endif

endmodule

// ============================================================================
// cmd_loop_decode (v60): the loop image's control-loop command group of cmd_dispatch: the one-clk
// strobes that tell dac_loop (through engine_block's CDCs) to take the payload on the loop_*_cfg
// wires, on the FSM's col_last edge.  START_DAC_LOOP's DAC source and start stay in the FSM.
// ============================================================================
module cmd_loop_decode (
    input  wire       clk,
    input  wire       rst,
    input  wire       col_last,
    input  wire [7:0] cmd,
    output reg        loop_arm_stb,    // START_DAC_LOOP  [k(2)][vmin(2)][vmax(2)][tick_div(2)]
    output reg        loop_src_stb,    // DAC_LOOP_SRC    [src][fixed(2)][step(2)]: the registers only
    output reg        loop_inmap_stb,  // DAC_LOOP_INMAP  [in_zero(2)][in_gain(2)][in_trip(2)][flags]
    output reg        adc_decim_stb    // ADC_DECIM       [skip(2)] (v79)
);
    always @(posedge clk) begin
        loop_arm_stb <= 1'b0;  loop_src_stb <= 1'b0;  loop_inmap_stb <= 1'b0;  adc_decim_stb <= 1'b0;
        if (!rst && col_last) begin
            casez (cmd)
                `CD_START_DAC_LOOP: loop_arm_stb   <= 1'b1;
                `CD_DAC_LOOP_SRC:   loop_src_stb   <= 1'b1;
                `CD_DAC_LOOP_INMAP: loop_inmap_stb <= 1'b1;
                `CD_ADC_DECIM:      adc_decim_stb  <= 1'b1;
                default: ;
            endcase
        end
    end
endmodule

// ============================================================================
// cmd_emu_decode (v60): the emulation image's command group of cmd_dispatch.  It registers the
// configuration strobes and fields of the I2C_* / EMU_* / SPIT_CONFIG commands from the collected
// payload on the FSM's col_last edge (current_cmd is then an S_COLLECT opcode, so the masked
// patterns tell it apart from the rest of that set), and the target byte on tgt_byte.  Until v59
// these were case items inside cmd_dispatch's FSM; timing and behavior are the same.
// ============================================================================
module cmd_emu_decode (
    input  wire        clk,
    input  wire        rst,
    input  wire        col_last,      // the last payload byte of an S_COLLECT command (rx_byte)
    input  wire        tgt_byte,      // the target byte of I2C_LOAD/READ_REGS/ATTRS/LOG, I2C_STATUS
    input  wire [7:0]  cmd,
    input  wire [7:0]  a2, a3, a4, a5, a6, a7, a8,   // arg_buf[2..8]
    input  wire [7:0]  rx_byte,
    output reg  [2:0]  emu_t,
    output reg         i2c_cfg_stb,
    output reg         i2c_tt_we,
    output reg         i2c_fire_stb,
    output reg  [7:0]  emu_dr_width = 8'd50,
    output reg         emu_fifo_flush,
    output reg  [41:0] emu_pinmap = 42'd0,
    output reg         spit_cfg_stb,
    input  wire        stat_tgt,      // tgt_byte of I2C_STATUS
    output reg         spit_stat_stb  // v79: an I2C_STATUS of the SPI target starts (its snapshot)
);
    always @(posedge clk) begin
        if (rst) begin
            emu_t <= 3'd0;  emu_dr_width <= 8'd50;  emu_pinmap <= 42'd0;
            i2c_cfg_stb <= 1'b0;  i2c_tt_we <= 1'b0;  i2c_fire_stb <= 1'b0;
            emu_fifo_flush <= 1'b0;  spit_cfg_stb <= 1'b0;  spit_stat_stb <= 1'b0;
        end else begin
            spit_stat_stb <= stat_tgt & rx_byte[2];
            i2c_cfg_stb <= 1'b0;  i2c_tt_we <= 1'b0;  i2c_fire_stb <= 1'b0;
            emu_fifo_flush <= 1'b0;  spit_cfg_stb <= 1'b0;
            if (tgt_byte) emu_t <= rx_byte[2:0];
            if (col_last) begin
                casez (cmd)
                    // [target][addr7][sda][scl][flags][page][mask][drdy(=rx_byte)]: i2c_cfg_data
                    `CD_I2C_CONFIG:  begin i2c_cfg_stb  <= 1'b1; emu_t <= a2[2:0];      end
                    `CD_I2C_DISABLE: begin i2c_cfg_stb  <= 1'b1; emu_t <= rx_byte[2:0]; end   // [target]
                    `CD_I2C_TIMES:   begin i2c_tt_we    <= 1'b1; emu_t <= a6[2:0];      end   // [target][index][time(2)]
                    `CD_I2C_DRDY:    begin i2c_fire_stb <= 1'b1; emu_t <= a8[2:0];      end   // [target][action]
                    // 7 bytes, two LA wires each: wire 2j in the low nibble of byte j
                    `CD_EMU_PINMAP:
                        emu_pinmap <= {rx_byte[6:4], rx_byte[2:0], a8[6:4], a8[2:0], a7[6:4], a7[2:0],
                                       a6[6:4], a6[2:0], a5[6:4], a5[2:0], a4[6:4], a4[2:0], a3[6:4], a3[2:0]};
                    `CD_EMU_CONFIG:  begin emu_dr_width <= a8; emu_fifo_flush <= rx_byte[0]; end   // [dr_width][flags]
                    `CD_SPIT_CONFIG: spit_cfg_stb <= 1'b1;   // 8 bytes: spit_cfg
                    default: ;
                endcase
            end
        end
    end
endmodule

// the masked-decode patterns are local to this file
`undef CD_START_DAC
`undef CD_DAC_LOOP_SRC
`undef CD_DAC_LOOP_INMAP
`undef CD_ADC_DECIM
`undef CD_ADC_RATE
`undef CD_START_DAC_LOOP
`undef CD_GPIO_SET
`undef CD_SET_LED
`undef CD_CAPTURE_TEST
`undef CD_PSRAM_CS
`undef CD_SWD_ARM
`undef CD_SPI_ARM
`undef CD_SPI_CS
`undef CD_SWD_QCONFIG
`undef CD_GPIO_STEP
`undef CD_CAPTURE
`undef CD_SET_CAPTURE_BASES
`undef CD_START_DAC_PSRAM
`undef CD_SET_DAC_STOP_AFTER
`undef CD_SET_TRIGGER
`undef CD_I2C_CONFIG
`undef CD_UART_CONFIG
`undef CD_UART2_CONFIG
`undef CD_UART_CONFIG2
`undef CD_UART2_WRITE
`undef CD_UART2_READ
`undef CD_I2C_DISABLE
`undef CD_I2C_TIMES
`undef CD_I2C_DRDY
`undef CD_EMU_PINMAP
`undef CD_EMU_CONFIG
`undef CD_SPIT_CONFIG
`undef CD_I2C_LOAD_ATTRS
`undef CD_I2C_READ_ATTRS
`undef CD_EMU_FIFO_WRITE
`undef CD_I2C_READ_LOG
`undef CD_LOAD_WAVE
`undef CD_SWD_FEED
`undef CD_SWD_QFEED
`undef CD_SWD_READ
`undef CD_I2C_LOAD_REGS
`undef CD_I2C_READ_REGS
`undef CD_UART_WRITE
`undef CD_UART_READ

// ---------------------------------------------------------------------------
// hold_ram (v79): a 16-bit setting in one block RAM instead of 16 flip-flops with an enable, which
// cost a logic cell each when nothing drives them but another register.  `q` is d two clk after we
// (the RAM reads the old word in the clk that writes it).  INIT is the value from configuration on;
// there is no reset, and the design needs none: its reset runs only after a configuration.
// ---------------------------------------------------------------------------
module hold_ram #(parameter [15:0] INIT = 16'h0000)(
    input  wire        clk,
    input  wire        we,
    input  wire [15:0] d,
    output wire [15:0] q
);
    SB_RAM40_4K #(.READ_MODE(0), .WRITE_MODE(0), .INIT_0({240'd0, INIT})) ram (
        .RDATA(q), .RADDR(11'd0), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WADDR(11'd0), .WCLK(clk), .WCLKE(1'b1), .WDATA(d), .WE(we), .MASK(16'h0000));
endmodule
