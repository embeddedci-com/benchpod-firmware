// ============================================================================
// top_v2.v — top-level for the STM32 "vbench-pod" board (VERSION=v2).
//
// UNIFIED CAPTURE: the 16-bit serial ADC (MCP33131) and the raw 14-channel logic
// analyzer are captured SIMULTANEOUSLY off one trigger, each into its OWN contiguous
// PSRAM region, by two independent producers -> one psram_dual_writer (the LA through
// its spram_ring16, the ADC straight into the writer's staging FIFO; see the capture
// burst buffering note below).  There are no tags and no per-sample timestamps: sample i of
// each stream is at t0 + i*divider, and both counters start at the same arm cycle,
// so the two captures are time-aligned by construction.  Protocol interpretation
// (I2C/SPI/UART decode) is done OFF the FPGA (server / STM32) from the raw LA
// words — the FPGA does only deterministic capture.
//
// This replaces the old mode-exclusive zoo (ADC-only / correlated ADC+I2C-LA /
// deep-LA) and the tagged capture_merge stream; capture_merge/spram_ring/cdc/
// la_drain_ctrl/i2c_la (as a capture path) are no longer instantiated here.
//
// SINGLE-CLOCK CAPTURE + 48 MHz DDR DRAIN.  The whole capture datapath — ADC/LA
// producers, both rings, the writer FSM and FIFOs, and the control plane — runs on
// one 24 MHz `clk` (clk48÷2), preserving the single-clock collapse that fixed the
// "ADC reads 0x5555" mis-latch.  ONLY the PSRAM
// write OUTPUT is sped up: psram_dual_writer emits one "cell" (=1 byte) per clk
// cycle and a thin clk48 serializer shifts it out at one nibble per clk48 cycle
// (~24 MB/s), with SCLK driven by a DDR SB_IO on clk48 (rises mid-eye).  The
// clk->clk48 hop is a synchronous 1:2 gearbox (cell_gearbox48), NOT the async class
// that caused 0x5555.  The shared quad bus is tristated when the STM32 owns it
// (bus_own / PG0).
//
// Three images come from this top (src/image_config.vh): the loop image (dac_loop, the
// in-fabric control loop), the deep image (-DUSE_DEEP_REPLAY: dac_psram_reader +
// psram_bus_arbiter, deep DAC replay from PSRAM) and, since v54, the emulation image
// (-DUSE_EMULATION: the emulated sensors, I2C/SPI targets and UART2).  All three report the
// same GATEWARE_VERSION; FPGA_FEATURES tells them apart.  The SPI command set is in
// ice40/PROTOCOL.md.
// ============================================================================
`include "sys_config.vh"   // SYS_CLK_MHZ — single source (tools/gen_protocol.py)
`include "image_config.vh" // which of the three images this build is (HAS_DAC_LOOP / HAS_EMULATION)
module top (
    input  wire        clk48,

    // SPI link from the STM32
    input  wire        sck,
    input  wire        mosi,
    output wire        miso,
    input  wire        csn,
    output wire        busy,
    input  wire        bus_own,
    input  wire        mcu_strobe,   // v70: the spare MCU-FPGA line (STM32 PF15, /ICE_STM32_OTHER2), pin 48

    // serial ADC (MCP33131-10)
    output wire        adc_cnvst,
    output wire        adc_sclk,
    output wire        adc_sdi,
    input  wire        adc_sdo,

    // serial DAC (DAC8551)
    output wire        dac_sync,
    output wire        dac_sclk,
    output wire        dac_din,

    // shared quad-SPI bus to the APS6404L PSRAM
    inout  wire        psram_sclk,
    inout  wire        psram_cs,
    inout  wire        psram_io0,
    inout  wire        psram_io1,
    inout  wire        psram_io2,
    inout  wire        psram_io3,

    // logic-analyzer bank (14 channels)
    inout  wire [13:0] la,

    // status LEDs — iCE40 dedicated RGB-driver pads (SB_RGBA_DRV), host-driven
    // via the SET_LED command (green = "a target eFuse is ON").
    output wire        led_g,   // pad 39 (green)
    output wire        led_b,   // pad 40 (yellow)
    output wire        led_r    // pad 41 (red)
);
    // ---- clocking (single 24 MHz logic domain) ------------------------------
    // clk48 (the external oscillator, on the global clock pad) derives `clk` (÷2)
    // and clocks the POR counter, the DAC engine, the loop and the PSRAM serializers.
    // clk lags clk48 by clkdiv + the global buffer; clocks.py leaves the two unrelated,
    // so no crossing is timed (MAX_X48_NS in the Makefile watches clk -> clk48).
    reg clkdiv = 1'b0;
    always @(posedge clk48) clkdiv <= ~clkdiv;
    wire clk;
    SB_GB clk_gb (.USER_SIGNAL_TO_GLOBAL_BUFFER(clkdiv), .GLOBAL_BUFFER_OUTPUT(clk));

    // ---- reset (async-assert at power-up, sync-deassert per domain) ----------
    reg [5:0] por_cnt = 6'd0;
    reg       por_n   = 1'b0;      // 0 = in power-on reset, 1 = released
    always @(posedge clk48) begin
        if (por_cnt != 6'h3F) por_cnt <= por_cnt + 6'd1;
        else                  por_n   <= 1'b1;
    end
    reg [1:0] rst_q = 2'b11;
    always @(posedge clk) rst_q <= {rst_q[0], ~por_n};
    wire rst = rst_q[1];           // 24 MHz reset (whole design)
    reg [1:0] rst48_q = 2'b11;
    always @(posedge clk48) rst48_q <= {rst48_q[0], ~por_n};
    wire rst48 = rst48_q[1];       // 48 MHz reset (the clk48 DAC sequencer)

    // ---- waveform BRAM read port (dac8551_engine reads the shared wave_buf
    //      that lives in engine_block; cmd_dispatch writes it) ----
    wire [11:0] wave_raddr;
    wire [7:0]  wave_rdata;

    // ---- DAC engine (serial DAC8551) — on clk48 (48 MHz) for 2x the update rate
    //      => smoother output.  Control comes from engine_block on `clk`; the arm/
    //      stop pulses and the (arm-time-stable) period/divider cross a small
    //      control-plane CDC into clk48, and `running` crosses back with a 2-FF.
    //      The waveform BRAM read port is on clk48 too (wave_rclk=clk48), so
    //      wave_raddr/wave_rdata stay in-domain — no data CDC.  (See
    //      docs/ice40-48mhz-migration.md; the DAC never touches the capture path,
    //      so this does NOT re-open the collapsed 24/48 capture CDC.) ----
    wire        dac_start, dac_stop_pulse;   // clk (24 MHz) pulses from engine_block
    wire [12:0] dac_period;
    wire [15:0] dac_divider;
    wire        dac_running_48;              // engine's running, native clk48
    wire        dac_running;                 // synchronized to clk for STATUS

    // ---- capture-tied DAC auto-stop (OP_SET_DAC_STOP_AFTER 0x14, v2 >= v21) ----
    // Firmware writes a threshold in 24 MHz clk cycles before arming a capture; the counter in
    // the capture FSM (below) trips `dac_autostop` when it reaches the threshold, cutting a
    // concurrently-running DAC at a sample-precise point WITHIN the capture window.  The trip is
    // OR'd into the clk48 STOP (below) to mute the DAC8551, and latched to gate the deep-replay
    // reader off (dac_psram_run) until the next DAC arm.  A threshold of 0 disarms.
    wire        stop_after_stb;               // SET_DAC_STOP_AFTER: load the countdown
    wire [31:0] stop_after_cfg;               // ...with this threshold (clk cycles)
    wire        dac_autostop;                 // 1-cycle trip pulse (driven in the capture FSM)
    reg         dac_autostop_lat = 1'b0;      // holds the reader gated off after a trip

    // ---- co-trigger: fire the deferred DAC start on the capture arm (OP_DAC_ARM_ON_CAPTURE
    // 0x19, v2 >= v27) ----  `dac_cotrig` (a 1-cycle strobe from cmd_dispatch) sets `dac_pend`;
    // while pending, a DAC start opcode's ENGINE-start pulse is HELD and instead fires on the next
    // capture `arm`, so the DAC's sample 0 and the capture's t0 land on the SAME clk cycle.  The
    // RAW dac_start still runs the reader-prefill/lat-clear at stage time (dac_autostop_lat below),
    // so the deep FIFO is primed and the first PSRAM sample pops at t0 with no fill latency.
    // dac_pend / dac_start_eff are driven after `arm` is declared (capture FSM section).
    wire        dac_cotrig;                    // 1-cycle co-trigger arm (from engine_block)
    reg         dac_pend = 1'b0;               // a DAC start is staged, waiting for the capture arm
    wire        dac_start_eff;                 // effective engine start: immediate, or at arm if pending

    // clk -> clk48 control CDC through cdc_pulse_payload (v34): START carries period/divider with
    // it — the clk48 copies are written one clk48 cycle BEFORE the engine's start pulse, so the
    // engine loads THIS start's values.  (Until v33 the copy and the start were the same edge and
    // every start's first waveform pass ran at the PREVIOUS period.)  STOP rides an identical
    // instance with no payload, so start and stop keep the same latency and relative order.
    // v49: the frame control byte (OP_DAC_CTRL, the DAC8554 channel) rides along, so it changes
    // only at a start and is constant while the engine streams.
    wire [7:0]  dac_ctrl;                    // stream control byte (cmd_dispatch, clk)
    wire        dac_sclk24;                  // v68: SCLK mode (cmd_dispatch, clk), rides the start
    // v69: MODULE LINES LOW (OP_DAC_CTRL flags bits 4 and 5, read back in TRIGGER_STATUS bit2): with
    // the analog module's power off, every line this FPGA drives into it is held low, because a
    // high one would feed the module through its input clamps.  The ADC side is in adc_mcp33131.
    // Here: the DAC engine is held in reset, which puts SCLK and DIN low and drops any stream or
    // pending frame.  Its SYNC resets high, so SYNC alone is gated, between the engine's flop and
    // its pad register (dac_pads).  SYNC drops one clk48 before the reset and, on release, rises
    // with SCLK still low: no clock edge can follow.  A level, so a 2-flop sync is enough.
    wire        lines_low;                   // cmd_dispatch, clk
    reg  [1:0]  lines_low_s = 2'b00;
    always @(posedge clk48) lines_low_s <= {lines_low_s[0], lines_low};
    wire        lines_low_48 = lines_low_s[1];
    reg         dac_rst48 = 1'b1;
    always @(posedge clk48) dac_rst48 <= rst48 | lines_low_48;
    wire        dac_wr_stb;                  // OP_DAC_CTRL: one static frame...
    wire [23:0] dac_wr_cfg;                  // ...{ctrl, code_hi, code_lo}
    wire [37:0] dac_ctl_48;
    wire        dac_sclk24_48  = dac_ctl_48[37];
    wire [7:0]  dac_fctl_48    = dac_ctl_48[36:29];
    wire [12:0] dac_period_48  = dac_ctl_48[28:16];
    wire [15:0] dac_divider_48 = dac_ctl_48[15:0];
    wire        dac_start_48, dac_stop_48;
    cdc_pulse_payload #(.W(38), .INIT({1'b0, 8'd0, 13'd0, 16'd2})) dac_start_cdc (
        .src_clk(clk), .src_pulse(dac_start_eff), .src_data({dac_sclk24, dac_ctrl, dac_period, dac_divider}),
        .dst_clk(clk48), .dst_pulse(dac_start_48), .dst_data(dac_ctl_48));
    // The static frame: its clk48 copy is the engine's holding register until the next request.
    wire        dac_wr_48;
    wire [23:0] dac_wr_frame_48;
    cdc_pulse_payload #(.W(24)) dac_wr_cdc (
        .src_clk(clk), .src_pulse(dac_wr_stb), .src_data(dac_wr_cfg),
        .dst_clk(clk48), .dst_pulse(dac_wr_48), .dst_data(dac_wr_frame_48));
    cdc_pulse_payload #(.W(1)) dac_stop_cdc (
        .src_clk(clk), .src_pulse(dac_stop_pulse | dac_autostop), .src_data(1'b0),
        .dst_clk(clk48), .dst_pulse(dac_stop_48), .dst_data());

    // ---- DEEP replay control plane (OP_START_DAC_PSRAM 0x13) ----
    // dac_psram_mode/base/len are clk-domain (straight from cmd_dispatch), and the
    // dac_psram_reader's QPI FSM runs on clk (24 MHz) — deliberately NOT clk48: the
    // 24-bit-address logic will not close 48 MHz on the congested up5k (the ~39 MHz
    // clk48 ceiling), but clk has margin.  So the reader takes its control directly
    // in the clk domain; only the DAC engine's psram_mode crosses into clk48 (a 2-FF
    // sync of the mode LEVEL — goes low on STOP_DAC too).  The reader's prefetch FIFO
    // is itself dual-clock (write clk / read clk48), so the engine pops in-domain.
    wire        dac_psram_mode;
    wire [23:0] dac_psram_base;
    wire [23:0] dac_psram_len;                       // in samples
    wire [23:0] psram_len_bytes = {dac_psram_len[22:0], 1'b0};   // samples*2 (<= 8 MB)
    // Gate the deep-replay reader/engine off once the capture-tied auto-stop has tripped, until
    // the next DAC arm re-enables it (dac_autostop_lat) — mirrors OP_STOP_DAC clearing the mode.
    wire        dac_psram_run = dac_psram_mode & ~dac_autostop_lat;
    reg  [1:0]  psram_run_s = 2'b0;
    always @(posedge clk48) psram_run_s <= {psram_run_s[0], dac_psram_run};
    wire        psram_run_48 = psram_run_s[1];       // engine psram_mode (clk48)

    // ---- closed-loop DAC control engine (OP_START_DAC_LOOP 0x15, >=v23) ----
    // The loop runs on clk48 (DAC + BRAM-read domain); its params are clk48 registers written
    // through cdc_pulse_payload from engine_block's strobes (v38, below).  It reuses the LOAD_WAVE BRAM as a curve LUT (read via wave_raddr, muxed at
    // dac_i) and feeds the computed `v` to the DAC through the strm port.  No PSRAM — so an
    // LA capture runs alongside it untouched.  Inert (mux hands the DAC back) when arm=0.
    // Closed-loop and deep-DAC-PSRAM-replay are MUTUALLY-EXCLUSIVE DAC advanced modes of
    // near-identical size; keeping both overflows the up5k (~93% LC).  The DEFAULT build
    // ships the closed loop; a `USE_DEEP_REPLAY` build swaps it for the PSRAM read master.
    // Both stay in the codebase — a given bitstream just carries one (they never run at the
    // same instant).  ADC+LA capture, shallow DAC generate, etc. are in EVERY build.
    //
    // Forward declarations: the closed-loop block below references the live ADC sample
    // (adc_sample/adc_sample_stb, from the ADC engine) and the DAC strm-pop handshake
    // (dac_strm_pop, from the dac8551 engine), both instantiated further down.  iverilog
    // cannot bind a net used before its declaration, so declare them here.
    wire [15:0] adc_sample;
    wire        adc_sample_stb;
    wire        dac_strm_pop;                // dac8551's strm pop, routed to loop or reader
    wire        dac_loop_mode;
    // Loop parameter strobes + payloads from cmd_dispatch (clk domain; see its port list).
    wire        loop_arm_stb, loop_src_stb, loop_inmap_stb, adc_decim_stb;
    wire [63:0] loop_arm_cfg;
    wire [33:0] loop_src_cfg;
    wire [44:0] loop_inmap_cfg;
    wire        dac_loop_mode48;
    wire [11:0] loop_raddr;
    wire [7:0]  loop_strm_data;
    wire        loop_strm_valid;
    wire [15:0] loop_v;                                  // current DAC output, for telemetry
    wire [15:0] loop_in;                                 // input the last tick used (v29)
    wire        loop_tripped;                            // latched over-range trip (v30)
    wire        loop_tlm_stb;                            // clk48: loop_v/in/tripped just changed
    // Loop telemetry in the clk domain (v39): DAC_PROBE, DAC_LOOP_IN_PROBE and STATUS bit 6.
    // Until v38 loop_v/loop_in were copied by a plain clk flop off clk48 registers every cycle
    // and loop_tripped went straight into the STATUS reply: untimed crossings that could read a
    // value mid-change.  dac_loop now publishes one coherent snapshot and holds it >= 12 clk48,
    // so cdc_pulse_payload carries it across whole (same rule as every other crossing).
    wire [32:0] loop_tlm_clk;                            // {tripped, in, v}
`ifdef HAS_DAC_LOOP
    // ---- loop parameters: clk -> clk48 through cdc_pulse_payload (v38) ----
    // Until v37 the loop read k/vmin/vmax/tick/src/fixed/step/in_* as clk registers straight
    // from clk48 logic.  clocks.py declares clk and clk48 unrelated, so those paths were never
    // timed (vmax -> the S_CLAMP cone measured 20.9 ns against a 20.8 ns clk48 period), and a
    // write while armed (DAC_LOOP_SRC stepping a running loop, INMAP, a repeated START_DAC_LOOP)
    // could be sampled half-updated.  Now each opcode's payload is latched into these clk48
    // registers on one clk48 edge, as a whole, and every read in dac_loop is in-domain.
    // INIT = the power-on values cmd_dispatch used to reset them to.
    wire [63:0] arm48;    // {tick_div, vmax, vmin, k_q15}
    wire [33:0] src48;    // {step, fixed, src}
    wire [44:0] inmap48;  // {trip_en, map_en, in_trip, in_gain, in_zero}
    wire        loop_arm_p48;
    cdc_pulse_payload #(.W(64), .INIT({16'd64, 16'hFFFF, 16'd0, 16'd0})) loop_arm_cdc (
        .src_clk(clk), .src_pulse(loop_arm_stb), .src_data(loop_arm_cfg),
        .dst_clk(clk48), .dst_pulse(loop_arm_p48), .dst_data(arm48));
    cdc_pulse_payload #(.W(34)) loop_src_cdc (
        .src_clk(clk), .src_pulse(loop_src_stb), .src_data(loop_src_cfg),
        .dst_clk(clk48), .dst_pulse(), .dst_data(src48));
    cdc_pulse_payload #(.W(45)) loop_inmap_cdc (
        .src_clk(clk), .src_pulse(loop_inmap_stb), .src_data(loop_inmap_cfg),
        .dst_clk(clk48), .dst_pulse(), .dst_data(inmap48));
    // The loop's ARM is raised by the arm opcode's crossed pulse, which cdc_pulse_payload
    // issues one clk48 AFTER it writes arm48 (the pulse that latches a value is never the one
    // that consumes it).  So the loop's disarmed state (v <= vmin, tick_cnt <= tick_div) is
    // loaded from THIS arm's params on its last cycle.  The mode LEVEL (2-FF synced) only
    // clears it: STOP_DAC or any other DAC start drops the loop.  Everything that follows the
    // loop's mode (the DAC's strm source, the curve BRAM address, the engine's stream mode)
    // switches on this one flop.
    reg  [1:0]  loop_mode_s = 2'b0;
    always @(posedge clk48) loop_mode_s <= {loop_mode_s[0], dac_loop_mode};
    reg         loop_armed48 = 1'b0;
    always @(posedge clk48) begin
        if (rst48 || !loop_mode_s[1]) loop_armed48 <= 1'b0;
        else if (loop_arm_p48)        loop_armed48 <= 1'b1;
    end
    assign      dac_loop_mode48 = loop_armed48;
    // live ADC sample synced into clk48 with its strobe (never a torn 16-bit read).  The loop
    // reads adc48 on its own tick, so the crossed pulse itself is unused (and pruned).
    wire [15:0] adc48;
    cdc_pulse_payload #(.W(16)) adc_cdc (
        .src_clk(clk), .src_pulse(adc_sample_stb), .src_data(adc_sample),
        .dst_clk(clk48), .dst_pulse(), .dst_data(adc48));
    dac_loop #(.ADDR_W(12), .SHIFT(5)) loop_i (
        .clk48(clk48), .rst48(rst48), .arm(dac_loop_mode48),
        .adc_sample(adc48),
        .k_q15(arm48[15:0]), .vmin(arm48[31:16]), .vmax(arm48[47:32]), .tick_div(arm48[63:48]),
        .src_sel(src48[1:0]), .in_fixed(src48[17:2]), .sweep_step(src48[33:18]),
        .in_zero(inmap48[15:0]), .in_gain(inmap48[31:16]),
        .in_trip(inmap48[42:32]),
        .map_en(inmap48[43]), .trip_en(inmap48[44]),
        .lut_raddr(loop_raddr), .lut_rdata(wave_rdata),
        .strm_data(loop_strm_data), .strm_valid(loop_strm_valid),
        .strm_pop(dac_loop_mode48 & dac_strm_pop),
        .v_out(loop_v), .in_used(loop_in),
        .tripped(loop_tripped), .tlm_stb(loop_tlm_stb)
    );
    cdc_pulse_payload #(.W(33)) loop_tlm_cdc (
        .src_clk(clk48), .src_pulse(loop_tlm_stb), .src_data({loop_tripped, loop_in, loop_v}),
        .dst_clk(clk), .dst_pulse(), .dst_data(loop_tlm_clk));
`else
    assign dac_loop_mode48 = 1'b0;      // deep and emulation builds: no control loop
    assign loop_tripped = 1'b0;
    assign loop_tlm_stb = 1'b0; assign loop_tlm_clk = 33'd0;
    assign loop_raddr = 12'd0; assign loop_strm_data = 8'd0;
    assign loop_strm_valid = 1'b0; assign loop_v = 16'd0; assign loop_in = 16'd0;
`endif

    // 2-FF sync of the STM32's bus_own (the only true async input): the writer, the deep-replay
    // reader and the deep image's arbiter all act on this copy; the pads tristate on the raw pin.
    reg  [1:0]  bus_own_sync = 2'b00;
    always @(posedge clk) bus_own_sync <= {bus_own_sync[0], bus_own};
    wire        bus_own_synced = bus_own_sync[1];

    // reader (FSM @clk, FIFO read @clk48) <-> DAC engine + PSRAM pads (muxed below).
    wire [3:0]  rd_io_o, rd_io_i;
    wire        rd_io_oe, rd_cs, rd_sclk, rd_active;
    wire [7:0]  rd_strm_data;
    wire        rd_strm_valid, rd_strm_pop;

    // ---- shared-PSRAM bus arbiter handshakes (clk domain) ----
    // The DAC read master and the capture write master now TIME-MULTIPLEX the single
    // quad bus at burst granularity so deep DAC replay and ADC/LA capture can run at
    // the same time in disjoint PSRAM regions (docs/psram-concurrent-arbiter).  When
    // only one is active the arbiter grants it every burst, so single-use is unchanged.
    wire        rd_req, rd_busy, rd_gnt;
    wire        wr_req, wr_busy, wr_gnt;

    // The DAC engine's BRAM read + strm source are MUXED between deep-replay and the
    // closed-loop engine below (dac_loop): in closed-loop mode the loop drives the
    // sample_buf read (as a curve LUT) and feeds `v` in via the strm port.
    wire [11:0] dac_wave_addr;               // dac8551's own BRAM read addr (replay path)
    wire        dac_sync_e, dac_sclk_a, dac_sclk_b, dac_din_a, dac_din_b;   // engine -> dac_pads
    dac8551_engine dac_i (
        .clk(clk48), .rst(dac_rst48), .start(dac_start_48), .stop(dac_stop_48),
        .period_samples(dac_period_48), .divider(dac_divider_48),
        .ctrl(dac_fctl_48), .sclk24(dac_sclk24_48), .wr_req(dac_wr_48), .wr_frame(dac_wr_frame_48),
        .wave_addr(dac_wave_addr), .wave_data(wave_rdata),
        .psram_mode(psram_run_48 | dac_loop_mode48),
        .strm_data(dac_loop_mode48 ? loop_strm_data : rd_strm_data),
        .strm_valid(dac_loop_mode48 ? loop_strm_valid : rd_strm_valid),
        .strm_pop(dac_strm_pop),
        .dac_sync(dac_sync_e), .sclk_a(dac_sclk_a), .sclk_b(dac_sclk_b),
        .din_a(dac_din_a), .din_b(dac_din_b),
        .running(dac_running_48)
    );
    // v66: SCLK / DIN through DDR pads (19.2 MHz SCLK, 2 halves high / 3 low), SYNC through its
    // pad's register, all one clk48 after the engine (dac_pads.v, dac8551_engine SERIAL TIMING).
    dac_pads dac_pads_i (
        .clk48(clk48), .sync(dac_sync_e & ~lines_low_48), .sclk_a(dac_sclk_a), .sclk_b(dac_sclk_b),
        .din_a(dac_din_a), .din_b(dac_din_b),
        .dac_sync(dac_sync), .dac_sclk(dac_sclk), .dac_din(dac_din));
    // curve/BRAM read addr: loop when armed, else the DAC replay sequencer.
    assign wave_raddr   = dac_loop_mode48 ? loop_raddr : dac_wave_addr;
    // the deep-replay reader is popped only when the loop is NOT driving the DAC.
    assign rd_strm_pop  = ~dac_loop_mode48 & dac_strm_pop;

    // Deep-replay PSRAM read master: FSM/pads on clk, FIFO read on clk48 for the DAC.
    // FIFO kept small (32 B): the gray read-pointer's width sits on the clk48 critical
    // path (rgray -> strm_valid -> DAC strm_pop), and 32 B still dwarfs any reader gap
    // vs the DAC's <=1.81 MB/s drain (recordings replay at <=0.4 MS/s in practice).
`ifdef USE_DEEP_REPLAY
    dac_psram_reader #(.CHUNK_BYTES(9'd8), .WAIT_CYCLES(4'd6), .FIFO_AW(5), .PAD_PIPE(1)) rdr_i (
        .clk(clk), .rst(rst), .clk48(clk48), .rst48(rst48),   // v46: NOT reset by bus_own
        // v52: run drops on the cycle of every DAC start (the RAW one, so a co-trigger still
        // prefills at stage time).  The reader loads base/length and flushes its FIFO only while
        // not running, so a START_DAC_PSRAM over a running replay used to keep streaming the old
        // waveform from where it was.  The low run_i lasts 2 clk (run & run_d), which the clk48
        // side's 2-flop sync sees, so this is a STOP_DAC + START_DAC_PSRAM in one command.
        .run(dac_psram_run & ~dac_start), .base_addr(dac_psram_base), .len_bytes(psram_len_bytes),
        .bus_own(bus_own_synced),
        .data(rd_strm_data), .data_valid(rd_strm_valid), .data_pop(rd_strm_pop),
        .bus_gnt(rd_gnt), .bus_req(rd_req), .bus_busy(rd_busy),
        .io_o(rd_io_o), .io_oe(rd_io_oe), .io_i(rd_io_i),
        .cs(rd_cs), .sclk(rd_sclk), .active(rd_active)
    );
`else
    // loop build: no deep-replay reader — the closed loop drives the DAC. Tie reader nets.
    assign rd_strm_data = 8'd0; assign rd_strm_valid = 1'b0;
    assign rd_req = 1'b0; assign rd_busy = 1'b0; assign rd_active = 1'b0;
    assign rd_io_o = 4'h0; assign rd_io_oe = 1'b0; assign rd_cs = 1'b1; assign rd_sclk = 1'b0;
`endif
    // running: clk48 -> clk 2-FF sync (STATUS/dac_running reads on `clk`).
    reg [1:0] dac_run_sync = 2'b0;
    always @(posedge clk) dac_run_sync <= {dac_run_sync[0], dac_running_48};
    assign dac_running = dac_run_sync[1];

    // ========================================================================
    // Unified capture datapath — one 24 MHz `clk` domain.
    // ========================================================================

    // ---- control/config from engine_block (24 MHz) ----
    wire        cap_start;        // ADC arm pulse   (OP_START_CAPTURE 0x20, OR the unified OP_CAPTURE 0x31)
    wire        la_cap_start;     // LA  arm pulse   (OP_LA_CAPTURE   0x69, OR the unified OP_CAPTURE 0x31)
    wire        cap_test_ramp;    // 1 = inject a known ramp instead of the real ADC (cap-selftest)
    wire        psram_cs_force;   // 1 -> force PSRAM /CS low (boot /CE-net self-test)
    wire [23:0] cap_count;        // ADC sample count (0 => ADC not part of this capture); 24-bit for deep capture (up to 2,097,152, multi-MB PSRAM region)
    wire [15:0] cap_divider;      // ADC sample period in clk cycles
    wire        adc_rate_stb;     // ADC_RATE (v79): a new cap_divider without a capture
    wire [23:0] adc_cap_base;     // runtime ADC region base (SET_CAPTURE_BASES 0x32; default 4 MB). LA base is const 0.
    wire [23:0] la_cap_count;     // LA sample count  (24-bit: deep LA up to full 8 MB; 0 => LA not in this capture)
    wire [15:0] la_cap_divider;   // LA sample period in clk cycles
    wire [13:0] la_sample;        // live 14-channel LA readback
    wire [13:0] la_levels;        // la_sample through a 2-flop synchroniser (GPIO_GET + trigger)
    wire [3:0]  trig_ch;          // capture trigger config (OP_SET_TRIGGER 0x33, v35) — see below
    wire        trig_en, trig_edge, trig_pol, trig_pre;

    // The unified OP_CAPTURE (0x31) pulses cap_start AND la_cap_start on the SAME
    // cycle, so the two captures share t0.  OP_START_CAPTURE (0x20) pulses only
    // cap_start (ADC-only); OP_LA_CAPTURE (0x69) pulses only la_cap_start (LA-only).
    wire        arm = cap_start | la_cap_start;
    // A producer is "in this run" only if it was armed AND its count is non-zero (see the drain
    // controller below).  Named here because the trigger needs the same terms.
    // v52: the two != 0 tests come from flops.  OP_CAPTURE is the only arm (v40), and cmd_dispatch
    // holds both counts in its argument buffer from the payload's 9th byte on, a whole SPI byte
    // (>= 100 clk) before the 10th raises the arm, so the registered tests are exact on the arm
    // cycle and the 24-bit decodes stay off the arm's paths (it also gates the ADC restart).
    reg         adc_cnt_nz = 1'b0, la_cnt_nz = 1'b0;
    always @(posedge clk) begin
        adc_cnt_nz <= (cap_count    != 24'd0);
        la_cnt_nz  <= (la_cap_count != 24'd0);
    end
    wire        arm_adc = cap_start    & adc_cnt_nz;
    wire        arm_la  = la_cap_start & la_cnt_nz;

    // ---- capture trigger: gated start (OP_SET_TRIGGER 0x33 / OP_TRIGGER_STATUS 0x34, v2 >= v35) ----
    // With a trigger set, an arm still LOADS the producers (their counts are only valid on the arm
    // strobe) and starts the writer, but `trig_wait` holds both producers until the condition holds
    // on the synchronised LA levels.  That cycle is t0: the DAC co-trigger fires on it and
    // SET_DAC_STOP_AFTER counts from it.  trig_wait drops on the clk after t0, so the producers run
    // one clk after t0 exactly as they run one clk after an untriggered arm — every sample,
    // period, co-trigger and stop-after relationship is the same, measured from t0.
    //   * An arm with no producer in it (count 0) never waits, so re-arming with count 0 still
    //     aborts a waiting capture.  With a trigger set, t0 is ONLY the trigger cycle — never an
    //     arm — so such an abort does not fire a staged co-trigger (STOP_DAC cancels it), and the
    //     arm's count decode stays off the co-trigger path (it cost the loop image ~3 MHz of clk).
    //   * Edges are seen only after the arm: the previous level is a free-running flop, and the
    //     arm cycle itself is never a waiting cycle.  A level mode fires on the first waiting
    //     cycle if the pin already sits at that level.
    //   * trig_en = 0 keeps trig_wait at 0 and t0 = arm: the <= v34 behaviour.
    //   * There is NO LA pre-trigger: a triggered capture starts at the trigger, so the window is
    //     entirely post-trigger.  A drop-oldest LA ring was built and measured (see the v35 note at
    //     the version log below) and cost the deep image its clk48 margin, so it was dropped.
    wire        arm_trig  = arm & trig_en & (arm_adc | arm_la);
    reg         trig_wait = 1'b0;             // armed, condition not seen yet (holds the producers)
    reg         trig_fired = 1'b0;            // a triggered capture fired since the last arm
    reg         trig_prev = 1'b0;             // the selected level one clk ago (edge modes)
    wire [15:0] trig_lv16 = {2'b00, la_levels};     // channels 14..15 read as 0
    wire        trig_lvl  = trig_lv16[trig_ch];
    always @(posedge clk) trig_prev <= trig_lvl;
    wire        trig_fire = trig_wait & (trig_lvl == trig_pol) & (~trig_edge | (trig_prev != trig_pol));
    always @(posedge clk) begin
        if (rst)            begin trig_wait <= 1'b0;     trig_fired <= 1'b0; end
        else if (arm)       begin trig_wait <= arm_trig; trig_fired <= 1'b0; end
        else if (trig_fire) begin trig_wait <= 1'b0;     trig_fired <= 1'b1; end
    end
    wire        t0 = (arm & ~trig_en) | trig_fire;

    // ---- co-trigger latch (see the dac_cotrig/dac_pend declarations above) ----
    // While a co-trigger is pending, the DAC start opcode's engine pulse is masked and re-issued on
    // the capture's t0 (the arm, or the trigger cycle); a plain (non-co-trigger) start passes
    // straight through (dac_pend stays 0).
    assign dac_start_eff = (dac_start & ~dac_pend) | (t0 & dac_pend);
    always @(posedge clk) begin
        if (rst)                 dac_pend <= 1'b0;
        else if (dac_cotrig)     dac_pend <= 1'b1;   // OP_DAC_ARM_ON_CAPTURE staged a co-trigger
        else if (dac_stop_pulse) dac_pend <= 1'b0;   // STOP_DAC cancels a staged-but-uncaptured start
        else if (t0)             dac_pend <= 1'b0;   // consumed by this capture's t0
    end

    // ---- deep-image arbiter reset gating (runtime image-swap fix, v26) ----
    // During a RUNTIME image swap the STM's post-reconfig psram_init YANKS the bus and RESETS the
    // PSRAM (0x66/0x99->QPI) while the just-booted masters are live; a live arbiter could desync
    // (it stopped granting the writer -> captures wrote nothing: "sentinel survived").  The
    // arbiter is held in reset while the STM owns the bus.  That is safe mid-replay: both masters
    // honour bus_own themselves (no new burst; a cut burst closes at the next cell), and a grant
    // is masked by the other master's busy, so a fresh arbiter can never overlap two bursts.
    // v26..v45 also held the replay READER in reset here.  That was wrong whenever the STM32 took
    // the bus DURING a replay (a capture read-back): the reader flushed its FIFO and restarted at
    // the waveform's base while the DAC engine kept running, and a flush between the engine's two
    // byte pops byte-swapped every later sample until the next arm (CORR-1).  The reader now
    // pauses and resumes on bus_own instead (dac_psram_reader.v, "BUS_OWN"; tb_top_deep).
`ifdef USE_DEEP_REPLAY
    wire        deep_rst   = rst   | bus_own_synced;
`endif

    // ---- ADC engine (serial MCP33131, 24 MHz clk, free-running) ----
    // (adc_sample / adc_sample_stb forward-declared above for the closed-loop block)
    // (v63: the SDO pad's SB_IO, with its pull-up, is inside adc_mcp33131: a DDR input register
    //  samples SDO on the falling clk edge.)
    wire [15:0] adc_sample_sel;   // real ADC, or the self-test ramp
    wire adc_sample_stb_raw;
    // v52: restart the free-running engine on the t0 of a capture that includes the ADC, so its
    // sample i is converted at t0 + (i+1)*divider like the LA producer's (see adc_mcp33131).  An
    // LA-only capture leaves it running (the loop image's live ADC input).  arm_adc covers an
    // untriggered t0 (the arm cycle, before run_adc is written); run_adc a triggered one.
    // (run_adc, written on the arm edge, holds the previous capture's value during the arm,
    // hence the mux; adc_cnt_nz is the registered count test, see arm_adc.)
    reg  run_adc;
    // v79: ADC_RATE restarts it too, so the new period starts at once, not after the old one.
    wire adc_restart = adc_rate_stb | (t0 & (arm ? adc_cnt_nz : run_adc));
    adc_mcp33131 adc_i (
        .clk(clk), .rst(rst), .en(1'b1), .divider(cap_divider), .restart(adc_restart),
        .quiet(lines_low), .quiet_run(cap_test_ramp),   // v69
        .adc_cnvst(adc_cnvst), .adc_sclk(adc_sclk),
        .adc_sdi(adc_sdi), .adc_sdo(adc_sdo),
        .sample(adc_sample), .sample_stb(adc_sample_stb_raw)
    );
    // Self-test ramp (+0x0101/sample) so the whole capture->writer->PSRAM->readback
    // path is verifiable end-to-end (CAPTURE_TEST / cap-selftest).  Both bytes of a +0x0101
    // ramp are always equal, so it is one 8-bit counter shown twice (v45).  It steps once per
    // CAPTURED sample, on the sample's second byte write, so both byte writes see one value (the
    // firmware checks the step between samples, not an absolute start).
    reg  [7:0] adc_test_c;
    assign adc_sample_stb = adc_sample_stb_raw;
    // v79, ADC_DECIM: a capture stores one conversion and drops the next `skip`.  The control loop
    // and a capture share the one ADC, so a slow capture used to starve a running loop: now the
    // firmware keeps the conversions at the loop's rate and stores fewer of them.  The countdown
    // loads at the capture's t0 (adc_restart), so the first stored sample is conversion skip + 1,
    // i.e. at t0 + (skip + 1) * divider, where a capture at that longer period has it.  The flag is
    // registered: it settles long before the next conversion (>= 52 clk).
`ifdef HAS_DAC_LOOP
    wire [11:0] adc_skip;
    wire [3:0]  adc_skip_nc;
    hold_ram #(.INIT(16'h0000)) adc_skip_r (.clk(clk), .we(adc_decim_stb), .d({4'd0, loop_arm_cfg[59:48]}),
                                            .q({adc_skip_nc, adc_skip}));
    wire        adc_skip_nz;
    reg         adc_take = 1'b1;
    always @(posedge clk) adc_take <= ~adc_skip_nz;
    lc_counter #(.W(12), .UP(0)) adc_skip_i (
        .clk(clk), .rst(rst), .load(adc_restart | (adc_sample_stb & adc_take)), .val(adc_skip),
        .en(adc_sample_stb), .hold0(1'b0), .q(), .co(adc_skip_nz));
`else
    wire        adc_take = 1'b1;               // no loop in this image: nothing to keep fast
`endif
    assign adc_sample_sel = cap_test_ramp ? {adc_test_c, adc_test_c} : adc_sample;

    // ---- ADC producer: pack each ADC sample into 2 bytes (LE) -> ADC ring ----
    // Armed by cap_start; captures cap_count samples at the ADC engine's rate.  It
    // pushes into the ADC SPRAM ring (not straight to the writer), so the writer's
    // per-region arbitration drains it independently of the LA stream.
    reg        adc_run, adc_done_r, adc_ovf_r;
    // 24-bit countdown (deep ADC capture up to 2,097,152 samples) in a DSP block since v41: a
    // dsp_counter loaded at the arm and stepped on each sample's second byte, exactly where the
    // fabric counter was; the done test still reads it at 1.
    wire [31:0] adc_left_q;
    wire [23:0] adc_left = adc_left_q[23:0];
    reg [1:0]  adc_pst;
    reg        adc_wr_stb;
    reg  [7:0] adc_wr_data;
    wire       adc_ring_in_full;
    dsp_counter #(.UP(0)) adc_left_i (
        .clk(clk), .load(~rst & cap_start), .load_val({8'd0, cap_count}),
        .en(~rst & ~cap_start & adc_run & (adc_pst == 2'd2)),
        .q(adc_left_q), .flag());
    // v45: no 16-bit hold register.  The two byte writes read adc_sample_sel directly one and
    // two clk after the sample strobe: the ADC engine holds `sample` until its next conversion
    // (>= 52 clk at the minimum divider), and the test ramp only steps on the second write.
    always @(posedge clk) begin
        adc_wr_stb <= 1'b0;
        if (rst) adc_test_c <= 8'd0;
        else if (adc_run && adc_pst == 2'd2) adc_test_c <= adc_test_c + 8'd1;
        if (rst) begin
            adc_run<=1'b0; adc_done_r<=1'b0; adc_ovf_r<=1'b0; adc_pst<=2'd0;
        end else if (cap_start) begin
            adc_run<=adc_cnt_nz; adc_done_r<=~adc_cnt_nz; adc_ovf_r<=1'b0;
            adc_pst<=2'd0;                     // (adc_left loads in its dsp_counter)
        end else if (adc_run) begin
            if (adc_sample_stb && adc_take && adc_pst==2'd0 && !trig_wait) adc_pst<=2'd1;
            else if (adc_pst==2'd1) begin
                adc_wr_data<=adc_sample_sel[7:0];  adc_wr_stb<=1'b1; adc_pst<=2'd2;
                if (adc_ring_in_full) adc_ovf_r<=1'b1;
            end else if (adc_pst==2'd2) begin
                adc_wr_data<=adc_sample_sel[15:8]; adc_wr_stb<=1'b1; adc_pst<=2'd0;
                if (adc_ring_in_full) adc_ovf_r<=1'b1;
                // (adc_left steps down in its dsp_counter on this same edge)
                if (adc_left==24'd1) begin adc_run<=1'b0; adc_done_r<=1'b1; end
            end
        end
    end

    // ---- LA producer: la_psram_capture samples the 14-ch LA word into 2 bytes/
    //      sample -> LA ring.  Armed by la_cap_start.  (Its own ps_start/ps_stop
    //      writer-control outputs are unused — the writer is driven by the unified
    //      trigger + drain controller below.) ----
    //
    // v50: OP_CAPTURE's la_div = 0xFFFF selects the CHANGE capture instead (la_change_capture:
    // 48 MS/s, 3 bytes per edge, la_cnt in units of 256 ticks).  0xFFFF as a raw period (65537
    // clk, 366 S/s) was never sent.  Both producers feed the same 48-bit SPRAM ring.
    wire       la_chg_sel = (la_cap_divider == 16'hFFFF);
    reg        la_chg = 1'b0;                  // this run is a change capture (latched at the arm)
    always @(posedge clk)
        if (rst)               la_chg <= 1'b0;
        else if (la_cap_start) la_chg <= la_chg_sel;

    // One SB_MAC16 down-counter serves both LA producers (only one runs per capture): the raw
    // producer's samples left, or the change encoder's 256-tick units left.  It lives in
    // la_psram_capture; a change arm loads it with la_cap_count (ext_load) and the encoder steps
    // it where its own fabric counter used to (ext_en).
    wire       la_cnt_en_chg, la_cnt_one;

    wire       la_raw_stb, la_raw_busy, la_raw_done;
    wire [7:0] la_raw_data;
    la_psram_capture #(.N(14), .CNT_W(24), .SHARE(1)) la_ps_i (
        .clk(clk), .rst(rst | (la_cap_start & la_chg_sel)), .la_in(la_sample),
        .start(la_cap_start & ~la_chg_sel), .sample_count(la_cap_count), .divider(la_cap_divider),
        .hold(trig_wait),
        .ps_start(), .ps_stop(),
        .wr_data(la_raw_data), .wr_stb(la_raw_stb), .full(1'b0),   // drops show as la_ring_ovf
        .busy(la_raw_busy), .done(la_raw_done), .overflow(),
        .ext_load(~rst & la_cap_start & la_chg_sel), .ext_en(la_cnt_en_chg), .cnt_one(la_cnt_one)
    );
    // raw bytes -> 48-bit ring words; the tail is flushed once the producer is done
    wire [47:0] la_pk_wd;
    wire [2:0]  la_pk_len;
    wire        la_pk_stb, la_pk_partial;
    la_byte_pack la_pk_i (
        .clk(clk), .rst(rst | arm),
        .in_data(la_raw_data), .in_stb(la_raw_stb), .flush(la_raw_done),
        .wd(la_pk_wd), .wstb(la_pk_stb), .wlen(la_pk_len), .partial(la_pk_partial)
    );

    // 48 MS/s pairs (clk48 -> clk, phase-locked) and the change encoder
    wire [13:0] la48_a, la48_b;
    la48_sampler #(.N(14)) la48_i (
        .clk48(clk48), .clkdiv(clkdiv), .la_in(la_sample), .pa(la48_a), .pb(la48_b));
    wire [47:0] la_chg_wd;
    wire        la_chg_stb, la_chg_busy, la_chg_done, la_chg_ovf;
    wire        la_ring_in_rdy;
    // Any arm that is not a change capture (another LA mode, an ADC-only capture, the all-zero
    // abort) resets the encoder, and a change arm resets the raw producer: a producer left running
    // by an abort strobed into the next capture's ring (review B2).
    la_change_capture #(.N(14), .EXT_CNT(1)) la_chg_i (
        .clk(clk), .rst(rst | (la_cap_start & ~la_chg_sel)),
        .pa(la48_a), .pb(la48_b),
        .start(la_cap_start & la_chg_sel), .hold(trig_wait), .pretrig(trig_pre), .count(la_cap_count),
        .limit(adc_cap_base),                       // the firmware puts the LA region end here
        .wd(la_chg_wd), .wstb(la_chg_stb), .wrdy(la_ring_in_rdy),
        .busy(la_chg_busy), .done(la_chg_done), .overflow(la_chg_ovf),
        .cnt_en(la_cnt_en_chg), .cnt_one(la_cnt_one)
    );

    wire       la_busy     = la_raw_busy | la_chg_busy;
    // raw: done once the packer's tail is out too (the drain controller waits on la_done)
    wire       la_done     = la_chg ? la_chg_done : (la_raw_done & ~la_pk_partial);
    wire       la_overflow = la_chg & la_chg_ovf;   // not sticky into a later raw/ADC capture (review B1)
    wire       la_wr_stb   = la_raw_stb | la_chg_stb;              // producer output (benches count it)

    // ---- capture burst buffering ----
    // The LA stream (12 MS/s burst) keeps its deep 16-bit-packed SPRAM ring
    // (spram_ring16, AW=15): a byte-granular ring's read FSM would steal the single
    // SPRAM port so the 2nd of each sample's two writes collides + drops; packing each
    // sample into ONE 16-bit word makes it 1 write + 1 read per sample, which the
    // single port sustains.
    //
    // The ADC stream, by contrast, is SLOW (~0.8 MB/s) and now writes STRAIGHT into
    // psram_dual_writer's 32-byte ADC staging FIFO — no deep SPRAM ring.  The arbiter
    // is starvation-free, so the staging FIFO covers any bus-busy window (an LA/DAC
    // burst is < ~1.5 us CS-low; the ADC dribbles < 2 bytes into the 32-byte FIFO in
    // that time).  This drops a full spram_ring16 (~120 LC + an SB_SPRAM256KA block)
    // that only the LA burst actually needed — headroom for the 87%-full up5k.  If the
    // FIFO ever fills mid-capture the producer latches adc_ovf_r -> STATUS CAP_OVF, so
    // firmware still sees a truncated ADC capture as an overflow (not silent loss).
    wire [7:0] la_ring_out;
    wire       la_ring_out_stb;
    wire       la_ring_empty;
    wire       la_ring_ovf;
    wire       la_wr_full;             // LA staging-FIFO full (backpressure to LA ring)
    // adc_ring_in_full (declared up in the ADC producer section) is now driven by
    // psram_dual_writer.adc_full — the ADC producer's backpressure/overflow input.

    // v47: every arm (including the zero-count abort) empties the ring, as it does the writer's
    // staging FIFOs: LA words an aborted capture left in it used to drain into the start of the
    // next capture's region.
    // v50: spram_ring48 (3 SPRAM, 16K words = 96 KB) replaces spram_ring16 (2 SPRAM, 64 KB).
    spram_ring48 #(.AW(14)) la_ring_i (
        .clk(clk), .rst(rst | arm), .clr_ovf(arm),     // v46: per-capture overflow, like the other sources
        .hold_out(la_chg & trig_pre & trig_wait),   // pre-trigger window: nothing drains yet
        .in_word(la_chg ? la_chg_wd : la_pk_wd), .in_stb(la_chg ? la_chg_stb : la_pk_stb),
        .in_len(la_chg ? 3'd0 : la_pk_len), .in_rdy(la_ring_in_rdy),
        .out_data(la_ring_out), .out_stb(la_ring_out_stb), .out_full(la_wr_full),
        .empty(la_ring_empty), .overflow(la_ring_ovf)
    );

    // ---- dual-region PSRAM writer (48 MHz DDR drain) ----
    // FSM/FIFOs on clk (24 MHz); output serialized on clk48 (one nibble per clk48
    // cycle).  psram_io_o/cs are clk48 regs (driven to COMB pads below); the SCLK pad
    // is a DDR SB_IO whose D_OUT_1 = ps_sclk_d1 (see the pad section).
    wire       ps_idle, ps_bus_lost, ps_sclk_d1, ps_cs;
    wire [3:0] ps_io_o;
    wire       ps_io_oe;
    reg        dual_stop;
    wire [15:0] cap_crc;                        // CAPTURE_CRC_ADC / CAPTURE_CRC_LA
    wire        cap_crc_rd_la;
    // Two PSRAM masters (DAC read + ADC/LA write) + a burst arbiter.  (A single unified
    // "tri-master" was prototyped as USE_TRI_MASTER and shelved in v40: it came out 260-340
    // LUTs BIGGER than this pair.  See docs/tri-capture-unified-psram.md for where to find it.)
    psram_dual_writer #(
        .CHUNK_BYTES(9'd16)            // 48 Mnib/s: (2+6+32) nib = 0.83 us CS-low < tCEM; fits the 32 B staging FIFO
    ) ps_i (
        .clk(clk), .clk48(clk48), .rst(rst), .bus_own(bus_own_synced),
        // LA is ALWAYS packed at base 0 (flexible allocator), so keep it a compile-time
        // constant — only ADC's base is runtime.  Reclaims the LC the folded LA_BASE=0
        // arithmetic used to save (the runtime-both-bases variant cost +130 LC / 88% fill).
        .adc_base(adc_cap_base), .la_base(24'h000000),
        .start(arm), .stop(dual_stop),
        .bus_gnt(wr_gnt), .bus_req(wr_req), .bus_busy(wr_busy),
        .adc_data(adc_wr_data), .adc_stb(adc_wr_stb), .adc_full(adc_ring_in_full),
        .la_data (la_ring_out),  .la_stb (la_ring_out_stb),  .la_full (la_wr_full),
        .idle(ps_idle), .bus_lost(ps_bus_lost), .crc_rd_la(cap_crc_rd_la), .crc(cap_crc),
        .psram_io_o(ps_io_o), .psram_io_oe(ps_io_oe), .psram_cs(ps_cs),
        .psram_sclk_d1(ps_sclk_d1)
    );

    // ---- shared-bus arbiter (burst granularity) ----
    // Only needed when the deep-replay reader contends for the bus; in the DEFAULT (closed-
    // loop) build there is no reader, so the writer owns the bus every burst (wr_gnt=1).
`ifdef USE_DEEP_REPLAY
    psram_bus_arbiter arb_i (
        .clk(clk), .rst(deep_rst),
        .rd_req(rd_req), .rd_busy(rd_busy), .rd_gnt(rd_gnt),
        .wr_req(wr_req), .wr_busy(wr_busy), .wr_gnt(wr_gnt),
        .owner()   // pad mux uses rd_busy instead; owner unused at top
    );
`else
    assign wr_gnt = 1'b1;   // no reader to arbitrate against
    assign rd_gnt = 1'b0;
`endif

    // ---- unified capture / drain controller ----
    // On arm, latch which producers are in this run (run_adc/run_la), start the
    // writer, then hold `active` until BOTH armed producers have finished AND both
    // rings have drained to PSRAM (pipe quiet for a margin) — then stop the writer
    // and raise cap_done (STATUS CAP_DONE) so firmware can read both regions back.
    reg        cap_active, cap_done_r, run_la;   // (run_adc: declared at the ADC engine)
    reg [6:0]  quiet;
    // Writer "still has work" indicator.  Under the bus arbiter `ps_idle` (=in S_IDLE)
    // blips HIGH whenever the writer is merely WAITING FOR A GRANT with data pending,
    // so it is no longer a reliable "drained" signal — OR in the arbiter handshake
    // (wr_req = staging FIFO non-empty, wr_busy = mid-burst) which stays high across a
    // grant wait.  (`~ps_idle` kept too; as an OR term it can only add activity.)
    // (The ADC ring's ~empty term is gone with the ring; ADC bytes now sit in the
    //  writer's staging FIFO, covered by wr_req | wr_busy | ~ps_idle below.)
    wire       pipe_active = adc_wr_stb | la_wr_stb | la_pk_stb | la_pk_partial | ~la_ring_empty
                             | ~ps_idle | wr_req | wr_busy;
    wire       producers_done = (~run_adc | adc_done_r) & (~run_la | la_done);
    always @(posedge clk) begin
        dual_stop <= 1'b0;
        if (rst) begin
            cap_active<=1'b0; cap_done_r<=1'b0; run_adc<=1'b0; run_la<=1'b0; quiet<=7'd0;
        end else if (arm) begin
            cap_active<=1'b1; cap_done_r<=1'b0; quiet<=7'd0;
            // A producer is "in this run" only if it was armed AND its count is
            // non-zero.  The unified OP_CAPTURE pulses BOTH arms even when one
            // count is 0 (ADC-only or LA-only via one command); without the count
            // gate, run_la would wait on an LA producer that captures 0 samples and
            // never asserts done -> CAP_DONE would hang.
            run_adc<=arm_adc;
            run_la <=arm_la;
        end else if (cap_active) begin
            if (!producers_done)   quiet<=7'd0;
            else if (pipe_active)  quiet<=7'd0;
            else if (quiet==7'd100) begin
                dual_stop<=1'b1; cap_active<=1'b0; cap_done_r<=1'b1;
            end else quiet<=quiet+7'd1;
        end
    end

    // ---- capture-tied DAC auto-stop DOWN-counter (24 MHz clk) ----
    // v40: SET_DAC_STOP_AFTER loads it directly and the END of a capture clears it, so a threshold
    // applies to the next capture only.  Until v39 cmd_dispatch kept a persistent 32-bit copy that
    // this counter re-loaded at every arm, so a threshold set for one capture silently re-applied
    // to every later capture that never asked for one (only two firmware paths set it).  The
    // firmware sets it right before the arm, and nothing counts before the arm (cap_active = 0).
    // Counts DOWN while the capture is active and trips ONCE when it reaches 1.  A down-counter + compare-to
    // -1 avoids a separate threshold register and a wide magnitude comparator (LC-lean — the
    // up5k is ~86% full).  cnt==0 means disarmed (firmware writes 0 to disarm), so it never
    // trips; `cap_active` gates it, so a capture that ends before the count expires never trips
    // — the cut is bounded to the capture window.  (v35) While a triggered capture waits, the
    // counter holds, so it counts from the trigger cycle instead of the arm.
    // v41: the counter is an SB_MAC16 (dsp_counter) instead of 32 fabric LCs, and its borrow-out
    // is the free `!= 0` test.  The one-shot clear is a 1-bit `armed` flag (a DSP register has no
    // cheap synchronous clear): the capture's end disarms it, and a disarmed residue neither
    // counts nor trips.  Cycle-identical to the v40 fabric counter.
    wire [31:0] cap_stop_cnt;
    wire        stop_nz;                                        // cap_stop_cnt != 0
    reg         stop_armed = 1'b0;
    wire        cap_counting = cap_active & ~trig_wait;
    always @(posedge clk) begin
        if (rst)                 stop_armed <= 1'b0;
        else if (stop_after_stb) stop_armed <= 1'b1;            // a 0 threshold = never trips
        else if (dual_stop)      stop_armed <= 1'b0;            // capture over: one-shot
    end
    dsp_counter #(.UP(0)) stop_cnt_i (
        .clk(clk), .load(stop_after_stb), .load_val(stop_after_cfg),
        .en(~rst & ~stop_after_stb & stop_armed & ~dual_stop & cap_counting & stop_nz),
        .q(cap_stop_cnt), .flag(stop_nz));
    // 1-cycle trip the single cycle the active capture's counter is at 1 (then it decs to 0).
    assign dac_autostop = cap_counting & stop_armed & (cap_stop_cnt == 32'd1);

    // Latch that holds the deep-replay reader gated off from the trip until the next DAC arm.
    // NB: cleared by the RAW dac_start (not dac_start_eff) on purpose — under a co-trigger the
    // engine start is deferred to `arm`, but we want the reader re-enabled at STAGE time (the
    // START_DAC_PSRAM opcode) so its FIFO prefills before t0; the first sample then pops at t0.
    always @(posedge clk) begin
        if (rst)               dac_autostop_lat <= 1'b0;
        else if (dac_start)    dac_autostop_lat <= 1'b0;   // a new DAC arm re-enables replay
        else if (dac_autostop) dac_autostop_lat <= 1'b1;
    end

    // ---- STATUS aggregation ----
    wire cap_busy_w  = cap_active | ~ps_idle;
    // Sticky overflow: a clean arm clears it; any drop during a run sets it.  Sources:
    // adc_ovf_r (ADC staging-FIFO full at write), la_overflow (LA producer), la_ring_ovf
    // (LA SPRAM ring), and (v43) ps_bus_lost (a writer burst cut by bus_own, i.e. the STM32
    // took the bus mid-capture).  The ADC no longer has its own ring, so adc_ring_ovf is gone.
    reg  cap_overflow_r;
    always @(posedge clk) begin
        if (rst)                                       cap_overflow_r <= 1'b0;
        else if (arm)                                  cap_overflow_r <= 1'b0;
        else if (adc_ovf_r | la_overflow | la_ring_ovf | ps_bus_lost) cap_overflow_r <= 1'b1;
    end

    // ---- iCE40 multi-image swap (reflash-based; NO SB_WARMBOOT) ----
    // Image swap on this board is done by the STM32 REFLASHING the config flash with the
    // selected image ({"cmd":"fpga_image"} -> ice40_reflash_image + CRESET), NOT by an
    // in-fabric SB_WARMBOOT.  A runtime SB_WARMBOOT can never work here: the config flash and
    // the PSRAM SHARE SCK/SO/SI (they ARE the iCE40 config-SPI pins — see the .pcf), so the
    // reconfig controller can't read the flash and CDONE never rises (HW-confirmed 2026-07-21,
    // even a warmboot to the running image hangs while a cold boot is clean).  The SB_WARMBOOT
    // hard block + its pad-tristate sequencer + the OP_WARMBOOT (0x17) decode were removed
    // (gateware v24) because a stray 0x17 would fire a reconfig that wedges the fabric until a
    // reflash/power-cycle.  0x17 stays RESERVED in the opcode table (firmware never sends it —
    // fpga_warmboot() reflashes) so a future board with an off-bus config flash can reuse it.

    // Shared quad bus: the master mux + pads live in psram_pads (v41), which also retimes every
    // PSRAM output by one clk48 cycle so the SCLK pad's falling-edge DDR input no longer has a
    // half-cycle path through the mux (the deep image's clk48 cap; see psram_pads.v).  The
    // reader samples one clk48 later to match (PAD_PIPE=1 above).  `replay` = rd_active, the
    // reader's clk48 CS-low flop: it tracks the actual pad activity in the pads' own domain.
    // tristate on RAW bus_own (fail-safe-to-release); psram_cs_force = the boot /CE-net self-test.
    psram_pads pads_i (
        .clk48(clk48), .bus_own(bus_own), .selftest(psram_cs_force), .replay(rd_active),
        .rd_io_o(rd_io_o), .rd_io_oe(rd_io_oe), .rd_cs(rd_cs), .rd_sclk(rd_sclk), .rd_io_i(rd_io_i),
        .ps_io_o(ps_io_o), .ps_io_oe(ps_io_oe), .ps_cs(ps_cs), .ps_sclk_d1(ps_sclk_d1),
        .psram_sclk(psram_sclk), .psram_cs(psram_cs),
        .psram_io0(psram_io0), .psram_io1(psram_io1), .psram_io2(psram_io2), .psram_io3(psram_io3));

    // ---- shared signal-engine control plane (v2: 14 LA channels; GATEWARE_VERSION below) ----
    // GATEWARE_VERSION 80 = v79 + a CRC-16 of each capture stream as it leaves for the PSRAM
    // (capture_crc), read with CAPTURE_CRC_ADC / CAPTURE_CRC_LA: the firmware checks what it reads back.
    // tb_psram_dual_writer, tb_top_capture.
    // GATEWARE_VERSION 79 = v78 + a DAC stream sends no frame for a sample equal to the last one sent
    // (dac8551_engine `mute`: same timing, quiet pins) and ADC_DECIM (loop image): a capture stores one
    // of every n conversions, so a slow capture no longer slows the control loop's input.
    // tb_dac_repeat, tb_top_adc_t0, tb_dispatch_args.
    // GATEWARE_VERSION 78 = v77 + two UART proxy items (uart_engine.v): a half-duplex RX listens from
    // the end of the first stop bit (it was deaf through the second, where an RL78 already answers),
    // and UART_CONFIG2's ext byte adds 0..63 idle bit times after each sent byte.  tb_uart_engine,
    // tb_dispatch_args.
    // GATEWARE_VERSION 77 stages SPI CS data around output enable. No wire protocol change.
    // GATEWARE_VERSION 75 adds opt-in edge phase and ADC periods down to 54 clocks.
    // GATEWARE_VERSION 74 simplifies command length loading. No protocol or clock changes.
    // GATEWARE_VERSION 73 reduces logic use with the v72 wire protocol. v72 rejects incomplete STROBE_ARM lists before replay.
    // GATEWARE_VERSION 71 = v70 + EDGE-SWITCHED REPLAY FIXES (timed sequences 5c, fault sets switched by an
    // edge with STROBE_EDGE bit 6): a replay the edge latch started and the STM32's chip select deferred
    // keeps the edge's timestamp (v70 overwrote it with the replay start); while bit 6 is set, BUSY (PG1)
    // is the edge latch (high = fired) instead of the capture/LA busy, so the firmware polls a GPIO and
    // no SPI frame defers the replay.  STROBE_EDGE without bit 6, or 0, gives BUSY back.
    // GATEWARE_VERSION 70 = v69 + HARD TIMING (timed sequences, phase 4): the spare MCU-FPGA line
    // mcu_strobe (pin 48, STM32 PF15) replays the frames armed with STROBE_ARM (0x4A) into cmd_dispatch
    // on its rising edge; STROBE_STATUS (0x49) returns the timestamps of the apply, the last CAPTURE
    // start and the edge latch (STROBE_EDGE 0x48); FPGA_FEATURES bit6 (0x40) in all three images.
    // See strobe_apply.v.
    // GATEWARE_VERSION 69 = v68 + MODULE LINES LOW: OP_DAC_CTRL flags bit4 sets it from bit5, and
    // TRIGGER_STATUS bit2 reads it back.  While set, DAC SCLK / DIN / SYNC and ADC SCLK / SDI / CNVST
    // are low and both engines are in reset, so a pod can switch its analog module off without
    // feeding it through its inputs.  The ADC engine's timing still runs, pins low, for a
    // CAPTURE_TEST ramp (the self-test after every image load).  Reset: off, as v68.  ADC_SDO's
    // pull-up is part of the configuration and stays on: only two pads of this part can switch
    // theirs (the I3C ones), and ADC_SDO (pin 18) is not one.
    // GATEWARE_VERSION 68 = v67 + A SWITCHABLE DAC SCLK: OP_DAC_CTRL flags bit2 sets the mode from bit3
    // (0 = 16 MHz, 3 halves high / 3 low, the v67 timing; 1 = 24 MHz, 2 / 2, the v65 widths), taken
    // at the next DAC start through the start CDC.  Reset: 16 MHz.  The firmware uses 24 MHz only for
    // rates above the 16 MHz maximum (608 kS/s from RAM, 600 from PSRAM), up to 873 / 857 kS/s.
    // One DAC sample takes max(divider, 4) + 75 clk48 at 16 MHz, + 51 at 24 MHz.
    // GATEWARE_VERSION 67 = v66 + A 16 MHz DAC SCLK, 3 halves high / 3 low (dac8551_engine): both
    // phases 1.5 clk48 = 31.3 ns.  v66's one-clk48 phase measured 20.0-20.3 ns at the DAC connector
    // whichever way round (2026-11-24, c2f662), barely over the DAC8554's 20 ns.  One DAC sample
    // takes max(divider, 4) + 75 clk48: 608 kS/s at most from RAM, 600 kS/s from PSRAM.
    // GATEWARE_VERSION 66 = v65 + A 19.2 MHz DAC SCLK (dac8551_engine, dac_pads): SCLK and DIN leave
    // through DDR pads, two bits per 5 clk48 (SCLK high 3 halves = 31.3 ns, low 2 halves = 20.8 ns),
    // SYNC through its pad register, all one clk48 later.  The 2026-11-24 bench measured v65's 24 MHz
    // SCLK at 21.8 / 19.8 ns high / low on the DAC connector, under the DAC8554's 20 ns t3 at IOVDD
    // 3.3 V.  Through the DDR pads one clk48 of SCLK high measured 0.5 ns SHORT (a 2-high / 3-low
    // try read 20.3 / 31.8 ns), so the one-clk48 phase is the low one: about 30.7 / 21.3 ns.  One DAC sample
    // takes max(divider, 4) + 63 clk48 (was + 51): 716 kS/s at most from RAM, 706 kS/s from PSRAM.
    // The firmware's DAC_SEQ_OVERHEAD_CLK follows the gateware version.
    // GATEWARE_VERSION 65 = v64 + THE EMULATION IMAGE SPLIT: the emulation image drops the bus-master
    // engine (swd_engine: SWD, the SPI master, the I2C master), 98.5% -> ~84% LC, and the deep image
    // drops SWIM (no firmware drives it yet), 88% -> ~76%.  FPGA_FEATURES bit 5 (0x20) is set on the
    // images that carry the bus masters (loop, deep).  The firmware refuses SWD/SPI/I2C master commands
    // on the emulation image while a digital sensor runs, and otherwise swaps to the loop image first.
    // Bit 4 (SWIM) is now clear on every image.  No protocol change.
    // GATEWARE_VERSION 64 = v63 + REGISTERED LA PADS (la_bank.v): each LA pad's output value and output
    // enable are flops in its SB_IO (PIN_TYPE 6'b1101_01, rising clk edge) instead of combinational, so
    // a channel changing hands can no longer put a few-ns pulse on the DUT's line (seen on v63 emu seeds
    // 6 and 52 as a second pulse after every step on the bench's floating LA9).  Every LA output moves 1
    // clk later; swd_engine's input synchroniser drops from 2 flops to 1, so the SPI/SWD/JTAG/I2C/SWIM
    // masters read at the same point relative to the pins as before (6 MHz still at half = 2).
    // tools/check_la_pads.py checks the pad type on every build.  tb_top_la_mux, tb_top_swdq.
    // GATEWARE_VERSION 63 = v62 + a LATER ADC SDO SAMPLE (adc_mcp33131.v) for timing margin with more
    // series resistance on the module cable: each bit is sampled on the falling clk edge in the middle
    // of SCLK high (the SDO SB_IO's DDR input register, now in adc_mcp33131), 20.8 ns later than v62,
    // and one idle clk after CNVST falls gives the MSB 41.7 ns more.  Start-to-strobe is 59 clk (58);
    // sample periods (>= 60) and the v52 t0 alignment are unchanged.  tb_adc_timing.
    // GATEWARE_VERSION 62 = v61 + a SWIM MASTER (the STM8's one-wire debug interface) as the SWD engine's
    // fifth job (swim_engine.v; SPI_ARM flags bit 4): the dio slot is the open-drain SWIM wire, SWD_FEED
    // carries tokens (entry + sync measurement, command and data frames with ACK/retry, receive, config,
    // report), the reply buffer the sync length and the received bytes.  tb_swim.  Loop and deep images
    // only in the deep image (FPGA_FEATURES bit 4): the emulation image has no room for it, and the loop image
    // did not place with it (~4900 of 5280 LC).
    // GATEWARE_VERSION 61 = v60 + a JTAG MASTER as the SWD engine's fourth job (jtag_seq.v; SPI_ARM
    // flags bit 3): TCK/TDI/TDO/TMS on the SCK/MOSI/MISO/CS slots, and SWD_FEED carries CMSIS-DAP
    // DAP_JTAG_Sequence sequences as is, with the TDO bytes in the reply buffer.  tb_jtag.
    // Loop and deep images only (FPGA_FEATURES bit 3): the emulation image has no room for it.
    // GATEWARE_VERSION 60 = v59 + the 2026-11 audit's gateware items.  UART_CONFIG2 (0x7D): UART_CONFIG
    // with [ext][de_ch] in front, so DE's channel has its own byte and ext is room for the next UART
    // option (UART_CONFIG's flags byte had one bit left); UART_CONFIG stays.  tb_dispatch_args,
    // tb_top_la_mux.  uart_engine's PARITY parameter split into HAS_PARITY / HAS_HD / HAS_DE (it gated all three);
    // i2c_emu_modes.v folded back into i2c_emu.v (one engine, the emulation image's); la_bank's pin
    // priority comment names the DE output.  START_DAC_PSRAM is decoded only in the deep image: the
    // loop and emulation images, which have no reader, ignore it (emu -20 LUT); likewise the control
    // loop's opcodes (START_DAC_LOOP, DAC_LOOP_SRC, DAC_LOOP_INMAP) outside the loop image.
    // cmd_dispatch's per-image command groups are submodules under one `ifdef each (cmd_loop_decode,
    // cmd_emu_decode).  All three images re-swept.
    // GATEWARE_VERSION 59 = v58 + the DAC FRAME GAP for the DAC8554 (dac8551_engine.v): the divider
    // floor goes from 3 to 4, so the next SYNC fall is >= 7 clk48 = 146 ns after the 24th SCLK fall
    // (t9 >= 130 ns; 3 gave 125 ns, enough only for the DAC8551).  The firmware has floored its
    // divider at 4 since 3.10.10, so stream rates do not change; static DAC_CTRL frames on an
    // engine that was never started used the reset divider 0 and still got 125 ns.  All three
    // images.  tb_dac8551, tb_dac8554.
    // GATEWARE_VERSION 58 = v57 + an RS-485 DE OUTPUT driven by the UART proxy (uart_engine.v,
    // la_bank.v): UART_CONFIG flags bit 5 drives DE on the LA channel in the rx_ch byte's high
    // nibble, bit 6 active low.  DE is active from the moment a byte is queued, before its start
    // bit, to the end of the last stop bit, with no gap between back-to-back bytes; in la_bank it
    // sits just under the UART's TX.  The deep seed moved 16 -> 34 (16 reached clk -> clk48
    // 15.18 ns with it).  All three images.  tb_uart_engine, tb_top_la_mux.
    // GATEWARE_VERSION 57 = v56 + a HALF-DUPLEX (one-wire) UART proxy (uart_engine.v, la_bank.v):
    // UART_CONFIG flags bit 4.  TX drives low for 0 and releases the line for 1 (open drain, the
    // pod's pull-up holds it high), rx_ch may equal tx_ch, and RX ignores the line while TX shifts
    // a frame so the host does not read back its own bytes (RL78 TOOL0 and the like).  All three
    // images.  tb_uart_engine.
    // GATEWARE_VERSION 56 = v55 + PARITY AND STOP BITS on the UART proxy (uart_engine.v): UART_CONFIG
    // flags bit 1 parity on, bit 2 odd, bit 3 two stop bits (0 = 8N1, what older firmware sends);
    // UART_STATUS byte 1 bit 1 = sticky parity error (the byte is kept).  UART2 stays 8N1.
    // The status read now clears the sticky flags after its last byte: until v55 it cleared them
    // with byte 0 out, so overflow and framing error (and parity) always read 0.  All
    // three images.  tb_uart_engine.
    // GATEWARE_VERSION 55 = v54 + an I2C MASTER as the SWD engine's third job (i2c_master.v; SPI_ARM
    // flags bit 2, open-drain SCL/SDA, clock stretching, lost-arbitration flag in SWD_QSTATUS bit 7)
    // and SPI MASTER MODES 1 and 2 (SPI_ARM flags bit 1 inverts SCK).  SPI_ARM's half byte is 7 bits
    // (2..127; 100 kHz I2C needs 120) and SPI_STATUS bit 0 reads 1 for an I2C session too.  All three
    // images.
    // GATEWARE_VERSION 54 = v53 + the EMULATION IMAGE (-DUSE_EMULATION, src/image_config.vh):
    // what the other two have, without the control loop and without deep replay, plus the sensor
    // blocks, which leave the loop and deep images: i2c_emu (four I2C targets in one
    // time-multiplexed engine: per-register attributes, 16-bit addressing, busy modes, faults,
    // data ready), spi_target, emu_fifo (the shared sensor FIFO in the free SPRAM) and UART2 with
    // RX.  FPGA_FEATURES bit 2 marks it; the firmware loads it when a sensor starts.  The pointer
    // modes (word registers, command map) came later in v54, emulation image only.
    // tb_i2c_emu, tb_top_emu.
    // GATEWARE_VERSION 53 = v52 + an ADC-urgent pick in psram_dual_writer: a half-full ADC staging
    //     FIFO wins the next burst. Until v52 a raw LA at divider 2 (12 MS/s) kept its FIFO full at
    //     every pick, won every tie, and the ADC FIFO overflowed after ~15 samples: a 12 MS/s LA
    //     could not run with any ADC capture (firmware 3.10.0 held it to 8 MS/s there).
    //     tb_top_capture "div2+adc".
    // GATEWARE_VERSION 52 = v51 + the 2026-11 review fixes (both images):
    //   * ADC capture timebase: a capture that includes the ADC restarts the free-running engine
    //     at t0 (adc_mcp33131 `restart`), so its first conversion starts on the LA's sample-0 edge,
    //     t0 + divider - 3, and every interval is the new divider.  Until v51 sample 0 was the
    //     conversion in flight at t0: up to a period early, or up to the previous capture's period
    //     late.  A divider of 0 or 1 no longer wraps the period count (65536 clk); the arm's
    //     count != 0 tests come from flops.  tb_top_adc_t0.
    //   * START_DAC_PSRAM over a running replay restarts the reader at the new base/length (it
    //     kept streaming the old waveform; the firmware always stopped first).  tb_top_deep 4.
    //   * PSRAM pads idle from configuration on: the writer's and reader's pad flops and rst48
    //     have power-up values and psram_pads holds every output enable off until the first clk48
    //     edge (CS was driven low for 2-3 clk48 after configuration).  tb_top_boot.
    //   * UART RX: a low stop bit drops the byte, sets UART_STATUS flags bit7 (sticky) and waits
    //     for the line to rise, so a break is one error, not a stream of 0x00.  tb_uart_engine.
    //   * SPI link: spi_slave moves MISO on the detected SCK rise, samples MOSI aligned with SCK
    //     and drives a reply's MSB straight from tx_byte, so the STM32 can run SPI1 at /64
    //     (3.9 MHz) instead of /128; the firmware does on v52+.  tb_top_spilink.
    // GATEWARE_VERSION 51 = v50 + LC / clk48 HEADROOM PASS (both images, no protocol change, every
    //   bench unchanged): la_byte_pack writes byte lanes with their own enables (a dynamic
    //   part-select was a 40-bit mux); spram_ring48 shifts its output word instead of a byte mux;
    //   the change encoder steps la_psram_capture's SB_MAC16 counter (the two LA producers never
    //   run together) and keeps `room` in an lc_counter that now takes a constant step; plain
    //   AND/OR for two constant compares; and dac8551_engine steps sidx/sleft off a registered
    //   frame-end flag `fe`, the cone that bound the v50 loop image's failing clk48 seeds; and
    //   dac_loop's clamp compares are the sign of a subtract (abc9 had mapped one to a LUT ripple).
    //   Loop 4777 -> 4579 LC (90% -> 87%), deep 4445 -> 4306 LC (84% -> 82%).  Loop seeds reaching
    //   MIN_CLK48_MHZ: 29/48 -> 36/48 local, 37/48 CI.  Seeds 7/16: clk48 54.40 / 55.27 MHz.
    // GATEWARE_VERSION 50 = v49 + LA CHANGE CAPTURE: OP_CAPTURE with la_div = 0xFFFF samples the
    //   LA at 48 MS/s (la48_sampler, clk48) and records only the ticks where a channel changed
    //   (la_change_capture: 3 bytes per event, la_cnt in units of 256 ticks).  Both LA formats go
    //   through spram_ring48 (3 SPRAM, 96 KB, 48-bit words; replaces spram_ring16); raw bytes are
    //   packed 6 per word by la_byte_pack.  tb_la_change, tb_top_lachange.
    //   Also: END carries why the stream ended; a pre-trigger window (SET_TRIGGER flags bit0); any
    //   other arm resets the change encoder (and a change arm the raw producer); its overflow no
    //   longer sticks into later captures.  Loop 4133 -> 4777 LC (90%), deep 3842 -> 4445 LC (84%);
    //   SPRAM 2 -> 3.  Seeds 31/31: clk48 54.52 / 57.07 MHz.  New MAX_X24_NS gate on clk48 -> clk.
    // GATEWARE_VERSION 49 = v48 + OP_DAC_CTRL (0x38) for the analog v3r2 board's quad DAC8554:
    //   the stream control byte (top byte of every DAC frame, taken at each start through
    //   dac_start_cdc; 0 at power-up = the DAC8551 frame, so v2/v3 boards are unchanged) and a
    //   one-shot static frame {ctrl, code} through its own cdc_pulse_payload, which the engine
    //   slots in at the next sample slot (dac8551_engine header).  tb_dac8554, tb_top_capture.
    //   Loop 4066 -> 4133 LC (78%), deep 3780 -> 3842 LC (73%).  SEED_LOOP 17 -> 57 (clk48
    //   55.31), SEED_DEEP 13 -> 48 (59.54); see the Makefile.
    // GATEWARE_VERSION 47 = v46 + GW-1 (both images, no protocol change): every capture arm,
    //   including the zero-count abort, empties psram_dual_writer's two staging FIFOs and the LA
    //   SPRAM ring, and the arm wins over a pop on the same edge in the writer's region-address
    //   counters.  An aborted capture (the STM32 held the bus, so nothing drained) used to leave
    //   bytes there that the next capture wrote at the start of its own regions, so every sample
    //   landed late (or byte-swapped).  tb_psram_dual_writer and tb_top_capture cover it (both
    //   fail on v46).  Loop 3895 -> 3886 LC, deep 3579 -> 3590.  SEED_LOOP 26 kept (clk48 56.32);
    //   SEED_DEEP 50 -> 57 (50 fell to 49.61; local sweep 60/64, 57 at 56.95).
    // GATEWARE_VERSION 46 = v45 + two P0 correctness fixes (no protocol change):
    //   * CORR-1 (deep image): the replay reader honours bus_own instead of being reset by it.
    //     v26..v45 held it in reset while the STM32 owned the bus, so a capture read-back during
    //     a replay flushed the prefetch FIFO and restarted the stream at its base while the DAC
    //     engine kept running; a flush between the engine's low- and high-byte pops byte-swapped
    //     every later sample until the next arm.  Now no burst starts while bus_own, a burst it
    //     touches is cut at the next cell and its bytes are discarded (they only become visible to
    //     the DAC on the burst's commit cell, S_CMT, one cell after S_CSH), and the address only
    //     advances on a commit, so the stream resumes exactly where it stopped.  The DAC waits
    //     (SYNC high) while the FIFO is empty; it never sees a swapped, repeated or skipped byte.
    //     The arbiter is still reset by bus_own (the v26 image-swap fix).  The FIFO push lost its
    //     full test (the room check already rules a full push out; the benches assert it), and
    //     the not-empty clear compares rptr + 1 (a register) with wptr instead of a subtract.
    //     Loop 3864 -> 3895 LC, deep 3549 -> 3579.  Local sweeps 1..64: loop 57/64, deep 64/64
    //     reach MIN_CLK48_MHZ.  SEED_LOOP 26, SEED_DEEP 50.
    //   * CORR-2 (both images): the LA SPRAM ring's overflow flag is cleared by every capture arm.
    //     It was sticky until the FPGA reset, so after one overflow every capture reported CAP_OVF.
    //   tb_top_deep is the first whole-top bench of the deep image (-DUSE_DEEP_REPLAY): bus_own
    //   swept over a reader burst and the engine's byte pops with STM32 reads in between, a
    //   capture alongside the replay read back mid-replay, and an overflowed then a clean capture.
    // GATEWARE_VERSION 44 = v43 + an SPI MASTER as the SWD engine's second job (swd_engine.v):
    //   * SPI_ARM 0x55 [sck][mosi][miso][cs][half][flags] takes the engine (SCK/MOSI on the SWD
    //     clk/dio slots, a new CS column in la_bank, MISO read back through la_in); SPI_CS 0x56
    //     drives CS; SPI_STATUS 0x57 = {busy, armed}.  SWD_FEED queues <= 512 bytes in a second
    //     BRAM, shifted out MSB first at 24 MHz / (2 * half), half 2..63; SWD_READ returns the
    //     bytes clocked in.  Modes 0 and 3.  SWD_DISARM ends either job.  tb_top_spi drives a
    //     flash model through the whole top (ID, program, erase, read; both modes; re-arm; SWD).
    // Loop 3914 -> 4108 LC (77%), deep 3568 -> 3787 (71%), +1 BRAM.  SEED_LOOP 26, SEED_DEEP 25 (after the v45 LC pass).
    // GATEWARE_VERSION 43 = v42 + two stability fixes from the 2026-09 review:
    //   * psram_dual_writer honours bus_own: no burst starts, and nothing is popped, while the
    //     STM32 owns the bus; a burst it cuts is closed and raises the sticky capture-overflow
    //     STATUS bit (ps_bus_lost), so the firmware fails that capture instead of reading back a
    //     hole.  Before, the writer kept bursting into tristated pads and could come back mid-burst.
    //   * dac_loop publishes telemetry as a snapshot with strobes >= 8 clk48 apart, so a STOP_DAC
    //     one clk48 after a commit can no longer lose both updates in cdc_pulse_payload (a stale
    //     DAC_PROBE / tripped bit until the next arm).
    // GATEWARE_VERSION 42 = v41 + the loop image's last DSP: stepper_engine's us_left/steps_left
    //   are the two halves of one SB_MAC16 (dsp_counter2, two independent 16-bit counters) and
    //   the half-phase zero test is its carry-out.  Cycle-identical to v41 (tb_stepper compares
    //   the two engines).  Loop 3909 -> 3834 LC (8/8 DSPs).  No protocol change.
    // GATEWARE_VERSION 41 = v40 + LC PASS TIER 3 + the deep image's clk48 bottlenecks fixed:
    //   * dsp_counter: the stop-after countdown, the ADC and LA sample countdowns and the PSRAM
    //     writer's two address counters are SB_MAC16 accumulators (the carry-out is their free
    //     != 0 / all-ones test).  Cycle-identical (tb_dsp_counter).  yosys 0.65's ice40_dsp
    //     rewrites explicit SB_MAC16 cells, so the Makefile hides them from it and
    //     synth/check_dsp.py checks the netlist (RTL benches cannot see that failure).
    //   * psram_pads: every PSRAM output leaves one clk48 later (CS/data in the pads' own
    //     registers, SCLK's DDR halves from two flops), so no fabric path into the SCLK pad's
    //     falling-edge input has only half a period; the reader samples one clk48 later
    //     (PAD_PIPE=1).  Same waveforms, same read margin (tb_dac_psram_skew, now through the pads).
    //   * dac_psram_reader: registered FIFO not-empty flag and a one-subtract room test.
    // Loop 4197 -> 3909 LC (79% -> 74%), deep 3872 -> 3615 (73% -> 68%).  Deep clk48: all 24 swept
    // seeds close, 22 reach MIN_CLK48_MHZ (v40: 5/32), best 55.35 MHz.  SEED_LOOP 23, SEED_DEEP 14.
    // GATEWARE_VERSION 40 = v39 + LC PASS, TIER 2 (protocol changes, firmware >= this commit):
    //   * START_CAPTURE 0x20, START_MEASURE 0x30 and LA_CAPTURE 0x69 retired (ignored).  Every
    //     capture is OP_CAPTURE; `measure` = DAC_ARM_ON_CAPTURE + START_DAC + OP_CAPTURE.  A
    //     producer with count 0 keeps its divider (the ADC's paces the free-running ADC).
    //   * S_COLLECT is a shift register: trailing fields share slots, no per-slot write decode.
    //   * SET_DAC_STOP_AFTER loads the countdown directly and a capture's end clears it (one-
    //     shot; it used to re-apply a stale threshold to later captures).  -30 FF.
    //   * Divider clamps and decrements moved to the firmware (la_rate.c, host-tested): LA
    //     period - 2, DAC divider - 1 (gateware keeps a cheap t9 floor), GPIO_STEP delay - 1,
    //     no ADC/UART clamps.  The firmware keeps the old encodings for gateware < 40.
    //   * Cleanup: the shelved USE_TRI_MASTER path and dac_loop's unused idx_used removed.
    // Loop 4405 -> 4197 LC (83% -> 79%), deep 4092 -> 3872 (77% -> 73%).  SEED_LOOP stays 8
    // (56.95 MHz), SEED_DEEP 3 -> 23 (51.13 MHz; 26/32 deep seeds close, was 11/24).
    // GATEWARE_VERSION 39 = v38 + LOOP TELEMETRY CROSSING (loop image): DAC_PROBE, the input probe
    // and STATUS bit 6 (tripped) read the clk48 loop through cdc_pulse_payload.  Until v38
    // loop_v/loop_in were copied by plain clk flops off clk48 registers and `tripped` went
    // straight into the STATUS reply, so a read could catch a value mid-change.  dac_loop now
    // publishes {v, in, tripped} as one snapshot on its tick commit (or arm/disarm) and holds it
    // >= 12 clk48 (tb_dac_loop_frames asserts the contract; tb_top_capture reads all three over
    // SPI, including a real over-range trip and its clear on disarm).  `in_used` is now the
    // input of the last COMMITTED tick, published together with that tick's v.
    // Loop 4379 -> 4405 LC (83%), deep 4092 (77%).  SEED_LOOP 5 -> 8 (clk48 57.87 MHz; all 24 swept
    // seeds reach 50), SEED_DEEP stays 3 (51.13 MHz, the only one of 1..24 that reaches 50).
    // GATEWARE_VERSION 38 = v37 + CLOSED-LOOP CROSSING + TORN-FRAME FIX (loop image; the deep
    // image only moves because cmd_dispatch lost the loop registers):
    //   * The loop's parameters are clk48 registers written through three cdc_pulse_payload
    //     instances (START_DAC_LOOP / DAC_LOOP_SRC / DAC_LOOP_INMAP), not clk registers read
    //     from clk48 logic.  clocks.py declares clk and clk48 unrelated, so those reads were
    //     never timed, and a write while armed could be sampled half-updated.  The loop's arm is
    //     raised by the arm opcode's crossed pulse, one clk48 after its parameters land, so a
    //     fresh arm starts from this arm's vmin (tb_top_capture "loop arm"/"loop rearm" fail if
    //     it arms on the mode sync instead; "live rearm"/"live src" cover writes while armed).
    //   * dac_loop serves each DAC frame from `vf`, a copy of v taken when the high byte pops:
    //     a tick between the low and high pops used to send {new high, old low}
    //     (tb_dac_loop_frames: 176 of 1111 frames torn before, none after).
    //   * dac_loop's clamp compare is its own state (S_CMP), one more clk48 per tick.
    // Loop 4351 -> 4379 LC (82%), deep 4088 -> 4087 (77%).  Both images now place far more
    // robustly (loop 23/24 seeds reach 50 MHz clk48, deep 13/40 vs 1/40 at v37): SEED_LOOP 5
    // (56.69 MHz), SEED_DEEP 3 (51.13 MHz).  The worst clk -> clk48 path in the loop image fell
    // from 20.92 ns (vmax -> clamp) to 10.93 ns.
    // Moving to 24 MHz (the other option) was rejected: the curve BRAM's read port is clk48,
    // so it would have recreated the clk-address / clk48-data shape behind the v28 deep-replay
    // failures.
    // GATEWARE_VERSION 37 = v36 + LC PASS (tier 1 of the 2026-09 LC review; clk-domain only, no
    // clk48 logic and no clock-domain crossing touched):
    //   * SWD nRESET on an LA channel removed (swd_engine + its la_bank driver column).  nRESET is
    //     the pod's own /NRST_CONTROL pin on v3 and the firmware has always sent SWD_ARM's third
    //     byte as 0xFF; the byte is still accepted and now ignored, so the wire format is unchanged.
    //   * uart_engine bit counters reload div (half_div) and expire at 1 instead of div-1 and 0:
    //     the same clocks per bit, without two 18-bit subtractors (tb_uart_engine now checks the
    //     exact bit period at div 16 and 13).
    //   * cmd_dispatch: the length low byte is staged in arg_rem; the arg_len register is gone.
    // Loop 4444 -> 4351 LC (84% -> 82%), deep 4187 -> 4088 (79% -> 77%).  Seeds re-swept on this
    // netlist: SEED_LOOP 13 -> 14 (clk48 57.05 MHz), SEED_DEEP 14 -> 12 (clk48 50.07 MHz, the only
    // deep seed of 1..40 at MIN_CLK48_MHZ; see the Makefile).  RE-VERIFY deep replay + a capture
    // on hardware.
    // GATEWARE_VERSION 36 = v35 + LA13/LA14 READBACK: J1 pins 13/14 (LA_OUT13/14, la[12]/la[13] in
    // the .pcf) were already wired to la_bank (engine_block's la port is N=14 wide, N=14 was already
    // the v2 default) and drivable via GPIO_SET/the stepper/SWD/I2C/UART engines — only the
    // READBACK path (la_sample/la_levels in engine_block, and la_psram_capture's sampled word) was
    // hardcoded to the low 12 bits.  Both now carry all 14: OP_GPIO_GET's reply keeps its existing
    // 2-byte LE format (bits 15:14 stay 0, same as bits 15:12 were before) and LA_CAPTURE's
    // 2-bytes/sample PSRAM packing keeps byte 2k = LA1..8, only byte 2k+1's occupied nibble grows
    // from 4 bits (LA9..12) to 6 bits (LA9..14) — no format/width change on the wire, so v35
    // firmware reading a v36 gateware still works (LA13/14 come back as the two bits it already
    // treated as always-zero).  Constants-only change in engine_block/cmd_dispatch/top_v2 (2 extra
    // synchroniser flops + a wider zero-extend in la_psram_capture); la_bank's own arbitration mux
    // was already N=14, so no new mux/priority logic.  Deep image seed re-swept 1..16 after this
    // change (the tightest clk48 domain in the design): only 9/16 close, best is seed 14 at
    // clk48 51.13 MHz (clk 34.05) — re-pinned SEED_DEEP 13 -> 14 in the Makefile; RE-VERIFY deep
    // replay on hardware (TestHW_V2_DeepReplay).
    // GATEWARE_VERSION 35 = v34 + PIN READ-BACK + CAPTURE TRIGGER (both images):
    //   * OP_GPIO_GET (0x43): the 12 LA levels through a 2-flop synchroniser (engine_block), 2 bytes
    //     LE — firmware reads a gpio input pin's level without arming a capture.
    //   * OP_SET_TRIGGER (0x33) [channel][mode][flags] + OP_TRIGGER_STATUS (0x34): gated start.  An
    //     arm loads the producers but holds them (la_psram_capture `hold`, the ADC producer's first
    //     sample) until rising/falling/high/low is seen on the synced level; that cycle becomes t0
    //     for the DAC co-trigger and SET_DAC_STOP_AFTER.  Untriggered captures (mode 0, the reset
    //     default) are cycle-identical to v34.
    //   * NO LA pre-trigger.  A drop-oldest window in the LA SPRAM ring (spram_ring16 pre_len/
    //     hold_out + an `uncounted` la_psram_capture mode, plus SET_TRIGGER's optional [pre(2)]
    //     and TRIGGER_STATUS bytes 1-2) was built and it WORKED in sim — but it took the deep
    //     image from 4155 to 4280 LC and, at that fill, its clk48 closed on only 7 of 16 seeds
    //     with a best of 49.75 MHz (v34: 13/16, best 51.13).  clk48 margin under 50 has silently
    //     HW-regressed deep DAC PSRAM replay before (see the v28/v31/v32 seed notes in the
    //     Makefile), so the window was dropped rather than shipped on a thin placement.  Bring it
    //     back only after an LC-reduction pass on the deep image.
    //     v50: back for the CHANGE capture only (SET_TRIGGER flags bit0 = trig_pre): spram_ring48
    //     keeps the newest PRE_WORDS words while the trigger waits (hold_out) and the encoder
    //     records from the arm.  No new opcode or STATUS bytes: the firmware finds the trigger by
    //     counting back from the stream's last tick.
    //   tb_top_capture covers the four modes, the co-trigger + stop-after relative to the trigger,
    //   abort while waiting, and re-arm with different parameters.
    // GATEWARE_VERSION 34 = v33 + ROBUSTNESS PASS after the v33 DAC restart bug:
    //   * cdc_pulse_payload: ONE module for every clk->clk48 pulse(+value) crossing — DAC start
    //     with period/divider, DAC stop, the loop's ADC sample.  It writes the value one clk48
    //     cycle before it emits the pulse, so the v33 bug class can't return through another
    //     hand-rolled sync chain.  Same latency as v33's DAC crossing and v33's adc48 path.
    //   * dac8551_engine SERIAL TIMING vs the DAC8551 datasheet (SLAS429E 6.6): SYNC rose on the
    //     same clk48 edge as the 24th SCLK fall (t7 >= 0 ns — which pin won was routing skew), and
    //     the next frame's SYNC fell 5 clk = 104 ns after it at divider 2 against t9 >= 100 ns
    //     (less at divider 0/1; the loop image powers up at divider 2).  SYNC now rises one clk
    //     later (no rate cost) and the inter-sample divider is floored at 3 (t9 >= 125 ns).  A
    //     sample is max(divider,3)+51 clk48, so the peak DAC rate drops 905.7 -> 888.9 kS/s;
    //     firmware floors its DAC divider at 3 to match (harmless on older gateware).
    //   * LC reduction (the loop image was failing placement on half the seeds at 87%): cmd_dispatch's
    //     strobe-qualified config fields (GPIO_SET / GPIO_STEP / SWD_ARM / I2C_CONFIG / UART_CONFIG) and
    //     cap_count / la_cap_count are now WIRES decoded off the collected payload instead of ~145
    //     registered copies.  Every consumer copies them in the 1-cycle strobe, while arg_buf /
    //     rx_byte / current_cmd still hold that command — read in the pulse cycle, never through an
    //     intermediate copy.  Plus fsm_encoding="none" on the i2c_target / uart_engine FSMs.  ~-200 LC,
    //     trace-identical against the old netlist in a random-command top-level bench.
    //   * clk48 margin: the seed sweeps of this pass found the DAC engine's frame-end clock-enable
    //     cone binding clk48 in both images (~21 ns: pulse/running -> st/ph -> bitc==23 ->
    //     psram_mode -> sidx/bitc CEN).  cdc_pulse_payload's pulse is now a flop, the engine tests
    //     a registered `last` flag instead of the 5-bit compare, and sidx/sleft no longer gate on
    //     psram_mode.  All cycle-exact (tb_dac8551 checks the pins and clk/sample).
    //   * dac_psram_reader (deep image): START_DAC_PSRAM raises `run` on the same clk edge it writes
    //     base/len, and the reader reloaded its address only while !run — so the first burst of
    //     every re-arm read the PREVIOUS replay's region (found by the new tb_dac_psram_replay
    //     re-arm pass).  Its FSM now starts one clk after `run`.
    //   tb_cdc_pulse_payload, tb_dac8551 (pin timing t5-t9 + clk/sample) and the second-run passes
    //   in tb_top_capture / tb_dac_psram_replay lock these in.
    // GATEWARE_VERSION 33 = v32 + DAC RESTART PERIOD FIX (the clk->clk48 DAC control CDC above): the
    // clk48 copies of START_DAC's period/divider were latched by the synchronized start pulse, and
    // dac8551_engine loaded sleft/div_cnt from them on THAT SAME pulse — so every start used the
    // PREVIOUS start's period for its first pass and the previous divider for its first sample.
    // A start after a longer waveform therefore played past the end of the new one into stale
    // BRAM: on the bench a 5 kHz square (181 samples) after a 200 Hz one (2034) gave ~2.25 ms of the
    // old square's flat levels before looping correctly, which broke
    // test_adc_sample_rate_matches_the_host_clock after test_stop_dac_after_cuts_the_output_mid_capture
    // (the capture-tied auto-stop was only the previous test, not the cause).  START_MEASURE and the
    // co-triggered start had it too.  The engine's start/stop now come one clk48 stage after the
    // latch (+2 FF; DAC sample 0 lands ~21 ns later, well inside a co-trigger's ~1.1 us sample).
    // tb_top_capture checks the frames played after a restart onto a shorter waveform.
    // GATEWARE_VERSION 32 = v31 + EXACT CAPTURE DIVIDERS (la_psram_capture, adc_mcp33131): the LA
    // and ADC sample period is now EXACTLY `divider` clocks, as the protocol and the firmware's
    // reported rate (24 MHz / divider) always assumed.  Both engines took divider + 1: the LA's
    // hi-byte cycle did not count toward the period, and the ADC's registered period_zero flag
    // added a cycle.  So the real LA/ADC rate was d/(d+1) of the reported one — measured on the
    // bench against a DUT UART as 0.922x at 2 MS/s, 0.959x at 1 MS/s — which skewed every LA
    // timing and made MEASURE's ADC drift against the (correctly compensated) DAC.  DAC→ADC
    // loopback could never see it: both sides share the FPGA clock.  Constants-only change in
    // both engines (no LC cost).  Firmware sends divider - 1 to gateware < 32
    // (EXACT_CAP_DIVIDER_MIN_GW) so the rate is right on either.  NOTE the LA's divider 2 now
    // really is 12 MS/s (it was 8), so firmware re-expressed the ring drain budget in real units.
    // GATEWARE_VERSION 31 = v30 + DAC SOURCE-SELECT FIX (cmd_dispatch): a BRAM-waveform DAC start
    // now SELECTS the BRAM waveform.  dac_psram_mode / dac_loop_mode are LEVEL registers that only
    // OP_STOP_DAC (0x12) ever cleared, so OP_START_DAC (0x11) — which cleared dac_loop_mode but not
    // dac_psram_mode — and OP_START_MEASURE (0x30) — which cleared NEITHER — kicked the engine while
    // a PREVIOUS source was still selected.  Consequences, both silent: in the deep image the
    // dac_psram_reader stays the source and keeps REQUESTING THE SHARED QUAD BUS, so a `measure`
    // (which arms a capture in the same cycle) has the reader contending with the capture writer for
    // the PSRAM pads — the 0x5555-family corruption class; in the loop image rd_strm_valid is tied 0,
    // so the engine starves and the DAC holds a constant level instead of playing the waveform.  A
    // `generate`/`measure` issued after a deep `replay` without an intervening `dac_stop` hit this.
    // Both opcodes now clear both mode levels.  Cost: two extra decode terms on registers the build
    // already has (the deep image DCEs dac_loop_mode away entirely — it is unused there).
    // GATEWARE_VERSION 29 = v28 + SELECTABLE CONTROL-LOOP INPUT SOURCE (dac_loop): the loop's
    // input no longer has to be the live ADC.  A new OP_DAC_LOOP_SRC (0x1A) picks between the
    // ADC (closed loop, the power-on default = exactly the pre-v29 behaviour), a host-held
    // FIXED value, or an internal per-tick SWEEP accumulator — the last two run the same curve
    // + damping + clamp datapath OPEN-loop, with the ADC and the whole analog input path out of
    // the picture.  That is what makes the DAC/output side testable on its own: hold a curve
    // point, meter the SMA, move to the next one — if that is wrong, no amount of loop debugging
    // was ever going to help.  OP_DAC_LOOP_IN_PROBE (0x1B) reads back the input the last tick
    // actually used, so telemetry never has to infer it (in fixed/sweep mode ADC_PROBE is
    // reporting something the loop never looked at).  The source registers are separate from the
    // arm opcode on purpose: a RUNNING loop picks up a new source/value on its next tick, so the
    // host steps through curve points without re-arming or re-uploading the curve.  Cost is a
    // 3:1 input mux + one 16-bit accumulator in the clk48 loop.
    // GATEWARE_VERSION 28 = v27 + DEEP-REPLAY READER STRUCTURAL FIX (dac_psram_reader): the
    // recurring "deep replay silently dead after a seed/yosys/netlist change while static timing
    // stayed green" curse is CURED at the source.  ROOT CAUSE: the old reader generated the PSRAM
    // read SCLK from a `clk`-domain signal into a clk48 DDR pad and sampled the return data in the
    // `clk` domain; since `clk` is clk48/2 via a FABRIC divider + SB_GB, nextpnr treats clk/clk48 as
    // unrelated and never timed those pad paths, so the SCLK-to-sample skew re-rolled on every
    // placement and starved the reader (the DAC held a constant level — the 0x5555/seed-roulette
    // PSRAM class).  FIX: split the reader like the PROVEN psram_dual_writer — the 24-bit address
    // arithmetic + burst sequencing FSM stay on `clk` (they close there), while a clk48 serializer
    // drives io_o/oe/cs + the SCLK gate from clk48 REGISTERS and samples the return data on clk48 at
    // a FIXED phase.  Now every PSRAM-facing edge is one tool-timed, placement-INVARIANT clk48
    // relationship.  The prefetch FIFO is also single-clock (captured+read on clk48), deleting the
    // dual-clock gray-pointer + odd-pop byte-swap wedge class.  No protocol change; deep replay is
    // byte-identical, just no longer placement-fragile.  A skew-modelled regression bench
    // (tb_dac_psram_skew) locks it in.  Reader PSRAM paths are now OFF the clk48 critical path.
    // GATEWARE_VERSION 27 = v26 + HARDWARE CO-TRIGGERED DAC START: a new 0-arg OP_DAC_ARM_ON_CAPTURE
    // (0x19) sets `dac_pend`; while pending, the next START_DAC / START_DAC_PSRAM latches its
    // period/divider/base/len and (deep) PRIMES the reader FIFO, but its engine-start pulse is HELD
    // and re-issued on the next capture `arm` — so DAC sample 0 and the capture t0 fire on the SAME
    // 24 MHz clk cycle (dac_start_eff = (dac_start & ~dac_pend) | (arm & dac_pend)).  The reader's
    // lat-clear stays on the RAW dac_start so the deep FIFO prefills at stage time and the first
    // PSRAM sample pops at t0 with no fill latency.  Nothing on the clk48-critical path changed
    // (the added gate is on the relaxed 24 MHz domain).  STOP_DAC cancels a staged-but-uncaptured
    // start.  Sub-v27 gateware ignores 0x19 (unknown opcode) so firmware falls back to the old
    // sequential start.  Both images (loop + deep) carry it.
    // GATEWARE_VERSION 26 = v25 + RUNTIME-IMAGE-SWAP PSRAM-WEDGE FIX (deep image only): the
    // deep-replay reader + burst arbiter are now held in RESET while the STM32 owns the bus
    // (deep_rst/deep_rst48 = rst | bus_own).  Previously they kept their FSMs running through the
    // STM's post-reconfig psram_init bus-yank + PSRAM reset during a swap TO the deep image, which
    // intermittently desynced the arbiter so it stopped granting the writer — captures then wrote
    // nothing ("sentinel survived") until a fresh reconfig / power-cycle.  The LOOP image touches
    // PSRAM only when a capture is armed, so it was immune and its netlist is byte-unchanged here.
    // GATEWARE_VERSION 25 = v24 + RETIRE the on-FPGA I2C-bus logic-analyzer (P5): the
    // i2c_la_capture sampler + its la_capture_buf SPRAM trace buffer + the OP_I2C_LA_START
    // (0x65) / OP_I2C_LA_READ (0x66) decode + the S_LA_READ read-back stream were all removed,
    // reclaiming ~150 LC + an SB_SPRAM256KA block.  The `sensor_la` feature is UNCHANGED at the
    // wire level: the firmware now samples the two emulated-I2C pins through the general
    // deep-LA-into-PSRAM path (OP_LA_CAPTURE 0x69) and re-packs them into the same
    // 4-samples/byte layout, so the server/python I2C decoder needs no change.  NOT
    // protocol-transparent (0x65/0x66 gone, reserved).  HW-verified: sensor_la returns
    // byte-identical packed data (idle bus 0xFF, SCL-low 0x55).
    // GATEWARE_VERSION 24 = v23 + an LC/stability pass (docs/ice40-lut-optimization.md):
    //   * REMOVED the dead SB_WARMBOOT hard block + its pad-tristate sequencer + the OP_WARMBOOT
    //     (0x17) decode.  Runtime SB_WARMBOOT can never work on this board (config-SPI = the
    //     shared PSRAM bus), so image swap is reflash-based; a stray 0x17 fired a reconfig that
    //     WEDGED the fabric until reflash.  0x17 stays reserved in the opcode table.
    //   * cmd_dispatch: dropped the write-only 16-bit arg_len (now an 8-bit len_lo), narrowed
    //     arg_count 16->12 bits, and dac_stop_after 32->28 bits.
    //   * uart_engine: narrowed the bit-period counters 24->18 bits (>=92 baud), div clamped.
    //   * dac_loop: tick timer is now a registered down-counter (no 16-bit clk48 magnitude
    //     compare — the last wide clk48 compare, the class that makes seeds fragile).
    // Behaviour change: OP_WARMBOOT (0x17) is now a no-op instead of a fabric-wedging reconfig;
    // all captures/replays/loops are byte-for-byte unchanged.  Re-swept the placement seed.
    // GATEWARE_VERSION 21 = v20 + CAPTURE-TIED DAC AUTO-STOP: a new OP_SET_DAC_STOP_AFTER (0x14)
    // latches a threshold (24 MHz clk cycles) that firmware writes before arming a capture; a
    // counter seeded at the capture's hardware t0 (arm) trips at the threshold and cuts a
    // concurrently-running DAC (both the clk48 DAC8551 STOP and the deep-replay reader `run`),
    // so the captured window shows the DAC switch off at a sample-precise point instead of via
    // an imprecise host timer.  NOT protocol-transparent (new opcode); all existing captures/
    // replays are byte-for-byte unchanged when the threshold is 0 (disarmed).
    // GATEWARE_VERSION 20 = v19 + a deep-DAC-replay byte-alignment fix (no protocol change).
    // dac8551_engine pops the reader's prefetch FIFO in (lo,hi) PAIRS; a replay STOPPED
    // mid-pair (every capture/replay cycle does, via STOP_DAC) left the FIFO popped an ODD
    // number of bytes, so its head sat on a HIGH byte and the NEXT replay popped hi-as-lo,
    // byte-SWAPPING every sample (0xC000 -> 0x00C0 ~= 0 V).  Under sustained stop/start this
    // LATCHED until an FPGA reconfig (HW-found: sustained hwe2e concurrent+deep-replay wedged
    // replay to ~0 V; only flash-ice40 cleared it — not psram_init/bus-cycle/re-arm).  Fix =
    // two coupled changes in dac_psram_reader: (1) FLUSH the prefetch FIFO on every arm
    // (hold both ends in reset while run=0) so it always starts empty and byte-aligned; and
    // (2) PIPELINE the reader<->DAC pop handshake (`fetch` no longer depends combinationally
    // on the DAC's data_pop this cycle — one clk48 refill bubble, harmless vs the DAC's
    // <=1.8 MB/s drain).  The pipeline break moves the FIFO OFF the clk48-critical path,
    // which is what makes the flush's reset gating affordable (naive flush alone dropped
    // clk48 to ~44 MHz).  clk48 closes at 48.2 MHz (seed 12).  PROTOCOL-TRANSPARENT.
    // GATEWARE_VERSION 19 = v18 + an LC-reduction pass (no protocol/behaviour change):
    // the shallow ADC capture stream no longer has its own deep SPRAM ring — the ADC
    // producer writes straight into psram_dual_writer's 32-byte ADC staging FIFO (the
    // ADC is ~0.8 MB/s and the arbiter is starvation-free, so the staging FIFO covers
    // any bus-busy window).  That frees a whole spram_ring16 (~120 LC + an SB_SPRAM256KA
    // block) the LA burst still needs, giving placement headroom on the ~87%-full up5k.
    // Also removed dead plumbing: the never-driven corr_start net and the retired
    // correlated-capture i2c_la aux taps (i2c_la_cap_*/i2c_la_start_aux) + three unused
    // source files (la_capture.v / spram_ring.v / psram_writer.v).  PROTOCOL-TRANSPARENT
    // — the bump just lets `ping`/the cloud confirm the reduced netlist is deployed.
    // GATEWARE_VERSION 18 = v17 + CONCURRENT PSRAM: a burst-granular psram_bus_arbiter
    // time-multiplexes the one quad bus between the DAC read master and the ADC/LA write
    // master, so deep DAC replay and an ADC/LA capture can run AT THE SAME TIME in disjoint
    // regions (was mutually exclusive).  Region map re-laid (sys_config.vh): LA at the FRONT
    // (base 0), ADC fixed at 4 MB, DAC replay floating DOWN from the top (base = TOTAL -
    // dac_bytes, sent per-command in 0x13 — the reader base was already a runtime knob).
    // The pad mux now selects on arbiter ownership, not rd_active.  Firmware caps LA/ADC to
    // keep the capture below dac_base (clean budget: max_LA = (TOTAL - dac_bytes)/2).
    // GATEWARE_VERSION 17 = v16 + DEEP DAC REPLAY: OP_START_DAC_PSRAM (0x13) streams a
    // waveform straight out of PSRAM to the DAC8551 via a new clk48 QPI read master
    // (dac_psram_reader) + prefetch FIFO, so replay depth jumps from the 4 KB LOAD_WAVE
    // BRAM (2048 samples) to the full 8 MB PSRAM (up to 4,194,304 samples) — enough to
    // replay a whole stored ADC recording.  The reader shares the PSRAM quad pads with
    // the capture writer (muxed on rd_active; replay and capture are mutually exclusive)
    // and the data pads gain a D_IN_0 read path.  The STM32 stages the waveform into
    // PSRAM over XSPI, releases the bus, then arms 0x13.  NOT protocol-transparent (new
    // opcode); DAC BRAM path (LOAD_WAVE/START_DAC 0x11) is unchanged for shallow replay.
    // GATEWARE_VERSION 16 = v15 + DEEP ADC: the ADC sample count is widened 16->24-bit
    // end-to-end (cmd_dispatch cap_count, top_v2 adc_left) so a single capture can span
    // the multi-MB PSRAM ADC region (up to 2,097,152 samples, ~5.2 s @ 0.4 MS/s).  The
    // 8 MB PSRAM is re-laid to a 4 MB/4 MB ADC/LA split (PSRAM_ADC_BASE/LA_BASE in
    // sys_config.vh), and the unified OP_CAPTURE (0x31) payload grows 8->10 bytes so
    // BOTH its ADC and LA counts are full 24-bit (each read back chunked from PSRAM).
    // NOT protocol-transparent: OP_CAPTURE arg layout changed (firmware must match).
    // Placement re-swept for clk48@48 + clk@24 closure with the wider counters.
    // GATEWARE_VERSION 15 = v14 + the unified-capture ADC-count truncation fix: the
    // OP_CAPTURE (0x31) and OP_START_MEASURE (0x30) collect paths in cmd_dispatch now
    // latch the FULL 16-bit cap_count (they masked it to 13 bits, capping deep unified
    // captures at 8191 samples).  Placement re-tuned to --seed 3 (clk48 closes with the
    // now-live top 3 count bits).  PROTOCOL-TRANSPARENT — no opcode change; the bump
    // just lets `ping`/status confirm the fixed netlist is the one deployed.
    // GATEWARE_VERSION 14 = v13 + a LUT-reduction pass (i2c_target bus-recovery
    // watchdog -> power-of-two threshold; the shallow OP_LA_START `la_capture` gated
    // out of v2 via engine_block HAS_WIDE_LA=0).  PROTOCOL-TRANSPARENT — no opcode or
    // behaviour change; the bump is only so `ping`/the cloud can tell the reduced
    // netlist (79% LC, all seeds place) is the one deployed (docs/ice40-lut-optimization.md).
    // A single-48-MHz-fabric experiment on top of this is preserved on the
    // `single-48-experiment` branch (sim-verified but timing-blocked ~39 MHz — see
    // docs/ice40-48mhz-migration.md).  v13 = v12 (faster ADC ~400 kS/s + 6-byte
    // START_MEASURE) plus:
    // the DAC8551 sequencer now runs on clk48 (48 MHz) instead of clk (24 MHz), so
    // the DAC update rate doubles (~905 kS/s) for smoother output — see
    // docs/ice40-48mhz-migration.md.  Firmware must scale the DAC divider maths to a
    // 48 MHz DAC clock (DAC_CLK_HZ) and, for MEASURE, dac_div = 2*cap_div - K (the
    // ADC is still on the 24 MHz clk).  v12 = v11 (unified ADC+LA capture + 48 MHz
    // DDR PSRAM drain) + the ADC CONV_CYCLES/floor speedup + 6-byte measure dividers.
    // The correlated/I2C-LA capture path is retired: i2c_la_cap_we/wdata are left
    // open and i2c_la_start_aux tied 0.  cap_raddr open, cap_rdata 8'h00 (v2 reads
    // capture data back from PSRAM).
    wire [7:0] led_ctrl;
    wire       i2c_la_busy;

    // FPGA_FEATURES byte: which optional block THIS image carries (they are mutually
    // exclusive across the two images, which the firmware swaps by reflashing).  The firmware reads it to advertise capabilities
    // per running image (closed-loop vs deep-replay), not by version.
`ifdef USE_DEEP_REPLAY
    localparam [7:0] IMG_FEATURES = 8'h6A;   // deep-DAC-PSRAM-replay + JTAG master (v61) + bus masters (v65); SWIM out (v65); hard timing (v70)
`elsif USE_EMULATION
    localparam [7:0] IMG_FEATURES = 8'h44;   // sensor emulation (v54); no bus masters (v65); hard timing (v70)
`else
    localparam [7:0] IMG_FEATURES = 8'h69;   // closed-loop DAC control + JTAG master (v61) + bus masters (v65); hard timing (v70)
`endif
`ifdef SYNTHESIS
    wire mcu_strobe_i = mcu_strobe;
`else
    wire mcu_strobe_i = (mcu_strobe === 1'b1);   // benches that leave the pin unconnected
`endif
    wire strobe_edge_sel, strobe_edge_hit;   // v71: BUSY shows the edge latch (see the busy assign)
    engine_block #(.N(14), .GATEWARE_VERSION(8'd80), .FEATURES(IMG_FEATURES)) engines_i (
        .clk(clk), .rst(rst),
        .sck(sck), .mosi(mosi), .miso(miso), .csn(csn),
        .la(la), .mcu_strobe(mcu_strobe_i), .la_half(la48_b),
        .led_ctrl(led_ctrl),
        .i2c_la_busy(i2c_la_busy),
        .strobe_edge_sel(strobe_edge_sel), .strobe_edge_hit(strobe_edge_hit),
        .wave_rclk(clk48), .wave_raddr(wave_raddr), .wave_rdata(wave_rdata),
        .dac_start(dac_start), .dac_stop(dac_stop_pulse),
        .dac_cotrig(dac_cotrig),
        .dac_period(dac_period), .dac_divider(dac_divider), .dac_running(dac_running),
        .dac_psram_mode(dac_psram_mode), .dac_psram_base(dac_psram_base), .dac_psram_len(dac_psram_len),
        .stop_after_stb(stop_after_stb), .stop_after_cfg(stop_after_cfg),
        .dac_ctrl(dac_ctrl), .dac_sclk24(dac_sclk24), .lines_low(lines_low),
        .dac_wr_stb(dac_wr_stb), .dac_wr_cfg(dac_wr_cfg),
        .dac_loop_mode(dac_loop_mode),
        .loop_arm_stb(loop_arm_stb),     .loop_arm_cfg(loop_arm_cfg),
        .loop_src_stb(loop_src_stb),     .loop_src_cfg(loop_src_cfg),
        .adc_decim_stb(adc_decim_stb),
        .loop_inmap_stb(loop_inmap_stb), .loop_inmap_cfg(loop_inmap_cfg),
        .loop_tripped(loop_tlm_clk[32]),
        .cap_start(cap_start), .cap_count(cap_count), .cap_divider(cap_divider), .adc_rate_stb(adc_rate_stb),
        .adc_cap_base(adc_cap_base),
        .cap_test_ramp(cap_test_ramp), .psram_cs_force(psram_cs_force),
        .trig_ch(trig_ch), .trig_en(trig_en), .trig_edge(trig_edge), .trig_pol(trig_pol), .trig_pre(trig_pre),
        .trig_wait(trig_wait), .trig_fired(trig_fired),
        .cap_busy(cap_busy_w),
        .cap_done(cap_done_r),
        .cap_overflow(cap_overflow_r),
        .adc_dbg_sample(adc_sample),   // live 24 MHz ADC sample -> ADC_PROBE direct read
        .dac_loop_v_dbg(loop_tlm_clk[15:0]),   // the loop's DAC output -> DAC_PROBE
        .cap_crc(cap_crc), .cap_crc_rd_la(cap_crc_rd_la),
        .dac_loop_in_dbg(loop_tlm_clk[31:16]), // the loop's INPUT -> DAC_LOOP_IN_PROBE
        .la_cap_start(la_cap_start), .la_cap_count(la_cap_count),
        .la_cap_divider(la_cap_divider), .la_sample(la_sample), .la_levels(la_levels)
    );

    // BUSY (active low): any capture in flight or LA busy.  v71: while STROBE_EDGE's bit 6 is set (a
    // fault set armed on an edge), BUSY is the edge latch instead: high once it fired.
    assign busy = strobe_edge_sel ? strobe_edge_hit : ~(cap_busy_w | i2c_la_busy | la_busy);

    // ---- Status LEDs on the iCE40 dedicated RGB-driver pads (SB_RGBA_DRV) ----
    localparam [7:0] LED_DUTY = 8'd8;         // ~3% duty — dim
    reg  [7:0] pwm_cnt = 8'd0;
    always @(posedge clk) pwm_cnt <= pwm_cnt + 8'd1;
    wire dim = (pwm_cnt < LED_DUTY);
    wire green_on  = led_ctrl[0] & dim;
    wire yellow_on = led_ctrl[1] & dim;
    wire red_on    = led_ctrl[2] & dim;

    SB_RGBA_DRV #(
        .CURRENT_MODE("0b1"),
        .RGB0_CURRENT("0b000001"),
        .RGB1_CURRENT("0b000001"),
        .RGB2_CURRENT("0b000001")
    ) rgb_drv (
        .CURREN  (1'b1),
        .RGBLEDEN(1'b1),
        .RGB0PWM (green_on),
        .RGB1PWM (yellow_on),
        .RGB2PWM (red_on),
        .RGB0    (led_g),
        .RGB1    (led_b),
        .RGB2    (led_r)
    );
endmodule
