// ============================================================================
// la_bank.v — Logic-Analyzer GPIO bank for the bench-pod iCE40 gateware.
//
// Owns the N bidirectional LA channels (LA1..LAN, wired in vbench_pod.pcf; N=14)
// and muxes
// the drivers onto them with fixed priority  swd > stepper > emu > uart > static :
//
//   static   per-channel {out,oe} latches set by the GPIO_SET command
//            (default oe=0 → high-Z).  This is the plain "drive a pin
//            high/low/high-Z" path.
//   emu      (v54, emulation image) the emulated sensors' pins, one driver per channel
//            chosen by the firmware's pin map (EMU_PINMAP): an I2C bus line as an
//            OPEN-DRAIN output (only ever pulled low or released, never driven high;
//            the bus needs pull-ups), a data-ready output, the SPI target's MISO or
//            UART2 TX (push-pull).  Inputs (SCL, CS, SCK, MOSI, UART2 RX) are read
//            through la_in.  Until v53 the single I2C target and UART2 TX had their
//            own columns here.
//   uart     while a UART proxy is armed, uart_engine owns the TX channel as a
//            normal PUSH-PULL output (idle high); the RX channel is read-only
//            (sampled via la_in).
//   stepper  while a step train runs, stepper_engine owns ONE channel and
//            drives the pulse train onto it (oe forced high).
//   swd      while a SWD session is armed, swd_engine owns two channels
//            (SWCLK / SWDIO); SWDIO is bidirectional so its oe is driven by the
//            engine (released during turnaround).  (nRESET is the pod's own pin on
//            v3, not an LA channel; its LA driver was removed in v37.)  In SPI mode
//            (v44) the same two slots carry SCK and MOSI, and a third slot drives
//            CS push-pull (swd_cs_*); MISO is read-only (sampled via la_in).
//
// Each channel is a single SB_IO in PIN_TYPE 6'b1101_01 = REGISTERED output and REGISTERED
// output enable (both flops in the IO cell, on the rising clk edge) + simple input (D_IN_0), so
// every channel can be driven, released to high-Z, or read back (needed for SWDIO sampling).
// tools/check_la_pads.py fails the build if a pad here is anything else.
//
// Why registered (v64): up to v63 both were combinational (PIN_TYPE 6'b1010_01), so the pad
// followed the eff_out / eff_oe cones below straight out of the fabric.  When a channel changed
// hands (a step train ending, a UART closing, a GPIO_SET), the two cones settled at different,
// placement-dependent times, and in between the pad could drive a level no owner asked for: a
// few-ns pulse on the DUT's line.  On the bench's floating LA9 (v63 emu seeds 6 and 52, loop seed
// 38) it lasted ~55 us and doubled the edges of every step, and no timing gate saw it, because a
// combinational pad path has no capture register to time.  Now the pad changes only on a clock
// edge, value and enable together, and nextpnr times the cones as ordinary clk paths.  Every LA
// output reaches the pin 1 clk (41.7 ns) later than the engine state that drives it; the SPI, SWD,
// JTAG, I2C and SWIM masters read their input through one flop instead of two (swd_engine), so
// their read points stay where they were relative to the pins.  The SPI target (<= 2 MHz), the
// I2C targets, the UART, DE, the stepper and GPIO only move 41.7 ns later.
//
// Channels here are 0-based (0..N-1).  The firmware exposes them to the host as
// 1-based LA channel indices (LA1..LAN) and maps 1→0 on the wire.
// ============================================================================

module la_bank #(
    parameter N = 12
)(
    input  wire              clk,
    input  wire              rst,

    // ---- static control (GPIO_SET) ----
    input  wire              set_stb,    // 1-cycle strobe
    input  wire [3:0]        set_ch,     // 0..N-1
    input  wire [1:0]        set_mode,   // 0=low, 1=high, 2=high-Z

    // ---- emulated sensors (v54, emulation image): per channel, the pin map's driver ----
    // (I2C open drain, data ready, the SPI target's MISO, UART2 TX; see emu_pins in
    // engine_block).  Replaces the v24..v53 single-I2C and UART2 columns; all 0 in the loop
    // and deep images, so it synthesises away there.
    input  wire [N-1:0]      emu_on,
    input  wire [N-1:0]      emu_out,
    input  wire [N-1:0]      emu_oe,

    // ---- uart override (push-pull TX) ----
    input  wire              uart_active,       // UART proxy armed
    input  wire [3:0]        uart_tx_ch,
    input  wire              uart_tx_val,       // TX line level (idle high)
    input  wire              uart_tx_od,        // v57: half duplex: drive low for 0, release for 1
    input  wire              uart_de_on,        // v58: the UART drives an RS-485 DE pin
    input  wire [3:0]        uart_de_ch,
    input  wire              uart_de_val,

    // ---- stepper override ----
    input  wire              step_active,
    input  wire [3:0]        step_ch,
    input  wire              step_val,

    // ---- swd override ----
    input  wire              swd_active,
    input  wire [3:0]        swd_clk_ch,
    input  wire              swd_clk_val,
    input  wire              swd_clk_oe,        // 0 = released (I2C master SCL, v55)
    input  wire [3:0]        swd_dio_ch,
    input  wire              swd_dio_val,
    input  wire              swd_dio_oe,
    input  wire              swd_cs_active,     // SPI CS or JTAG TMS
    input  wire              swd_cs_spi,        // SPI CS only
    input  wire [3:0]        swd_cs_ch,
    input  wire              swd_cs_val,

    // ---- physical pins + readback ----
    inout  wire [N-1:0]      la,
    output wire [N-1:0]      la_in
);

    // ---- static per-channel latches (GPIO_SET target) ----
    // Power-up initialisers (loaded from the bitstream at configuration) force
    // every channel to high-Z (output-enable low) the instant the FPGA boots —
    // before the reset sequence even runs — so the LA pins NEVER drive a DUT
    // until the host explicitly commands GPIO_SET / a stepper / SWD / I2C.  The
    // SB_IO instances below also disable internal pull-ups, so high-Z is a true
    // float.  The reset branch keeps them high-Z across any later reset.
    reg [N-1:0] s_out = {N{1'b0}};
    reg [N-1:0] s_oe  = {N{1'b0}};   // all high-Z (OE low) at power-up

    always @(posedge clk) begin
        if (rst) begin
            s_out <= {N{1'b0}};
            s_oe  <= {N{1'b0}};   // all high-Z at boot
        end else if (set_stb && set_ch < N) begin
            case (set_mode)
                2'd0: begin s_out[set_ch] <= 1'b0; s_oe[set_ch] <= 1'b1; end // low
                2'd1: begin s_out[set_ch] <= 1'b1; s_oe[set_ch] <= 1'b1; end // high
                default: begin               s_oe[set_ch] <= 1'b0; end       // high-Z
            endcase
        end
    end

    // ---- effective output/oe after mux (swd > stepper > emu > uart > static) ----
    // Each override can target ANY channel, chosen at runtime by a
    // 4-bit channel index.  The original form did a per-channel indexed WRITE
    // (`eff_out[uart_tx_ch] = ...`) inside a priority if-chain, which synthesises to
    // a 4-bit magnitude-compare of every driver's channel against every one of the
    // N bit positions (≈6 comparators × N bits).  Instead decode each driver's
    // target channel ONCE into an N-bit one-hot mask and drive the per-channel
    // priority mux from the masks — same priority, same `ch < N` guard, fewer LUTs
    // (this bank is almost pure combinational logic, so the LUTs it saves are LCs).
    // Formally equivalent to the old if-chain (200k-vector cross-check + logic proof).
    function [N-1:0] onehot;   // (en && ch<N) ? (1<<ch) : 0
        input en; input [3:0] ch;
        onehot = (en && ch < N) ? ({{(N-1){1'b0}}, 1'b1} << ch) : {N{1'b0}};
    endfunction
    // uart: push-pull TX (idle high), or (v57 half duplex) open drain: 0 drives low, 1 releases
    // the line to the pull-up, so the DUT may drive the same wire between frames.
    wire [N-1:0] m_uart = onehot(uart_active, uart_tx_ch);
    // v58: the UART's DE pin, push-pull, just under its TX (the firmware never puts both on one pin)
    wire [N-1:0] m_ude  = onehot(uart_de_on, uart_de_ch);
    wire [N-1:0] m_step = onehot(step_active, step_ch);
    wire [N-1:0] m_swdc = onehot(swd_active,  swd_clk_ch);
    wire [N-1:0] m_swdd = onehot(swd_active,  swd_dio_ch);
    wire [N-1:0] m_swds = onehot(swd_cs_active, swd_cs_ch);

    wire [N-1:0] eff_out, eff_oe;
    // SB_IO registers data and OE together. Preload inactive CS for one clk
    // before enabling the driver. On release keep the last level while OE
    // falls, including a disarm with CS still asserted. Remember the actual
    // pad so a re-arm on another channel cannot inherit its enable. JTAG
    // uses the same mux for TMS and must drive from its first cycle.
    reg [N-1:0] prev_spi_cs = 0;
    reg prev_cs_val = 1'b1;
    always @(posedge clk) begin
        prev_spi_cs <= rst ? 0 : onehot(swd_cs_spi, swd_cs_ch);
        prev_cs_val <= swd_cs_val;
    end

    genvar c;
    generate for (c = 0; c < N; c = c + 1) begin : g_mux
        // priority (high→low): swd_dio > swd_clk > spi cs > step > emu > uart TX > uart DE > static.
        // Defense in depth only: the firmware's pin claims (la_pins) give each channel one owner,
        // so two of these never want the same pin.  If they did, the higher one wins the pad and the
        // lower one is silently not driven: an emulated sensor over the UART, the UART's TX over its
        // own DE (uart_proxy_start refuses a DE on rx or tx, BP0022).
        assign eff_out[c] = m_swdd[c] ? swd_dio_val  :
                            m_swdc[c] ? swd_clk_val  :
                            m_swds[c] ? swd_cs_val   :
                            prev_spi_cs[c] ? prev_cs_val :
                            m_step[c] ? step_val     :
                            emu_on[c] ? emu_out[c]   :
                            m_uart[c] ? (uart_tx_val & ~uart_tx_od) :
                            m_ude[c]  ? uart_de_val  : s_out[c];
        assign eff_oe [c] = m_swdd[c] ? swd_dio_oe   :
                            m_swdc[c] ? swd_clk_oe   :
                            m_swds[c] ? (~swd_cs_spi | prev_spi_cs[c]) :
                            prev_spi_cs[c] ? 1'b0 :
                            m_step[c] ? 1'b1         :
                            emu_on[c] ? emu_oe[c]    :
                            m_uart[c] ? (~uart_tx_val | ~uart_tx_od) :
                            m_ude[c]  ? 1'b1         : s_oe[c];
    end endgenerate

    // ---- bidirectional IO buffers ----
    genvar i;
    generate
        for (i = 0; i < N; i = i + 1) begin : g_io
            SB_IO #(
                .PIN_TYPE(6'b1101_01),   // registered output + registered OE + simple input
                .PULLUP  (1'b0)
            ) io_i (
                .PACKAGE_PIN  (la[i]),
                .OUTPUT_CLK   (clk),
                .OUTPUT_ENABLE(eff_oe[i]),
                .D_OUT_0      (eff_out[i]),
                .D_IN_0       (la_in[i])
            );
        end
    endgenerate

endmodule
