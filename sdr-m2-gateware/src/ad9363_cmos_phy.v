// AD9363 data port, CMOS dual port full duplex, DDR, 12 bits each way (7-series HR bank).
//
//   P0 (RX, in) : AD9363 -> FPGA, launched on both DATA_CLK edges.
//   P1 (TX, out): FPGA -> AD9363, sampled by the AD9363 on both FB_CLK edges.
//
// Clock (CLK_BUF = "BUFG", the default): clk = DATA_CLK -> IBUF -> IDELAYE2 (FIXED, CLK_DLY_TAPS)
// -> BUFG. The fixed delay moves the RX sampling point into the eye with the AD9363 RX delays (reg
// 0x006) at their defaults: without it the BUFG path (about 1.4 ns) is shorter than tDDRX max + the
// data path, and static timing failed setup by about 0.9 ns. Each word is captured by the edge that
// launched it.
// A second, undelayed BUFG for the TX ODDRs (to make FB_CLK lag P1) does not route: once the IBUF
// drives the IDELAY, its dedicated path to a BUFG is gone (Vivado 2026.2, Route 35-7 on the BUFG
// input). So TX stays edge aligned and needs the AD9363 FB_CLK delay (reg 0x007), see below.
// CLK_BUF = "BUFR": no clock delay (BUFR cannot take an IDELAY output).
//
// Receive: data and RX_FRAME -> IBUF ->
// IDELAYE2 (VAR_LOAD) -> IDDR (SAME_EDGE_PIPELINED). rx_w0 is the word captured on the rising edge,
// rx_w1 the one on the following falling edge (rx_w0 is the earlier one).
//
// Transmit: ODDR (SAME_EDGE) on clk. tx_w0 goes out in the high half of DATA_CLK, tx_w1 in the low
// half. FB_CLK is an ODDR copy of clk, so it leaves the FPGA edge aligned with P1 and TX_FRAME.
// The AD9363 needs tSTX >= 1 ns setup and tHTX >= 0 ns hold at FB_CLK (data sheet Rev. D, CMOS
// table). An edge-aligned FB_CLK gives about 0 ns setup, so the AD9363's own FB_CLK delay (reg
// 0x007 bits 7:4; ADI's dig_tune, device-tree "adi,tx-fb-clock-delay") must be set, as on the
// ADALM-Pluto. Default to write: 0x70 (7 steps), then tune. Inverting FB_CLK does not help: with
// DDR both edges carry a word.
// fb_clk_inv swaps D1/D2 of the FB_CLK ODDR. UG-570 says TX_FRAME (and ENABLE/TXNRX) are captured
// on FB_CLK rising edges, so the frame must start on the word FB_CLK's rising edge samples: keep 0
// (w0, launched by the DATA_CLK rising edge). 1 swaps I and Q; it is there for bring-up only.
//
// HR banks (all Artix-7 banks) have no ODELAYE2: output timing can only be moved with the AD9363
// delays (0x006/0x007). IDELAYE2 needs an IDELAYCTRL in the bank (top level, S7IDELAYCTRL).
//
// Delay programming: dly_clk is any free-running clock (the sys clock). dly_ld[i] loads dly_val
// into delay i (0..11 data, 12 RX_FRAME). dly_cnt returns the current tap values (5 bits each).

`default_nettype none

module ad9363_cmos_phy #(
    parameter         CLK_BUF       = "BUFG",   // "BUFG" or "BUFR"
    parameter integer CLK_DLY_TAPS  = 20,       // fixed DATA_CLK delay (BUFG only), 78 ps per tap
    parameter integer RX_DLY_INIT   = 0,        // IDELAY taps after configuration
    parameter real    REFCLK_MHZ    = 200.0
) (
    // pads
    input  wire        data_clk_pad,
    output wire        fb_clk_pad,
    input  wire        rx_frame_pad,
    input  wire [11:0] rx_data_pad,
    output wire        tx_frame_pad,
    output wire [11:0] tx_data_pad,

    // data-clock domain
    output wire        clk,
    output wire [11:0] rx_w0,
    output wire [11:0] rx_w1,
    output wire        rx_f0,
    output wire        rx_f1,
    input  wire [11:0] tx_w0,
    input  wire [11:0] tx_w1,
    input  wire        tx_f0,
    input  wire        tx_f1,
    input  wire        fb_clk_inv,
    input  wire        tx_oe,       // 0: P1 and TX_FRAME driven low (FB_CLK keeps running)

    // delay control (dly_clk domain)
    input  wire        dly_clk,
    input  wire [12:0] dly_ld,
    input  wire [4:0]  dly_val,
    output wire [64:0] dly_cnt
);

    // ------------------------------------------------------------------ clock
    wire data_clk_ibuf;
    IBUF i_clk_ibuf (.I(data_clk_pad), .O(data_clk_ibuf));

    generate
        if (CLK_BUF == "BUFR") begin : g_bufr
            // Regional buffer: lower insertion delay, reaches only bank 34's clock region.
            BUFR #(.BUFR_DIVIDE("BYPASS"), .SIM_DEVICE("7SERIES"))
                i_clk_buf (.I(data_clk_ibuf), .O(clk), .CE(1'b1), .CLR(1'b0));
        end else begin : g_bufg
            wire data_clk_dly;
            IDELAYE2 #(
                .CINVCTRL_SEL          ("FALSE"),
                .DELAY_SRC             ("IDATAIN"),
                .HIGH_PERFORMANCE_MODE ("TRUE"),
                .IDELAY_TYPE           ("FIXED"),
                .IDELAY_VALUE          (CLK_DLY_TAPS),
                .REFCLK_FREQUENCY      (REFCLK_MHZ),
                .PIPE_SEL              ("FALSE"),
                .SIGNAL_PATTERN        ("CLOCK")
            ) i_clk_idelay (
                .CE          (1'b0),
                .INC         (1'b0),
                .DATAIN      (1'b0),
                .LDPIPEEN    (1'b0),
                .CINVCTRL    (1'b0),
                .REGRST      (1'b0),
                .C           (1'b0),
                .IDATAIN     (data_clk_ibuf),
                .DATAOUT     (data_clk_dly),
                .LD          (1'b0),
                .CNTVALUEIN  (5'd0),
                .CNTVALUEOUT ()
            );
            BUFG i_clk_buf (.I(data_clk_dly), .O(clk));
        end
    endgenerate

    // ------------------------------------------------------------------ receive
    wire [12:0] rx_pad = {rx_frame_pad, rx_data_pad};
    wire [12:0] rx_q1, rx_q2;

    genvar i;
    generate
        for (i = 0; i < 13; i = i + 1) begin : g_rx
            wire ibuf_o, dly_o;
            IBUF i_ibuf (.I(rx_pad[i]), .O(ibuf_o));

            IDELAYE2 #(
                .CINVCTRL_SEL          ("FALSE"),
                .DELAY_SRC             ("IDATAIN"),
                .HIGH_PERFORMANCE_MODE ("FALSE"),
                .IDELAY_TYPE           ("VAR_LOAD"),
                .IDELAY_VALUE          (RX_DLY_INIT),
                .REFCLK_FREQUENCY      (REFCLK_MHZ),
                .PIPE_SEL              ("FALSE"),
                .SIGNAL_PATTERN        ("DATA")
            ) i_idelay (
                .CE          (1'b0),
                .INC         (1'b0),
                .DATAIN      (1'b0),
                .LDPIPEEN    (1'b0),
                .CINVCTRL    (1'b0),
                .REGRST      (1'b0),
                .C           (dly_clk),
                .IDATAIN     (ibuf_o),
                .DATAOUT     (dly_o),
                .LD          (dly_ld[i]),
                .CNTVALUEIN  (dly_val),
                .CNTVALUEOUT (dly_cnt[i*5 +: 5])
            );

            IDDR #(
                .DDR_CLK_EDGE ("SAME_EDGE_PIPELINED"),
                .INIT_Q1      (1'b0),
                .INIT_Q2      (1'b0),
                .SRTYPE       ("ASYNC")
            ) i_iddr (
                .C  (clk),
                .CE (1'b1),
                .D  (dly_o),
                .R  (1'b0),
                .S  (1'b0),
                .Q1 (rx_q1[i]),
                .Q2 (rx_q2[i])
            );
        end
    endgenerate

    assign rx_w0 = rx_q1[11:0];
    assign rx_w1 = rx_q2[11:0];
    assign rx_f0 = rx_q1[12];
    assign rx_f1 = rx_q2[12];

    // ------------------------------------------------------------------ transmit
    wire [12:0] tx_d1 = tx_oe ? {tx_f0, tx_w0} : 13'd0;
    wire [12:0] tx_d2 = tx_oe ? {tx_f1, tx_w1} : 13'd0;
    wire [12:0] tx_pad;

    generate
        for (i = 0; i < 13; i = i + 1) begin : g_tx
            wire oddr_q;
            ODDR #(
                .DDR_CLK_EDGE ("SAME_EDGE"),
                .INIT         (1'b0),
                .SRTYPE       ("ASYNC")
            ) i_oddr (
                .C  (clk),
                .CE (1'b1),
                .D1 (tx_d1[i]),
                .D2 (tx_d2[i]),
                .R  (1'b0),
                .S  (1'b0),
                .Q  (oddr_q)
            );
            OBUF i_obuf (.I(oddr_q), .O(tx_pad[i]));
        end
    endgenerate

    assign tx_data_pad  = tx_pad[11:0];
    assign tx_frame_pad = tx_pad[12];

    // ------------------------------------------------------------------ FB_CLK
    wire fb_oddr_q;
    ODDR #(
        .DDR_CLK_EDGE ("SAME_EDGE"),
        .INIT         (1'b0),
        .SRTYPE       ("ASYNC")
    ) i_fb_oddr (
        .C  (clk),
        .CE (1'b1),
        .D1 (~fb_clk_inv),
        .D2 ( fb_clk_inv),
        .R  (1'b0),
        .S  (1'b0),
        .Q  (fb_oddr_q)
    );
    OBUF i_fb_obuf (.I(fb_oddr_q), .O(fb_clk_pad));

endmodule

`default_nettype wire
