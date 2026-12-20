// AD9363 data path: CMOS PHY, RX deframer, TX framer, negation, packing, PRBS, counters.
//
// Everything except the delay port runs on clk (DATA_CLK). Configuration inputs are quasi-static
// and are synchronised here (two flops); the counters are plain clk-domain registers, so the
// caller crosses them with a handshake (LiteX BusSynchronizer).
//
// Sample word (RX and TX, 64 bits): {Q_b, I_b, Q_a, I_a}, 16 bits each, 12-bit two's complement
// sign-extended (RX) or taken from bits 11:0 (TX). 1R1T: a, b = consecutive samples of channel 0.
// 2R2T: a = channel 0, b = channel 1. One word every second DATA_CLK cycle either way.
//
// Negation (RF balun polarity): rx_neg / tx_neg per channel, saturating (-2048 -> +2047).

`default_nettype none

module ad9363_core #(
    parameter CLK_BUF       = "BUFG",
    parameter integer CLK_DLY_TAPS = 20
) (
    // pads
    input  wire        data_clk_pad,
    output wire        fb_clk_pad,
    input  wire        rx_frame_pad,
    input  wire [11:0] rx_data_pad,
    output wire        tx_frame_pad,
    output wire [11:0] tx_data_pad,

    output wire        clk,
    input  wire        rst_async,     // any domain, held for at least a few DATA_CLK cycles

    // configuration (any domain, synchronised here)
    input  wire        cfg_r2,        // 0: 1R1T, 1: 2R2T
    input  wire [1:0]  cfg_rx_neg,    // per channel
    input  wire [1:0]  cfg_tx_neg,
    input  wire        cfg_fb_clk_inv,
    input  wire        cfg_tx_en,
    input  wire [1:0]  cfg_tx_src,    // 0: stream, 1: PRBS-15, 2: zeros
    input  wire        cfg_prbs_clr,

    // streams (clk domain)
    output reg  [63:0] rx_data,
    output reg         rx_valid,
    input  wire [63:0] tx_data,
    input  wire        tx_valid,
    output wire        tx_ready,

    // status (clk domain)
    output wire        rx_locked,
    output reg  [15:0] rx_frame_errs,
    output reg  [15:0] tx_underflows,
    output wire [31:0] prbs_errs,
    output wire [31:0] prbs_words,
    output wire        reset_active, // same synchronized release as the RX and TX paths
    output wire        r2_active,  // share the synchronized mode with timestamp logic

    // delays (dly_clk domain)
    input  wire        dly_clk,
    input  wire [12:0] dly_ld,
    input  wire [4:0]  dly_val,
    output wire [64:0] dly_cnt
);

    // ------------------------------------------------------------ synchronisers
    (* ASYNC_REG = "TRUE" *) reg [1:0] rst_s;
    always @(posedge clk or posedge rst_async)
        if (rst_async) rst_s <= 2'b11;
        else           rst_s <= {rst_s[0], 1'b0};
    wire rst = rst_s[1];
    assign reset_active = rst;

    localparam NCFG = 10;
    wire [NCFG-1:0] cfg_in = {cfg_prbs_clr, cfg_tx_src, cfg_tx_en, cfg_fb_clk_inv,
                              cfg_tx_neg, cfg_rx_neg, cfg_r2};
    (* ASYNC_REG = "TRUE" *) reg [NCFG-1:0] cfg_m, cfg_s;
    always @(posedge clk) begin
        cfg_m <= cfg_in;
        cfg_s <= cfg_m;
    end
    wire       r2       = cfg_s[0];
    assign r2_active = r2;
    wire [1:0] rx_neg   = cfg_s[2:1];
    wire [1:0] tx_neg   = cfg_s[4:3];
    wire       fb_inv   = cfg_s[5];
    wire       tx_en    = cfg_s[6];
    wire [1:0] tx_src   = cfg_s[8:7];
    wire       prbs_clr = cfg_s[9];

    // ------------------------------------------------------------ PHY
    wire [11:0] rx_w0, rx_w1, tx_w0, tx_w1;
    wire        rx_f0, rx_f1, tx_f0, tx_f1;

    ad9363_cmos_phy #(
        .CLK_BUF       (CLK_BUF),
        .CLK_DLY_TAPS  (CLK_DLY_TAPS)
    ) i_phy (
        .data_clk_pad (data_clk_pad),
        .fb_clk_pad   (fb_clk_pad),
        .rx_frame_pad (rx_frame_pad),
        .rx_data_pad  (rx_data_pad),
        .tx_frame_pad (tx_frame_pad),
        .tx_data_pad  (tx_data_pad),
        .clk          (clk),
        .rx_w0        (rx_w0),
        .rx_w1        (rx_w1),
        .rx_f0        (rx_f0),
        .rx_f1        (rx_f1),
        .tx_w0        (tx_w0),
        .tx_w1        (tx_w1),
        .tx_f0        (tx_f0),
        .tx_f1        (tx_f1),
        .fb_clk_inv   (fb_inv),
        .tx_oe        (tx_en),
        .dly_clk      (dly_clk),
        .dly_ld       (dly_ld),
        .dly_val      (dly_val),
        .dly_cnt      (dly_cnt)
    );

    // ------------------------------------------------------------ helpers
    function [11:0] neg12;
        input [11:0] x;
        input        en;
        begin
            if (!en)                 neg12 = x;
            else if (x == 12'h800)   neg12 = 12'h7ff;
            else                     neg12 = -x;
        end
    endfunction

    function [15:0] sx;
        input [11:0] x;
        sx = {{4{x[11]}}, x};
    endfunction

    // ------------------------------------------------------------ receive
    wire        d_valid, d_err;
    wire [11:0] d_i0, d_q0, d_i1, d_q1;

    ad9363_rx_deframer i_deframer (
        .clk       (clk),
        .rst       (rst),
        .r2        (r2),
        .w0        (rx_w0),
        .w1        (rx_w1),
        .f0        (rx_f0),
        .f1        (rx_f1),
        .valid     (d_valid),
        .i0        (d_i0),
        .q0        (d_q0),
        .i1        (d_i1),
        .q1        (d_q1),
        .locked    (rx_locked),
        .frame_err (d_err)
    );

    reg        half;     // 1R1T: first sample of the word is held
    reg [31:0] held;

    always @(posedge clk) begin
        rx_valid <= 1'b0;
        if (rst) begin
            half          <= 1'b0;
            rx_frame_errs <= 16'd0;
        end else begin
            if (d_err && rx_frame_errs != 16'hffff)
                rx_frame_errs <= rx_frame_errs + 16'd1;
            if (d_valid) begin
                if (r2) begin
                    rx_data  <= {sx(neg12(d_q1, rx_neg[1])), sx(neg12(d_i1, rx_neg[1])),
                                 sx(neg12(d_q0, rx_neg[0])), sx(neg12(d_i0, rx_neg[0]))};
                    rx_valid <= 1'b1;
                    half     <= 1'b0;
                end else if (!half) begin
                    held <= {sx(neg12(d_q0, rx_neg[0])), sx(neg12(d_i0, rx_neg[0]))};
                    half <= 1'b1;
                end else begin
                    rx_data  <= {sx(neg12(d_q0, rx_neg[0])), sx(neg12(d_i0, rx_neg[0])), held};
                    rx_valid <= 1'b1;
                    half     <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------ transmit
    // Channel b is channel 1 in 2R2T and channel 0 in 1R1T.
    wire        b_neg = r2 ? tx_neg[1] : tx_neg[0];
    wire [63:0] tx_n  = {4'd0, neg12(tx_data[59:48], b_neg),     4'd0, neg12(tx_data[43:32], b_neg),
                         4'd0, neg12(tx_data[27:16], tx_neg[0]), 4'd0, neg12(tx_data[11:0],  tx_neg[0])};

    wire        stream_ready;
    wire [11:0] f_w0, f_w1;
    wire        f_f0, f_f1, f_uf;

    ad9363_tx_framer i_framer (
        .clk        (clk),
        .rst        (rst),
        .r2         (r2),
        .en         (tx_en),
        .data       (tx_src == 2'd2 ? 64'd0 : tx_n),
        .data_valid (tx_src == 2'd2 ? 1'b1  : tx_valid),
        .data_ready (stream_ready),
        .w0         (f_w0),
        .w1         (f_w1),
        .f0         (f_f0),
        .f1         (f_f1),
        .underflow  (f_uf)
    );

    // PRBS mode: words straight from the generator, frame as the framer makes it.
    wire [11:0] g_w0, g_w1;
    assign tx_w0    = (tx_src == 2'd1) ? g_w0 : f_w0;
    assign tx_w1    = (tx_src == 2'd1) ? g_w1 : f_w1;
    assign tx_f0    = f_f0;
    assign tx_f1    = f_f1;
    assign tx_ready = stream_ready & (tx_src == 2'd0);

    always @(posedge clk) begin
        if (rst)
            tx_underflows <= 16'd0;
        else if (f_uf && tx_src == 2'd0 && tx_underflows != 16'hffff)
            tx_underflows <= tx_underflows + 16'd1;
    end

    ad9363_prbs i_prbs (
        .clk      (clk),
        .rst      (rst),
        .gen_w0   (g_w0),
        .gen_w1   (g_w1),
        .chk_w0   (rx_w0),
        .chk_w1   (rx_w1),
        .chk_clr  (prbs_clr),
        .err_cnt  (prbs_errs),
        .word_cnt (prbs_words)
    );

endmodule

`default_nettype wire
