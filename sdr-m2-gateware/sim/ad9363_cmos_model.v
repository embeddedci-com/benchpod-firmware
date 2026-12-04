// Behavioural model of the AD9363 CMOS dual-port data interface (DDR, 12 bits each way).
//
// RX (P0): a word on every DATA_CLK edge, T_DDRX after the edge, with RX_FRAME.
//   rx_mode 0: counting samples (see sample_* below); 1: PRBS-15 words; 2: digital loopback
//   (the words received on P1 come back on P0, as the AD936x BIST loopback does).
// TX (P1): sampled on both FB_CLK edges. The model decodes frames from TX_FRAME rises and pushes
// the samples into tx_* registers with tx_strobe. It measures setup/hold of P1 and TX_FRAME
// against FB_CLK edges and keeps the worst margins (data sheet: tSTX >= 1 ns, tHTX >= 0 ns).
`timescale 1ps / 1ps

module ad9363_cmos_model #(
    parameter integer T_CLK  = 16276,   // DATA_CLK period, ps (61.44 MHz)
    parameter integer T_DDRX = 1000     // DATA_CLK edge to P0/RX_FRAME, ps (data sheet 0..1.5 ns)
) (
    input  wire [31:0] fb_dly_ps,       // the AD9363's internal FB_CLK delay (reg 0x007), ps
    input  wire        run,
    input  wire        r2,              // 0: 1R1T, 1: 2R2T
    input  wire        start_fall,      // first word of a frame on the falling edge
    input  wire        frame_pulse,     // RX_FRAME pulse mode (2R2T: 1 0 0 0)
    input  wire [1:0]  rx_mode,

    output reg         data_clk,
    output reg         rx_frame,
    output reg  [11:0] rx_data,

    input  wire        fb_clk,
    input  wire        tx_frame,
    input  wire [11:0] tx_data,

    output reg         tx_strobe,
    output reg  [11:0] tx_i0, tx_q0, tx_i1, tx_q1,
    output reg  [15:0] tx_frames
);

    // ---------------------------------------------------------------- sample generator
    function [11:0] sample;
        input integer n;
        input integer k;     // 0 I0, 1 Q0, 2 I1, 3 Q1
        begin
            case (k)
            0: sample = (n * 7  + 1) & 12'hfff;
            1: sample = (n * 13 + 5) & 12'hfff;
            2: sample = (n * 11 + 3) & 12'hfff;
            default: sample = (n * 17 + 9) & 12'hfff;
            endcase
        end
    endfunction

    // ---------------------------------------------------------------- DATA_CLK
    initial data_clk = 1'b0;
    always begin
        #(T_CLK / 2);
        if (run) data_clk = ~data_clk;
    end

    // ---------------------------------------------------------------- RX words
    integer      widx = 0;          // word index inside the stream
    reg   [14:0] prbs = 15'h1234;
    reg   [11:0] lb_q [0:15];       // loopback queue
    integer      lb_wr = 0, lb_rd = 0;
    integer      skip = 0;

    function [26:0] step12;
        input [14:0] s_in;
        reg   [14:0] s;
        reg   [11:0] w;
        reg          b;
        integer      j;
        begin
            s = s_in;
            for (j = 0; j < 12; j = j + 1) begin
                b = s[14] ^ s[13];
                s = {s[13:0], b};
                w = {w[10:0], b};
            end
            step12 = {s, w};
        end
    endfunction

    task next_word;
        integer fl, pos, n;
        reg [26:0] t;
        begin
            fl  = r2 ? 4 : 2;
            pos = widx % fl;
            n   = widx / fl;
            if (r2)
                rx_frame = frame_pulse ? (pos == 0) : (pos < 2);
            else
                rx_frame = (pos == 0);
            case (rx_mode)
            2'd0: rx_data = sample(n, r2 ? pos : pos);
            2'd1: begin
                t = step12(prbs);
                prbs = t[26:12];
                rx_data = t[11:0];
            end
            default: begin
                if (lb_rd != lb_wr) begin
                    rx_data = lb_q[lb_rd % 16];
                    lb_rd = lb_rd + 1;
                end else
                    rx_data = 12'd0;
            end
            endcase
            widx = widx + 1;
        end
    endtask

    initial begin
        rx_frame = 1'b0;
        rx_data  = 12'd0;
    end

    always @(data_clk) begin
        if (run) begin
            if (skip == 0 && start_fall && data_clk) begin
                // first edge is a rising one: idle it so the stream starts on a falling edge
                skip = 1;
            end else begin
                skip = 1;
                #(T_DDRX) next_word;
            end
        end
    end

    // ---------------------------------------------------------------- TX timing check
    // fb_s: FB_CLK after the chip's programmable delay; P1 is sampled on both of its edges.
    reg fb_s = 1'b0;
    always @(fb_clk) fb_s <= #(fb_dly_ps) fb_clk;

    realtime t_change = 0, t_edge = -1.0e9;
    real     min_setup = 1.0e9, min_hold = 1.0e9;
    integer  setup_viol = 0, hold_viol = 0;

    // hold: the first change after a sampling edge must not come in the same time step (tHTX 0)
    reg      edge_open = 1'b0;
    always @(tx_data or tx_frame) begin
        t_change = $realtime;
        if (edge_open) begin
            if ($realtime - t_edge < min_hold) min_hold = $realtime - t_edge;
            if ($realtime - t_edge < 1.0) hold_viol = hold_viol + 1;
            edge_open = 1'b0;
        end
    end

    // ---------------------------------------------------------------- TX decode
    reg  [11:0] w_prev;
    reg         f_prev = 1'b0;
    integer     tpos = -1;
    reg  [11:0] buf_ [0:3];

    initial begin
        tx_strobe = 1'b0;
        tx_frames = 16'd0;
    end

    always @(fb_s) begin
        if ($time > 0) begin
            if ($realtime - t_change < min_setup) min_setup = $realtime - t_change;
            if ($realtime - t_change < 1000.0) setup_viol = setup_viol + 1;
            t_edge = $realtime;
            edge_open = 1'b1;

            // loopback: every word sent comes back on P0
            lb_q[lb_wr % 16] = tx_data;
            lb_wr = lb_wr + 1;

            if (tx_frame && !f_prev) tpos = 0;
            if (tpos >= 0) begin
                buf_[tpos] = tx_data;
                tpos = tpos + 1;
                if (tpos == (r2 ? 4 : 2)) begin
                    tx_i0 = buf_[0]; tx_q0 = buf_[1];
                    tx_i1 = buf_[2]; tx_q1 = buf_[3];
                    tx_frames = tx_frames + 1;
                    tx_strobe = 1'b1;
                    #1 tx_strobe = 1'b0;
                    tpos = -1;
                end
            end
            f_prev = tx_frame;
        end
    end

endmodule
