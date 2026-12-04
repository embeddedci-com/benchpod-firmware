// AD9363 CMOS DDR receive deframer.
//
// Input: two 12-bit words per DATA_CLK cycle (w0 earlier, w1 later) and their RX_FRAME bits.
// Words alternate I, Q. RX_FRAME rises at the first word of a frame:
//   1R1T: I Q | I Q ...           frame 1 0 1 0
//   2R2T: I1 Q1 I2 Q2 | ...       frame 1 1 0 0 (50 % duty) or 1 0 0 0 (pulse mode)
// The frame may start on either DATA_CLK edge (it depends on the delays in the AD9363 and in the
// FPGA), so the deframer finds the edge from the RX_FRAME rise and re-pairs the words.
//
// Output: one sample set every cycle in 1R1T (ch0 only) and every second cycle in 2R2T (ch0 and
// ch1). frame_err pulses when RX_FRAME does not follow the selected mode.

`default_nettype none

module ad9363_rx_deframer (
    input  wire        clk,
    input  wire        rst,
    input  wire        r2,          // 0: 1R1T, 1: 2R2T

    input  wire [11:0] w0,
    input  wire [11:0] w1,
    input  wire        f0,
    input  wire        f1,

    output reg         valid,
    output reg  [11:0] i0,
    output reg  [11:0] q0,
    output reg  [11:0] i1,
    output reg  [11:0] q1,
    output reg         locked,      // a frame start has been seen
    output reg         frame_err
);

    reg  [11:0] pw1;
    reg         pf1;
    reg         ofs;                // 0: pair = {w0, w1}; 1: pair = {pw1, w0}

    wire start_w0 = f0 & ~pf1;
    wire start_w1 = f1 & ~f0;
    wire ofs_n    = start_w0 ? 1'b0 : (start_w1 ? 1'b1 : ofs);

    wire [11:0] a  = ofs_n ? pw1 : w0;
    wire [11:0] b  = ofs_n ? w0  : w1;
    wire        fa = ofs_n ? pf1 : f0;   // frame bit of the first word of the pair
    wire        fb = ofs_n ? f0  : f1;   // frame bit of the second word

    reg        have_ch0;
    reg        seen;
    reg        armed;       // a frame-start pair has been processed: errors count from here

    always @(posedge clk) begin
        pw1       <= w1;
        pf1       <= f1;
        valid     <= 1'b0;
        frame_err <= 1'b0;

        if (rst) begin
            ofs      <= 1'b0;
            have_ch0 <= 1'b0;
            locked   <= 1'b0;
            seen     <= 1'b0;
            armed    <= 1'b0;
        end else begin
            ofs <= ofs_n;
            if (start_w0 | start_w1)
                seen <= 1'b1;
            locked <= seen;

            if (seen) begin
                if (fa) armed <= 1'b1;
                if (!r2) begin
                    // 1R1T: every pair is I, Q with frame 1, 0.
                    i0    <= a;
                    q0    <= b;
                    valid <= 1'b1;
                    if ((!fa || fb) && armed)
                        frame_err <= 1'b1;
                end else begin
                    // 2R2T: the pair that carries the frame start is channel 0.
                    if (fa) begin
                        i0       <= a;
                        q0       <= b;
                        if (have_ch0)
                            frame_err <= 1'b1;   // two first halves in a row
                        have_ch0 <= 1'b1;
                    end else begin
                        i1       <= a;
                        q1       <= b;
                        if (have_ch0)
                            valid <= 1'b1;
                        else if (armed)
                            frame_err <= 1'b1;   // second half without a first
                        have_ch0 <= 1'b0;
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
