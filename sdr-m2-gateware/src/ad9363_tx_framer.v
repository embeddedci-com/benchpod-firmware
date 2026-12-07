// AD9363 CMOS DDR transmit framer.
//
// Consumes one 64-bit word every second DATA_CLK cycle in both modes and drives two 12-bit words
// per cycle (w0 in the high half of DATA_CLK, w1 in the low half):
//   word = {Q_b, I_b, Q_a, I_a}, 16 bits each, 12-bit two's complement in bits 11:0.
//   1R1T: a and b are consecutive samples of channel 0. TX_FRAME 1 0 1 0 (high on I).
//   2R2T: a is channel 0, b is channel 1.               TX_FRAME 1 1 0 0 (high for the first pair).
// When no word is available at the start of a pair of cycles, zeros go out and underflow pulses.

`default_nettype none

module ad9363_tx_framer (
    input  wire        clk,
    input  wire        rst,
    input  wire        r2,          // 0: 1R1T, 1: 2R2T
    input  wire        en,

    input  wire [63:0] data,
    input  wire        data_valid,
    output wire        data_ready,

    output reg  [11:0] w0,
    output reg  [11:0] w1,
    output reg         f0,
    output reg         f1,
    output reg         underflow
);

    reg        phase;
    reg [23:0] second;   // {Q_b, I_b} kept for the second cycle

    assign data_ready = en & ~phase;

    always @(posedge clk) begin
        underflow <= 1'b0;
        if (rst || !en) begin
            phase <= 1'b0;
            w0 <= 12'd0; w1 <= 12'd0;
            f0 <= 1'b0;  f1 <= 1'b0;
        end else begin
            phase <= ~phase;
            if (!phase) begin
                f0 <= 1'b1;
                f1 <= r2;
                if (data_valid) begin
                    w0     <= data[11:0];
                    w1     <= data[27:16];
                    second <= {data[59:48], data[43:32]};
                end else begin
                    w0        <= 12'd0;
                    w1        <= 12'd0;
                    second    <= 24'd0;
                    underflow <= 1'b1;
                end
            end else begin
                w0 <= second[11:0];
                w1 <= second[23:12];
                f0 <= ~r2;
                f1 <= 1'b0;
            end
        end
    end

endmodule

`default_nettype wire
