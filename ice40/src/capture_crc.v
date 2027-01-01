// ============================================================================
// capture_crc.v — CRC-16 (CCITT: poly 0x1021, init 0xFFFF, MSB first) of each capture stream,
// over the bytes as they leave for the PSRAM (v80).
//
// The STM32 computes the same over what it reads back, so a byte that changed on the way to the
// PSRAM, in it or on the way back cannot pass as a sample.  `start` (every capture arm) begins
// both; they hold their value from the last byte of a capture to the next arm.
// One next-state function for both streams: the writer pops one byte per clk.
// ============================================================================
module capture_crc (
    input  wire        clk,
    input  wire        start,      // 1 clk: a byte popped on this edge is the old capture's
    input  wire        en,         // a byte leaves
    input  wire        sel,        // 0 = ADC stream, 1 = LA stream
    input  wire [7:0]  data,
    output reg  [15:0] crc_adc,
    output reg  [15:0] crc_la
);
    // The byte is registered first: the writer's FIFO read mux is a long path already.
    reg        en_q = 1'b0, sel_q;
    reg [7:0]  d_q;
    wire [15:0] c  = sel_q ? crc_la : crc_adc;
    wire [7:0]  x0 = c[15:8] ^ d_q;
    wire [7:0]  x  = x0 ^ {4'h0, x0[7:4]};
    wire [15:0] n  = {c[7:0], 8'h00} ^ {x[3:0], 12'h000} ^ {3'b000, x, 5'h00} ^ {8'h00, x};
    always @(posedge clk) begin
        en_q  <= en & ~start;
        sel_q <= sel;
        d_q   <= data;
        if (start) begin
            crc_adc <= 16'hFFFF;
            crc_la  <= 16'hFFFF;
        end else if (en_q) begin
            if (sel_q) crc_la <= n; else crc_adc <= n;
        end
    end
endmodule
