// Measures a clock that may stop (DATA_CLK while the AD9363 is in reset) against the sys clock.
//
// A 16-bit Gray counter runs on mclk; sys samples it through two flops and, every GATE sys
// cycles, stores the difference: freq = count * f_sys / GATE. count is 0 when mclk is dead.

`default_nettype none

module clk_meter #(
    parameter integer GATE = 125000    // 1 ms at 125 MHz -> count in kHz
) (
    input  wire        mclk,
    input  wire        clk,
    output reg  [15:0] count
);

    reg [15:0] bin_m = 16'd0;
    reg [15:0] gray_m = 16'd0;
    always @(posedge mclk) begin
        bin_m  <= bin_m + 16'd1;
        gray_m <= (bin_m + 16'd1) ^ ((bin_m + 16'd1) >> 1);
    end

    (* ASYNC_REG = "TRUE" *) reg [15:0] g1 = 16'd0, g2 = 16'd0;
    always @(posedge clk) begin
        g1 <= gray_m;
        g2 <= g1;
    end

    function [15:0] g2b;
        input [15:0] g;
        integer k;
        begin
            g2b[15] = g[15];
            for (k = 14; k >= 0; k = k - 1)
                g2b[k] = g2b[k+1] ^ g[k];
        end
    endfunction

    reg [31:0] gate = 32'd0;
    reg [15:0] last = 16'd0;
    wire [15:0] now = g2b(g2);

    always @(posedge clk) begin
        if (gate == GATE - 1) begin
            gate  <= 32'd0;
            count <= now - last;
            last  <= now;
        end else begin
            gate <= gate + 32'd1;
        end
    end

endmodule

`default_nettype wire
