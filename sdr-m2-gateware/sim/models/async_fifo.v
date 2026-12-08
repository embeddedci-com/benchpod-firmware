// Dual-clock FIFO for the testbenches (stands in for LiteX's stream.ClockDomainCrossing).
// First-word-fall-through, Gray-coded pointers through two flops each way.
`timescale 1ps / 1ps
`default_nettype none

module async_fifo #(
    parameter integer W = 64,
    parameter integer AW = 4           // depth 2**AW
) (
    input  wire         wclk,
    input  wire         wrst,
    input  wire [W-1:0] wdata,
    input  wire         wvalid,
    output wire         wready,

    input  wire         rclk,
    input  wire         rrst,
    output wire [W-1:0] rdata,
    output wire         rvalid,
    input  wire         rready
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    reg [AW:0] wptr = 0, rptr = 0;
    reg [AW:0] wg_r1 = 0, wg_r2 = 0;   // write pointer (gray) in rclk
    reg [AW:0] rg_w1 = 0, rg_w2 = 0;   // read pointer (gray) in wclk

    function [AW:0] b2g(input [AW:0] b); b2g = b ^ (b >> 1); endfunction
    function [AW:0] g2b(input [AW:0] g);
        integer k;
        begin
            g2b[AW] = g[AW];
            for (k = AW - 1; k >= 0; k = k - 1) g2b[k] = g2b[k+1] ^ g[k];
        end
    endfunction

    wire [AW:0] rp_w = g2b(rg_w2);
    wire [AW:0] wp_r = g2b(wg_r2);
    wire [AW:0] fill = wptr - rp_w;
    assign wready = fill != (1 << AW);
    assign rvalid = wp_r != rptr;
    assign rdata  = mem[rptr[AW-1:0]];

    always @(posedge wclk) begin
        rg_w1 <= b2g(rptr); rg_w2 <= rg_w1;
        if (wrst) wptr <= 0;
        else if (wvalid && wready) begin
            mem[wptr[AW-1:0]] <= wdata;
            wptr <= wptr + 1'b1;
        end
    end
    always @(posedge rclk) begin
        wg_r1 <= b2g(wptr); wg_r2 <= wg_r1;
        if (rrst) rptr <= 0;
        else if (rvalid && rready) rptr <= rptr + 1'b1;
    end
endmodule

`default_nettype wire
