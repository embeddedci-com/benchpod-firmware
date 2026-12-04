// Minimal behavioural models of the 7-series primitives the AD9363 PHY uses, for iverilog.
// Only the modes and ports the PHY uses are modelled. Vivado uses its own UNISIM library.
`timescale 1ps / 1ps

module IBUF (input wire I, output wire O);
    assign O = I;
endmodule

module OBUF (input wire I, output wire O);
    assign O = I;
endmodule

module OBUFT (input wire I, input wire T, output wire O);
    assign O = T ? 1'bz : I;
endmodule

module IOBUF (input wire I, input wire T, output wire O, inout wire IO);
    assign IO = T ? 1'bz : I;
    assign O  = IO;
endmodule

// BUFG: 1.4 ns, the IBUF + BUFG + clock tree delay Vivado reported for DATA_CLK (2026-12-04), so
// the testbench sees the same capture point as the hardware (fabric routing is not modelled).
module BUFG (input wire I, output wire O);
    assign #1400 O = I;
endmodule

module BUFR #(parameter BUFR_DIVIDE = "BYPASS", parameter SIM_DEVICE = "7SERIES")
    (input wire I, input wire CE, input wire CLR, output wire O);
    assign O = I;
endmodule

module IDELAYCTRL (input wire REFCLK, input wire RST, output wire RDY);
    assign RDY = ~RST;
endmodule

// VAR_LOAD only: LD loads CNTVALUEIN on C. Delay = taps * 1 / (64 * REFCLK).
module IDELAYE2 #(
    parameter CINVCTRL_SEL = "FALSE", parameter DELAY_SRC = "IDATAIN",
    parameter HIGH_PERFORMANCE_MODE = "FALSE", parameter IDELAY_TYPE = "VAR_LOAD",
    parameter integer IDELAY_VALUE = 0, parameter real REFCLK_FREQUENCY = 200.0,
    parameter PIPE_SEL = "FALSE", parameter SIGNAL_PATTERN = "DATA"
) (
    input wire C, input wire CE, input wire INC, input wire LD, input wire LDPIPEEN,
    input wire CINVCTRL, input wire REGRST, input wire DATAIN, input wire IDATAIN,
    input wire [4:0] CNTVALUEIN, output wire [4:0] CNTVALUEOUT, output reg DATAOUT
);
    reg [4:0] taps = IDELAY_VALUE;
    real tap_ps;
    initial tap_ps = 1.0e6 / (64.0 * REFCLK_FREQUENCY);
    always @(posedge C) if (LD) taps <= CNTVALUEIN;
    assign CNTVALUEOUT = taps;
    always @(IDATAIN) DATAOUT <= #(taps * tap_ps) IDATAIN;
endmodule

// SAME_EDGE_PIPELINED: Q1 = data at rising edge n, Q2 = data at the falling edge after it,
// both presented at rising edge n+1.
module IDDR #(
    parameter DDR_CLK_EDGE = "SAME_EDGE_PIPELINED", parameter INIT_Q1 = 1'b0,
    parameter INIT_Q2 = 1'b0, parameter SRTYPE = "ASYNC"
) (
    input wire C, input wire CE, input wire D, input wire R, input wire S,
    output reg Q1, output reg Q2
);
    reg r, f;
    initial begin Q1 = INIT_Q1; Q2 = INIT_Q2; end
    always @(posedge C) r <= D;
    always @(negedge C) f <= D;
    always @(posedge C) begin
        Q1 <= r;
        Q2 <= f;
    end
endmodule

// SAME_EDGE: D1 and D2 taken at the rising edge; D1 out while C is high, D2 while C is low.
module ODDR #(
    parameter DDR_CLK_EDGE = "SAME_EDGE", parameter INIT = 1'b0, parameter SRTYPE = "ASYNC"
) (
    input wire C, input wire CE, input wire D1, input wire D2, input wire R, input wire S,
    output reg Q
);
    reg d2r;
    initial Q = INIT;
    always @(posedge C) begin
        Q   <= D1;
        d2r <= D2;
    end
    always @(negedge C) Q <= d2r;
endmodule
