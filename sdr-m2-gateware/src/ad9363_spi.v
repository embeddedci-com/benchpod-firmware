// SPI master for the AD9363 (4-wire: CS_N, CLK, DI = FPGA out, DO = FPGA in).
//
// One transfer moves 1..32 bits, MSB first. hold_cs keeps CS_N low after the transfer so that
// software can chain words into one AD936x access (16-bit instruction + 1..8 data bytes).
// SCLK = clk / (2 * (div + 1)). CPOL/CPHA are runtime settings; ADI's drivers use mode 1
// (CPOL 0, CPHA 1) for the AD936x. Dividers below 4 count as 4.
// Before the first edge CS_N is low for at least one half period, and after the last edge it
// stays low for one half period before rising (when hold_cs is 0).

`default_nettype none

module ad9363_spi (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  div,
    input  wire        cpol,
    input  wire        cpha,

    input  wire        start,        // pulse; ignored while busy
    input  wire [5:0]  nbits,        // 1..32
    input  wire        hold_cs,
    input  wire [31:0] wdata,        // left-aligned: bit 31 goes out first
    output reg  [31:0] rdata,        // right-aligned: last bit in at bit 0
    output wire        busy,

    output reg         spi_cs_n,
    output reg         spi_clk,
    output reg         spi_mosi,
    input  wire        spi_miso
);

    localparam S_IDLE = 2'd0, S_LEAD = 2'd1, S_SHIFT = 2'd2, S_TRAIL = 2'd3;

    reg  [1:0]  st;
    reg  [7:0]  cnt;
    reg  [5:0]  edges_left;   // half periods left in S_SHIFT
    reg  [31:0] sh;
    reg         hold;

    // At 125 MHz the shortest half-period leaves (5 - 2) * 8 ns
    // for the complete SCLK-to-MISO round trip before first capture.
    wire [7:0] d = (div < 8'd4) ? 8'd4 : div;
    (* ASYNC_REG = "TRUE" *) reg [1:0] miso_sync = 2'b00;
    always @(posedge clk)
        miso_sync <= {miso_sync[0], spi_miso};

    wire tick = (cnt == 8'd0);

    assign busy = (st != S_IDLE);

    always @(posedge clk) begin
        if (rst) begin
            st       <= S_IDLE;
            spi_cs_n <= 1'b1;
            spi_clk  <= 1'b0;
            spi_mosi <= 1'b0;
            cnt      <= 8'd0;
        end else begin
            cnt <= tick ? d : cnt - 8'd1;
            case (st)
            S_IDLE: begin
                if (spi_cs_n)
                    spi_clk <= cpol;
                if (start) begin
                    sh         <= wdata;
                    hold       <= hold_cs;
                    edges_left <= {nbits[4:0], 1'b0};       // 2 * nbits; 32 -> 0, counts 64
                    spi_cs_n   <= 1'b0;
                    spi_clk    <= cpol;
                    if (!cpha) spi_mosi <= wdata[31];
                    cnt        <= d;
                    st         <= S_LEAD;
                end
            end
            S_LEAD: if (tick) st <= S_SHIFT;
            S_SHIFT: if (tick) begin
                spi_clk <= ~spi_clk;
                // leading edge: spi_clk == cpol before the toggle
                if ((spi_clk == cpol) ^ cpha) begin
                    // sample edge (leading for CPHA 0, trailing for CPHA 1)
                    rdata <= {rdata[30:0], miso_sync[1]};
                    if (!cpha) sh <= {sh[30:0], 1'b0};
                end else begin
                    // drive edge
                    if (cpha) begin
                        spi_mosi <= sh[31];
                        sh       <= {sh[30:0], 1'b0};
                    end else begin
                        spi_mosi <= sh[31];
                    end
                end
                edges_left <= edges_left - 6'd1;
                if (edges_left == 6'd1) st <= S_TRAIL;
            end
            S_TRAIL: if (tick) begin
                if (!hold) spi_cs_n <= 1'b1;
                st <= S_IDLE;
            end
            endcase
        end
    end

endmodule

`default_nettype wire
