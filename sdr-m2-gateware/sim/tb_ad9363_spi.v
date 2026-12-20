// Testbench: ad9363_spi against a model of the AD936x SPI slave (4-wire).
//
// AD936x frame: 16-bit instruction {W/R#, NB[2:0], 2'b00, ADDR[9:0]} then NB+1 data bytes, MSB
// first. The slave samples SPI_DI on the edge the mode says and drives SPI_DO on the other one.
// Checked in all four CPOL/CPHA modes: a 3-byte write chained over two transfers (hold_cs), then a
// read back, and the CS_N lead/lag times.
`timescale 1ps / 1ps

module tb_ad9363_spi;

    reg clk = 1'b0;
    always #4000 clk = ~clk;   // 125 MHz

    reg        rst = 1'b1;
    reg [7:0]  div = 8'd0;  // deliberately below minimum
    reg        cpol = 1'b0, cpha = 1'b1;
    reg        start = 1'b0, hold_cs = 1'b0;
    reg [5:0]  nbits = 6'd0;
    reg [31:0] wdata = 32'd0;
    wire [31:0] rdata;
    wire       busy, cs_n, sclk, mosi;
    wire       miso;

    ad9363_spi dut (
        .clk (clk), .rst (rst), .div (div), .cpol (cpol), .cpha (cpha),
        .start (start), .nbits (nbits), .hold_cs (hold_cs), .wdata (wdata), .rdata (rdata),
        .busy (busy), .spi_cs_n (cs_n), .spi_clk (sclk), .spi_mosi (mosi), .spi_miso (miso)
    );

    // ------------------------------------------------------------ slave model
    reg [7:0]  regs [0:1023];
    reg [15:0] instr;
    integer    bitn;
    reg [7:0]  byte_in, byte_out;
    reg        miso_r = 1'b0;
    assign miso = cs_n ? 1'bz : miso_r;

    integer i;
    initial for (i = 0; i < 1024; i = i + 1) regs[i] = 8'h00;

    always @(negedge cs_n) begin
        bitn = 0;
        if (cpha == 1'b0) miso_r = 1'b0;
    end

    task sample_bit;
        reg [9:0] a;
        integer   nb, bi, k;
        begin
            if (bitn < 16)
                instr = {instr[14:0], mosi};
            else begin
                byte_in = {byte_in[6:0], mosi};
                if ((bitn - 16) % 8 == 7 && instr[15]) begin
                    a  = instr[9:0] - (bitn - 16) / 8;    // AD936x: address counts down
                    regs[a] = byte_in;
                end
            end
            bitn = bitn + 1;
        end
    endtask

    task drive_bit;
        reg [9:0] a;
        integer   k;
        begin
            if (bitn >= 16 && !instr[15]) begin
                a = instr[9:0] - (bitn - 16) / 8;
                k = 7 - (bitn - 16) % 8;
                miso_r = regs[a][k];
            end else
                miso_r = 1'b0;
        end
    endtask

    // sample edge: leading for CPHA 0, trailing for CPHA 1
    always @(sclk) if (!cs_n) begin
        if ((sclk != cpol) ^ cpha) sample_bit;
        else                       #22000 drive_bit;  // model a 22 ns total return delay
    end

    // timing: CS_N to first edge and last edge to CS_N
    realtime t_cs_fall, t_last_edge;
    real     min_lead = 1.0e9, min_lag = 1.0e9;
    reg      first_edge;
    always @(negedge cs_n) begin t_cs_fall = $realtime; first_edge = 1'b1; end
    always @(sclk) if (!cs_n) begin
        if (first_edge && $realtime - t_cs_fall < min_lead) min_lead = $realtime - t_cs_fall;
        if (!first_edge && $realtime - t_last_edge < (div < 4 ? 40000 : (div+1)*8000))
            $fatal(1, "unexpected half-period at div %0d", div);
        first_edge = 1'b0;
        t_last_edge = $realtime;
    end
    always @(posedge cs_n) if (!rst && $realtime - t_last_edge < min_lag) min_lag = $realtime - t_last_edge;

    // ------------------------------------------------------------ driver
    integer fails = 0;
    task xfer(input [5:0] n, input [31:0] d, input h);
        begin
            @(posedge clk);
            nbits <= n; wdata <= d; hold_cs <= h; start <= 1'b1;
            @(posedge clk); start <= 1'b0;
            @(posedge clk);
            while (busy) @(posedge clk);
        end
    endtask

    integer m;
    initial begin
        #20000 rst = 1'b0;
        for (m = 0; m < 12; m = m + 1) begin
            div = m < 4 ? 0 : m < 8 ? 4 : 7;
            cpol = m[1]; cpha = m[0];
            #20000;
            // write 3 bytes at 0x123 down: instr W, NB=2, addr 0x123; data A5 5A C3
            xfer(6'd24, {1'b1, 3'd2, 2'b00, 10'h123, 8'hA5, 8'h00}, 1'b1);
            xfer(6'd16, {16'h5AC3, 16'h0000}, 1'b0);
            if (regs[10'h123] !== 8'hA5 || regs[10'h122] !== 8'h5A || regs[10'h121] !== 8'hC3) begin
                $display("FAIL: mode %0d write: %h %h %h", m, regs[10'h123], regs[10'h122], regs[10'h121]);
                fails = fails + 1;
            end
            // read 2 bytes back from 0x123
            xfer(6'd32, {1'b0, 3'd1, 2'b00, 10'h123, 16'h0000}, 1'b0);
            if (rdata[15:0] !== 16'hA55A) begin
                $display("FAIL: mode %0d read: %h", m, rdata[15:0]);
                fails = fails + 1;
            end else
                $display("mode %0d (div %0d cpol %0d cpha %0d): write+read ok, rdata %h", m%4, div, cpol, cpha, rdata[15:0]);
            regs[10'h123] = 0; regs[10'h122] = 0; regs[10'h121] = 0;
        end
        $display("CS_N lead %0.0f ps, lag %0.0f ps (minimum half SCLK period = %0d ps)",
                 min_lead, min_lag, 40000);
        if (min_lead < 40000 || min_lag < 40000) begin
            $display("FAIL: CS_N lead/lag shorter than 40 ns");
            fails = fails + 1;
        end
        if (fails == 0) $display("PASS tb_ad9363_spi");
        else            $display("FAIL tb_ad9363_spi: %0d failures", fails);
        $finish;
    end

endmodule
