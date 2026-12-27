// ============================================================================
// tb_spi_target.v: the SPI target's status snapshot (v79): no DUT write goes missing unnoticed.
//
// The bench is the DUT (SCK at the fastest rate the target takes) and the firmware: it adds up the
// writes from the status alone, d = (count - last count) mod 256 plus 256 per wrap, and compares with
// its own 32-bit count of the bytes stored.
//   * 0..1100 writes between two status reads, with 32, 33, 255, 256, 257, 260, 511, 512, 767, 768
//   * a snapshot on every clk around the write that makes the count go round
//   * snapshots at random times inside transfers
//   * saturation at 3; "CS was low" for a pulse of one clk on and around the snapshot
//   * all of it again after a re-arm with another mode and other wires
//
// Run:  make spitargettest
// ============================================================================
`timescale 1ns/1ps
module tb_spi_target;
    reg clk = 0;  always #5 clk = ~clk;
    reg rst = 1;
    reg [13:0] la = 14'h3FFF;
    reg cfg_stb = 0;  reg [55:0] cfg = 0;
    reg stat = 0;
    wire [31:0] st;  wire ev;
    integer errors = 0, checks = 0;

    spi_target dut (.clk(clk), .rst(rst), .la_lvl(la), .miso(), .miso_oe(), .cfg_stb(cfg_stb), .cfg(cfg),
        .reg_we(1'b0), .reg_attr(1'b0), .reg_addr(8'd0), .reg_wdata(8'd0), .reg_rdata(), .stat_stb(stat),
        .status(st), .ev(ev), .ev_idx(), .ev_data(), .fifo_pop(), .fifo_unf(), .fifo_head(8'd0), .fifo_empty(1'b1));

    // the reference: bytes stored.  ev comes one clk after the count, so a status that is taken on
    // this edge has every ev up to and with this edge's.
    integer ref_n = 0, ref_snap = 0;
    always @(posedge clk) begin
        if (ev) ref_n <= ref_n + 1;
        if (stat) ref_snap <= ref_n + (ev ? 1 : 0);
    end

    integer cs = 8, sck = 9, mosi = 10;  reg cpol = 0, cpha = 0;
    task ticks(input integer n); begin repeat (n) @(negedge clk); end endtask
    task arm(input integer c, input integer k, input integer m, input [1:0] mode);
        begin
            la = 14'h3FFF;  cs = c; sck = k; mosi = m; cpol = mode[1]; cpha = mode[0];
            la[sck] = cpol;  ticks(4);
            cfg = {8'h7F, 8'h00, 8'h87, {5'b0, mode, 1'b1}, 4'd0, m[3:0], 4'd0, k[3:0], 4'd0, c[3:0]};
            cfg_stb = 1; ticks(1); cfg_stb = 0; ticks(6);
        end
    endtask
    localparam H = 6;                    // half an SCK period, clk
    task sbyte(input [7:0] v);
        integer b;
        for (b = 7; b >= 0; b = b - 1) begin
            if (cpha) begin la[sck] = ~cpol; la[mosi] = v[b]; ticks(H); la[sck] = cpol; ticks(H); end
            else begin la[mosi] = v[b]; ticks(H); la[sck] = ~cpol; ticks(H); la[sck] = cpol; end
        end
    endtask
    task writes(input integer n);
        integer k;
        begin
            la[cs] = 0; ticks(H); sbyte(8'h20);
            for (k = 0; k < n; k = k + 1) sbyte(k[7:0]);
            ticks(H); la[cs] = 1; ticks(H);
        end
    endtask

    // ---- the firmware's side ----
    integer total = 0, base = 0;  reg [7:0] seen = 0;  reg [1:0] w;  integer d, truth;
    task take(input [8*32-1:0] what);    // a snapshot was taken: account for it
        begin
            w = st[25:24];
            d = ((st[23:16] - seen) & 255) + ((st[23:16] < seen) ? 256*(w - 1) : 256*w);
            // no wrap reported and a smaller count: that would be a wrap nobody saw
            truth = ref_snap - base;
            checks = checks + 1;
            if (st[23:16] < seen && w == 0) begin errors = errors + 1; $display("FAIL %0s: count went round, no wrap", what); end
            else if (w == 3 ? (d > truth || truth < 512) : (d != truth)) begin
                errors = errors + 1;
                if (errors < 20) $display("FAIL %0s: status %h says %0d writes, there were %0d", what, st[31:16], d, truth);
            end
            seen = st[23:16];  base = ref_snap;
        end
    endtask
    task snap; begin stat = 1; ticks(1); stat = 0; end endtask
    task flag(input [8*32-1:0] what, input got, input want);
        begin checks = checks + 1;
            if (got !== want) begin errors = errors + 1; $display("FAIL %0s: got %b want %b", what, got, want); end end
    endtask

    integer i, r, round, n, seed = 7;
    integer cnt [0:13];
    reg run;
    initial begin
        cnt[0]=0; cnt[1]=1; cnt[2]=32; cnt[3]=33; cnt[4]=255; cnt[5]=256; cnt[6]=257; cnt[7]=260;
        cnt[8]=511; cnt[9]=512; cnt[10]=767; cnt[11]=768; cnt[12]=1100; cnt[13]=0;
        ticks(4); rst = 0; ticks(4);
        for (round = 0; round < 2; round = round + 1) begin
            if (round == 0) arm(8, 9, 10, 2'd0); else arm(3, 0, 13, 2'd3);
            snap; take("arm");
            for (i = 0; i < 14; i = i + 1) begin writes(cnt[i]); snap; take("count"); end
            writes(1100); snap; take("saturated"); flag("saturated", &st[25:24], 1'b1);

            // the snapshot on each clk around the write that wraps
            for (i = 0; i < 40; i = i + 1) begin
                snap; take("before the edge");
                writes(255 - seen);  snap; take("up to 255");
                fork
                    writes(1);
                    begin ticks(H*32 + H - 20 + i); snap; take("on the wrap"); end
                join
                snap; take("after the wrap");
            end

            // snapshots at random times while the DUT keeps writing
            run = 1;
            fork
                begin for (r = 0; r < 12; r = r + 1) writes($urandom(seed) % 700); run = 0; end
                while (run) begin ticks(1 + ({$random(seed)} % 60000)); snap; take("random"); end
            join
            snap; take("the last");

            // "CS was low": also a pulse of one clk, wherever it falls around a snapshot
            ticks(8); snap; snap; flag("CS high since", st[28], 1'b0);
            for (i = 0; i < 12; i = i + 1) begin
                r = 0;
                fork
                    begin ticks(6); la[cs] = 0; ticks(1); la[cs] = 1; end
                    begin ticks(1 + i); snap; r = r + st[28]; end
                join
                ticks(8); snap; r = r + st[28];
                flag("CS pulse seen once", r == 1, 1'b1);
                snap; flag("and over", st[28], 1'b0);
            end
            la[cs] = 0; ticks(6); snap; snap;
            flag("CS low: active", st[30], 1'b1); flag("CS low: seen", st[28], 1'b1);
            la[cs] = 1; ticks(6);
            snap; flag("CS was low", st[28], 1'b1); snap; flag("CS high again", st[28], 1'b0);
        end
        if (errors == 0) $display("PASS tb_spi_target: %0d status reads account for %0d writes", checks, ref_n);
        else             $display("FAIL tb_spi_target: %0d error(s)", errors);
        $finish;
    end
endmodule
