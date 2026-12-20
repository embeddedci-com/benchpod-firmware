// Replay 1R1T words through the RX timestamp gate, FIFO model and 8 KiB DMA framer.
`timescale 1ns / 1ps
`default_nettype none
module tb_sdr_rx_dma;
    localparam integer PAYLOAD = 1022;
    localparam [63:0] BASE = 64'hffff_fc00;
    reg rclk = 0, sclk = 0, rst = 1, valid = 0;
    always #8.138 rclk = ~rclk;
    always #4 sclk = ~sclk;
    reg [63:0] data, count = BASE;
    wire [63:0] stamped, ts, dma;
    wire [15:0] flags;
    wire [31:0] drops;
    wire [143:0] q;
    wire sv, sr, qv, qr, dv, last;
    integer cycle = 0;
    wire ready = (cycle % 23) >= 5;
    sdr_rx_stamp stamp (
        .clk(rclk), .rst(rst), .en(!rst), .timed(1'b0), .start_ts(64'd0),
        .r2(1'b0), .spw(2'd2), .count(count), .pps_cnt(32'd0), .set_count(16'd0),
        .rx_data(data), .rx_valid(valid), .o_data(stamped), .o_ts(ts),
        .o_flags(flags), .o_valid(sv), .o_ready(sr), .drops(drops)
    );
    async_fifo #(.W(144), .AW(4)) fifo (
        .wclk(rclk), .wrst(rst), .wdata({flags, ts, stamped}), .wvalid(sv), .wready(sr),
        .rclk(sclk), .rrst(rst), .rdata(q), .rvalid(qv), .rready(qr)
    );
    sdr_rx_framer framer (
        .clk(sclk), .rst(rst), .en(!rst), .hdr_en(1'b1), .frame_words(16'd1024),
        .i_data(q[63:0]), .i_ts(q[127:64]), .i_flags(q[143:128]), .i_valid(qv), .i_ready(qr),
        .o_data(dma), .o_last(last), .o_valid(dv), .o_ready(ready)
    );

    reg [63:0] words [0:PAYLOAD*339-1];
    integer i, frames = 3, seqno = 0, pos = 0;
    reg [63:0] expected;
    string path;
    always @(posedge sclk) begin
        cycle <= cycle + 1;
        if (dv && ready) begin
            case (pos)
                0: expected = {seqno[31:0], 16'h0, 16'h5352};
                1: expected = BASE + 2 * PAYLOAD * seqno;
                default: expected = words[seqno*PAYLOAD + pos - 2];
            endcase
            if (^expected === 1'bx || dma !== expected || last !== (pos == 1023))
                $fatal(1, "RX DMA mismatch frame %0d word %0d", seqno, pos);
            if (pos == 1023) seqno <= seqno + 1;
            pos <= (pos + 1) % 1024;
        end
    end
    initial begin
        if ($value$plusargs("iq=%s", path)) begin
            frames = 339;
            $readmemh(path, words);
        end else begin
            for (i=0; i<frames*PAYLOAD; i=i+1) words[i] = {~i, i};
        end
        repeat (6) @(negedge rclk);
        rst = 0;
        repeat (8) @(negedge rclk);
        for (i=0; i<frames*PAYLOAD; i=i+1) begin
            data = words[i]; valid = 1;
            @(negedge rclk);
            valid = 0; count = count + 2;
            @(negedge rclk);
        end
        repeat (64) @(negedge sclk);
        if (seqno != frames || pos != 0 || drops !== 0)
            $fatal(1, "RX DMA incomplete or dropped words");
        $display("PASS tb_sdr_rx_dma %0d frames", frames);
        $finish;
    end
endmodule
