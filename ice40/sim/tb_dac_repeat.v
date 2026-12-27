// ============================================================================
// tb_dac_repeat.v: a stream sample equal to the last one sent sends no frame (v79).
//
// Decodes the DAC pins (through dac_pads, per half clk48) into the value the DAC holds, and at the
// end of every sample slot checks:
//   * the DAC holds that slot's {ctrl, sample}, whether a frame went out or not;
//   * a frame went out exactly when it had to: the first sample after a start, the one after a static
//     frame, and every sample that differs from the one before (low byte only, high byte only, both);
//   * in a slot without a frame SYNC stayed high and SCLK and DIN did not move at all;
//   * every slot is exactly max(divider, 4) + 75 (51 at 24 MHz) clk48 long, frame or not.
// Both sources (the wave BRAM; the stream, with and without stalls between its bytes), re-armed with
// other data, dividers and control bytes, and stopped or restarted in the middle of a frame.
// Run: make dacrepeattest
// ============================================================================
`timescale 1ns/1ps
module tb_dac_repeat;
`ifdef TB_SCLK24
    localparam TB_M24 = 1'b1, TB_OVH = 51;
`else
    localparam TB_M24 = 1'b0, TB_OVH = 75;
`endif
    reg clk = 0;
    always #10 clk = ~clk;

    reg         rst = 1, start = 0, stop = 0, psram_mode = 0, stall = 0;
    reg  [12:0] period  = 13'd8;
    reg  [15:0] divider = 16'd4;
    reg  [7:0]  ctrl    = 8'h12;
    reg         wr_req  = 1'b0;
    reg  [23:0] wr_frame = 24'd0;
    wire [11:0] waddr;
    reg  [7:0]  wdata;
    wire        sync, sclk, din, running, strm_pop, sync_e, sclk_a, sclk_b, din_a, din_b;

    reg [15:0] wave [0:15];
    always @(posedge clk) wdata <= waddr[0] ? wave[waddr[4:1]][15:8] : wave[waddr[4:1]][7:0];

    // the stream: the same samples, low byte first; a stalling reader has a byte only now and then
    reg  [4:0] sp = 5'd0;
    reg  [6:0] lfsr = 7'd1;
    reg        have = 1'b0;
    wire       strm_valid = have;
    wire [7:0] strm_data = !have ? 8'hEE : sp[0] ? wave[sp[4:1]][15:8] : wave[sp[4:1]][7:0];
    always @(posedge clk) begin
        lfsr <= {lfsr[5:0], lfsr[6] ^ lfsr[5]};
        if (start) begin sp <= 5'd0; have <= ~stall; end
        else if (strm_pop) begin sp <= (sp[4:1] == period - 1 && sp[0]) ? 5'd0 : sp + 5'd1; have <= ~stall; end
        else if (lfsr[3:0] == 4'd3) have <= 1'b1;
    end

    dac8551_engine #(.ADDR_W(12)) dut (
        .clk(clk), .rst(rst), .start(start), .stop(stop),
        .period_samples(period), .divider(divider),
        .ctrl(ctrl), .sclk24(TB_M24), .wr_req(wr_req), .wr_frame(wr_frame),
        .wave_addr(waddr), .wave_data(wdata),
        .psram_mode(psram_mode), .strm_data(strm_data), .strm_valid(strm_valid), .strm_pop(strm_pop),
        .dac_sync(sync_e), .sclk_a(sclk_a), .sclk_b(sclk_b), .din_a(din_a), .din_b(din_b), .running(running)
    );
    dac_pads pads (.clk48(clk), .sync(sync_e), .sclk_a(sclk_a), .sclk_b(sclk_b), .din_a(din_a), .din_b(din_b),
                   .dac_sync(sync), .dac_sclk(sclk), .dac_din(din));

    // ---- the DAC: a frame takes effect on its 24th SCLK fall; a cut one does nothing ----
    integer    errors = 0, bits = 0, moves = 0, nfr = 0, cut = 0;
    reg        ps = 1'b1, pc = 1'b0, pd = 1'b0;
    reg [23:0] sh = 24'd0, held = 24'hFFFFFF;
    always @(clk) if (!rst) begin
        #1;
        if (sync !== ps || sclk !== pc || din !== pd) moves = moves + 1;
        if (!sclk && pc && !ps) begin
            sh = {sh[22:0], pd}; bits = bits + 1;
            if (bits == 24) begin held = sh; nfr = nfr + 1; end
        end
        if (!sync && ps) bits = 0;
        if (sync && !ps && bits != 24) cut = cut + 1;
        ps = sync; pc = sclk; pd = din;
    end

    // ---- one check per slot, a few clk after its shift ended (dut.fe: the stream's frame end) ----
    integer k = 0, cyc = 0, last_cyc = -1, nfr0 = 0, moves0 = 0, nsent = 0, nquiet = 0;
    integer slots = 0;
    reg     chk = 1'b0, must = 1'b1, timed = 1'b1;
    reg     fe1 = 1'b0, fe2 = 1'b0;
    reg [15:0] want;
    task slot_reset; begin k = 0; last_cyc = -1; must = 1'b1; nfr0 = nfr; moves0 = moves; end endtask
    always @(posedge clk) begin
        cyc = cyc + 1;
        fe1 <= dut.fe & ~start & ~stop; fe2 <= fe1;
        if (chk && fe2) begin
            #5;
            want = wave[k % period];
            slots = slots + 1;
            if (held !== {ctrl, want}) begin
                $display("FAIL slot %0d: the DAC holds %06h, want %06h", k, held, {ctrl, want}); errors = errors + 1; end
            if (k > 0 && want !== wave[(k - 1) % period]) must = 1'b1;
            if (nfr - nfr0 != (must ? 1 : 0)) begin
                $display("FAIL slot %0d (%04h): %0d frame(s), want %0d", k, want, nfr - nfr0, must); errors = errors + 1; end
            if (!must && moves != moves0) begin
                $display("FAIL slot %0d: %0d pin moves in a slot without a frame", k, moves - moves0); errors = errors + 1; end
            if (timed && last_cyc >= 0 && cyc - last_cyc != ((divider < 4) ? 4 : divider + 1) + TB_OVH) begin
                $display("FAIL slot %0d: %0d clk after the last, want %0d", k, cyc - last_cyc, ((divider < 4) ? 4 : divider + 1) + TB_OVH);
                errors = errors + 1; end
            if (must) nsent = nsent + 1; else nquiet = nquiet + 1;
            last_cyc = cyc; k = k + 1; must = 1'b0; nfr0 = nfr; moves0 = moves;
        end
    end

    task arm;
        begin
            @(negedge clk) start = 1; chk = 1'b0;
            @(negedge clk) start = 0; @(negedge clk) slot_reset; chk = 1'b1;
        end
    endtask
    task run(input psm, input stl, input integer per, input integer div, input [7:0] c, input integer n);
        begin
            psram_mode = psm; stall = stl; period = per; divider = div; ctrl = c; timed = ~stl;
            arm; wait (k >= n);
        end
    endtask

    integer i, m, f0;
    initial begin
        wave[0] = 16'h1234; wave[1] = 16'h1234; wave[2] = 16'h1234; wave[3] = 16'h1235;   // low byte only
        wave[4] = 16'h5635; wave[5] = 16'h5635; wave[6] = 16'h0000; wave[7] = 16'h0000;   // high only, both
        for (i = 8; i < 16; i = i + 1) wave[i] = 16'h1234;
        repeat (4) @(posedge clk); rst = 0; repeat (4) @(posedge clk);
        for (m = 0; m < 3; m = m + 1) begin                      // BRAM, stream, stalling stream
            run(m > 0, m == 2, 8, 7, 8'h12, 20);
            run(m > 0, m == 2, 1, 3, 8'h12, 6);                  // flat, starting on the value the DAC holds
            run(m > 0, m == 2, 1, 0, 8'h14, 6);                  // the same code for another channel
            run(m > 0, m == 2, 5, 20, 8'h14, 12);
            // restarted, and stopped then started, at every point of a slot
            for (i = 0; i < 100; i = i + 3) begin
                period = 1; repeat (i) @(posedge clk); arm; wait (k >= 2);
                repeat (i) @(posedge clk);
                chk = 1'b0; @(negedge clk) stop = 1; @(negedge clk) stop = 0; repeat (i % 7) @(posedge clk);
                arm; wait (k >= 2);
            end
            // a static frame to another channel: the stream's next sample goes out again
            period = 1; run(m > 0, 1'b0, 1, 7, 8'h12, 4);
            @(posedge clk); wait (dut.st == 3'd0); chk = 1'b0; f0 = nfr;
            @(negedge clk) begin wr_frame = 24'h16BEEF; wr_req = 1; end
            @(negedge clk) wr_req = 0;
            repeat (6 * (8 + TB_OVH)) @(posedge clk);
            if (nfr - f0 != 2 || held !== {ctrl, wave[0]}) begin
                $display("FAIL static mid-stream: %0d frames (want 2: it, then the stream's sample once), DAC %06h", nfr - f0, held);
                errors = errors + 1; end
            @(negedge clk) stop = 1; @(negedge clk) stop = 0; repeat (100) @(posedge clk);
        end
        if (nquiet < 100 || nsent < 100) begin $display("FAIL: only %0d sent and %0d quiet slots", nsent, nquiet); errors = errors + 1; end
        if (errors == 0)
            $display("PASS tb_dac_repeat: %0d slots, %0d with a frame, %0d quiet (no pin moved), the DAC held every sample, slot length constant", slots, nsent, nquiet);
        else $display("FAIL tb_dac_repeat: %0d error(s)", errors);
        $finish;
    end
    initial begin #20000000 $display("FAIL tb_dac_repeat: timeout"); $finish; end
endmodule
