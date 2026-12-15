// ============================================================================
// tb_top_strobe.v: hard timing (v70, strobe_apply) through the whole top, over SPI.
//
// STROBE_ARM (0x4A) loads command frames; an asynchronous mcu_strobe edge (never aligned to clk)
// replays them into cmd_dispatch.  Checks, per image:
//   - VERSION 75, FPGA_FEATURES bit6
//   - arming alone changes nothing; GPIO_SET lands at a fixed latency after the edge (printed: the
//     firmware's model, seq_split.h SEQ_HARD_*), timestamp = the replay start
//   - two frames in one arm land (3 + 2) * P clk apart, in order; a 0 length byte ends the set
//   - GPIO_STEP (a step pulse), I2C_CONFIG / SPIT_CONFIG (emulation image), DAC_CTRL (a DAC frame starts), CAPTURE (the capture
//     timestamp latch), SPI_ARM + SWD_FEED (the bus engine clocks; loop and deep images)
//   - replace (flag), unarmed edge (flag, timestamp only), double edge applies once
//   - deferred: an edge while the STM32's chip select is low replays after the rise
//   - collision: an STM32 frame that overlaps a replay is dropped up to its chip select rise
//   - the arm's own reply bytes are the status (flags, count, timestamp)
//   - the edge latch: rising / falling on an input pad, its timestamp; with bit6 the armed frames
//     replay on that edge (hardware reaction)
//   - v71: while bit6 is set BUSY is the edge latch (low until it fires, then high; back to the
//     capture busy after STROBE_EDGE 0); a bit6 replay deferred by the chip select keeps the edge's
//     timestamp and sets the deferred flag
//   - timestamp deltas match the simulated time
//
// Run:  make topstrobetest   (all three images)
// ============================================================================
`timescale 1ns/1ps
module tb_top_strobe;
    reg clk48 = 1'b0;
    always #10 clk48 = ~clk48;                 // 50 MHz here, so clk is 25 MHz: TCLK = 40 ns
    localparam TCLK = 40;
    localparam P = 8;                          // strobe_apply's clk per replayed byte

    reg  sck = 1'b0, mosi = 1'b0, csn = 1'b1;
    reg  bus_own = 1'b1;
    reg  adc_sdo = 1'b1;
    reg  mcu_strobe = 1'b0;
    wire miso, busy;
    wire adc_cnvst, adc_sclk, adc_sdi, dac_sync, dac_sclk, dac_din;
    wire led_g, led_b, led_r;
    wire psram_sclk, psram_cs, psram_io0, psram_io1, psram_io2, psram_io3;
    wire [13:0] la;
    reg  in9 = 1'bz;                           // the bench drives wire 9 (an input) for the edge latch
    assign la[9] = in9;

    top dut (
        .clk48(clk48),
        .sck(sck), .mosi(mosi), .miso(miso), .csn(csn), .busy(busy),
        .bus_own(bus_own), .mcu_strobe(mcu_strobe),
        .adc_cnvst(adc_cnvst), .adc_sclk(adc_sclk), .adc_sdi(adc_sdi), .adc_sdo(adc_sdo),
        .dac_sync(dac_sync), .dac_sclk(dac_sclk), .dac_din(dac_din),
        .psram_sclk(psram_sclk), .psram_cs(psram_cs),
        .psram_io0(psram_io0), .psram_io1(psram_io1),
        .psram_io2(psram_io2), .psram_io3(psram_io3),
        .la(la),
        .led_g(led_g), .led_b(led_b), .led_r(led_r)
    );
    wire [13:0] oe;
    genvar gi;
    generate for (gi = 0; gi < 14; gi = gi + 1) begin : g_oe
        assign oe[gi] = (la[gi] !== 1'bz);
    end endgenerate

    localparam SPI_HALF = 200;
    integer errors = 0;
    reg [7:0] junk;
    task spi_byte(input [7:0] tx, output [7:0] rx);
        integer b; begin
            for (b = 7; b >= 0; b = b - 1) begin
                mosi = tx[b]; #(SPI_HALF);
                sck = 1'b1; rx[b] = miso; #(SPI_HALF);
                sck = 1'b0;
            end
        end
    endtask
    task cs_lo; begin csn = 1'b0; #(SPI_HALF); end endtask
    task cs_hi; begin #(SPI_HALF); csn = 1'b1; #(4*SPI_HALF); end endtask
    task cmd1(input [7:0] op, output [7:0] reply);
        begin cs_lo; spi_byte(op, junk); spi_byte(8'h00, reply); cs_hi; end
    endtask
    task cmdn(input [8*16-1:0] bytes, input integer n);   // bytes[0] first (the opcode)
        integer j; begin
            cs_lo;
            for (j = 0; j < n; j = j + 1) spi_byte(bytes[8*j +: 8], junk);
            cs_hi;
        end
    endtask

    // STROBE_ARM with up to 65 payload bytes; the reply bytes (the status) come back in arm_rx
    reg [7:0] arm_tx [0:64];
    reg [7:0] arm_rx [0:64];
    task strobe_arm(input integer n);
        integer j; begin
            cs_lo;
            spi_byte(8'h4A, junk);
            for (j = 0; j < n; j = j + 1) spi_byte(arm_tx[j], arm_rx[j]);
            cs_hi;
        end
    endtask
    // one frame: arm_tx = [n][bytes]
    task arm1(input [7:0] a0, input [7:0] a1, input [7:0] a2);
        begin arm_tx[0] = 8'd3; arm_tx[1] = a0; arm_tx[2] = a1; arm_tx[3] = a2; strobe_arm(4); end
    endtask

    reg [7:0] st [0:12];
    reg [15:0] st_ts;
    task strobe_status;
        integer j; begin
            cs_lo;
            spi_byte(8'h49, junk);
            for (j = 0; j < 13; j = j + 1) spi_byte(8'h00, st[j]);
            cs_hi;
            st_ts = {st[3], st[2]};
        end
    endtask

    realtime t_edge;
    task pulse(input integer phase_ns);
        begin
            #(phase_ns);
            mcu_strobe = 1'b1; t_edge = $realtime;
            #(500); mcu_strobe = 1'b0;
        end
    endtask

    realtime t_chg [0:13];
    reg [13:0] la_q, oe_q2;
    integer k;
    initial for (k = 0; k < 14; k = k + 1) t_chg[k] = 0;
    always @(la or oe) begin
        for (k = 0; k < 14; k = k + 1)
            if (la[k] !== la_q[k] || oe[k] !== oe_q2[k]) t_chg[k] = $realtime;
        la_q = la; oe_q2 = oe;
    end
    realtime t_led, t_dac;
    integer n_i2c = 0, n_spit = 0;
`ifdef USE_EMULATION
    always @(posedge dut.engines_i.clk) begin
        if (dut.engines_i.i2c_cfg_stb === 1'b1) n_i2c = n_i2c + 1;
        if (dut.engines_i.spit_cfg_stb === 1'b1) n_spit = n_spit + 1;
    end
`endif
    always @(led_g or led_b or led_r) t_led = $realtime;
    always @(negedge dac_sync) t_dac = $realtime;

    task check(input cond, input [8*80-1:0] what);
        if (cond !== 1'b1) begin $display("FAIL: %0s (t=%0t)", what, $time); errors = errors + 1; end
    endtask

    reg [7:0] r;
    reg [15:0] ts1, ts2, ts3, d16;
    realtime te1, te2, lat, lat2;
    integer phase, dts, n_prev, sck_edges;
    reg sck_q;
    reg b_cap;
    initial begin
        la_q = 14'bx; oe_q2 = 14'bx;
        #2000;
        cmd1(8'h01, r);  check(r == 8'hA5, "PING");
        cmd1(8'h02, r);  check(r == 8'd75, "VERSION 75");
        cmd1(8'h18, r);  check(r[6] == 1'b1, "FPGA_FEATURES bit6: hard timing");

        // ---- idle
        strobe_status;
        check(st[0] == 8'h00 && st[1] == 8'd0, "idle status: flags 0, count 0");
        check(st[4] == st[0] && st[5] == st[1], "the block repeats after b3");

        // ---- one GPIO_SET frame: wire 5 high
        arm1(8'h40, 8'd5, 8'd1);
        check(oe == 14'h0000, "arming alone drives no pad");
        strobe_status;
        check(st[0] == 8'h02, "armed flag");
        #3000;
        pulse(1337); te1 = t_edge;
        #(40 * TCLK);
        check(oe == 14'h0020 && la[5] === 1'b1, "GPIO_SET replayed: wire 5 high");
        lat = t_chg[5] - te1;
        $display("  GPIO_SET: edge to pin %0.1f ns = %0.2f clk", lat, lat / TCLK);
        check(lat >= (3*P + 6) * TCLK && lat <= (3*P + 9) * TCLK, "GPIO_SET latency 3*P + 6..9 clk");
        strobe_status; ts1 = st_ts;
        check(st[1] == 8'd1, "apply_count 1");
        check(st[0] == 8'h00, "nothing armed, no sticky flag");

        // ---- unarmed edge: only a timestamp, and the sticky flag (cleared by the read)
        #5000;
        pulse(777); te2 = t_edge; #(10 * TCLK);
        strobe_status; ts2 = st_ts;
        check(st[1] == 8'd1, "apply_count unchanged by an unarmed edge");
        check(st[0] == 8'h01, "unarmed-edge flag");
        d16 = ts2 - ts1; dts = d16;
        $display("  timestamps %0d -> %0d: %0d clk, sim %0.1f clk", ts1, ts2, dts, (te2 - te1) / TCLK);
        check(dts >= (te2 - te1) / TCLK - 1.5 && dts <= (te2 - te1) / TCLK + 1.5, "timestamp delta = the simulated time");
        strobe_status;
        check(st[0] == 8'h00, "the read cleared the flag");
        check(st_ts == ts2, "the timestamp holds");

        // ---- two frames + an end byte: wire 2 low, then wire 3 high, (3 + 2) * P clk apart
        arm_tx[0] = 8'd3; arm_tx[1] = 8'h40; arm_tx[2] = 8'd2; arm_tx[3] = 8'd0;
        arm_tx[4] = 8'd3; arm_tx[5] = 8'h40; arm_tx[6] = 8'd3; arm_tx[7] = 8'd1;
        arm_tx[8] = 8'd0; arm_tx[9] = 8'd3; arm_tx[10] = 8'h40; arm_tx[11] = 8'd4; arm_tx[12] = 8'd1;  // after the end: never
        strobe_arm(13);
        check(arm_rx[0] == 8'h00 && arm_rx[1] == 8'd1, "the arm's reply: flags 0, count 1");
        check({arm_rx[3], arm_rx[2]} == ts2, "the arm's reply: the last timestamp");
        pulse(222); te1 = t_edge;
        #(80 * TCLK);
        check(oe[2] && la[2] === 1'b0 && oe[3] && la[3] === 1'b1, "both frames applied");
        check(!oe[4], "nothing after the 0 length byte");
        $display("  two frames: %0.2f clk apart", (t_chg[3] - t_chg[2]) / TCLK);
        check(t_chg[3] - t_chg[2] > (5*P - 0.5) * TCLK && t_chg[3] - t_chg[2] < (5*P + 0.5) * TCLK, "second frame (3 + 2) * P clk later");

        // ---- replace: the second arm wins
        arm1(8'h40, 8'd6, 8'd1);
        arm1(8'h40, 8'd7, 8'd1);
        pulse(101); #(40 * TCLK);
        check(!oe[6] && oe[7] && la[7] === 1'b1, "only the replacing arm applied");
        strobe_status;
        check(st[0] == 8'h04 && st[1] == 8'd3, "replaced flag, count 3");

        // ---- a double edge applies once
        arm1(8'h40, 8'd7, 8'd0);
        pulse(321); #(1000); pulse(99); #(40 * TCLK);
        check(la[7] === 1'b0, "wire 7 low");
        strobe_status;
        check(st[1] == 8'd4 && st[0] == 8'h01, "two edges after one arm: applied once, the second is unarmed");

        // ---- GPIO_STEP: one 2 us pulse on wire 8
        arm_tx[0] = 8'd6; arm_tx[1] = 8'h41; arm_tx[2] = 8'd8; arm_tx[3] = 8'd1; arm_tx[4] = 8'd0;
        arm_tx[5] = 8'd1; arm_tx[6] = 8'd0;                    // delay field 1 (2 us half phase on v40+)
        strobe_arm(7);
        pulse(55); te1 = t_edge;
        #(200 * TCLK);
        lat = t_chg[8] - te1;
        $display("  GPIO_STEP: edge to the pulse's first edge or end %0.2f clk", lat / TCLK);
        check(t_chg[8] > te1 + 6*P*TCLK, "GPIO_STEP replayed: the step engine drove wire 8");

        // ---- CAPTURE (LA only, 4 samples): the capture timestamp latch = the replay start + 11 * P + 3 clk
        arm_tx[0] = 8'd11; arm_tx[1] = 8'h31;
        arm_tx[2] = 8'd0; arm_tx[3] = 8'd0; arm_tx[4] = 8'd0; arm_tx[5] = 8'd60; arm_tx[6] = 8'd0;
        arm_tx[7] = 8'd4; arm_tx[8] = 8'd0; arm_tx[9] = 8'd0; arm_tx[10] = 8'd22; arm_tx[11] = 8'd0;
        strobe_arm(12);
        pulse(333); #(200 * TCLK);
        strobe_status;
        check(st[0][6] == 1'b1, "capture-started flag");
        #(20000);

        // ---- DAC_CTRL: a static DAC8554 frame starts after the edge
        arm_tx[0] = 8'd5; arm_tx[1] = 8'h38; arm_tx[2] = 8'h03; arm_tx[3] = 8'h10; arm_tx[4] = 8'h34; arm_tx[5] = 8'h12;
        strobe_arm(6);
        t_dac = 0;
        pulse(44); te1 = t_edge; #(200 * TCLK);
`ifndef USE_EMULATION
        $display("  DAC_CTRL: edge to DAC SYNC low %0.2f clk", (t_dac - te1) / TCLK);
        check(t_dac > te1 && t_dac < te1 + (5*P + 20) * TCLK, "DAC_CTRL replayed: the DAC frame started");
`endif

`ifndef USE_EMULATION
        // ---- the bus engine: SPI_ARM (SCK LA10, MOSI LA11, MISO LA12, CS LA13), then a replayed SWD_FEED
        cs_lo; spi_byte(8'h55, junk); spi_byte(8'd10, junk); spi_byte(8'd11, junk); spi_byte(8'd12, junk);
        spi_byte(8'd13, junk); spi_byte(8'd2, junk); spi_byte(8'h00, junk); cs_hi;
        arm_tx[0] = 8'd5; arm_tx[1] = 8'h51; arm_tx[2] = 8'd2; arm_tx[3] = 8'd0; arm_tx[4] = 8'hA5; arm_tx[5] = 8'h3C;
        strobe_arm(6);
        sck_edges = 0; sck_q = la[10];
        pulse(91); te1 = t_edge;
        repeat (4000) begin #(TCLK / 4); if (la[10] !== sck_q) begin sck_edges = sck_edges + 1; sck_q = la[10]; end end
        $display("  SWD_FEED: %0d SCK edges after the edge", sck_edges);
        check(sck_edges >= 32, "SWD_FEED replayed: the SPI master clocked 2 bytes");
        cs_lo; spi_byte(8'h53, junk); cs_hi;                    // SWD_DISARM (the SPI master too)
`endif

`ifdef USE_EMULATION
        // ---- the emulation image's config frames: I2C_CONFIG (8 bytes) and SPIT_CONFIG (7) reach the decoder
        //      (a sensor fault's frame is one of these), each one strobe, after the edge
        n_i2c = 0; n_spit = 0;
        arm_tx[0] = 8'd9; arm_tx[1] = 8'h60; for (k = 2; k < 10; k = k + 1) arm_tx[k] = 8'h00;
        arm_tx[10] = 8'd8; arm_tx[11] = 8'h7C; for (k = 12; k < 19; k = k + 1) arm_tx[k] = 8'h00;
        strobe_arm(19);
        check(n_i2c == 0 && n_spit == 0, "nothing decoded before the edge");
        pulse(17); #(200 * TCLK);
        check(n_i2c == 1, "I2C_CONFIG replayed: one i2c_cfg_stb");
        check(n_spit == 1, "SPIT_CONFIG replayed: one spit_cfg_stb");
`endif

        // ---- deferred: the edge comes while the STM32's chip select is low
        arm1(8'h40, 8'd0, 8'd1);
        cs_lo; spi_byte(8'h01, junk);                           // a PING in progress
        pulse(10); te1 = t_edge;
        #(40 * TCLK);
        check(!oe[0], "nothing while the chip select is low");
        spi_byte(8'h00, r); cs_hi;
        check(r == 8'hA5, "the PING around the edge is intact");
        #(40 * TCLK);
        check(oe[0] && la[0] === 1'b1, "applied after the chip select rise");
        strobe_status;
        check(st[0] == 8'h08, "deferred flag");

        // ---- collision: an STM32 frame during a replay is dropped up to its chip select rise
        arm_tx[0] = 8'd3; arm_tx[1] = 8'h40; arm_tx[2] = 8'd1; arm_tx[3] = 8'd1;
        arm_tx[4] = 8'd3; arm_tx[5] = 8'h40; arm_tx[6] = 8'd11; arm_tx[7] = 8'd1;
        strobe_arm(8);
        pulse(5);
        #(4 * TCLK);
        cs_lo; spi_byte(8'h40, junk); spi_byte(8'd12, junk); spi_byte(8'd1, junk); cs_hi;   // GPIO_SET wire 12: dropped
        #(40 * TCLK);
        check(la[1] === 1'b1 && la[11] === 1'b1, "the replay completed");
        check(!oe[12], "the overlapping STM32 frame was dropped");
        strobe_status;
        check(st[0][4] == 1'b1, "collision flag");
        cmdn({8'd1, 8'd12, 8'h40}, 3);                          // the next frame works again
        check(oe[12] && la[12] === 1'b1, "the frame after it works");

        // Matched-phase reference and LA edges have identical pipeline
        // delay. Alternate polarity and resolve the midpoint at 20 ns.
        for (phase = 1; phase < TCLK; phase = phase+1) if (phase != TCLK/2) begin
            in9 = phase[0];
            cmdn({phase[0] ? 8'hA9 : 8'h99, 8'h48}, 2);
            @(posedge dut.clk); #(phase);
            mcu_strobe = 1; te1 = $realtime;
            repeat(6) @(posedge dut.clk);
            mcu_strobe = 0;
            strobe_status;
            ts1 = st_ts;
            check(st[0][0] && st[1][6:5] == 0, "reference has no phase");
            repeat (4) @(posedge dut.clk);
            #(phase); in9 = ~in9; te2 = $realtime;
            repeat(8) @(posedge dut.clk);
            strobe_status;
            d16 = st_ts - ts1;
            check(st[0][5] && st[1][6:5] == {1'b1, phase < TCLK/2}, "48 MHz phase");
            check(d16 == (te2-te1)/TCLK, "synchronizer delays cancel across wrap");
        end
        cmdn({8'h00, 8'h48}, 2);
        strobe_status;
        check(st[1][6:5] == 0, "phase cleared on disarm");

        // ---- edge latch: rising on wire 9, then falling; timestamps
        in9 = 1'b0; #(20 * TCLK);
        cmdn({8'h19, 8'h48}, 2);                                // rising, wire 9
        strobe_status;
        check(st[0][5] == 1'b0, "edge latch idle");
        #(1234); in9 = 1'b1; te1 = $realtime; #(10 * TCLK);
        strobe_status;
        check(st[0][5] == 1'b1, "edge latched (rising)");
        ts1 = st_ts;
        pulse(3); te2 = t_edge; #(10 * TCLK);                   // an unarmed strobe edge: the reference
        strobe_status;
        d16 = st_ts - ts1; dts = d16;
        $display("  edge latch: strobe ts - edge ts = %0d clk, sim %0.1f clk", dts, (te2 - te1) / TCLK);
        check(dts >= (te2 - te1) / TCLK - 2.5 && dts <= (te2 - te1) / TCLK + 1.5, "edge timestamp matches");
        ts3 = st_ts;
        #(500); in9 = 1'b0; #(10 * TCLK); in9 = 1'b1; #(10 * TCLK);
        strobe_status;
        check(st_ts == ts3, "only the first edge latches");
        cmdn({8'h29, 8'h48}, 2);                                // falling, wire 9
        #(500); in9 = 1'b0; #(10 * TCLK);
        strobe_status;
        check(st[0][5] == 1'b1 && st_ts != ts3, "edge latched (falling)");

        // ---- the edge latch replays the armed frames (bit6): a hardware reaction to wire 9
        arm1(8'h40, 8'd4, 8'd1);
        b_cap = busy;                                           // the capture busy (bit6 not set yet)
        in9 = 1'b0;
        cmdn({8'h59, 8'h48}, 2);                                // rising, wire 9, apply
        n_prev = st[1];
        #(10 * TCLK);
        check(busy === 1'b0, "v71: BUSY low while the bit6 latch waits");
        #(777); in9 = 1'b1; te1 = $realtime;
        #(60 * TCLK);
        check(oe[4] && la[4] === 1'b1, "the edge on wire 9 replayed the armed frame");
        lat = t_chg[4] - te1;
        $display("  edge latch to pin (GPIO_SET): %0.2f clk", lat / TCLK);
        strobe_status;
        check(st[1] == n_prev + 1, "apply_count counts the edge-latch replay");
        check(lat >= 31*TCLK && lat <= 32*TCLK, "edge to GPIO_SET outside 31..32 clocks");
        ts1 = st_ts;
        pulse(3); te2 = t_edge;
        strobe_status;
        d16 = st_ts - ts1; dts = d16;
        check(dts >= (te2-te1)/TCLK - 2.5 && dts <= (te2-te1)/TCLK + 1.5,
              "direct edge timestamp relative to independent input pulse");
        check(busy === 1'b1, "v71: BUSY high once the bit6 latch fired");

        // ---- v71: a bit6 replay deferred by the chip select keeps the edge's timestamp
        check(oe[5] && la[5] === 1'b1, "wire 5 high from the first case");
        arm1(8'h40, 8'd5, 8'd0);
        in9 = 1'b0; #(20 * TCLK);
        cmdn({8'hD9, 8'h48}, 2);                                // rising, wire 9, apply
        strobe_status;                                          // clear the sticky flags
        cs_lo; spi_byte(8'h01, junk);                           // a PING in progress
        @(posedge dut.clk); #5; in9 = 1'b1; te1 = $realtime;
        #(40 * TCLK);
        check(la[5] === 1'b1, "v71: the bit6 replay waits for the chip select");
        check(busy === 1'b1, "v71: BUSY high at the edge, before the replay");
        spi_byte(8'h00, r); cs_hi;
        check(r == 8'hA5, "v71: the PING around the edge is intact");
        #(40 * TCLK);
        check(la[5] === 1'b0, "v71: the deferred bit6 replay applied after the chip select rise");
        strobe_status;
        check(st[0][3] == 1'b1 && st[0][5] == 1'b1, "v71: deferred and edge flags");
        check(st[1][6:5] == 2'b11, "deferred replay preserves early phase");
        ts1 = st_ts;
        pulse(3); te2 = t_edge; #(10 * TCLK);                   // an unarmed strobe edge: the reference
        strobe_status;
        d16 = st_ts - ts1; dts = d16;
        $display("  deferred bit6: strobe ts - kept ts = %0d clk, sim from the edge %0.1f clk", dts, (te2 - te1) / TCLK);
        check(dts >= (te2 - te1) / TCLK - 2.5 && dts <= (te2 - te1) / TCLK + 1.5, "v71: the deferred replay kept the edge's timestamp");
        cmdn({8'h00, 8'h48}, 2);                                // the latch off
        #(10 * TCLK);
        check(busy === b_cap, "v71: BUSY back to the capture busy after STROBE_EDGE 0");
        cmdn({8'h19, 8'h48}, 2);                                // a wait's latch (no bit6): BUSY stays the capture busy
        #(10 * TCLK);
        check(busy === b_cap, "v71: a latch without bit6 leaves BUSY alone");
        cmdn({8'h00, 8'h48}, 2);

        // A replacement cut short must never borrow the old high value.
        arm1(8'h40, 0, 0); pulse(301); #(80*TCLK);
        check(la[0] === 0, "wire 0 initially low");
        arm1(8'h40, 5, 1);
        strobe_arm(2); // only length and opcode
        strobe_status;
        check(!st[0][1] && st[1][4], "incomplete load rejected");
        pulse(301); #(80*TCLK);
        check(la[0] === 0, "no stale GPIO_SET");
        arm_tx[0] = 64; strobe_arm(1); strobe_status;
        check(!st[0][1] && st[1][4], "oversized length rejected");

        // Largest legal list, then one extra byte without a terminator.
        for (phase=0; phase<64; phase=phase+4) begin
            arm_tx[phase]=3; arm_tx[phase+1]=8'h40;
            arm_tx[phase+2]=4; arm_tx[phase+3]=phase[2];
        end
        arm_tx[64]=1;
        strobe_arm(65); strobe_status;
        check(!st[0][1] && st[1][4], "overflow rejected");
        strobe_arm(64); strobe_status;
        check(st[0][1] && !st[1][4], "whole 64-byte list accepted");
        n_prev = st[1];
        pulse(7);
        #(48*TCLK - 500); // old firmware's two microseconds at 24 MHz
        strobe_status;
        check(!st[0][5], "overlapping read cannot acknowledge an edge");
        #(650*TCLK); strobe_status;
        check(st[0][4] && st[1] == ((n_prev+1)%16) && la[4] === 1'b1,
              "retry after long replay sees collision and exactly one apply");

        // The external ARM opcode must never reach the loader during replay.
        strobe_arm(64);
        te1=$realtime; pulse(7); #(48*TCLK);
        strobe_arm(0);
        #(650*TCLK); strobe_status;
        check(st[0][4] && !st[0][1] && st[1] == ((n_prev+2)%16) && la[4] === 1'b1 && t_chg[4] > te1 + 600*TCLK,
              "overlapping disarm dropped, multi-frame replay completed");

        // Cover every ns of a clock, alternating levels and wrapping the count.
        n_prev = st[1];
        for (phase=0; phase<TCLK; phase=phase+1) begin
            in9=0;
            arm1(8'h40, 4, phase[0]);
            cmdn({8'h59, 8'h48}, 2);
            @(posedge dut.clk); #(phase+0.25); in9=1; te1=$realtime;
            if (phase==0) begin
                wait(busy === 1'b1);
                strobe_status;
                check(!st[0][5], "BUSY alone does not acknowledge completion");
            end
            #(70*TCLK);
            lat=(t_chg[4]-te1)/TCLK;
            check(la[4] === phase[0] && lat >= 31 && lat <= 32, "phase sweep latency");
            strobe_status;
            check(st[1] == ((n_prev+phase+1)%16) && st[0] == (phase==0 ? 8'h30 : 8'h20),
                  "edge acknowledgement and modulo-16 count");
            cmdn({8'h00, 8'h48}, 2);
        end
        if (errors == 0) $display("PASS: tb_top_strobe");
        else $display("FAIL: tb_top_strobe, %0d error(s)", errors);
        $finish;
    end
    initial begin #40000000; $display("FAIL: tb_top_strobe timeout"); $finish; end
endmodule
