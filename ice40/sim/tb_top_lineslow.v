// ============================================================================
// tb_top_lineslow.v — module lines low (v69): OP_DAC_CTRL flags bits 4 and 5, read back in
// TRIGGER_STATUS bit2, on the whole top, in all three images (make topmodlowtest).
//
// With the analog module's power off, every line the FPGA drives into it must be low.  Checked on
// the pins:
//   * after configuration the lines are as they always were (SDI and SYNC high, the ADC running),
//     and other DAC_CTRL flags, or bit5 without bit4, change nothing;
//   * from the command on, all six lines stay low: entered from idle, mid-conversion, mid-frame,
//     in a running stream and right after a static frame with DIN high, at swept phases;
//   * while low, nothing raises them: DAC start, static frame, stop, divider changes, an LA-only
//     capture.  A CAPTURE_TEST ramp capture still finishes with the pins low;
//   * on release SDI is high at least 2 clk before CNVST rises, SYNC rises with SCLK low, nothing
//     dropped is replayed, the ADC runs at its period and its samples are right (the MCP33131
//     model), and the next static frame is whole;
//   * all of it again, several times, with different dividers, codes and phases.
// ============================================================================
`timescale 1ns/1ps
module tb_top_lineslow;
    reg clk48 = 1'b0;
    always #10 clk48 = ~clk48;

    reg  sck = 1'b0, mosi = 1'b0, csn = 1'b1, bus_own = 1'b0;
    wire adc_sdo;
    wire miso, busy, adc_cnvst, adc_sclk, adc_sdi, dac_sync, dac_sclk, dac_din, led_g, led_b, led_r;
    wire psram_sclk, psram_cs, psram_io0, psram_io1, psram_io2, psram_io3;
    reg  [13:0] la_drv = 14'h0000;
    wire [13:0] la = la_drv;

    top dut (
        .clk48(clk48), .sck(sck), .mosi(mosi), .miso(miso), .csn(csn), .busy(busy), .bus_own(bus_own),
        .adc_cnvst(adc_cnvst), .adc_sclk(adc_sclk), .adc_sdi(adc_sdi), .adc_sdo(adc_sdo),
        .dac_sync(dac_sync), .dac_sclk(dac_sclk), .dac_din(dac_din),
        .psram_sclk(psram_sclk), .psram_cs(psram_cs), .psram_io0(psram_io0), .psram_io1(psram_io1),
        .psram_io2(psram_io2), .psram_io3(psram_io3), .la(la),
        .led_g(led_g), .led_b(led_b), .led_r(led_r));

    reg  [15:0] code = 16'hA53C;
    wire sdi_ok, conv_active, bit_evt, chg_evt;
    mcp33131_model adc (
        .cnvst(adc_cnvst), .sclk(adc_sclk), .sdi(adc_sdi), .analog_code(code),
        .sdo(adc_sdo), .bit_evt(bit_evt), .chg_evt(chg_evt),
        .conv_active(conv_active), .sdi_ok(sdi_ok));

    localparam SPI_HALF = 200;
    integer errors = 0;
    task check(input [8*56-1:0] what, input integer got, input integer want);
        if (got !== want) begin
            $display("FAIL tb_top_lineslow: %0s: got %0d, want %0d (%0t)", what, got, want, $time);
            errors = errors + 1;
        end
    endtask

    // ---- SPI ----
    task spi_byte(input [7:0] tx, output [7:0] rx);
        integer b; begin
            for (b = 7; b >= 0; b = b - 1) begin
                mosi = tx[b]; #(SPI_HALF); sck = 1'b1; rx[b] = miso; #(SPI_HALF); sck = 1'b0;
            end
        end
    endtask
    reg [7:0] junk;
    task cs_lo; begin csn = 1'b0; #(SPI_HALF); end endtask
    task cs_hi; begin #(SPI_HALF); csn = 1'b1; #(4*SPI_HALF); end endtask
    task rd(input [7:0] op, output [7:0] r); begin cs_lo; spi_byte(op, junk); spi_byte(8'h00, r); cs_hi; end endtask
    task cmd0(input [7:0] op); begin cs_lo; spi_byte(op, junk); cs_hi; end endtask
    task dac_ctrl(input [7:0] flags, input [7:0] ctrl, input [15:0] c);
        begin
            cs_lo; spi_byte(8'h38, junk); spi_byte(flags, junk); spi_byte(ctrl, junk);
            spi_byte(c[7:0], junk); spi_byte(c[15:8], junk); cs_hi;
        end
    endtask
    task start_dac(input [15:0] n, input [15:0] div);
        begin
            cs_lo; spi_byte(8'h11, junk); spi_byte(n[7:0], junk); spi_byte(n[15:8], junk);
            spi_byte(div[7:0], junk); spi_byte(div[15:8], junk); cs_hi;
        end
    endtask
    task load_wave(input [15:0] v);   // 2 samples
        begin
            cs_lo; spi_byte(8'h10, junk); spi_byte(8'd4, junk); spi_byte(8'd0, junk);
            spi_byte(v[7:0], junk); spi_byte(v[15:8], junk);
            spi_byte(~v[7:0], junk); spi_byte(~v[15:8], junk); cs_hi;
        end
    endtask
    task capture(input [23:0] na, input [15:0] da, input [23:0] nl, input [15:0] dl);
        begin
            cs_lo; spi_byte(8'h31, junk);
            spi_byte(na[7:0], junk); spi_byte(na[15:8], junk); spi_byte(na[23:16], junk);
            spi_byte(da[7:0], junk); spi_byte(da[15:8], junk);
            spi_byte(nl[7:0], junk); spi_byte(nl[15:8], junk); spi_byte(nl[23:16], junk);
            spi_byte(dl[7:0], junk); spi_byte(dl[15:8], junk); cs_hi;
        end
    endtask
    task test_ramp(input on); begin cs_lo; spi_byte(8'h23, junk); spi_byte({7'd0, on}, junk); cs_hi; end endtask
    reg [7:0] st;
    task lines(input low);   // set, and read it back as the firmware does
        begin
            dac_ctrl(low ? 8'h30 : 8'h10, 8'h00, 16'h0000);
            rd(8'h34, st); check("TRIGGER_STATUS", st, low ? 8'h04 : 8'h00);
        end
    endtask

    // ---- pins ----
    wire any_high = adc_cnvst | adc_sclk | adc_sdi | dac_sync | dac_sclk | dac_din;
    // quiet = the register has been 1 for 8 clk48: from then on no pin may be anything but 0
    reg [7:0] low_q = 8'h00;
    always @(posedge clk48) low_q <= {low_q[6:0], dut.lines_low};
    wire quiet = &low_q & dut.lines_low;
    integer bad = 0;
    always @(any_high or quiet) if (quiet && any_high !== 1'b0) bad = bad + 1;

    // the ADC: CNVST period, and how long SDI was high when it rises
    integer n_cnv = 0, cnv_per = 0;
    time t_cnv = 0, t_sdi = 0, sdi_lead = 0;
    always @(posedge adc_sdi) t_sdi = $time;
    reg first_cnv = 1'b0;
    always @(posedge adc_cnvst) begin
        cnv_per = ($time - t_cnv) / 40; t_cnv = $time; n_cnv = n_cnv + 1;   // clk periods (here 40 ns)
        if (first_cnv) begin sdi_lead = $time - t_sdi; first_cnv = 1'b0; end
        if (adc_sdi !== 1'b1) begin
            $display("FAIL tb_top_lineslow: CNVST rose with SDI low (%0t)", $time); errors = errors + 1;
        end
    end
    integer n_stb = 0;
    always @(posedge dut.clk) if (dut.adc_sample_stb) n_stb = n_stb + 1;

    // the DAC: whole frames (24 SCLK falls while SYNC is low), SCLK edges, SCLK at SYNC's rise
    integer falls = 0, n_frames = 0, n_sclk = 0, sync_rise_sclk = 0;
    reg [23:0] sr = 24'd0, frame = 24'd0;
    always @(negedge dac_sync) falls = 0;
    always @(posedge dac_sclk) n_sclk = n_sclk + 1;
    always @(negedge dac_sclk) if (!dac_sync) begin
        sr = {sr[22:0], dac_din}; falls = falls + 1;
        if (falls == 24) begin frame = sr; n_frames = n_frames + 1; end
    end
    always @(posedge dac_sync) if (dac_sclk !== 1'b0) sync_rise_sclk = sync_rise_sclk + 1;

    task expect_active(input integer period);
        integer n0; begin
            check("SDI high", adc_sdi, 1);
            check("SYNC high", dac_sync, 1);
            n0 = n_cnv; #(period * 40 * 12);
            check("the ADC runs", (n_cnv - n0) >= 10, 1);
            check("its period", cnv_per, period);
            check("its sample", dut.adc_sample, code);
        end
    endtask

    integer k, n0, f0, s0, b0, waits;
    reg [7:0] r;

    // Everything that could raise a line while they are low.
    task poke(input [15:0] adiv);
        begin
            n0 = n_cnv; s0 = n_sclk; f0 = n_frames;
            check("every line low", any_high, 0);
            load_wave(16'hFFFF);
            start_dac(16'd2, 16'd4);        #20000;
            rd(8'h03, r); check("DAC_RUN stays 0", r[0], 0);
            dac_ctrl(8'h02, 8'h10, 16'hFFFF); #10000;   // a static frame
            dac_ctrl(8'h0D, 8'h12, 16'hFFFF); #2000;    // the stream control byte and the SCLK mode
            dac_ctrl(8'h20, 8'h00, 16'h0000);           // bit5 without bit4
            rd(8'h34, r); check("still set after other DAC_CTRL flags", r, 8'h04);
            capture(24'd0, 16'd60, 24'd16, 16'd2); #20000;   // LA only
            rd(8'h03, r); check("an LA-only capture finishes", r[2:1], 2'b10);
            check("no ADC strobe, no CNVST", (n_cnv - n0), 0);
            b0 = n_stb;
            #20000; check("the ADC engine is stopped", n_stb - b0, 0);
            // the self-test ramp: the capture finishes, with the pins low
            test_ramp(1'b1);
            capture(24'd16, adiv, 24'd0, 16'd2);
            waits = 0; r = 8'h02;
            while (r[2:1] != 2'b10 && waits < 60) begin rd(8'h03, r); waits = waits + 1; end
            check("a CAPTURE_TEST ramp capture finishes", r[2:1], 2'b10);
            check("without overflow", r[5], 0);
            check("the engine paced it", (n_stb - b0) >= 16, 1);
            test_ramp(1'b0);
            #4000; b0 = n_stb; #20000;
            check("and stops again after it", n_stb - b0, 0);
            cmd0(8'h12); #2000;             // STOP_DAC
            check("no CNVST edge at all", n_cnv - n0, 0);
            check("no SCLK edge at all", n_sclk - s0, 0);
            check("no frame", n_frames - f0, 0);
            check("every line still low", any_high, 0);
        end
    endtask

    task release_and_check(input [15:0] adiv, input [15:0] c);
        begin
            code = c;
            s0 = n_sclk; f0 = n_frames; first_cnv = 1'b1; sdi_lead = 0; sync_rise_sclk = 0;
            lines(1'b0);
            #20000;
            check("SDI high 2 clk or more before CNVST", sdi_lead >= 80, 1);
            check("SYNC rose with SCLK low", sync_rise_sclk, 0);
            check("nothing dropped is replayed", n_sclk - s0, 0);
            rd(8'h03, r); check("the DAC is idle", r[0], 0);
            expect_active(adiv);
            // the next static frame is whole and right
            f0 = n_frames;
            dac_ctrl(8'h02, 8'h14, ~c); #5000;
            check("one frame", n_frames - f0, 1);
            check("its bits", frame, {8'h14, ~c});
        end
    endtask

    initial begin
        #5000;
        // 1. after configuration: as before v69
        rd(8'h34, st); check("power-up: TRIGGER_STATUS", st, 8'h00);
        expect_active(60);
        dac_ctrl(8'h20, 8'h00, 16'h0000);
        rd(8'h34, st); check("bit5 without bit4: no change", st, 8'h00);
        expect_active(60);

        // 2. off and on again, entered from a different state each time
        for (k = 0; k < 8; k = k + 1) begin
            case (k % 4)
                0: begin end                                          // the DAC idle, the ADC mid-period
                1: begin load_wave(16'h8001 + k); start_dac(16'd2, 16'd4); #(3000 + k * 70); end   // streaming
                2: begin dac_ctrl(8'h02, 8'h10, 16'hFFFF); #(2000 + k * 30); end   // DIN left high
                3: begin load_wave(16'hFFFF); start_dac(16'd2, 16'd900); #(1000 + k * 130); end    // slow stream
            endcase
            if (k % 4 == 2) check("DIN idles high after a frame that ends in 1", dac_din, 1);
            #(k * 173);                                               // the phase of the command
            lines(1'b1);
            #1000;
            poke(16'd60 + 16'd13 * k);
            release_and_check(16'd60 + 16'd13 * k, 16'h1357 * (k + 1));
        end

        // 3. set twice, cleared twice: no change, no glitch
        lines(1'b1); lines(1'b1); #2000; check("set twice: low", any_high, 0);
        lines(1'b0); lines(1'b0); #20000; check("cleared twice: SDI high", adc_sdi, 1);

        // 4. the level changes at every phase of a conversion (the ADC at its 60 clk floor) and of
        //    a stream, without waiting for anything
        capture(24'd2, 16'd60, 24'd0, 16'd2); #20000;
        for (k = 0; k < 130; k = k + 1) begin
            if (k == 65) begin load_wave(16'hFFFF); end
            if (k >= 65) start_dac(16'd2, 16'd4);
            #(k * 20);
            @(posedge dut.clk); #1 force dut.engines_i.dispatch_i.lines_low = 1'b1;
            #2000; check("phase sweep: low", any_high, 0);
            @(posedge dut.clk); #1 force dut.engines_i.dispatch_i.lines_low = 1'b0;
            #3000; check("phase sweep: SDI high", adc_sdi, 1); check("phase sweep: SYNC high", dac_sync, 1);
        end
        release dut.engines_i.dispatch_i.lines_low;
        #20000;
        check("pins high while low is set (count)", bad, 0);
        check("SYNC always rose with SCLK low", sync_rise_sclk, 0);

        if (errors == 0) $display("PASS tb_top_lineslow: the six module lines stay low, the ramp self-test still runs, and the ADC and DAC come back whole");
        else             $display("FAIL tb_top_lineslow: %0d error(s)", errors);
        $finish;
    end
    initial begin #60000000 $display("FAIL tb_top_lineslow: timeout"); $finish; end
endmodule
