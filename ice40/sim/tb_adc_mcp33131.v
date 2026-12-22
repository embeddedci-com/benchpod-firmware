// tb_adc_mcp33131.v — self-checking testbench for adc_mcp33131.
// Presents a known 16-bit word on SDO (MSB-first, shifted on the engine's SCLK
// falling edge) and checks the captured `sample` matches after one conversion,
// then checks the free-running sample period is EXACTLY `divider` clocks — the firmware
// reports the ADC rate as 24 MHz / divider. Firmware uses periods >= 54. Smaller
// dividers saturate at 53 clocks. The engine's SDO pad uses the cells model.
// The zero-delay SDO here checks function; tb_adc_timing checks the sampling point.
`timescale 1ns/1ps
module tb_adc_mcp33131;
    reg clk = 0;
    always #10 clk = ~clk;

    reg         rst = 1, en = 0;
    reg  [15:0] divider = 16'd100;
    wire        cnvst, sclk, sdi;
    reg         sdo_r;
    wire [15:0] sample;
    wire        sample_stb;

    localparam [15:0] PATTERN = 16'hA53C;
    reg [15:0] sr;
    // load the pattern when the read phase begins (CNVST falls), present MSB,
    // shift on each SCLK falling edge so the bit is stable on the rising edge.
    always @(negedge cnvst) sr = PATTERN;
    always @(negedge sclk)  sr = {sr[14:0], 1'b0};
    always @(*) sdo_r = sr[15];

    reg restart = 1'b0;
    adc_mcp33131 dut (
        .clk(clk), .rst(rst), .en(en), .divider(divider), .quiet(1'b0), .quiet_run(1'b0), .restart(restart),
        .adc_cnvst(cnvst), .adc_sclk(sclk), .adc_sdi(sdi), .adc_sdo(sdo_r),
        .sample(sample), .sample_stb(sample_stb)
    );

    integer errors = 0;
    integer cyc = 0;
    always @(posedge clk) cyc = cyc + 1;

    // Measure the strobe-to-strobe period (in clocks) at `div`; expect `want`.
    // Gateware <= v31 took div+1 (the registered period_zero flag added a cycle).
    task check_period(input [15:0] div, input integer want);
        integer t0, k;
        begin
            divider = div;
            @(posedge sample_stb); @(posedge sample_stb);   // settle onto the new divider
            @(posedge sample_stb); t0 = cyc;
            for (k = 0; k < 3; k = k + 1) begin
                @(posedge sample_stb);
                if (cyc - t0 !== want) begin
                    $display("FAIL tb_adc_mcp33131: divider %0d period %0d clocks (want %0d)",
                             div, cyc - t0, want);
                    errors = errors + 1;
                end
                t0 = cyc;
            end
        end
    endtask

    task restart_sweep(input integer period, input integer latency);
        // v52: restart (the capture's t0) at every phase of a conversion and of its read: the
        // next strobe always comes the same number of clocks later, and carries a good sample.
        begin
            integer ph, t_r, lat, lat0;
            divider = period;
            @(posedge sample_stb); @(posedge sample_stb);
            lat0 = period - 3 + latency;
            for (ph = 0; ph < period; ph = ph + 1) begin
                @(posedge sample_stb);
                repeat (ph) @(posedge clk);
                @(negedge clk) restart = 1'b1;
                @(posedge clk); t_r = cyc;
                @(negedge clk) restart = 1'b0;
                @(posedge sample_stb); lat = cyc - t_r;
                #1;
                if (lat != lat0 || sample !== PATTERN) begin
                    $display("FAIL tb_adc_mcp33131: restart %0d clk into a period: strobe %0d clk later (want %0d), sample %04h",
                             ph, lat, lat0, sample);
                    errors = errors + 1;
                end
            end
        end
    endtask

    initial begin
        repeat (4) @(posedge clk); rst = 0;
        @(posedge clk); en = 1;
        @(posedge sample_stb);
        #1;
        if (sample !== PATTERN) begin
            $display("FAIL tb_adc_mcp33131: sample = %04h (want %04h)", sample, PATTERN);
            errors = errors + 1;
        end

        check_period(16'd100, 100);
        check_period(16'd61,   61);
        check_period(16'd60,   60);
        check_period(16'd59,   59);
        check_period(16'd55,   55);
        check_period(16'd54,   54);   // supported fast floor
        check_period(16'd2,    53);   // below the firmware floor: back-to-back conversions (v75: 53)
        check_period(16'd240, 240);   // 100 kS/s
        check_period(16'd1,    53);   // v52: 0 and 1 wrapped the countdown (a 65536-clock period)
        check_period(16'd0,    53);

        restart_sweep(100, 59);
        restart_sweep(60, 59);
        for (integer div = 54; div < 60; div = div + 1) begin
            check_period(div, div);
            restart_sweep(div, 53);
            // Return to normal conversion timing after every fast rate.
            check_period(60, 60);
        end

        if (errors == 0)
            $display("PASS tb_adc_mcp33131: sample = %04h, period == divider (>= 54; back-to-back 53 below, 0/1 too), restart latency fixed", PATTERN);
        else
            $display("FAIL tb_adc_mcp33131: %0d error(s)", errors);
        $finish;
    end

    initial begin #5000000 $display("FAIL tb_adc_mcp33131: timeout"); $finish; end
endmodule
