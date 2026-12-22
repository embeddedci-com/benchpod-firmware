    initial assume(rst);
    reg f_valid = 0;
    reg [5:0] f_high = 0, f_bits = 0;
    always @(posedge clk) begin
        assume(!quiet && !quiet_run);
        f_valid <= 1;
        if (f_valid) begin
            assert(!(adc_cnvst && adc_sclk));
            assert(!(adc_sclk && $past(adc_sclk)));
            if (adc_cnvst) begin
                f_high <= f_high + 1;
                f_bits <= 0;
            end else f_high <= 0;
            if (adc_sclk) f_bits <= f_bits + 1;
            if (st == S_LEAD) assert(f_high == (fast_conv ? 19 : 25));
            if (sample_stb) assert(f_bits == 16 && !adc_sclk && !adc_cnvst);
        end
    end
