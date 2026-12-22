    // Prove the data and OE presented to every registered pad. The physical
    // SB_IO delay is outside the model. No assumptions on lower-priority
    // drivers, the CS value, or the order of channel changes.
    reg f_valid = 0;
    always @(posedge clk) begin
        f_valid <= !rst;
        assume(!swd_cs_spi || swd_cs_active);
    end
    genvar p;
    generate for (p = 0; p < N; p = p + 1) begin : f_cs
        wire slot = swd_cs_active && swd_cs_ch == p;
        wire spi = slot && swd_cs_spi;
        wire higher = swd_active && (swd_clk_ch == p || swd_dio_ch == p);
        always @(posedge clk) if (f_valid && !rst && !higher) begin
            if (slot) begin
                assert(eff_out[p] == swd_cs_val);
                // TMS drives immediately. SPI needs a preload on this pad.
                assert(eff_oe[p] == (!spi || $past(spi)));
            end else if ($past(spi)) begin
                assert(!eff_oe[p]);
                assert(eff_out[p] == $past(swd_cs_val));
            end
        end
    end endgenerate
