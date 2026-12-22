    initial assume(rst);
    reg f_valid = 0;
    always @(posedge clk) begin
        f_valid <= 1;
        // SPI pushes are separated by many clocks. The pending write
        // consumes the byte one clock later.
        if (f_valid && $past(we)) assume(!we);
        if (f_valid) begin
            assert(!(do_rd && do_wr));
            assert(!do_rd || (mlevel != 0 && (!hv || pop)));
            assert(!do_wr || !full);
            if ($past(!rst && we && full)) assert(!wpend);
            if ($past(!rst && we && !full)) assert(wpend);
        end
    end
