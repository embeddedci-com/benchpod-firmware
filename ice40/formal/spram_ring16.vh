    // Include the wrap bit. The read occupies the port through S_RD2.
    wire [AW:0] f_fill = wr_ptr - rd_ptr;
    initial assume(rst);
    reg f_valid = 0;
    always @(posedge clk) begin
        f_valid <= 1;
        if (f_valid) begin
            assert(f_fill <= DEPTH);
            assert(cnt_nz == (f_fill != 0));
            assert(cnt_nfull == (f_fill != DEPTH));
            assert(!(do_write && do_read));
            assert(!do_write || f_fill < DEPTH);
            if (st == S_RD1 || st == S_RD2)
                assert(f_fill != 0 && !out_word_v && !sram_we);
            if ($past(!rst && in_stb && in_full))
                assert(overflow && !lo_v);
            if ($past(!rst && out_word_v && out_full))
                assert(out_word_v && out_data == $past(out_data));
        end
    end
