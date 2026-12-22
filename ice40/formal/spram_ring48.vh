    initial assume(rst);
    reg f_valid = 0;
    always @(posedge clk) begin
        f_valid <= 1;
        if (f_valid) begin
            assert(fill <= DEPTH);
            assert(!(do_write && do_read));
            assert(!do_read || (fill != 0 && !hold_out));
            assert(!do_write || fill < DEPTH);
            assert(!(rd1 && nxt_v));
            if ($past(!rst && do_write && pre_drop))
                assert(fill == $past(fill));
            if ($past(!rst && in_stb && !in_rdy)) assert(overflow);
            if ($past(!rst && out_v && out_full))
                assert(out_v && out_data == $past(out_data));
        end
    end
