    initial assume(rst);
    reg f_spent = 0, f_valid = 0;
    always @(posedge clk) begin
        f_valid <= 1;
        if (rst || arm_begin) f_spent <= 0;
        else if (go) f_spent <= 1;
        if (f_valid && !rst) begin
            assert(!(go && f_spent));
            assert(!(go && s_cs_active));
            if ($past(!rst && !edge_stb && e_fire)) begin
                assert(e_hit && ts_apply == $past(now));
                if ($past(fine)) assert(phase == {1'b1,$past(half16[e_ch] == e_lvl)});
            end
            if ($past(!rst && !edge_stb && pend && e_hit && e_apply && armed)) begin
                assert(ts_apply == $past(ts_apply));
                assert(phase == $past(phase));
            end
        end
    end
