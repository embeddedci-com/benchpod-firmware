    initial assume(rst48);
    reg f_valid = 0;
    reg [6:0] f_pub = 0;
    always @(posedge clk48) begin
        if (rst48) f_pub <= 0;
        else begin
            if (tlm_stb) assert(!(|f_pub));
            f_pub <= {f_pub[5:0],tlm_stb};
            if (!tlm_stb && !$past(rst48))
                assert({v_out,in_used,tripped} == $past({v_out,in_used,tripped}));
        end
        f_valid <= 1;
        if (f_valid) begin
            assert(tick_z == (tick_cnt == 0));
            if ($past(rst48 || !arm)) begin
                assert(!trip_l && st == S_IDLE);
                assert(tick_cnt == $past(tick_div));
            end else begin
                if ($past(st == S_IDLE)) begin
                    if ($past(tick_cnt == 0)) begin
                        assert(st == S_IMUL && tick_cnt == $past(tick_div));
                    end else begin
                        assert(st == S_IDLE && tick_cnt == $past(tick_cnt) - 16'd1);
                    end
                end else assert(tick_cnt == $past(tick_cnt));
                if ($past(trip_l)) assert(trip_l);
                if ($past(st == S_RDLO && map_en && trip_en && lut_raddr[ADDR_W-1:1] >= in_trip))
                    assert(st == S_RDHI && trip_pending);
                if ($past(st == S_RDHI && trip_pending)) assert(trip_l);
                if ($past(st == S_CLAMP && trip_l)) assert(v == $past(vmin) && trip_pub);
            end
        end
    end
