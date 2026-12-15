    initial assume(rst);
    reg f_valid = 0;
    always @(posedge clk) begin
        f_valid <= 1;
        if (f_valid) begin
            assert(!(rd_gnt && wr_gnt));
            assert(!(rd_gnt && wr_busy));
            assert(!(wr_gnt && rd_busy));
            if ($past(!rst && owner == RD && rd_busy)) assert(owner == RD);
            if ($past(!rst && owner == WR && wr_busy)) assert(owner == WR);
        end
    end
