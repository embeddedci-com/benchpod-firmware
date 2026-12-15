// Cross independent reference and LA phases against divider lag and
// pair transport. Use a short counter to force frequent wraparound.
`timescale 1ps/1ps
module tb_phase_skew;
    localparam T = 41668;
    reg clk48 = 0, div = 0;
    always #(T/4) clk48 = !clk48;
    always @(posedge clk48) div <= ~div;
    integer lag, transport;
    wire clk, half_in, half_out;
    assign #(lag) clk = div;
    assign #(transport) half_in = half_out;
    reg pin = 0, strobe = 0, rst = 1, cfg = 0;
    reg [1:0] mode;
    reg apply_edge = 0, cs = 0, arm = 0, load = 0;
    reg [7:0] data = 0;
    reg q1, q2;
    always @(posedge clk) begin
        q1 <= pin;
        q2 <= q1;
    end
    la48_sampler #(.N(1)) sampler(.clk48(clk48), .clkdiv(div), .la_in(pin), .pb(half_out));
    strobe_apply #(.TW(6)) dut(
        .clk(clk), .rst(rst), .strobe_in(strobe), .s_rx_byte(data),
        .s_rx_valid(1'b0), .s_cs_active(cs), .arm_begin(arm), .ld_we(load),
        .edge_stb(cfg), .edge_cfg({1'b1,apply_edge,mode,4'd0}), .la_levels({13'b0,q2}),
        .la_half({13'b0,half_in}), .cap_go(1'b0), .rd_adv(1'b0));
    integer i, j, k, pos, trial, wraps, delta, err;
    reg [5:0] base;
    time t0, te;
    initial begin
        trial = 0;
        wraps = 0;
        for (k=0; k<5; k=k+1) begin
            lag = k * 2500;
            transport = k * 3500;
            repeat(8) @(negedge clk);
            rst = 0;
            for (i=1; i<T; i=i+4000)
            for (pos=0; pos<46; pos=pos+1) begin
                // Approach both sample boundaries from either side.
                case (pos)
                    42: j = T/2 - lag - 1;
                    43: j = T/2 - lag + 1;
                    44: j = T - 1;
                    45: j = T/2 - lag + 100;
                    default: j = 1 + pos*1000;
                endcase
                // Reference and LA clocks are deliberately not phase matched.
                @(posedge clk); #(i); strobe = 1; t0 = $time;
                repeat(4) @(negedge clk);
                strobe = 0;
                base = dut.ts_apply;
                mode = trial % 3 == 0 ? 3 : (pin ? 2 : 1);
                cfg = 1;
                @(negedge clk); cfg = 0;
                repeat(2) @(posedge clk);
                #(j); pin = !pin; te = $time;
                repeat(5) @(negedge clk);
                if (^base === 1'bx || ^dut.ts_apply === 1'bx ||
                    dut.e_hit !== 1 || dut.phase !== {1'b1, j < T/2-lag})
                    $fatal(1,"phase lag=%d transport=%d j=%d",lag,transport,j);
                if (dut.ts_apply < base) wraps = wraps + 1;
                delta = (dut.ts_apply - base) & 63;
                err = delta*T + (dut.phase[0] ? -T/4 : T/4) - (te-t0);
                if (err > 3*T/4+lag || err < -3*T/4-lag)
                    $fatal(1,"relative timestamp error %d ps",err);
                trial = trial + 1;
            end
        end
        if (!wraps) $fatal(1,"no wraps");
        // Force pending replay across a counter wrap. Rearm twice
        // without a gap so only the last edge configuration can fire.
        @(negedge clk); arm = 1; cs = 1;
        @(negedge clk); arm = 0; load = 1; data = 1;
        @(negedge clk); data = 8'h01;
        @(negedge clk); load = 0; cs = 0;
        @(negedge clk); mode = 0; cfg = 1;
        @(negedge clk); mode = 3; apply_edge = 1;
        @(negedge clk); cfg = 0; cs = 1;
        repeat (4) @(negedge clk);
        while (dut.now != 54) @(negedge clk);
        @(posedge clk); #100; pin = !pin;
        repeat (5) @(negedge clk);
        if (dut.pend !== 1 || dut.phase !== 3 || dut.ts_apply !== 57)
            $fatal(1,"deferred phase %b timestamp %d",dut.phase,dut.ts_apply);
        repeat (12) @(negedge clk);
        cs = 0;
        repeat (30) @(negedge clk);
        if (dut.n_apply !== 1 || dut.phase !== 3 || dut.ts_apply !== 57)
            $fatal(1,"replay changed timestamp or phase across wrap");
        $display("PASS phase skew: %d trials including %d wraps",trial,wraps);
        $finish;
    end
    initial #2000000000 $fatal(1,"timeout");
endmodule
