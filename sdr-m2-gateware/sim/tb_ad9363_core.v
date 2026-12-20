// Testbench: ad9363_core against the AD9363 CMOS interface model.
//
// Cases: RX 1R1T / 2R2T (50 % and pulse frames), frame starting on either DATA_CLK edge, RX
// negation, TX 1R1T / 2R2T through the model's decoder, FB_CLK setup/hold at the model for both
// fb_clk_inv settings, PRBS through the digital loopback and with an injected bit error, IDELAY
// load/readback.
`timescale 1ps / 1ps

module tb_ad9363_core;

    // ------------------------------------------------------------ clocks, DUT, model
    reg sys_clk = 1'b0;
    always #4000 sys_clk = ~sys_clk;     // 125 MHz

    reg        run = 1'b0;
    reg        r2 = 1'b0, start_fall = 1'b0, frame_pulse = 1'b0;
    reg [1:0]  rx_mode = 2'd0;

    wire        data_clk, rx_frame, fb_clk, tx_frame;
    wire [11:0] rx_data_m, tx_data;
    reg  [11:0] err_mask = 12'd0;
    wire [11:0] rx_data = rx_data_m ^ err_mask;

    wire        m_strobe;
    wire [11:0] m_i0, m_q0, m_i1, m_q1;
    wire [15:0] m_frames;

    reg  [31:0] fb_dly = 32'd2100;   // AD9363 reg 0x007 FB_CLK delay, ps (driver default 0x70: 7 steps, about 0.3 ns each)

    ad9363_cmos_model #(.T_CLK(16276), .T_DDRX(1500)) model (   // tDDRX at its data sheet max
        .fb_dly_ps (fb_dly),
        .run (run), .r2 (r2), .start_fall (start_fall), .frame_pulse (frame_pulse),
        .rx_mode (rx_mode),
        .data_clk (data_clk), .rx_frame (rx_frame), .rx_data (rx_data_m),
        .fb_clk (fb_clk), .tx_frame (tx_frame), .tx_data (tx_data),
        .tx_strobe (m_strobe), .tx_i0 (m_i0), .tx_q0 (m_q0), .tx_i1 (m_i1), .tx_q1 (m_q1),
        .tx_frames (m_frames)
    );

    reg        rst = 1'b1;
    reg [1:0]  rx_neg = 2'd0, tx_neg = 2'd0, tx_src = 2'd0;
    reg        fb_inv = 1'b0, tx_en = 1'b0, prbs_clr = 1'b0;
    reg [12:0] dly_ld = 13'd0;
    reg [4:0]  dly_val = 5'd0;

    wire        clk;
    wire [63:0] rx_word;
    wire        rx_valid, tx_ready, locked, reset_active, r2_active;
    reg  [63:0] tx_word;
    wire [15:0] frame_errs, underflows;
    wire [31:0] prbs_errs, prbs_words;
    wire [64:0] dly_cnt;

    ad9363_core dut (
        .data_clk_pad (data_clk), .fb_clk_pad (fb_clk), .rx_frame_pad (rx_frame),
        .rx_data_pad (rx_data), .tx_frame_pad (tx_frame), .tx_data_pad (tx_data),
        .clk (clk), .rst_async (rst),
        .reset_active (reset_active), .r2_active (r2_active),
        .cfg_r2 (r2), .cfg_rx_neg (rx_neg), .cfg_tx_neg (tx_neg), .cfg_fb_clk_inv (fb_inv),
        .cfg_tx_en (tx_en), .cfg_tx_src (tx_src), .cfg_prbs_clr (prbs_clr),
        .rx_data (rx_word), .rx_valid (rx_valid),
        .tx_data (tx_word), .tx_valid (1'b1), .tx_ready (tx_ready),
        .rx_locked (locked), .rx_frame_errs (frame_errs), .tx_underflows (underflows),
        .prbs_errs (prbs_errs), .prbs_words (prbs_words),
        .dly_clk (sys_clk), .dly_ld (dly_ld), .dly_val (dly_val), .dly_cnt (dly_cnt)
    );

    integer fails = 0;
    task fail(input [8*80-1:0] msg);
        begin
            $display("FAIL: %0s", msg);
            fails = fails + 1;
        end
    endtask

    // ------------------------------------------------------------ sample functions
    function [11:0] rxs;   // the model's RX samples
        input integer n, k;
        case (k)
        0: rxs = (n * 7  + 1) & 12'hfff;
        1: rxs = (n * 13 + 5) & 12'hfff;
        2: rxs = (n * 11 + 3) & 12'hfff;
        default: rxs = (n * 17 + 9) & 12'hfff;
        endcase
    endfunction

    function [11:0] txs;   // what the testbench transmits
        input integer n, k;
        txs = (n * 5 + k * 1000 + 77) & 12'hfff;
    endfunction

    function [11:0] sneg;
        input [11:0] x;
        sneg = (x == 12'h800) ? 12'h7ff : -x;
    endfunction

    // ------------------------------------------------------------ RX checker
    integer rx_n = -1, rx_words = 0, rx_bad = 0;
    reg     rx_check = 1'b0;

    function sxok;
        input [15:0] v;
        sxok = (v[15:12] == {4{v[11]}});
    endfunction

    always @(posedge clk) begin
        if (rx_check && rx_valid) begin : chk
            reg [11:0] ia, qa, ib, qb, e_ia, e_qa, e_ib, e_qb;
            integer n, step;
            ia = rx_word[11:0];  qa = rx_word[27:16];
            ib = rx_word[43:32]; qb = rx_word[59:48];
            step = r2 ? 1 : 2;
            if (rx_n < 0) begin
                // find n from I_a
                for (n = 0; n < 4096; n = n + 1)
                    if ((rx_neg[0] ? sneg(rxs(n, 0)) : rxs(n, 0)) == ia) rx_n = n;
            end
            n = rx_n;
            e_ia = rxs(n, 0);
            e_qa = rxs(n, 1);
            e_ib = r2 ? rxs(n, 2) : rxs(n + 1, 0);
            e_qb = r2 ? rxs(n, 3) : rxs(n + 1, 1);
            if (rx_neg[0]) begin e_ia = sneg(e_ia); e_qa = sneg(e_qa); end
            if (rx_neg[0] && !r2) begin e_ib = sneg(e_ib); e_qb = sneg(e_qb); end
            if (rx_neg[1] && r2) begin e_ib = sneg(e_ib); e_qb = sneg(e_qb); end
            if ({ia, qa, ib, qb} !== {e_ia, e_qa, e_ib, e_qb} ||
                !sxok(rx_word[15:0]) || !sxok(rx_word[31:16]) ||
                !sxok(rx_word[47:32]) || !sxok(rx_word[63:48])) begin
                rx_bad = rx_bad + 1;
                if (rx_bad < 4)
                    $display("  rx mismatch n=%0d got %h %h %h %h exp %h %h %h %h", n,
                             ia, qa, ib, qb, e_ia, e_qa, e_ib, e_qb);
            end
            rx_n = (n + step) % 4096;
            rx_words = rx_words + 1;
        end
    end

    // ------------------------------------------------------------ TX source and checker
    integer tx_m = 0;
    always @(posedge clk) begin
        if (rst) begin
            tx_m <= 0;
        end else if (tx_ready) begin
            tx_m <= tx_m + 1;
        end
    end
    always @* begin
        if (r2)
            tx_word = {4'd0, txs(tx_m, 3), 4'd0, txs(tx_m, 2), 4'd0, txs(tx_m, 1), 4'd0, txs(tx_m, 0)};
        else
            tx_word = {4'd0, txs(2*tx_m+1, 1), 4'd0, txs(2*tx_m+1, 0),
                       4'd0, txs(2*tx_m, 1),   4'd0, txs(2*tx_m, 0)};
    end

    integer tx_n = -1, tx_got = 0, tx_bad = 0;
    reg     tx_check = 1'b0;
    always @(posedge m_strobe) begin
        if (tx_check) begin : tchk
            integer n;
            reg [11:0] e0, e1, e2, e3;
            if (tx_n < 0)
                for (n = 0; n < 4096; n = n + 1)
                    if ((tx_neg[0] ? sneg(txs(n, 0)) : txs(n, 0)) == m_i0) tx_n = n;
            n = tx_n;
            e0 = txs(n, 0); e1 = txs(n, 1); e2 = txs(n, 2); e3 = txs(n, 3);
            if (tx_neg[0]) begin e0 = sneg(e0); e1 = sneg(e1); end
            if (tx_neg[1]) begin e2 = sneg(e2); e3 = sneg(e3); end
            if (m_i0 !== e0 || m_q0 !== e1 || (r2 && (m_i1 !== e2 || m_q1 !== e3))) begin
                tx_bad = tx_bad + 1;
                if (tx_bad < 4)
                    $display("  tx mismatch n=%0d got %h %h %h %h", n, m_i0, m_q0, m_i1, m_q1);
            end
            tx_n = (n + 1) % 4096;
            tx_got = tx_got + 1;
        end
    end

    // ------------------------------------------------------------ helpers
    task restart;
        begin
            rx_check = 1'b0; tx_check = 1'b0;
            run = 1'b0;
            rst = 1'b1;
            #100000;
            // restart the model's word stream so the frame starts on the chosen edge
            model.widx = 0; model.skip = 0; model.lb_wr = 0; model.lb_rd = 0;
            run = 1'b1;
            #200000;
            if (reset_active !== 1'b1) fail("shared reset did not assert");
            @(negedge clk);
            rst = 1'b0;
            @(negedge clk);
            if (reset_active !== 1'b1) fail("early shared reset release");
            @(negedge clk);
            if (reset_active !== 1'b0 || r2_active !== r2) fail("shared reset or mode");
            #500000;
        end
    endtask

    task rx_case(input rr2, input sf, input pulse, input [1:0] neg);
        begin
            r2 = rr2; start_fall = sf; frame_pulse = pulse; rx_neg = neg; rx_mode = 2'd0;
            restart;
            rx_n = -1; rx_words = 0; rx_bad = 0;
            rx_check = 1'b1;
            #(2000 * 16276);
            rx_check = 1'b0;
            $display("rx r2=%0d start_fall=%0d pulse=%0d neg=%b: words=%0d bad=%0d frame_errs=%0d locked=%0d",
                     rr2, sf, pulse, neg, rx_words, rx_bad, frame_errs, locked);
            if (!locked || rx_words < 900 || rx_bad != 0 || frame_errs != 0)
                fail("rx case");
        end
    endtask

    task tx_case(input rr2, input [1:0] neg, input inv, input integer dly);
        real ms, mh;
        begin
            r2 = rr2; tx_neg = neg; fb_inv = inv; rx_mode = 2'd0; fb_dly = dly;
            tx_src = 2'd0; tx_en = 1'b1;
            restart;
            tx_n = -1; tx_got = 0; tx_bad = 0;
            model.min_setup = 1.0e9; model.min_hold = 1.0e9;
            model.setup_viol = 0; model.hold_viol = 0;
            tx_check = 1'b1;
            #(2000 * 16276);
            tx_check = 1'b0;
            ms = model.min_setup; mh = model.min_hold;
            $display("tx r2=%0d neg=%b fb_inv=%0d fb_dly=%0d ps: frames=%0d bad=%0d underflows=%0d setup=%0.0f ps hold=%0.0f ps setup_viol=%0d hold_viol=%0d",
                     rr2, neg, inv, dly, tx_got, tx_bad, underflows, ms, mh, model.setup_viol, model.hold_viol);
            // FB_CLK leaves edge aligned with the data: TX needs the AD9363 FB_CLK delay (reg 0x007).
            if (dly >= 1000) begin
                if (tx_got < 450 * (rr2 ? 1 : 2) || tx_bad != 0 || underflows != 0)
                    fail("tx case");
                if (model.setup_viol != 0 || model.hold_viol != 0)
                    fail("tx timing with FB_CLK delay >= 1 ns");
            end else if (model.setup_viol == 0) begin
                fail("FB_CLK without chip delay should violate tSTX");
            end
            tx_en = 1'b0;
        end
    endtask

    // ------------------------------------------------------------ sequence
    integer k;
    initial begin
        $dumpfile("tb_ad9363_core.vcd");
        $dumpvars(0, tb_ad9363_core);
        $dumpoff;

        rx_case(0, 0, 0, 2'b00);
        rx_case(0, 1, 0, 2'b00);
        rx_case(1, 0, 0, 2'b00);
        rx_case(1, 1, 0, 2'b00);
        rx_case(1, 0, 1, 2'b00);
        rx_case(1, 1, 1, 2'b00);
        rx_case(0, 0, 0, 2'b01);
        rx_case(1, 1, 0, 2'b10);

        tx_case(0, 2'b00, 1'b0, 2100);
        tx_case(1, 2'b00, 1'b0, 2100);
        tx_case(1, 2'b01, 1'b0, 2100);
        tx_case(0, 2'b00, 1'b1, 2100);
        tx_case(1, 2'b10, 1'b1, 2100);
        tx_case(1, 2'b00, 1'b0, 1200);
        tx_case(0, 2'b00, 1'b0, 0);

        // PRBS through the digital loopback
        r2 = 1'b1; rx_mode = 2'd2; tx_src = 2'd1; tx_en = 1'b1; fb_inv = 1'b0; fb_dly = 2100;
        restart;
        prbs_clr = 1'b1; #200000; prbs_clr = 1'b0; #200000;
        #(3000 * 16276);
        $display("prbs loopback: words=%0d errs=%0d", prbs_words, prbs_errs);
        if (prbs_words < 4000 || prbs_errs != 0) fail("prbs loopback");

        // single bit error -> 1..3 word errors, then the checker resynchronises
        @(posedge data_clk); #3000 err_mask = 12'h010;
        @(negedge data_clk); #3000 err_mask = 12'h000;
        #(1000 * 16276);
        $display("prbs after one bit error: errs=%0d", prbs_errs);
        if (prbs_errs < 1 || prbs_errs > 3) fail("prbs error count");

        // PRBS from the model's own generator (same polynomial)
        rx_mode = 2'd1; tx_en = 1'b0;
        restart;
        prbs_clr = 1'b1; #200000; prbs_clr = 1'b0; #200000;
        #(1000 * 16276);
        $display("prbs model: words=%0d errs=%0d", prbs_words, prbs_errs);
        if (prbs_errs != 0) fail("prbs model");

        // IDELAY load and readback, then RX still clean with 10 taps (0.78 ns). Data taps move the
        // sampling point earlier in the word (31 taps would miss it with tDDRX at 1.5 ns).
        dly_val = 5'd10;
        @(posedge sys_clk); dly_ld <= 13'h1fff;
        @(posedge sys_clk); dly_ld <= 13'h0000;
        @(posedge sys_clk);
        for (k = 0; k < 13; k = k + 1)
            if (dly_cnt[k*5 +: 5] != 5'd10) fail("idelay readback");
        rx_case(1, 0, 0, 2'b00);

        if (fails == 0) $display("PASS tb_ad9363_core");
        else            $display("FAIL tb_ad9363_core: %0d failures", fails);
        $finish;
    end

endmodule
