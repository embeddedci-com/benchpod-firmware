// PRBS-15 (x^15 + x^14 + 1) over a stream of 12-bit words, two words per clock.
//
// Generator: 24 new sequence bits per clock, w0 first. Bit order inside a word: bit 11 is the
// oldest, bit 0 the newest.
// Checker: self-synchronising. The expected word is computed from the 15 bits received before it,
// so it needs no seed and recovers by itself two words after an error. err_cnt counts words that
// differ (saturating). Used with the AD9363's digital loopback (TX -> RX) to tune the interface
// delays; the AD9363's own RX BIST PRBS uses a different sequence and is not checked here.

`default_nettype none

module ad9363_prbs (
    input  wire        clk,
    input  wire        rst,

    output reg  [11:0] gen_w0,
    output reg  [11:0] gen_w1,

    input  wire [11:0] chk_w0,
    input  wire [11:0] chk_w1,
    input  wire        chk_clr,
    output reg  [31:0] err_cnt,
    output reg  [31:0] word_cnt
);

    // 12 steps of the LFSR; returns {new state, word}.
    function [26:0] step12;
        input [14:0] s_in;
        reg   [14:0] s;
        reg   [11:0] w;
        reg          b;
        integer      k;
        begin
            s = s_in;
            for (k = 0; k < 12; k = k + 1) begin
                b = s[14] ^ s[13];
                s = {s[13:0], b};
                w = {w[10:0], b};
            end
            step12 = {s, w};
        end
    endfunction

    // ---------------------------------------------------------------- generator
    reg  [14:0] gs;
    wire [26:0] g_a = step12(gs);
    wire [26:0] g_b = step12(g_a[26:12]);

    always @(posedge clk) begin
        if (rst) begin
            gs     <= 15'h7fff;
            gen_w0 <= 12'd0;
            gen_w1 <= 12'd0;
        end else begin
            gs     <= g_b[26:12];
            gen_w0 <= g_a[11:0];
            gen_w1 <= g_b[11:0];
        end
    end

    // ---------------------------------------------------------------- checker
    reg  [11:0] pw0, pw1;                      // previous cycle's words
    wire [14:0] s_for_w0 = {pw0[2:0], pw1};    // 15 bits before chk_w0
    wire [14:0] s_for_w1 = {pw1[2:0], chk_w0}; // 15 bits before chk_w1
    wire [11:0] exp_w0   = step12(s_for_w0);
    wire [11:0] exp_w1   = step12(s_for_w1);
    wire [1:0]  bad      = {exp_w1 != chk_w1, exp_w0 != chk_w0};

    always @(posedge clk) begin
        pw0 <= chk_w0;
        pw1 <= chk_w1;
        if (rst || chk_clr) begin
            err_cnt  <= 32'd0;
            word_cnt <= 32'd0;
        end else begin
            if (word_cnt < 32'hffff_fffe)
                word_cnt <= word_cnt + 32'd2;
            if (err_cnt < 32'hffff_fffe)
                err_cnt <= err_cnt + bad[0] + bad[1];
        end
    end

endmodule

`default_nettype wire
