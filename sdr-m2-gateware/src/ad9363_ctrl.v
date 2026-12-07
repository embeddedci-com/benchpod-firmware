// AD9363 control pins.
//
// RESET_N: the board pulls it low (10k), so the AD9363 is held in reset until the configured FPGA
// drives it high. Released only when software asks AND PG_ALL (regulator power-good) is high;
// PG_ALL going low forces reset again whatever software wrote.
// SYNC_IN: only reaches the chip on an AD9361 build with R66 fitted (on the AD9363 build its ball
// is grounded through R65). The output is high-Z unless sync_oe is set, so a mis-set bit cannot
// fight R65.
// ENABLE / TXNRX: ENSM pin control (only used when the ENSM is in pin mode; SPI mode ignores them).
// EN_AGC: low unless AGC hold is wanted.

`default_nettype none

module ad9363_ctrl (
    input  wire clk,
    input  wire pg_all,          // asynchronous

    input  wire sw_reset_n,
    input  wire sw_enable,
    input  wire sw_txnrx,
    input  wire sw_en_agc,
    input  wire sw_sync_oe,
    input  wire sw_sync,

    output wire pg_ok,
    output reg  ad_reset_n,
    output reg  ad_enable,
    output reg  ad_txnrx,
    output reg  ad_en_agc,
    output reg  ad_sync_o,
    output reg  ad_sync_oe
);

    (* ASYNC_REG = "TRUE" *) reg [2:0] pg_s = 3'b000;
    always @(posedge clk)
        pg_s <= {pg_s[1:0], pg_all};
    assign pg_ok = pg_s[2];

    initial begin
        ad_reset_n = 1'b0;
        ad_enable  = 1'b0;
        ad_txnrx   = 1'b0;
        ad_en_agc  = 1'b0;
        ad_sync_o  = 1'b0;
        ad_sync_oe = 1'b0;
    end

    always @(posedge clk) begin
        ad_reset_n <= sw_reset_n & pg_ok;
        ad_enable  <= sw_enable  & pg_ok;
        ad_txnrx   <= sw_txnrx   & pg_ok;
        ad_en_agc  <= sw_en_agc  & pg_ok;
        ad_sync_o  <= sw_sync;
        ad_sync_oe <= sw_sync_oe;
    end

endmodule

`default_nettype wire
