// RX stream gate and timestamping, rfic (DATA_CLK) domain.
//
// Tags every RX word with the timebase count of its first sample and writes it into the clock
// domain crossing towards the sys-domain framer (sdr_rx_framer). The AD9363 cannot be stopped:
// a word that finds the crossing full is dropped and `drop` is set on the next word that gets in,
// so the framer can flag the loss in the next buffer header (and the timestamps show the gap).
//
// Start: when en rises (en is synchronised here), words go out at once, or (timed = 1) from the
// first word whose sample range reaches start_ts (count + spw > start_ts). start pulses with the
// first word that goes out (for PPS_OUT and the status). Stop: en low, at once.
//
// Out word: o_data = samples, o_ts = count of the first sample, o_flags:
//   [0] drop    words were dropped since the previous word that got out
//   [1] r2      2R2T
//   [9:2]       pps_cnt[7:0] (changes when a PPS edge came)
//   [15:10]     set_count[5:0] (changes when the counter was loaded: the time jumped)

`default_nettype none

module sdr_rx_stamp (
    input  wire        clk,
    input  wire        rst,

    input  wire        en,          // any domain
    input  wire        timed,       // quasi-static
    input  wire [63:0] start_ts,    // quasi-static

    input  wire        r2,          // clk domain (synchronised by the caller)
    input  wire [1:0]  spw,
    input  wire [63:0] count,
    input  wire [31:0] pps_cnt,
    input  wire [15:0] set_count,

    input  wire [63:0] rx_data,
    input  wire        rx_valid,

    output reg  [63:0] o_data,
    output reg  [63:0] o_ts,
    output reg  [15:0] o_flags,
    output reg         o_valid,
    input  wire        o_ready,     // registered: o_valid is a one-cycle write strobe

    output reg         running,
    output reg         start,
    output reg  [31:0] drops        // words dropped (saturating)
);

    (* ASYNC_REG = "TRUE" *) reg en_m, en_s;
    always @(posedge clk) begin
        en_m <= en;
        en_s <= en_m;
    end

    reg waiting;
    reg dropped;

    // o_ready is the crossing's ready for the word written this cycle. The crossing keeps the
    // word when o_valid & o_ready; with o_valid & ~o_ready it is lost.
    always @(posedge clk) begin
        o_valid <= 1'b0;
        start   <= 1'b0;
        if (rst || !en_s) begin
            running <= 1'b0;
            waiting <= 1'b0;
            dropped <= 1'b0;
            if (rst) drops <= 32'd0;
        end else begin
            if (!running && !waiting) begin
                waiting <= 1'b1;
            end
            if (o_valid && !o_ready) begin
                dropped <= 1'b1;
                if (drops != 32'hffffffff) drops <= drops + 32'd1;
            end else if (o_valid && o_ready) begin
                dropped <= 1'b0;
            end
            if (rx_valid && (running || (waiting && (!timed || count + {62'd0, spw} > start_ts)))) begin
                if (!running) start <= 1'b1;
                running <= 1'b1;
                waiting <= 1'b0;
                o_data  <= rx_data;
                o_ts    <= count;
                o_flags <= {set_count[5:0], pps_cnt[7:0], r2,
                            dropped | (o_valid & ~o_ready)};
                o_valid <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
