// Card timebase: the 64-bit RX sample counter and PPS in/out, on the AD9363 DATA_CLK.
//
// Runs on clk = DATA_CLK (the rfic domain). One timebase for the whole card (D6): timed TX and
// the RX buffer headers use `count`. sdr_timebase_sys.v keeps the same time on the sys clock
// (triggers, captures, the PPS latch read by the host) and carries it while RX samples stop.
//
// count is the index of the next RX sample to arrive. It advances by the samples per word on every
// RX word (rx_word): 2 in 1R1T (a word holds two samples of channel 0), 1 in 2R2T (a word holds
// one sample of each channel).
//
// Follow: snapshots of count go to the sys block (rf_* handshake, rf_words = RX words since the
// last snapshot). While `follow` is high (the sys block saw no RX words for about 1 ms), count
// takes each sys time snapshot (fol_* handshake) and loads are left to the sys block, so when RX
// words come back count goes on from the sys time instead of from where it stopped.
// A load still waiting for its PPS (set_wait) when follow ends is armed here again, so it happens
// here on the same edge. A load the sys block does while it leads also counts in set_count and
// restarts the PPS_OUT period here (and sets pps_ts, for a PPS load). pps_armed tells the sys block that this counter will load at the next edge.
//
// Inputs from the sys domain are quasi-static values plus toggles: the caller changes the value
// first, then flips the toggle; the toggle is synchronised here (two flops) and the value is read
// a few cycles later, when it is stable.
//
//   set:      count <= set_value, at once or at the next PPS edge (set_at_pps). set_count counts
//             the loads, so a stream can tell that time jumped.
//   PPS in:   on the selected edge count is latched into pps_ts, pps_cnt increments, and
//             pps_clks holds the DATA_CLK cycles since the previous edge (reference meter).
//   PPS out:  pps_out_mode 0 off, 1 copy of PPS_IN, 2 every pps_out_period samples from the last
//             load (from now if the period was set more than a period after the load), 3 at TX
//             burst start, 4 at RX stream start, 5/6 trigger 0/1 (ext_fire), 7 high.
//             Pulses last pps_out_width DATA_CLK cycles (at least 1).

`default_nettype none

module sdr_timebase (
    input  wire                 clk,
    input  wire                 rst,

    input  wire                 r2,              // 0: 1R1T, 1: 2R2T (clk domain, from the RX core)
    input  wire                 rx_word,         // one pulse per RX word (clk domain)
    output reg  [63:0]          count,
    output wire [1:0]           spw,             // samples per word

    // set (value quasi-static, toggle from any domain)
    input  wire [63:0]          set_value,
    input  wire                 set_at_pps,
    input  wire                 set_tog,
    output reg  [15:0]          set_count,
    output reg                  set_pending,

    // PPS in
    input  wire                 pps_in,          // asynchronous
    input  wire                 pps_fall,        // 1: falling edge
    output reg  [63:0]          pps_ts,
    output reg  [31:0]          pps_cnt,
    output reg  [31:0]          pps_clks,

    // follow (sdr_timebase_sys.v)
    output reg  [63:0]          rf_snap,
    output reg                  rf_words,
    output reg                  rf_req,
    input  wire                 rf_ack,          // asynchronous toggle
    input  wire [63:0]          fol_snap,        // stable while fol_req != fol_ack
    input  wire                 fol_req,         // asynchronous toggle
    output reg                  fol_ack,
    input  wire                 follow,          // asynchronous level
    input  wire                 set_wait,        // asynchronous level: a load waits for its PPS
    output reg                  pps_armed,       // the same here

    input  wire [1:0]           ext_fire,        // clk-domain pulses (triggers, for PPS_OUT 5/6)

    // PPS out
    input  wire [2:0]           pps_out_mode,
    input  wire [31:0]          pps_out_width,
    input  wire [31:0]          pps_out_period,
    input  wire                 tx_start,        // clk-domain pulses
    input  wire                 rx_start,
    output reg                  pps_out
);

    // ------------------------------------------------------------ synchronisers
    localparam NS = 8;
    (* ASYNC_REG = "TRUE" *) reg [NS-1:1] s1, s2;
    reg [NS-1:1] s3;
    always @(posedge clk) begin
        s1 <= {set_wait, follow, fol_req, rf_ack, set_tog, pps_in, set_at_pps};
        s2 <= s1;
        s3 <= s2;
    end
    wire r2_s     = r2;
    wire pps_s    = s2[2];
    wire pps_d    = s3[2];
    // The host writes the complete time before toggling the load strobe
    // and holds it until set_count advances. Give data an extra cycle.
    (* ASYNC_REG = "TRUE" *) reg [63:0] value_meta, value_sync;
    reg set_d;
    always @(posedge clk) begin
        value_meta <= set_value;
        value_sync <= value_meta;
        set_d <= s3[3];
    end
    wire set_ev   = s3[3] ^ set_d;
    wire rf_ack_s = s2[4];
    // Reverse direction of the acknowledged snapshot in sdr_timebase_sys.
    (* ASYNC_REG = "TRUE" *) reg [63:0] fol_m, fol_s;
    reg fol_d;
    always @(posedge clk) begin
        fol_m <= fol_snap;
        fol_s <= fol_m;
        fol_d <= s3[5];
    end
    wire fol_ev = s3[5] ^ fol_d;
    wire follow_s = s2[6];
    wire follow_d = s3[6];
    wire wait_s   = s2[7];

    assign spw = r2_s ? 2'd1 : 2'd2;

    wire pps_edge = pps_fall ? (pps_d & ~pps_s) : (~pps_d & pps_s);

    // ------------------------------------------------------------ counter, set, PPS latch
    reg        at_pps;
    reg [63:0] next_count;
    always @* begin
        next_count = count + (rx_word ? {62'd0, spw} : 64'd0);
    end

    reg [31:0] clks;

    wire load_here = set_pending && (!at_pps || pps_edge);
    // A load was requested and not done here yet. Done by the sys block once set_wait is low while
    // it leads; `settle` covers set_wait arriving after set_tog.
    reg        owed, owed_pps;
    reg  [2:0] settle;
    wire load_sys  = owed && settle == 3'd0 && !wait_s && follow_s;

    always @(posedge clk) begin
        if (rst) begin
            count       <= 64'd0;
            set_count   <= 16'd0;
            set_pending <= 1'b0;
            at_pps      <= 1'b0;
            pps_ts      <= 64'd0;
            pps_cnt     <= 32'd0;
            pps_clks    <= 32'd0;
            clks        <= 32'd0;
            pps_armed   <= 1'b0;
            owed        <= 1'b0;
            owed_pps    <= 1'b0;
            settle      <= 3'd0;
        end else begin
            count <= next_count;
            clks  <= clks + 32'd1;
            pps_armed <= set_pending && at_pps;
            if (settle != 3'd0) settle <= settle - 3'd1;
            if (set_ev) begin
                owed     <= 1'b1;
                owed_pps <= s2[1];
                settle   <= 3'd6;
            end
            if (set_ev && !follow_s) begin
                set_pending <= 1'b1;
                at_pps      <= s2[1];
            end else if (follow_d && !follow_s && wait_s) begin
                set_pending <= 1'b1;
                at_pps      <= 1'b1;
            end
            if (follow_s) begin
                // the sys block does loads while it leads; drop a load still waiting for its PPS
                set_pending <= 1'b0;
                if (fol_ev) count <= fol_s;
            end
            if (pps_edge) begin
                pps_ts   <= next_count;
                pps_cnt  <= pps_cnt + 32'd1;
                pps_clks <= clks + 32'd1;
                clks     <= 32'd0;
            end
            if (load_sys) begin
                if (owed_pps) pps_ts <= value_sync;
                set_count <= set_count + 16'd1;
                owed      <= 1'b0;
            end
            // A load wins over the increment. "At once" loads one cycle after the toggle arrives.
            if (load_here) begin
                count       <= value_sync;
                owed        <= 1'b0;
                set_pending <= 1'b0;
                set_count   <= set_count + 16'd1;
                if (pps_edge) pps_ts <= value_sync;
            end
        end
    end

    // ------------------------------------------------------------ follow handshakes
    reg words_seen;
    always @(posedge clk) begin
        if (rst) begin
            rf_req     <= 1'b0;
            rf_snap    <= 64'd0;
            rf_words   <= 1'b0;
            words_seen <= 1'b0;
            fol_ack    <= 1'b0;
        end else begin
            if (rx_word) words_seen <= 1'b1;
            if (rf_ack_s == rf_req) begin
                rf_snap    <= next_count;
                rf_words   <= words_seen | rx_word;
                words_seen <= 1'b0;
                rf_req     <= ~rf_req;
            end
            if (fol_ev) fol_ack <= s3[5];
        end
    end

    // ------------------------------------------------------------ PPS out
    reg [63:0] next_pulse;
    reg [31:0] width_left;
    reg        per_hit;
    reg        trig;
    always @* begin
        per_hit = (pps_out_period != 32'd0) && (count >= next_pulse);
        case (pps_out_mode)
        3'd2:    trig = per_hit;
        3'd3:    trig = tx_start;
        3'd4:    trig = rx_start;
        3'd5:    trig = ext_fire[0];
        3'd6:    trig = ext_fire[1];
        default: trig = 1'b0;
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            next_pulse <= 64'd0;
            width_left <= 32'd0;
            pps_out    <= 1'b0;
        end else begin
            if (load_here || load_sys)
                next_pulse <= value_sync;
            else if (per_hit)
                // More than one period behind (the period was set or changed late): restart
                // from now instead of sending a burst of catch-up pulses.
                next_pulse <= (count >= next_pulse + {32'd0, pps_out_period})
                              ? count + {32'd0, pps_out_period}
                              : next_pulse + {32'd0, pps_out_period};

            if (trig)
                width_left <= (pps_out_width == 32'd0) ? 32'd1 : pps_out_width;
            else if (width_left != 32'd0)
                width_left <= width_left - 32'd1;

            case (pps_out_mode)
            3'd0:    pps_out <= 1'b0;
            3'd1:    pps_out <= pps_s;
            3'd7:    pps_out <= 1'b1;
            default: pps_out <= trig || (width_left > 32'd1);
            endcase
        end
    end

endmodule

`default_nettype wire
