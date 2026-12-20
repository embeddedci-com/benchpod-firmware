// TX burst scheduler, rfic (DATA_CLK) domain: timed TX on the RX timebase.
//
// Sits between the sys -> rfic crossing (words marked by sdr_tx_deframer) and the TX framer.
//   IDLE: the next word starts a burst. Untimed: go. Timed (ts = its timestamp):
//           count >= ts + spw   late: the whole burst is dropped (never sent late), late counted
//           count >= ts         go at once
//           else                wait until count >= ts, recheck lateness after a time load
//   RUN:  words go to the framer whenever it takes one. If it wants one and none is there, it
//         sends zeros and the burst underflow counter increments. A word with end of burst ends
//         the burst (back to IDLE). Between bursts the framer sends zeros and nothing is counted.
//   DROP: words are discarded up to and including the end of burst.
// start pulses when a burst goes (PPS_OUT trigger mode "TX start"). The first sample of a timed
// burst reaches the framer within one word time after count reaches ts; the remaining fixed
// latency to the antenna is calibrated through the loopback.
// en low (synchronised here): back to IDLE, input discarded.

`default_nettype none

module sdr_tx_sched (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,            // any domain

    input  wire [63:0] count,
    input  wire [1:0]  spw,

    input  wire [63:0] i_data,
    input  wire [63:0] i_ts,
    input  wire [2:0]  i_flags,       // [0] start of burst, [1] timed, [2] end of burst
    input  wire        i_valid,
    output wire        i_ready,

    output wire [63:0] tx_data,
    output wire        tx_valid,
    input  wire        tx_ready,      // the framer takes a word this cycle if tx_valid

    output reg         start,
    output reg  [31:0] late_cnt,
    output reg         late,          // sticky: a burst was dropped late (cleared by en low)
    output reg  [31:0] uf_cnt,        // words missing inside bursts (saturating)
    output reg  [31:0] burst_cnt,     // bursts sent
    output wire [1:0]  state_o
);

    (* ASYNC_REG = "TRUE" *) reg en_m, en_s;
    always @(posedge clk) begin
        en_m <= en;
        en_s <= en_m;
    end

    localparam IDLE = 2'd0, WAIT = 2'd1, RUN = 2'd2, DROP = 2'd3;
    reg [1:0]  state;
    reg [63:0] wait_ts;
    reg [64:0] wait_limit;
    assign state_o = state;

    wire run = (state == RUN);
    assign tx_data  = i_data;
    assign tx_valid = run & i_valid;
    assign i_ready  = !en_s || (run && tx_ready) || (state == DROP);

    wire timed     = i_flags[1];
    wire eob       = i_flags[2];
    wire [64:0] limit = {1'b0, i_ts} + {63'd0, spw};
    wire is_late   = {1'b0, count} >= limit;
    wire is_due    = count >= i_ts;

    always @(posedge clk) begin
        start <= 1'b0;
        if (rst) begin
            late_cnt  <= 32'd0;
            uf_cnt    <= 32'd0;
            burst_cnt <= 32'd0;
        end
        if (rst || !en_s) begin
            state <= IDLE;
            late  <= 1'b0;
        end else begin
            case (state)
            IDLE:
                if (i_valid) begin
                    if (!timed || is_due && !is_late) begin
                        state     <= RUN;
                        start     <= 1'b1;
                        burst_cnt <= burst_cnt + 32'd1;
                    end else if (is_late) begin
                        state    <= DROP;
                        late     <= 1'b1;
                        late_cnt <= late_cnt + 32'd1;
                    end else begin
                        state   <= WAIT;
                        wait_ts <= i_ts;
                        wait_limit <= limit;
                    end
                end
            WAIT:
                if ({1'b0, count} >= wait_limit) begin
                    // A new timebase epoch can skip over a queued timestamp.
                    state    <= DROP;
                    late     <= 1'b1;
                    late_cnt <= late_cnt + 32'd1;
                end else if (count >= wait_ts) begin
                    state     <= RUN;
                    start     <= 1'b1;
                    burst_cnt <= burst_cnt + 32'd1;
                end
            RUN:
                if (tx_ready) begin
                    if (!i_valid) begin
                        if (uf_cnt != 32'hffffffff) uf_cnt <= uf_cnt + 32'd1;
                    end else if (eob) begin
                        state <= IDLE;
                    end
                end
            default:   // DROP
                if (i_valid && eob) state <= IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
