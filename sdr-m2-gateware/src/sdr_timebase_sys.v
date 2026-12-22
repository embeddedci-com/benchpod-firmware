// Card time on the sys clock: follows the RX sample counter, free-runs when RX samples stop.
//
// The RX sample counter (sdr_timebase.v) only runs while the AD9363 delivers RX words. This block
// keeps the same time (in samples) on the sys clock, so triggers, captures and the PPS latch also
// work when the AD9363 is idle or in reset (for example a LoRa gateway on the SX1262 alone).
//
//   alive:     an RX counter snapshot with new RX words arrived in the last ALIVE_CYCLES sys
//              cycles. Then `time` follows the RX counter: each snapshot moves it up to the RX
//              count (never down), and between snapshots it advances at `inc` but at most
//              MAX_LEAD samples past the last snapshot. Error against the RX counter: the snapshot
//              latency, a few DATA_CLK plus a few sys cycles.
//   not alive: `time` advances at `inc` (a phase accumulator: inc = rate / f_sys * 2^32, rate in
//              samples per second of one channel). The RX counter follows `time` (fol_* handshake,
//              sdr_timebase.v), so when RX samples come back the RX counter goes on from here.
//   load:      set_value at once or at the next PPS edge, here and in the RX counter. The RX
//              counter loads a few DATA_CLK later, so a snapshot from before its load can arrive
//              after ours. The first LOAD_SKIP snapshots after a load are acknowledged and
//              dropped; `time` runs at `inc` for up to LOAD_LEAD samples meanwhile. The
//              handshake paces the snapshots at least 3 DATA_CLK apart, so this holds for any
//              ratio of the two clocks: the RX counter needs 5 DATA_CLK to load, or two fol_*
//              handshakes when it follows `time`.
//   PPS load:  the RX counter must load on the same edge. set_wait tells it that a load is waiting
//              (it arms again when RX words return), rf_armed says that it is armed. If it was not
//              armed safely before the edge, or is still armed after our load, `alive` drops and
//              the RX counter takes `time` as when RX was idle: a few samples off instead of
//              exact, but never the old time. A load at once just after `alive` rose is handled the
//              same way: the RX counter may still have been following and have left it to us.
//   PPS in:    the selected edge latches `time` into pps_ts and counts pps_cnt.
//   trigger:   N_CMP one-shot compares on `time` (arm with cmp_arm). Armed when `time` is already
//              LATE_SLACK samples past the value: not fired, `late` set until the next arm.
//   capture:   N_CAP rising-edge captures of `time` on asynchronous inputs (resolution 1 sample).

`default_nettype none

module sdr_timebase_sys #(
    parameter integer N_CMP        = 2,
    parameter integer N_CAP        = 2,
    parameter integer ALIVE_CYCLES = 131072,   // about 1 ms at 125 MHz
    parameter integer MAX_LEAD     = 12,
    parameter integer LATE_SLACK   = 2,
    parameter integer LOAD_SKIP    = 4,        // 1 to 7
    parameter integer LOAD_LEAD    = 32
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire [31:0]          inc,
    output reg  [63:0]          time_now,
    output wire                 alive,

    // RX counter snapshots (from sdr_timebase.v, rfic domain): data stable while req != ack
    input  wire [63:0]          rf_snap,
    input  wire                 rf_words,
    input  wire                 rf_req,          // asynchronous toggle
    output reg                  rf_ack,
    // time snapshots for the RX counter to follow
    output reg  [63:0]          fol_snap,
    output reg                  fol_req,
    input  wire                 fol_ack,         // asynchronous toggle

    // load
    input  wire [63:0]          set_value,
    input  wire                 set_at_pps,
    input  wire                 set_load,        // sys pulse
    output reg                  set_pending,
    output reg                  set_wait,        // set_pending for a PPS load
    input  wire                 rf_armed,        // asynchronous level
    output reg  [15:0]          set_count,

    // PPS in
    input  wire                 pps_in,          // asynchronous
    input  wire                 pps_fall,
    output reg  [63:0]          pps_ts,
    output reg  [31:0]          pps_cnt,

    // triggers
    input  wire [64*N_CMP-1:0]  cmp_value,
    input  wire [N_CMP-1:0]     cmp_arm,         // sys pulses
    output reg  [N_CMP-1:0]     cmp_fire,
    output reg  [N_CMP-1:0]     cmp_armed,
    output reg  [N_CMP-1:0]     cmp_late,

    // captures
    input  wire [N_CAP-1:0]     cap_in,          // asynchronous
    output reg  [64*N_CAP-1:0]  cap_ts,
    output reg  [16*N_CAP-1:0]  cap_cnt
);

    integer k, j;

    // ------------------------------------------------------------ synchronisers
    localparam NS = 4 + N_CAP;
    (* ASYNC_REG = "TRUE" *) reg [NS-1:0] s1, s2;
    reg [NS-1:0] s3;
    always @(posedge clk) begin
        s1 <= {cap_in, rf_armed, fol_ack, rf_req, pps_in};
        s2 <= s1;
        s3 <= s2;
    end
    wire pps_s  = s2[0];
    wire pps_d  = s3[0];
    // The sender holds {words,snap} until ack. Let the two data
    // stages settle for one extra cycle before consuming the bundle.
    (* ASYNC_REG = "TRUE" *) reg [64:0] snap_m, snap_s;
    reg req_d;
    always @(posedge clk) begin
        snap_m <= {rf_words, rf_snap};
        snap_s <= snap_m;
        req_d  <= s3[1];
    end
    wire rf_ev = s3[1] ^ req_d;
    wire fol_ack_s = s2[2];
    // Two cycles older than the PPS edge detector: high at pps_edge means that the RX counter was
    // armed before the edge reached the card, at any ratio of the two clocks.
    wire armed_s = s2[3];
    reg  armed_d;
    always @(posedge clk) armed_d <= s3[3];
    wire [N_CAP-1:0] cap_s = s2[4 +: N_CAP];
    wire [N_CAP-1:0] cap_d = s3[4 +: N_CAP];
    wire pps_edge = pps_fall ? (pps_d & ~pps_s) : (~pps_d & pps_s);

    // ------------------------------------------------------------ time
    reg [31:0] acc;
    wire [32:0] acc_n = {1'b0, acc} + {1'b0, inc};
    wire       tick = acc_n[32];
    // Compute the limit only when a snapshot is accepted. Keep its adder,
    // the time increment and the two comparisons on parallel paths.
    reg [64:0] lead_limit;
    reg [31:0] alive_t;
    reg        at_pps;
    reg [3:0]  led;                          // not 0: RX counter was following a moment ago
    reg [2:0]  skip;                         // snapshots still to drop after a load
    assign alive = alive_t != 32'd0;

    wire       do_load  = set_pending && (!at_pps || pps_edge);
    wire       may_tick = !alive || ({1'b0, time_now} < lead_limit);
    wire [63:0] incremented = time_now + 64'd1;
    wire [63:0] time_inc = tick && may_tick ? incremented : time_now;

    always @(posedge clk) begin
        if (rst) begin
            acc         <= 32'd0;
            time_now    <= 64'd0;
            lead_limit  <= MAX_LEAD;
            alive_t     <= 32'd0;
            rf_ack      <= 1'b0;
            set_pending <= 1'b0;
            set_count   <= 16'd0;
            set_wait    <= 1'b0;
            at_pps      <= 1'b0;
            skip        <= 3'd0;
            led         <= 4'd15;
            pps_ts      <= 64'd0;
            pps_cnt     <= 32'd0;
        end else begin
            acc <= acc_n[31:0];
            if (alive_t != 32'd0)
                alive_t <= alive_t - 32'd1;
            if (!alive)
                led <= 4'd15;
            else if (led != 4'd0)
                led <= led - 4'd1;

            time_now <= time_inc;
            if (rf_ev) begin
                rf_ack <= s3[1];
                if (skip != 3'd0) begin
                    skip <= skip - 3'd1;
                end else if (armed_s && !set_pending) begin
                    // the RX counter missed the edge of a load done here: make it follow
                    alive_t <= 32'd0;
                    skip    <= 3'd7;
                end else if (snap_s[64] && !do_load) begin
                    alive_t   <= ALIVE_CYCLES;
                    lead_limit <= {1'b0, snap_s[63:0]} + MAX_LEAD;
                    // If the snapshot is one sample ahead, both choices
                    // give that sample even on a simultaneous tick.
                    if (snap_s[63:0] > time_now)
                        time_now <= snap_s[63:0];
                end
            end

            if (set_load) begin
                set_pending <= 1'b1;
                at_pps      <= set_at_pps;
                set_wait    <= set_at_pps;
            end
            if (pps_edge) begin
                pps_ts  <= time_inc;
                pps_cnt <= pps_cnt + 32'd1;
            end
            if (do_load) begin
                time_now    <= set_value;
                lead_limit  <= {1'b0, set_value} + LOAD_LEAD;
                skip        <= LOAD_SKIP;
                set_pending <= 1'b0;
                set_wait    <= 1'b0;
                set_count   <= set_count + 16'd1;
                if (pps_edge) pps_ts <= set_value;
                if (at_pps ? !armed_d : led != 4'd0) begin
                    alive_t <= 32'd0;
                    skip    <= 3'd7;
                end
            end
        end
    end

    // ------------------------------------------------------------ snapshots for the RX counter
    always @(posedge clk) begin
        if (rst) begin
            fol_req  <= 1'b0;
            fol_snap <= 64'd0;
        end else if (fol_ack_s == fol_req) begin
            fol_snap <= time_now;
            fol_req  <= ~fol_req;
        end
    end

    // ------------------------------------------------------------ trigger units
    always @(posedge clk) begin
        cmp_fire <= {N_CMP{1'b0}};
        if (rst) begin
            cmp_armed <= {N_CMP{1'b0}};
            cmp_late  <= {N_CMP{1'b0}};
        end else begin
            for (k = 0; k < N_CMP; k = k + 1) begin
                if (cmp_arm[k]) begin
                    cmp_late[k]  <= 1'b0;
                    cmp_armed[k] <= 1'b0;
                    if (time_now >= cmp_value[64*k +: 64] + LATE_SLACK)
                        cmp_late[k] <= 1'b1;
                    else if (time_now >= cmp_value[64*k +: 64])
                        cmp_fire[k] <= 1'b1;
                    else
                        cmp_armed[k] <= 1'b1;
                end else if (cmp_armed[k] && time_now >= cmp_value[64*k +: 64]) begin
                    cmp_fire[k]  <= 1'b1;
                    cmp_armed[k] <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------ capture units
    always @(posedge clk) begin
        if (rst) begin
            cap_ts  <= {64*N_CAP{1'b0}};
            cap_cnt <= {16*N_CAP{1'b0}};
        end else begin
            for (j = 0; j < N_CAP; j = j + 1)
                if (cap_s[j] && !cap_d[j]) begin
                    cap_ts[64*j +: 64]  <= time_now;
                    cap_cnt[16*j +: 16] <= cap_cnt[16*j +: 16] + 16'd1;
                end
        end
    end

endmodule

`default_nettype wire
