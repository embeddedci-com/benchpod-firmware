// Card timebase: the 64-bit RX sample counter, PPS in/out, timed triggers and edge captures.
//
// Runs on clk = DATA_CLK (the rfic domain). One timebase for the whole card (D6): timed TX,
// the RX buffer headers, the PPS latch, the trigger and the capture units all use `count`.
//
// count is the index of the next RX sample to arrive. It advances by the samples per word on every
// RX word (rx_word): 2 in 1R1T (a word holds two samples of channel 0), 1 in 2R2T (a word holds
// one sample of each channel). So count only runs while the AD9363 delivers RX frames.
//
// Inputs from the sys domain are quasi-static values plus toggles: the caller changes the value
// first, then flips the toggle; the toggle is synchronised here (two flops) and the value is read
// a few cycles later, when it is stable.
//
//   set:      count <= set_value, at once or at the next PPS edge (set_at_pps). set_count counts
//             the loads, so a stream can tell that time jumped.
//   PPS in:   on the selected edge count is latched into pps_ts, pps_cnt increments, and
//             pps_clks holds the DATA_CLK cycles since the previous edge (reference meter).
//   trigger:  N_CMP one-shot compare units. After arming (cmp_tog), fire pulses for one cycle when
//             count >= cmp_value. If count >= cmp_value + spw already when the arm arrives, the
//             unit does not fire and cmp_late is set (sticky until the next arm).
//   capture:  N_CAP edge capture units on asynchronous inputs: a rising edge latches count into
//             cap_ts and increments cap_cnt. Resolution: one DATA_CLK cycle.
//   PPS out:  pps_out_mode 0 off, 1 copy of PPS_IN, 2 every pps_out_period samples from the last
//             load (from now if the period was set more than a period after the load), 3 at TX burst start, 4 at RX stream start, 5 trigger 0, 6 trigger 1, 7 high.
//             Pulses last pps_out_width DATA_CLK cycles (at least 1).

`default_nettype none

module sdr_timebase #(
    parameter integer N_CMP = 2,
    parameter integer N_CAP = 2
) (
    input  wire                 clk,
    input  wire                 rst,

    input  wire                 r2,              // 0: 1R1T, 1: 2R2T (any domain)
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

    // triggers
    input  wire [64*N_CMP-1:0]  cmp_value,
    input  wire [N_CMP-1:0]     cmp_tog,
    output reg  [N_CMP-1:0]     cmp_fire,
    output reg  [N_CMP-1:0]     cmp_armed,
    output reg  [N_CMP-1:0]     cmp_late,

    // captures
    input  wire [N_CAP-1:0]     cap_in,          // asynchronous
    output reg  [64*N_CAP-1:0]  cap_ts,
    output reg  [16*N_CAP-1:0]  cap_cnt,

    // PPS out
    input  wire [2:0]           pps_out_mode,
    input  wire [31:0]          pps_out_width,
    input  wire [31:0]          pps_out_period,
    input  wire                 tx_start,        // clk-domain pulses
    input  wire                 rx_start,
    output reg                  pps_out
);

    integer k, j;

    // ------------------------------------------------------------ synchronisers
    localparam NS = 4 + N_CMP + N_CAP;
    (* ASYNC_REG = "TRUE" *) reg [NS-1:0] s1, s2;
    reg [NS-1:0] s3;
    always @(posedge clk) begin
        s1 <= {cap_in, cmp_tog, set_tog, pps_in, set_at_pps, r2};
        s2 <= s1;
        s3 <= s2;
    end
    wire r2_s     = s2[0];
    wire pps_s    = s2[2];
    wire pps_d    = s3[2];
    wire set_ev   = s2[3] ^ s3[3];
    wire [N_CMP-1:0] cmp_ev = s2[4 +: N_CMP] ^ s3[4 +: N_CMP];
    wire [N_CAP-1:0] cap_s  = s2[4+N_CMP +: N_CAP];
    wire [N_CAP-1:0] cap_d  = s3[4+N_CMP +: N_CAP];

    assign spw = r2_s ? 2'd1 : 2'd2;

    wire pps_edge = pps_fall ? (pps_d & ~pps_s) : (~pps_d & pps_s);

    // ------------------------------------------------------------ counter, set, PPS latch
    reg        at_pps;
    reg [63:0] next_count;
    always @* begin
        next_count = count + (rx_word ? {62'd0, spw} : 64'd0);
    end

    reg [31:0] clks;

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
        end else begin
            count <= next_count;
            clks  <= clks + 32'd1;
            if (set_ev) begin
                set_pending <= 1'b1;
                at_pps      <= s2[1];
            end
            if (pps_edge) begin
                pps_ts   <= next_count;
                pps_cnt  <= pps_cnt + 32'd1;
                pps_clks <= clks + 32'd1;
                clks     <= 32'd0;
            end
            // A load wins over the increment. "At once" loads one cycle after the toggle arrives.
            if (set_pending && (!at_pps || pps_edge)) begin
                count       <= set_value;
                set_pending <= 1'b0;
                set_count   <= set_count + 16'd1;
                if (pps_edge) pps_ts <= set_value;
            end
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
                if (cmp_ev[k]) begin
                    cmp_late[k] <= 1'b0;
                    if (count >= cmp_value[64*k +: 64] + {62'd0, spw})
                        cmp_late[k] <= 1'b1;
                    else if (count >= cmp_value[64*k +: 64])
                        cmp_fire[k] <= 1'b1;
                    else
                        cmp_armed[k] <= 1'b1;
                end else if (cmp_armed[k] && count >= cmp_value[64*k +: 64]) begin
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
                    cap_ts[64*j +: 64]  <= count;
                    cap_cnt[16*j +: 16] <= cap_cnt[16*j +: 16] + 16'd1;
                end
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
        3'd5:    trig = cmp_fire[0];
        3'd6:    trig = (N_CMP > 1) & cmp_fire[N_CMP-1];
        default: trig = 1'b0;
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            next_pulse <= 64'd0;
            width_left <= 32'd0;
            pps_out    <= 1'b0;
        end else begin
            if (set_pending && (!at_pps || pps_edge))
                next_pulse <= set_value;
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
