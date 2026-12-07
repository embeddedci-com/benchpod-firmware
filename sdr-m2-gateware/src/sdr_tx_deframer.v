// TX deframer, sys domain: reads frames of frame_words 64-bit words from the DMA reader (one frame
// per DMA buffer) and passes their samples on with burst marks for the scheduler (sdr_tx_sched).
//
//   word 0: [15:0]  magic 0x5354
//           [31:16] flags: [0] timed: the burst starting in this frame waits for the timestamp
//                          [1] end of burst: the last valid sample word of this frame ends it
//           [47:32] valid sample words in this frame (0: all, frame_words - 2)
//           [63:48] reserved, 0
//   word 1: timestamp: sample index (RX timebase) of the burst's first sample (timed only)
//   words 2 .. frame_words-1: samples (words past the valid count are skipped)
//
// A burst starts with the first frame after en rises or after an end of burst; frames in between
// continue it (the flags of those frames other than end of burst are ignored). A burst without an
// end of burst is a continuous stream. A frame with a bad magic is skipped whole and counted.
// With hdr_en = 0 every word is a sample: one endless untimed burst (raw stream).
// en low: everything pending is discarded (input ready, output idle).

`default_nettype none

module sdr_tx_deframer (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire        hdr_en,
    input  wire [15:0] frame_words,   // >= 3

    input  wire [63:0] i_data,
    input  wire        i_valid,
    output wire        i_ready,

    output reg  [63:0] o_data,
    output reg  [63:0] o_ts,
    output reg  [2:0]  o_flags,       // [0] start of burst, [1] timed, [2] end of burst
    output reg         o_valid,
    input  wire        o_ready,

    output reg  [15:0] hdr_errs,
    output reg  [31:0] bursts
);

    localparam MAGIC = 16'h5354;
    localparam S_H0 = 2'd0, S_H1 = 2'd1, S_DATA = 2'd2, S_SKIP = 2'd3;

    reg [1:0]  state;
    reg        in_burst;
    reg        f_timed, f_eob;
    reg [15:0] nvalid;       // sample words to pass in this frame
    reg [15:0] left;         // words left in this frame after the current one
    reg [63:0] ts;

    wire out_free = !o_valid || o_ready;
    wire passing  = hdr_en ? (state == S_DATA) : 1'b1;

    assign i_ready = !en || (passing ? out_free : 1'b1);

    wire [15:0] payload = frame_words - 16'd2;
    wire [15:0] n_hdr   = i_data[47:32];

    always @(posedge clk) begin
        if (o_valid && o_ready) o_valid <= 1'b0;
        if (rst || !en) begin
            state    <= S_H0;
            in_burst <= 1'b0;
            o_valid  <= 1'b0;
            if (rst) begin
                hdr_errs <= 16'd0;
                bursts   <= 32'd0;
            end
        end else if (!hdr_en) begin
            if (i_valid && out_free) begin
                o_data   <= i_data;
                o_flags  <= {1'b0, 1'b0, !in_burst};
                o_valid  <= 1'b1;
                if (!in_burst) bursts <= bursts + 32'd1;
                in_burst <= 1'b1;
            end
        end else if (i_valid) begin
            case (state)
            S_H0: begin
                if (i_data[15:0] != MAGIC) begin
                    if (hdr_errs != 16'hffff) hdr_errs <= hdr_errs + 16'd1;
                    left  <= frame_words - 16'd1;
                    state <= S_SKIP;
                end else begin
                    f_timed <= i_data[16];
                    f_eob   <= i_data[17];
                    nvalid  <= (n_hdr == 16'd0 || n_hdr > payload) ? payload : n_hdr;
                    state   <= S_H1;
                end
            end
            S_H1: begin
                ts    <= i_data;
                left  <= payload;
                state <= S_DATA;
            end
            S_DATA:
                if (out_free) begin
                    o_data   <= i_data;
                    o_ts     <= ts;
                    o_flags  <= {f_eob && nvalid == 16'd1, f_timed && !in_burst, !in_burst};
                    o_valid  <= 1'b1;
                    if (!in_burst) bursts <= bursts + 32'd1;
                    in_burst <= !(f_eob && nvalid == 16'd1);
                    nvalid   <= nvalid - 16'd1;
                    left     <= left - 16'd1;
                    if (left == 16'd1)
                        state <= S_H0;
                    else if (nvalid == 16'd1)
                        state <= S_SKIP;
                end
            default: begin   // S_SKIP
                left <= left - 16'd1;
                if (left == 16'd1) state <= S_H0;
            end
            endcase
        end
    end

endmodule

`default_nettype wire
