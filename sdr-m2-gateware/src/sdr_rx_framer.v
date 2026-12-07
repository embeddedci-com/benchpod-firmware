// RX framer, sys domain: cuts the timestamped RX words into frames of frame_words 64-bit words,
// one frame per DMA buffer, each starting with a 16-byte header.
//
//   word 0: [15:0]  magic 0x5352
//           [31:16] flags: [0] overflow: RX words were lost since the previous header
//                          [1] 2R2T
//                          [9:2]  pps_cnt[7:0] at the first sample (a change = a PPS edge came;
//                                 read timebase_pps_ts for its sample index)
//                          [15:10] set_count[5:0] (a change = the counter was loaded)
//           [63:32] sequence number (0 for the first frame after en rises)
//   word 1: timestamp: sample index of the first sample in this frame
//   words 2 .. frame_words-1: samples
//
// last is set on the final word of each frame. With hdr_en = 0 the words pass through without
// headers (raw stream). en low: the frame in progress is abandoned, input words are discarded and
// the sequence number restarts; the host stops its DMA after clearing en.

`default_nettype none

module sdr_rx_framer (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire        hdr_en,
    input  wire [15:0] frame_words,   // >= 3

    input  wire [63:0] i_data,
    input  wire [63:0] i_ts,
    input  wire [15:0] i_flags,
    input  wire        i_valid,
    output wire        i_ready,

    output reg  [63:0] o_data,
    output reg         o_last,
    output reg         o_valid,
    input  wire        o_ready,

    output reg  [31:0] frames
);

    localparam MAGIC = 16'h5352;
    localparam S_H0 = 2'd0, S_H1 = 2'd1, S_DATA = 2'd2;

    reg [1:0]  state;
    reg [31:0] seq;
    reg [15:0] left;          // payload words left in this frame
    reg        ovf;           // a word lost since the previous header
    reg [63:0] ts;

    wire out_free = !o_valid || o_ready;

    assign i_ready = !en || ((!hdr_en || state == S_DATA) && out_free);

    always @(posedge clk) begin
        if (o_valid && o_ready) o_valid <= 1'b0;
        if (rst || !en) begin
            state   <= S_H0;
            seq     <= 32'd0;
            ovf     <= 1'b0;
            o_valid <= 1'b0;
            if (rst) frames <= 32'd0;
        end else if (!hdr_en) begin
            if (i_valid && out_free) begin
                o_data  <= i_data;
                o_last  <= 1'b0;
                o_valid <= 1'b1;
            end
        end else begin
            case (state)
            S_H0:
                if (i_valid && out_free) begin
                    o_data  <= {seq, i_flags[15:1], ovf | i_flags[0], MAGIC};
                    o_last  <= 1'b0;
                    o_valid <= 1'b1;
                    ts      <= i_ts;
                    ovf     <= 1'b0;
                    state   <= S_H1;
                end
            S_H1:
                if (out_free) begin
                    o_data  <= ts;
                    o_valid <= 1'b1;
                    left    <= frame_words - 16'd2;
                    state   <= S_DATA;
                end
            default:
                if (i_valid && out_free) begin
                    o_data  <= i_data;
                    o_last  <= (left == 16'd1);
                    o_valid <= 1'b1;
                    // The frame's first word carries its own drop flag in the header; later
                    // ones go into the next header.
                    if (left != frame_words - 16'd2 && i_flags[0]) ovf <= 1'b1;
                    left    <= left - 16'd1;
                    if (left == 16'd1) begin
                        state  <= S_H0;
                        seq    <= seq + 32'd1;
                        frames <= frames + 32'd1;
                    end
                end
            endcase
        end
    end

endmodule

`default_nettype wire
