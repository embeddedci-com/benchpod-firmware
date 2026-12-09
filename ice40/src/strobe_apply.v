// ============================================================================
// strobe_apply.v: hard timing for timed sequences (v70).  The armed command frame, replayed on the
// rising edge of the spare MCU-FPGA line, plus the FPGA timestamps the firmware checks it with.
//
// The STM32 arms the next change early with STROBE_ARM (0x4A): the payload is one or more command
// frames as the firmware's bounded executor would write them, each [n][n bytes] (GPIO_SET, GPIO_STEP,
// DAC_CTRL, CAPTURE, I2C_CONFIG / SPIT_CONFIG, the bus engine's SWD_FEED ...), ended by a 0
// length byte (the firmware always sends it; the replay also stops at the end of the 64-byte
// buffer).  At the deadline a timer + DMA raises PF15
// (/ICE_STM32_OTHER2), iCE40 pin 48: mcu_strobe.  On its rising edge this block REPLAYS the frames
// into cmd_dispatch, each as its own chip-select frame, one byte every P clk: the dispatcher commits
// them exactly as if they had come over SPI at that moment, so every command a bounded step can
// write is hard-timed, with no per-command logic here.
//
//   mcu_strobe -> s1 -> s2 (2-FF synchronizer) -> s3: rise = s2 & ~s3, 2..3 clk after the pin edge
//
// The replay is a fixed, data-independent schedule (the firmware computes its latency from the
// frame's byte counts, docs in PROTOCOL.md / seq_split.h):
//   go (the clk `rise` is seen)                          clk G
//   frame k: chip select on, byte j presented at          G + 2 + sum(prev frames) + (j + 1) * P
//            chip select off P clk after its last byte, next length byte read P clk later
//   a frame of n bytes takes (n + 2) * P clk, plus 2 clk at the start of the replay.
// rx_byte holds at least P/2 clk after each byte's rx_valid (the dispatcher's payload wires read it
// one clk after the strobe).  P = 8 (333 ns at 24 MHz): an SPI byte at /64 takes 49 clk, the
// dispatcher's contract is >= 16 clk between bytes and the crossings to clk48 latch within 2.
//
// While the replay runs the dispatcher sees only the replay.  The STM32 must not start a frame of
// its own then (it knows when the replay ends); if it does, that frame is dropped up to its chip
// select rise and the `collision` flag is set.  An edge while the STM32's chip select is low waits
// for the rise (`deferred`, and the timestamp is the later replay start).  One frame set is armed at
// a time: a new STROBE_ARM replaces it (`replaced`); an edge with nothing armed is `unarmed` and
// only timestamps itself, which is how the firmware reads the counter at a known TIM5 tick (the
// clock sync and drift measurement).
//
// STROBE_STATUS (0x49) and the reply bytes clocked out during STROBE_ARM's payload (full duplex,
// so an arm also returns the previous apply's timestamp):
//   b0  flags: bit0 unarmed edge*, bit1 armed, bit2 replaced*, bit3 deferred*, bit4 collision*,
//              bit5 the edge latch fired, bit6 a capture started*, bit7 a replay is running
//              (* sticky, cleared once b0 has been sent)
//   b1  apply_count (edges that started a replay, wraps)
//   b2..b4  apply timestamp: the free-running TW-bit counter on clk (24 MHz) at the replay start
//           (or at an unarmed edge)
//   b5..b7  event timestamp: the counter when the edge latch fired, or, while the edge latch is not
//           waiting for an edge, when a CAPTURE frame started the producers (flag bit6 says one did)
// The block repeats after b7 (8 bytes).
//
// Edge latch (STROBE_EDGE 0x48, 1 byte: [3:0] channel (wire index, LA ch+1), [5:4] 0 off, 1 rising,
// 2 falling, 3 either, [6] also replay the armed frames on that edge (hardware reaction)): the first
// matching edge of the synchronized LA level after the write latches the timestamp and sets flag
// bit5 (cleared by the next STROBE_EDGE).  The level passes la_levels' 2-flop synchronizer: the
// timestamp is 2..3 clk after the pin edge (+ the input pad register).  Used for wait_for and
// start_on (trigger in).
// ============================================================================
module strobe_apply #(
    parameter TW = 24,           // timestamp counter width (24: wraps every 0.70 s at 24 MHz)
    parameter P  = 8             // clk per replayed byte (>= 4)
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        strobe_in,        // mcu_strobe pad, asynchronous

    // the STM32's SPI (spi_slave) and what cmd_dispatch sees
    input  wire [7:0]  s_rx_byte,
    input  wire        s_rx_valid,
    input  wire        s_cs_active,
    output wire [7:0]  d_rx_byte,
    output wire        d_rx_valid,
    output wire        d_cs_active,

    // cmd_dispatch: STROBE_ARM opcode, then one ld_we per payload byte (s_rx_byte, still valid)
    input  wire        arm_begin,
    input  wire        ld_we,
    // STROBE_EDGE (payload wires off cmd_dispatch, valid in edge_stb's clk)
    input  wire        edge_stb,
    input  wire [6:0]  edge_cfg,
    input  wire [13:0] la_levels,
    // CAPTURE started the producers
    input  wire        cap_go,

    // status byte mux (cmd_dispatch loads tx_byte with rd_byte, then pulses rd_adv)
    input  wire        rd_adv,
    output reg  [7:0]  rd_byte
);
    // ---- free-running timestamp counter: one logic cell per bit ----
    wire [TW-1:0] now;
    wire          now_co;
    lc_counter #(.W(TW), .UP(1)) now_i (
        .clk(clk), .rst(rst), .load(1'b0), .val({TW{1'b0}}), .en(1'b1), .hold0(1'b0),
        .q(now), .co(now_co)
    );

    // ---- strobe synchronizer ----
    reg s1 = 1'b0, s2 = 1'b0, s3 = 1'b0;
    always @(posedge clk) begin
        s1 <= strobe_in;
        s2 <= s1;
        s3 <= s2;
    end
    wire rise = s2 & ~s3;

    // ---- the armed frames: one block RAM, 64 bytes ----
    reg armed, loading;
    reg  [7:0] mem [0:63];
    reg  [6:0] wp;               // bytes written (64: full, later bytes are dropped)
    reg  [6:0] rp;               // replay read pointer (64: the end of the buffer)
    reg  [7:0] rdata;
    // the chip-select rise that ends the load writes a 0 after the last byte: the replay ends there
    // even when the firmware sent no 0 byte (the buffer keeps older bytes past it)
    wire end_wr = loading & ~s_cs_active & ~arm_begin & ~wp[6];
    always @(posedge clk) begin
        if ((ld_we | end_wr) && !wp[6]) mem[wp[5:0]] <= end_wr ? 8'd0 : s_rx_byte;
        rdata <= mem[rp[5:0]];
    end

    // ---- edge latch ----
    reg  [3:0] e_ch;
    reg  [1:0] e_mode = 2'd0;
    reg        e_apply, e_new, e_prev, e_hit;
    wire [15:0] lv16 = {2'b00, la_levels};
    wire       e_lvl = lv16[e_ch];
    wire       e_fire = ~e_new & ~e_hit & ((e_mode[0] & e_lvl & ~e_prev) | (e_mode[1] & ~e_lvl & e_prev));
    always @(posedge clk) begin
        e_prev <= e_lvl;
        e_new  <= edge_stb;
        if (rst) begin
            e_mode <= 2'd0; e_hit <= 1'b0; e_apply <= 1'b0;
        end else if (edge_stb) begin
            e_ch <= edge_cfg[3:0]; e_mode <= edge_cfg[5:4]; e_apply <= edge_cfg[6]; e_hit <= 1'b0;
        end else if (e_fire) e_hit <= 1'b1;
    end

    // ---- arm / go ----
    reg pend, active, drop;
    reg f_miss, f_repl, f_def, f_coll, f_cap;
    reg [7:0] n_apply;
    wire trig = rise | (e_fire & e_apply);
    wire go   = armed & ~active & ~s_cs_active & (trig | pend);
    wire flag_clr;

    always @(posedge clk) begin
        if (rst) begin
            armed <= 1'b0; loading <= 1'b0; pend <= 1'b0; wp <= 7'd0;
            f_miss <= 1'b0; f_repl <= 1'b0; f_def <= 1'b0; f_cap <= 1'b0; n_apply <= 8'd0;
        end else begin
            if (flag_clr) begin f_miss <= 1'b0; f_repl <= 1'b0; f_def <= 1'b0; f_cap <= 1'b0; end
            if (arm_begin) begin
                if (armed) f_repl <= 1'b1;
                armed <= 1'b0; pend <= 1'b0; loading <= 1'b1; wp <= 7'd0;
            end else if (loading) begin
                if (ld_we && !wp[6]) wp <= wp + 7'd1;
                if (!s_cs_active) begin
                    loading <= 1'b0;
                    armed   <= (wp != 7'd0);
                end
            end else if (go) begin
                armed <= 1'b0; pend <= 1'b0;
                n_apply <= n_apply + 8'd1;
            end else if (trig & armed) begin   // the STM32's chip select is low (or a replay runs): wait
                pend <= 1'b1; f_def <= 1'b1;
            end
            if (trig & ~armed & ~loading) f_miss <= 1'b1;
            if (cap_go) f_cap <= 1'b1;
        end
    end

    // ---- timestamps ----
    // ts_event: the edge latch's edge, or (while the edge latch is not waiting for one) a capture start
    reg [TW-1:0] ts_apply, ts_event;
    wire e_wait = (e_mode != 2'd0) & ~e_hit;
    always @(posedge clk) begin
        if (go | (rise & ~armed)) ts_apply <= now;
        if (e_fire | (cap_go & ~e_wait)) ts_event <= now;
    end

    // ---- replay ----
    localparam [1:0] R_GAP = 2'd0, R_BYTE = 2'd1, R_HOLD = 2'd2;
    reg [1:0] rst_s;             // replay state
    reg [3:0] tmr;
    reg [5:0] nb;                // bytes left in this frame
    reg       inc, cs_r, rv_r;
    always @(posedge clk) begin
        rv_r <= 1'b0;
        if (rst) begin
            active <= 1'b0; cs_r <= 1'b0; inc <= 1'b0; rp <= 7'd0; tmr <= 4'd0; rst_s <= R_GAP;
        end else if (go) begin
            active <= 1'b1; cs_r <= 1'b0; inc <= 1'b0; rp <= 7'd0; tmr <= 4'd1; rst_s <= R_GAP;
        end else if (active) begin
            if (tmr != 4'd0) tmr <= tmr - 4'd1;
            case (rst_s)
                R_GAP: if (tmr == 4'd0) begin
                    if (rp[6] || rdata == 8'd0) active <= 1'b0;   // the end of the armed frames (the 0 byte)
                    else begin
                        nb <= rdata[5:0]; rp <= rp + 7'd1; cs_r <= 1'b1; tmr <= P - 1; rst_s <= R_BYTE;
                    end
                end
                R_BYTE: begin
                    if (inc && tmr == P / 2) begin rp <= rp + 7'd1; inc <= 1'b0; end
                    if (tmr == 4'd0) begin
                        rv_r <= 1'b1; nb <= nb - 6'd1; tmr <= P - 1;
                        if (nb == 6'd1) rst_s <= R_HOLD; else inc <= 1'b1;
                    end
                end
                default: if (tmr == 4'd0) begin   // R_HOLD: the last byte held, then chip select off
                    cs_r <= 1'b0; rp <= rp + 7'd1; tmr <= P - 1; rst_s <= R_GAP;
                end
            endcase
        end
    end

    // the STM32's frame that overlaps a replay is dropped up to its chip select rise
    always @(posedge clk) begin
        if (rst) begin drop <= 1'b0; f_coll <= 1'b0; end
        else begin
            if (active & s_cs_active) begin drop <= 1'b1; f_coll <= 1'b1; end
            else if (~s_cs_active) drop <= 1'b0;
            if (flag_clr & ~(active & s_cs_active)) f_coll <= 1'b0;
        end
    end

    assign d_rx_byte   = active ? rdata : s_rx_byte;
    assign d_rx_valid  = active ? rv_r  : (s_rx_valid & ~drop);
    assign d_cs_active = active ? cs_r  : (s_cs_active & ~drop);

    // ---- status bytes ----
    reg [2:0] ri;                // wraps after b7: the block repeats
    assign flag_clr = rd_adv & (ri == 3'd0);
    always @(posedge clk) begin
        if (rst | ~d_cs_active) ri <= 3'd0;
        else if (rd_adv) ri <= ri + 3'd1;
    end
    wire [23:0] ta = ts_apply, tv = ts_event;   // TW <= 24: zero-extended
    always @* begin
        case (ri)
            3'd0:  rd_byte = {active, f_cap, e_hit, f_coll, f_def, f_repl, armed, f_miss};
            3'd1:  rd_byte = n_apply;
            3'd2:  rd_byte = ta[7:0];
            3'd3:  rd_byte = ta[15:8];
            3'd4:  rd_byte = ta[23:16];
            3'd5:  rd_byte = tv[7:0];
            3'd6:  rd_byte = tv[15:8];
            default: rd_byte = tv[23:16];
        endcase
    end
endmodule
