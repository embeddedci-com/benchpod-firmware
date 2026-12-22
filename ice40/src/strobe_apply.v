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
// select rise and the `collision` flag is set.  An edge while the
// STM32's chip select is low waits for the rise (`deferred`, and the timestamp is the later replay
// start).  One frame set is armed at a time: a new STROBE_ARM replaces it (`replaced`); an edge with
// nothing armed is `unarmed` and only timestamps itself, which is how the firmware reads the counter
// at a known TIM5 tick (the clock sync and drift measurement).
//
// STROBE_STATUS (0x49) and the reply bytes clocked out during STROBE_ARM's payload (full duplex):
//   b0  flags: bit0 unarmed edge*, bit1 armed, bit2 replaced*, bit3 deferred*, bit4 collision*,
//              bit5 the edge latch fired, bit6 a capture started*, bit7 a replay is running
//              (* sticky, cleared once STROBE_STATUS has sent b0; an arm's reply leaves them)
//   b1  [3:0] apply_count (wraps), [4] last load rejected (v72, cleared on next arm)
//   b2..b3  timestamp: the free-running 16-bit counter on clk (24 MHz, wraps every 2.73 ms; the
//           firmware extends it) at the last replay start, unarmed edge or edge-latch edge
// The block repeats after b3 (4 bytes).  A replayed CAPTURE starts the producers a fixed time after
// the replay start (11 * P + 1..4 clk for the 11-byte frame), so the apply timestamp times it too.
//
// Edge latch (STROBE_EDGE 0x48, 1 byte: [3:0] channel (wire index, LA ch+1), [5:4] 0 off, 1 rising,
// 2 falling, 3 either, [6] also replay the armed frames on that edge (hardware reaction)): the first
// matching edge of the synchronized LA level after the write latches the timestamp and sets flag
// bit5 (cleared by the next STROBE_EDGE).  The level passes la_levels' 2-flop synchronizer: the
// timestamp is 2..3 clk after the pin edge (+ the input pad register).  Used for wait_for and
// start_on (trigger in).
// v71, bit 6 (fault sets switched by an edge): the timestamp stays the edge's when its replay is
// deferred by the STM32's chip select (`deferred` says so; v70 overwrote it with the replay start),
// and edge_sel/edge_hit tell the top to put the latch on BUSY (high = fired) while bit 6 is set, so
// the firmware sees the hit on a GPIO without a frame that would defer the replay.
// ============================================================================
module strobe_apply #(
    parameter TW = 16,           // timestamp counter width (16: wraps every 2.73 ms at 24 MHz; the firmware extends it)
    parameter P  = 8             // clk per replayed byte (4 or 8: the byte timer has 3 bits)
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
    input  wire [7:0]  edge_cfg,
    input  wire [13:0] la_levels,
    input  wire [13:0] la_half,
    // CAPTURE started the producers
    input  wire        cap_go,

    // status byte mux (cmd_dispatch loads tx_byte with rd_byte, then pulses rd_adv)
    input  wire        rd_adv,
    output reg  [7:0]  rd_byte,
    // v71: STROBE_EDGE's bit 6 is set (edge_sel), and the latch fired (edge_hit): the top's BUSY
    output wire        edge_sel,
    output wire        edge_hit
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
    // one pointer: the load's write address, then the replay's read address (never both at once)
    wire [6:0] wp;               // 64: the end of the buffer (later bytes are dropped; the replay stops)
    reg  [7:0] rdata;
    // The replayed byte and the mux select from fabric flops of their own: the decoder's paths into the
    // clk48 crossings (loop_arm_cdc, dac_wr_cdc) start at a flop, not at the block RAM's slow output or at
    // `active` with its fanout (the x48 gate).  rbyte follows rdata one clk later: the replay reads the
    // next byte P/2 clk before it is sent.
    reg  [7:0] rbyte;
    (* keep *) reg msel;
    always @(posedge clk) rbyte <= rdata;
    // the chip-select rise that ends the load writes a 0 after the last byte: the replay ends there
    // even when the firmware sent no 0 byte (the buffer keeps older bytes past it)
    wire end_wr = loading & ~s_cs_active & ~arm_begin & ~wp[6];
    always @(posedge clk) begin
        if ((ld_we | end_wr) && !wp[6]) mem[wp[5:0]] <= end_wr ? 8'd0 : s_rx_byte;
        rdata <= mem[wp[5:0]];
    end

    // v72: validate the entire arm before making any frame executable. A zero
    // ends the list only at a frame boundary. Bytes after it are padding.
    // A full 64-byte buffer is legal if the last frame is complete.
    reg ended, rejected;
    wire [5:0] remaining;
    wire take = loading && ld_we && !ended;
    wire incomplete = rejected | (remaining != 0);
    always @(posedge clk) begin
        if (rst || arm_begin) begin
            ended <= 0;
            rejected <= 0;
        end else if (loading) begin
            if (!s_cs_active) rejected <= incomplete;
            else if (take) begin
                if (wp[6]) rejected <= 1;
                else if (remaining == 0) begin
                    if (s_rx_byte == 0) ended <= 1;
                    if (|s_rx_byte[7:6]) rejected <= 1;
                end
            end
        end
    end

    // ---- edge latch ----
    reg  [3:0] e_ch;
    reg  [1:0] e_mode = 2'd0;
    reg        e_apply, e_new, e_prev, e_hit;
    wire [15:0] lv16 = {2'b00, la_levels};
    wire       e_lvl = lv16[e_ch];
    // At the firing edge la_levels holds the pad from two rising edges
    // ago. The preceding pair's B sample lies half a tick before that
    // pad sample. Register the pair before indexing it so the crossing
    // ends at a flop. The phase never controls replay or edge detection.
    reg [13:0] half_q;
    always @(posedge clk) half_q <= la_half;
    wire [15:0] half16 = {2'b00, half_q};
    reg fine;
    always @(posedge clk) if (edge_stb) fine <= edge_cfg[7];
    assign edge_sel = e_apply;
    assign edge_hit = e_hit;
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
    reg pend, active;
    reg f_miss, f_repl, f_def, f_cap;
    reg [3:0] n_apply;
    wire trig = rise | (e_fire & e_apply);
    wire go   = armed & ~active & ~s_cs_active & (trig | pend);
    wire flag_clr;

    always @(posedge clk) begin
        if (rst) begin
            armed <= 1'b0; loading <= 1'b0; pend <= 1'b0;
            f_miss <= 1'b0; f_repl <= 1'b0; f_def <= 1'b0; f_cap <= 1'b0; n_apply <= 8'd0;
        end else begin
            if (flag_clr) begin f_miss <= 1'b0; f_repl <= 1'b0; f_def <= 1'b0; f_cap <= 1'b0; end
            if (arm_begin) begin
                if (armed) f_repl <= 1'b1;
                armed <= 1'b0; pend <= 1'b0; loading <= 1'b1;
            end else if (loading) begin
                if (!s_cs_active) begin
                    loading <= 1'b0;
                    armed   <= (wp != 7'd0) && !incomplete;
                end
            end else if (go) begin
                armed <= 1'b0; pend <= 1'b0;
                n_apply <= n_apply + 4'd1;
            end else if (trig & armed) begin   // the STM32's chip select is low (or a replay runs): wait
                pend <= 1'b1; f_def <= 1'b1;
            end
            if (trig & ~armed & ~loading) f_miss <= 1'b1;
            if (cap_go) f_cap <= 1'b1;
        end
    end

    // ---- timestamps ----
    // one latch (the loop image is full): the replay start, an unarmed edge, or the edge latch's edge.
    // A replay the edge latch started and the chip select deferred keeps the edge's time (v71).
    reg [TW-1:0] ts_apply;
    // Status b1[6:5] = {valid, early}. Clear both when a different
    // timestamp replaces this one. A deferred edge keeps its phase.
    reg [1:0] phase = 0;
    always @(posedge clk) begin
        if ((go & ~(pend & e_hit & e_apply)) | (rise & ~armed) | e_fire)
            ts_apply <= now;
        if (rst || edge_stb) phase <= 0;
        else if (e_fire && fine) phase <= {1'b1, half16[e_ch] == e_lvl};
        else if ((go & ~(pend & e_hit & e_apply)) | (rise & ~armed) | e_fire)
            phase <= 0;
    end

    // ---- replay ----
    localparam [1:0] R_GAP = 2'd0, R_BYTE = 2'd1, R_HOLD = 2'd2;
    reg [1:0] rst_s;             // replay state
    reg [2:0] tmr;
    reg inc, cs_r, rv_r;
    // Load and replay never overlap. Share one length counter. Its input
    // comes from the SPI byte on load and the RAM on replay.
    wire length_read = active && rst_s == R_GAP && tmr == 0;
    wire send_byte = active && rst_s == R_BYTE && tmr == 0;
    lc_counter #(.W(6)) length_i (
        .clk(clk), .rst(rst | arm_begin),
        .load((take && remaining == 0) || length_read),
        .val(loading ? s_rx_byte[5:0] : rdata[5:0]),
        .en(take || send_byte), .hold0(1'b0), .q(remaining), .co()
    );

    // One increment per load byte, length, replay byte or frame end.
    wire advance = loading ? (ld_we && !wp[6]) :
                   active && ((rst_s == R_BYTE) ? (inc && tmr == P / 2) : tmr == 0);
    lc_counter #(.W(7), .UP(1)) address_i (
        .clk(clk), .rst(rst || (!loading && !active)),
        .load(1'b0), .val(7'b0), .en(advance), .hold0(1'b0), .q(wp), .co()
    );

    // Only the mux and active flops need the combinational trigger. Park
    // the serializer in its initial state while idle, including the go edge.
    always @(posedge clk) begin
        if (rst || (length_read && (wp[6] || rdata == 0))) begin
            active <= 0; msel <= 0;
        end else if (go) begin
            active <= 1; msel <= 1;
        end
        rv_r <= !rst && send_byte;
        if (rst || !active) begin
            cs_r <= 0; inc <= 0; tmr <= 1; rst_s <= R_GAP;
        end else begin
            // P is a power of two. Reload on zero, including the gap.
            tmr <= tmr == 0 ? P - 1 : tmr - 1'b1;
            case (rst_s)
                R_GAP: if (tmr == 0 && !wp[6] && rdata != 0) begin
                    cs_r <= 1; rst_s <= R_BYTE;
                end
                R_BYTE: begin
                    if (inc && tmr == P / 2) begin inc <= 0; end
                    if (tmr == 0) begin
                        if (remaining == 1) rst_s <= R_HOLD; else inc <= 1;
                    end
                end
                default: if (tmr == 0) begin
                    cs_r <= 0; rst_s <= R_GAP;
                end
            endcase
        end
    end

    // the STM32's frame that overlaps a replay is dropped up to its chip select rise (its tail would
    // otherwise reach the dispatcher as a frame of its own)
    reg drop, f_coll;
    always @(posedge clk) begin
        if (rst) begin drop <= 1'b0; f_coll <= 1'b0; end
        else begin
            if (active & s_cs_active) begin drop <= 1'b1; f_coll <= 1'b1; end
            else if (~s_cs_active) drop <= 1'b0;
            if (flag_clr & ~(active & s_cs_active)) f_coll <= 1'b0;
        end
    end
    assign d_rx_byte   = msel ? rbyte : s_rx_byte;
    assign d_rx_valid  = msel ? rv_r  : (s_rx_valid & ~drop);
    assign d_cs_active = msel ? cs_r  : (s_cs_active & ~drop);

    // ---- status bytes ----
    reg [1:0] ri;                // wraps after b3: the block repeats
    assign flag_clr = rd_adv & (ri == 2'd0) & ~loading;   // STROBE_STATUS clears; an arm's reply does not
    always @(posedge clk) begin
        if (rst | ~d_cs_active) ri <= 2'd0;
        else if (rd_adv) ri <= ri + 2'd1;
    end
    wire [15:0] ta = ts_apply;   // TW <= 16: zero-extended
    always @* begin
        case (ri)
            2'd0:  rd_byte = {active, f_cap, e_hit, f_coll, f_def, f_repl, armed, f_miss};
            2'd1:  rd_byte = {1'b0, phase, rejected, n_apply};
            2'd2:  rd_byte = ta[7:0];
            default: rd_byte = ta[15:8];
        endcase
    end
endmodule
