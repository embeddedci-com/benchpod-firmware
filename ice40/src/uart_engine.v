// ============================================================================
// uart_engine.v — soft UART (8N1) with TX/RX FIFOs, for the UART proxy feature.
//
// The bench pod can mock/bridge a DUT UART through two LA channels: this engine
// serialises TX bytes onto `tx_out` (idle high, push-pull via la_bank) and
// deserialises `rx_in` into bytes.  The STM32 (SPI orchestrator) pushes TX
// bytes and drains RX bytes over SPI (cmd_dispatch opcodes 0x70-0x74) and
// bridges them to the console / a TCP client.
//
// Frame: 8 data bits, then (v56) an optional even or odd parity bit, then 1 or 2 stop bits
// (8N1 by default; Modbus RTU uses 8E1 or 8N2).  The receiver checks the parity bit and the
// first stop bit only, as most UARTs do: a 2-stop-bit sender is read fine either way.  The bit period in system
// clocks is supplied as `cfg_div` (the STM32 computes round(24 MHz / baud) so the
// FPGA needs no divider).  RX uses mid-bit sampling: on the start edge it waits
// half a bit to the middle of the start bit (re-checking it is still low to
// reject glitches), then one full bit period to the middle of each data bit.
// Accurate for our clk/baud ratios (208 clks/bit @115200); very high baud
// (>~230400) gets coarse and is best-effort.
//
// Two independent 256-byte ring FIFOs (one writer + one reader each → one
// SB_RAM40_4K block each) decouple the baud-paced wire from the bursty SPI
// link.  RX overflow drops the byte and latches a sticky flag (cleared on a
// status read).
// ============================================================================

// ---- small 1-writer / 1-reader ring FIFO (depth 2^AW, 256 by default) -------
// (v54: AW is a parameter; the emulation image's shared sensor FIFO is the same ring at AW = 9.)
module uart_fifo #(
    parameter AW = 8
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        we,
    input  wire [7:0]  wdata,
    input  wire        re,
    output wire [7:0]  rdata,   // current head (1-cycle settle after a pop)
    output wire [AW:0] count,   // occupancy 0..2^AW
    output wire        full,
    output wire        empty
);
    // no_rw_check: a read of the slot being written in the same cycle may return
    // anything instead of the old byte.  Without it yosys emulates read-first with a
    // delayed write and a bypass (~22 LUTs per FIFO).  Nobody consumes such a read:
    // a collision needs rptr_next == wptr, i.e. the FIFO is empty (the head is not
    // valid yet) or a pop hands over the slot being pushed; the head register is
    // re-read every cycle, so the bad value lives one cycle.  TX loads the head only
    // in TX_LOAD, one cycle after an IDLE cycle that saw !empty with no pop.  RX's
    // reader (cmd_dispatch) samples once per SPI byte (>= 16 clks) and pops one
    // cycle after sampling, so it never samples the cycle after its own pop.
    (* no_rw_check *) reg [7:0] mem [0:(1<<AW)-1];
    reg [AW-1:0] wptr, rptr;
    reg [AW:0]   cnt;
    reg [7:0] rdata_r;

    assign rdata = rdata_r;
    assign count = cnt;
    // cnt never exceeds 2^AW (it only counts up while not full), so its top bit alone is "full".
    assign full  = cnt[AW];
    assign empty = (cnt == {(AW+1){1'b0}});

    wire we_e = we & ~full;
    wire re_e = re & ~empty;

    // The next read pointer as one carry chain (rptr + re_e): it is both rptr's next value
    // and the head's read address, so no separate increment and 8-bit mux.
    wire [AW-1:0] rptr_nx = rptr + {{(AW-1){1'b0}}, re_e};
    // cnt +1 / -1 / 0 as one add: -1 is + all-ones, +1 is the carry in.
    wire       cnt_dn  = re_e & ~we_e;
    wire       cnt_up  = we_e & ~re_e;
    wire [AW:0] cnt_nx = cnt + {(AW+1){cnt_dn}} + {{AW{1'b0}}, cnt_up};

    always @(posedge clk) begin
        if (rst) begin
            wptr <= {AW{1'b0}};
            rptr <= {AW{1'b0}};
            cnt  <= {(AW+1){1'b0}};
        end else begin
            if (we_e) begin mem[wptr] <= wdata; wptr <= wptr + {{(AW-1){1'b0}}, 1'b1}; end
            rptr <= rptr_nx;
            cnt  <= cnt_nx;
        end
        // Present the next head: after a pop, show mem[rptr+1] so the head is
        // ready by the next consumer access (SPI/baud are far slower).
        rdata_r <= mem[rptr_nx];
    end
endmodule


module uart_engine #(
    // v60: one parameter per frame option (until v59 one PARITY parameter gated all of them).
    // 0 drops that option's logic: UART2, the emulation image's sensor UART, sets them all to 0
    // (8N1, push-pull, no DE: its streams never need them, and the emulation image is the full one).
    parameter HAS_PARITY = 1,   // v56: parity (even/odd) and two stop bits, cfg_frame[2:0]
    parameter HAS_HD     = 1,   // v57: half duplex, open-drain TX with RX masked while sending, cfg_frame[3]
    parameter HAS_DE     = 1,   // v58: an RS-485 DE output, cfg_de / cfg_de_ch
    parameter HAS_GAP    = 1    // v78: idle bit times after each sent frame, cfg_gap
)(
    input  wire        clk,
    input  wire        rst,

    // ---- configuration (latched on cfg_stb; cleared on disable_stb) ----
    input  wire        cfg_stb,
    input  wire [3:0]  cfg_rx_ch,
    input  wire [3:0]  cfg_tx_ch,
    input  wire [23:0] cfg_div,      // bit period in system clocks
    input  wire        cfg_enable,
    input  wire [3:0]  cfg_frame,    // v56: {stop2, odd, parity}; 0 = 8N1 (older firmware sends 0)
                                     // v57: bit 3 half duplex (open-drain TX, RX masked while TX shifts)
    input  wire [1:0]  cfg_de,       // v58: {active low, enable}: drive an RS-485 transceiver's DE
    input  wire [3:0]  cfg_de_ch,    // v58: the LA channel for DE
    input  wire [5:0]  cfg_gap,      // v78: idle bit times TX adds after each frame's stop bit(s), 0 = none
    input  wire        disable_stb,

    // latched channel assignment (top routes the bus + la_bank from these)
    output reg  [3:0]  rx_ch,
    output reg  [3:0]  tx_ch,
    output reg         armed,
    output reg         tx_od,        // v57: half duplex: la_bank drives TX open drain (low or released)
    // v58: DE of an RS-485 transceiver, driven by la_bank on de_ch while de_on: active from the
    // moment a byte is queued (before its start bit) to the end of the last stop bit, so the
    // transceiver's driver is on exactly while the pod transmits and its receiver otherwise.
    output reg  [3:0]  de_ch,
    output wire        de_on,
    output wire        de_val,

    // ---- TX FIFO write port (cmd_dispatch UART_WRITE) ----
    input  wire        tx_we,
    input  wire [7:0]  tx_wdata,
    output wire        tx_full,
    output wire        tx_empty,

    // ---- RX FIFO read port (cmd_dispatch UART_READ / UART_STATUS) ----
    input  wire        rx_re,
    output wire [7:0]  rx_rdata,
    output wire [8:0]  rx_avail,
    output reg         rx_overflow,   // sticky; cleared by status read strobe
    input  wire        rx_ovf_clr,
    output reg         rx_frame_err,  // v52: sticky: a frame's stop bit read low; cleared with rx_overflow
    output reg         rx_parity_err, // v56: sticky: a frame's parity bit was wrong (the byte is kept)

    // ---- UART bus (to/from la_bank) ----
    input  wire        rx_in,
    output reg         tx_out         // idle high; la_bank drives push-pull when armed
);

    // ---- latched config ----
    // The bit period `div` is stored in 18 bits, not the 24-bit protocol width: 2^18-1 =
    // 262143 clks/bit @24 MHz is ~92 baud — below any real UART — so the top 6 bits of
    // cfg_div only ever carry an out-of-range value, which we clamp at the config latch.
    // This narrows the three bit-period counters (div/tx_cnt/rx_cnt) 24->18 bits.  The
    // SPI/protocol cfg_div field stays 24-bit (firmware unchanged).
    localparam DIV_W = 18;
    reg [DIV_W-1:0] div;
    reg par_en, par_odd, stop2;       // v56 frame format, latched with div
    reg de_en, de_inv;                // v58 DE output, latched with div
    reg [5:0] gap;                    // v78 inter-byte gap in bit times, latched with div
    // The bit counters reload with `div` and expire at 1, not reload `div - 1` and expire
    // at 0: the same number of clocks per bit (div..1 == div-1..0), without the two 18-bit
    // subtractors.  Safe because div >= 2 (the firmware's range, see below).

    // ---- RX 2-flop synchroniser ----
    // v57 half duplex: RX and TX share one wire, so the receiver would read back every byte
    // TX sends.  While TX shifts a frame (start .. first stop bit) the synchroniser input is
    // forced idle (high), so the host sees only the other side's bytes.  TX releases the line
    // for the stop bit, so the pull-up has a whole bit time to bring it high before RX listens.
    // v78: RX listens from the end of the FIRST stop bit.  A receiver has the byte by then and may
    // answer at once: an RL78 told to expect 2 stop bits starts its reply inside the second one,
    // and masking that too (until v77) cut the reply's start bit and lost its first bytes.
    reg rx_s0, rx_s1;
    wire rx_mask;
    always @(posedge clk) begin
        if (rst) begin rx_s0 <= 1'b1; rx_s1 <= 1'b1; end
        else     begin rx_s0 <= rx_in | rx_mask; rx_s1 <= rx_s0; end
    end

    // ---- config / arm ----
    always @(posedge clk) begin
        if (rst) begin
            armed <= 1'b0; rx_ch <= 4'd0; tx_ch <= 4'd0; div <= 18'd208;
            par_en <= 1'b0; par_odd <= 1'b0; stop2 <= 1'b0; tx_od <= 1'b0;
            de_en <= 1'b0; de_inv <= 1'b0; de_ch <= 4'd0; gap <= 6'd0;
        end else begin
            if (cfg_stb) begin
                rx_ch <= cfg_rx_ch;
                tx_ch <= cfg_tx_ch;
                // v40: the firmware sends cfg_div already in range (2 .. 2^18-1; it clamps in
                // fpga_uart_config), so only the low DIV_W bits are kept.  Until v39 this clamped
                // it here too.  Below 2 the bit timing would be wrong (the counters expire at 1),
                // but nothing locks up.
                div   <= cfg_div[DIV_W-1:0];
                par_en  <= (HAS_PARITY != 0) & cfg_frame[0];
                par_odd <= (HAS_PARITY != 0) & cfg_frame[1];
                stop2   <= (HAS_PARITY != 0) & cfg_frame[2];
                tx_od   <= (HAS_HD != 0)     & cfg_frame[3];
                de_en   <= (HAS_DE != 0)     & cfg_de[0];
                de_inv  <= (HAS_DE != 0)     & cfg_de[1];
                de_ch   <= cfg_de_ch;
                gap     <= (HAS_GAP != 0) ? cfg_gap : 6'd0;
                armed <= cfg_enable;
            end
            if (disable_stb) armed <= 1'b0;
        end
    end

    // v79: both FIFOs are empty while the engine is off, so no byte of one session (possibly for
    // another pin) goes out or reads back in the next.  Registered: one clk after `armed`, long
    // before the next command can write a byte.
    reg flush;
    always @(posedge clk) flush <= rst | ~armed;

    // ============================ TX path ===================================
    wire [7:0] tx_head;
    wire       tx_fifo_empty;
    reg        tx_pop;

    uart_fifo tx_fifo (
        .clk(clk), .rst(flush),
        .we(tx_we), .wdata(tx_wdata),
        .re(tx_pop), .rdata(tx_head),
        .count(/*unused*/), .full(tx_full), .empty(tx_fifo_empty)
    );
    assign tx_empty = tx_fifo_empty;

    localparam TX_IDLE = 3'd0, TX_LOAD = 3'd1, TX_START = 3'd2, TX_DATA = 3'd3, TX_STOP = 3'd4,
               TX_GAP = 3'd5;     // v78: the line idles for `gap` more bit times before the next frame
    (* fsm_encoding = "none" *) reg [2:0]  tx_state;
    wire [DIV_W-1:0] tx_cnt;
    reg [3:0]  tx_bit;
    reg [8:0]  tx_sr;                 // v56: {parity, data}; the parity bit goes out as a 9th bit
    reg        tx_s2;                 // v56: in the first of two stop bits
    reg [5:0]  tx_gap;                // v78: gap bit times left (TX_GAP)
    wire       tx_quiet = (tx_state == TX_IDLE) || (tx_state == TX_GAP);
    assign rx_mask = tx_od & ~tx_quiet & ~(tx_state == TX_STOP && stop2 && !tx_s2);
    // v58 DE: the transmitter has work (a byte queued or a frame shifting out). Between
    // back-to-back bytes the FIFO is not empty, so DE does not drop for the one IDLE clock.  The
    // gap after the last byte is not part of the frame: DE drops with its last stop bit.
    wire tx_busy = ~tx_quiet | ~tx_fifo_empty;
    assign de_on  = armed & de_en;
    assign de_val = tx_busy ^ de_inv;

    // The bit timer in one logic cell per bit (lc_counter): it loads div on TX_LOAD
    // and at the end of every bit, and counts down otherwise.  (The reload at the end of the
    // last bit is not used: TX_LOAD loads it again.)
    wire tx_exp  = (tx_cnt == 18'd1);
    lc_counter #(.W(DIV_W), .UP(0)) tx_timer (
        .clk(clk), .rst(rst || !armed),
        .load((tx_state == TX_LOAD) || tx_exp), .val(div),
        .en(tx_state != TX_IDLE), .hold0(1'b0),
        .q(tx_cnt), .co()
    );

    always @(posedge clk) begin
        tx_pop <= 1'b0;
        if (rst || !armed) begin
            tx_state <= TX_IDLE;
            tx_out   <= 1'b1;       // idle high
            tx_bit   <= 4'd0;
            tx_sr    <= 9'h000;
            tx_s2    <= 1'b0;
            tx_gap   <= 6'd0;
        end else begin
            case (tx_state)
                TX_IDLE: begin
                    tx_out <= 1'b1;
                    // The transition itself gives the FIFO one cycle to present
                    // a valid head (registered read settles after push-into-empty).
                    if (!tx_fifo_empty) tx_state <= TX_LOAD;
                end
                TX_LOAD: begin
                    tx_sr    <= {(^tx_head) ^ par_odd, tx_head};   // now-valid head + its parity bit
                    tx_pop   <= 1'b1;       // advance FIFO
                    tx_out   <= 1'b0;        // start bit
                    tx_state <= TX_START;
                end
                TX_START: begin
                    if (tx_exp) begin
                        tx_out   <= tx_sr[0];   // LSB first
                        tx_bit   <= 4'd0;
                        tx_state <= TX_DATA;
                    end
                end
                TX_DATA: begin
                    if (tx_exp) begin
                        // 8 data bits, or 9 with the parity bit (tx_bit 0..7 / 0..8)
                        if (tx_bit[3] || (tx_bit[2:0] == 3'd7 && !par_en)) begin
                            tx_out   <= 1'b1;   // stop bit
                            tx_s2    <= stop2;
                            tx_state <= TX_STOP;
                        end else begin
                            tx_sr  <= {1'b0, tx_sr[8:1]};
                            tx_out <= tx_sr[1];
                            tx_bit <= tx_bit + 4'd1;
                        end
                    end
                end
                TX_STOP: begin
                    // two stop bits: the first one's expiry reloads the timer for the second
                    tx_gap <= gap;
                    if (tx_exp) begin
                        if (tx_s2) tx_s2 <= 1'b0;
                        else       tx_state <= (gap != 6'd0) ? TX_GAP : TX_IDLE;
                    end
                end
                TX_GAP: begin
                    if (tx_exp) begin
                        tx_gap <= tx_gap - 6'd1;
                        if (tx_gap == 6'd1) tx_state <= TX_IDLE;
                    end
                end
                default: tx_state <= TX_IDLE;
            endcase
        end
    end

    // ============================ RX path ===================================
    reg        rx_push;
    reg  [7:0] rx_sr;   // the FIFO writes it directly: it does not change in the clock after RX_STOP pushes
    wire       rx_fifo_full;

    uart_fifo rx_fifo (
        .clk(clk), .rst(flush),
        .we(rx_push), .wdata(rx_sr),
        .re(rx_re), .rdata(rx_rdata),
        .count(rx_avail), .full(rx_fifo_full), .empty(/*unused*/)
    );

    localparam RX_IDLE = 2'd0, RX_START = 2'd1, RX_DATA = 2'd2, RX_STOP = 2'd3;
    (* fsm_encoding = "none" *) reg [1:0]  rx_state;
    wire [DIV_W-1:0] rx_cnt;
    reg [2:0]  rx_bit;
    reg        rx_brk;                // v52: in RX_STOP after a low stop bit, waiting for the line to rise
    reg        rx_inpar;              // v56: RX_DATA is sampling the parity bit
    reg        rx_p;                  // v56: running parity (starts at par_odd)
    reg        rx_pbad;               // v56: this frame's parity bit was wrong

    // The bit timer in one logic cell per bit (lc_counter), always loaded with div.
    // The half bit to the middle of the start bit is div counted down in steps of 2
    // (hold0): after k clocks it holds div - 2(k-1), which first reaches 2 or 3 at
    // k = floor(div/2) = half_div, the clock the old half_div count reached 1.  So the
    // start bit ends on cnt[17:1] == 1, the others on cnt == 1 as before.  (div >= 2.)
    wire rx_hi0   = (rx_cnt[DIV_W-1:2] == 0);
    wire rx_exp   = rx_hi0 & ~rx_cnt[1] & rx_cnt[0];   // cnt == 1
    wire rx_exp_h = rx_hi0 &  rx_cnt[1];                // cnt == 2 or 3 (half bit)
    wire rx_in_start = (rx_state == RX_START);
    lc_counter #(.W(DIV_W), .UP(0)) rx_timer (
        .clk(clk), .rst(rst || !armed),
        .load(((rx_state == RX_IDLE) && !rx_s1) || (rx_in_start && rx_exp_h && !rx_s1) ||
              (rx_state == RX_DATA && rx_exp)),
        .val(div), .en(rx_state != RX_IDLE), .hold0(rx_in_start),
        .q(rx_cnt), .co()
    );

    always @(posedge clk) begin
        rx_push <= 1'b0;
        if (rx_ovf_clr) begin rx_overflow <= 1'b0; rx_frame_err <= 1'b0; rx_parity_err <= 1'b0; end

        if (rst || !armed) begin
            rx_state    <= RX_IDLE;
            rx_bit      <= 3'd0;
            rx_sr       <= 8'h00;
            rx_brk      <= 1'b0;
            rx_inpar    <= 1'b0;
            rx_p        <= 1'b0;
            rx_pbad     <= 1'b0;
            if (rst) begin rx_overflow <= 1'b0; rx_frame_err <= 1'b0; rx_parity_err <= 1'b0; end
        end else begin
            case (rx_state)
                RX_IDLE: begin
                    if (rx_s1 == 1'b0) begin   // start edge (line went low)
                        rx_state <= RX_START;  // timer loads div (→ middle of start bit)
                    end
                end
                RX_START: begin
                    if (rx_exp_h) begin
                        if (rx_s1 == 1'b0) begin       // genuine start
                            rx_bit   <= 3'd0;          // timer reloads div (→ bit0)
                            rx_inpar <= 1'b0;
                            rx_p     <= par_odd;
                            rx_pbad  <= 1'b0;
                            rx_state <= RX_DATA;
                        end else rx_state <= RX_IDLE;   // glitch
                    end
                end
                RX_DATA: begin
                    if (rx_exp) begin
                        if (rx_inpar) begin             // v56: the parity bit (timer reloaded for it)
                            rx_pbad  <= rx_p ^ rx_s1;
                            rx_state <= RX_STOP;
                        end else begin
                            rx_sr  <= {rx_s1, rx_sr[7:1]};  // LSB first
                            rx_p   <= rx_p ^ rx_s1;
                            if (rx_bit == 3'd7) begin
                                if (par_en) rx_inpar <= 1'b1;
                                else        rx_state <= RX_STOP;
                            end else rx_bit <= rx_bit + 3'd1;
                        end
                    end
                end
                RX_STOP: begin
                    // Sample point at the middle of the stop bit.  v52: a low stop bit is a
                    // framing error (a break, or the wrong baud): the byte is dropped and the
                    // receiver waits here for the line to rise, so a held-low line is one error,
                    // not a stream of 0x00 frames.  (Until v51 every frame was pushed.)  The timer
                    // runs on meanwhile; the next start edge reloads it.
                    if (rx_brk) begin
                        if (rx_s1) begin rx_brk <= 1'b0; rx_state <= RX_IDLE; end
                    end else if (rx_exp) begin
                        if (!rx_s1) begin rx_frame_err <= 1'b1; rx_brk <= 1'b1; end
                        else begin
                            // v56: a parity error keeps the byte (a Modbus CRC rejects the frame
                            // anyway) and latches the sticky flag
                            if (rx_pbad) rx_parity_err <= 1'b1;
                            if (rx_fifo_full) rx_overflow <= 1'b1;
                            else rx_push <= 1'b1;
                            rx_state <= RX_IDLE;
                        end
                    end
                end
            endcase
        end
    end

endmodule
