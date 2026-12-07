// SX1262 interface: SPI frame engine, BUSY handshake, NRESET, DIO1 interrupt.
//
// Datasheet: Semtech DS_SX1261-2 Rev 2.2 (Dec 2024), section numbers below.
//
// One SPI command is one frame: NSS low, 0..511 bytes, NSS high (8.2, 10.2: the chip ends a command
// on NSS rising, so the bytes of one command must not be split by an NSS pulse). The host fills a
// 512-byte buffer (128 words, big-endian: frame byte 0 is bits 31:24 of word 0), writes the length
// and `start`. The engine then:
//   1. waits HOLDOFF cycles after the previous frame (BUSY rises up to TSW = 600 ns after NSS
//      rising, 8.3.1; this also covers t9 NSS high >= 125 ns),
//   2. with wait_busy, waits for BUSY low (8.3.1, 10: before every command), at most TIMEOUT cycles;
//      on timeout the frame is not sent and timeout_err is set,
//   3. drops NSS, waits one SCK period (t1 >= 32 ns), clocks the bytes in SPI mode 0 (CPOL 0,
//      CPHA 0, MSB first: MOSI changes on SCK falling, the chip samples on rising; the chip drives MISO
//      on falling, t7 <= 15 ns, 8.2 Table 8-1), waits one SCK period (t8 >= 31.25 ns), raises NSS.
// The MISO bytes replace the sent bytes in the buffer (byte i of the reply is the byte clocked in
// while byte i went out), so a read command's data sits at the same offsets the host sent NOPs.
//
// wake: drop NSS first, then wait for BUSY low, then clock (wake-up from SLEEP: the NSS falling edge
// wakes the chip and BUSY stays high until it can take a command, 8.2.2, 13.1.1). len may be 0.
//
// MISO sampling: the chip changes MISO only after our SCK falling edge reaches it, so the engine
// samples MISO (registered at the pad) in the cycle where it drives the next SCK falling edge: a full
// SCK period after the previous falling edge, not half. Round trip FPGA out + t7 + FPGA in is about
// 25 ns: div 3 (15.6 MHz at 125 MHz sys, under the 16 MHz max) still leaves about 30 ns.
//
// NRESET: follows sw_nreset, but once low it stays low for at least RESET_MIN cycles (8.1: "held low
// for typically 100 us"). sys reset (FPGA configuration) drives it low; the host releases it.
//
// DIO1 is a level (13.3.4: high until every IRQ mapped to it is cleared). A rising edge sets
// irq_pending (cleared by irq_ack) and pulses dio1_rise (to the MSI and, later, to a timestamp).
//
// Timed-TX hook: start_ext starts the loaded frame like `start` (for a SetTx sent when the RX sample
// counter reaches a value); dio1_rise is the edge to timestamp on the same counter. Both are tied off
// in the SoC until the timed-TX logic exists.

`default_nettype none

module sx1262_spi #(
    parameter integer HOLDOFF   = 125,        // sys cycles: 1 us at 125 MHz (TSW 600 ns + 2 sync cycles)
    parameter integer TIMEOUT   = 12500000,   // sys cycles of BUSY wait: 100 ms at 125 MHz
    parameter integer RESET_MIN = 25000       // sys cycles of NRESET low: 200 us at 125 MHz
) (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  div,          // SCK = clk / (2 * (div + 1)); values below 3 count as 3

    // Buffer, host side. ptr auto-increments after each buf_we and each buf_re.
    input  wire        ptr_we,
    input  wire [6:0]  ptr_val,
    input  wire        buf_we,       // ignored while xfer_busy
    input  wire [31:0] buf_wdata,
    input  wire        buf_re,       // read strobe of buf_rdata (the word is taken before ptr moves)
    output wire [31:0] buf_rdata,    // word at ptr
    output reg  [6:0]  ptr,

    // Frame control
    input  wire        start,        // pulse; ignored while xfer_busy
    input  wire        start_ext,    // timed-TX hook, same as start
    input  wire [8:0]  len,          // bytes, 0..511
    input  wire        wait_busy,
    input  wire        wake,
    output wire        xfer_busy,
    output reg         timeout_err,  // last frame not sent: BUSY stayed high; cleared by the next start
    output reg  [31:0] frames,       // frames sent (wraps)

    // Reset
    input  wire        sw_nreset,
    output reg         nreset,

    // Radio status (synchronised)
    output wire        busy_s,
    output wire        dio1_s,
    output wire        dio1_rise,
    output reg         irq_pending,
    input  wire        irq_ack,

    // Pins
    output reg         spi_nss,
    output reg         spi_sck,
    output reg         spi_mosi,
    input  wire        spi_miso,
    input  wire        busy_pad,
    input  wire        dio1_pad
);

    // ------------------------------------------------------------------ synchronisers
    (* ASYNC_REG = "TRUE" *) reg [1:0] busy_sync = 2'b11;
    (* ASYNC_REG = "TRUE" *) reg [1:0] dio1_sync = 2'b00;
    reg dio1_d = 1'b0;
    (* IOB = "TRUE" *) reg miso_q = 1'b0;
    always @(posedge clk) begin
        busy_sync <= {busy_sync[0], busy_pad};
        dio1_sync <= {dio1_sync[0], dio1_pad};
        dio1_d    <= dio1_sync[1];
        miso_q    <= spi_miso;
    end
    assign busy_s    = busy_sync[1];
    assign dio1_s    = dio1_sync[1];
    assign dio1_rise = dio1_sync[1] & ~dio1_d;

    always @(posedge clk)
        if (rst)            irq_pending <= 1'b0;
        else if (dio1_rise) irq_pending <= 1'b1;
        else if (irq_ack)   irq_pending <= 1'b0;

    // ------------------------------------------------------------------ NRESET
    reg [19:0] rst_cnt;
    always @(posedge clk) begin
        if (rst) begin
            nreset  <= 1'b0;
            rst_cnt <= 20'd0;
        end else if (!sw_nreset) begin
            nreset <= 1'b0;
            if (nreset)                   rst_cnt <= 20'd0;
            else if (rst_cnt < RESET_MIN) rst_cnt <= rst_cnt + 20'd1;
        end else if (!nreset) begin
            if (rst_cnt >= RESET_MIN) nreset  <= 1'b1;
            else                      rst_cnt <= rst_cnt + 20'd1;
        end
    end

    // ------------------------------------------------------------------ buffer (4 byte lanes)
    reg [7:0] lane0 [0:127];
    reg [7:0] lane1 [0:127];
    reg [7:0] lane2 [0:127];
    reg [7:0] lane3 [0:127];

    assign buf_rdata = {lane0[ptr], lane1[ptr], lane2[ptr], lane3[ptr]};

    reg  [8:0] bi;                       // engine byte index
    wire [6:0] bw = bi[8:2];
    wire [7:0] byte_rd = (bi[1:0] == 2'd0) ? lane0[bw] :
                         (bi[1:0] == 2'd1) ? lane1[bw] :
                         (bi[1:0] == 2'd2) ? lane2[bw] : lane3[bw];

    reg       eng_we;
    reg [7:0] eng_byte;

    localparam S_IDLE = 3'd0, S_WAIT = 3'd1, S_LEAD = 3'd2, S_SHIFT = 3'd3, S_TRAIL = 3'd4;
    reg [2:0] st;
    assign xfer_busy = (st != S_IDLE);

    always @(posedge clk) begin
        if (eng_we) begin
            case (bi[1:0])
            2'd0: lane0[bw] <= eng_byte;
            2'd1: lane1[bw] <= eng_byte;
            2'd2: lane2[bw] <= eng_byte;
            default: lane3[bw] <= eng_byte;
            endcase
        end else if (buf_we && !xfer_busy) begin
            lane0[ptr] <= buf_wdata[31:24];
            lane1[ptr] <= buf_wdata[23:16];
            lane2[ptr] <= buf_wdata[15:8];
            lane3[ptr] <= buf_wdata[7:0];
        end
    end

    always @(posedge clk)
        if (rst)                              ptr <= 7'd0;
        else if (ptr_we)                      ptr <= ptr_val;
        else if ((buf_we && !xfer_busy) || buf_re) ptr <= ptr + 7'd1;

    // ------------------------------------------------------------------ engine
    reg  [7:0]  cnt;
    wire        tick = (cnt == 8'd0);
    reg  [7:0]  hold_cnt;
    reg  [23:0] wait_cnt;
    reg  [8:0]  nbytes;
    reg  [2:0]  bitn;                    // bits left in the byte - 1
    reg  [7:0]  sh_out, sh_in;
    reg         lead2;                   // second half period of the lead / trail
    reg         r_wait_busy, r_wake;
    reg         load_next;
    wire [7:0]  d = (div < 8'd3) ? 8'd3 : div;   // the byte reload needs 2 cycles inside a half period

    always @(posedge clk) begin
        eng_we    <= 1'b0;
        load_next <= eng_we && (bi + 9'd1 != nbytes);
        if (rst) begin
            st          <= S_IDLE;
            spi_nss     <= 1'b1;
            spi_sck     <= 1'b0;
            spi_mosi    <= 1'b0;
            cnt         <= 8'd0;
            hold_cnt    <= HOLDOFF;
            timeout_err <= 1'b0;
            frames      <= 32'd0;
        end else begin
            cnt <= tick ? d : cnt - 8'd1;
            if (hold_cnt != 8'd0 && spi_nss) hold_cnt <= hold_cnt - 8'd1;
            case (st)
            S_IDLE: begin
                spi_sck <= 1'b0;
                if (start || start_ext) begin
                    nbytes      <= len;
                    r_wait_busy <= wait_busy;
                    r_wake      <= wake;
                    timeout_err <= 1'b0;
                    wait_cnt    <= 24'd0;
                    bi          <= 9'd0;
                    st          <= S_WAIT;
                end
            end
            S_WAIT: begin
                // wake: NSS goes low once the hold-off is over, then BUSY is awaited with NSS low.
                if (r_wake && hold_cnt == 8'd0) spi_nss <= 1'b0;
                if (hold_cnt == 8'd0 && (!r_wait_busy && !r_wake || !busy_s)) begin
                    spi_nss  <= 1'b0;
                    sh_out   <= byte_rd;
                    spi_mosi <= byte_rd[7];
                    bitn     <= 3'd7;
                    lead2    <= 1'b0;
                    cnt      <= d;
                    st       <= S_LEAD;
                end else if (hold_cnt == 8'd0) begin
                    wait_cnt <= wait_cnt + 24'd1;
                    if (wait_cnt >= TIMEOUT - 1) begin
                        timeout_err <= 1'b1;
                        spi_nss     <= 1'b1;
                        hold_cnt    <= HOLDOFF;
                        st          <= S_IDLE;
                    end
                end
            end
            S_LEAD: if (tick) begin              // one SCK period with NSS low before the first edge
                lead2 <= ~lead2;
                if (lead2) st <= (nbytes == 9'd0) ? S_TRAIL : S_SHIFT;
            end
            S_SHIFT: if (tick) begin
                if (!spi_sck) begin
                    spi_sck <= 1'b1;             // rising: the chip samples MOSI
                end else begin
                    spi_sck <= 1'b0;             // falling: sample MISO (see header), shift MOSI
                    if (bitn == 3'd0) begin
                        eng_byte <= {sh_in[6:0], miso_q};
                        eng_we   <= 1'b1;        // written at bi before it moves (next cycle)
                    end else begin
                        sh_in    <= {sh_in[6:0], miso_q};
                        sh_out   <= {sh_out[6:0], 1'b0};
                        spi_mosi <= sh_out[6];
                        bitn     <= bitn - 3'd1;
                    end
                end
            end
            S_TRAIL: if (tick) begin             // one SCK period after the last edge, then NSS high
                lead2 <= ~lead2;
                if (lead2) begin
                    spi_nss  <= 1'b1;
                    hold_cnt <= HOLDOFF;
                    frames   <= frames + 32'd1;
                    st       <= S_IDLE;
                end
            end
            endcase

            // Next byte: loaded one cycle after the write, when bi points at it. That is two cycles
            // after the falling edge, so the first bit has (div - 1) cycles of setup to the next rise.
            if (load_next) begin
                sh_out   <= byte_rd;
                spi_mosi <= byte_rd[7];
                bitn     <= 3'd7;
            end

            // Byte done: eng_we writes this cycle at the current bi, then move on.
            if (eng_we) begin
                if (bi + 9'd1 == nbytes) begin
                    lead2 <= 1'b0;
                    st    <= S_TRAIL;
                end else begin
                    bi <= bi + 9'd1;
                end
            end
        end
    end

endmodule

`default_nettype wire
