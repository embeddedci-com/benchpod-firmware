// Testbench: sx1262_spi (src/) against sx1262_model (sim/), with pad and board delays.
//
// The host side is driven the way the CSRs drive it (litex/sdr_m2.py, class LoRa): pointer, word
// writes, start, poll xfer_busy, word reads with auto-increment. Checks:
//   - NRESET stays low for RESET_MIN after power-up and after a short software pulse
//   - the first command waits for BUSY after reset (boot)
//   - WriteBuffer of 256 bytes (258-byte frame) and ReadBuffer back (259 bytes), at 15.6 MHz
//     (div 3) and 7.8 MHz (div 7); the model's MISO is X until t7 after each SCK fall
//   - back-to-back write commands: the next NSS fall waits for BUSY, which rises 600 ns late
//   - ReadRegister / WriteRegister (the LoRa sync word)
//   - SetSleep, then a normal frame times out (not sent), then a wake frame goes through
//   - SetTx -> DIO1 -> irq_pending and one dio1_rise; GetIrqStatus, ClearIrqStatus, irq_ack
//   - start_ext (the timed-TX hook) sends the loaded frame
// The model checks the SPI timing (t1-t9, setup/hold) and BUSY/reset rules on every frame.
`timescale 1ps / 1ps

module tb_sx1262_spi;

    reg clk = 1'b0;
    always #4000 clk = ~clk;   // 125 MHz

    localparam integer RESET_MIN = 25000;   // 200 us
    localparam integer TIMEOUT   = 25000;   // 200 us here (100 ms in the SoC)
    localparam real    T_OUT = 6.0e3;       // FPGA OBUF + trace to the SX1262
    localparam real    T_IN  = 4.0e3;       // trace + FPGA IBUF back

    reg        rst = 1'b1;
    reg [7:0]  div = 8'd3;
    reg        ptr_we = 0, buf_we = 0, buf_re = 0, start = 0, wait_busy = 1, wake = 0;
    reg [6:0]  ptr_val = 0;
    reg [31:0] buf_wdata = 0;
    reg [8:0]  len = 0;
    reg        sw_nreset = 0, irq_ack = 0, start_ext = 0;
    wire [31:0] buf_rdata, frames;
    wire [6:0] ptr;
    wire       xfer_busy, timeout_err, nreset, busy_s, dio1_s, dio1_rise, irq_pending;
    wire       nss, sck, mosi, miso_pad, busy_pad, dio1_pad;

    sx1262_spi #(.HOLDOFF(125), .TIMEOUT(TIMEOUT), .RESET_MIN(RESET_MIN)) dut (
        .clk (clk), .rst (rst), .div (div),
        .ptr_we (ptr_we), .ptr_val (ptr_val), .buf_we (buf_we), .buf_wdata (buf_wdata),
        .buf_re (buf_re), .buf_rdata (buf_rdata), .ptr (ptr),
        .start (start), .start_ext (start_ext), .len (len), .wait_busy (wait_busy), .wake (wake),
        .xfer_busy (xfer_busy), .timeout_err (timeout_err), .frames (frames),
        .sw_nreset (sw_nreset), .nreset (nreset),
        .busy_s (busy_s), .dio1_s (dio1_s), .dio1_rise (dio1_rise), .irq_pending (irq_pending),
        .irq_ack (irq_ack),
        .spi_nss (nss), .spi_sck (sck), .spi_mosi (mosi), .spi_miso (miso_pad),
        .busy_pad (busy_pad), .dio1_pad (dio1_pad)
    );

    // board: delays both ways; MISO has the FPGA pull-up while the chip leaves it high-Z
    wire c_nss, c_sck, c_mosi, c_nreset, c_miso, c_busy, c_dio1;
    assign #(T_OUT) c_nss    = nss;
    assign #(T_OUT) c_sck    = sck;
    assign #(T_OUT) c_mosi   = mosi;
    assign #(T_OUT) c_nreset = nreset;
    assign #(T_IN)  miso_pad = (c_miso === 1'bz) ? 1'b1 : c_miso;
    assign #(T_IN)  busy_pad = c_busy;
    assign #(T_IN)  dio1_pad = c_dio1;

    sx1262_model radio (
        .nss (c_nss), .sck (c_sck), .mosi (c_mosi), .miso (c_miso),
        .nreset (c_nreset), .busy (c_busy), .dio1 (c_dio1)
    );

    // ------------------------------------------------------------ host helpers
    integer fails = 0;
    task check(input cond, input [8*64-1:0] msg);
        if (!cond) begin
            $display("FAIL: %0s at %0t ps", msg, $time);
            fails = fails + 1;
        end
    endtask

    reg [7:0] tx [0:511];
    reg [7:0] rxb [0:511];

    // Load tx[0..n-1], send one frame, read the reply into rxb[0..n-1].
    reg use_ext = 0;   // start the frame with start_ext (timed-TX hook) instead of start
    task frame(input integer n, input w);
        integer k, words;
        begin
            words = (n + 3) / 4;
            @(posedge clk); ptr_val <= 0; ptr_we <= 1;
            @(posedge clk); ptr_we <= 0;
            for (k = 0; k < words; k = k + 1) begin
                @(posedge clk);
                buf_wdata <= {tx[4*k], tx[4*k+1], tx[4*k+2], tx[4*k+3]};
                buf_we <= 1;
            end
            @(posedge clk); buf_we <= 0;
            len <= n; wake <= w;
            if (use_ext) begin
                repeat (50) @(posedge clk);
                check(!xfer_busy && nss, "frame started before start_ext");
                start_ext <= 1;
            end else start <= 1;
            @(posedge clk); start <= 0; start_ext <= 0;
            @(posedge clk);
            while (xfer_busy) @(posedge clk);
            @(posedge clk); ptr_val <= 0; ptr_we <= 1;
            @(posedge clk); ptr_we <= 0;
            for (k = 0; k < words; k = k + 1) begin
                @(posedge clk); buf_re <= 1;
                #1;
                {rxb[4*k], rxb[4*k+1], rxb[4*k+2], rxb[4*k+3]} = buf_rdata;
                @(posedge clk); buf_re <= 0;   // two-cycle strobe would skip a word: one cycle only
                // (the CSR bridge pulses rd_stb for one cycle per read)
            end
            wake <= 0;
        end
    endtask

    integer k, n, m, rises = 0, f0;
    realtime t0;
    always @(posedge clk) if (dio1_rise) rises = rises + 1;

    initial begin
        for (k = 0; k < 512; k = k + 1) tx[k] = 8'h00;
        #100000 rst = 1'b0;

        // ---- reset: released at once by software, NRESET must stay low RESET_MIN cycles
        sw_nreset = 1'b1;
        t0 = $realtime;
        @(posedge nreset);
        check($realtime - t0 >= RESET_MIN * 8000.0 - 16000.0, "NRESET released before RESET_MIN after power-up");
        $display("NRESET low for %0.1f us after power-up", ($realtime - t0) / 1.0e6);

        for (m = 0; m < 2; m = m + 1) begin
            div = m ? 8'd7 : 8'd3;
            // ---- GetStatus right after reset: must wait for the boot (BUSY high)
            tx[0] = 8'hC0; tx[1] = 8'h00;
            f0 = radio.frames;
            frame(2, 0);
            check(!timeout_err, "GetStatus after reset timed out");
            check(radio.frames == f0 + 1, "GetStatus frame not seen by the model");
            check(rxb[1] == 8'h22, "GetStatus reply");

            // ---- WriteBuffer, 256 bytes, then ReadBuffer
            tx[0] = 8'h0E; tx[1] = 8'h00;
            for (k = 0; k < 256; k = k + 1) tx[2 + k] = (k * 37 + m * 11 + 5) & 8'hff;
            frame(258, 0);
            for (k = 0; k < 256; k = k + 1)
                if (radio.buffer[k] !== ((k * 37 + m * 11 + 5) & 8'hff)) begin
                    check(0, "WriteBuffer data in the model");
                    k = 256;
                end
            tx[0] = 8'h1E; tx[1] = 8'h00; tx[2] = 8'h00;
            for (k = 0; k < 256; k = k + 1) tx[3 + k] = 8'h00;
            frame(259, 0);
            n = 0;
            for (k = 0; k < 256; k = k + 1) if (rxb[3 + k] !== ((k * 37 + m * 11 + 5) & 8'hff)) n = n + 1;
            check(n == 0, "ReadBuffer data");
            $display("div %0d (%0.1f MHz): WriteBuffer 258 B + ReadBuffer 259 B, %0d byte errors",
                     div, 125.0 / (2 * (div + 1)), n);

            // ---- back-to-back writes: WriteRegister sync word, then SetStandby, then ReadRegister
            tx[0] = 8'h0D; tx[1] = 8'h07; tx[2] = 8'h40; tx[3] = 8'h34; tx[4] = 8'h44;
            frame(5, 0);
            tx[0] = 8'h80; tx[1] = 8'h00;
            frame(2, 0);
            tx[0] = 8'h1D; tx[1] = 8'h07; tx[2] = 8'h40; tx[3] = 0; tx[4] = 0; tx[5] = 0;
            frame(6, 0);
            check(rxb[4] == 8'h34 && rxb[5] == 8'h44, "ReadRegister sync word");
        end

        // ---- SetSleep; a normal frame times out; a wake frame goes through
        tx[0] = 8'h84; tx[1] = 8'h04;
        frame(2, 0);
        tx[0] = 8'hC0; tx[1] = 8'h00;
        f0 = radio.frames;
        frame(2, 0);
        check(timeout_err, "frame to a sleeping chip did not time out");
        check(radio.frames == f0, "a frame reached the sleeping chip");
        frame(2, 1);
        check(!timeout_err && radio.wakes == 1 && radio.frames == f0 + 1, "wake frame");
        check(rxb[1] == 8'h22, "status after the wake-up");
        $display("SetSleep: normal frame timed out, wake frame ok");

        // ---- DIO1: SetTx, TxDone on DIO1, GetIrqStatus, ClearIrqStatus, ack
        rises = 0;
        tx[0] = 8'h83; tx[1] = 0; tx[2] = 0; tx[3] = 0;
        frame(4, 0);
        check(!irq_pending, "irq_pending before TxDone");
        wait (irq_pending);
        check(rises == 1 && dio1_s, "one dio1_rise for TxDone");
        tx[0] = 8'h12; tx[1] = 0; tx[2] = 0; tx[3] = 0;
        frame(4, 0);
        check(rxb[2] == 8'h00 && rxb[3] == 8'h01, "GetIrqStatus = TxDone");
        tx[0] = 8'h02; tx[1] = 8'h00; tx[2] = 8'h01;
        frame(3, 0);
        repeat (10) @(posedge clk);
        check(!dio1_s, "DIO1 low after ClearIrqStatus");
        @(posedge clk) irq_ack <= 1;
        @(posedge clk) irq_ack <= 0;
        @(posedge clk);
        check(!irq_pending, "irq_ack");
        $display("DIO1: TxDone raised irq_pending once, cleared by ClearIrqStatus + ack");

        // ---- short software reset pulse is stretched to RESET_MIN
        @(posedge clk) sw_nreset <= 0;
        @(posedge clk) sw_nreset <= 1;
        @(negedge nreset); t0 = $realtime;
        @(posedge nreset);
        check($realtime - t0 >= RESET_MIN * 8000.0 - 16000.0, "short reset pulse not stretched");
        $display("software reset pulse of 1 cycle -> NRESET low %0.1f us", ($realtime - t0) / 1.0e6);
        tx[0] = 8'hC0; tx[1] = 8'h00;
        frame(2, 0);
        check(!timeout_err && rxb[1] == 8'h22, "GetStatus after the second reset");

        // ---- timed-TX hook: the loaded frame goes out on start_ext
        tx[0] = 8'hC0; tx[1] = 8'h00;
        f0 = radio.frames;
        use_ext = 1; frame(2, 0); use_ext = 0;
        check(radio.frames == f0 + 1 && rxb[1] == 8'h22, "frame started by start_ext");
        $display("start_ext (timed-TX hook) sends the loaded frame");

        // ---- len 0 wake (NSS pulse only) on an awake chip: no bytes, no error
        frame(0, 1);
        check(!timeout_err, "len 0 frame");

        #1000000;
        check(radio.errors == 0, "model reported interface violations");
        $display("frames sent %0d, model saw %0d", frames, radio.frames);
        if (fails == 0) $display("PASS tb_sx1262_spi");
        else            $display("FAIL tb_sx1262_spi: %0d failures", fails);
        $finish;
    end

    initial begin
        #200_000_000_000;   // 200 ms
        $display("FAIL tb_sx1262_spi: timeout");
        $finish;
    end

endmodule
