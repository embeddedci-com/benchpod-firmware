// Testbench: timebase, RX timestamps/framing and timed TX, through dual-clock FIFOs.
//
//   sdr_timebase  counter (1R1T +2 / 2R2T +1 per word), load now / at PPS, PPS latch and
//                 reference count, PPS_OUT modes
//   sdr_timebase_sys  sys time follows the counter; triggers (on time, immediate, late), captures;
//                 with RX words stopped and then DATA_CLK stopped: free-run at the rate, counter
//                 follows, triggers/captures/load at PPS still work, a load sent while DATA_CLK was
//                 off is dropped by the counter, and the counter goes on from the sys time;
//                 a PPS load armed while RX words are off, with the PPS before, at and after
//                 their return, and armed right before the PPS
//   sdr_rx_stamp + sdr_rx_framer   headers, sequence, timestamp continuity, overflow flag after
//                 a stalled DMA, timed RX start, raw mode
//   sdr_tx_deframer + sdr_tx_sched timed burst on time with a partial last frame, late burst
//                 dropped and counted, untimed burst, underflow inside a burst, bad magic skipped,
//                 PPS_OUT at TX start
`timescale 1ps / 1ps

module tb_sdr_timing;

    reg rclk = 1'b0, sclk = 1'b0;
    reg rclk_on = 1'b1;
    always #8138 rclk = rclk_on ? ~rclk : 1'b0;    // DATA_CLK 61.44 MHz (stoppable)
    always #4000 sclk = ~sclk;    // sys 125 MHz

    reg rst = 1'b1;
    integer fails = 0;
    task fail(input [8*96-1:0] msg);
        begin
            $display("FAIL: %0s (t=%0t)", msg, $time);
            fails = fails + 1;
        end
    endtask

    localparam [15:0] F = 16'd8;    // frame words (6 samples words per frame)

    // ------------------------------------------------------------ RX word source (rfic)
    reg        r2 = 1'b0;
    reg        gen_on = 1'b0;
    reg        ph = 1'b0;
    reg [63:0] wi = 64'd0;
    reg        rx_valid = 1'b0;
    reg [63:0] rx_data = 64'd0;
    always @(posedge rclk) begin
        rx_valid <= 1'b0;
        ph <= ~ph;
        if (gen_on && ph) begin
            rx_valid <= 1'b1;
            rx_data  <= wi;
            wi       <= wi + 64'd1;
        end
    end

    // ------------------------------------------------------------ timebase
    reg  [63:0]  set_value = 64'd0;
    reg          set_at_pps = 1'b0, set_tog = 1'b0;
    reg          pps_in = 1'b0, pps_fall = 1'b0;
    reg  [127:0] cmp_value = 128'd0;
    reg  [1:0]   cmp_arm = 2'b00;
    reg  [1:0]   cap_in = 2'b00;
    reg  [31:0]  inc = 32'd2111062325;   // 61.44 MS/s on 125 MHz
    reg          fol_en = 1'b0;
    reg  [2:0]   pps_mode = 3'd0;
    reg  [31:0]  pps_width = 32'd1, pps_period = 32'd0;

    wire [63:0]  count;
    wire [1:0]   spw;
    wire [15:0]  set_count;
    wire         set_pending;
    wire [63:0]  pps_ts;
    wire [31:0]  pps_cnt, pps_clks;
    wire [1:0]   cmp_fire, cmp_armed, cmp_late;
    wire [127:0] cap_ts;
    wire [31:0]  cap_cnt;
    wire         pps_out, tx_start, rx_start;
    wire [63:0]  rf_snap, fol_snap, time_now, spps_ts;
    wire         rf_words, rf_req, rf_ack, fol_req, fol_ack, alive, sset_pending;
    wire [15:0]  sset_count;
    wire         set_wait, pps_armed;
    wire [31:0]  spps_cnt;
    wire         follow = fol_en & ~alive;

    // one DATA_CLK pulse after each PPS edge in the counter
    reg [31:0] pps_cnt_d = 32'd0;
    always @(negedge rclk) pps_cnt_d <= pps_cnt;
    wire       pps_seen = pps_cnt != pps_cnt_d;

    // a load goes to both blocks, as from the CSRs
    reg set_tog_d = 1'b0;
    always @(posedge sclk) set_tog_d <= set_tog;
    wire set_load = set_tog ^ set_tog_d;

    sdr_timebase tb0 (
        .clk (rclk), .rst (rst), .r2 (r2), .rx_word (rx_valid), .count (count), .spw (spw),
        .set_value (set_value), .set_at_pps (set_at_pps), .set_tog (set_tog),
        .set_count (set_count), .set_pending (set_pending),
        .pps_in (pps_in), .pps_fall (pps_fall), .pps_ts (pps_ts), .pps_cnt (pps_cnt), .pps_clks (pps_clks),
        .rf_snap (rf_snap), .rf_words (rf_words), .rf_req (rf_req), .rf_ack (rf_ack),
        .fol_snap (fol_snap), .fol_req (fol_req), .fol_ack (fol_ack), .follow (follow),
        .set_wait (set_wait), .pps_armed (pps_armed),
        .ext_fire (2'b00),
        .pps_out_mode (pps_mode), .pps_out_width (pps_width), .pps_out_period (pps_period),
        .tx_start (tx_start), .rx_start (rx_start), .pps_out (pps_out)
    );

    sdr_timebase_sys #(.ALIVE_CYCLES (2000)) tbs (
        .clk (sclk), .rst (rst), .inc (inc), .time_now (time_now), .alive (alive),
        .rf_snap (rf_snap), .rf_words (rf_words), .rf_req (rf_req), .rf_ack (rf_ack),
        .fol_snap (fol_snap), .fol_req (fol_req), .fol_ack (fol_ack),
        .set_value (set_value), .set_at_pps (set_at_pps), .set_load (set_load),
        .set_wait (set_wait), .rf_armed (pps_armed),
        .set_pending (sset_pending), .set_count (sset_count),
        .pps_in (pps_in), .pps_fall (pps_fall), .pps_ts (spps_ts), .pps_cnt (spps_cnt),
        .cmp_value (cmp_value), .cmp_arm (cmp_arm), .cmp_fire (cmp_fire), .cmp_armed (cmp_armed),
        .cmp_late (cmp_late), .cap_in (cap_in), .cap_ts (cap_ts), .cap_cnt (cap_cnt)
    );

    function [63:0] adiff(input [63:0] a, input [63:0] b);
        adiff = (a > b) ? a - b : b - a;
    endfunction

    // ------------------------------------------------------------ RX path
    reg         rx_en = 1'b0, rx_timed = 1'b0, hdr_en = 1'b1;
    reg  [63:0] rx_start_ts = 64'd0;
    wire [63:0] st_data, st_ts;
    wire [15:0] st_flags;
    wire        st_valid, st_ready, st_running;
    wire [31:0] st_drops;

    sdr_rx_stamp stamp (
        .clk (rclk), .rst (rst), .en (rx_en), .timed (rx_timed), .start_ts (rx_start_ts),
        .r2 (tb0.r2_s), .spw (spw), .count (count), .pps_cnt (pps_cnt), .set_count (set_count),
        .rx_data (rx_data), .rx_valid (rx_valid),
        .o_data (st_data), .o_ts (st_ts), .o_flags (st_flags), .o_valid (st_valid), .o_ready (st_ready),
        .running (st_running), .start (rx_start), .drops (st_drops)
    );

    wire [143:0] rf_rdata;
    wire         rf_rvalid, rf_rready;
    async_fifo #(.W(144), .AW(4)) rx_fifo (
        .wclk (rclk), .wrst (rst), .wdata ({st_flags, st_ts, st_data}), .wvalid (st_valid), .wready (st_ready),
        .rclk (sclk), .rrst (rst), .rdata (rf_rdata), .rvalid (rf_rvalid), .rready (rf_rready)
    );

    wire [63:0] fr_data;
    wire        fr_last, fr_valid;
    reg         fr_ready = 1'b1;
    wire [31:0] fr_frames;
    sdr_rx_framer framer (
        .clk (sclk), .rst (rst), .en (rx_en), .hdr_en (hdr_en), .frame_words (F),
        .i_data (rf_rdata[63:0]), .i_ts (rf_rdata[127:64]), .i_flags (rf_rdata[143:128]),
        .i_valid (rf_rvalid), .i_ready (rf_rready),
        .o_data (fr_data), .o_last (fr_last), .o_valid (fr_valid), .o_ready (fr_ready),
        .frames (fr_frames)
    );

    // Host side of RX: everything the DMA would write.
    reg [63:0] rxb [0:4095];
    reg        rxl [0:4095];
    integer    nrx = 0;
    always @(posedge sclk)
        if (fr_valid && fr_ready) begin
            rxb[nrx] <= fr_data;
            rxl[nrx] <= fr_last;
            nrx <= nrx + 1;
        end

    // ------------------------------------------------------------ TX path
    reg  [63:0] txm [0:4095];
    integer     tx_len = 0, tx_ptr = 0;
    reg         tx_en = 1'b0;
    wire        td_iready;
    wire        td_ivalid = tx_ptr < tx_len;
    always @(posedge sclk) if (td_ivalid && td_iready) tx_ptr <= tx_ptr + 1;

    wire [63:0] td_data, td_ts;
    wire [2:0]  td_flags;
    wire        td_valid, td_ready;
    wire [15:0] hdr_errs;
    wire [31:0] td_bursts;
    reg [15:0] tx_frame_words = F;
    sdr_tx_deframer deframer (
        .clk (sclk), .rst (rst), .en (tx_en), .hdr_en (hdr_en), .frame_words (tx_frame_words),
        .i_data (txm[tx_ptr]), .i_valid (td_ivalid), .i_ready (td_iready),
        .o_data (td_data), .o_ts (td_ts), .o_flags (td_flags), .o_valid (td_valid), .o_ready (td_ready),
        .hdr_errs (hdr_errs), .bursts (td_bursts)
    );

    wire [130:0] tf_rdata;
    wire         tf_rvalid, tf_rready;
    async_fifo #(.W(131), .AW(4)) tx_fifo (
        .wclk (sclk), .wrst (rst), .wdata ({td_flags, td_ts, td_data}), .wvalid (td_valid), .wready (td_ready),
        .rclk (rclk), .rrst (rst), .rdata (tf_rdata), .rvalid (tf_rvalid), .rready (tf_rready)
    );

    wire [63:0] tx_word;
    wire        tx_wvalid;
    reg         cons_on = 1'b0, cph = 1'b0;
    wire        tx_ready = cons_on & cph;
    wire [31:0] late_cnt, uf_cnt, burst_cnt;
    wire        late;
    wire [1:0]  sched_state;
    sdr_tx_sched sched (
        .clk (rclk), .rst (rst), .en (tx_en), .count (count), .spw (spw),
        .i_data (tf_rdata[63:0]), .i_ts (tf_rdata[127:64]), .i_flags (tf_rdata[130:128]),
        .i_valid (tf_rvalid), .i_ready (tf_rready),
        .tx_data (tx_word), .tx_valid (tx_wvalid), .tx_ready (tx_ready),
        .start (tx_start), .late_cnt (late_cnt), .late (late), .uf_cnt (uf_cnt), .burst_cnt (burst_cnt),
        .state_o (sched_state)
    );

    // What the framer takes, with the count at that moment.
    reg [63:0] txo [0:2047];
    reg [63:0] txc [0:2047];
    integer    ntx = 0;
    integer    vector_fd, vector_start;
    reg [63:0] vector_in [0:2047];
    always @(posedge rclk) begin
        cph <= ~cph;
        if (tx_ready && tx_wvalid) begin
            txo[ntx] <= tx_word;
            txc[ntx] <= count;
            ntx <= ntx + 1;
        end
    end

    // ------------------------------------------------------------ helpers
    task rwait(input integer n); repeat (n) @(posedge rclk); endtask
    task swait(input integer n); repeat (n) @(posedge sclk); endtask

    task pps_pulse;
        begin
            pps_in = 1'b1; rwait(20); pps_in = 1'b0;
        end
    endtask

    task arm(input integer u);
        begin
            @(negedge sclk); cmp_arm[u] = 1'b1; @(negedge sclk); cmp_arm[u] = 1'b0;
        end
    endtask

    task load_now(input [63:0] v);
        begin
            set_value = v; set_at_pps = 1'b0; set_tog = ~set_tog; rwait(6);
        end
    endtask

    // Load v at once or at a PPS edge, then compare card time with the RX counter every sys cycle.
    task load_check(input [63:0] v, input at_pps);
        integer n;
        begin
            set_value = v; set_at_pps = at_pps; set_tog = ~set_tog;
            if (at_pps) begin rwait(20); pps_in = 1'b1; end
            rwait(12);
            for (n = 0; n < 200; n = n + 1) begin
                @(negedge sclk);
                if (time_now < v || time_now > v + 64'd600) begin
                    $display("  load %0d: time=%0d count=%0d", v, time_now, count);
                    fail("load while RX runs: sys time not at the new time"); n = 200;
                end else if (adiff(time_now, count) > 24) begin
                    $display("  load %0d: time=%0d count=%0d", v, time_now, count);
                    fail("load while RX runs: sys time off the counter"); n = 200;
                end
            end
            if (adiff(time_now, count) > 16) fail("load while RX runs: sys time does not follow");
            pps_in = 1'b0; rwait(8);
        end
    endtask

    // Arm a load of v for the next PPS, with RX words off first (idle) or running. The PPS comes
    // `gap` DATA_CLK after RX words return (or after arming). Both times must land on v, once.
    task pps_load_check(input [63:0] v, input idle, input integer gap);
        reg [15:0] sc;
        begin
            if (idle) begin gen_on = 1'b0; wait (!alive); rwait(20); end
            sc = set_count;
            set_value = v; set_at_pps = 1'b1; set_tog = ~set_tog;
            if (idle) begin rwait(20); gen_on = 1'b1; end
            rwait(gap);
            pps_in = 1'b1;
            if (gap >= 100) begin
                // armed in time: the counter loads itself, on the edge
                @(posedge pps_seen); #1;
                if (count != v) begin $display("  count=%0d v=%0d", count, v); fail("PPS load: counter not exact"); end
            end
            rwait(80); wait (alive); rwait(40);
            if (time_now < v || time_now > v + 64'd2000 || count < v || adiff(time_now, count) > 16) begin
                $display("  v=%0d time=%0d count=%0d idle=%0d gap=%0d", v, time_now, count, idle, gap);
                fail("PPS load around RX return: times disagree");
            end
            if (pps_ts != v || spps_ts != v) fail("PPS load around RX return: pps_ts");
            if (set_count != sc + 16'd1) fail("PPS load around RX return: set_count");
            if (set_pending || sset_pending) fail("PPS load around RX return: still pending");
            pps_in = 1'b0; rwait(8);
        end
    endtask

    task put_frame(input timed, input eob, input [15:0] nvalid, input [63:0] ts, input [63:0] base);
        integer k;
        begin
            txm[tx_len]   = {16'd0, nvalid, 14'd0, eob, timed, 16'h5354};
            txm[tx_len+1] = ts;
            for (k = 0; k < tx_frame_words - 2; k = k + 1) txm[tx_len+2+k] = base + k;
            tx_len = tx_len + tx_frame_words;
        end
    endtask

    // ------------------------------------------------------------ PPS_OUT pulse logger
    integer    npo = 0;
    reg [63:0] po_cnt [0:255];
    integer    po_w [0:255];
    integer    wcur = 0;
    reg        po_d = 1'b0;
    always @(posedge rclk) begin
        po_d <= pps_out;
        if (pps_out) wcur <= wcur + 1;
        if (pps_out && !po_d) begin po_cnt[npo] <= count; wcur <= 1; end
        if (!pps_out && po_d) begin po_w[npo] <= wcur; npo <= npo + 1; end
    end

    integer i, k, n0, c0, fs, nfr, firstw;
    reg [63:0] t0, t1, v;

    initial begin
        rwait(4); rst = 1'b0; rwait(4);

        // ---------------------------------------------------- counter, 1R1T and 2R2T
        gen_on = 1'b1;
        rwait(200);
        gen_on = 1'b0; rwait(4);
        if (count != 2 * wi) fail("1R1T: count != 2 * words");
        r2 = 1'b1; rwait(4);
        t0 = count; n0 = wi;
        gen_on = 1'b1; rwait(100); gen_on = 1'b0; rwait(4);
        if (count - t0 != wi - n0) fail("2R2T: count does not advance by 1 per word");
        r2 = 1'b0; rwait(4);
        gen_on = 1'b1;

        // ---------------------------------------------------- load now, load at PPS
        load_now(64'd1000);
        if (count < 64'd1000 || count > 64'd1010) fail("load now");
        if (set_count != 16'd1) fail("set_count after load");
        set_value = 64'd5000; set_at_pps = 1'b1; set_tog = ~set_tog; rwait(50);
        if (count >= 64'd5000 || !set_pending) fail("load at PPS happened early");
        pps_pulse; rwait(2);
        if (pps_ts != 64'd5000) fail("pps_ts after load at PPS");
        if (count < 64'd5000 || count > 64'd5040) fail("load at PPS: count");
        if (set_count != 16'd2) fail("set_count after load at PPS");

        // ---------------------------------------------------- PPS latch, reference count
        rwait(300); t0 = count; pps_pulse;
        if (pps_cnt != 32'd2) fail("pps_cnt");
        if (pps_ts < t0 || pps_ts > t0 + 8) fail("pps_ts vs count");
        rwait(980); pps_pulse;
        if (pps_clks < 32'd998 || pps_clks > 32'd1002) fail("pps_clks (DATA_CLK per PPS)");
        if (pps_ts - t0 < 64'd990 || pps_ts - t0 > 64'd1010) fail("samples per PPS (1 per DATA_CLK in 1R1T)");
        pps_fall = 1'b1; t0 = count; pps_pulse; rwait(5);
        if (pps_ts < t0 + 18 || pps_ts > t0 + 28) begin $display("  pps_ts-t0=%0d", pps_ts-t0); fail("falling edge select"); end
        pps_fall = 1'b0;

        // ---------------------------------------------------- sys time follows the counter
        swait(20);
        if (!alive) fail("sys block: not alive while RX words flow");
        if (adiff(time_now, count) > 16) begin $display("  time=%0d count=%0d", time_now, count); fail("sys time does not follow the counter"); end
        if (spps_cnt != pps_cnt) fail("sys PPS count");
        if (adiff(spps_ts, pps_ts) > 16) fail("sys pps_ts vs counter pps_ts");

        // ---------------------------------------------------- triggers (sys time)
        cmp_value[63:0] = time_now + 64'd300; arm(0);
        fork
            begin : w0
                @(posedge cmp_fire[0]); #1;
                if (time_now < cmp_value[63:0] || time_now > cmp_value[63:0] + 2) fail("trigger 0 fired off time");
                if (adiff(count, cmp_value[63:0]) > 16) fail("trigger 0 vs RX counter");
            end
            begin swait(800); disable w0; fail("trigger 0 did not fire"); end
        join_any
        disable fork;
        swait(4);
        cmp_value[127:64] = time_now - 64'd40; arm(1); swait(4);
        if (!cmp_late[1] || cmp_armed[1]) fail("late trigger not flagged");
        cmp_value[63:0] = time_now + 64'd1; arm(0); swait(10);
        if (cmp_late[0] || cmp_armed[0]) fail("near trigger: should have fired");

        // ---------------------------------------------------- captures (sys time)
        t0 = time_now; cap_in[0] = 1'b1; swait(5); cap_in[0] = 1'b0; swait(5);
        if (cap_cnt[15:0] != 16'd1) fail("capture count");
        if (cap_ts[63:0] < t0 || cap_ts[63:0] > t0 + 8) fail("capture timestamp");
        cap_in[1] = 1'b1; swait(5); cap_in[1] = 1'b0; swait(5);
        if (cap_cnt[31:16] != 16'd1 || cap_cnt[15:0] != 16'd1) fail("capture 1 count");

        // ---------------------------------------------------- loads while RX runs, both directions
        // A snapshot taken before the load arrives after it. Vary the phase of the load against the
        // snapshot handshake. Card time must land on the new time and keep up with the counter.
        for (i = 0; i < 64; i = i + 1) begin
            load_check(64'd1000000000 + i, 1'b0);
            load_check(64'd100 + i, 1'b0);
            #(i % 11);
        end
        load_check(64'd1000000000, 1'b1);
        load_check(64'd100, 1'b1);
        r2 = 1'b1; rwait(8);
        load_check(64'd1000000000, 1'b0);
        load_check(64'd100, 1'b0);
        r2 = 1'b0; rwait(8);

        // ---------------------------------------------------- PPS_OUT periodic (every 100 samples, 3 cycles)
        pps_period = 32'd100; pps_width = 32'd3;
        load_now(64'd20000);
        npo = 0; pps_mode = 3'd2;
        rwait(1000); pps_mode = 3'd0; rwait(10);
        if (npo < 9 || npo > 11) fail("PPS_OUT periodic: pulse count");
        for (i = 1; i < npo; i = i + 1) begin
            if (po_cnt[i] - po_cnt[i-1] != 64'd100) fail("PPS_OUT periodic: spacing");
            if (i < npo - 1 && po_w[i] != 3) fail("PPS_OUT periodic: width");   // the last may be cut by mode 0
        end
        pps_mode = 3'd1; pps_pulse; rwait(4); pps_mode = 3'd0;
        pps_mode = 3'd7; rwait(4); if (!pps_out) fail("PPS_OUT high mode"); pps_mode = 3'd0; rwait(4);

        // ---------------------------------------------------- RX frames, 1R1T
        nrx = 0; rx_en = 1'b1; pps_mode = 3'd4; npo = 0; pps_width = 32'd2;
        swait(20 * 8 * 5);
        rx_en = 1'b0; swait(50); pps_mode = 3'd0;
        nfr = nrx / F;
        if (nfr < 10) fail("RX: too few frames");
        if (npo != 1) fail("PPS_OUT at RX start");
        for (i = 0; i < nfr; i = i + 1) begin
            if (rxb[i*F][15:0] != 16'h5352) fail("RX magic");
            if (rxb[i*F][63:32] != i) fail("RX sequence");
            if (rxb[i*F][16]) fail("RX overflow flag without overflow");
            if (rxl[i*F+F-1] != 1'b1 || rxl[i*F+F-2] != 1'b0) fail("RX last");
            if (i > 0) begin
                if (rxb[i*F+1] - rxb[(i-1)*F+1] != 2 * (F - 2)) fail("RX timestamp step (1R1T)");
                if (rxb[i*F+2] - rxb[(i-1)*F+2] != (F - 2)) fail("RX samples not contiguous");
            end
            for (k = 3; k < F; k = k + 1)
                if (rxb[i*F+k] != rxb[i*F+k-1] + 1) fail("RX samples inside a frame");
        end
        if (rxb[F+1] - po_cnt[0] > 64'd2 * (F - 2) + 4) fail("RX start pulse vs first timestamp");

        // ---------------------------------------------------- RX frames, 2R2T
        r2 = 1'b1; rwait(8); nrx = 0; rx_en = 1'b1; swait(20 * 8 * 5); rx_en = 1'b0; swait(50);
        nfr = nrx / F;
        for (i = 1; i < nfr; i = i + 1)
            if (rxb[i*F+1] - rxb[(i-1)*F+1] != (F - 2)) fail("RX timestamp step (2R2T)");
        if (!rxb[0][17]) fail("RX 2R2T flag");
        r2 = 1'b0; rwait(8);

        // ---------------------------------------------------- RX overflow (DMA stalled)
        nrx = 0; rx_en = 1'b1; swait(200);
        fr_ready = 1'b0; swait(400); fr_ready = 1'b1;
        swait(400); rx_en = 1'b0; swait(50);
        if (st_drops == 0) fail("RX: no drops while stalled");
        nfr = nrx / F; k = 0;
        for (i = 1; i < nfr; i = i + 1) begin
            if (rxb[i*F][63:32] != i) fail("RX sequence after overflow");
            if (rxb[i*F][16]) begin
                k = k + 1;
                if (rxb[i*F+1] - rxb[(i-1)*F+1] == 2 * (F - 2) &&
                    rxb[(i-1)*F+2+F-3] + 1 == rxb[i*F+2])
                    fail("RX overflow flag but no gap");
            end else if (rxb[i*F+1] - rxb[(i-1)*F+1] != 2 * (F - 2))
                fail("RX gap without overflow flag");
        end
        if (k == 0) fail("RX overflow not flagged in a header");

        // ---------------------------------------------------- timed RX start
        rx_timed = 1'b1; rx_start_ts = count + 64'd401; nrx = 0; rx_en = 1'b1;
        swait(1500); rx_en = 1'b0; rx_timed = 1'b0; swait(50);
        if (rxb[1] < rx_start_ts - 1 || rxb[1] > rx_start_ts) begin $display("  ts=%0d start=%0d nrx=%0d h=%h", rxb[1], rx_start_ts, nrx, rxb[0]); fail("timed RX start timestamp"); end

        // ---------------------------------------------------- raw RX (no headers)
        hdr_en = 1'b0; nrx = 0; rx_en = 1'b1; swait(300); rx_en = 1'b0; swait(50); hdr_en = 1'b1;
        for (i = 1; i < nrx; i = i + 1) if (rxb[i] != rxb[i-1] + 1) fail("raw RX contiguous");

        // ---------------------------------------------------- timed TX burst: 2 frames, the second partial
        cons_on = 1'b1; tx_en = 1'b1; rwait(8);
        tx_len = 0; tx_ptr = 0; ntx = 0; npo = 0; pps_mode = 3'd3; pps_width = 32'd1;
        t0 = count + 64'd600;
        put_frame(1'b1, 1'b0, 16'd0, t0, 64'h100);
        put_frame(1'b0, 1'b1, 16'd3, 64'd0, 64'h200);
        rwait(800);
        if (ntx != 9) fail("timed TX: words sent");
        if (txc[0] < t0 || txc[0] > t0 + 2 * spw + 2) fail("timed TX: first word off time");
        for (i = 0; i < 6; i = i + 1) if (txo[i] != 64'h100 + i) fail("timed TX: data frame 1");
        for (i = 0; i < 3; i = i + 1) if (txo[6+i] != 64'h200 + i) fail("timed TX: data frame 2");
        for (i = 1; i < 9; i = i + 1) if (txc[i] - txc[i-1] != 2) fail("timed TX: gap inside burst");
        if (uf_cnt != 0) fail("timed TX: underflow");
        if (burst_cnt != 1 || late_cnt != 0) fail("timed TX: counters");
        if (npo != 1 || po_cnt[0] < t0 || po_cnt[0] > t0 + 4) fail("PPS_OUT at TX start");
        if (sched_state != 2'd0) fail("timed TX: not idle after end of burst");

        // ---------------------------------------------------- late burst, then an untimed one
        ntx = 0;
        put_frame(1'b1, 1'b0, 16'd0, count - 64'd50, 64'h300);
        put_frame(1'b0, 1'b1, 16'd2, 64'd0, 64'h400);
        put_frame(1'b0, 1'b1, 16'd4, 64'd0, 64'h500);
        rwait(300);
        if (late_cnt != 1 || !late) fail("late burst not counted");
        if (ntx != 4) fail("late burst: wrong words sent");
        for (i = 0; i < 4; i = i + 1) if (txo[i] != 64'h500 + i) fail("untimed burst after a late one");

        // At 3.84 MS/s a 1 ms subframe spans 3840 samples. A time load
        // across an already queued subframe must discard the whole burst.
        ntx = 0; npo = 0;
        t0 = count + 64'd3840;
        put_frame(1'b1, 1'b0, 16'd0, t0, 64'h510);
        put_frame(1'b0, 1'b1, 16'd2, 0, 64'h520);
        put_frame(1'b1, 1'b1, 16'd2, t0 + 64'd3840, 64'h530);
        rwait(100);
        if (sched_state != 1) fail("time jump: burst not waiting");
        load_now(t0 + 64'd100);
        rwait(4000);
        if (late_cnt != 2 || burst_cnt != 3 || npo != 1) fail("time jump: counters or trigger");
        if (ntx != 2 || txo[0] != 64'h530 || txo[1] != 64'h531) fail("time jump: stale TX");
        if (txc[0] < t0 + 3840 || txc[0] > t0 + 3844) fail("time jump: next subframe");

        // Production DMA geometry, 1R1T: one 3840-sample subframe
        // in 1022 + 898 payload words. Run at the bench's accelerated rate.
        ntx = 0; tx_frame_words = 1024;
        t0 = count + 64'd300;
        vector_start = tx_len;
        if ($test$plusargs("nbiot")) begin
            // Optional external DMA input from nbiot.sim.sdr_m2.
            $readmemh("build/nbiot.hex", vector_in);
            for (i = 0; i < 2048; i = i + 1) txm[vector_start+i] = vector_in[i];
            txm[vector_start+1] = vector_in[1] + count;
            tx_len = tx_len + 2048;
        end else begin
            put_frame(1'b1, 1'b0, 16'd0, t0, 64'h1000);
            put_frame(1'b0, 1'b1, 16'd898, 0, 64'h1000 + 1022);
        end
        rwait(4300);
        if (ntx != 1920 || uf_cnt != 0 || sched_state != 0) fail("NB-IoT: length or underflow");
        if (txc[0] < t0 || txc[0] > t0 + 4) fail("NB-IoT: launch time");
        for (i = 0; i < 1920; i = i + 1)
            if (txo[i] !== txm[vector_start+i+(i < 1022 ? 2 : 4)] || txc[i] !== txc[0] + 2*i)
                fail("NB-IoT: data or timestamp discontinuity");
        if ($test$plusargs("nbiot")) begin
            vector_fd = $fopen("build/nbiot-out.hex", "w");
            if (!vector_fd) fail("NB-IoT: cannot open output");
            for (i = 0; i < ntx; i = i + 1) $fdisplay(vector_fd, "%016h", txo[i]);
            $fclose(vector_fd);
        end
        tx_frame_words = F;

        // ---------------------------------------------------- bad magic, underflow inside a burst
        ntx = 0;
        txm[tx_len] = 64'hdead; for (i = 1; i < F; i = i + 1) txm[tx_len+i] = 64'hbad; tx_len = tx_len + F;
        put_frame(1'b0, 1'b0, 16'd0, 64'd0, 64'h600);   // burst without end: continuous
        rwait(100);
        if (hdr_errs != 16'd1) fail("bad magic not counted");
        if (ntx != 6 || txo[0] != 64'h600) fail("frame after bad magic");
        if (uf_cnt == 0) fail("underflow inside a burst not counted");
        k = uf_cnt;
        put_frame(1'b0, 1'b1, 16'd1, 64'd0, 64'h700);
        rwait(100);
        if (txo[6] != 64'h700 || sched_state != 2'd0) fail("end of a continuous burst");
        rwait(100);
        k = uf_cnt; rwait(100);
        if (uf_cnt != k) fail("underflow counted while idle");

        // ---------------------------------------------------- raw TX (no headers)
        tx_en = 1'b0; rwait(8); hdr_en = 1'b0; tx_en = 1'b1; rwait(8);
        ntx = 0; tx_len = 0; tx_ptr = 0;
        for (i = 0; i < 10; i = i + 1) txm[i] = 64'h800 + i;
        tx_len = 10; rwait(100);
        if (ntx != 10 || txo[9] != 64'h809) fail("raw TX");
        tx_en = 1'b0; hdr_en = 1'b1;

        // ---------------------------------------------------- fallback: RX words stop
        fol_en = 1'b1; gen_on = 1'b1; rwait(400);
        if (!alive || adiff(time_now, count) > 16) begin $display("  alive=%0d time=%0d count=%0d", alive, time_now, count); fail("fallback: sys time before the stop"); end
        gen_on = 1'b0; swait(2100);
        if (alive) fail("fallback: still alive without RX words");
        t0 = time_now; swait(1250); t1 = time_now;
        if (t1 - t0 < 64'd611 || t1 - t0 > 64'd617) begin $display("  free-run=%0d", t1-t0); fail("fallback: free-run rate (614 samples in 10 us)"); end
        if (adiff(time_now, count) > 16) fail("fallback: counter does not follow sys time");

        // ---------------------------------------------------- fallback: DATA_CLK stops
        rclk_on = 1'b0; swait(1250);
        if (time_now - t1 < 64'd611) fail("fallback: sys time stopped with DATA_CLK");
        cmp_value[63:0] = time_now + 64'd500; arm(0);
        fork
            begin : w1
                @(posedge cmp_fire[0]); #1;
                if (time_now < cmp_value[63:0] || time_now > cmp_value[63:0] + 2) fail("fallback: trigger off time");
            end
            begin swait(2000); disable w1; fail("fallback: trigger did not fire"); end
        join_any
        disable fork;
        t0 = time_now; cap_in[0] = 1'b1; swait(5); cap_in[0] = 1'b0; swait(5);
        if (cap_cnt[15:0] != 16'd2 || cap_ts[63:0] < t0 || cap_ts[63:0] > t0 + 8) fail("fallback: capture");
        // a load at the next PPS while DATA_CLK is off
        k = set_count;
        set_value = 64'd2000000; set_at_pps = 1'b1; set_tog = ~set_tog; swait(20);
        if (!sset_pending) fail("fallback: sys load not pending");
        pps_in = 1'b1; swait(40); pps_in = 1'b0; swait(10);
        if (spps_ts != 64'd2000000 || time_now < 64'd2000000 || time_now > 64'd2000040) fail("fallback: load at PPS");
        t0 = time_now;

        // ---------------------------------------------------- DATA_CLK and RX words come back
        rclk_on = 1'b1; rwait(50);
        if (adiff(count, time_now) > 16) begin $display("  count=%0d time=%0d", count, time_now); fail("restart: counter did not take the sys time"); end
        // counted once (the time jumped), with the load's PPS timestamp
        if (set_count != k + 1 || pps_ts != 64'd2000000) fail("restart: sys load not reported by the counter");
        gen_on = 1'b1; rwait(100);
        if (!alive) fail("restart: not alive");
        t1 = count; rwait(1000);
        if (count - t1 < 64'd990 || count - t1 > 64'd1010) fail("restart: counter rate");
        if (adiff(time_now, count) > 16) fail("restart: sys time does not follow");
        pps_pulse; rwait(10);
        if (set_count != k + 1 || count < 64'd2000000) fail("restart: stale load applied at PPS");

        // ---------------------------------------------------- PPS loads around the return of RX words
        for (i = 0; i < 24; i = i + 1) begin
            pps_load_check((i % 2) ? 64'd3000 + i : 64'd3000000000 + i, 1'b1, 400);      // RX back long before
            pps_load_check((i % 2) ? 64'd3000 + i : 64'd3000000000 + i, 1'b1, 2 * i);      // around the PPS
            pps_load_check((i % 2) ? 64'd3000 + i : 64'd3000000000 + i, 1'b0, i % 12);   // armed right before
            #(i * 622);
        end
        // a load back while RX words are off restarts the PPS_OUT period
        gen_on = 1'b0; wait (!alive); rwait(20);
        load_now(64'd500); rwait(40);
        pps_period = 32'd100; pps_width = 32'd3; npo = 0; pps_mode = 3'd2;
        rwait(1000); pps_mode = 3'd0; rwait(10);
        if (npo < 9 || npo > 12) begin $display("  npo=%0d", npo); fail("PPS_OUT periodic after a load while RX is off"); end

        if (fails == 0) $display("PASS tb_sdr_timing");
        else            $display("FAIL tb_sdr_timing: %0d failures", fails);
        $finish;
    end

    initial begin
        #2000000000;
        $display("FAIL tb_sdr_timing: timeout");
        $finish;
    end

endmodule
