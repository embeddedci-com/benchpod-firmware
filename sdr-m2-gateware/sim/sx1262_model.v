// Behavioural model of the SX1262 host interface (SPI, BUSY, NRESET, DIO1) for tb_sx1262_spi.
//
// Numbers from Semtech DS_SX1261-2 Rev 2.2 (Dec 2024):
//   8.2 Table 8-1: SPI mode 0; t1 NSS fall -> SCK >= 32 ns, t2 period >= 62.5 ns, t3 SCK high
//   >= 31.25 ns, t4/t5 MOSI hold/setup >= 5 ns, t6/t7 MISO valid <= 15 ns after NSS fall / SCK fall,
//   t8 SCK -> NSS rise >= 31.25 ns, t9 NSS high >= 125 ns. MISO high-Z while NSS is high.
//   8.3.1: BUSY rises within TSW = 600 ns after the NSS rise that ends a write command; read
//   commands (Get*, ReadBuffer, ReadRegister) leave it low. A command must not start while BUSY
//   is high.
//   8.1: NRESET low "typically 100 us"; BUSY is high in reset and until the chip has started.
//   8.2.2, 13.1.1: in SLEEP BUSY is high; a NSS falling edge wakes the chip and BUSY falls when it
//   can take a command; SCK must not toggle before that.
//   13.3.4: DIO1 is high while an IRQ bit is set, until ClearIrqStatus.
// Every violation prints "FAIL sx1262_model: ..." and counts in `errors`.
//
// The model takes the worst case where it can: BUSY rises at the full 600 ns, MISO is X from the SCK
// falling edge until t7 = 15 ns later (a sample in that window shows up as a data error).
// Boot / wake / busy times are shortened (parameters) so the bench runs quickly.
`timescale 1ps / 1ps

module sx1262_model #(
    parameter real T_BOOT_PS  = 100.0e6,   // BUSY high after NRESET rises (real chip: ms)
    parameter real T_WAKE_PS  = 30.0e6,    // NSS fall in SLEEP -> BUSY low (real: 340 us warm)
    parameter real T_BUSY_PS  = 3.0e6,     // BUSY high after a write command
    parameter real T_TXDONE_PS = 40.0e6,   // SetTx -> TxDone IRQ on DIO1
    parameter real T_RESET_MIN_PS = 100.0e6
) (
    input  wire nss,
    input  wire sck,
    input  wire mosi,
    output wire miso,
    input  wire nreset,
    output reg  busy,
    output wire dio1
);
    localparam real TSW = 600.0e3, T1 = 32.0e3, T2 = 62.5e3, T3 = 31.25e3, T45 = 5.0e3,
                    T7 = 15.0e3, T8 = 31.25e3, T9 = 125.0e3;

    integer errors = 0;
    integer frames = 0;      // NSS-low frames seen while running
    integer wakes  = 0;
    task fail(input [8*64-1:0] msg);
        begin
            $display("FAIL sx1262_model: %0s at %0t ps", msg, $time);
            errors = errors + 1;
        end
    endtask

    // ---------------------------------------------------------------- state
    reg [7:0]  buffer [0:255];
    reg [7:0]  regs   [0:16'hffff];
    reg [15:0] irq = 16'h0000;
    reg        sleep = 1'b0, waking = 1'b0, in_reset = 1'b1;
    reg [7:0]  rx [0:1023];
    integer    nrx, nbit;
    reg [7:0]  sh_in, out_byte;
    reg        miso_r = 1'b0;
    reg        miso_en = 1'b0;
    assign miso = miso_en ? miso_r : 1'bz;
    assign dio1 = (irq != 16'h0000);
    wire [7:0] status = {1'b0, (sleep ? 3'd0 : 3'd2), 3'd1, 1'b0};

    integer i;
    initial begin
        busy = 1'b1;
        for (i = 0; i < 256; i = i + 1) buffer[i] = 8'h00;
    end

    // ---------------------------------------------------------------- reset and boot
    realtime t_nreset_fall = 0;
    integer boot_id = 0;
    always @(negedge nreset) begin
        t_nreset_fall = $realtime;
        in_reset = 1'b1; sleep = 1'b0; waking = 1'b0; irq = 16'h0000; busy = 1'b1;
        boot_id = boot_id + 1;
    end
    always @(posedge nreset) begin : boot
        integer my;
        if ($realtime - t_nreset_fall < T_RESET_MIN_PS && $realtime > 0)
            fail("NRESET low pulse shorter than 100 us");
        in_reset = 1'b0;
        boot_id = boot_id + 1; my = boot_id;
        #(T_BOOT_PS);
        if (my == boot_id && !in_reset) busy = 1'b0;
    end

    // ---------------------------------------------------------------- SPI timing checks
    realtime t_nss_fall = 0, t_nss_rise = -1.0e9, t_sck_rise = -1.0e9, t_sck_fall = -1.0e9,
             t_mosi = -1.0e9;
    reg first_edge;

    always @(mosi) begin
        if (!nss && $realtime - t_sck_rise < T45) fail("MOSI hold (t4) < 5 ns");
        t_mosi = $realtime;
    end

    always @(negedge nss) begin
        if ($realtime - t_nss_rise < T9) fail("NSS high time (t9) < 125 ns");
        t_nss_fall = $realtime;
        first_edge = 1'b1;
        nrx = 0; nbit = 0; sh_in = 8'h00;
        if (in_reset) fail("NSS low while NRESET is low");
        else if (sleep) begin : wake
            sleep = 1'b0; waking = 1'b1; wakes = wakes + 1;
            #(T_WAKE_PS);
            waking = 1'b0; busy = 1'b0;
        end else if (busy) fail("NSS fell while BUSY was high");
    end

    always @(negedge nss) if (!in_reset) begin
        // first MISO byte (t6)
        out_byte = status;
        miso_en = 1'b1; miso_r = 1'bx;
        #(T7) miso_r = out_byte[7];
    end

    always @(posedge sck) if (!nss) begin
        if (in_reset)           fail("SCK while NRESET is low");
        if (sleep || waking)    fail("SCK before BUSY fell after the wake-up (t10)");
        if (first_edge && $realtime - t_nss_fall < T1) fail("NSS fall to first SCK (t1) < 32 ns");
        if (!first_edge && $realtime - t_sck_rise < T2) fail("SCK period (t2) < 62.5 ns");
        if ($realtime - t_mosi < T45) fail("MOSI setup (t5) < 5 ns");
        first_edge = 1'b0;
        t_sck_rise = $realtime;
        sh_in = {sh_in[6:0], mosi};
        nbit = nbit + 1;
        if (nbit % 8 == 0) begin
            rx[nrx] = sh_in;
            nrx = nrx + 1;
        end
    end

    always @(negedge sck) if (!nss) begin
        if ($realtime - t_sck_rise < T3) fail("SCK high time (t3) < 31.25 ns");
        t_sck_fall = $realtime;
        if (nbit % 8 == 0) out_byte = resp(nrx);
        else               out_byte = {out_byte[6:0], 1'b0};
        miso_r = 1'bx;
        #(T7) miso_r = out_byte[7];
    end

    // ---------------------------------------------------------------- read responses
    function [7:0] resp(input integer k);   // byte k of the reply, from rx[0 .. k-1]
        reg [15:0] a;
        begin
            resp = status;
            case (rx[0])
            8'h1E: if (k >= 3) resp = buffer[(rx[1] + k - 3) & 255];                 // ReadBuffer
            8'h1D: if (k >= 4) begin a = {rx[1], rx[2]} + k - 4; resp = regs[a]; end // ReadRegister
            8'h12: if (k == 2) resp = irq[15:8]; else if (k == 3) resp = irq[7:0];  // GetIrqStatus
            default: ;
            endcase
        end
    endfunction

    function is_read(input [7:0] op);
        is_read = (op == 8'hC0 || op == 8'h12 || op == 8'h13 || op == 8'h14 || op == 8'h15 ||
                   op == 8'h17 || op == 8'h1E || op == 8'h1D || op == 8'h11);
    endfunction

    // ---------------------------------------------------------------- command execution
    integer busy_id = 0;
    reg   busy_sleep = 1'b0;
    event busy_ev, tx_ev;
    // One write command at a time: the next one may only start once BUSY is low again, which is
    // after this process is done (a host that starts early is caught by the NSS/BUSY check).
    always @(busy_ev) begin : busy_cycle
        integer my;
        my = busy_id;
        #(TSW);                            // worst case: BUSY rises at the full 600 ns
        if (!in_reset) busy = 1'b1;
        if (busy_sleep) sleep = 1'b1;      // SetSleep: BUSY stays high until the wake-up
        else begin
            #(T_BUSY_PS);
            if (my == busy_id && !in_reset && !sleep) busy = 1'b0;
        end
    end
    always @(tx_ev) begin
        #(T_TXDONE_PS);
        if (!in_reset) irq = irq | 16'h0001;
    end
    always @(posedge nss) if (!in_reset) begin : exec
        integer j;
        reg [15:0] a;
        miso_en = 1'b0;
        if ($realtime - t_sck_fall < T8 && nbit > 0) fail("last SCK to NSS rise (t8) < 31.25 ns");
        t_nss_rise = $realtime;
        if (nbit % 8 != 0) fail("frame is not a whole number of bytes");
        if (nrx > 0) begin
            frames = frames + 1;
            case (rx[0])
            8'h0E: for (j = 2; j < nrx; j = j + 1) buffer[(rx[1] + j - 2) & 255] = rx[j];     // WriteBuffer
            8'h0D: for (j = 3; j < nrx; j = j + 1) begin a = {rx[1], rx[2]} + j - 3; regs[a] = rx[j]; end
            8'h02: irq = irq & ~{rx[1], rx[2]};                                                // ClearIrqStatus
            8'h83: -> tx_ev;                                                                   // SetTx
            default: ;
            endcase
            if (!is_read(rx[0])) begin
                busy_id = busy_id + 1;
                busy_sleep = (rx[0] == 8'h84);
                -> busy_ev;
            end
        end
    end

endmodule
