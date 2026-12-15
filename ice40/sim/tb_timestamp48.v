`timescale 1ns/1ps
module tb_timestamp48;
    reg clk48 = 0, div = 0, pin = 0, arm48 = 0, ready = 0;
    always #10.4166 clk48 = !clk48;
    always @(posedge clk48) div <= !div;
    wire #4 clk = div;
    wire valid, busy48, overrun48;
    wire [16:0] stamp;
    timestamp48 dut (.*);

    integer consumed = 0;
    always @(posedge clk) if (valid && ready) consumed <= consumed + 1;

    task arm;
        begin
            @(negedge clk48); arm48 = 1;
            @(negedge clk48); arm48 = 0;
        end
    endtask
    task pulse(input integer phase_ns);
        begin
            #(phase_ns) pin = 1;
            @(negedge clk48); pin = 0;
        end
    endtask
    task consume(input [16:0] expected);
        begin
            wait(valid);
            @(negedge clk);
            if (stamp !== expected || !busy48) $fatal(1, "stamp %d expected %d", stamp, expected);
            ready = 1;
            @(negedge clk); ready = 0;
            if (valid !== 0) $fatal(1, "duplicate transfer");
            wait(!busy48);
        end
    endtask
    integer i;
    initial begin
        // An edge coincident with arm belongs to the old window.
        pin = 1; arm; pin = 0;
        repeat (12) @(negedge clk48);
        if (valid || busy48) $fatal(1, "pre-arm event");

        for (i = 0; i < 10; i = i + 1) begin
            arm;
            repeat (i) @(negedge clk48);
            pulse(i);
            consume(i);
            if (overrun48 !== 0) $fatal(1, "spurious collision");
        end

        // Accept another edge without re-arming. Keep the original epoch.
        arm; pulse(1);
        fork
            consume(0);
            begin
                repeat (40) @(negedge clk48);
                pulse(3);
            end
        join
        consume(41);
        if (overrun48 !== 0) $fatal(1, "incorrect busy release");

        // A second edge while the first is in flight and a premature
        // re-arm while deferred must leave the original payload intact.
        arm; repeat (37) @(negedge clk48); pulse(2);
        @(negedge clk48); pulse(3);
        wait(valid);
        if (overrun48 !== 1) $fatal(1, "missed collision");
        arm;
        repeat (8) begin
            @(negedge clk);
            if (!valid || stamp !== 37 || !overrun48) $fatal(1, "overwrote deferred stamp");
        end
        consume(37);
        if (!overrun48) $fatal(1, "overrun must stick until re-arm");
        arm;
        if (overrun48) $fatal(1, "re-arm did not clear overrun");
        repeat (131071) @(negedge clk48);
        pulse(0); // synchronizer latency spans wrap
        consume(17'h1ffff);
        arm;
        repeat (131075) @(negedge clk48);
        pulse(7);
        consume(3);
        if (consumed != 15) $fatal(1, "unexpected transfer count %d", consumed);
        $display("PASS tb_timestamp48");
        $finish;
    end
    initial #6000000 $fatal(1, "timestamp timeout");
endmodule
