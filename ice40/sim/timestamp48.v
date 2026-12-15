// Simulation prototype only. arm48 and busy48 belong to clk48. Re-arm
// only when idle. The counter covers the same interval as 16 bits at 24 MHz.
// A shared power-up initializes both sides of the toggle handshakes.
module timestamp48 (
    input wire clk48, clk, pin, arm48, ready,
    output reg busy48 = 0, overrun48 = 0, valid = 0,
    output reg [16:0] stamp = 0
);
    reg meta = 0, sync = 0, prev = 0;
    reg [1:0] settling = 0;
    reg armed = 0;
    reg [16:0] ticks = 0, held = 0;
    wire rising = sync && !prev;
    wire launch = armed && !settling && rising && !busy48 && !arm48;
    wire arrived, ack;
    wire [16:0] payload;

    always @(posedge clk48) begin
        meta <= pin;
        sync <= meta;
        prev <= sync;
        ticks <= ticks + 1'b1;
        settling <= settling >> 1;
        if (ack) busy48 <= 0;
        if (arm48 && !busy48) begin
            armed <= 1;
            settling <= 2'b11;
            overrun48 <= 0;
            ticks <= 0;
        end else if (launch) begin
            // First sample after arm has index zero. Ignore pre-arm
            // samples still in the synchronizer (settling masks two cycles).
            held <= ticks - 17'd2;
            busy48 <= 1;
        end else if (busy48 && (arm48 || rising)) begin
            overrun48 <= 1;
        end
    end

    cdc_pulse_payload #(.W(17)) forward (
        .src_clk(clk48), .src_pulse(launch), .src_data(held),
        .dst_clk(clk), .dst_pulse(arrived), .dst_data(payload)
    );
    always @(posedge clk) begin
        if (arrived) begin
            stamp <= payload;
            valid <= 1;
        end else if (ready) valid <= 0;
    end
    cdc_pulse_payload reverse (
        .src_clk(clk), .src_pulse(valid && ready), .src_data(1'b0),
        .dst_clk(clk48), .dst_pulse(ack), .dst_data()
    );
endmodule
