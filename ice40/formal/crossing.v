// Free phase, ideal 1:2 clocks. Data is stable until the transfer latch.
// This is a digital ordering property, not a metastability model.
module crossing;
    reg [1:0] phase;
    always @($global_clock) phase <= phase + 1;
    wire src = phase[1], dst = phase[0];
    (* anyseq *) reg pulse;
    (* anyseq *) reg [7:0] data;
    wire out;
    wire [7:0] payload;
    cdc_pulse_payload #(.W(8)) dut(src,pulse,data,dst,out,payload);
    reg [6:0] history = 0;
    reg [7:0] saved;
    always @($global_clock) begin
        history <= {history[5:0], phase == 1 && pulse};
        if (phase == 1 && pulse) saved <= data;
        if (|history[5:0]) assume(data == saved);
        // Source rose on 1->2. Destination samples on 2->3,
        // then 0->1, then 2->3, and the consumer sees it on 0->1.
        if (phase == 0) begin
            assert(out == history[6]);
            if (out) assert(payload == saved);
        end
    end
endmodule
