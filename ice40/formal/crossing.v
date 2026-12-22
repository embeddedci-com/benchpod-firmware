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

    // Reverse path (loop telemetry). The source publishes at most once
    // in eight fast clocks. Its toggle can meet either destination phase.
    (* anyseq *) reg publish;
    (* anyseq *) reg [7:0] telemetry;
    wire received;
    wire [7:0] copy;
    cdc_pulse_payload #(.W(8)) back(dst,publish,telemetry,src,received,copy);
    reg [14:0] updates = 0;
    reg [7:0] last;
    always @($global_clock) begin
        updates <= {updates[13:0], !phase[0] && publish};
        if (!phase[0] && publish) begin
            assume(!(|updates));
            last <= telemetry;
        end
        if (|updates[10:0]) assume(telemetry == last);
        if (phase == 1) begin
            assert(received == (updates[12] || updates[14]));
            if (received) assert(copy == last);
        end
    end
endmodule
