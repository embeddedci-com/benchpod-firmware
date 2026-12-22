// Combinational truth tables used by lc_counter. Memory and ADC data
// stay arbitrary: these proofs concern port ownership and timing.
module SB_LUT4 #(parameter [15:0] LUT_INIT=0)(input I0,I1,I2,I3,output O);
    assign O = LUT_INIT[{I3,I2,I1,I0}];
endmodule
module SB_CARRY(input I0,I1,CI,output CO);
    assign CO = (I0 & I1) | (CI & (I0 | I1));
endmodule
module SB_IO #(parameter PIN_TYPE=0, PULLUP=0)
    (input PACKAGE_PIN, INPUT_CLK, OUTPUT_CLK, OUTPUT_ENABLE, D_OUT_0,
     output D_IN_0, D_IN_1);
    assign D_IN_0 = $anyseq;
    assign D_IN_1 = $anyseq;
endmodule
module SB_SPRAM256KA(input [13:0] ADDRESS,input [15:0] DATAIN,
    input [3:0] MASKWREN,input WREN,CHIPSELECT,CLOCK,STANDBY,SLEEP,POWEROFF,
    output [15:0] DATAOUT); assign DATAOUT = $anyseq;
endmodule
