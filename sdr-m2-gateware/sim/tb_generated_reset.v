// Exercise the generated reset paths with modeled FDPE and FDCE primitives.
`timescale 1ps/1ps
module FDPE #(parameter INIT=1)(input C, CE, PRE, D, output reg Q=INIT);
    always @(posedge C or posedge PRE)
        if (PRE) Q <= 1; else if (CE) Q <= D;
endmodule
module FDCE(input C, CE, CLR, D, output reg Q=0);
    always @(posedge C or posedge CLR)
        if (CLR) Q <= 0; else if (CE) Q <= D;
endmodule

module tb_generated_reset;
    reg osc=0, sys=0, tck=0, pci=0, run_tck=1;
    reg req=0, sr=0, pr=0;
    always #6250 osc = ~osc;
    always #4000 sys = ~sys;
    always #25000 if (run_tck) tck = ~tck;
    always #8000 pci = ~pci;
    sdr_m2 dut();
    `include "fifo_resets.vh"

    initial begin
        force dut.main_crg_ref = osc;
        force dut.sys_clk = sys;
        force dut.jtag_clk = tck;
        force dut.pcie_clk = pci;
        force dut.main_crg_rst = req;
        force dut.sys_rst = sr;
        force dut.pcie_rst = pr;
        repeat (4) @(posedge tck);
        #1;
        if ({jtag_side, jtag_sys, pcie_side, pcie_sys, dut.builder_crg_reset7} !== 0)
            $fatal(1, "startup reset stuck");
        @(negedge tck);
        run_tck = 0;
        #1000 force dut.jtag_rst=1;
        #1000 release dut.jtag_rst;
        #1;
        if ({jtag_side,jtag_sys} !== 4'hf || {pcie_side,pcie_sys} !== 0)
            $fatal(1, "JTAG reset lost or leaked");
        repeat (3) @(posedge sys);
        #1;
        if (jtag_side !== 3 || jtag_sys !== 0) $fatal(1, "stopped TCK released reset");
        run_tck = 1;
        @(posedge tck); #1;
        if (jtag_side !== 3) $fatal(1, "early TCK release");
        @(posedge tck); #1;
        if (jtag_side !== 0) $fatal(1, "late TCK release");
        pr=1; #1;
        if ({pcie_side,pcie_sys} !== 6'h3f || {jtag_side,jtag_sys} !== 0)
            $fatal(1, "PCIe reset lost or leaked");
        sr=1; #1; pr=0;
        repeat (3) @(posedge tck);
        if ({jtag_side,jtag_sys,pcie_side,pcie_sys} !== 10'h3ff)
            $fatal(1, "overlapping resets");
        sr=0;
        repeat (5) @(posedge tck);
        if ({jtag_side,jtag_sys,pcie_side,pcie_sys} !== 0)
            $fatal(1, "FIFO reset stuck");
        // Fit one complete registered request between oscillator edges.
        @(posedge osc);
        while ($time % 8000 >= 4000) @(posedge osc);
        req=1;
        @(posedge sys); #1; req=0;
        if (dut.reboot_rst !== 1) $fatal(1, "short request lost");
        @(posedge sys); #1;
        if (osc !== 0 || dut.main_crg_request !== 0 || dut.reboot_rst !== 1)
            $fatal(1, "request length");
        repeat (8) @(posedge osc);
        #1;
        if (dut.builder_crg_reset7 !== 1) $fatal(1, "MMCM reset missing");
        repeat (3) @(posedge osc);
        #1;
        if (dut.builder_crg_reset7 !== 0) $fatal(1, "MMCM reset stuck");
        $display("PASS tb_generated_reset");
        $finish;
    end
    initial #2000000 $fatal(1, "timeout");
endmodule
