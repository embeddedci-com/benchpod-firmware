"""Group generated FIFO resets by peer and clock without hardcoding Migen IDs."""
import re
from pathlib import Path

top = Path("sdr_m2.v").read_text()
clocks = dict(re.findall(r"assign ((?:from|to)\d+)_clk = (\w+)_clk;", top))
for peer, count in (("jtag", 2), ("pcie", 3)):
    for clock, suffix in ((peer, "side"), ("sys", "sys")):
        nets = [f"dut.{name}_rst" for name, domain in clocks.items()
                if domain == clock and re.search(rf"assign {name}_rst = .*fifo_{peer}_in_", top)]
        if len(nets) != count:
            raise ValueError(f"Unexpected {peer} FIFO nets for {clock}: {nets}")
        print(f"wire [{count-1}:0] {peer}_{suffix} = "
              + "{" + ", ".join(nets) + "};")

# Isolate the reset primitives from unrelated PCIe and JTAG black boxes.
# Use the actual generated connections, including the MMCM delay line.
if "main_crg_request <= main_crg_rst;" not in top:
    raise ValueError("expected registered reboot request")
with Path("reset_paths.v").open("w") as out:
    print("""module sdr_m2;
wire main_crg_ref, sys_clk, jtag_clk, pcie_clk, sys_rst, jtag_rst, pcie_rst, main_crg_rst;
reg main_crg_request = 0;
always @(posedge sys_clk) main_crg_request <= sys_rst ? 0 : main_crg_rst;""", file=out)
    for primitive in re.findall(r"^FD[PC]E\b.*?^\);", top, re.M | re.S):
        if re.search(r"\.PRE +\((sys_rst|jtag_rst|pcie_rst|main_crg_request)\)", primitive) or \
                "builder_crg_reset" in primitive:
            print(primitive, file=out)
    for line in top.splitlines():
        if re.match(r"assign ((from|to)\d+_(clk|rst)|reboot_clk|main_crg_(clkin_signal|reset)) =", line):
            print(line, file=out)
    print("endmodule", file=out)
