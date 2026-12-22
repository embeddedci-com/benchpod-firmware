"""Run independent unbounded safety proofs on the production RTL."""
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
modules = ["la_bank", "dac_loop", "strobe_apply", "adc_mcp33131", "psram_bus_arbiter", "emu_fifo", "spram_ring16", "spram_ring48", "crossing"]
for name in modules:
    with tempfile.TemporaryDirectory(prefix="ice40-proof-") as tmp:
        work = Path(tmp)
        crossing = name == "crossing"
        if crossing:
            rtl = (root / "src/cdc_pulse_payload.v").read_text() + (root / "formal/crossing.v").read_text()
        else:
            # Keep proof-only signals and includes out of the synthesis inputs.
            rtl = (root / f"src/{name}.v").read_text()
            if rtl.count("endmodule") != 1:
                raise ValueError(name)
            rtl = rtl.replace("endmodule", (root / f"formal/{name}.vh").read_text() + "\nendmodule")
        (work / "dut.v").write_text(rtl)
        options = "multiclock on" if crossing else ""
        (work / "proof.sby").write_text(f"""[options]
mode prove
depth 6
{options}

[engines]
{"smtbmc z3" if name in ("emu_fifo", "spram_ring16", "spram_ring48") else "abc pdr"}

[script]
read -formal cells.v lc_counter.v dut.v
{"chparam -set N 14 la_bank" if name == "la_bank" else ""}
prep -top {name}

[files]
{root}/formal/cells.v
{root}/src/lc_counter.v
dut.v
""")
        print("Proving", name, flush=True)
        subprocess.run(["sby", "-f", "proof.sby"], cwd=work, check=True)
