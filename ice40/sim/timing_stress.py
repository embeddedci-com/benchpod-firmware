"""Inject transport delays in temporary Icarus models only. Run via make timingstress."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


def replace(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Expected one occurrence of {old!r}. Check the model.")
    return text.replace(old, new)


def run(root, target, expect=None):
    # Each invocation uses an independent vvp filename, even with make -j.
    env = os.environ.copy()
    for key in ("MAKEFLAGS", "MFLAGS", "MAKEOVERRIDES"):
        env.pop(key, None)
    p = subprocess.run(["make", target, "PROJECT=" + root.name], cwd=root, env=env,
                       text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)
    if expect:
        if not p.returncode or expect not in p.stdout or "the bench reported FAIL" not in p.stdout:
            raise RuntimeError(f"Expected {expect!r}\n{p.stdout[:900]}\n{p.stdout[-400:]}")
    elif p.returncode or "PASS" not in p.stdout:
        raise RuntimeError(p.stdout[-1000:])
    return p.stdout


def lagged(src, lag):
    if "wire clk = clkdiv;" in src:
        return replace(src, "wire clk = clkdiv;", f"wire #({lag}) clk = clkdiv;")
    return replace(src, "clk <= ~clk;", f"clk <= #({lag}) ~clk;")


def delayed(src, signal, delay):
    # Delay every NBA launching this registered net, including reset and defaults.
    code, n = re.subn(rf"\b{signal}\s*<=", f"{signal} <= #({delay})", src)
    if not n:
        raise ValueError(f"No launch for {signal}")
    return "`timescale 1ns/1ps\n" + code


def sweep(root):
    for name, target, module, paths in [
        ("psram_dual_writer", "dualwrtest", "psram_dual_writer", ("cell_n0", "cell_clk", "cell_tgl")),
        ("dac_psram_replay", "dacpsramreplaytest", "dac_psram_reader", ("cell_n0", "cell_clk", "cell_tgl")),
        ("psram_arbiter", "arbtest", "psram_bus_arbiter", ()),
        ("la_change", "lachangetest", "la48_sampler", ("pa", "pb")),
    ]:
        tb = root / "sim" / f"tb_{name}.v"
        rtl = root / "src" / f"{module}.v"
        orig, model = rtl.read_text(), tb.read_text()
        # Some functional benches use rounded periods. Use nominal 48/24 MHz here.
        src = model.replace("always #10 clk48", "always #10.4166 clk48")
        for lag in (0, 2, 4, 5.8, 8, 12, 16, 19):
            tb.write_text(lagged(src, lag))
            run(root, target)
        print(name, "passed 8 clock lags", flush=True)
        for path in paths:
            # Writer/reader have 20.83 ns minus divider lag. The reverse
            # LA transfer has 20.83 ns PLUS lag before pair consumption.
            for lag in (4, 5.8):
                tb.write_text(lagged(src, lag))
                rtl.write_text(delayed(orig, path, 15))
                run(root, target)
            if name == "la_change":
                lag, delay = 4, 26
                expect = "decoded ticks match the pins at no fixed latency"
            else:
                lag, delay = 6, 15
                # A late toggle alone can shift a whole stable cell intact.
                # Late data or SCLK gating must corrupt the transaction.
                if path == "cell_tgl":
                    continue
                if name == "dac_psram_replay":
                    expect = "FAIL arm: frame[0]="
                else:
                    expect = "FAIL: cmd=08 want 38" if path == "cell_n0" else "FAIL: ADC["
            tb.write_text(lagged(src, lag))
            rtl.write_text(delayed(orig, path, delay))
            run(root, target, expect)
            print(name, path, "detected excessive skew")
        tb.write_text(model)
        rtl.write_text(orig)

    adc = root / "src/adc_mcp33131.v"
    orig = adc.read_text()
    previous = 0
    for cycles in (24, 22, 20, 18, 15):
        adc.write_text(replace(orig, "FAST_CONV_CYCLES = 8'd18", f"FAST_CONV_CYCLES = 8'd{cycles}"))
        out = run(root, "adctimingtest", "shipping 3.3V config FAILED" if cycles == 15 else None)
        row = next(s for s in out.splitlines() if "(ship)" in s)
        rate = int(re.search(r"(\d+) kSPS", row).group(1))
        if cycles != 15 and rate <= previous:
            raise RuntimeError(f"ADC throughput failed to increase: {row}")
        previous = rate
        print(cycles, row)

    # Test the production selection logic at all fast periods and the default. The
    # top-level alignment sweep is a separate dependency of make test.
    adc.write_text(orig)
    tb = root / "sim/tb_adc_timing.v"
    model = tb.read_text()
    for divider in range(54, 61):
        expected_rate = round(24000 / divider)
        tb.write_text(replace(model, "DIVIDER      = 16'd2", f"DIVIDER      = 16'd{divider}"))
        out = run(root, "adctimingtest")
        row = next(s for s in out.splitlines() if "(ship)" in s)
        if f"{expected_rate} kSPS" not in row:
            raise RuntimeError(f"Wrong ADC period at divider {divider}: {row}")
        print(divider, row)

    # Sweep conversion completion independently of data-valid and cable
    # delay. At divider 54 CNVST is high for 19 clocks (~792 ns).
    for conv in (600, 710, 760, 820):
        fast = replace(model, "DIVIDER      = 16'd2", "DIVIDER      = 16'd54")
        tb.write_text(replace(fast, ".TDO_NS(TDO_NS)", f".TDO_NS(TDO_NS), .TCONV_NS({conv}.0)"))
        run(root, "adctimingtest", "shipping 3.3V config FAILED" if conv == 820 else None)
        print("conversion ns", conv, "rejected" if conv == 820 else "passed")


if __name__ == "__main__":
    source = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="ice40_stress_") as tmp:
        root = Path(tmp)
        for sub in ("sim", "src"):
            shutil.copytree(source/sub, root/sub)
        # Failing controls skip Make's cleanup recipe. Contain their output too.
        makefile = (source / "Makefile").read_text()
        (root / "Makefile").write_text(makefile.replace("/tmp/$(PROJECT)", "./$(PROJECT)"))
        sweep(root)
