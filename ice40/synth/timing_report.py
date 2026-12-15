"""Report routed metrics and compare like-for-like PR samples with v75."""
import os
import re
import sys
from pathlib import Path

# macOS packed LC, macOS synthesized LUT4, Linux passes for seeds 1..4.
BASELINE = {"loop": (4629, 3309, 3), "deep": (4322, 3146, 2), "emu": (4753, 3482, 4)}


def metric(pattern, log):
    matches = re.findall(pattern, log, re.M)
    if not matches:
        raise ValueError("Missing timing data: " + pattern)
    return matches[-1]


def report(text, warn=False):
    print(("::warning::" if warn else "") + text)
    if os.getenv("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as f:
            print("- " + text, file=f)


def placement(netlist, logfile, routefile, forward, reverse):
    image = netlist.stem.split("_")[-1]
    if image not in BASELINE:
        image = "loop"
    log = logfile.read_text()
    route = float(metric(r"^route_ns ([0-9.]+) hops", routefile.read_text()))
    lag = route + 1.39
    # One fast period to the next consuming edge. Early arrival at
    # the reverse crossing also reduces the hold window for the pair.
    setup = 20.833 - lag - float(forward)
    pair_setup = 20.833 + lag - float(reverse)
    pair_hold = 20.833 - lag
    cells = int(metric(r"ICESTORM_LC:\s+(\d+)/", log))
    luts = netlist.read_text().count('"type": "SB_LUT4"')
    if not luts or not 0 < route < 100:
        raise ValueError("Invalid utilization or divider delay")
    lc, lut, _ = BASELINE[image]
    report(f"{image}: {cells} LC ({cells-lc:+d}), {luts} LUT4 ({luts-lut:+d}) vs v75 macOS")
    report(f"{image}: divider route {route:.3f} ns, estimated setup 24→48 {setup:.2f} ns, "
           f"48→24 pair setup {pair_setup:.2f} ns, pair hold window {pair_hold:.2f} ns "
           "(screen only, excludes global skew and device hold requirements)",
           min(setup, pair_setup, pair_hold) < 2)
    for clock in ("clk48", "clk"):
        path = metric(r"Critical path report for clock '" + clock + r"(?:\$[^']*)?'[^\n]*\n([\s\S]*?\bsetup\s+[^\n]*)", log)
        start = re.search(r"Source (\S+)", path)
        end = re.findall(r"Sink (\S+)", path)
        if not start or not end:
            raise ValueError("Missing critical path endpoints")
        report(f"{image} {clock} critical path: `{start[1]}` → `{end[-1]}`")


def sample(image, table):
    rows = [line.split() for line in table.read_text().splitlines() if line[:1].isdigit()]
    if sorted(int(row[0]) for row in rows) != [1, 2, 3, 4]:
        raise ValueError("Incomplete placement sample")
    passed = sum(row[1] == "ok" for row in rows)
    baseline = BASELINE[image][2]
    report(f"{image}: {passed}/4 placements pass vs v75 Linux {baseline}/4 (same seeds, advisory)",
           passed < baseline)


if __name__ == "__main__":
    if sys.argv[1] == "--sample":
        sample(sys.argv[2], Path(sys.argv[3]))
    else:
        placement(*map(Path, sys.argv[1:4]), *sys.argv[4:])
