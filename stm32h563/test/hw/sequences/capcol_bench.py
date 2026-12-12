#!/usr/bin/env python3
"""Hardware sweep: a gpio step planned near a trigger-capture step.

A `bp.capture(...)` step with a trigger starts its capture engine early and arms an edge latch; a gpio step planned
close to it shares the time slot. The sweep puts the gpio step before and after the capture, 0 to 100 us apart and
2 ms after the start, with `pre=` of 0 and 1 ms, runs each case three times and prints the gpio step's level and
lateness. The check: no gpio step is 1 us or more late.

    python3 capcol_bench.py [connection] [--wiring=FILE]

Needs exclusive use of the pod while it runs. LA13 is driven (and captured), nothing else is used; leave the DUT
powered off. Without --wiring (or $BENCHPOD_WIRING) the pod's default profile is used, with a signal ALARM on LA13.
"""
import json
import os
import sys
import warnings

from embeddedci.benchpod import BenchPod
from embeddedci.benchpod.sequences import on_pod_source

warnings.simplefilter("ignore")

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))
WIRING = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--wiring=")), os.environ.get("BENCHPOD_WIRING"))
MAX_LATE_US = 1.0

base = json.load(open(WIRING)) if WIRING else {"version": 2, "supply": "3v3", "la_mv": 3300, "signals": []}
base["signals"] = [{"name": "ALARM", "la": 13, "direction": "bidir", "active_low": False}]
bp = BenchPod(CONN, wiring=base)
SRC = '''
def f(bp):
    with prepare():
        bp.gpio("ALARM").low()
    try:
        {pre_gap}
        {first}
        {gap}
        {second}
        sleep(5 * ms)
    finally:
        bp.gpio("ALARM").low()
'''
CAP = 'bp.capture(la=["ALARM"], trigger=rising("ALARM"), pre={pre}, post=1 * ms, timeout=20 * ms)'
G = 'bp.gpio("ALARM").high()'
fails = []


def run(name, pre, order, gap_us, pre_gap_us=0):
    cap = CAP.format(pre=pre)
    first, second = (G, cap) if order == "gc" else (cap, G)
    src = SRC.format(first=first, second=second, gap=f"sleep({gap_us} * us)" if gap_us else "pass",
                     pre_gap=f"sleep({pre_gap_us} * us)" if pre_gap_us else "pass")
    lates = []
    for _ in range(3):
        r = on_pod_source(src)(bp)
        g = [s for s in r.steps if s.cmd == "gpio" and s.section == "body"]
        lates.append((g[0].level, round(g[0].late * 1e6, 2)) if g and g[0].late is not None else None)
    print(f"{name:40s}", lates, flush=True)
    for item in lates:
        if item is not None and abs(item[1]) >= MAX_LATE_US:
            fails.append(f"{name}: {item}")


try:
    for pre in ("0", "1 * ms"):
        for order in ("gc", "cg"):
            for gap in (0, 5, 20, 50, 100):
                run(f"pre={pre} {order} gap={gap}us", pre, order, gap)
        run(f"pre={pre} cg gap=0 after 2 ms", pre, "cg", 0, pre_gap_us=2000)
        run(f"pre={pre} gc gap=0 after 2 ms", pre, "gc", 0, pre_gap_us=2000)
finally:
    bp.close()
print("PASS" if not fails else "FAIL: " + "; ".join(fails))
sys.exit(1 if fails else 0)
