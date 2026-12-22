"""Hardware bench of wait_for / start_on (waits on edges, UART bytes and conditions); needs gateware 70 or later.

Needs exclusive use of the pod while it runs, and an SDK with SequenceWire (embeddedci 4.1 or later):
    python3 wait_bench.py [connection] [--no-dut] [--unwired] [--wiring=FILE]

--unwired requires --no-dut and a disconnected LA6. Briefly drive it low before releasing
it to input, since a floating pin can retain a previous high and mask the pull-up edge.

--wiring=FILE (or $BENCHPOD_WIRING) is the wiring profile of the DUT, the process node of the examples repository
(examples/process-node-stm32/wiring/process-node-stm32.json); item D needs it, --no-dut skips that item.

It talks to the pod's `sequence` verb directly (SequenceWire: the pod compiles the source).

  A  DUT-free (the DUT powered off): LA6 (STROBE; LA6 has a pull-up only) reads low with the pull off and
     goes high when the sequence turns the pull-up on; the sequence waits for it and drives LA13 (MISO) 60 us, 160 us and 1000 us after the edge. A capture of
     LA6 + LA13 measures the edge-to-step offsets from outside, and the wait's measured_us against t0.
  B  timeout: LA6 held high by its pull-up, so no rising edge comes; wait_timeout fault, the steps after it do not run, finally runs.
  C  refusal: wait on LA13 while the pod drives it (BP0113 reason pin); start_on with a capture (reason capture).
  D  with the DUT (skip with --no-dut): the node's `strobe ain` toggles PA8; wait_for on its rising edge
     with a capture (a real external edge), then start_on on it (t0 = the edge; fpga_ts offsets).
     Leaves the strobe off.
"""
import json
import os
import re
import sys
import time

from embeddedci.benchpod import BenchPod
from embeddedci.benchpod.capture import read_run_capture
from embeddedci.benchpod.errors import FirmwareError
from embeddedci.benchpod.sequences.wire import SequenceWire

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))
NO_DUT = "--no-dut" in sys.argv
W = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--wiring=")), os.environ.get("BENCHPOD_WIRING"))
TOL_HARD_US = 0.3    # the hard bound (0.084 us) + the edge's sync, with room; plus one sample at the capture's rate

fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def run(sw, src, **opts):
    sw.compile(src)
    return sw.run({}, timeout_s=20, options=opts)


def steps(res):
    return {s["i"]: s for s in res.get("steps", [])}


def first_edge(times, after):
    return next((t for t in times if t > after), None)


def capture(bp, res):
    c = res.get("capture") or {}
    cc = read_run_capture(bp._transport, bp.capabilities, adc_samples=0, la_samples=int(c.get("la_samples") or 0),
                          la_rate_hz=c.get("la_rate_hz"))
    la = cc.la
    t0 = float(c.get("la_t0_sample") or 0) / float(c["la_rate_hz"])
    print(f"    capture: {c.get('la_rate_hz')} S/s, {c.get('la_samples')} samples, error {c.get('error')}")
    return la, t0, 1e6 / float(c["la_rate_hz"])


if "--unwired" in sys.argv and not NO_DUT:
    sys.exit("--unwired requires --no-dut and a disconnected LA6")

LA6_SETUP = """
def f(bp):
    with setup():
"""
if "--unwired" in sys.argv:
    LA6_SETUP += "        bp.gpio(6).low()\n"
LA6_SETUP += """
        bp.gpio(6).input()
        bp.pull(6, "off")
"""

SRC_A = LA6_SETUP + """
        bp.gpio(13).low()
    try:
        sleep(5 * ms)
        bp.pull(6, "up")
        bp.wait_for(rising(6), timeout=20 * ms)
        bp.gpio(13).high()
        sleep(100 * us)
        bp.gpio(13).low()
        at(1 * ms)
        bp.gpio(13).high()
        sleep(50 * us)
        bp.gpio(13).low()
    finally:
        bp.pull(6, "off")
        bp.gpio(13).input()
"""

SRC_B = '''
def f(bp):
    with setup():
        bp.gpio(6).input()
        bp.pull(6, "up")
    try:
        bp.wait_for(rising(6), timeout=5 * ms)
        bp.gpio(13).high()
    finally:
        bp.pull(6, "off")
        bp.gpio(13).input()
'''

SRC_LA6 = LA6_SETUP + '''
    sleep(5 * ms)
    return bp.gpio(6).read()
'''

SRC_C1 = '''
def f(bp):
    bp.wait_for(rising(13), timeout=5 * ms)
'''

SRC_D = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
    try:
        bp.wait_for(rising(6), timeout=50 * ms)
        bp.gpio(13).high()
        sleep(200 * us)
        bp.gpio(13).low()
    finally:
        bp.gpio(13).input()
'''

SRC_S = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
    try:
        bp.gpio(13).high()
        sleep(500 * us)
        bp.gpio(13).low()
    finally:
        bp.gpio(13).input()
'''


def offsets(bp, res, wait_i, la_out=13, want=None):
    """The capture: LA6's rising edge after t0 and LA13's edges after it, against the result's plan."""
    la, t0, sample_us = capture(bp, res)
    tol = TOL_HARD_US + sample_us
    e6 = first_edge(la.edge_times(6, "rising"), t0)
    st = steps(res)
    w = st[wait_i]
    check(e6 is not None, "the capture has LA6's rising edge after t0")
    if e6 is None:
        return
    d_meas = (e6 - t0) * 1e6 - w["measured_us"]
    print(f"    wait: measured_us {w['measured_us']}, capture edge {(e6 - t0) * 1e6:.3f} us from t0 "
          f"(diff {d_meas:+.3f} us), waited_us {w.get('waited_us')}, fpga_ts {w.get('fpga_ts')}")
    check(abs(d_meas) < 0.5 + sample_us, f"the wait's measured_us matches the capture's edge ({d_meas:+.3f} us)")
    if w.get("seen_late_us"):
        print(f"    the pod saw the edge {w['seen_late_us']} us late (the step before the wait still ran): the steps moved by it")
    outs = sorted(la.edge_times(la_out, "both"))
    outs = [t for t in outs if t > e6]
    after = [s for i, s in sorted(st.items()) if i > wait_i and s.get("cmd") == "gpio" and s.get("sec") == "body"]
    for s, t in zip(after, outs):
        plan = s.get("effect_us", s["planned_us"]) - w["measured_us"]
        got = (t - e6) * 1e6
        print(f"    step {s['i']}: {s.get('level')} planned {plan:.3f} us after the edge, captured {got:.3f} us "
              f"(err {got - plan:+.3f}), after_edge={s.get('after_edge', False)}")
        check(s.get("level") in ("hard", "bounded") and not s.get("guarantee_broken"), f"step {s['i']} {s.get('level')}, guarantee kept")
        check(abs(got - plan) < tol, f"step {s['i']} within {tol:.3f} us of its offset from the edge")
    check(len(outs) >= len(after), f"LA13 has {len(after)} edges after the wait ({len(outs)} seen)")


def main():
    bp = BenchPod(CONN, wiring=W)
    sw = SequenceWire(bp)
    try:
        st = bp.status() if callable(getattr(bp, "status", None)) else {}
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version") or getattr(st, "firmware", None), "gateware", raw.get("gateware"),
              "features_rev", raw.get("features_rev"))

        bp.power_off()
        time.sleep(0.5)
        r6 = run(sw, SRC_LA6)
        print("   LA6 with the pull off (DUT off) reads", r6.get("value"), "(must be 0 for A)")
        check(r6.get("value") in (0, 0.0), "LA6 reads low with the pull off")
        print("A: wait_for on LA6 (the pod's pull-up), LA13 steps after the edge, captured")
        res = run(sw, SRC_A, capture={"la": [6, 13], "pre_us": 100, "post_us": 200})   # no rate: the pod picks it
        print("   status", res.get("status"), "faults", res.get("faults"), "t0_source", res.get("t0_source"))
        check(res.get("status") == "done", "A ran")
        check(not any(f.get("cat") == "timing" for f in res.get("faults") or []), "A: no timing fault")
        w = next((s for s in res.get("steps", []) if s.get("cmd") == "wait_for"), None)
        check(w is not None and w.get("ok") and "fpga_ts" in w, "A: the wait saw the edge (fpga_ts)")
        if w and w.get("ok"):
            offsets(bp, res, w["i"])
        print("   timing", json.dumps(res.get("timing")))

        print("B: the timeout")
        res = run(sw, SRC_B)
        f = (res.get("faults") or [{}])[0]
        s = steps(res)
        print("   status", res.get("status"), "fault", f)
        check(res.get("status") == "failed" and f.get("cat") == "wait_timeout", "B: wait_timeout fault")
        check(not any(x.get("cmd") == "gpio" and x.get("sec") == "body" and x.get("ok") for x in s.values()),
              "B: the step after the wait did not run")
        check(any(x.get("sec") == "finally" and x.get("ok") for x in s.values()), "B: finally ran")

        print("C: refusals")
        bp.command({"cmd": "gpio", "la": 13, "mode": "output", "level": 0})   # the pod drives LA13 now
        for name, src, opts, reason in (
                ("a pin the pod drives", SRC_C1, {}, "pin"),
                ("start_on + capture", SRC_S, {"start_on": {"la": 6}, "capture": {"la": [13]}}, "capture")):
            try:
                run(sw, src, **opts)
                check(False, f"C: {name} refused")
            except FirmwareError as exc:
                vals = getattr(exc, "values", {}) or {}
                print(f"   {name}: {exc.code} {vals.get('reason')} {str(exc)[:110]}")
                check(exc.code == "BP0113" and vals.get("reason") == reason, f"C: {name} refused (BP0113 {reason})")
        bp.command({"cmd": "gpio", "la": 13, "mode": "input"})

        if NO_DUT:
            return
        print("D: the DUT's strobe (strobe ain) as the external edge")
        bp.power_off()
        bp.power_on(delay=1.5)
        with bp.open_uart(rx="uart_rx", tx="uart_tx") as u:
            try:
                u.read_until("APP_OK", timeout=5)
            except Exception as exc:                      # the banner can be clipped: the command below decides
                print("    (no APP_OK seen:", type(exc).__name__, ")")
            u.read()
            u.write("strobe ain\r\n")
            print("   ", u.expect(re.compile(r"STROBE mode=ain"), timeout=3))
        try:
            res = run(sw, SRC_D, capture={"la": [6, 13], "pre_us": 100, "post_us": 300})
            print("   wait_for: status", res.get("status"), "faults", res.get("faults"))
            w = next((s for s in res.get("steps", []) if s.get("cmd") == "wait_for"), None)
            check(res.get("status") == "done" and w and w.get("ok"), "D: wait_for saw the DUT's edge")
            if w and w.get("ok"):
                offsets(bp, res, w["i"])
            for edge in ("rising", "falling"):
                res = run(sw, SRC_S, start_on={"la": 6, "edge": edge}, start_timeout_ms=2000)
                s = steps(res)
                t0ts = res.get("t0_edge_fpga_ts")
                print(f"   start_on {edge}: status {res.get('status')} t0_source {res.get('t0_source')} "
                      f"start_on {res.get('start_on')} t0_edge_fpga_ts {t0ts}")
                check(res.get("status") == "done" and res.get("t0_source") == "start_on" and t0ts is not None,
                      f"D: start_on {edge} ran on the edge")
                for x in s.values():
                    if x.get("sec") != "body" or x.get("fpga_ts") is None or t0ts is None:
                        continue
                    off = (x["fpga_ts"] - t0ts) / 24.0
                    print(f"     step {x['i']}: {x.get('level')} planned {x['planned_us']} us, FPGA {off:.3f} us after "
                          f"the edge (err {off - x['effect_us']:+.3f}), after_edge={x.get('after_edge', False)}")
                    check(abs(off - x["effect_us"]) < 0.3, f"D: start_on step {x['i']} on the edge's FPGA time")
            res = run(sw, SRC_S, start_on={"la": 14}, start_timeout_ms=200)
            f = (res.get("faults") or [{}])[0]
            print("   start_on timeout (LA14, no edge): status", res.get("status"), "fault", f)
            check(res.get("status") == "failed" and f.get("cat") == "start_timeout" and
                  not any(x.get("sec") == "body" and x.get("ok") for x in steps(res).values()), "D: start_timeout, the body did not run")
        finally:
            try:
                with bp.open_uart(rx="uart_rx", tx="uart_tx") as u:
                    u.read()
                    u.write("strobe off\r\n")
                    print("   ", u.expect(re.compile(r"STROBE mode=off"), timeout=3))
            except Exception as exc:
                print("    strobe off failed:", exc, "(the power-off below turns PA8 off anyway)")
            bp.power_off()
    finally:
        bp.close()
        print("\nFAILED:" if fails else "\nall checks passed", *fails, sep="\n  ")


if __name__ == "__main__":
    main()
