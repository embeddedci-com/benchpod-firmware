"""Hardware bench of control flow in timed sequences (if, for, while, deadlines, waits); needs gateware 70 or later.

Needs exclusive use of the pod while it runs, and an SDK with SequenceWire (embeddedci 4.1 or later); SequenceWire sends
the source and the pod compiles it:
    python3 flow_bench.py [connection] [--no-dut] [--wiring=FILE] [--rail=5v]

--wiring=FILE (or $BENCHPOD_WIRING) is the wiring profile of the DUT, the process node of the examples repository
(examples/process-node-stm32/wiring/process-node-stm32.json); item 4 needs it, --no-dut skips that item.

Items:
  1  ADC branch on the DAC: DAC path cal1 -> ADC source cal1 (the pod's own loopback, no DUT). The sequence sets
     the DAC, reads the ADC inside an if, and drives LA13 high or low by the branch. Both directions.
  2  for loop of 20 pulses 10 ms apart on LA13, captured: period error and drift (edge 19 - edge 0 - 190 ms, the capture's
     times converted with timing.fpga.ppm) under 1 us.
  3  while in a deadline polling a pin: LA6 (pull-up only; reads 0 with the pull off and the DUT off).
     a) pull off: the loop runs to the deadline (expired, no fault); the step after the block lands at the
        deadline + its offset (captured). b) pull up: the loop ends on the first read. c) fault=True: deadline fault.
  4  UART wait for APP_OK then a pin step: the sequence powers the DUT on (rail from --rail, default 5v: check it is
     the process node's), waits for APP_OK on uart_rx (LA3, wiring's uart_baud), then pulses LA13. Captured: the
     wait's measured_us against the last UART byte's stop bit on LA3, and LA13's edge after it. --no-dut skips it.
  5  CAN wait: not implemented (host tests only in the plan); skipped.
  6  ADC condition wait with the DAC stepping (cal1 loopback): a polled wait that times out at 0.5 V inside a
     deadline, the DAC steps to 2.0 V, then bp.wait_for(adc > 1.2) is met within the DAC's settling + one interval.
  7  the wait items still pass: run wait_bench.py afterwards.

Leaves: DAC path off, LA13 released, LA6 pull off, DUT power off.
"""
import json
import os
import sys

from embeddedci.benchpod import BenchPod
from embeddedci.benchpod.capture import read_run_capture
from embeddedci.benchpod.decode import decode_uart
from embeddedci.benchpod.errors import FirmwareError
from embeddedci.benchpod.sequences.wire import SequenceWire, wiring_map

try:   # a compile refusal (BP0098) is its own class in newer SDKs
    from embeddedci.benchpod.sequences.wire import WireCompileError
except ImportError:   # noqa: PERF203
    WireCompileError = FirmwareError

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))
NO_DUT = "--no-dut" in sys.argv
RAIL = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--rail=")), "5v")
W = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--wiring=")), os.environ.get("BENCHPOD_WIRING"))

fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def run(sw, src, **opts):
    sw.compile(src)
    return sw.run({}, timeout_s=30, options=opts)


def occ(res, cmd=None):
    return [s for s in res.get("steps", []) if cmd is None or s.get("cmd") == cmd]


def capture(bp, res):
    c = res.get("capture") or {}
    cc = read_run_capture(bp._transport, bp.capabilities, adc_samples=0, la_samples=int(c.get("la_samples") or 0),
                          la_rate_hz=c.get("la_rate_hz"))
    t0 = float(c.get("la_t0_sample") or 0) / float(c["la_rate_hz"])
    print(f"    capture: {c.get('la_rate_hz')} S/s, {c.get('la_samples')} samples, truncated {c.get('truncated')}, error {c.get('error')}")
    return cc.la, t0, 1e6 / float(c["la_rate_hz"])


SRC_1 = '''
def f(bp, v=2.0):
    with setup():
        bp.gpio(13).low()
        bp.dac_output("cal1", v)
    try:
        sleep(5 * ms)
        a = bp.adc_read("cal1")
        if a > 1.5:
            sleep(100 * us)
            bp.gpio(13).high()
        else:
            sleep(100 * us)
            bp.gpio(13).low()
        sleep(1 * ms)
        return a
    finally:
        bp.dac_output("off")
'''

SRC_2 = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
    try:
        for i in range(20):
            bp.gpio(13).high()
            sleep(50 * us)
            bp.gpio(13).low()
            sleep(10 * ms - 50 * us)
    finally:
        bp.gpio(13).input()
'''

SRC_3 = '''
def f(bp, pull="off"):
    with setup():
        bp.gpio(6).input()
        bp.pull(6, pull)
        bp.gpio(13).low()
    try:
        bp.gpio(13).high()
        sleep(50 * us)
        bp.gpio(13).low()
        with deadline(5 * ms, fault=False):
            while bp.gpio(6).read() == 0:
                sleep(100 * us)
        sleep(200 * us)
        bp.gpio(13).high()
        sleep(50 * us)
        bp.gpio(13).low()
    finally:
        bp.pull(6, "off")
        bp.gpio(13).input()
'''

SRC_LA6 = '''
def f(bp):
    with setup():
        bp.gpio(6).input()
        bp.pull(6, "off")
    sleep(5 * ms)
    return bp.gpio(6).read()
'''

SRC_3B = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
    try:
        bp.gpio(13).high()
        sleep(50 * us)
        with deadline(5 * ms, fault=False):
            while bp.gpio(13).read() == 0:
                sleep(100 * us)
        bp.gpio(13).low()
    finally:
        bp.gpio(13).input()
'''

SRC_3C = '''
def f(bp):
    with setup():
        bp.gpio(6).input()
        bp.pull(6, "off")
    try:
        with deadline(2 * ms, fault=True):
            while bp.gpio(6).read() == 0:
                sleep(100 * us)
        bp.gpio(13).high()
    finally:
        bp.gpio(13).input()
'''

SRC_4 = '''
def f(bp, rail="5v"):
    with setup():
        bp.gpio(13).low()
    try:
        bp.power_on(rail)
        bp.power_status()
        # the Nucleo's ST-LINK holds the F446 in reset about 2.2 s after power-up (examples README)
        bp.uart.wait_for(b"APP_OK", timeout=5 * s)
        bp.gpio(13).high()
        sleep(100 * us)
        bp.gpio(13).low()
    finally:
        bp.power_status()
        bp.gpio(13).input()
        bp.power_off(rail)
'''

SRC_6 = '''
def f(bp):
    with setup():
        bp.dac_output("cal1", 0.5)
    try:
        sleep(20 * ms)          # setup routed cal1 just before t0: its relays settle 20 ms, then the reads are bounded
        with deadline(3 * ms):
            while bp.adc_read("cal1") < 1.2:
                sleep(200 * us)
        bp.dac_output("cal1", 2.0)
        bp.wait_for(bp.adc_read("cal1") > 1.2, timeout=20 * ms)
        bp.gpio(13).high()
    finally:
        bp.dac_output("off")
        bp.gpio(13).input()
'''


def main():
    bp = BenchPod(CONN, wiring=W)
    sw = SequenceWire(bp)
    try:
        st = bp.status() if callable(getattr(bp, "status", None)) else {}
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "gateware", raw.get("gateware"), "features_rev", raw.get("features_rev"))
        check((raw.get("features_rev") or 0) >= 35, "features_rev 35 (sequence_flow)")
        bp.power_off()

        print("1: ADC branch on the DAC (cal1 loopback)")
        for v, want in ((2.0, 1), (0.8, 0)):
            sw.compile(SRC_1)
            res = sw.run({"v": v}, timeout_s=20)   # no capture: the run's capture and adc_read share the capture engine (BP0112)
            gp = [s for s in occ(res, "gpio") if s.get("sec") == "body"]
            print(f"   v={v}: status {res.get('status')} value {res.get('value')} body gpio steps {[(s['i'], s.get('after_decision')) for s in gp]}")
            check(res.get("status") == "done", f"1: ran at {v} V")
            check(abs((res.get("value") or 0) - v) < 0.1, f"1: the ADC read {res.get('value')} V at {v} V")
            check(len(gp) == 1, f"1: one arm ran at {v} V (the other is not listed)")
            # static steps: setup 0 gpio low, 1 dac; body 2 sleep, 3 adc_read, 4 BRANCH, 5 sleep, 6 gpio high, 7 JUMP,
            # 8 sleep, 9 gpio low, 10 sleep, 11 return; finally 12 dac off
            check(len(gp) == 1 and gp[0].get("i") == (6 if want else 9),
                  f"1: the {'high' if want else 'low'} arm ran at {v} V (step {[s.get('i') for s in gp]}, want {6 if want else 9})")

        print("2: 20 pulses 10 ms apart on LA13")
        res = run(sw, SRC_2, capture={"la": [13], "pre_us": 100, "post_us": 200})
        print("   status", res.get("status"), "faults", res.get("faults"), "truncated", res.get("steps_truncated") is not None)
        check(res.get("status") == "done" and not res.get("faults"), "2: ran, no fault")
        hi = [s for s in occ(res, "gpio") if s.get("sec") == "body"]
        print("   levels", sorted({s.get("level") for s in hi}), "iters", sorted({tuple(s.get("iter", [])) for s in hi})[:3], "...")
        la, t0, sus = capture(bp, res)
        r = [t for t in la.edge_times(13, "rising") if t > t0]
        check(len(r) == 20, f"2: 20 rising edges ({len(r)})")
        if len(r) >= 2:
            # the capture runs on the FPGA's clock, the steps on the sequence clock: timing.fpga.ppm converts (API.md)
            ppm = float(((res.get("timing") or {}).get("fpga") or {}).get("ppm") or 0.0)
            k = 1.0 / (1.0 + ppm / 1e6)
            per = [(b - a) * 1e6 * k for a, b in zip(r, r[1:])]
            drift = (r[-1] - r[0]) * 1e6 * k - 10000.0 * (len(r) - 1)
            print(f"   period min {min(per):.3f} max {max(per):.3f} us, drift over {len(r) - 1} periods {drift:+.3f} us "
                  f"(sample {sus:.3f} us, FPGA clock {ppm:+.1f} ppm applied)")
            check(max(abs(p - 10000.0) for p in per) < 1.0 + sus, "2: every period within 1 us of 10 ms")
            check(abs(drift) < 1.0 + sus, "2: drift under 1 us")

        print("3: while in a deadline polling LA6")
        r6 = run(sw, SRC_LA6)
        print("   LA6 with the pull off (DUT off) reads", r6.get("value"), "after 5 ms (the pin itself: 3a needs 0)")
        sw.compile(SRC_3)
        res = sw.run({"pull": "off"}, timeout_s=20, options={"capture": {"la": [6, 13], "pre_us": 50, "post_us": 300}})
        d = occ(res, "deadline")
        reads = [s for s in occ(res, "gpio") if s.get("data") is not None]
        print(f"   a) pull off: status {res.get('status')} deadline {d} reads {len(reads)}")
        print("      first reads:", [(s.get("i"), s.get("data"), s.get("value")) for s in reads[:3]])
        check(res.get("status") == "done" and d and d[-1].get("expired"), "3a: the deadline ran out, no fault")
        check(30 <= len(reads) <= 51, f"3a: about 5 ms / 100 us reads ({len(reads)}; the result keeps 128 occurrences)")
        la, t0, sus = capture(bp, res)
        e6 = la.edge_times(6, "both")
        print(f"      LA6 in the capture: level {la.level_at(6, t0)} at t0, {len(e6)} edges, first {[round((t - t0) * 1e6, 1) for t in e6[:4]]} us from t0")
        r = [t for t in la.edge_times(13, "rising") if t > t0]
        if len(r) >= 2:
            gap = (r[1] - r[0]) * 1e6
            print(f"   LA13: the step after the block {gap:.1f} us after the first pulse (5000 + 200 + the loop's last read)")
            check(5150 < gap < 5500, "3a: the step after the block is about 5.2 ms after the start")
        res = run(sw, SRC_3B)   # the body drives LA13 high, then polls it: met on the first read
        d = occ(res, "deadline")
        reads = [s for s in occ(res, "gpio") if s.get("data") is not None]
        print(f"   b) LA13 driven high: status {res.get('status')} deadline {d} reads {len(reads)} levels {sorted({s.get('level') for s in reads})}")
        check(res.get("status") == "done" and d and not d[-1].get("expired") and len(reads) == 1, "3b: the loop ended on the first read")
        res = run(sw, SRC_3C)
        f = (res.get("faults") or [{}])[0]
        print(f"   c) fault=True: status {res.get('status')} fault {f}")
        check(res.get("status") == "failed" and f.get("cat") == "deadline", "3c: deadline fault")
        check(not any(s.get("cmd") == "gpio" and s.get("sec") == "body" and s.get("data") is None for s in occ(res)), "3c: the step after the block did not run")

        if NO_DUT:
            print("4: UART wait skipped (--no-dut)")
        else:
            print(f"4: UART wait for APP_OK after power on ({RAIL})")
            try:
                sw.compile(SRC_4)
                # the run resolves uart_rx/uart_tx/uart_baud with this map first, then the pod's stored profile (which
                # may put uart_rx elsewhere); the process node's profile has the DUT's console on LA3
                wm = {**wiring_map(getattr(bp, "wiring", None)), "uart_rx": "LA3", "uart_tx": "LA4", "uart_baud": "115200"}
                print("   wiring sent:", {k: wm[k] for k in ("uart_rx", "uart_tx", "uart_baud", "supply") if k in wm})
                res = sw.run({"rail": RAIL}, timeout_s=30, wiring=wm,
                             options={"capture": {"la": [3, 5, 13], "pre_us": 100, "post_us": 500, "rate_hz": 500000}})
            except (WireCompileError, FirmwareError) as exc:
                res = None
                print("   ", getattr(exc, "code", ""), str(exc)[:200])
                check(False, "4: the UART wait compiled and ran")
            if res is not None:
                w = occ(res, "uart.wait_for")
                print(f"   status {res.get('status')} faults {res.get('faults')} wait {w}")
                print("   power_status (after power_on, then before power_off):", [(o.get("sec"), o.get("data")) for o in (occ(res, "power_status") or [])])
                check(res.get("status") == "done" and w and w[-1].get("ok"), "4: APP_OK seen")
                try:
                    la_, t0_, _ = capture(bp, res)
                    for ch in (3, 5):
                        e = [t for t in la_.edge_times(ch, "falling") if t > t0_]
                        print(f"   LA{ch}: {len(e)} falling edges after t0" + (f", first {(e[0] - t0_) * 1e3:.1f} ms, last {(e[-1] - t0_) * 1e3:.1f} ms" if e else ""))
                except Exception as exc:   # noqa: BLE001
                    print("   capture:", exc)
                if w and w[-1].get("ok"):
                    la, t0, sus = capture(bp, res)
                    # the capture runs on the FPGA's clock, the result's times on the sequence clock: ppm apart
                    # (timing.fpga.ppm), about 90 us over the 2.35 s wait. Capture time -> sequence us after t0:
                    ppm = float(((res.get("timing") or {}).get("fpga") or {}).get("ppm") or 0.0)
                    def seq_us(t):
                        return (t - t0) / (1.0 + ppm * 1e-6) * 1e6
                    mu = float(w[-1]["measured_us"])
                    # LA3 decoded as the DUT's UART: the end of the 'K' of APP_OK (its stop bit) against measured_us
                    frames = decode_uart(la.words, rx=3, baud=115200, sample_rate_hz=la.sample_rate_hz)
                    text = bytes(f.value & 0xFF for f in frames)
                    k = text.find(b"APP_OK")
                    print(f"   LA3 decoded: {len(frames)} bytes, {sum(1 for f in frames if not f.ok)} bad;"
                          f" APP_OK at byte {k}" + (f": {text[max(0, k - 20):k + 8]!r}" if k >= 0 else "") + f"; FPGA clock {ppm:+.2f} ppm")
                    check(k >= 0, "4: APP_OK in the LA3 capture")
                    if k >= 0:
                        d_us = mu - seq_us(frames[k + 5].end_us / 1e6)   # after the 'K' frame's end (its stop bit)
                        print(f"   measured_us {mu:.1f}: {d_us:.1f} us after the 'K' stop bit (the pod polls the FIFO about every 0.2 ms)")
                        check(0 <= d_us < 300, "4: measured_us 0 to 0.3 ms after the end of APP_OK")
                    p13 = [t for t in la.edge_times(13, "rising") if t > t0]
                    if p13:
                        r_us = seq_us(p13[0]) - mu
                        print(f"   LA13 high {r_us:.1f} us after measured_us (the UART wait's reaction: 60 us; 2 us samples)")
                        check(56 <= r_us < 66, "4: the pin step 60 us after the wait (hard, applied)")
                    hard = [x for x in res.get("steps", []) if x.get("level") == "hard"]
                    print("   hard steps:", [(x.get("i"), x.get("late_ns"), x.get("guarantee_broken", False)) for x in hard])
                    check(hard and not any(x.get("guarantee_broken") or x.get("ran_bounded") for x in hard),
                          "4: the hard steps after the wait applied by the strobe")

        print("6: ADC condition wait with the DAC stepping (cal1 loopback)")
        res = run(sw, SRC_6)
        dl = occ(res, "deadline")
        w = occ(res, "wait_for")
        print(f"   status {res.get('status')} faults {res.get('faults')} deadline {dl} wait {w}")
        check(res.get("status") == "done", "6: ran")
        check(dl and dl[-1].get("expired"), "6: the wait at 0.5 V ran out (no fault)")
        reads = [s for s in res.get("steps", []) if s.get("cmd") == "adc_read"]
        print("   adc_read occurrences", [(s.get("i"), s.get("issued_us"), s.get("end_us"), (s.get("data") or {}).get("value")) for s in reads])
        check(len([s for s in reads if s.get("i", 0) < (w[-1].get("i", 0) if w else 0)]) >= 2, "6: the while loop's reads are listed")
        check(w and w[-1].get("ok") and not w[-1].get("expired"), "6: bp.wait_for(adc > 1.2) met after the DAC step")
        if w and w[-1].get("waited_us", 1e9) >= 5000:
            print(f"   note: the wait took {w[-1].get('waited_us')} us (a best-effort read after the DAC change: see end_us above)")
        print("   timing", json.dumps(res.get("timing")))

        print("7: run wait_bench.py next")
    finally:
        try:
            bp.command({"cmd": "dac_out", "path": "off"})
        except Exception as exc:   # noqa: BLE001
            print("cleanup dac:", exc)
        for cmd in ({"cmd": "la_pull", "la": 6, "pull": "off"}, {"cmd": "gpio", "la": 13, "mode": "off"}):
            try:
                bp.command(cmd)
            except Exception as exc:   # noqa: BLE001
                print("cleanup:", cmd, exc)
        try:
            bp.power_off()
        except Exception as exc:   # noqa: BLE001
            print("cleanup power:", exc)
        bp.close()
    print("\nFAILED:\n  " + "\n  ".join(fails) if fails else "\nall checks passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
