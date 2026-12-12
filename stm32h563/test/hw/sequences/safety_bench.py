"""Hardware bench of the safety core of timed sequences: monitors, safe_state, link loss, max_duration, tasks and
long runs.

Needs exclusive use of the pod while it runs, and an SDK with SequenceWire (embeddedci 4.1 or later); SequenceWire sends
the source and the pod compiles it:
    python3 safety_bench.py [connection] [--no-dut] [--wiring=FILE] [--rail=5v] [--runs=20] [--only=1,2,...] [--cloud=embeddedci:<pod-name>]

--wiring=FILE (or $BENCHPOD_WIRING) is the wiring profile of the DUT, the process node of the examples repository
(examples/process-node-stm32/wiring/process-node-stm32.json); items that power the DUT need it, --no-dut skips them.

Items:
  1  GPIO reaction: monitor LA13 == 0 every 100 us, the body drives LA13 high at 3 ms (hard), LA6 low 400 us later
     (must never fire after the trip); safe_state LA6 high (bounded: LA6 is an output from setup, the body only
     writes levels). Capture LA6 + LA13 at 12 MS/s, N runs: detection, reaction (LA6 rise - first_violation_us),
     LA6 rise - LA13 rise, LA6 never falls, finally ran. Min/mean/max of the reaction -> SEQ_MON_REACT_NS.
  2  ADC reaction: cal1 at 1.0 V from setup, a with monitor(adc_read("cal1") < 1.5, every=500 us) from 25 ms,
     dac_output("cal1", 2.0) at 30 ms; safe_state LA6 high, captured at 3 MS/s. 10 runs.
  3  Monitor fault + stats (on_fail fault, confirm=3, LA13 toggled by the body) and on_fail abort (finally only).
  4  Link loss: (a) async run, close the socket; (b) link_timeout_ms 1000, stop polling; (c) sync run, close the
     socket at 0.5 s; (d) --cloud: async with link_timeout_ms 10000 over the cloud, stop polling.
     (e) Ctrl-C in the SDK needs the SDK change (not in this script).
  5  max_duration: expiry (fall 2 ms after the rise, within 100 us), refresh (fall at 3.5 ms), a loop of 10 refreshes
     (no trip), power_on("5v", max_duration=50 ms) with the DUT (--no-dut skips), dac cal1 2.0 V max_duration 5 ms.
  6  max_misses: a loop of 10 with two bounded steps 5 us apart (allow_overlap): max_misses=3 stops at the 4th miss.
  7  Async: the GPIO monitor's reaction, max_duration's bounded reset, hard steps 41 us apart, all async;
     and a 1.5 s loop of steps 1 ms apart yields (timing.yields) and a second connection gets pings.
  9  A 2 s body with a GPIO monitor every 100 us while a second connection hammers ping: no watchdog reset, the pod
     answers, max_gap_us <= 2 x every.

Before the run each pin item sets LA13 and LA6 as outputs low (max_duration's default is the state before the run).
Leaves: DAC path off, LA6 + LA13 released, DUT power off.
"""
import json
import os
import socket
import statistics
import sys
import threading
import time

from embeddedci.benchpod import BenchPod
from embeddedci.benchpod.capture import read_run_capture
from embeddedci.benchpod.errors import FirmwareError
from embeddedci.benchpod.sequences.wire import SequenceWire

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))
NO_DUT = "--no-dut" in sys.argv
RAIL = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--rail=")), "5v")
RUNS = int(next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--runs=")), "20"))
ONLY = next((set(a.split("=", 1)[1].split(",")) for a in sys.argv[1:] if a.startswith("--only=")), None)
CLOUD = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--cloud=")), None)
W = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--wiring=")), os.environ.get("BENCHPOD_WIRING"))

fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def want(item):
    return ONLY is None or str(item) in ONLY


def occ(res, cmd=None, sec=None):
    return [s for s in res.get("steps", []) if (cmd is None or s.get("cmd") == cmd) and (sec is None or s.get("sec") == sec)]


def pins_low(bp, *las):
    """The state before the run: outputs low (max_duration puts a pin back to it)."""
    for la in las:
        bp.command({"cmd": "gpio", "la": la, "mode": "output", "level": 0})


def capture(bp, res):
    """The run's LA capture and a function from capture seconds to the result's us (from t0b, ppm corrected)."""
    c = res.get("capture") or {}
    cc = read_run_capture(bp._transport, bp.capabilities, adc_samples=0, la_samples=int(c.get("la_samples") or 0),
                          la_rate_hz=c.get("la_rate_hz"))
    rate = float(c["la_rate_hz"])
    t0 = float(c.get("la_t0_sample") or 0) / rate
    ppm = float(((res.get("timing") or {}).get("fpga") or {}).get("ppm") or 0.0)

    def seq_us(t):
        return (t - t0) / (1.0 + ppm * 1e-6) * 1e6
    return cc.la, t0, seq_us, 1e6 / rate


def after(la, ch, kind, t0):
    return [t for t in la.edge_times(ch, kind) if t >= t0 - 1e-9]   # an edge on the t0 sample itself counts


def fault_cats(res):
    return [f.get("cat") for f in res.get("faults") or []]


SRC_1 = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).low()
    with safe_state():
        bp.gpio(6).high()
    try:
        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail="safe_state", name="la13")
        sleep(3 * ms)
        bp.gpio(13).high()
        sleep(400 * us)
        bp.gpio(6).low()
        sleep(1 * ms)
    finally:
        bp.gpio(13).low()
'''

SRC_2 = '''
def f(bp):
    with setup():
        bp.gpio(6).low()
        bp.dac_output("cal1", 1.0)
    with safe_state():
        bp.gpio(6).high()
    try:
        sleep(25 * ms)
        with monitor(bp.adc_read("cal1") < 1.5, every=500 * us, on_fail="safe_state", name="cal1"):
            sleep(5 * ms)
            bp.dac_output("cal1", 2.0)
            sleep(10 * ms)
    finally:
        bp.dac_output("off")
'''

SRC_3 = '''
def f(bp, on_fail="fault", confirm=3):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).low()
    with safe_state():
        bp.gpio(6).high()
    try:
        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail="%s", confirm=%d)
        for i in range(5):
            sleep(1 * ms)
            bp.gpio(13).high()
            sleep(1 * ms)
            bp.gpio(13).low()
        sleep(1 * ms)
    finally:
        bp.gpio(13).low()
'''

SRC_4 = '''
def f(bp, hold=10):
    with setup():
        bp.gpio(6).low()
    with safe_state():
        bp.gpio(6).high()
    try:
        bp.gpio(13).high()
        sleep(hold)
        bp.gpio(13).low()
    finally:
        bp.gpio(13).low()
'''

SRC_5A = '''
def f(bp):
    with safe_state():
        bp.gpio(6).high()
    try:
        bp.gpio(13).high(max_duration=2 * ms)
        sleep(10 * ms)
        bp.gpio(13).low()
    finally:
        bp.gpio(13).low()
'''

SRC_5B = '''
def f(bp):
    bp.gpio(13).high(max_duration=2 * ms)
    sleep(1500 * us)
    bp.gpio(13).high(max_duration=2 * ms)
    sleep(10 * ms)
    bp.gpio(13).low()
'''

SRC_5C = '''
def f(bp):
    for i in range(10):
        bp.gpio(13).high(max_duration=2 * ms)
        sleep(1 * ms)
    bp.gpio(13).low()
'''

SRC_5D = '''
def f(bp, rail="5v"):
    try:
        bp.power_on(rail, max_duration=50 * ms)
        sleep(100 * ms)
    finally:
        sleep(50 * ms)
        bp.power_status()
        bp.power_off(rail)
'''

SRC_5E = '''
def f(bp):
    try:
        bp.dac_output("cal1", 2.0, max_duration=5 * ms)
        sleep(30 * ms)
    finally:
        v = bp.adc_read("cal1")
        bp.dac_output("off")
'''

SRC_6 = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).low()
    with safe_state():
        bp.gpio(13).low()
    try:
        for i in range(10):
            bp.gpio(13).high()
            sleep(5 * us)
            bp.gpio(6).high()
            sleep(1 * ms)
            bp.gpio(13).low()
            bp.gpio(6).low()
            sleep(1 * ms)
    finally:
        bp.gpio(6).low()
'''

SRC_9 = '''
def f(bp):
    with setup():
        bp.gpio(13).low()
    monitor(bp.gpio(13).read() == 0, every=%d * us, on_fail="fault")
    for i in range(200):
        bp.gpio(6).high()
        sleep(5 * ms)
        bp.gpio(6).low()
        sleep(5 * ms)
'''


def item1(bp, sw):
    print(f"1: GPIO monitor reaction, {RUNS} runs (LA13 at 3 ms, LA6 safe high; capture 12 MS/s)")
    sw.compile(SRC_1)
    reacts, det, rise, rep = [], [], [], []
    for k in range(RUNS):
        pins_low(bp, 13, 6)
        res = sw.run({}, timeout_s=20, options={"capture": {"la": [6, 13], "pre_us": 100, "post_us": 500, "rate_hz": 12000000}})
        m = (res.get("monitors") or [{}])[0]
        ss = res.get("safe_state") or {}
        e13 = next((s.get("effect_us") for s in occ(res, "gpio", "body") if s.get("ok") and s.get("effect_us") is not None), None)
        if k == 0:
            print("   steps", [(s.get("i"), s.get("sec"), s.get("level"), s.get("effect_us"), s.get("ok")) for s in occ(res)])
            print("   monitor", json.dumps(m))
            print("   safe_state", json.dumps(ss), "faults", fault_cats(res))
        ok = res.get("status") == "failed" and ss.get("reason") == "monitor" and m.get("tripped")
        if not ok:
            check(False, f"1: run {k}: tripped by the monitor (status {res.get('status')}, safe_state {ss})")
            continue
        la, t0, seq_us, sus = capture(bp, res)
        r13 = after(la, 13, "rising", t0)
        r6 = after(la, 6, "rising", t0)
        f6 = after(la, 6, "falling", t0)
        f13 = after(la, 13, "falling", t0)
        fv = float(m["first_violation_us"])
        if not (r13 and r6):
            check(False, f"1: run {k}: edges LA13 {len(r13)} LA6 {len(r6)}")
            continue
        a13, a6 = seq_us(r13[0]), seq_us(r6[0])
        det.append(fv - (e13 if e13 is not None else a13))
        reacts.append(a6 - fv)
        rise.append(a6 - a13)
        rep.append(float(ss.get("reaction_us") or -1))
        check(not [t for t in f6 if t > r6[0]], f"1: run {k}: LA6 never falls after the trip (the body's LA6 low did not fire)")
        check(bool(f13) and f13[-1] > r6[0], f"1: run {k}: finally ran (LA13 low after the safe state)")
    if reacts:
        every, slip = 100.0, max(float(((res.get("monitors") or [{}])[0]).get("max_slip_us") or 0), 0.0)
        print(f"   detection (first_violation - LA13 effect) min {min(det):.1f} mean {statistics.mean(det):.1f} max {max(det):.1f} us")
        print(f"   reaction (LA6 rise - first_violation)    min {min(reacts):.1f} mean {statistics.mean(reacts):.1f} max {max(reacts):.1f} us"
              f"  (result's reaction_us mean {statistics.mean(rep):.1f})")
        print(f"   LA6 rise - LA13 rise                     min {min(rise):.1f} mean {statistics.mean(rise):.1f} max {max(rise):.1f} us")
        check(min(det) >= -1.0 and max(det) <= every + slip + 1.0, "1: detection within every + max_slip_us")
        check(max(reacts) <= 50.0, "1: reaction at most 50 us (SEQ_MON_REACT_NS)")
        check(max(rise) <= 210.0, "1: LA6 rise at most 210 us after LA13 rise")


def item2(bp, sw):
    print("2: ADC monitor reaction, 10 runs (cal1 1.0 -> 2.0 V at 30 ms; LA6 safe high; no run capture)")
    sw.compile(SRC_2)
    # an ADC monitor samples on the capture engine: a run capture (LA only too) is refused at prepare, naming the monitor
    try:
        sw.run({}, timeout_s=20, options={"capture": {"la": [6], "pre_us": 100, "post_us": 500, "rate_hz": 3000000}})
        check(False, "2: an ADC monitor with a run capture is refused")
    except Exception as exc:   # noqa: BLE001
        msg = str(exc)
        print("   with a capture:", msg[:220])
        check("BP0112" in msg and "monitor" in msg, "2: an ADC monitor with a run capture: BP0112 naming the monitor")
    det, rea = [], []
    for k in range(10):
        pins_low(bp, 6)
        res = sw.run({}, timeout_s=20)
        m = (res.get("monitors") or [{}])[0]
        ss = res.get("safe_state") or {}
        dac = [s for s in occ(res, "dac_out", "body")] or [s for s in occ(res) if s.get("sec") == "body" and "dac" in str(s.get("cmd"))]
        if k == 0:
            print("   steps", [(s.get("i"), s.get("cmd"), s.get("sec"), s.get("level"), s.get("effect_us"), s.get("issued_us")) for s in occ(res)])
            print("   monitor", json.dumps(m), "safe_state", json.dumps(ss), "faults", fault_cats(res))
        if not (ss.get("reason") == "monitor" and dac):
            check(False, f"2: run {k}: tripped (safe_state {ss}, dac steps {len(dac)})")
            continue
        de = float(dac[-1].get("effect_us") if dac[-1].get("effect_us") is not None else dac[-1].get("issued_us"))
        fv = float(m.get("first_violation_us") or 0)
        det.append(fv - de)
        rea.append(float(ss.get("first_effect_us") or 0) - fv)
        print(f"   run {k}: first_violation {fv:.1f} us ({det[-1]:.1f} after the DAC step), reaction {rea[-1]:.1f} us"
              f" (result {ss.get('reaction_us')}), samples {m.get('samples')} max_slip_us {m.get('max_slip_us')}")
    if det:
        print(f"   detection (first_violation - DAC effect): min {min(det):.1f} mean {statistics.mean(det):.1f} max {max(det):.1f} us")
        print(f"   reaction (safe_state first effect - first_violation): min {min(rea):.1f} mean {statistics.mean(rea):.1f} max {max(rea):.1f} us")
        check(max(det) <= 500 + 150 + 500, "2: detection within every + 150 us + 0.5 ms settling of the DAC step")
        check(max(rea) <= 200, "2: reaction at most 200 us (the ADC target for 4.1.0)")


def item3(bp, sw):
    print("3: monitor fault (confirm=3) and abort")
    pins_low(bp, 13, 6)
    sw.compile(SRC_3 % ("fault", 3))
    res = sw.run({}, timeout_s=20)
    m = (res.get("monitors") or [{}])[0]
    print("   fault: status", res.get("status"), "monitor", json.dumps(m), "faults", fault_cats(res), "safe_state", res.get("safe_state"))
    lows = [s for s in occ(res, "gpio", "body") if s.get("ok")]
    check(res.get("status") == "failed" and "monitor" in fault_cats(res), "3: a monitor fault, the run failed")
    check(len(lows) == 10, f"3: the body went on (10 toggles ran: {len(lows)})")
    check(40 <= int(m.get("violations") or 0) <= 55 and 100 <= int(m.get("samples") or 0) <= 112,
          f"3: about 50 violations in about 110 samples ({m.get('violations')} / {m.get('samples')})")
    check(res.get("safe_state") is None, "3: no safe_state on on_fail=fault")
    pins_low(bp, 13, 6)
    sw.compile(SRC_3 % ("abort", 1))
    res = sw.run({}, timeout_s=20)
    print("   abort: status", res.get("status"), "faults", fault_cats(res), "safe_state", res.get("safe_state"))
    ran = [s for s in occ(res, "gpio", "body") if s.get("ok")]
    check(len(ran) == 1 and res.get("safe_state") is None and occ(res, "gpio", "finally"), "3: abort: the body stopped at the first high, finally only")


def read_after(conn, run_id, wait_s=15.0):
    """A new connection reads the run's result once it is done."""
    bp2 = BenchPod(conn, wiring=W)
    try:
        sw2 = SequenceWire(bp2)
        end = time.time() + wait_s
        while time.time() < end:
            st = sw2.status(run_id)
            if not st.get("running"):
                break
            time.sleep(0.5)
        return sw2.read_result(run_id)
    finally:
        bp2.close()


def link_report(res, tag):
    lk, ss = res.get("link") or {}, res.get("safe_state") or {}
    print(f"   {tag}: status {res.get('status')} link {json.dumps(lk)} safe_state {json.dumps(ss)} faults {fault_cats(res)}")
    return lk, ss


def item4(bp, sw):
    print("4: link loss")
    pins_low(bp, 13, 6)
    sw.compile(SRC_4)
    rep = sw.start({"hold": 10}, timeout_s=30, async_=True)
    rid = rep["run_id"]
    time.sleep(1.0)
    t_close = time.time()
    bp.close()   # the caller's handle: item 4 returns a new one
    res = read_after(CONN, rid)
    lk, ss = link_report(res, "a) closed")
    check(ss.get("reason") == "link" and lk.get("lost") == "closed" and "connection" in fault_cats(res), "4a: trip on the close (reason link, lost closed)")
    if lk.get("lost_us") is not None and ss.get("trigger_us") is not None:
        check(abs(float(ss["trigger_us"]) - float(lk["lost_us"])) <= 2000, "4a: the trip within 2 ms of the close reaching the pod")
        check(800e3 <= float(lk["lost_us"]) <= 1500e3, f"4a: lost about 1 s into the body ({float(lk['lost_us']) / 1e3:.0f} ms; host closed {time.time() - t_close:.1f} s ago)")

    bp = BenchPod(CONN, wiring=W)
    sw = SequenceWire(bp)
    sw.compile(SRC_4)
    rep = sw.start({"hold": 5}, timeout_s=30, async_=True, options={"link_timeout_ms": 1000})
    rid = rep["run_id"]
    time.sleep(3.0)   # no commands on this connection meanwhile
    res = sw.read_result(rid) if not sw.status(rid).get("running") else None
    if res is None:
        check(False, "4b: the run still runs 3 s in (link_timeout_ms 1000)")
    else:
        lk, ss = link_report(res, "b) heartbeat")
        lost = float(lk.get("lost_us") or 0) - float(lk.get("last_seen_us") or 0)
        check(lk.get("lost") == "timeout" and ss.get("reason") == "link", "4b: lost timeout, reason link")
        check(1000e3 <= lost <= 1010e3, f"4b: the trip 1000 to 1010 ms after the last command ({lost / 1e3:.2f} ms)")
    # the heartbeat keeps it alive: a 3 s body, status every 0.5 s
    rep = sw.start({"hold": 3}, timeout_s=30, async_=True, options={"link_timeout_ms": 1000})
    rid = rep["run_id"]
    while sw.status(rid).get("running"):
        time.sleep(0.5)
    res = sw.read_result(rid)
    lk, ss = link_report(res, "b) polled")
    check(res.get("status") == "done" and lk.get("lost") is None, "4b: polled every 0.5 s: no trip")

    # c) a sync run of 1.5 s, the socket closed at 0.5 s (from another thread). The SDK sends a request again on a new
    # connection when the kept one drops before any reply byte, so the sync run may run twice: the run to read is the
    # first one after rid (the last async run above), not the pod's latest.
    rid_before = int(rid)
    # a fresh kept connection: the SDK resends only on a reused one
    tr = bp._transport
    if getattr(tr, "_cmd_sock", None) is not None:
        tr._break_cmd_sock(tr._cmd_gen)
    box = {}

    def sync_run():
        try:
            box["res"] = sw.run({"hold": 1.5}, timeout_s=30, async_=False)
        except Exception as exc:   # noqa: BLE001
            box["exc"] = exc
    th = threading.Thread(target=sync_run)
    th.start()
    time.sleep(0.5)
    # bp.close() waits for the transport's send lock, which the sync run holds until its reply: shut the kept
    # socket down under it instead (the pod sees the FIN at 0.5 s, the caller's recv ends)
    ksock = getattr(bp._transport, "_cmd_sock", None)
    print("   c) kept socket:", "found" if ksock is not None else "NOT FOUND (the script cannot close it mid-run)")
    if ksock is not None:
        try:
            ksock.shutdown(socket.SHUT_RDWR)
        except OSError as exc:
            print("   c) shutdown:", exc)
    th.join(10)
    try:
        bp.close()
    except Exception:   # noqa: BLE001
        pass
    print("   c) the sync caller saw:", type(box.get("exc")).__name__ if "exc" in box else "a result")
    bp = BenchPod(CONN, wiring=W)
    try:
        st = bp.command({"cmd": "sequence", "op": "status"})
        st = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        latest = int((st.get("data") or st).get("run_id") or 0)
    finally:
        bp.close()
    rid = rid_before + 1
    print(f"   c) runs since: {latest - rid_before} (more than 1: the SDK sent the sync run again on a new connection)")
    res = read_after(CONN, rid)
    lk, ss = link_report(res, "c) sync closed")
    check(lk.get("lost") == "closed" and ss.get("reason") == "link", "4c: a sync run trips on the close")
    check(float(lk.get("lost_us") or 9e9) < 800e3, f"4c: at once (lost at {float(lk.get('lost_us') or 0) / 1e3:.0f} ms, not after the 1.5 s body)")

    if CLOUD:
        print(f"   d) cloud {CLOUD}: async, link_timeout_ms 10000, then no more polls")
        bpc = BenchPod(CLOUD, wiring=W)
        swc = SequenceWire(bpc)
        swc.compile(SRC_4)
        rid = swc.start({"hold": 30}, timeout_s=60, async_=True, options={"link_timeout_ms": 10000})["run_id"]
        bpc.close()
        time.sleep(15)
        res = read_after(CLOUD, rid, wait_s=30)
        lk, ss = link_report(res, "d) cloud")
        check(lk.get("lost") == "timeout" and 9.5e6 <= float(lk.get("lost_us") or 0) <= 11e6, "4d: the trip about 10 s after the start")
    else:
        print("   d) cloud skipped (--cloud=embeddedci:<pod-name> to run it)")
    print("   e) Ctrl-C in a sync SDK run: needs the SDK change (close + reconnect), not in this script")
    return BenchPod(CONN, wiring=W)


def item5(bp, sw):
    print("5: max_duration")
    cap = {"capture": {"la": [6, 13], "pre_us": 100, "post_us": 500, "rate_hz": 3000000}}
    pins_low(bp, 13, 6)
    sw.compile(SRC_5A)
    res = sw.run({}, timeout_s=20, options=cap)
    md = (res.get("max_duration") or [{}])[0]
    print("   a) status", res.get("status"), "max_duration", json.dumps(md), "safe_state", res.get("safe_state"), "faults", fault_cats(res))
    check("max_duration" in fault_cats(res) and (res.get("safe_state") or {}).get("reason") == "max_duration", "5a: fault max_duration, the trip")
    la, t0, seq_us, sus = capture(bp, res)
    r, f = after(la, 13, "rising", t0), after(la, 13, "falling", t0)
    if r and f:
        held = (f[0] - r[0]) * 1e6
        print(f"   LA13 held {held:.1f} us (limit 2000), late_us {md.get('late_us')}")
        check(2000 <= held <= 2025, "5a: LA13 falls 2 ms after its rise, within 25 us (the bounded reset)")
    check(bool(after(la, 6, "rising", t0)), "5a: safe_state ran (LA6 high)")
    pins_low(bp, 13, 6)
    sw.compile(SRC_5B)
    res = sw.run({}, timeout_s=20, options=cap)
    la, t0, seq_us, sus = capture(bp, res)
    r, f = after(la, 13, "rising", t0), after(la, 13, "falling", t0)
    if r and f:
        held = (f[0] - r[0]) * 1e6
        print(f"   b) refreshed at 1.5 ms: LA13 held {held:.1f} us (want 3500)")
        check(3500 <= held <= 3525, "5b: the refresh moves the fall to 3.5 ms (within 25 us)")
    pins_low(bp, 13, 6)
    sw.compile(SRC_5C)
    res = sw.run({}, timeout_s=20)
    print("   c) loop: status", res.get("status"), "faults", fault_cats(res), "max_duration", json.dumps(res.get("max_duration")))
    check(res.get("status") == "done" and "max_duration" not in fault_cats(res), "5c: 10 refreshes every 1 ms with 2 ms: no trip")
    if NO_DUT:
        print("   d) power_on skipped (--no-dut)")
    else:
        sw.compile(SRC_5D)
        res = sw.run({"rail": RAIL}, timeout_s=20)
        ps = [s.get("data") for s in occ(res, "power_status", "finally")]
        print("   d) power_on: status", res.get("status"), "faults", fault_cats(res), "max_duration", json.dumps(res.get("max_duration")), "power_status", ps)
        print("   d) faults", [(f.get("cat"), f.get("step"), f.get("code"), f.get("message")) for f in res.get("faults") or []])
        check("max_duration" in fault_cats(res), "5d: power_on held past 50 ms: max_duration fault")
        mv = (((ps[0] or {}).get("supplies") or {}).get(RAIL) or {}).get("bus_mv") if ps else None
        md = (res.get("max_duration") or [{}])[0]
        print(f"   d) rail {RAIL} bus_mv in finally {mv}; reset_us {md.get('reset_us')} (limit 50000), at_run_end {md.get('at_run_end')}")
        check(mv is not None and float(mv) < 2500, "5d: finally's power_status shows the rail falling (under 2.5 V 50 ms after the reset; a plain power_off reads 1.7 V at 69 ms, the rail discharges slowly)")
        check(md.get("expired") and not md.get("at_run_end") and 50000 <= float(md.get("reset_us") or 0) <= 51500, "5d: the rail reset 50 ms in")
    sw.compile(SRC_5E)
    res = sw.run({}, timeout_s=20)
    rd = [s for s in occ(res, "adc_read", "finally")]
    v = (rd[-1].get("data") or {}).get("value") if rd else None
    print("   e) dac: status", res.get("status"), "faults", fault_cats(res), "adc_read in finally", v, "max_duration", json.dumps(res.get("max_duration")))
    check("max_duration" in fault_cats(res) and v is not None and abs(float(v)) < 0.15, "5e: the DAC back at 0 V after 5 ms")


def item6(bp, sw):
    print("6: max_misses=3 (two bounded steps 5 us apart each pass)")
    pins_low(bp, 13, 6)
    sw.compile(SRC_6)
    res = sw.run({}, timeout_s=20, options={"allow_overlap": True, "max_misses": 3})
    t = res.get("timing") or {}
    ex = [f for f in res.get("faults") or [] if f.get("max_misses_exceeded")]
    print("   status", res.get("status"), "timing", json.dumps(t), "safe_state", res.get("safe_state"))
    print("   timing faults", [(f.get("step"), f.get("iter"), f.get("max_misses_exceeded")) for f in res.get("faults") or [] if f.get("cat") == "timing"][:8])
    check(t.get("misses") == 4 and ex and (res.get("safe_state") or {}).get("reason") == "max_misses", "6: the 4th miss stops the body (max_misses_exceeded, reason max_misses)")
    late = sorted({f.get("step") for f in res.get("faults") or [] if f.get("cat") == "timing" and f.get("step") is not None})
    res = sw.run({}, timeout_s=20, options={"allow_overlap": True, "max_misses": 3, "miss_ignore": late})
    print(f"   miss_ignore {late}: status", res.get("status"), "misses", (res.get("timing") or {}).get("misses"))
    check(res.get("status") == "done" and (res.get("safe_state") is None), "6: with the late step in miss_ignore: no trip")


def raw_cmd(sock, buf, cmd, timeout=5.0):
    """One command on a raw TCP connection (newline-framed JSON): the reply as a dict."""
    sock.settimeout(timeout)
    sock.sendall((json.dumps(cmd) + "\n").encode())
    while b"\n" not in buf[0]:
        d = sock.recv(4096)
        if not d:
            raise ConnectionError("closed by the pod")
        buf[0] += d
    line, _, buf[0] = buf[0].partition(b"\n")
    return json.loads(line)


def find_key(o, part):
    if isinstance(o, dict):
        for k, v in o.items():
            if part in k and not isinstance(v, (dict, list)):
                return v
            r = find_key(v, part)
            if r is not None:
                return r
    return None


def run_async(sw, args, options=None, timeout_s=30, first_poll_s=0.0):
    rid = sw.start(args, timeout_s=timeout_s, async_=True, options=options or {})["run_id"]
    time.sleep(first_poll_s)
    while sw.status(rid).get("running"):
        time.sleep(0.1)
    return sw.read_result(rid)


SRC_7C = """
def f(bp):
    for i in range(20):
        bp.gpio(13).high()
        sleep(45 * us)
        bp.gpio(13).low()
        sleep(10 * ms)
"""

SRC_7D = """
def f(bp):
    for i in range(1500):
        bp.ping()
        sleep(1 * ms)
"""


def item7(bp, sw):
    print("7: async runs (review 7) and the pump's yield (review 1)")
    cap = {"capture": {"la": [6, 13], "pre_us": 100, "post_us": 500, "rate_hz": 12000000}}
    # a) the GPIO monitor's reaction, async
    sw.compile(SRC_1)
    reacts = []
    for k in range(5):
        pins_low(bp, 13, 6)
        res = run_async(sw, {}, cap)
        m = (res.get("monitors") or [{}])[0]
        ss = res.get("safe_state") or {}
        if ss.get("reason") != "monitor":
            check(False, f"7a: run {k}: tripped by the monitor (safe_state {ss})")
            continue
        la, t0, seq_us, sus = capture(bp, res)
        r6 = after(la, 6, "rising", t0)
        if r6:
            reacts.append(seq_us(r6[0]) - float(m["first_violation_us"]))
    if reacts:
        print(f"   a) async monitor reaction: min {min(reacts):.1f} max {max(reacts):.1f} us")
        check(max(reacts) <= 60, "7a: async GPIO monitor reaction within 60 us")
    # b) max_duration's bounded reset, async
    pins_low(bp, 13, 6)
    sw.compile(SRC_5A)
    res = run_async(sw, {}, {"capture": {"la": [6, 13], "pre_us": 100, "post_us": 500, "rate_hz": 3000000}})
    la, t0, seq_us, sus = capture(bp, res)
    r, f = after(la, 13, "rising", t0), after(la, 13, "falling", t0)
    held = (f[0] - r[0]) * 1e6 if r and f else None
    if held is None:
        c = res.get("capture") or {}
        print("   DEBUG 7b capture", json.dumps({k: c.get(k) for k in ("la_samples", "la_rate_hz", "la_t0_sample", "window_us", "start_us", "trigger", "status", "truncated")}),
              "t0", t0, "all13", [round(x * 1e6, 1) for x in la.edge_times(13, "rising")][:4], [round(x * 1e6, 1) for x in la.edge_times(13, "falling")][:4],
              "steps", [(st.get("planned_us"), st.get("effect_us")) for st in (res.get("steps") or [])][:6])
    print(f"   b) async max_duration: LA13 held {held} us, max_duration {json.dumps(res.get('max_duration'))}")
    check(held is not None and 2000 <= held <= 2025, "7b: async max_duration reset within 25 us")
    # c) hard steps 41 us apart, async, 20 passes
    pins_low(bp, 13)
    sw.compile(SRC_7C)
    res = run_async(sw, {})
    t = res.get("timing") or {}
    print(f"   c) async hard: hard_steps {t.get('hard_steps')} max_late_us {t.get('max_late_us')} misses {t.get('misses')} "
          f"max_late_step {t.get('max_late_step')} fpga {json.dumps(t.get('fpga'))}")
    check(t.get("misses") == 0 and "guarantee_broken" not in json.dumps(res), "7c: async hard steps all applied")
    # c2) the same with no status polls during the body (A/B: does the polling traffic cause the misses?)
    res = run_async(sw, {}, first_poll_s=0.5)
    t = res.get("timing") or {}
    print(f"   c2) async hard, no polls during the body: misses {t.get('misses')} max_late_us {t.get('max_late_us')} fpga {json.dumps(t.get('fpga'))}")
    check("guarantee_broken" not in json.dumps(res), "7c2: async hard steps all applied with no polls during the body")
    # d) a 1.5 s dense loop (steps 1 ms apart), sync: the pod yields every 20 ms, a second connection gets answers
    sw.compile(SRC_7D)
    stop, cnt = threading.Event(), {"n": 0, "err": 0}

    host, _, port = bp._transport.addr.rpartition(":")

    def pinger():
        try:
            s = socket.create_connection((host, int(port)), timeout=2)
            buf = b""
            while not stop.is_set():
                s.sendall(b'{"cmd":"ping"}\n')
                while b"\n" not in buf:
                    chunk = s.recv(4096)
                    if not chunk:
                        raise OSError("closed")
                    buf += chunk
                buf = buf.split(b"\n", 1)[1]
                cnt["n"] += 1
                time.sleep(0.05)
            s.close()
        except Exception as exc:   # noqa: BLE001 (a bad address was a silent 0 before)
            cnt["err"] += 1
            cnt["last"] = repr(exc)
    th = threading.Thread(target=pinger)
    th.start()
    time.sleep(0.2)
    n0 = cnt["n"]
    res = sw.run({}, timeout_s=30)
    n1 = cnt["n"]
    stop.set()
    th.join(5)
    t = res.get("timing") or {}
    print(f"   d) dense loop: status {res.get('status')} yields {t.get('yields')} yield {json.dumps(t.get('yield'))}; "
          f"pings answered during the run {n1 - n0} (errors {cnt['err']} {cnt.get('last')})")
    check(res.get("status") == "done" and (t.get("yields") or 0) >= 50, "7d: the dense loop yields (at least 50 in 1.5 s)")
    check(n1 - n0 >= 10 and cnt["err"] == 0, "7d: a second connection is answered during a dense sync run")


def item9(bp, sw, every=100):
    print(f"9 (every {every} us): a 2 s body with a GPIO monitor, a second connection sending ping meanwhile")
    # a second BenchPod in this process waits for the SDK lease the first one holds (it never pinged in the first
    # bench): a raw TCP connection to the same address instead, which is what a second client is to the pod
    host, _, port = bp._transport.addr.rpartition(":")

    def raw_open():
        s = socket.create_connection((host, int(port)), timeout=5)
        return s, [b""]

    def uptime():
        try:
            s, b = raw_open()
            try:
                return find_key(raw_cmd(s, b, {"cmd": "status"}), "uptime")
            finally:
                s.close()
        except Exception as exc:   # noqa: BLE001
            print("   uptime:", exc)
            return None
    u0 = uptime()
    pins_low(bp, 13, 6)
    sw.compile(SRC_9 % every)
    stop, cnt = threading.Event(), {"n": 0, "err": 0, "max_ms": 0.0, "last": None}

    def hammer():
        s, b = raw_open()
        try:
            while not stop.is_set():
                t = time.time()
                try:
                    rep = raw_cmd(s, b, {"cmd": "ping"})
                    if str(rep.get("status", "ok")) not in ("ok", "pong") and not rep.get("ok", True):
                        cnt["err"] += 1
                        cnt["last"] = rep
                    else:
                        cnt["n"] += 1
                    cnt["max_ms"] = max(cnt["max_ms"], (time.time() - t) * 1e3)
                except Exception as exc:   # noqa: BLE001
                    cnt["err"] += 1
                    cnt["last"] = repr(exc)
                    try:
                        s.close()
                    except OSError:
                        pass
                    s, b = raw_open()
                time.sleep(0.01)
        finally:
            s.close()
    th = threading.Thread(target=hammer)
    th.start()
    rid = sw.start({}, timeout_s=30, async_=True)["run_id"]
    while sw.status(rid).get("running"):
        time.sleep(0.25)
    stop.set()
    th.join(10)
    res = sw.read_result(rid)
    m = (res.get("monitors") or [{}])[0]
    print(f"   status {res.get('status')} monitor samples {m.get('samples')} max_gap_us {m.get('max_gap_us')} slipped {m.get('slipped')}"
          f" max_slip_us {m.get('max_slip_us')}; pings {cnt['n']} (errors {cnt['err']}, slowest {cnt['max_ms']:.1f} ms); timing {json.dumps(res.get('timing'))}")
    u1 = uptime()
    print(f"   uptime before {u0} after {u1}; last ping error {cnt['last']}")
    check(res.get("status") == "done" and not [c for c in fault_cats(res) if c != "timing"], "9: the run is done (no monitor fault)")
    print(f"   yield {json.dumps((res.get('timing') or {}).get('yield'))}")
    check(float(m.get("max_gap_us") or 1e9) <= 2.0 * every, f"9 ({every} us): max_gap_us at most 2 x every")
    if every >= 400:   # API.md: pings are answered between samples only where an answer (~330 us) fits
        check(cnt["n"] > 20 and cnt["err"] == 0, f"9 ({every} us): the pod answered pings during the run")
    else:              # the monitor wins: pings wait for the run's end, none lost
        check(cnt["n"] >= 1 and cnt["err"] == 0, f"9 ({every} us): pings answered by the run's end, none lost")
    check(u0 is None or u1 is None or float(u1) >= float(u0), "9: no reset (uptime went on)")
    print("   then run the other benches in this folder (wait_bench.py, flow_bench.py)")


def main():
    bp = BenchPod(CONN, wiring=W)
    try:
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "gateware", raw.get("gateware"), "features_rev", raw.get("features_rev"))
        check((raw.get("features_rev") or 0) >= 36, "features_rev 36 (sequence_safety)")
        bp.power_off()
        sw = SequenceWire(bp)
        for n, fn in ((1, item1), (2, item2), (3, item3), (4, item4), (5, item5), (6, item6), (7, item7), (9, item9), (9, lambda b, w: item9(b, w, every=500))):
            if not want(n):
                continue
            try:
                out = fn(bp, sw)
                if out is not None:   # item 4 closes and reopens the connection
                    bp, sw = out, SequenceWire(out)
            except (FirmwareError, KeyError, ValueError) as exc:
                check(False, f"{n}: {type(exc).__name__}: {str(exc)[:300]}")
    finally:
        try:
            bp.command({"cmd": "dac_out", "path": "off"})
        except Exception as exc:   # noqa: BLE001
            print("cleanup dac:", exc)
        for la in (6, 13):
            try:
                bp.command({"cmd": "gpio", "la": la, "mode": "off"})
            except Exception as exc:   # noqa: BLE001
                print("cleanup:", la, exc)
        try:
            bp.power_off()
        except Exception as exc:   # noqa: BLE001
            print("cleanup power:", exc)
        bp.close()
    print("\nFAILED:\n  " + "\n  ".join(fails) if fails else "\nall checks passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
