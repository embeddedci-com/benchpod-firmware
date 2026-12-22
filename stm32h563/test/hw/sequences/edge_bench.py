"""Hardware bench of edge-switched fault sets (`when=rising(pin)` / `until=falling(pin)`; needs gateware 71 or later).

Usage: python3 edge_bench.py [connection] [--only=1,2,3,4,4g,5,6] [--runs=1000] [--dump=DIR] [--replay=DIR]
  python3 edge_bench.py usb
Needs exclusive use of the pod while it runs. Wiring: LA13, LA6 and LA7 free (no DUT wiring needed), no DUT power.
The edge source is the body itself: it raises/lowers LA13 and the pod's latch sees its own output (a loopback).
Raw sequence wire (SequenceWire.compile/run with a `capture` run option), as fset_bench.py; the programs are plain
source with `when=rising(13)` / `until=falling(13)`, compiled by the pod.

Items:
  1  when=rising(13), the set drives LA6 low (setup drove it high), duration=1 ms. The body raises LA13 at 2 ms + j
     (j = 0..9.6 us, a different value each run, passed as the run argument). Run option capture {la:[13,6,7],
     12 MS/s}. Per run: switches [on from "when", off from "duration"], on has edge true, level "hard", not deferred;
     LA6 fall - LA13 rise = 32 FPGA clocks within one LA sample; |switch t_us - LA13 rise (run time base)| <= 0.2 us; LA6 rise - LA6 fall = 1 ms +-20 us (item 2: minus the deferral).
     Prints min/p50/p99/max of the latency and the timestamp error.
  2  forced deferral: when=falling(13); the body pulses LA13 for 200 us (the FPGA times its fall) and writes LA7 so its
     frame's chip select is low at the fall (the shift is tuned run by run). Most runs report deferred:true (level
     "bounded"); every switch's t_us must still match the LA13 fall within 0.2 us; deferred ones have LA6 fall later
     by a few us (< 50 us), and their low time is shorter than the duration by that deferral (the duration counts
     from the edge, not from the late switch-on): asserted as 1 ms - deferral +-20 us.
  3  until=falling(13) after fault_on("x"): the restore replays on the falling edge (source "until", edge true); LA6
     rises 32 FPGA clocks (within one LA sample) after the LA13 fall; t_us within 0.2 us of the LA13 fall. min(runs, 100) runs.
  4  refusals (nothing runs): require="hard" -> BP0110 latch_in_use; bp.wait_for(rising) -> BP0113 latch_in_use;
     start_on -> BP0113; two edge sets -> BP0116 latch_in_use.
  4g (only with --only=4g, on a pod with gateware v70): an edge set -> BP0116 reason gateware.
  5  BUSY handed back: a run with capture of LA13+LA6 and an edge set, then capture_la right after the run works (no
     "busy"); a run whose edge never comes (no switch), latch off at the end: capture_la and a plain captured run work.
  6  Two GPIO commands on the edge and two restores in reverse order. Check the pins and the reported deadline.
Cleanup in finally: dac_stop, LA6/LA7/LA13 released, can off.
--dump=DIR writes the programs (an offline compile check), --replay=DIR reads results saved elsewhere instead of using a
pod: the checks that need the pod's pins or a capture are skipped.
"""
import json
import os
import sys
import time

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))


def _opt(name, default=None):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--" + name + "=")), default)


RUNS = int(_opt("runs", 1000))
DUMP, REPLAY = _opt("dump"), _opt("replay")
ONLY = set(_opt("only").split(",")) if _opt("only") else None


def want(n):
    """4g is only run when asked for by name; the other items run by default."""
    if str(n) == "4g":
        return ONLY is not None and "4g" in ONLY
    return ONLY is None or str(n) in ONLY


fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def pinchk(cond, what):
    if REPLAY:
        print("  skip " + what + " (replay: no capture)")
    else:
        check(cond, what)


# ---- programs ----------------------------------------------------------------------------------------

# j: the jitter of the LA13 rise, seconds (the run argument)
P_ITEM1 = '''def f(bp, j=0 * us):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with fault_set("e", when=rising(13), duration=1 * ms):
        bp.gpio(6).low()
    try:
        sleep(2 * ms + j)
        bp.gpio(13).high()
        sleep(1500 * us)
    finally:
        pass
'''

P_ITEM6 = '''def f(bp, j=0 * us):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
        bp.gpio(7).high()
    with fault_set("e", when=rising(13), duration=1 * ms):
        bp.gpio(6).low()
        bp.gpio(7).low()
    try:
        sleep(2 * ms + j)
        bp.gpio(13).high()
        sleep(1500 * us)
    finally:
        pass
'''

# Item 2 (forced deferral): the edge comes from the FPGA (a 200 us pulse on LA13: its falling edge), not from the end of
# one of the MCU's frames, so it can land while the MCU's chip select is low: the LA7 write is planned to start a
# couple of us before it (j, tuned run by run from the last run's edge - LA7 issue offset), and a 3-byte frame at the
# link's /64 holds the chip select low for about 6 us. With the edge from the MCU's own frame (the old item 2), the
# replay starts ~0.1 us after that frame ends and no other frame can start that soon: 0 of 1000 deferred.
P_ITEM2 = '''def f(bp, j=0 * us):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
        bp.gpio(7).low()
    with fault_set("e", when=falling(13), duration=1 * ms):
        bp.gpio(6).low()
    try:
        sleep(2 * ms)
        bp.gpio(13).pulse(200 * us)
        sleep(200 * us + j)
        bp.gpio(7).high()
        sleep(100 * us)
        bp.gpio(7).low()
        sleep(1500 * us)
    finally:
        pass
'''
ITEM2_LA7_LINE = 12              # the bp.gpio(7).high() line of P_ITEM2
ITEM2_TARGET_US = 2.5            # aim the edge this far after the LA7 write's issue (inside its chip-select-low time)

P_ITEM3 = '''def f(bp, j=0 * us):
    with setup():
        bp.gpio(13).high()
        bp.gpio(6).high()
    with fault_set("x", until=falling(13)):
        bp.gpio(6).low()
    try:
        sleep(500 * us)
        fault_on("x")
        sleep(1 * ms + j)
        bp.gpio(13).low()
        sleep(1 * ms)
    finally:
        pass
'''

# the edge never comes: LA13 stays low
P_NOEDGE = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with fault_set("e", when=rising(13), duration=1 * ms):
        bp.gpio(6).low()
    try:
        sleep(3 * ms)
    finally:
        pass
'''

P_PLAIN = '''def f(bp):
    with setup():
        bp.gpio(6).low()
    try:
        bp.gpio(6).high()
        sleep(1 * ms)
        bp.gpio(6).low()
        sleep(500 * us)
    finally:
        pass
'''

R_BODY = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with fault_set("e", when=rising(13), duration=1 * ms):
        bp.gpio(6).low()
    try:
        sleep(1 * ms)
        bp.gpio(7).high()
        sleep(1 * ms)
    finally:
        pass
'''

R_WAIT = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with fault_set("e", when=rising(13), duration=1 * ms):
        bp.gpio(6).low()
    try:
        bp.wait_for(rising(7), timeout=2 * ms)
        sleep(1 * ms)
    finally:
        pass
'''

R_TWO = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
        bp.gpio(7).high()
    with fault_set("a", when=rising(13)):
        bp.gpio(6).low()
    with fault_set("b", until=falling(13)):
        bp.gpio(7).low()
    try:
        sleep(1 * ms)
    finally:
        pass
'''

PROGRAMS = {"item6": P_ITEM6, "item1": P_ITEM1, "item2": P_ITEM2, "item3": P_ITEM3, "noedge": P_NOEDGE, "plain": P_PLAIN,
            "r_hard": R_BODY, "r_wait": R_WAIT, "r_start_on": R_BODY, "r_two": R_TWO, "r_gateware": P_ITEM1}

# run options per program (the capture option is added by the items that read a capture)
OPTIONS = {"r_hard": {"require": "hard"}, "r_start_on": {"start_on": {"la": "LA7", "edge": "rising"}},
           "item2": {}}

CAP = {"la": [13, 6, 7], "rate_hz": 12000000, "pre_us": 100, "post_us": 2000}
CAP5 = {"la": [13, 6], "rate_hz": 12000000, "pre_us": 100, "post_us": 2000}


# ---- helpers -----------------------------------------------------------------------------------------

# LA captures at half the replay clock. Allow one sample of quantization.
EDGE_US = 32 / 24
FRAME_US = 40 / 24
SAMPLE_US = 1e6 / CAP["rate_hz"]
TS_US = 0.2
EDGE_LIMIT = f"{EDGE_US:.3f} ± {SAMPLE_US:.3f} us"


def stats(v, unit="us"):
    if not v:
        return "no data"
    s = sorted(v)
    n = len(s)

    def q(p):
        return s[min(n - 1, int(round(p * (n - 1))))]
    return f"n={n} min {s[0]:.3f} p50 {q(0.5):.3f} p99 {q(0.99):.3f} max {s[-1]:.3f} {unit}"


def fsets(res):
    return {f["name"]: f for f in (res or {}).get("fault_sets") or []}


def show(res, name):
    print("   status", res.get("status"), "faults", [(f.get("cat"), str(f.get("message") or f.get("msg"))[:100]) for f in res.get("faults") or []])
    print("   fault_sets", json.dumps(res.get("fault_sets")))


def check_refusal(name, exc, code, words):
    text = f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc} {getattr(exc, 'values', '')}"
    print("   ", name, "->", text[:300])
    check(exc is not None and getattr(exc, "code", "") == code, f"4: {name} refused with {code} (got {getattr(exc, 'code', None)})")
    if words:
        check(all(w in text for w in words), f"4: {name} names {words}")


class Ctx:
    """Pod access: the raw sequence wire, run + capture read-back."""

    def __init__(self, bp, w):
        self.bp, self.w = bp, w
        self.loaded = None

    def run(self, name, args=None, capture=None, timeout_s=10):
        """-> (result dict, SequenceCapture or None, exception). A refusal comes back as the exception."""
        if REPLAY:
            p = os.path.join(REPLAY, name + ".json")
            d = json.load(open(p))
            if "error" in d:
                class E(Exception):
                    code = d["error"].get("code", "")
                    values = d["error"]
                return None, None, E(d["error"].get("msg", ""))
            return d, None, None
        opts = dict(OPTIONS.get(name, {}))
        if capture:
            opts["capture"] = capture
        try:
            if self.loaded != name:
                self.loaded = None
                self.w.compile(PROGRAMS[name])
                self.loaded = name
            res = self.w.run(args or {}, async_=False, timeout_s=timeout_s, options=opts or None)
        except Exception as exc:   # noqa: BLE001
            return None, None, exc
        cap = None
        if capture:
            cap = self.read_capture(res)
        return res, cap, None

    def read_capture(self, res):
        from embeddedci.benchpod.capture import read_run_capture
        from embeddedci.benchpod.sequences.measure import SequenceCapture
        cd = res.get("capture")
        if not isinstance(cd, dict):
            return None
        cap = SequenceCapture.from_json(cd)
        fp = (res.get("timing") or {}).get("fpga") or {}
        if fp.get("ppm") is not None:
            cap.ppm = float(fp["ppm"])
        if not cap.kept or cap.la_samples <= 0:
            return cap
        cc = read_run_capture(self.bp._transport, self.bp.capabilities, adc_samples=0, la_samples=cap.la_samples,
                              la_rate_hz=cap.la_rate_hz)
        cap.set_traces(cc.la, None)
        return cap


def first(edges, lo=-1e9):
    """The first (time, level) of a la_edges list at or after lo (seconds), else None."""
    return next((e for e in edges if e[0] >= lo), None)


def sw_list(res, name="e"):
    return (fsets(res).get(name) or {}).get("switches") or []


def edge_times(cap, rise_pin, rise_kind, drive_pin, drive_kind, lo_s):
    """-> (t_src, t_drive_first, t_drive_next) in seconds since t0 for one run, any None when absent."""
    src = first(cap.la_edges(rise_pin, rise_kind), lo_s)
    if src is None:
        return None, None, None
    dr = first(cap.la_edges(drive_pin, drive_kind), src[0] - 2e-6)
    nxt = None
    if dr is not None:
        other = "rising" if drive_kind == "falling" else "falling"
        nxt = first(cap.la_edges(drive_pin, other), dr[0] + 1e-9)
    return src[0], (dr[0] if dr else None), (nxt[0] if nxt else None)


# ---- items 1 and 2 -----------------------------------------------------------------------------------

def edge_runs(ctx, item, name, jspan_us, n):
    """N runs of item 1 or 2. -> dict of lists."""
    st = {"bad": [], "lat": [], "terr": [], "dur": [], "deferred": 0, "lat_def": [], "terr_def": [], "runs": 0,
          "cap_bad": 0, "timing_faults": 0}
    t_start = time.time()
    src_kind = "falling" if item == "2" else "rising"
    j2 = 0.0                       # item 2: the LA7 write's shift, us (tuned from each run)
    st["offs"] = []
    for k in range(n):
        if item == "2":
            j_us = j2 + ((k * 7919) % 7) / 2.0 - 1.5     # a dither of -1.5 .. +1.5 us around the tuned shift
        else:
            j_us = ((k * 7919) % 1000) / 1000.0 * jspan_us
        res, cap, exc = ctx.run(name, {"j": j_us / 1e6}, capture=CAP)
        st["runs"] += 1
        if exc:
            st["bad"].append((k, f"ran: {type(exc).__name__} {getattr(exc, 'code', '')} {str(exc)[:200]}"))
            if len(st["bad"]) >= 5:
                break
            continue
        if k == 0:
            show(res, item)
        probs = []
        hard_faults = [f for f in res.get("faults") or [] if f.get("cat") != "timing"]    # timing = a warning, run still ok
        st["timing_faults"] += len(res.get("faults") or []) - len(hard_faults)
        if res.get("status") != "done" or hard_faults:
            probs.append(f"status {res.get('status')} faults {hard_faults}")
        sw = sw_list(res)
        if len(sw) != 2 or sw[0].get("on") is not True or sw[0].get("source") != "when" or sw[1].get("on") is not False \
                or sw[1].get("source") != "duration":
            probs.append(f"switches {[(w.get('on'), w.get('source')) for w in sw]}")
        if len(sw) == 2:
            delta = float(sw[1]["t_us"]) - float(sw[0]["t_us"])
            if sw[1].get("level") != "hard" or abs(delta - 1000) > TS_US:
                probs.append(f"restore expected hard at +1000 ± {TS_US} us, got {sw[1]} (+{delta:.3f} us)")
        deferred = bool(sw and sw[0].get("deferred"))
        if item == "2" and sw:   # the edge (switch t_us) after the LA7 write's issue: retune the shift
            s7 = next((x for x in res.get("steps") or [] if x.get("line") == ITEM2_LA7_LINE and "issued_us" in x), None)
            if s7 is not None:
                off = float(sw[0]["t_us"]) - float(s7["issued_us"])
                st["offs"].append(off)
                j2 = max(-150.0, min(150.0, j_us + off - ITEM2_TARGET_US))
            elif k == 0:
                print("   item 2: no LA7 step (line %d) with issued_us in the result: the shift stays 0" % ITEM2_LA7_LINE)
        if sw:
            if sw[0].get("edge") is not True:
                probs.append(f"edge {sw[0].get('edge')}")
            want_level = "bounded" if deferred else "hard"
            if sw[0].get("level") != want_level:
                probs.append(f"level {sw[0].get('level')} (deferred {deferred}: want {want_level})")
            if item in ("1", "6") and deferred:
                probs.append("deferred true (nothing else uses the link)")
        if deferred:
            st["deferred"] += 1
        if cap is None and not REPLAY:
            probs.append("missing LA capture")
        if cap is not None:
            if not cap.has_la or cap.error:
                st["cap_bad"] += 1
                probs.append(f"capture: error {cap.error} read_error {cap.read_error}")
            else:
                t13, t6f, t6r = edge_times(cap, 13, src_kind, 6, "falling", 0.5e-3)
                if t13 is None or t6f is None:
                    probs.append(f"capture misses edges: LA13 rise {t13}, LA6 fall {t6f}")
                else:
                    lat = (t6f - t13) * 1e6
                    (st["lat_def"] if deferred else st["lat"]).append(lat)
                    if sw:
                        terr = float(sw[0]["t_us"]) - t13 * 1e6
                        (st["terr_def"] if deferred else st["terr"]).append(terr)
                        if abs(terr) > TS_US:
                            probs.append(f"t_us {sw[0]['t_us']} vs LA13 rise {t13 * 1e6:.3f}: {terr:+.3f} us")
                    if deferred:
                        if not -0.2 < lat < 50:
                            probs.append(f"deferred: LA6 fall {lat:.3f} us after the LA13 rise (want a few us)")
                    elif abs(lat - EDGE_US) > SAMPLE_US:
                        probs.append(f"LA6 fall {lat:.3f} us after the LA13 rise (want {EDGE_LIMIT})")
                    if t6r is None:
                        probs.append("LA6 never rose again")
                    else:
                        d = (t6r - t6f) * 1e6
                        st["dur"].append(d)
                        # the duration counts from the edge, not from the switch: a deferred run switches on `lat` us
                        # after the edge, so its low time is shorter by that deferral (by design)
                        shorten = lat if deferred else 0.0
                        if abs(d - (1000 - shorten)) > 20:
                            probs.append(f"LA6 low for {d:.1f} us (want {1000 - shorten:.1f}: 1000 us from the edge, minus "
                                         f"the {shorten:.1f} us deferral, +-20)")
                        if item == "6":
                            _, t7f, t7r = edge_times(cap, 13, "rising", 7, "falling", 0.5e-3)
                            if t7f is None or t7r is None:
                                probs.append("missing LA7 transition")
                            else:
                                for name_, sep in (("on", t7f - t6f), ("restore", t6r - t7r)):
                                    if abs(sep * 1e6 - FRAME_US) > SAMPLE_US:
                                        probs.append(f"{name_} frame spacing {sep * 1e6:.3f} us")
                                if abs((t7r - t13) * 1e6 - 1000 - EDGE_US) > TS_US + SAMPLE_US:
                                    probs.append("LA7 restore outside the timed replay window")
        if probs:
            st["bad"].append((k, "; ".join(probs)))
        if (k + 1) % 100 == 0:
            print(f"   ... {k + 1}/{n} runs, {len(st['bad'])} bad, {st['deferred']} deferred, {time.time() - t_start:.0f} s")
    return st


def report_edge(item, st, expect_defer):
    n = st["runs"]
    if st["timing_faults"]:
        print(f"   {st['timing_faults']} timing warnings in {n} runs (a bounded step later than its bound: expected when steps meet the edge; not a failure)")
    for k, msg in st["bad"][:8]:
        print(f"   run {k}: {msg}")
    check(not st["bad"], f"{item}: {n} runs, {len(st['bad'])} with a wrong field, timestamp or latency (switch edge true/level/deferred, t_us within {TS_US} us, LA6 fall {EDGE_LIMIT}, off at +1 ms +-20 us)")
    if REPLAY:
        return
    print(f"   LA6 fall - LA13 rise (not deferred): {stats(st['lat'])}")
    print(f"   switch t_us - LA13 rise (not deferred): {stats(st['terr'])}")
    print(f"   LA6 low time: {stats(st['dur'])}")
    if st["lat"]:
        check(all(abs(x - EDGE_US) <= SAMPLE_US for x in st["lat"]), f"{item}: LA6 fall {EDGE_LIMIT} after the LA13 edge on every not-deferred run (max {max(st['lat']):.3f} us)")
        check(max(abs(x) for x in st["terr"]) <= TS_US, f"{item}: switch t_us within {TS_US} us of the LA13 edge on every not-deferred run (max {max(abs(x) for x in st['terr']):.3f} us)")
    elif not (expect_defer and st["lat_def"]):
        check(False, f"{item}: no run gave an LA13 edge and an LA6 fall in the capture")
    if st["cap_bad"]:
        check(False, f"{item}: {st['cap_bad']} captures failed or were incomplete")
    if expect_defer:
        rate = 100.0 * st["deferred"] / max(1, n)
        print(f"   deferred: {st['deferred']}/{n} runs ({rate:.1f} %)")
        print(f"   LA6 fall - LA13 rise (deferred): {stats(st['lat_def'])}")
        print(f"   switch t_us - LA13 rise (deferred): {stats(st['terr_def'])}")
        if st.get("offs"):
            print(f"   edge - LA7 write issue (the tuned offset, target {ITEM2_TARGET_US} us): {stats(st['offs'])}")
        check(st["deferred"] * 2 > n, f"{item}: most runs deferred ({st['deferred']} of {n}; if few, look at the offsets above: the LA7 frame's chip select must be low at the edge)")
        if st["terr_def"]:
            check(max(abs(x) for x in st["terr_def"]) <= TS_US, f"{item}: deferred switches keep the edge's t_us within {TS_US} us (max {max(abs(x) for x in st['terr_def']):.3f} us)")
        if st["lat_def"]:
            print(f"   deferred LA6 fall later than the typical: median {sorted(st['lat_def'])[len(st['lat_def']) // 2]:.3f} us vs not-deferred {sorted(st['lat'])[len(st['lat']) // 2] if st['lat'] else float('nan'):.3f} us")


# ---- item 3 ------------------------------------------------------------------------------------------

def item3(ctx, n):
    st = {"bad": [], "lat": [], "terr": [], "runs": 0, "cap_bad": 0}
    for k in range(n):
        j_us = ((k * 7919) % 1000) / 1000.0 * 9.6
        res, cap, exc = ctx.run("item3", {"j": j_us / 1e6}, capture=CAP)
        st["runs"] += 1
        if exc:
            st["bad"].append((k, f"ran: {type(exc).__name__} {getattr(exc, 'code', '')} {str(exc)[:200]}"))
            if len(st["bad"]) >= 5:
                break
            continue
        if k == 0:
            show(res, "3")
        probs = []
        if res.get("status") != "done" or res.get("faults"):
            probs.append(f"status {res.get('status')} faults {res.get('faults')}")
        sw = sw_list(res, "x")
        if len(sw) != 2 or not sw[0].get("on") or sw[0].get("source") != "step" or sw[1].get("on") is not False \
                or sw[1].get("source") != "until":
            probs.append(f"switches {[(w.get('on'), w.get('source')) for w in sw]}")
        elif sw[1].get("edge") is not True or sw[1].get("level") not in ("hard", "bounded"):
            probs.append(f"off switch edge {sw[1].get('edge')} level {sw[1].get('level')}")
        if cap is None and not REPLAY:
            probs.append("missing LA capture")
        if cap is not None:
            if not cap.has_la or cap.error:
                st["cap_bad"] += 1
                probs.append(f"capture: error {cap.error} read_error {cap.read_error}")
            else:
                t13, t6r, _ = edge_times(cap, 13, "falling", 6, "rising", 0.5e-3)
                if t13 is None or t6r is None:
                    probs.append(f"capture misses edges: LA13 fall {t13}, LA6 rise {t6r}")
                else:
                    lat = (t6r - t13) * 1e6
                    st["lat"].append(lat)
                    if abs(lat - EDGE_US) > SAMPLE_US:
                        probs.append(f"LA6 rise {lat:.3f} us after the LA13 fall (want {EDGE_LIMIT})")
                    if len(sw) == 2:
                        terr = float(sw[1]["t_us"]) - t13 * 1e6
                        st["terr"].append(terr)
                        if abs(terr) > TS_US:
                            probs.append(f"t_us {sw[1]['t_us']} vs LA13 fall {t13 * 1e6:.3f}: {terr:+.3f} us")
        if probs:
            st["bad"].append((k, "; ".join(probs)))
    for k, msg in st["bad"][:8]:
        print(f"   run {k}: {msg}")
    check(not st["bad"], f"3: {st['runs']} runs, {len(st['bad'])} wrong (on by step, off by until with edge true, LA6 rise {EDGE_LIMIT}, t_us within {TS_US} us)")
    if not REPLAY:
        print(f"   LA6 rise - LA13 fall: {stats(st['lat'])}")
        print(f"   switch t_us - LA13 fall: {stats(st['terr'])}")
        check(bool(st["lat"]), "3: captures gave the edges")


# ---- main --------------------------------------------------------------------------------------------

def main():
    if DUMP:
        os.makedirs(DUMP, exist_ok=True)
        for n, s in PROGRAMS.items():
            open(os.path.join(DUMP, n + ".py"), "w").write(s)
        for n in PROGRAMS:      # the run request's options + args as a replay takes them
            ro = dict(OPTIONS.get(n, {}))
            if n in ("item1", "item2", "item3", "item6"):
                ro["args"] = {"j": 4.2e-6}
            open(os.path.join(DUMP, n + ".run"), "w").write(json.dumps(ro))
        print("dumped", len(PROGRAMS), "programs to", DUMP)
        return 0
    bp = w = ctx = c = None
    if not REPLAY:
        from embeddedci.benchpod import BenchPod
        from embeddedci.benchpod.sequences.wire import SequenceWire
        bp = BenchPod(CONN)
        w = SequenceWire(bp)
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        gw = raw.get("gateware") or raw.get("gateware_version")
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"), "gateware", gw)
        check((raw.get("features_rev") or 0) >= 39, "features_rev has the edge build (39)")
        if want("4g"):
            check(gw is not None and int(gw) < 71, f"4g: this pod runs gateware before v71 (it runs {gw})")
        elif gw is not None and int(gw) < 71:
            check(False, f"the pod runs gateware {gw}: edge sets need v71 (use --only=4g for the old-gateware refusal)")
        c = bp.command
        ctx = Ctx(bp, w)
    else:
        ctx = Ctx(None, None)
    try:
        def reset():
            if bp:
                for p in (13, 6, 7):
                    bp.release_gpio(p)
                ctx.loaded = None

        if want(1):
            print(f"1: when=rising(13), LA6 low for 1 ms, {RUNS} runs, LA13 rise at 2 ms + 0..9.6 us, capture LA13/LA6/LA7 at 12 MS/s")
            reset()
            report_edge("1", edge_runs(ctx, "1", "item1", 9.6, RUNS), False)

        if want(6):
            print(f"6: LA6 and LA7 switched then restored, {RUNS} runs")
            reset()
            report_edge("6", edge_runs(ctx, "6", "item6", 9.6, RUNS), False)

        if want(2):
            print(f"2: falling edge during a phase-adjusted LA7 write, {RUNS} runs")
            reset()
            report_edge("2", edge_runs(ctx, "2", "item2", 100.0, RUNS), True)

        if want(3):
            n3 = min(RUNS, 100)
            print(f"3: until=falling(13) after fault_on, {n3} runs")
            reset()
            item3(ctx, n3)

        if want(4):
            print("4: refusals (nothing runs on the pod)")
            reset()
            for n, code, words in (("r_hard", "BP0110", ["latch_in_use"]), ("r_wait", "BP0113", ["latch_in_use"]),
                                   ("r_start_on", "BP0113", ["latch_in_use"]), ("r_two", "BP0116", ["latch_in_use"])):
                res, _, exc = ctx.run(n)
                if exc is None:
                    check(False, f"4: {n} was accepted (should be {code}); status {res.get('status') if res else None}")
                else:
                    check_refusal(n, exc, code, words)

        if want("4g"):
            print("4g: an edge set on gateware v70 (the pod must run v70)")
            reset()
            res, _, exc = ctx.run("r_gateware")
            if exc is None:
                check(False, "4g: the edge set was accepted (should be BP0116 reason gateware: is the pod on v70?)")
            else:
                check_refusal("r_gateware", exc, "BP0116", ["gateware"])

        if want(5):
            print("5: BUSY handed back after a run with an edge set")
            reset()
            res, cap, exc = ctx.run("item1", {"j": 0.0}, capture=CAP5)
            if exc:
                check(False, f"5a: ran: {type(exc).__name__} {str(exc)[:300]}")
            else:
                sw = sw_list(res)
                check(res.get("status") == "done" and len(sw) == 2, f"5a: run done with the edge set's 2 switches ({res.get('status')}, {len(sw)})")
                pinchk(cap is not None and cap.has_la and not cap.error, f"5a: the run's capture read back ({cap.error if cap else None} {cap.read_error if cap else ''})")
                if bp:
                    try:
                        lc = bp.capture_la(4096, sample_rate_hz=12e6)
                        check(len(lc.words) >= 4096, f"5a: capture_la right after the run works ({len(lc.words)} samples)")
                    except Exception as e:   # noqa: BLE001
                        check(False, f"5a: capture_la right after the run: {type(e).__name__} {str(e)[:200]}")
            print("5b: the edge never comes")
            reset()
            res, cap, exc = ctx.run("noedge", capture=CAP5)
            if exc:
                check(False, f"5b: ran: {type(exc).__name__} {str(exc)[:300]}")
            else:
                show(res, "5b")
                fs = fsets(res).get("e") or {}
                check(res.get("status") == "done" and not res.get("faults") and not (fs.get("switches") or []) and fs.get("switch_count", 0) == 0,
                      "5b: run done, no switch, no fault")
                if bp:
                    try:
                        lc = bp.capture_la(4096, sample_rate_hz=12e6)
                        check(len(lc.words) >= 4096, f"5b: capture_la after the no-edge run works (latch off: BUSY is back; {len(lc.words)} samples)")
                    except Exception as e:   # noqa: BLE001
                        check(False, f"5b: capture_la after the no-edge run: {type(e).__name__} {str(e)[:200]}")
                    res2, cap2, exc2 = ctx.run("plain", capture=CAP5)
                    if exc2:
                        check(False, f"5b: a plain captured run afterwards: {type(exc2).__name__} {str(exc2)[:200]}")
                    else:
                        check(res2.get("status") == "done" and cap2 is not None and cap2.has_la and not cap2.error,
                              f"5b: a plain captured run afterwards works (status {res2.get('status')}, capture error {cap2.error if cap2 else None})")
    finally:
        if bp:
            for fn in (lambda: bp.dac_stop(), lambda: bp.release_gpio(13, 6, 7), lambda: c({"cmd": "can_stop"})):
                try:
                    fn()
                except Exception as exc:   # noqa: BLE001
                    print("cleanup:", str(exc)[:100])
            bp.close()
    print("SOME FAILED" if fails else "ALL PASS")
    for f in fails:
        print("  - " + f)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
