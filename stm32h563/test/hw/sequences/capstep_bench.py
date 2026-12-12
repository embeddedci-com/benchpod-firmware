"""Hardware bench of `bp.capture(...)` as a step of a timed sequence, through the raw sequence wire.

Usage: python3 capstep_bench.py [connection] [--only=1,2,3,4,5,6] [--dump=DIR] [--replay=DIR]
Needs exclusive use of the pod while it runs. Run with an SDK that has SequenceWire (embeddedci 4.1 or later).
Wiring: the edge source is the body itself: it drives LA13 and the pod's latch and capture see its own output (a
loopback, as edge_bench.py). Items 1-4 drive LA13 and capture LA13 + LA6: with the process node of the examples
repository wired, LA13 is the node's SPI2 MISO (PB14, an input, 5 V tolerant) and LA6 is PA8 behind 1 kOhm: keep the DUT
powered off (nothing else drives them).
Items 5 and 6 use no LA pin (5: refusals plus one LA13 capture that drives nothing; 6: the cal1 loopback, DAC -> ADC).
Every item runs DUT-free: on a pod with nothing wired, items 1-6 all apply.
--dump=DIR writes the programs (+ .cap for a run option), --replay=DIR reads results saved elsewhere instead of using a
pod: the checks that need the pod's pins, its capture data or its real timing are skipped there.

Items:
  1  No trigger: capture(la=[13, 6], pre=1 ms, post=2 ms) at 10 ms; LA13 high at 10.5 ms, low at 11 ms. window_us
     [9000, 12000]; the capture's start_us within 1 us of 9000; the LA13 pulse in the trace at the steps' effect_us
     (1 sample + 1 us); the trace covers the window.
  2  B8: capture(la=[13, 6], trigger=rising(13), pre=1 ms, post=2 ms, timeout=50 ms) at t0, LA13 high at 20 ms:
     triggered, exact, t_us at the step's effect_us and at the LA13 rise in the trace (1 sample + 1 us), sample within
     1 of (t_us - start_us) * rate, window_us [t_us - 1000, t_us + 2000], the trace ends near t_us + 2000 (stopped).
  3  No edge: as 2 without the rise: stopped at 50 ms, triggered false, no fault, window_us [0, 50000]; with
     require_trigger=True: the run fails with a capture_timeout fault naming require_trigger.
  4  At t0: capture(la=[13], post=1 ms) then LA13 high at t0: the step on time (late < 1 us), window_us [0, 1000], the
     rise in the trace at its effect_us.
  5  Refusals (BP0112): memory (names rate_hz=N; N is accepted and runs), latch_in_use, anchor, one_capture,
     pre_before_t0, engine.
  6  ADC capture step with a DAC stimulus: ramp(0, 1.5, 10 ms) on cal1 from 1 ms, capture(adc="cal1", pre=4 ms,
     post=10 ms) at 5 ms: window_us [1000, 15000], start_us by 1000 (pre grows for the stimulus step), the trace a straight ramp from 1 ms (rms < 20 mV), 0 V before,
     1.5 V plateau after.
Cleanup in finally: LA13/LA6 released, dac_stop, cal1 off, ADC range normal.
Leaves: LA13/LA6 released, DAC off, analog path off.
"""
import json
import math
import os
import re
import sys

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))


def _opt(name, default=None):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--" + name + "=")), default)


DUMP, REPLAY = _opt("dump"), _opt("replay")
ONLY = set(_opt("only").split(",")) if _opt("only") else None

fails = []


def want(n):
    return ONLY is None or str(n) in ONLY


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def hwchk(cond, what):
    """A check of the pod's pins, capture data or real timing: a saved replay has none."""
    if REPLAY:
        print("  skip " + what + " (replay: no pod)")
    else:
        check(cond, what)


def near(a, b, tol):
    return a is not None and b is not None and abs(float(a) - float(b)) <= tol


# ---- programs ----------------------------------------------------------------------------------------

def prog(body, setup="bp.gpio(13).low()", fin="bp.gpio(13).low()"):
    s = "def f(bp):\n"
    if setup:
        s += "    with setup():\n" + "".join("        " + ln + "\n" for ln in setup.split("\n"))
    s += "    try:\n" + "".join("        " + ln + "\n" for ln in body.strip("\n").split("\n"))
    s += "    finally:\n" + "".join("        " + ln + "\n" for ln in fin.split("\n"))
    return s


TRIG = "bp.capture(la=[13, 6], trigger=rising(13), pre=1 * ms, post=2 * ms, timeout=50 * ms{})"
PROGRAMS = {
    "plain": prog("sleep(10 * ms)\nbp.capture(la=[13, 6], pre=1 * ms, post=2 * ms)\nsleep(0.5 * ms)\nbp.gpio(13).high()\n"
                  "sleep(0.5 * ms)\nbp.gpio(13).low()\nsleep(2 * ms)"),
    "trig": prog(TRIG.format("") + "\nsleep(20 * ms)\nbp.gpio(13).high()\nsleep(1 * ms)"),
    "noedge": prog(TRIG.format("") + "\nsleep(20 * ms)"),
    "require": prog(TRIG.format(", require_trigger=True") + "\nsleep(20 * ms)"),
    "att0": prog("bp.capture(la=[13], post=1 * ms)\nbp.gpio(13).high()\nsleep(2 * ms)"),
    "r_memory": prog("bp.capture(la=[13], rate_hz=12_000_000, post=100 * ms)\nsleep(1 * ms)", setup="", fin="pass"),
    "r_latch": prog("bp.capture(la=[13], trigger=rising(13), timeout=10 * ms)\nbp.wait_for(rising(\"LA6\"), timeout=1 * ms)", setup="", fin="pass"),
    "r_anchor": prog("bp.wait_for(rising(\"LA6\"), timeout=1 * ms)\nbp.capture(la=[13])", setup="", fin="pass"),
    "r_one": prog("bp.capture(la=[13])\nsleep(1 * ms)", setup="", fin="pass"),
    "r_pre": prog("sleep(1 * ms)\nbp.capture(la=[13], pre=2 * ms)", setup="", fin="pass"),
    "r_engine": prog("bp.capture(adc=True, post=1 * ms)\nbp.adc_read()", setup="", fin="pass"),
    "dacramp": prog("sleep(1 * ms)\nstimulus(\"cal1\", ramp(0, 1.5, 10 * ms), name=\"ramp\")\nsleep(4 * ms)\n"
                    "bp.capture(adc=\"cal1\", adc_rate_hz=400_000, pre=4 * ms, post=10 * ms)\nsleep(11 * ms)",
                    setup="bp.dac_output(\"cal1\", 0)", fin="stimulus_stop(\"cal1\")"),
}
# the host model (capstep_offline.c): hard=1 the gateware's edge latch; edge=N the latch sees its edge N ticks (4 ns)
# after it is set (the body's LA13 rise at 20 ms)
CFG = {"trig": "hard=1\nedge=5000000\n", "noedge": "hard=1\n", "require": "hard=1\n", "r_latch": "hard=1\n", "r_anchor": "hard=1\n"}
OPTIONS = {"r_one": {"capture": {"la": [6]}}}


# ---- helpers -----------------------------------------------------------------------------------------

def reason_of(exc):
    text = f"{exc} {getattr(exc, 'values', '')}"
    m = re.search(r"cannot run \((\w+)\)", text)
    if m:
        return m.group(1)
    v = getattr(exc, "values", None)
    if isinstance(v, dict):
        return v.get("reason") or (v.get("args") or {}).get("reason") or (v.get("error") or {}).get("reason")
    return None


def check_refusal(tag, name, exc, code, reason=None, words=()):
    text = f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc} {getattr(exc, 'values', '')}"
    print("   ", name, "->", text[:330])
    check(exc is not None and getattr(exc, "code", "") == code, f"{tag}: {name} refused with {code} (got {getattr(exc, 'code', None)})")
    if reason:
        got = reason_of(exc)
        check(got == reason, f"{tag}: {name} reason {reason} (got {got})")
    for wd in words:
        check(wd in text, f"{tag}: {name} names {wd!r}")
    return text


def capj(res):
    return (res or {}).get("capture") or {}


def show(res):
    c = capj(res)
    print("   status", res.get("status"), "faults", [(f.get("cat"), str(f.get("message") or f.get("msg"))[:100]) for f in res.get("faults") or []])
    print("   capture", json.dumps({k: c.get(k) for k in ("step", "window_us", "trigger", "start_us", "la_rate_hz", "la_samples", "la_t0_sample",
                                                         "adc_rate_hz", "adc_samples", "late_ns", "truncated", "error")}))


def ran(tag, res, exc):
    if exc is not None:
        check(False, f"{tag}: ran: {type(exc).__name__} {getattr(exc, 'code', '')} {str(exc)[:300]} {getattr(exc, 'values', '')}")
        return False
    show(res)
    return True


def step_at(res, planned_us):
    """The body step planned at planned_us (us from t0): its dict, else {}."""
    return next((s for s in res.get("steps") or [] if s.get("sec", "body") == "body" and near(s.get("planned_us"), planned_us, 1)), {})


def effect(st):
    return st.get("effect_us", st.get("issued_us"))


def first(edges, lo=-1e9):
    return next((e for e in edges if e[0] >= lo), None)


class Ctx:
    def __init__(self, bp, w):
        self.bp, self.w = bp, w

    def run(self, name, timeout_s=10):
        """-> (result, SequenceCapture or None, exception). A refusal (compile or run) is the exception."""
        if REPLAY:
            d = json.load(open(os.path.join(REPLAY, name + ".json")))
            if "error" in d:
                class E(Exception):
                    code = d["error"].get("code", "")
                    values = d["error"]
                return None, None, E(d["error"].get("msg", ""))
            return d, None, None
        try:
            self.w.compile(PROGRAMS[name])
            res = self.w.run({}, async_=False, timeout_s=timeout_s, options=OPTIONS.get(name))
        except Exception as exc:   # noqa: BLE001
            return None, None, exc
        return res, self.read_capture(res), None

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
        if not cap.kept or (cap.la_samples <= 0 and cap.adc_samples <= 0):
            return cap
        cc = read_run_capture(self.bp._transport, self.bp.capabilities, adc_samples=cap.adc_samples, la_samples=cap.la_samples,
                              adc_rate_hz=cap.adc_rate_hz, la_rate_hz=cap.la_rate_hz)
        cap.set_traces(cc.la, cc.adc)
        return cap

    def idle(self, tag):
        if not self.bp:
            return
        try:
            self.bp.capture_la(1024)
            check(True, f"{tag}: pod idle after the run (a capture works)")
        except Exception as exc:   # noqa: BLE001
            check(False, f"{tag}: pod idle after the run: {type(exc).__name__} {str(exc)[:120]} (latch or capture left busy?)")


def la_span_us(cap):
    """(first, last) sample times of the LA trace, us from t0."""
    n = cap.la_samples
    return cap.la_time(0) * 1e6, cap.la_time(n - 1) * 1e6


def la_period_us(res):
    return 1e6 / (capj(res).get("la_rate_hz") or 1e6)


# ---- items -------------------------------------------------------------------------------------------

def item1(ctx):
    print("1: no trigger: capture(la=[13, 6], pre=1 ms, post=2 ms) at 10 ms; LA13 pulse 10.5..11 ms")
    res, cap, exc = ctx.run("plain")
    if not ran("1", res, exc):
        return
    c = capj(res)
    check(res.get("status") == "done" and not res.get("faults"), "1: run done, no faults")
    check(c.get("step") is not None and c.get("window_us") == [9000, 12000], f"1: step {c.get('step')}, window_us [9000, 12000] ({c.get('window_us')})")
    check(not c.get("error") and c.get("truncated") is False and (c.get("la_samples") or 0) > 0, f"1: kept, no error ({c.get('la_samples')} samples, error {c.get('error')})")
    check("trigger" not in c or c.get("trigger") is None, "1: no trigger object")
    hwchk(near(c.get("start_us"), 9000, 1.0), f"1: start_us within 1 us of 9000 ({c.get('start_us')})")
    hi, lo = step_at(res, 10500), step_at(res, 11000)
    check(bool(hi) and bool(lo), f"1: the LA13 steps at 10.5 / 11 ms in the result ({bool(hi)}, {bool(lo)})")
    hwchk(near(hi.get("late_ns", 0), 0, 1000) and near(lo.get("late_ns", 0), 0, 1000), f"1: the steps on time beside the capture (late_ns {hi.get('late_ns')}, {lo.get('late_ns')})")
    if REPLAY:
        print("  skip 1: the trace checks (replay: no capture data)")
        return
    if cap is None or not cap.la_samples:
        check(False, "1: LA trace read back")
        return
    a, b = la_span_us(cap)
    tol = la_period_us(res) + 1.0
    print(f"   trace {a:.1f} .. {b:.1f} us at {c.get('la_rate_hz')} S/s")
    check(a <= 9000 + tol and b >= 12000 - tol, f"1: the trace covers the window ({a:.1f} .. {b:.1f} us)")
    r = first(cap.la_edges(13, "rising"), 9000e-6)
    f = first(cap.la_edges(13, "falling"), 9000e-6)
    check(r is not None and near(r[0] * 1e6, effect(hi), tol), f"1: LA13 rise in the trace at the step's effect_us {effect(hi)} ({None if r is None else round(r[0] * 1e6, 2)})")
    check(f is not None and near(f[0] * 1e6, effect(lo), tol), f"1: LA13 fall in the trace at {effect(lo)} ({None if f is None else round(f[0] * 1e6, 2)})")
    ctx.idle("1")


def trig_obj(res):
    return capj(res).get("trigger") or {}


def item2(ctx):
    print("2: B8: capture(la=[13, 6], trigger=rising(13), pre=1 ms, post=2 ms, timeout=50 ms) at t0, LA13 high at 20 ms")
    res, cap, exc = ctx.run("trig")
    if not ran("2", res, exc):
        return
    c, tr = capj(res), trig_obj(res)
    check(res.get("status") == "done" and not res.get("faults"), "2: run done, no faults")
    check(tr.get("kind") == "rising" and tr.get("la") == 13 and tr.get("timeout_us") == 50000 and tr.get("triggered") is True,
          f"2: trigger rising LA13, 50 ms, triggered ({tr})")
    check(tr.get("exact") is True, f"2: exact (the FPGA's timestamp) ({tr.get('exact')})")
    tus = tr.get("t_us")
    hi = step_at(res, 20000)
    per = la_period_us(res)
    hwchk(near(tus, effect(hi), per + 1.0), f"2: t_us {tus} at the step's effect_us {effect(hi)} (1 sample + 1 us)")
    want_s = None if tus is None or c.get("start_us") is None else (tus - c["start_us"]) / per
    check(want_s is not None and near(tr.get("sample"), want_s, 1.0), f"2: sample {tr.get('sample')} = (t_us - start_us) * rate ({want_s})")
    w = c.get("window_us") or [None, None]
    check(tus is not None and near(w[0], tus - 1000, 2) and near(w[1], tus + 2000, 2), f"2: window_us [t_us - 1000, t_us + 2000] ({w}, t_us {tus})")
    if REPLAY:
        print("  skip 2: the trace checks (replay: no capture data)")
        return
    if cap is None or not cap.la_samples:
        check(False, "2: LA trace read back")
        return
    a, b = la_span_us(cap)
    print(f"   trace {a:.1f} .. {b:.1f} us at {c.get('la_rate_hz')} S/s")
    r = first(cap.la_edges(13, "rising"), 1000e-6)
    check(r is not None and near(r[0] * 1e6, tus, per + 1.0), f"2: LA13 rise in the trace at t_us ({None if r is None else round(r[0] * 1e6, 2)} vs {tus})")
    check(tus is not None and tus + 2000 - per <= b <= tus + 2300, f"2: stopped at the edge + post: trace ends {b:.0f} us (t_us + 2000 = {None if tus is None else tus + 2000:.0f})")
    check(a <= 50, f"2: the samples start at the step (t0): {a:.1f} us")
    ctx.idle("2")


def item3(ctx):
    print("3: no edge within the timeout (50 ms); then require_trigger=True")
    res, cap, exc = ctx.run("noedge")
    if ran("3", res, exc):
        c, tr = capj(res), trig_obj(res)
        check(res.get("status") == "done" and not res.get("faults"), f"3: no edge is no fault ({res.get('status')}, {res.get('faults')})")
        check(tr.get("triggered") is False and tr.get("t_us") is None and tr.get("sample") is None, f"3: triggered false, t_us/sample null ({tr})")
        check(c.get("window_us") == [0, 50000], f"3: window_us [0, 50000] ({c.get('window_us')})")
        if cap is not None and cap.la_samples:
            a, b = la_span_us(cap)
            hwchk(50000 - la_period_us(res) <= b <= 50300, f"3: stopped at the timeout: trace ends {b:.0f} us")
        ctx.idle("3")
    res, cap, exc = ctx.run("require")
    if ran("3r", res, exc):
        fl = res.get("faults") or []
        text = json.dumps(fl)
        check(res.get("status") != "done" and any(f.get("cat") == "capture_timeout" for f in fl) and "require_trigger" in text,
              f"3r: require_trigger: the run fails with capture_timeout ({res.get('status')}, {text[:200]})")
        check(trig_obj(res).get("triggered") is False, "3r: triggered false")
        ctx.idle("3r")


def item4(ctx):
    print("4: at t0: capture(la=[13], post=1 ms), LA13 high at t0")
    res, cap, exc = ctx.run("att0")
    if not ran("4", res, exc):
        return
    c = capj(res)
    check(res.get("status") == "done" and not res.get("faults"), "4: run done, no faults")
    check(c.get("window_us") == [0, 1000], f"4: window_us [0, 1000] ({c.get('window_us')})")
    hi = step_at(res, 0)
    check(bool(hi), "4: the LA13 step at t0 in the result")
    hwchk(near(hi.get("late_ns", 0), 0, 1000), f"4: the step at t0 on time beside the start write (late_ns {hi.get('late_ns')})")
    if REPLAY:
        print("  skip 4: the trace checks (replay: no capture data)")
        return
    if cap is None or not cap.la_samples:
        check(False, "4: LA trace read back")
        return
    per = la_period_us(res)
    a, b = la_span_us(cap)
    print(f"   trace {a:.1f} .. {b:.1f} us at {c.get('la_rate_hz')} S/s")
    r = first(cap.la_edges(13, "rising"), a * 1e-6)
    check(a <= effect(hi) and r is not None and near(r[0] * 1e6, effect(hi), per + 1.0),
          f"4: the trace starts before the step and has its rise at {effect(hi)} ({a:.1f}, {None if r is None else round(r[0] * 1e6, 2)})")
    check(b >= 1000 - per, f"4: the trace covers post ({b:.0f} us)")
    ctx.idle("4")


def item5(ctx):
    print("5: refusals (BP0112), nothing moves")
    for n, reason, words in (("r_memory", "memory", ["rate_hz="]), ("r_latch", "latch_in_use", []), ("r_anchor", "anchor", []),
                             ("r_one", "one_capture", []), ("r_pre", "pre_before_t0", []), ("r_engine", "engine", [])):
        res, _, exc = ctx.run(n)
        if exc is None:
            check(False, f"5: {n} was accepted (should be BP0112 {reason}); status {res.get('status') if res else None}")
            continue
        text = check_refusal("5", n, exc, "BP0112", reason, words)
        if n == "r_memory":
            m = re.search(r"rate_hz=([0-9_]+)", text)
            fit = int(m.group(1).replace("_", "")) if m else 0
            check(fit > 1000, f"5: the memory refusal names a rate ({fit})")
            if fit > 1000:
                PROGRAMS["memfit"] = PROGRAMS["r_memory"].replace("12_000_000", str(fit))
                if REPLAY and not os.path.exists(os.path.join(REPLAY, "memfit.json")):
                    print("  skip 5: the named rate runs (replay: no memfit results)")
                    continue
                res2, _, exc2 = ctx.run("memfit")
                if ran("5", res2, exc2):
                    c = capj(res2)
                    check(res2.get("status") == "done" and not c.get("error") and c.get("la_rate_hz") is not None and c["la_rate_hz"] <= fit,
                          f"5: rate_hz={fit} runs ({res2.get('status')}, la_rate_hz {c.get('la_rate_hz')}, error {c.get('error')})")
                    ctx.idle("5")


def item6(ctx):
    print("6: ADC capture step with a DAC stimulus: ramp 0 -> 1.5 V in 10 ms on cal1 from 1 ms, capture(adc=cal1) at 5 ms, pre 4, post 10 ms")
    if ctx.bp:
        ctx.bp.dac_output("cal1", volts=0)
    res, cap, exc = ctx.run("dacramp")
    if not ran("6", res, exc):
        return
    c = capj(res)
    st = (res.get("stimuli") or [{}])[0]
    check(res.get("status") == "done" and not res.get("faults"), "6: run done, no faults")
    check(st.get("stopped") == "end" and near(st.get("last"), 1.5, 1e-3), f"6: the stimulus ended (stopped {st.get('stopped')}, last {st.get('last')})")
    check(c.get("window_us") == [1000, 15000] and (c.get("adc_samples") or 0) > 4000 and not c.get("error"),
          f"6: window_us [1000, 15000], {c.get('adc_samples')} ADC samples, error {c.get('error')}")
    start = st.get("start_us")
    # its start write goes before the stimulus's step at 1 ms (pre grows by the room it needs: 949 us on the host model)
    check(c.get("start_us") is not None and 800 <= c["start_us"] <= 1001, f"6: the capture starts by 1000 us ({c.get('start_us')})")
    if REPLAY:
        print("  skip 6: the trace checks (replay: no capture data)")
        return
    if cap is None or not cap.has_adc:
        check(False, "6: ADC trace read back")
        return
    ts = [cap.adc_time(i) * 1e6 for i in range(len(cap.adc.volts))]
    vs = list(cap.adc.volts)
    print(f"   trace: {len(vs)} samples, {ts[0]:.0f} .. {ts[-1]:.0f} us, min {min(vs):.3f} max {max(vs):.3f} V; stimulus start_us {start}")

    def cross(level):
        for i in range(1, len(vs)):
            if vs[i - 1] < level <= vs[i]:
                return ts[i - 1] + (ts[i] - ts[i - 1]) * (level - vs[i - 1]) / (vs[i] - vs[i - 1])
        return None
    ta, tb = cross(0.15), cross(1.35)
    check(ta is not None and tb is not None, "6: the trace crosses 0.15 V and 1.35 V")
    if ta is None or tb is None:
        return
    slope = 1.2 / (tb - ta)
    s0, dur = ta - 0.15 / slope, 1.5 / slope
    sel = [(t, v) for t, v in zip(ts, vs) if ta <= t <= tb]
    rms = math.sqrt(sum((v - (0.15 + slope * (t - ta))) ** 2 for t, v in sel) / max(1, len(sel)))
    pre = [v for t, v in zip(ts, vs) if t < s0 - 100]
    plat = [v for t, v in zip(ts, vs) if t > s0 + dur + 300]
    check(near(dur, 10000, 300) and rms < 0.020, f"6: a straight 10 ms ramp ({dur:.0f} us, rms {rms * 1000:.1f} mV)")
    check(near(s0, start, 200), f"6: it starts at the stimulus's start_us ({s0:.0f} vs {start})")
    check(not pre or max(abs(v) for v in pre) < 0.040, f"6: 0 V before the ramp ({len(pre)} samples)")
    check(len(plat) > 10 and near(sum(plat) / len(plat), 1.5, 0.030), f"6: 1.5 V plateau after it (mean {sum(plat) / max(1, len(plat)):.3f})")
    ctx.idle("6")


# ---- running -----------------------------------------------------------------------------------------

def main():
    if DUMP:
        os.makedirs(DUMP, exist_ok=True)
        for n, s in PROGRAMS.items():
            open(os.path.join(DUMP, n + ".py"), "w").write(s)
            open(os.path.join(DUMP, n + ".cfg"), "w").write(CFG.get(n, ""))
            if "capture" in OPTIONS.get(n, {}):
                open(os.path.join(DUMP, n + ".cap"), "w").write(json.dumps(OPTIONS[n]["capture"]))
        print("dumped", len(PROGRAMS), "programs to", DUMP)
        return 0
    bp = w = None
    if not REPLAY:
        from embeddedci.benchpod import BenchPod
        from embeddedci.benchpod.sequences.wire import SequenceWire
        bp = BenchPod(CONN)
        w = SequenceWire(bp)
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"), "gateware", raw.get("gateware") or raw.get("gateware_version"))
        check((raw.get("features_rev") or 0) >= 44, "features_rev 44 (main's timeline + the capture step at 42)")
    ctx = Ctx(bp, w)
    try:
        for n, fn in ((1, item1), (2, item2), (3, item3), (4, item4), (5, item5), (6, item6)):
            if want(n):
                fn(ctx)
    finally:
        if bp:
            for fn in (lambda: bp.release_gpio(13), lambda: bp.release_gpio(6), lambda: bp.dac_stop(),
                       lambda: bp.adc_range("normal"), lambda: bp.dac_output("off")):
                try:
                    fn()
                except Exception as exc:   # noqa: BLE001
                    print("cleanup:", str(exc)[:100])
            bp.close()
            print("NOTE: leave the pod this way: LA13/LA6 released, DAC stopped and outputs off, ADC range normal; no DUT power, sensors or pulls used.")
    print("SOME FAILED:" if fails else "ALL PASS", *fails, sep="\n  " if fails else " ")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
