"""Hardware bench of `stimulus(...)` on a DAC output, through the raw sequence wire.

Usage: python3 dacstim_bench.py [connection] [--only=1,2,3] [--repeat=N] [--dump=DIR] [--replay=DIR]
Needs exclusive use of the pod while it runs. Wiring: nothing on the pins; the cal1 loopback (5 V DAC stage -> the pod's
own ADC) carries every measurement. No DUT power, no LA pins, no sensors. The 12v output is routed (at 0 V) for the
low-range refusal of item 7 and left off; the 5v output is routed (at 0 V) for the "not routed" refusal.
Run with an SDK that has SequenceWire (embeddedci 4.1 or later).
--dump=DIR writes the programs plus their capture option (.cap), --replay=DIR reads results saved elsewhere instead of using a
pod: the checks that need the pod's analog side are skipped there.

Why the readbacks look the way they do: the pod answers BP0105 to every command while a run is active, so the level is
read two ways. In the body: bp.adc_read("cal1") at times (a step of the result: data.value, in volts, at effect_us).
After the run: bp.adc_read("cal1") from the host (the DAC holds the level it ended on). An ADC capture of the run
(run option capture {adc: cal1}) cannot share the run with an adc_read step (BP0112 engine), so item 1 has both.

Items:
  1  cal1 at 0 V, stimulus("cal1", ramp(0, 1.5, 10 ms)) started at 1 ms; adc_read at 2/5/8/12 ms after its start: within
     30 mV of the ramp and rising, 1.5 V held at 12 ms; result: start_us vs the planned 1000 us, stop_us, end_late_us, dac
     {rate_hz, samples, program_samples}, last 1.5, stopped "end"; after the run 1.5 V held, twice 20 ms apart. Then the
     same ramp with the run's ADC capture (cal1, 400 kS/s): the trace is a clean ramp (slope, linear fit, no overshoot),
     its start is at the step's planned time and at the result's start_us, end plateau 1.5 V.
  2  sine(2, 1, 1 ms) repeat=True, rate=100_000 (100 samples) stopped by stimulus_stop at 3.37 ms (mid period): stopped
     "step", last = 2 + sin(phase) at the stop, the level held (adc_read in the body 1 ms and 3 ms after the stop, from the
     host after the run: equal to last, a second read 20 ms and a third 60 ms later the same: the waveform does not wrap/restart).
     Then the body ends while it plays: stopped "run_end", the level holds.
  3  bp.dac_stop() at 4 ms of the ramp: stopped "dac_stop"; the level afterwards is what a plain dac_stop does (a host
     dac_output(cal1, same level) + dac_stop is the reference).
  4  Resolution refusals (BP0117 resolution): ramp(0, 1, 5 us), a 10 s ramp (names the longest program), a repeating 5 s
     pass, a 1 kHz sine with rate=5_000. A 2.5 s ramp (the slowest rate that fits) is accepted and runs.
  5  Second DAC stimulus (compile: BP0117 engine_busy); a generate left playing on cal1 before the run (prepare:
     engine_busy), then dac_stop and the same program runs.
  6  BP0114 dac_path for dac_output / analog_path / adc_range after the stimulus, and max_duration on the DAC; the
     same dac_output in finally is allowed and the level it sets holds after the run.
  7  Not routed (5v routed, stimulus on cal1: BP0117 target, "not routed"); the low range rule on 12v (adc_range low,
     stimulus on 12v: BP0117 target naming the low range).
  8  After every run a capture works (no busy: nothing left running); after the last, dac_output works and a
     generate plays and stops.
Cleanup in finally: dac_stop, adc_range normal, 12v/5v/cal1 output off. No pins are used, so none are released.
Leaves: DAC off, ADC range normal, analog path off.
"""
import json
import math
import os
import re
import sys
import time

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))


def _opt(name, default=None):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--" + name + "=")), default)


DUMP, REPLAY = _opt("dump"), _opt("replay")
FAKECLK = "--fakeclock" in sys.argv      # replay: the saved results' clock is exact enough for the timing checks
ONLY = set(_opt("only").split(",")) if _opt("only") else None
REPEAT = int(_opt("repeat", 1))

fails = []


def want(n):
    return ONLY is None or str(n) in ONLY


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def hwchk(cond, what):
    """A check of what the pod's analog side did: a saved replay has no pod."""
    if REPLAY:
        print("  skip " + what + " (replay: no pod analog side)")
    else:
        check(cond, what)


def tchk(cond, what):
    """A timing check: a saved replay has the fake clock's times."""
    if REPLAY and not FAKECLK:
        print("  skip " + what + " (replay: fake clock)")
    else:
        check(cond, what)


def near(a, b, tol):
    return a is not None and abs(float(a) - b) <= tol


# ---- programs ----------------------------------------------------------------------------------------

SETUP = 'with setup():\n        bp.dac_output("cal1", 0)\n    '


def body(stim, rest, setup=SETUP, fin="pass"):
    """A program: setup routing cal1, the stimulus line(s) and the timed body, a finally."""
    s = "def f(bp):\n    " + setup + "try:\n"
    s += "".join("        " + ln + "\n" for ln in (stim + "\n" + rest).strip("\n").split("\n"))
    s += "    finally:\n" + "".join("        " + ln + "\n" for ln in fin.split("\n"))
    return s


RAMP = 'stimulus("cal1", ramp(0, 1.5, 10 * ms), name="ramp")'

# item 1: ramp starts at 1 ms, reads 2/5/8/12 ms after its start (t = 3/6/9/13 ms)
P_RAMP = body("sleep(1 * ms)\n" + RAMP,
              "sleep(2 * ms)\na = bp.adc_read(\"cal1\")\nsleep(3 * ms)\nb = bp.adc_read(\"cal1\")\nsleep(3 * ms)\n"
              "c = bp.adc_read(\"cal1\")\nsleep(4 * ms)\nd = bp.adc_read(\"cal1\")\nsleep(3 * ms)",
              fin='stimulus_stop("cal1")')
# the same ramp, no adc_read (the run's ADC capture holds the engine)
P_RAMP_CAP = body("sleep(1 * ms)\n" + RAMP, "sleep(15 * ms)", fin='stimulus_stop("cal1")')
CAP_ADC = {"adc": {"source": "cal1", "rate_hz": 400000}, "pre_us": 2000, "post_us": 4000}

# item 2: the sine, 100 samples at 100 kS/s, stopped mid period at 3.37 ms; reads 1 and 3 ms after the stop
SINE = 'stimulus("cal1", sine(2, 1, 1 * ms, 0, 1 * ms), repeat=True, rate=100_000, name="sine")'
P_SINE_STOP = body(SINE, 'sleep(3.37 * ms)\nstimulus_stop("cal1")\nsleep(1 * ms)\na = bp.adc_read("cal1")\nsleep(2 * ms)\n'
                         'b = bp.adc_read("cal1")\nsleep(1 * ms)', setup='with setup():\n        bp.dac_output("cal1", 2)\n    ',
                   fin='stimulus_stop("cal1")')
P_SINE_END = body(SINE, "sleep(2.6 * ms)", setup='with setup():\n        bp.dac_output("cal1", 2)\n    ')

# item 3: dac_stop mid ramp
P_DACSTOP = body(RAMP, "sleep(4 * ms)\nbp.dac_stop()\nsleep(2 * ms)")

# item 4: refusals, one long program that is accepted
def r_prog(stim, rep=""):
    return body(stim, "sleep(1 * ms)")


R_FAST = r_prog('stimulus("cal1", ramp(0, 1, 5 * us))')
R_LONG = r_prog('stimulus("cal1", ramp(0, 1, 10))')
R_LONGREP = r_prog('stimulus("cal1", ramp(0, 1, 5), repeat=True)')
R_RATE = r_prog('stimulus("cal1", sine(1.5, 1, 1 * ms, 0, 10 * ms), rate=5_000)')
P_LONGOK = body('stimulus("cal1", ramp(0, 1.5, 2.5), name="slow")', "sleep(2.6)", fin='stimulus_stop("cal1")')

# item 5
R_TWO = body('stimulus("cal1", ramp(0, 1, 5 * ms))\nstimulus("cal1", step(0.5))', "sleep(1 * ms)")
R_BUSY = body('stimulus("cal1", ramp(0, 1, 5 * ms))', "sleep(1 * ms)", setup="")      # cal1 routed by the generate
P_SIMPLE = body('stimulus("cal1", ramp(0, 1, 5 * ms))', "sleep(7 * ms)")

# item 6
R_DACOUT = body(RAMP, 'sleep(3 * ms)\nbp.dac_output("cal1", 1)\nsleep(1 * ms)', fin='stimulus_stop("cal1")')
R_PATH = body(RAMP, 'sleep(3 * ms)\nbp.analog_path("cal1")\nsleep(1 * ms)', fin='stimulus_stop("cal1")')
R_RANGE = body(RAMP, 'sleep(3 * ms)\nbp.adc_range("low")\nsleep(1 * ms)', fin='stimulus_stop("cal1")')
R_MAXD = body('bp.dac_output("cal1", 0.2, max_duration=50 * ms)\n' + RAMP, "sleep(3 * ms)", fin='stimulus_stop("cal1")')
P_FIN = body(RAMP, "sleep(4 * ms)", fin='stimulus_stop("cal1")\nbp.dac_output("cal1", 0.5)')

# item 7
R_NOTROUTED = body('stimulus("cal1", step(1))', "sleep(1 * ms)", setup="")
R_12V = body('stimulus("12v", ramp(0, 1, 5 * ms))', "sleep(1 * ms)", setup="")

PROGRAMS = {"ramp": P_RAMP, "ramp_cap": P_RAMP_CAP, "sine_stop": P_SINE_STOP, "sine_end": P_SINE_END, "dacstop": P_DACSTOP,
            "r_fast": R_FAST, "r_long": R_LONG, "r_longrep": R_LONGREP, "r_rate": R_RATE, "longok": P_LONGOK,
            "r_two": R_TWO, "r_busy": R_BUSY, "simple": P_SIMPLE,
            "r_dacout": R_DACOUT, "r_path": R_PATH, "r_range": R_RANGE, "r_maxd": R_MAXD, "fin": P_FIN,
            "r_notrouted": R_NOTROUTED, "r_12v": R_12V}
# the pod model for a replay: the routed path before the run, a waveform playing, the ADC range
CFG = {"r_busy": "path=cal1\nbusy=1\n", "r_notrouted": "path=5v\n", "r_12v": "path=12v\nrange=low\n"}
CAPS = {"ramp_cap": CAP_ADC}


# ---- result helpers ----------------------------------------------------------------------------------

def dac_stim(res):
    return (res.get("stimuli") or [{}])[0]


def dac_of(st):
    return st.get("dac") or {}


def reads(res):
    """The run's adc_read steps: [(t_us since t0, volts)] in plan order."""
    out = []
    for s in res.get("steps") or []:
        if s.get("cmd") == "adc_read" and s.get("ok") and isinstance((s.get("data") or {}).get("value"), (int, float)):
            t = s.get("effect_us", s.get("issued_us", s.get("planned_us")))
            out.append((float(t), float(s["data"]["value"])))
    return out


def reason_of(exc):
    text = f"{exc} {getattr(exc, 'values', '')}"
    m = re.search(r"cannot run \((\w+)\)", text)
    if m:
        return m.group(1)
    v = getattr(exc, "values", None)
    if isinstance(v, dict):
        return v.get("reason") or (v.get("args") or {}).get("reason") or (v.get("error") or {}).get("reason")
    return None


def show(res):
    print("   status", res.get("status"), "faults", [(f.get("cat"), str(f.get("message") or f.get("msg"))[:100]) for f in res.get("faults") or []])
    print("   stimuli", json.dumps(res.get("stimuli")))


class Ctx:
    """Pod access: the raw sequence wire, programs, run + capture read-back, host readbacks."""

    def __init__(self, bp, w):
        self.bp, self.w = bp, w

    def run(self, name, timeout_s=10, capture=None):
        """-> (result dict, SequenceCapture or None, exception). A refusal (at compile or at run) is the exception."""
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
            res = self.w.run({}, async_=False, timeout_s=timeout_s, options={"capture": capture} if capture else None)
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
        if not cap.kept or cap.adc_samples <= 0:
            return cap
        cc = read_run_capture(self.bp._transport, self.bp.capabilities, adc_samples=cap.adc_samples, la_samples=cap.la_samples,
                              adc_rate_hz=cap.adc_rate_hz, la_rate_hz=cap.la_rate_hz)
        cap.set_traces(None, cc.adc)
        return cap

    def level(self):
        """The cal1 level now, volts (None on replay or when the pod refuses the read)."""
        if not self.bp:
            return None
        try:
            return float(self.bp.adc_read("cal1").voltage)
        except Exception as exc:   # noqa: BLE001
            print("   (adc_read cal1:", str(exc)[:120], ")")
            return None

    def idle(self, tag):
        """Nothing left running: a capture works (a DAC stream or loop still playing answers busy)."""
        if not self.bp:
            return
        try:
            self.bp.capture_adc(256)
            check(True, f"{tag}: pod idle after the run (a capture works)")
        except Exception as exc:   # noqa: BLE001
            check(False, f"{tag}: pod idle after the run: {type(exc).__name__} {str(exc)[:120]} (a DAC or loop left running?)")


def check_refusal(tag, name, exc, code, reason=None, words=()):
    text = f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc} {getattr(exc, 'values', '')}"
    print("   ", name, "->", text[:330])
    check(exc is not None and getattr(exc, "code", "") == code, f"{tag}: {name} refused with {code} (got {getattr(exc, 'code', None)})")
    if reason:
        got = reason_of(exc)
        check(got == reason, f"{tag}: {name} reason {reason} (got {got})")
    for wd in words:
        check(wd in text, f"{tag}: {name} names {wd!r}")


def ran(tag, res, exc):
    """True when the run came back; a failed one is a FAIL line."""
    if exc is not None:
        check(False, f"{tag}: ran: {type(exc).__name__} {getattr(exc, 'code', '')} {str(exc)[:300]} {getattr(exc, 'values', '')}")
        return False
    show(res)
    return True


# ---- checks (pure functions of the result: they run on a replayed result too) -----------------------------

def ramp_at(t_us, start_us, dur_us=10000.0, top=1.5):
    return max(0.0, min(top, top * (t_us - start_us) / dur_us))


def check_item1(res, tag="1"):
    check(res.get("status") == "done" and not res.get("faults"), f"{tag}: run done, no faults")
    st = dac_stim(res)
    d = dac_of(st)
    check(st.get("target") == "cal1" and st.get("name") == "ramp" and st.get("repeat") is False and st.get("duration_us") == 10000,
          f"{tag}: one stimulus on cal1 named ramp, 10 ms, no repeat")
    check(150e3 <= (d.get("rate_hz") or 0) <= 205e3 and 1500 <= (d.get("program_samples") or 0) <= 2007 and
          (d.get("program_samples") or 0) <= (d.get("samples") or 0) <= 2048 and "ticks" not in st,
          f"{tag}: rate {d.get('rate_hz')} S/s, {d.get('program_samples')} program samples in {d.get('samples')} (fastest that fits, <= 2007 + 2 %)")
    check("sensor_tick" not in res, f"{tag}: no sensor_tick")
    check(st.get("stopped") == "end" and near(st.get("last"), 1.5, 1e-3), f"{tag}: stopped end, last 1.5 ({st.get('stopped')}, {st.get('last')})")
    start = st.get("start_us")
    tchk(start is not None and 1000 <= start <= 1100, f"{tag}: started at the planned 1000 us (start_us {start}, {None if start is None else start - 1000:+.1f} us)")
    exp_stop = (start or 0) + 1e6 * ((d.get("program_samples") or 1) - 1) / (d.get("rate_hz") or 1)
    tchk(near(st.get("stop_us"), exp_stop, 200), f"{tag}: stop_us at start + (N-1)/rate = {exp_stop:.0f} ({st.get('stop_us')})")
    late = st.get("end_late_us")
    tchk(late is not None and 0 <= late < 200, f"{tag}: end_late_us small ({late})")
    rd = reads(res)
    check(len(rd) == 4, f"{tag}: four adc_read steps in the result ({len(rd)})")
    if len(rd) == 4 and start is not None:
        vals = []
        for (t, v), want_ms in zip(rd, (2, 5, 8, 12)):
            exp = ramp_at(t, start)
            print(f"   read at {t:.0f} us (ramp +{(t - start) / 1000:.2f} ms): {v:.4f} V, ramp {exp:.4f} V")
            hwchk(near(v, exp, 0.030), f"{tag}: read +{want_ms} ms {v:.3f} V within 30 mV of the ramp {exp:.3f}")
            vals.append(v)
        hwchk(vals[0] < vals[1] < vals[2] and near(vals[3], 1.5, 0.030), f"{tag}: rising, and 1.5 V held at +12 ms ({[round(x, 3) for x in vals]})")
    return st


def check_item1_cap(res, cap):
    show(res)
    check(res.get("status") == "done" and not res.get("faults"), "1c: run with the ADC capture done, no faults")
    st = dac_stim(res)
    start = st.get("start_us")
    check(st.get("stopped") == "end" and near(st.get("last"), 1.5, 1e-3), f"1c: stopped end, last 1.5 ({st.get('stopped')}, {st.get('last')})")
    tchk(start is not None and 1000 <= start <= 1100, f"1c: start_us {start} (planned 1000)")
    tchk(st.get("end_late_us") is not None and 0 <= st.get("end_late_us") < 200, f"1c: end_late_us small ({st.get('end_late_us')})")
    cd = res.get("capture") or {}
    check(not cd.get("error") and cd.get("adc_samples", 0) > 1000, f"1c: capture kept, no error ({cd.get('adc_samples')} samples, error {cd.get('error')})")
    if REPLAY:
        print("  skip 1c: the trace checks (replay: no capture data)")
        return
    if cap is None or not cap.has_adc:
        check(False, "1c: ADC trace read back")
        return
    ts = [cap.adc_time(i) * 1e6 for i in range(len(cap.adc.volts))]     # us since t0
    vs = list(cap.adc.volts)
    print(f"   trace: {len(vs)} samples at {cap.adc_rate_hz:.0f} S/s, t0 at sample {cap.adc_t0_sample}, {ts[0]:.0f} .. {ts[-1]:.0f} us")

    def cross(level):
        for i in range(1, len(vs)):
            if vs[i - 1] < level <= vs[i]:
                return ts[i - 1] + (ts[i] - ts[i - 1]) * (level - vs[i - 1]) / (vs[i] - vs[i - 1])
        return None
    def at(t_us):
        i = min(range(len(ts)), key=lambda k: abs(ts[k] - t_us))
        return vs[i]
    marks = [t for t in (-1500, 0, 500, 1000, 1500, 2000, 3000, 5000, 8000, 11000, 12000, 14000) if ts[0] <= t <= ts[-1]]
    print("   trace min %.4f max %.4f V; at " % (min(vs), max(vs)) + ", ".join(f"{t / 1000:g} ms {at(t):.3f}" for t in marks))
    if max(vs) - min(vs) < 0.05:
        print(f"   the trace is flat at about {sum(vs) / len(vs):.3f} V: the ramp did not play during the capture, or the ADC saw another node")
    # the run's capture covers the stimulus's program (start 1 ms + 10 ms + post 4 ms)
    check(ts[-1] >= 14500, f"1c: the window covers the ramp and post (to {ts[-1]:.0f} us, want 15000)")
    ta, tb = cross(0.15), cross(1.35)
    check(ta is not None and tb is not None, "1c: the trace crosses 0.15 V and 1.35 V")
    if ta is None or tb is None:
        return
    slope = (1.35 - 0.15) / (tb - ta)          # V/us
    start_est = ta - 0.15 / slope
    dur_est = 1.5 / slope
    print(f"   ramp in the trace: starts {start_est:.0f} us, lasts {dur_est:.0f} us (planned start 1000, result start_us {start}, 10000 us)")
    sel = [(t, v) for t, v in zip(ts, vs) if ta <= t <= tb]
    resid = [v - (0.15 + slope * (t - ta)) for t, v in sel]
    rms = math.sqrt(sum(r * r for r in resid) / max(1, len(resid)))
    check(near(dur_est, 10000, 300), f"1c: ramp lasts about 10 ms ({dur_est:.0f} us)")
    check(rms < 0.020 and max(abs(r) for r in resid) < 0.060, f"1c: a straight ramp: rms {rms * 1000:.1f} mV, worst {max(abs(r) for r in resid) * 1000:.0f} mV from the line")
    pre = [v for t, v in zip(ts, vs) if t < start_est - 100]
    plat = [v for t, v in zip(ts, vs) if t > start_est + dur_est + 300]
    check(bool(pre) and max(abs(v) for v in pre) < 0.040, f"1c: 0 V before the ramp (worst {max(abs(v) for v in pre) * 1000 if pre else None:.0f} mV)")
    check(len(plat) > 10 and near(sum(plat) / len(plat), 1.5, 0.030) and max(plat) < 1.56, f"1c: 1.5 V plateau after it (mean {sum(plat) / max(1, len(plat)):.3f}, max {max(plat) if plat else 0:.3f}): no overshoot, no wrap")
    check(near(start_est, 1000, 200), f"1c: the ramp starts at the step's planned time 1000 us ({start_est:.0f} us)")
    check(start is not None and near(start_est, start, 200), f"1c: the capture's edge is at the result's start_us ({start_est:.0f} vs {start})")
    # mid-ramp samples against the ramp itself, 30 mV
    worst = max(abs(v - ramp_at(t, start_est)) for t, v in sel if 1000 < t - start_est < 9000)
    check(worst < 0.030, f"1c: the ramp within 30 mV of 1.5 V * t / 10 ms (worst {worst * 1000:.0f} mV)")


def sine_at(t_us, start_us, off=2.0, amp=1.0, period_us=1000.0):
    return off + amp * math.sin(2 * math.pi * (((t_us - start_us) / period_us) % 1.0))


def check_item2_stop(res):
    check(res.get("status") == "done" and not res.get("faults"), "2: stopped run done, no faults")
    st = dac_stim(res)
    d = dac_of(st)
    check(d.get("samples") == 100 and d.get("program_samples") == 100 and near(d.get("rate_hz"), 100000, 100) and st.get("repeat") is True,
          f"2: repeat, 100 samples at 100 kS/s ({d})")
    check(st.get("stopped") == "step", f"2: stopped step ({st.get('stopped')})")
    start, stop = st.get("start_us"), st.get("stop_us")
    tchk(start is not None and 0 <= start < 100, f"2: started at the body's start (start_us {start})")
    tchk(start is not None and stop is not None and near(stop - start, 3370, 100), f"2: stopped 3.37 ms after its start ({None if stop is None else stop - start})")
    exp = sine_at(stop, start) if start is not None and stop is not None else None
    tchk(exp is not None and near(st.get("last"), exp, 0.12), f"2: last {st.get('last')} = the sine at the stop ({exp})")
    check(st.get("last") is not None and 2.4 < st.get("last") < 2.95, f"2: last on the rising half, not at the crest or a wrap to 2.0 ({st.get('last')})")
    late = st.get("end_late_us")
    tchk(late is not None and 0 <= late < 200, f"2: end_late_us (the stop's level write) small ({late})")
    rd = reads(res)
    check(len(rd) == 2, f"2: two adc_read steps after the stop ({len(rd)})")
    for (t, v) in rd:
        print(f"   read at {t:.0f} us: {v:.4f} V (last {st.get('last')})")
        hwchk(near(v, st.get("last"), 0.030), f"2: in-body read at {t:.0f} us {v:.3f} V holds last {st.get('last')}")
    return st


def check_item2_end(res):
    check(res.get("status") == "done" and not res.get("faults"), "2e: run done, no faults")
    st = dac_stim(res)
    check(st.get("stopped") == "run_end", f"2e: stopped run_end ({st.get('stopped')})")
    start, stop = st.get("start_us"), st.get("stop_us")
    exp = sine_at(stop, start) if start is not None and stop is not None else None
    tchk(exp is not None and near(st.get("last"), exp, 0.15), f"2e: last {st.get('last')} = the sine at the end of the body ({exp})")
    tchk(st.get("end_late_us") is not None and 0 <= st.get("end_late_us") < 200, f"2e: end_late_us small ({st.get('end_late_us')})")
    return st


def check_item3(res):
    check(res.get("status") == "done" and not res.get("faults"), "3: run done, no faults")
    st = dac_stim(res)
    check(st.get("stopped") == "dac_stop", f"3: stopped dac_stop ({st.get('stopped')})")
    start, stop = st.get("start_us"), st.get("stop_us")
    tchk(start is not None and stop is not None and near(stop - start, 4000, 150), f"3: stopped 4 ms after its start ({None if stop is None else stop - start})")
    check(near(st.get("last"), 0.6, 0.06), f"3: last near 1.5 * 4/10 = 0.6 V ({st.get('last')})")
    return st


def check_long(res):
    st = dac_stim(res)
    d = dac_of(st)
    check(res.get("status") == "done" and not res.get("faults"), "4: the 2.5 s ramp ran, no faults")
    check(731 <= (d.get("rate_hz") or 0) <= 900 and (d.get("program_samples") or 0) <= 2007 and (d.get("samples") or 0) <= 2048,
          f"4: slowest rates fit it: {d.get('rate_hz')} S/s, {d.get('program_samples')} samples in {d.get('samples')}")
    check(st.get("stopped") == "end" and near(st.get("last"), 1.5, 1e-3), f"4: ended, last 1.5 ({st.get('stopped')}, {st.get('last')})")


def check_fin(res):
    check(res.get("status") == "done" and not res.get("faults"), "6: the finally's dac_output ran, no faults")
    st = dac_stim(res)
    # the body ends first: its end stops the waveform (run_end), then finally runs stimulus_stop (nothing left) and the dac_output
    check(st.get("stopped") in ("run_end", "step") and near(st.get("last"), 0.6, 0.06), f"6: stimulus stopped at the body's end at about 0.6 V ({st.get('stopped')}, {st.get('last')})")


# ---- running ----------------------------------------------------------------------------------------

def main():
    if DUMP:
        os.makedirs(DUMP, exist_ok=True)
        for n, s in PROGRAMS.items():
            open(os.path.join(DUMP, n + ".py"), "w").write(s)
            open(os.path.join(DUMP, n + ".cfg"), "w").write(CFG.get(n, "path=cal1\n"))
            if n in CAPS:
                open(os.path.join(DUMP, n + ".cap"), "w").write(json.dumps(CAPS[n]))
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
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"))
        check((raw.get("features_rev") or 0) >= 41, "features_rev has sequence_stimulus_dac (rev 41)")
    ctx = Ctx(bp, w)
    try:
        if bp:
            try:
                bp.dac_stop()
                bp.adc_range("normal")
                bp.dac_output("cal1", volts=0)
            except Exception as exc:   # noqa: BLE001
                print("   (pre-clean:", str(exc)[:120], ")")

        # ---- 1 ----
        if want(1):
            print("1: ramp 0 -> 1.5 V in 10 ms on cal1, adc_read at 2/5/8/12 ms" + (f" x{REPEAT}" if REPEAT > 1 else ""))
            stats = {"start": [], "late": []}
            for i in range(REPEAT):
                tag = "1" if REPEAT == 1 else f"1#{i}"
                if bp:
                    bp.dac_output("cal1", volts=0)
                res, _, exc = ctx.run("ramp")
                if not ran(tag, res, exc):
                    break
                st = check_item1(res, tag)
                stats["start"].append((st.get("start_us") or 0) - 1000)
                stats["late"].append(st.get("end_late_us") or 0)
                if bp:
                    time.sleep(0.005)
                    l1 = ctx.level()
                    time.sleep(0.020)
                    l2 = ctx.level()
                    hwchk(near(l1, 1.5, 0.030) and near(l2, 1.5, 0.030) and abs(l1 - l2) < 0.010,
                          f"{tag}: after the run the level holds 1.5 V, 20 ms later the same ({l1}, {l2}): no wrap")
                    ctx.idle(tag)
            if REPEAT > 1 and stats["start"]:
                print(f"   over {len(stats['start'])} runs: start offset us min {min(stats['start']):.1f} max {max(stats['start']):.1f}; end_late_us max {max(stats['late']):.1f}")
            print("1c: the same ramp with the run's ADC capture (cal1, 400 kS/s)")
            if bp:
                bp.dac_output("cal1", volts=0)
            res, cap, exc = ctx.run("ramp_cap", capture=CAP_ADC)
            if exc:
                check(False, f"1c: ran: {type(exc).__name__} {getattr(exc, 'code', '')} {str(exc)[:300]} {getattr(exc, 'values', '')}")
            else:
                check_item1_cap(res, cap)
                ctx.idle("1c")

        # ---- 2 ----
        if want(2):
            print("2: repeating sine, stimulus_stop mid period; then the body ends while it plays" + (f" x{REPEAT}" if REPEAT > 1 else ""))
            for i in range(REPEAT):
                tag = "2" if REPEAT == 1 else f"2#{i}"
                if bp:
                    bp.dac_output("cal1", volts=2)
                res, _, exc = ctx.run("sine_stop")
                if ran(tag, res, exc):
                    st = check_item2_stop(res)
                    if bp:
                        lv = []
                        for dt in (0.003, 0.020, 0.040):
                            time.sleep(dt)
                            lv.append(ctx.level())
                        print("   host reads after the run:", lv, "last", st.get("last"))
                        hwchk(all(near(v, st.get("last"), 0.030) for v in lv) and max(lv) - min(lv) < 0.015,
                              f"{tag}: the host reads the held level 3/23/63 ms after the run, all = last {st.get('last')} (no restart of the waveform)")
                        ctx.idle(tag)
                if bp:
                    bp.dac_output("cal1", volts=2)
                res, _, exc = ctx.run("sine_end")
                if ran(tag + "e", res, exc):
                    st = check_item2_end(res)
                    if bp:
                        lv = []
                        for dt in (0.003, 0.020, 0.040):
                            time.sleep(dt)
                            lv.append(ctx.level())
                        print("   host reads after the run:", lv, "last", st.get("last"))
                        hwchk(all(near(v, st.get("last"), 0.040) for v in lv) and max(lv) - min(lv) < 0.015,
                              f"{tag}e: the level at the body's end holds, 3/23/63 ms after = last {st.get('last')}")
                        ctx.idle(tag + "e")

        # ---- 3 ----
        if want(3):
            print("3: bp.dac_stop() at 4 ms of the ramp")
            ref = None
            if bp:
                try:      # the reference: a plain dac_stop after a held 0.6 V
                    bp.dac_output("cal1", volts=0.6)
                    bp.dac_stop()
                    time.sleep(0.02)
                    ref = float(bp.adc_read("cal1").voltage)
                    print("   plain dac_output 0.6 V + dac_stop: cal1 reads", ref)
                except Exception as exc:   # noqa: BLE001
                    ref = "error: " + str(exc)[:100]
                    print("   plain dac_stop reference:", ref)
                bp.dac_output("cal1", volts=0)
            res, _, exc = ctx.run("dacstop")
            if ran("3", res, exc):
                st = check_item3(res)
                if bp:
                    time.sleep(0.02)
                    lv = ctx.level()
                    print("   after the sequence's dac_stop: cal1 reads", lv, "(result last", st.get("last"), ")")
                    if isinstance(ref, float):
                        hwchk(lv is not None and near(lv, ref, 0.10) or (lv is not None and near(lv, st.get("last"), 0.05) and near(ref, 0.6, 0.05)),
                              f"3: the level afterwards is what a plain dac_stop leaves ({lv} vs reference {ref})")
                    else:
                        hwchk(lv is None, f"3: the reference read failed ({ref}) and so does the sequence's ({lv})")
                    ctx.idle("3")

        # ---- 4 ----
        if want(4):
            print("4: resolution refusals (nothing moves on the pod)")
            for n, words in (("r_fast", ["ramp"]), ("r_long", ["does not fit", "at most"]), ("r_longrep", ["does not fit"]), ("r_rate", ["rate="])):
                res, _, exc = ctx.run(n)
                if exc is None:
                    check(False, f"4: {n} was accepted (should be BP0117 resolution); status {res.get('status') if res else None}")
                else:
                    check_refusal("4", n, exc, "BP0117", "resolution", words)
            if bp:
                bp.dac_output("cal1", volts=0)
            res, _, exc = ctx.run("longok", timeout_s=15)
            if ran("4", res, exc):
                check_long(res)
                if bp:
                    time.sleep(0.01)
                    hwchk(near(ctx.level(), 1.5, 0.030), "4: the 2.5 s ramp ended on 1.5 V")
                    ctx.idle("4")

        # ---- 5 ----
        if want(5):
            print("5: a second DAC stimulus; a waveform left playing before the run")
            res, _, exc = ctx.run("r_two")
            if exc is None:
                check(False, "5: r_two was accepted (should be BP0117 engine_busy at compile)")
            else:
                check_refusal("5", "r_two", exc, "BP0117", "engine_busy", [])
            if bp:
                try:
                    bp.command({"cmd": "generate", "waveform": "sine", "freq_hz": 1000, "path": "cal1", "amplitude_v": 0.3, "offset_v": 1.0})
                except Exception as exc2:   # noqa: BLE001
                    check(False, f"5: generate on cal1 started: {type(exc2).__name__} {str(exc2)[:200]}")
            res, _, exc = ctx.run("r_busy")
            if exc is None:
                check(False, "5: r_busy was accepted while a waveform plays (should be BP0117 engine_busy)")
            else:
                check_refusal("5", "r_busy", exc, "BP0117", "engine_busy", ["dac_stop"])
            if bp:
                try:
                    bp.dac_stop()
                except Exception as exc2:   # noqa: BLE001
                    check(False, f"5: dac_stop: {str(exc2)[:200]}")
                bp.dac_output("cal1", volts=0)
            res, _, exc = ctx.run("simple")
            if ran("5", res, exc):
                st = dac_stim(res)
                check(res.get("status") == "done" and not res.get("faults") and st.get("stopped") == "end",
                      f"5: after dac_stop the stimulus runs ({res.get('status')}, {st.get('stopped')})")
                if bp:
                    time.sleep(0.01)
                    hwchk(near(ctx.level(), 1.0, 0.030), "5: and ended on 1.0 V")
                    ctx.idle("5")

        # ---- 6 ----
        if want(6):
            print("6: BP0114 dac_path for commands that move the DAC while it can play")
            for n, words in (("r_dacout", ["dac_path", "move the DAC"]), ("r_path", ["dac_path"]), ("r_range", ["dac_path"]), ("r_maxd", ["dac_path", "max_duration"])):
                res, _, exc = ctx.run(n)
                if exc is None:
                    check(False, f"6: {n} was accepted (should be BP0114 dac_path); status {res.get('status') if res else None}")
                else:
                    check_refusal("6", n, exc, "BP0114", None, words)
            if bp:
                bp.dac_output("cal1", volts=0)
            res, _, exc = ctx.run("fin")
            if ran("6", res, exc):
                check_fin(res)
                if bp:
                    lv = []
                    for dt in (0.005, 0.020):
                        time.sleep(dt)
                        lv.append(ctx.level())
                    hwchk(all(near(v, 0.5, 0.030) for v in lv), f"6: the finally's dac_output set 0.5 V and it holds ({lv})")
                    ctx.idle("6")

        # ---- 7 ----
        if want(7):
            print("7: not routed; the low range with 12v")
            if bp:
                bp.dac_output("5v", volts=0)
            res, _, exc = ctx.run("r_notrouted")
            if exc is None:
                check(False, "7: r_notrouted was accepted with 5v routed (should be BP0117 target)")
            else:
                check_refusal("7", "r_notrouted", exc, "BP0117", "target", ["not routed", "cal1"])
            low_ok = True
            if bp:
                try:
                    bp.dac_output("12v", volts=0)
                    bp.adc_range("low")
                except Exception as exc2:   # noqa: BLE001
                    if "low range" in str(exc2):   # no ADC low range on this analog module: not applicable
                        print(f"  skip 7: the low-range rule (this module has no low range: {str(exc2)[:120]})")
                        low_ok = False
                    else:
                        check(False, f"7: 12v at 0 V and the low range: {type(exc2).__name__} {str(exc2)[:200]}")
            if low_ok:
                res, _, exc = ctx.run("r_12v")
                if exc is None:
                    check(False, "7: r_12v was accepted in the low range (should be BP0117 target)")
                else:
                    check_refusal("7", "r_12v", exc, "BP0117", "target", ["low range"])
            if bp:
                try:
                    bp.adc_range("normal")
                    bp.dac_output("off")
                except Exception as exc2:   # noqa: BLE001
                    print("   (restore:", str(exc2)[:100], ")")
                ctx.idle("7")

        # ---- 8 ----
        if want(8):
            print("8: the DAC is free after the runs: dac_output, generate")
            if bp:
                try:
                    bp.dac_output("cal1", volts=0.3)
                    time.sleep(0.03)
                    lv = ctx.level()
                    check(near(lv, 0.3, 0.030), f"8: dac_output cal1 0.3 V reads back ({lv})")
                    h = bp.generate("sine", freq_hz=1000, amplitude=0.2, offset=1.0, dac_path="cal1")
                    time.sleep(0.05)
                    cp = bp.capture_adc(2048, sample_rate_hz=100000)
                    v = list(cp.volts)
                    mean, pp = sum(v) / len(v), max(v) - min(v)
                    check(near(mean, 1.0, 0.060) and 0.30 <= pp <= 0.50, f"8: generate plays after the runs: mean {mean:.3f} V, p-p {pp:.3f} V")
                    h.stop()
                    time.sleep(0.02)
                    ctx.idle("8")
                except Exception as exc2:   # noqa: BLE001
                    check(False, f"8: {type(exc2).__name__} {str(exc2)[:300]}")
    finally:
        if bp:
            for fn in (lambda: bp.dac_stop(), lambda: bp.adc_range("normal"), lambda: bp.dac_output("off")):
                try:
                    fn()
                except Exception as exc:   # noqa: BLE001
                    print("cleanup:", str(exc)[:100])
            bp.close()
            print("NOTE: leave the pod this way: DAC stopped, ADC range normal, all DAC outputs off; no LA pins, sensors or DUT power used.")
    print("SOME FAILED:" if fails else "ALL PASS", *fails, sep="\n  " if fails else " ")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
