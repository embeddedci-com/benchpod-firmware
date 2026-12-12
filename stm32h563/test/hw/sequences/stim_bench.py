"""Hardware bench of `stimulus(...)` on an emulated sensor, through the raw sequence wire.

Usage: python3 stim_bench.py [connection] [--only=1,3] [--sda=2] [--scl=1] [--repeat=N] [--dump=DIR] [--replay=DIR]
Needs exclusive use of the pod while it runs. Wiring: LA2 (SDA) / LA1 (SCL) for the emulated sensor, LA13 and LA6 free
(LA13 an input read by a monitor, LA6 a program-driven output), no DUT power, no DAC.
The sensor is the bundled bme280 as instance "env" at 0x76 on LA2/LA1, no pull-ups: nothing reads its bus, the stimulus
only moves the values the pod holds. (The pod's own I2C master cannot read it back: with an I2C sensor running the
emulation image has no bus masters, i2c_start answers BP0059.) The sensor's value is read through sensor_status after
the run: the pod answers BP0105 to every other command while a run is active, and a sequence has no sensor read.
So "read humidity mid-run" is done as three runs that end at 0.25, 0.5 and 0.75 s of the 1 s ramp (stopped "run_end",
the value holds): the held value after each run is the mid-run value.
--dump=DIR writes the programs (an offline compile check), --replay=DIR reads results saved elsewhere instead of using a pod.

Items:
  1  env running; stimulus("env.humidity_pct", ramp(20, 80, 1.0)) in a 1.5 s body: stimuli ticks 95-105, late_ticks 0,
     stopped "end", last 80, sensor_tick slipped 0, errors 0, ticks ~150; humidity after the run 80. Then the three
     truncated runs (0.25 / 0.5 / 0.75 s): last and the held sensor value rise and sit near 20 + 60 t.
  2  BP0117 reasons: target (instance never started, an instance started and stopped, a param it has not), segments
     (sine period 0), too_many (5 stimuli), stim_loaded (a loaded host-side stimulus runs on env.pressure_pa).
  3  GPIO monitor every 100 us (on LA13, never fails) + the ramp + timed LA6 writes in a 1.2 s body: reports sensor_tick
     slip, monitor gaps/slips, max tick us; fails on a late step, a hard step that ran bounded, status not done.
  4  stimulus_stop mid-run (ramp stopped at 300 ms: stopped "step", the value holds) and stimulus_done(): 0 while it runs,
     0 after a stop, 1 after a short hold ended.
  5  data(times, values, interpolate="linear" and "step") and noise(mean, sigma, duration, seed=1) run.
Cleanup in finally: loaded stimulus stopped, sensors stopped, dac_stop, LA13/LA6 released.
Leaves the FPGA emulation image loaded.
"""
import json
import os
import re
import sys
import time

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))


def _opt(name, default=None):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--" + name + "=")), default)


SDA, SCL = int(_opt("sda", 2)), int(_opt("scl", 1))
DUMP, REPLAY = _opt("dump"), _opt("replay")
ONLY = set(_opt("only").split(",")) if _opt("only") else None
REPEAT = int(_opt("repeat", 1))
HUM = "env.humidity_pct"
TEMP = "env.temperature_c"
PRES = "env.pressure_pa"      # the param the loaded stimulus drives in item 2

fails = []


def want(n):
    return ONLY is None or str(n) in ONLY


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def hwchk(cond, what):
    """A check of what the pod's sensor holds after the run: a saved replay has no pod."""
    if REPLAY:
        print("  skip " + what + " (replay: no pod sensor)")
    else:
        check(cond, what)


def tchk(cond, what):
    """A timing check: a saved replay has the fake clock's times."""
    if REPLAY:
        print("  skip " + what + " (replay: fake clock)")
    else:
        check(cond, what)


def near(a, b, tol):
    return a is not None and abs(float(a) - b) <= tol


# ---- programs ----------------------------------------------------------------------------------------

def ramp_prog(body_ms):
    return ('def f(bp):\n    try:\n        stimulus("%s", ramp(20, 80, 1.0), name="rise")\n        sleep(%d * ms)\n'
            '    finally:\n        pass\n' % (HUM, body_ms))


P_ITEM1 = ramp_prog(1500)
MID_MS = (250, 500, 750)      # truncated runs: the ramp's value at the body's end is 20 + 60 * t

P_ITEM3 = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).low()
    try:
        monitor(bp.gpio(13).read() <= 1, every=100 * us, on_fail="fault", name="m")
        stimulus("env.humidity_pct", ramp(20, 80, 1.0), name="rise")
        sleep(300 * ms)
        bp.gpio(6).high()
        sleep(300 * ms)
        bp.gpio(6).low()
        sleep(300 * ms)
        bp.gpio(6).high()
        sleep(300 * ms)
    finally:
        stimulus_stop("env.humidity_pct")
        bp.gpio(6).low()
'''

P_ITEM4 = '''def f(bp):
    try:
        x = 5
        y = 5
        z = 5
        stimulus("env.humidity_pct", ramp(20, 80, 1.0), name="r")
        stimulus("env.temperature_c", hold(30, 50 * ms), name="h")
        sleep(300 * ms)
        if stimulus_done("env.humidity_pct"):
            x = 1
        else:
            x = 0
        stimulus_stop("env.humidity_pct")
        sleep(20 * ms)
        if stimulus_done("env.humidity_pct"):
            y = 1
        else:
            y = 0
        if stimulus_done("env.temperature_c"):
            z = 1
        else:
            z = 0
        sleep(300 * ms)
        return x * 100 + y * 10 + z
    finally:
        stimulus_stop("env.humidity_pct")
        stimulus_stop("env.temperature_c")
'''

P_ITEM5A = '''def f(bp):
    try:
        stimulus("env.humidity_pct", data([0, 0.1, 0.2, 0.3], [30, 50, 40, 60], interpolate="linear"), name="dl")
        stimulus("env.temperature_c", noise(25, 0.5, 0.3, seed=1), name="n")
        sleep(400 * ms)
    finally:
        pass
'''

P_ITEM5B = '''def f(bp):
    try:
        stimulus("env.humidity_pct", data([0, 0.1, 0.2], [35, 55, 45], interpolate="step"), name="ds")
        sleep(300 * ms)
    finally:
        pass
'''

P_ITEM5C = '''def f(bp):
    try:
        stimulus("env.temperature_c", noise(None, 1.0, 0.2, seed=7), hold(40, 50 * ms), name="n2")
        sleep(300 * ms)
    finally:
        pass
'''


def r_prog(call):
    return 'def f(bp):\n    try:\n        %s\n        sleep(1 * ms)\n    finally:\n        pass\n' % call


R_GHOST = r_prog('stimulus("ghost.humidity_pct", step(1))')
R_STOPPED = r_prog('stimulus("env2.humidity_pct", step(1))')
R_PARAM = r_prog('stimulus("env.nope", step(1))')
R_SINE0 = r_prog('stimulus("env.humidity_pct", sine(50, 5, 0 * ms, 0, 500 * ms))')
R_LOADED = r_prog('stimulus("env.pressure_pa", step(101000))')
R_MANY = ('def f(bp):\n    try:\n' + "".join('        stimulus("env.humidity_pct", step(%d))\n' % (10 + i) for i in range(5)) +
          '        sleep(1 * ms)\n    finally:\n        pass\n')

PROGRAMS = {"item1": P_ITEM1, "item3": P_ITEM3, "item4": P_ITEM4, "item5a": P_ITEM5A, "item5b": P_ITEM5B, "item5c": P_ITEM5C,
            "r_ghost": R_GHOST, "r_stopped": R_STOPPED, "r_param": R_PARAM, "r_sine0": R_SINE0, "r_loaded": R_LOADED, "r_many": R_MANY}
for _ms in MID_MS:
    PROGRAMS["item1_%d" % _ms] = ramp_prog(_ms)


# ---- result helpers ----------------------------------------------------------------------------------

def stimuli(res):
    return {s.get("name") or s.get("target"): s for s in res.get("stimuli") or []}


def tick(res):
    return res.get("sensor_tick") or {}


def timing_faults(res):
    return [f for f in res.get("faults") or [] if f.get("cat") == "timing"]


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
    print("   sensor_tick", json.dumps(tick(res)))
    print("   stimuli", json.dumps(res.get("stimuli")))


def run_prog(w, name, timeout_s=None):
    """-> (result dict, exception). Compile and run; a refusal (at compile or at run) comes back as the exception."""
    if REPLAY:
        d = json.load(open(os.path.join(REPLAY, name + ".json")))
        if "error" in d:
            class E(Exception):
                code = d["error"].get("code", "")
                values = d["error"]
            return None, E(d["error"].get("msg", ""))
        return d, None
    try:
        w.compile(PROGRAMS[name])
        return w.run({}, timeout_s=timeout_s), None
    except Exception as exc:   # noqa: BLE001
        return None, exc


# ---- checks (pure functions of the result, so they run on a replayed result too) --------------------------

def check_item1(res):
    show(res)
    check(res.get("status") == "done" and not res.get("faults"), "1: run done, no faults")
    st = (res.get("stimuli") or [{}])[0]
    tk = tick(res)
    check(st.get("target") == HUM and st.get("name") == "rise" and st.get("repeat") is False, f"1: one stimulus on {HUM} named rise")
    check(st.get("duration_us") == 1000000, f"1: duration_us 1000000 ({st.get('duration_us')})")
    check(95 <= (st.get("ticks") or 0) <= 105, f"1: stimulus ticks 95-105 ({st.get('ticks')})")
    check(st.get("late_ticks") == 0, f"1: late_ticks 0 ({st.get('late_ticks')})")
    check(st.get("stopped") == "end", f"1: stopped end ({st.get('stopped')})")
    check(near(st.get("last"), 80, 1e-3), f"1: last 80 ({st.get('last')})")
    tchk(0 <= (st.get("start_us") or -1) <= 20000, f"1: started at the body's start ({st.get('start_us')} us)")
    tchk(near(st.get("stop_us"), 1000000, 20000), f"1: stop_us about 1 s ({st.get('stop_us')})")
    check(tk.get("tick_hz") == 100 and tk.get("slipped") == 0 and tk.get("errors") == 0,
          f"1: sensor_tick 100 Hz, slipped 0, errors 0 ({tk.get('tick_hz')}/{tk.get('slipped')}/{tk.get('errors')})")
    check(140 <= (tk.get("ticks") or 0) <= 160, f"1: sensor_tick ticks ~150 over the 1.5 s body ({tk.get('ticks')})")
    print("   max_slip_us", tk.get("max_slip_us"), "max_us (longest tick)", tk.get("max_us"))


def check_mid(results, sensor_values):
    """results: [(ms, res)] of the truncated runs; sensor_values: the held humidity after each (None on replay)."""
    lasts = []
    for (ms, res), hv in zip(results, sensor_values):
        st = (res.get("stimuli") or [{}])[0]
        exp = 20 + 60 * ms / 1000.0
        print(f"   body {ms} ms: last {st.get('last')} (ramp {exp:.1f}), stopped {st.get('stopped')}, ticks {st.get('ticks')}, held sensor value {hv}")
        check(res.get("status") == "done" and not res.get("faults"), f"1/{ms}: run done, no faults")
        check(st.get("stopped") == "run_end", f"1/{ms}: stopped run_end ({st.get('stopped')})")
        check(near(st.get("last"), exp, 3.0), f"1/{ms}: last near {exp:.0f} ({st.get('last')})")
        check(20 < (st.get("last") or 0) < 80, f"1/{ms}: last between 20 and 80")
        hwchk(hv is not None and near(hv, st.get("last"), 0.5) and 20 < hv < 80, f"1/{ms}: the sensor holds the last value, between 20 and 80 ({hv})")
        lasts.append((st.get("last") or 0, hv))
    check(all(lasts[i][0] < lasts[i + 1][0] for i in range(len(lasts) - 1)), f"1: the stimulus value rises across the runs ({[round(l[0], 1) for l in lasts]})")
    hwchk(all(l[1] is not None for l in lasts) and all(lasts[i][1] < lasts[i + 1][1] for i in range(len(lasts) - 1)), f"1: the sensor's humidity rises across the runs ({[l[1] for l in lasts]})")


def check_item3(res, tag="3"):
    show(res)
    tf = timing_faults(res)
    msgs = [f.get("message", "") for f in tf]
    check(res.get("status") == "done", f"{tag}: run done ({res.get('status')})")
    late = [m for m in msgs if "late" in m and "strobe" not in m]
    bounded = [m for m in msgs if "not applied by the strobe" in m]
    gaps = [f for f in tf if f.get("monitor_gap")]
    check(not late, f"{tag}: no step late ({late})")
    check(not bounded, f"{tag}: no hard step ran bounded ({bounded})")
    check(not [f for f in res.get("faults") or [] if f.get("cat") != "timing"], f"{tag}: no other faults")
    mons = res.get("monitors") or []
    m = mons[0] if mons else {}
    print("   monitor", json.dumps({k: m.get(k) for k in ("every_us", "samples", "read_ns", "max_gap_us", "max_gap_at_us", "slipped", "max_slip_us", "violations") if k in m}))
    print(f"   monitor gaps (timing faults with monitor_gap): {len(gaps)}; sensor_tick slipped {tick(res).get('slipped')} max_slip_us {tick(res).get('max_slip_us')} max_us {tick(res).get('max_us')}")
    print("   timing", json.dumps(res.get("timing")))
    check(m.get("samples", 0) >= 10000, f"{tag}: the monitor took >= 10000 of ~12000 samples ({m.get('samples')})")
    check(m.get("violations", 0) == 0, f"{tag}: monitor violations 0")
    st = (res.get("stimuli") or [{}])[0]
    check(st.get("stopped") == "end" and 95 <= (st.get("ticks") or 0) <= 105 and st.get("late_ticks") == 0 and near(st.get("last"), 80, 1e-3),
          f"{tag}: ramp ended, ticks 95-105, late_ticks 0, last 80 ({st.get('stopped')}, {st.get('ticks')}, {st.get('late_ticks')}, {st.get('last')})")
    check(tick(res).get("errors") == 0, f"{tag}: sensor_tick errors 0")
    return {"slipped": tick(res).get("slipped"), "gaps": len(gaps), "late": len(late), "bounded": len(bounded)}


def check_item4(res):
    show(res)
    check(res.get("status") == "done" and not res.get("faults"), "4: run done, no faults")
    check(res.get("value") == 1, f"4: stimulus_done: running 0, after stimulus_stop 0, a finished hold 1: value {res.get('value')} (want 1)")
    sts = stimuli(res)
    r, h = sts.get("r") or {}, sts.get("h") or {}
    check(r.get("stopped") == "step", f"4: ramp stopped by stimulus_stop ({r.get('stopped')})")
    tchk(near(r.get("stop_us"), 300000, 30000), f"4: stop_us about 300 ms ({r.get('stop_us')})")
    check(near(r.get("last"), 38, 3.0), f"4: ramp last near 20 + 60 * 0.3 = 38 ({r.get('last')})")
    check(25 <= (r.get("ticks") or 0) <= 35, f"4: ramp ticks ~30 until the stop ({r.get('ticks')})")
    check(h.get("stopped") == "end" and near(h.get("last"), 30, 1e-3), f"4: hold ended with 30 ({h.get('stopped')}, {h.get('last')})")
    check(r.get("late_ticks") == 0 and h.get("late_ticks") == 0 and tick(res).get("slipped") == 0, "4: no late ticks, tick slipped 0")
    return r.get("last"), h.get("last")


def check_item5a(res):
    show(res)
    check(res.get("status") == "done" and not res.get("faults"), "5a: run done, no faults")
    sts = stimuli(res)
    d, n = sts.get("dl") or {}, sts.get("n") or {}
    check(d.get("stopped") == "end" and near(d.get("last"), 60, 1e-3), f"5a: data linear ended at 60 ({d.get('stopped')}, {d.get('last')})")
    check(d.get("duration_us") == 300000, f"5a: data duration 300000 us ({d.get('duration_us')})")
    check(28 <= (d.get("ticks") or 0) <= 33, f"5a: data ticks ~30 ({d.get('ticks')})")
    check(n.get("stopped") == "end" and n.get("duration_us") == 300000 and near(n.get("last"), 25, 3.0),
          f"5a: noise ended, 0.3 s, last within 3 of 25 ({n.get('stopped')}, {n.get('duration_us')}, {n.get('last')})")
    check(28 <= (n.get("ticks") or 0) <= 33, f"5a: noise ticks ~30 ({n.get('ticks')})")
    check(tick(res).get("slipped") == 0 and tick(res).get("errors") == 0, "5a: tick slipped 0, errors 0")
    return d.get("last"), n.get("last")


def check_item5b(res):
    show(res)
    check(res.get("status") == "done" and not res.get("faults"), "5b: run done, no faults")
    s = stimuli(res).get("ds") or {}
    check(s.get("stopped") == "end" and near(s.get("last"), 45, 1e-3), f"5b: data step ended holding 45 ({s.get('stopped')}, {s.get('last')})")
    check(s.get("duration_us") == 200000, f"5b: duration 200000 us ({s.get('duration_us')})")
    return s.get("last")


def check_item5c(res):
    show(res)
    check(res.get("status") == "done" and not res.get("faults"), "5c: run done, no faults")
    s = stimuli(res).get("n2") or {}
    check(s.get("stopped") == "end" and near(s.get("last"), 40, 1e-3) and near(s.get("duration_us"), 250000, 1),
          f"5c: noise(None, ...) then hold(40) ended at 40 after 0.25 s ({s.get('stopped')}, {s.get('last')}, {s.get('duration_us')})")


def check_refusal(name, exc, reason, words=()):
    text = f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc} {getattr(exc, 'values', '')}"
    print("   ", name, "->", text[:300])
    check(exc is not None and getattr(exc, "code", "") == "BP0117", f"2: {name} refused with BP0117 (got {getattr(exc, 'code', None)})")
    got = reason_of(exc)
    check(got == reason, f"2: {name} reason {reason} (got {got})")
    for wd in words:
        check(wd in text, f"2: {name} names {wd!r}")


# ---- running ----------------------------------------------------------------------------------------

def main():
    if DUMP:
        os.makedirs(DUMP, exist_ok=True)
        for n, s in PROGRAMS.items():
            open(os.path.join(DUMP, n + ".py"), "w").write(s)
        print("dumped", len(PROGRAMS), "programs to", DUMP)
        return 0
    bp = w = env = None
    if not REPLAY:
        from embeddedci.benchpod import BenchPod
        from embeddedci.benchpod.sequences.wire import SequenceWire
        bp = BenchPod(CONN)
        w = SequenceWire(bp)
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"))
        check((raw.get("features_rev") or 0) >= 40, "features_rev has sequence_stimulus (rev 40)")
    c = bp.command if bp else None
    try:
        if bp:
            for p in (13, 6):
                bp.release_gpio(p)
            try:
                c({"cmd": "sensor_stimulus_stop"})
                bp.sensors.stop()
            except Exception as exc:   # noqa: BLE001
                print("   (pre-clean:", str(exc)[:100], ")")
            try:
                env = bp.sensors.start("bme280", instance="env", pins={"sda": SDA, "scl": SCL}, values={"humidity_pct": 20})
                print("sensor emulation: bme280 as env on LA%d (sda) / LA%d (scl), no pull-ups" % (SDA, SCL))
            except Exception as exc:   # noqa: BLE001
                check(False, f"env started: {type(exc).__name__}: {str(exc)[:300]}")
                return 1

        def hum():
            """The humidity the pod's sensor holds now (None on replay)."""
            if not bp:
                return None
            return float(((env.status() or {}).get("values") or {}).get("humidity_pct"))

        def values():
            return (env.status() or {}).get("values") or {} if bp else {}

        # ---- 1 ----
        if want(1):
            print("1: ramp 20 -> 80 over 1 s on env.humidity_pct in a 1.5 s body")
            if bp:
                env.set({"humidity_pct": 20})
            res, exc = run_prog(w, "item1")
            if exc:
                check(False, f"1: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                check_item1(res)
                hv = hum()
                hwchk(near(hv, 80, 0.5), f"1: the sensor holds humidity 80 after the run ({hv})")
            print("1: mid-run values (a run's end freezes the ramp: in-run reads are not possible, see the header)")
            mids, hvs = [], []
            for ms in MID_MS:
                if bp:
                    env.set({"humidity_pct": 20})
                r2, e2 = run_prog(w, "item1_%d" % ms)
                if e2:
                    check(False, f"1/{ms}: ran: {type(e2).__name__}: {str(e2)[:300]}")
                    break
                mids.append((ms, r2))
                hvs.append(hum())
            if len(mids) == len(MID_MS):
                check_mid(mids, hvs)

        # ---- 2 ----
        if want(2):
            print("2: BP0117 reasons (nothing runs on the pod)")
            if bp:
                # an instance that was started and stopped: a second bme280 at 0x77 on the same pins
                try:
                    bp.sensors.start("bme280", instance="env2", pins={"sda": SDA, "scl": SCL}, address=0x77)
                    bp.sensors.stop("env2")
                except Exception as exc:   # noqa: BLE001
                    print("   (env2 start/stop failed:", str(exc)[:150], ")")
            for n, reason, words in (("r_ghost", "target", ["ghost"]), ("r_stopped", "target", ["env2"]), ("r_param", "target", ["nope"]),
                                     ("r_sine0", "segments", []), ("r_many", "too_many", [])):
                res, exc = run_prog(w, n)
                if exc is None:
                    check(False, f"2: {n} was accepted (should be BP0117 {reason}); status {res.get('status') if res else None}")
                else:
                    check_refusal(n, exc, reason, words)
            if bp:
                try:
                    bp.sensors.load_stimulus({"format": 1, "kind": "stimulus", "name": "slow", "signals": {
                        "pressure_pa": [{"shape": "ramp", "start": 100000, "end": 102000, "duration_s": 20}]}})
                    bp.sensors.start_stimulus()
                    check(bool(bp.sensors.status().get("stimulus", {}).get("running")), "2: the loaded stimulus runs on env.pressure_pa")
                except Exception as exc:   # noqa: BLE001
                    check(False, f"2: loaded stimulus started: {type(exc).__name__}: {str(exc)[:200]}")
            res, exc = run_prog(w, "r_loaded")
            if exc is None and not REPLAY:
                check(False, f"2: r_loaded was accepted (should be BP0117 stim_loaded); status {res.get('status') if res else None}")
            elif exc is not None:
                check_refusal("r_loaded", exc, "stim_loaded", ["pressure_pa"])
            if bp:
                try:
                    bp.sensors.stop_stimulus()
                except Exception as exc:   # noqa: BLE001
                    print("   stop_stimulus:", str(exc)[:100])
                try:
                    res, exc = run_prog(w, "r_loaded")
                    check(exc is None and res.get("status") == "done", f"2: once the loaded stimulus is stopped the same program runs ({exc})")
                except Exception as exc2:   # noqa: BLE001
                    check(False, f"2: rerun after stop: {exc2}")

        # ---- 3 ----
        if want(3):
            print("3: GPIO monitor every 100 us + the ramp, timed LA6 writes, 1.2 s body" + (f" x{REPEAT}" if REPEAT > 1 else ""))
            tot = {"slipped": 0, "gaps": 0, "late": 0, "bounded": 0}
            for i in range(REPEAT):
                if bp:
                    bp.release_gpio(13, 6)
                    env.set({"humidity_pct": 20})
                res, exc = run_prog(w, "item3")
                if exc:
                    check(False, f"3: ran: {type(exc).__name__} {getattr(exc, 'code', '')}: {str(exc)[:300]}")
                    break
                r = check_item3(res, "3" if REPEAT == 1 else f"3#{i}")
                for k in tot:
                    tot[k] += r[k] or 0
                if bp:
                    hv = hum()
                    hwchk(hv is not None and 20 < hv <= 80, f"3: humidity after the run between 20 and 80 ({hv})")
            if REPEAT > 1:
                print("   totals over", REPEAT, "runs:", json.dumps(tot))

        # ---- 4 ----
        if want(4):
            print("4: stimulus_stop at 300 ms and stimulus_done()")
            if bp:
                env.set({"humidity_pct": 20, "temperature_c": 25})
            res, exc = run_prog(w, "item4")
            if exc:
                check(False, f"4: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                last, tlast = check_item4(res)
                if bp:
                    v1 = values()
                    time.sleep(0.3)
                    v2 = values()
                    print("   held values", json.dumps(v1), "then", json.dumps(v2))
                    hwchk(near(v1.get("humidity_pct"), last, 0.5) and near(v1.get("temperature_c"), 30, 0.5), f"4: sensor holds the stop values: humidity {v1.get('humidity_pct')} (last {last}), temperature {v1.get('temperature_c')} (30)")
                    hwchk(v1.get("humidity_pct") == v2.get("humidity_pct") and v1.get("temperature_c") == v2.get("temperature_c"),
                          "4: the values hold after the run (300 ms later the same)")

        # ---- 5 ----
        if want(5):
            print("5: data() linear + noise(), data() step, noise(None) then hold")
            if bp:
                env.set({"humidity_pct": 20, "temperature_c": 25})
            res, exc = run_prog(w, "item5a")
            if exc:
                check(False, f"5a: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                dl, nl = check_item5a(res)
                v = values()
                hwchk(near(v.get("humidity_pct"), dl, 0.5) and near(v.get("temperature_c"), nl, 0.5), f"5a: sensor holds the last values ({v.get('humidity_pct')} / {v.get('temperature_c')}; stimulus {dl} / {nl})")
            res, exc = run_prog(w, "item5b")
            if exc:
                check(False, f"5b: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                last = check_item5b(res)
                hwchk(near(hum(), last, 0.5), f"5b: sensor holds {last} ({hum()})")
            if bp:
                env.set({"temperature_c": 25})
            res, exc = run_prog(w, "item5c")
            if exc:
                check(False, f"5c: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                check_item5c(res)
    finally:
        if bp:
            for fn in (lambda: c({"cmd": "sensor_stimulus_stop"}), lambda: bp.sensors.stop(),
                       lambda: bp.dac_stop(), lambda: bp.release_gpio(13, 6)):
                try:
                    fn()
                except Exception as exc:   # noqa: BLE001
                    print("cleanup:", str(exc)[:100])
            bp.close()
            print("NOTE: leave the pod this way: the sensor emulation FPGA image stays loaded; sensors stopped, LA13/LA6 released, no DAC.")
    print("SOME FAILED:" if fails else "ALL PASS", *fails, sep="\n  " if fails else " ")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
