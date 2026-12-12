"""Hardware bench of fault sets (`with fault_set(...)`, `fault_on`, `fault_off`), through the raw sequence wire.

Usage: python3 fset_bench.py [connection] [--only=1,3,7] [--sda=2] [--scl=1] [--no-sensor] [--dump=DIR] [--replay=DIR]
Needs exclusive use of the pod while it runs. Wiring: LA13 and LA6 free outputs, no DUT power.
CAN runs in internal loopback with a responder 0x7DF -> 0x100.
Sensor: the bundled bmp280 as instance "env" on LA2 (sda) / LA1 (scl), no pull-ups, only so that
sensor_fault no_response has an instance; if it cannot start the sets run with gpio + can.fault only.
--dump=DIR writes the programs (an offline compile check), --replay=DIR reads results saved elsewhere instead of using a pod.

Items:
  1  set {LA13 low (setup drove it high), sensor no_response, can.fault skip 0x100}: fault_on, ~360 ms with CAN
     requests from the program, fault_off. In-program: LA13 reads 1/0/1 and 1 in finally, can_status applied counts
     while on, rule gone after. Host (async run, polled mid-window): LA13 low, sensor fault listed, rule present;
     after: LA13 high, no sensor fault, no rule, replies seen = requests outside the window.
  2  set left on at the body's end: off with source "end" before finally; finally sees LA13 high, no CAN rule;
     LA6 (not written by setup) goes back to released.
  3  monitor trip -> safe_state while a set is on: order safe_state, set restores, finally.
  4  fault_active() in an if; a task that switches a set (body reads LA13 at on and off times).
  5  refusals: BP0114 (body, and a task, drives a set's pin), BP0116 (non-fault call, sleep in a set, 5 sets, 9 actions).
  6  a program without sets: no fault_sets, same shape.
  Items 7-10 are for when=/until=/duration= on sampled conditions:
  7  when=bp.gpio(13).read()==1 (every 100 us), duration=2 ms, set drives LA6 low; the body raises LA13 at 5 ms:
     on 0-400 us after the rise (expected: about 100-200), sources when then duration, on for 2 ms, LA6 restored.
  8  until=LA13 read after a fault_on: off with source until, LA6 back.
  9  when=bp.adc_read("cal1") > 1.5 every 500 us with a DAC ramp on cal1 (routed by the host 100 ms before the run:
     a monitor needs the ADC route 20 ms old at its start): switch within ~1.5 ms of the crossing step, load_pct < 40.
  10 rising()/falling()/edge() run; can_frame() and repeat=True answer BP0099 (not supported yet).
  Items 1-6: in-program reads only (the pod refuses other commands during a run, BP0105).
Cleanup in finally: sensors stopped, CAN fault rules/responder/CAN stopped, LA13 + LA6 released.
Leaves the FPGA emulation image loaded when the sensor started.
"""
import json
import os
import sys
import time

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))


def _opt(name, default=None):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--" + name + "=")), default)


SDA, SCL = int(_opt("sda", 2)), int(_opt("scl", 1))
NO_SENSOR = "--no-sensor" in sys.argv
DUMP, REPLAY = _opt("dump"), _opt("replay")
ONLY = set(_opt("only").split(",")) if _opt("only") else None
REPEAT = int(_opt("repeat", 1))


def want(n):
    return ONLY is None or str(n) in ONLY


def pinchk(cond, what):
    """A check of a level the pod's pins produce: a saved replay has no pins."""
    if REPLAY:
        print("  skip " + what + " (replay: no pod pins)")
    else:
        check(cond, what)

fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


# ---- programs ----------------------------------------------------------------------------------------

REQ = "        bp.can.write(0x7DF, [2, 1, 0])\n"


def p_item1(sensor):
    sens = '        bp.sensor.fault("env", "no_response")\n' if sensor else ""
    src = 'def f(bp):\n    with setup():\n        bp.gpio(13).high()\n    with fault_set("bad"):\n        bp.gpio(13).low()\n'
    src += sens + '        bp.can.fault(0x100, "skip")\n    try:\n'
    src += "        a = bp.gpio(13).read()\n" + REQ + "        sleep(10 * ms)\n" + REQ + "        sleep(20 * ms)\n"
    src += '        fault_on("bad")\n        sleep(5 * ms)\n        b = bp.gpio(13).read()\n'
    for _ in range(4):
        src += REQ + "        sleep(90 * ms)\n"
    src += '        s_on = bp.can.status()\n        fault_off("bad")\n        sleep(5 * ms)\n        c = bp.gpio(13).read()\n'
    src += REQ + "        sleep(10 * ms)\n" + REQ + "        sleep(10 * ms)\n        s_off = bp.can.status()\n"
    src += "    finally:\n        e = bp.gpio(13).read()\n"
    return src


P_ITEM2 = '''def f(bp):
    with setup():
        bp.gpio(13).high()
    with fault_set("bad"):
        bp.gpio(13).low()
        bp.can.fault(0x100, "skip")
    with fault_set("lost"):
        bp.gpio(6).high()
    try:
        fault_on("bad")
        fault_on("lost")
        sleep(5 * ms)
        a = bp.gpio(13).read()
        sleep(5 * ms)
    finally:
        b = bp.gpio(13).read()
        s = bp.can.status()
'''

P_ITEM3 = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with safe_state():
        bp.can.write(0x7E0, [1])
    with fault_set("bad"):
        bp.gpio(6).low()
        bp.can.fault(0x100, "skip")
    try:
        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail="safe_state", name="m")
        sleep(2 * ms)
        fault_on("bad")
        sleep(8 * ms)
        bp.gpio(13).high()
        sleep(50 * ms)
    finally:
        a = bp.gpio(6).read()
        s = bp.can.status()
'''

P_ITEM4A = '''def f(bp):
    with setup():
        bp.gpio(13).high()
    with fault_set("bad"):
        bp.gpio(13).low()
    try:
        x = 5
        y = 5
        fault_on("bad")
        sleep(2 * ms)
        if fault_active("bad"):
            x = 1
        else:
            x = 0
        fault_on("bad")
        fault_off("bad")
        sleep(1 * ms)
        if fault_active("bad"):
            y = 1
        else:
            y = 0
        return x * 10 + y
    finally:
        bp.gpio(6).low()
'''

P_ITEM4B = '''def f(bp):
    with setup():
        bp.gpio(13).high()
    with fault_set("bad"):
        bp.gpio(13).low()
        bp.can.fault(0x100, "skip")
    try:
        with task(name="sw", join=True):
            sleep(10 * ms)
            fault_on("bad")
            sleep(10 * ms)
            fault_off("bad")
        sleep(5 * ms)
        a = bp.gpio(13).read()
        sleep(10 * ms)
        b = bp.gpio(13).read()
        sleep(10 * ms)
        c = bp.gpio(13).read()
        sleep(5 * ms)
    finally:
        bp.gpio(6).low()
'''

# 4b: the task is not joined in the way above (join waits for it before the body's reads). The body must read while the
# task's window is open, so the real program does not join.
P_ITEM4B = P_ITEM4B.replace('with task(name="sw", join=True):', 'with task(name="sw"):')

P_NOSET = '''def f(bp):
    with setup():
        bp.gpio(13).low()
    try:
        bp.gpio(13).high()
        sleep(2 * ms)
        bp.gpio(13).low()
        sleep(1 * ms)
    finally:
        bp.gpio(6).low()
'''

R_BODY_PIN = '''def f(bp):
    with fault_set("x"):
        bp.gpio(13).low()
    try:
        bp.gpio(13).high()
        fault_on("x")
        sleep(1 * ms)
    finally:
        pass
'''
R_TASK_PIN = '''def f(bp):
    with fault_set("x"):
        bp.gpio(13).low()
    try:
        with task(name="t"):
            bp.gpio(13).high()
        fault_on("x")
        sleep(1 * ms)
    finally:
        pass
'''
R_NON_FAULT = '''def f(bp):
    with fault_set("x"):
        bp.ping()
    try:
        sleep(1 * ms)
    finally:
        pass
'''
R_SLEEP = '''def f(bp):
    with fault_set("x"):
        sleep(1 * ms)
    try:
        sleep(1 * ms)
    finally:
        pass
'''
R_FIVE = "def f(bp):\n" + "".join('    with fault_set("s%d"):\n        bp.gpio(%d).low()\n' % (i, i + 1) for i in range(5)) + \
    "    try:\n        sleep(1 * ms)\n    finally:\n        pass\n"
R_NINE = 'def f(bp):\n    with fault_set("x"):\n' + "".join("        bp.gpio(%d).low()\n" % (i + 1) for i in range(9)) + \
    "    try:\n        sleep(1 * ms)\n    finally:\n        pass\n"

P_ITEM7 = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with fault_set("hi", when=bp.gpio(13).read() == 1, duration=2 * ms, every=100 * us):
        bp.gpio(6).low()
    try:
        a = bp.gpio(6).read()
        sleep(5 * ms)
        bp.gpio(13).high()
        sleep(1500 * us)
        b = bp.gpio(6).read()
        sleep(3500 * us)
        c = bp.gpio(6).read()
        sleep(1 * ms)
    finally:
        d = bp.gpio(6).read()
'''

P_ITEM8 = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    with fault_set("a", until=bp.gpio(13).read() == 1, every=100 * us):
        bp.gpio(6).low()
    try:
        sleep(2 * ms)
        fault_on("a")
        sleep(2 * ms)
        a = bp.gpio(6).read()
        sleep(1 * ms)
        bp.gpio(13).high()
        sleep(1500 * us)
        b = bp.gpio(6).read()
        sleep(1 * ms)
    finally:
        c = bp.gpio(6).read()
'''

P_ITEM9 = '''def f(bp):
    with setup():
        bp.gpio(6).high()
    with fault_set("hi", when=bp.adc_read("cal1") > 1.5, duration=2 * ms, every=500 * us):
        bp.gpio(6).low()
    try:
        bp.dac_output("cal1", 0.5)
        sleep(3 * ms)
        bp.dac_output("cal1", 1.0)
        sleep(3 * ms)
        bp.dac_output("cal1", 1.3)
        sleep(3 * ms)
        bp.dac_output("cal1", 1.7)
        sleep(1800 * us)
        a = bp.gpio(6).read()
        sleep(3 * ms)
        b = bp.gpio(6).read()
        sleep(1 * ms)
    finally:
        bp.dac_stop()
'''


# 7p / 9p: items 7 and 9 with a plain monitor (a condition that never fails, the same read and every) instead of the
# fault set's when=: they run on main (no fault sets), to tell a monitor-vs-step effect that is there without sets.
P_ITEM7P = '''def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).high()
    try:
        monitor(bp.gpio(13).read() <= 1, every=100 * us, on_fail="fault")
        a = bp.gpio(6).read()
        sleep(5 * ms)
        bp.gpio(13).high()
        sleep(1500 * us)
        b = bp.gpio(6).read()
        sleep(3500 * us)
        c = bp.gpio(6).read()
        sleep(1 * ms)
    finally:
        d = bp.gpio(6).read()
'''

P_ITEM9P = '''def f(bp):
    with setup():
        bp.gpio(6).high()
    try:
        monitor(bp.adc_read("cal1") > -100, every=500 * us, on_fail="fault")
        bp.dac_output("cal1", 0.5)
        sleep(3 * ms)
        bp.dac_output("cal1", 1.0)
        sleep(3 * ms)
        bp.dac_output("cal1", 1.3)
        sleep(3 * ms)
        bp.dac_output("cal1", 1.7)
        sleep(1800 * us)
        a = bp.gpio(6).read()
        sleep(3 * ms)
        b = bp.gpio(6).read()
        sleep(1 * ms)
    finally:
        bp.dac_stop()
'''


def r_cond(cond):
    return 'def f(bp):\n    with fault_set("x", %s):\n        bp.gpio(6).low()\n    try:\n        sleep(1 * ms)\n    finally:\n        pass\n' % cond


R_RISING = r_cond("when=rising(13)")
R_FALLING = r_cond("when=falling(13)")
R_EDGE_UNTIL = r_cond("until=edge(13)")
R_CAN = r_cond("when=can_frame(0x123)")
R_REPEAT = r_cond("when=bp.gpio(13).read() == 1, repeat=True")

PROGRAMS = {"item1": p_item1(True), "item1_nosensor": p_item1(False), "item2": P_ITEM2, "item3": P_ITEM3,
            "item4a": P_ITEM4A, "item4b": P_ITEM4B, "item6": P_NOSET, "r_body_pin": R_BODY_PIN, "r_task_pin": R_TASK_PIN,
            "item7": P_ITEM7, "item8": P_ITEM8, "item9": P_ITEM9, "item7p": P_ITEM7P, "item9p": P_ITEM9P, "r_rising": R_RISING, "r_falling": R_FALLING,
            "r_edge_until": R_EDGE_UNTIL, "r_can": R_CAN, "r_repeat": R_REPEAT, "r_non_fault": R_NON_FAULT, "r_sleep": R_SLEEP, "r_five": R_FIVE, "r_nine": R_NINE}


# ---- result helpers ----------------------------------------------------------------------------------

def steps(res, cmd=None, sec=None):
    return [s for s in res.get("steps") or [] if (cmd is None or s.get("cmd") == cmd) and (sec is None or s.get("sec") == sec)]


def reads(res, sec):
    """The values of the gpio reads of a section, in program order (step index)."""
    out = [s for s in steps(res, "gpio", sec) if isinstance(s.get("data"), dict) and "value" in s["data"]]
    return [float(s["data"]["value"]) for s in sorted(out, key=lambda s: s.get("i", 0))]


def statuses(res, sec):
    out = [s for s in steps(res, "can_status", sec) if isinstance(s.get("data"), dict)]
    return [s["data"] for s in sorted(out, key=lambda s: s.get("i", 0))]


def rules(d):
    return (d or {}).get("faults") or []


def fsets(res):
    return {f["name"]: f for f in res.get("fault_sets") or []}


def pos(res, pred):
    return [k for k, s in enumerate(res.get("steps") or []) if pred(s)]


def show(res, name):
    print("   status", res.get("status"), "faults", [(f.get("cat"), str(f.get("message") or f.get("msg"))[:100]) for f in res.get("faults") or []])
    print("   fault_sets", json.dumps(res.get("fault_sets")))


# ---- checks (pure functions of the result, so they run on a replayed result too) --------------------------

def check_item1(res, sensor):
    show(res, "1")
    check(res.get("status") == "done" and not res.get("faults"), "1: run done, no faults")
    check(reads(res, "body") == [1.0, 0.0, 1.0], f"1: LA13 reads high, low while on, high after: {reads(res, 'body')}")
    check(reads(res, "finally") == [1.0], f"1: finally sees LA13 high: {reads(res, 'finally')}")
    st = statuses(res, "body")
    check(len(st) == 2, f"1: two can_status reads ({len(st)})")
    if len(st) == 2:
        print("   can_status while on:", json.dumps(rules(st[0])), "after:", json.dumps(rules(st[1])))
        r0 = rules(st[0])
        check(len(r0) == 1 and r0[0].get("id") == 256 and r0[0].get("matched") == 4 and r0[0].get("applied") == 4,
              "1: while on: rule 0x100 skip matched 4 applied 4 (the 4 replies to the requests in the window)")
        check(not rules(st[1]), "1: after fault_off the CAN rule is gone")
    fs = fsets(res).get("bad") or {}
    sw = fs.get("switches") or []
    check(len(sw) == 2 and sw[0].get("on") is True and sw[1].get("on") is False and all(w.get("source") == "step" for w in sw)
          and fs.get("switch_count") == 2 and fs.get("noop") == 0, "1: fault_sets bad: on, off by steps, 2 switches, 0 noop")
    if len(sw) == 2:
        dt = (sw[1]["t_us"] - sw[0]["t_us"]) / 1000.0
        check(abs(dt - 365) < 25, f"1: on for about 365 ms ({dt:.1f})")
    n_act = 3 if sensor else 2
    fst = steps(res, sec="fault_set")
    check(len(fst) == 2 * n_act, f"1: {2 * n_act} set steps ran ({len(fst)}): {[s.get('cmd') for s in fst]}")
    check(all(s.get("ok") for s in fst), "1: every action and restore ok")
    cmds = [s.get("cmd") for s in fst]
    want = (["gpio", "sensor_fault", "can_fault", "can_fault", "sensor_fault_clear", "gpio"] if sensor else ["gpio", "can_fault", "can_fault", "gpio"])
    check(cmds == want, f"1: actions in order, restores in reverse: {cmds}")


def check_item2(res):
    show(res, "2")
    check(res.get("status") == "done" and not res.get("faults"), "2: run done, no faults")
    fs = fsets(res)
    for n in ("bad", "lost"):
        sw = (fs.get(n) or {}).get("switches") or []
        check(len(sw) == 2 and sw[0].get("on") is True and sw[0].get("source") == "step" and sw[1].get("on") is False
              and sw[1].get("source") == "end" and "step" not in sw[1], f"2: {n}: on by a step, off with source \"end\"")
    check(reads(res, "body") == [0.0], f"2: LA13 low while on: {reads(res, 'body')}")
    check(reads(res, "finally") == [1.0], f"2: finally sees LA13 restored high: {reads(res, 'finally')}")
    st = statuses(res, "finally")
    check(len(st) == 1 and not rules(st[0]), "2: finally sees no CAN rule")
    last_set = max(pos(res, lambda s: s.get("sec") == "fault_set") or [-1])
    first_fin = min(pos(res, lambda s: s.get("sec") == "finally") or [10 ** 9])
    check(last_set >= 0 and last_set < first_fin, f"2: all set steps (restores) before the first finally step ({last_set} < {first_fin})")
    fst = [s for s in steps(res, sec="fault_set")]
    check(len(fst) == 6, f"2: 3 actions + 3 restores ran ({len(fst)})")


def check_item3(res):
    show(res, "3")
    ss = res.get("safe_state") or {}
    print("   safe_state", json.dumps(ss))
    check(ss.get("reason") == "monitor", f"3: safe_state by the monitor ({ss.get('reason')})")
    fs = (fsets(res).get("bad") or {})
    sw = fs.get("switches") or []
    check(len(sw) == 2 and sw[0].get("on") and not sw[1].get("on") and sw[1].get("source") == "end", f"3: set on by a step, off by the trip (source end): {sw}")
    p_safe = pos(res, lambda s: s.get("sec") == "safe_state" and s.get("ran") is not False)
    p_set = pos(res, lambda s: s.get("sec") == "fault_set" and s.get("i") is not None)
    fst = steps(res, sec="fault_set")
    p_off = p_set[-2:]      # the 2 restores are the last set steps
    p_fin = pos(res, lambda s: s.get("sec") == "finally")
    print("   positions: safe_state", p_safe, "set steps", p_set, "finally", p_fin)
    check(bool(p_safe) and len(fst) == 4 and p_safe[-1] < min(p_off) and max(p_off) < min(p_fin or [10 ** 9]) and bool(p_fin),
          "3: order safe_state -> set restores -> finally")
    check(reads(res, "finally") == [1.0], f"3: finally sees LA6 restored high: {reads(res, 'finally')}")
    st = statuses(res, "finally")
    check(len(st) == 1 and not rules(st[0]), "3: finally sees no CAN rule")


def check_item4a(res):
    show(res, "4a")
    check(res.get("status") == "done" and not res.get("faults"), "4a: run done")
    check(res.get("value") == 10, f"4a: fault_active true while on (x=1), false after off (y=0): value {res.get('value')} (want 10)")
    fs = fsets(res).get("bad") or {}
    check(fs.get("switch_count") == 2 and fs.get("noop") == 1, f"4a: 2 switches and 1 noop (the second fault_on): {fs.get('switch_count')}/{fs.get('noop')}")


def check_item4b(res):
    show(res, "4b")
    check(res.get("status") == "done" and not res.get("faults"), "4b: run done")
    rd = reads(res, "body")
    print("   body reads (planned at 5, 15, 25 ms):", rd)
    sw = (fsets(res).get("bad") or {}).get("switches") or []
    check(len(sw) == 2 and all(w.get("task") == 1 and w.get("source") == "step" for w in sw) and sw[0].get("on") and not sw[1].get("on"),
          f"4b: both switches came from task 1: {sw}")
    t = (res.get("tasks") or [{}])[0]
    check(t.get("end") == "done", f"4b: task done ({t.get('end')})")
    check(rd == [1.0, 0.0, 1.0], "4b: body reads LA13 high (5 ms, before), low (15 ms, set on by the task), high (25 ms, off)")


def check_item6(res):
    show(res, "6")
    check(res.get("status") == "done" and not res.get("faults"), "6: run done, no faults")
    check("fault_sets" not in res, "6: no fault_sets member")
    check(len(steps(res)) >= 3 and all("sec" in s and "cmd" in s for s in steps(res)), "6: steps listed as before")
    print("   result keys", sorted(res.keys()))


def body_write_t(res, around_us):
    """When the body's LA13 write takes effect: the gpio write (no data) of the body planned near around_us."""
    c = [x for x in steps(res, "gpio", "body") if "data" not in x and abs(float(x.get("planned_us", -1e9)) - around_us) < 300]
    if not c:
        return None
    return float(c[0].get("effect_us", c[0].get("planned_us")))


def tchk(cond, what):
    """A timing check: a saved replay has the fake clock's times."""
    if REPLAY:
        print("  skip " + what + " (replay: fake clock)")
    else:
        check(cond, what)


def mon_of(res, switch):
    return [m for m in res.get("monitors") or [] if m.get("on_fail") == "fault_set" and m.get("switch") == switch]


def mon_costs(res):
    """Each monitor's sample cost as the pod measured it: read_ns (pre, write, post, check) and the gap/slip stats."""
    out = []
    for m in res.get("monitors") or []:
        out.append({k: m.get(k) for k in ("m", "every_us", "on_fail", "samples", "read_ns", "max_gap_us", "max_gap_at_us",
                                           "slipped", "max_slip_us") if k in m})
    return out


def repeat_summary(tag, results):
    """Per run: its timing faults and the steps late past their bound; then the counts."""
    late_runs = gap_runs = hard_fallback = 0
    for i, (res, exc) in enumerate(results):
        if exc:
            print(f"   {tag} run {i}: {type(exc).__name__} {getattr(exc, 'code', '')} {str(exc)[:200]}")
            continue
        fl = [f for f in res.get("faults") or [] if f.get("cat") == "timing"]
        other = [f for f in res.get("faults") or [] if f.get("cat") != "timing"]
        msgs = [f.get("message", "") for f in fl]
        late_runs += any("late" in m and "strobe" not in m for m in msgs)
        hard_fallback += any("not applied by the strobe" in m for m in msgs)
        gap_runs += any(f.get("monitor_gap") for f in fl)
        if fl or other or i == 0:
            print(f"   {tag} run {i}: status {res.get('status')} timing {msgs} other {[f.get('message') for f in other]}")
            print(f"      monitors {json.dumps(mon_costs(res))}")
            t = res.get("timing") or {}
            print(f"      timing max_late_us {t.get('max_late_us')} step {t.get('max_late_step')} load_pct {t.get('load_pct')}")
    n = len(results)
    print(f"   {tag}: {n} runs: step late {late_runs}, hard step ran bounded {hard_fallback}, monitor gap {gap_runs}")
    check(late_runs == 0 and hard_fallback == 0 and gap_runs == 0, f"{tag}: {n} runs without timing faults")


def check_item7(res):
    show(res, "7")
    print("   monitors", json.dumps(mon_costs(res)))
    check(res.get("status") == "done" and not res.get("faults"), "7: run done, no faults")
    fs = fsets(res).get("hi") or {}
    sw = fs.get("switches") or []
    check(len(sw) == 2 and sw[0].get("on") and sw[0].get("source") == "when" and not sw[1].get("on") and sw[1].get("source") == "duration",
          f"7: switches: on from when, off from duration: {[(w.get('on'), w.get('source')) for w in sw]}")
    check(fs.get("duration_us") == 2000, f"7: duration_us 2000 ({fs.get('duration_us')})")
    check(len(mon_of(res, "when")) == 1, "7: monitors lists the when= condition (on_fail fault_set, switch when)")
    if len(sw) == 2:
        tr = body_write_t(res, 5000)
        print("   LA13 rise (effect_us)", tr, "switch on t_us", sw[0]["t_us"], "off", sw[1]["t_us"])
        if tr is not None:
            d = sw[0]["t_us"] - tr
            print(f"   delay rise -> switch on: {d:.0f} us (expected: about 100-200)")
            tchk(0 <= d <= 400, f"7: switched on 0-400 us after the rise ({d:.0f} us)")
        else:
            check(False, "7: found the body's LA13 write step")
        dt = sw[1]["t_us"] - sw[0]["t_us"]
        tchk(1990 <= dt <= 2300, f"7: on for 2 ms ({dt:.0f} us)")
    pinchk(reads(res, "body") == [1.0, 0.0, 1.0], f"7: LA6 reads high, low while on (6.5 ms), high after (10 ms): {reads(res, 'body')}")
    pinchk(reads(res, "finally") == [1.0], f"7: finally sees LA6 restored high: {reads(res, 'finally')}")


def check_item8(res):
    show(res, "8")
    check(res.get("status") == "done" and not res.get("faults"), "8: run done, no faults")
    fs = fsets(res).get("a") or {}
    sw = fs.get("switches") or []
    check(len(sw) == 2 and sw[0].get("on") and sw[0].get("source") == "step" and not sw[1].get("on") and sw[1].get("source") == "until",
          f"8: on by fault_on (step), off by until: {[(w.get('on'), w.get('source')) for w in sw]}")
    check(len(mon_of(res, "until")) == 1, "8: monitors lists the until= condition")
    if len(sw) == 2:
        tr = body_write_t(res, 5000)
        print("   LA13 rise (effect_us)", tr, "switch off t_us", sw[1]["t_us"])
        if tr is not None:
            d = sw[1]["t_us"] - tr
            tchk(0 <= d <= 400, f"8: switched off 0-400 us after the rise ({d:.0f} us)")
    pinchk(reads(res, "body") == [0.0, 1.0], f"8: LA6 low while on (4 ms), high after the until (6.5 ms): {reads(res, 'body')}")
    pinchk(reads(res, "finally") == [1.0], f"8: finally sees LA6 high: {reads(res, 'finally')}")


def check_item9(res):
    show(res, "9")
    check(res.get("status") == "done" and not res.get("faults"), "9: run done, no faults")
    fs = fsets(res).get("hi") or {}
    sw = fs.get("switches") or []
    check(len(sw) == 2 and sw[0].get("source") == "when" and sw[1].get("source") == "duration", f"9: when then duration: {[(w.get('source')) for w in sw]}")
    m = mon_of(res, "when")
    print("   monitor", json.dumps(m[0] if m else None))
    lp = (res.get("timing") or {}).get("load_pct")
    check(lp is not None and float(lp) < 40, f"9: load_pct under 40 ({lp})")
    x = [s for s in steps(res, "dac_out", "body") if abs(float(s.get("planned_us", -1e9)) - 9000) < 300]
    if sw and x:
        tx = float(x[0].get("effect_us", x[0].get("planned_us")))
        d = sw[0]["t_us"] - tx
        print(f"   crossing step (1.7 V) effect {tx:.0f} us, switch on {sw[0]['t_us']:.0f} us: {d:.0f} us after")
        tchk(0 <= d <= 1500, f"9: switched on within 1.5 ms of the crossing step ({d:.0f} us)")
    else:
        check(False, "9: found the crossing dac step and a switch")
    pinchk(reads(res, "body") == [0.0, 1.0], f"9: LA6 low while on, high after: {reads(res, 'body')}")


def check_refusal(name, exc, code, words):
    text = f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc} {getattr(exc, 'values', '')}"
    print("   ", name, "->", text[:300])
    check(exc is not None and getattr(exc, "code", "") == code, f"5: {name} refused with {code} (got {getattr(exc, 'code', None)})")
    if words:
        check(all(w in text for w in words), f"5: {name} names {words}")


# ---- running ----------------------------------------------------------------------------------------

def run_prog(w, name, on_poll=None, async_=False, timeout_s=None):
    """-> (result dict, exception). Compile and run; a refusal comes back as the exception."""
    if REPLAY:
        p = os.path.join(REPLAY, name + ".json")
        d = json.load(open(p))
        if "error" in d:
            class E(Exception):
                code = d["error"].get("code", "")
                values = d["error"]
            return None, E(d["error"].get("msg", ""))
        return d, None
    try:
        w.compile(PROGRAMS[name])
        return w.run({}, async_=async_, timeout_s=timeout_s, on_poll=on_poll), None
    except Exception as exc:   # noqa: BLE001
        return None, exc


def main():
    if DUMP:
        os.makedirs(DUMP, exist_ok=True)
        for n, s in PROGRAMS.items():
            open(os.path.join(DUMP, n + ".py"), "w").write(s)
        print("dumped", len(PROGRAMS), "programs to", DUMP)
        return 0
    bp = w = None
    sensor = False
    if not REPLAY:
        from embeddedci.benchpod import BenchPod
        from embeddedci.benchpod.sequences.wire import SequenceWire
        bp = BenchPod(CONN)
        w = SequenceWire(bp)
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"))
        check((raw.get("features_rev") or 0) >= 38, "features_rev has the fault-set build (sets need format 4)")
    else:
        sensor = not NO_SENSOR
    c = bp.command if bp else None
    try:
        if bp:
            for p in (13, 6):
                bp.release_gpio(p)
            if any(want(n) for n in (1, 2, 3, 4)):
                c({"cmd": "can_start", "bitrate": 500000, "mode": "internal"})
                c({"cmd": "can_respond", "match_id": 0x7DF, "ext": False, "reply_id": 0x100, "reply_ext": False, "reply_data": [0, 1, 2, 3, 4, 5, 6, 7]})
            c({"cmd": "can_fault", "clear": True})
            if not NO_SENSOR and want(1):
                try:
                    bp.sensors.start("bmp280", instance="env", pins={"sda": SDA, "scl": SCL})
                    sensor = True
                except Exception as exc:   # noqa: BLE001
                    print("   sensor did not start, item 1 uses gpio + can.fault only:", str(exc)[:200])
            print("sensor emulation:", "env on LA%d/LA%d" % (SDA, SCL) if sensor else "none (gpio + can.fault only)")

        def drain():
            out = []
            while True:
                r = c({"cmd": "can_read", "max": 8}) or {}
                out += r.get("frames") or []
                if not r.get("pending") and not r.get("frames"):
                    return out

        def reset_state():
            for p in (13, 6):
                bp.release_gpio(p)
            c({"cmd": "can_fault", "clear": True})
            drain()

        def pin(n):
            return ((c({"cmd": "la_pins", "la": [n]}) or {}).get("pins") or [{}])[0]

        # ---- 1 ----
        if want(1):
            print("1: set {gpio 13 low, sensor no_response, can skip 0x100}, ~365 ms on, CAN requests inside (host reads only after the run: BP0105)")
            if bp:
                reset_state()
                drain()
            name = "item1" if sensor else "item1_nosensor"
            res, exc = run_prog(w, name, async_=True, timeout_s=10)
            if exc:
                check(False, f"1: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                check_item1(res, sensor)
                if bp:
                    time.sleep(0.1)
                    replies = [f for f in drain() if f.get("id") == 0x100]
                    check(len(replies) == 4, f"1: {len(replies)} replies seen on the bus: 4 = the 4 requests outside the window (the 4 inside were skipped)")
                    check(bp.read_gpio(13) == 1, "1: after the run LA13 reads high (setup's level)")
                    check(not rules(c({"cmd": "can_status"})), "1: host sees no CAN rule after the run")
                    if sensor:
                        flt = [f for i in (c({"cmd": "sensor_status"}) or {}).get("instances") or [] for f in i.get("faults") or []]
                        check(not flt, f"1: no sensor fault left ({flt})")


        # ---- 2 ----
        if want(2):
            print("2: sets left on at the body's end (LA13 low + CAN skip; LA6 high, not written by setup)")
            if bp:
                reset_state()
            res, exc = run_prog(w, "item2")
            if exc:
                check(False, f"2: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                check_item2(res)
                if bp:
                    p6, p13 = pin(6), pin(13)
                    print("   after: LA6", json.dumps(p6), "LA13", json.dumps(p13))
                    check(p6.get("function") == "none" and p6.get("gpio") is None, "2: LA6 is released again (as the run found it)")
                    check(p13.get("gpio") == "output" and p13.get("level") == 1, "2: LA13 still driven high (setup's write)")
                    check(not rules(c({"cmd": "can_status"})), "2: no CAN rule left")


        # ---- 3 ----
        if want(3):
            print("3: monitor on LA13 trips into safe_state with a set on")
            if bp:
                reset_state()
            res, exc = run_prog(w, "item3")
            if exc:
                check(False, f"3: ran: {type(exc).__name__}: {str(exc)[:300]}")
            else:
                check_item3(res)
                if bp:
                    check(not rules(c({"cmd": "can_status"})), "3: no CAN rule left")


        # ---- 4 ----
        if want(4):
            print("4a: fault_active() in an if")
            if bp:
                reset_state()
            res, exc = run_prog(w, "item4a")
            check_item4a(res) if not exc else check(False, f"4a: ran: {type(exc).__name__}: {str(exc)[:300]}")
            print("4b: a task switches a set (on at 10 ms, off at 20 ms); the body reads LA13 at 5, 15, 25 ms")
            if bp:
                reset_state()
            res, exc = run_prog(w, "item4b")
            check_item4b(res) if not exc else check(False, f"4b: ran: {type(exc).__name__}: {str(exc)[:300]}")


        # ---- 5 ----
        if want(5):
            print("5: refusals (nothing runs on the pod)")
            for n, code, words in (("r_body_pin", "BP0114", []), ("r_task_pin", "BP0114", []), ("r_non_fault", "BP0116", ["action"]),
                                   ("r_sleep", "BP0116", ["action"]), ("r_five", "BP0116", ["too_many"]), ("r_nine", "BP0116", ["too_many"])):
                res, exc = run_prog(w, n)
                if exc is None:
                    check(False, f"5: {n} was accepted (should be {code}); status {res.get('status') if res else None}")
                else:
                    check_refusal(n, exc, code, words)


        # ---- 6 ----
        if want(6):
            print("6: a program without sets")
            if bp:
                reset_state()
                cr = w.compile(PROGRAMS["item6"])
                print("   compile reply", json.dumps(cr.raw)[:300])
            res, exc = run_prog(w, "item6")
            check_item6(res) if not exc else check(False, f"6: ran: {type(exc).__name__}: {str(exc)[:300]}")

        # ---- 7 ----
        if want(7):
            print("7: when=LA13 read == 1 (every 100 us), duration 2 ms, the set drives LA6 low; the body raises LA13 at 5 ms")
            if bp:
                reset_state()
            res, exc = run_prog(w, "item7")
            check_item7(res) if not exc else check(False, f"7: ran: {type(exc).__name__}: {str(exc)[:300]}")
            if bp and not exc:
                p6 = pin(6)
                check(p6.get("gpio") == "output" and p6.get("level") == 1, f"7: after the run LA6 is driven high (setup's write): {p6.get('gpio')} {p6.get('level')}")

        # ---- 8 ----
        if want(8):
            print("8: until=LA13 read == 1 after fault_on; the body raises LA13 at 5 ms")
            if bp:
                reset_state()
            res, exc = run_prog(w, "item8")
            check_item8(res) if not exc else check(False, f"8: ran: {type(exc).__name__}: {str(exc)[:300]}")

        # ---- 9 ----
        if want(9):
            print("9: when=adc_read(cal1) > 1.5 every 500 us, DAC ramp on cal1 (host routes cal1 100 ms before the run)")
            if bp:
                reset_state()
                bp.dac_output("cal1", volts=0.5)
                bp.adc_read("cal1")
                time.sleep(0.1)
            res, exc = run_prog(w, "item9")
            if exc:
                print("   refused/failed:", type(exc).__name__, getattr(exc, "code", ""), str(exc)[:400], getattr(exc, "values", ""))
                check(False, f"9: ran: {type(exc).__name__} {getattr(exc, 'code', '')}")
            else:
                check_item9(res)

        # ---- 7p / 9p (plain monitors, run on main) and --repeat for 7 / 9 ----
        for tag, name, setup9 in (("7p", "item7p", False), ("9p", "item9p", True), ("7", "item7", False), ("9", "item9", True)):
            if not ((tag.endswith("p") and want(tag)) or (REPEAT > 1 and want(tag))):
                continue
            print(f"{tag}: {name} x{REPEAT}")
            results = []
            for i in range(REPEAT):
                if bp:
                    reset_state()
                    if setup9:
                        bp.dac_output("cal1", volts=0.5)
                        bp.adc_read("cal1")
                        time.sleep(0.1)
                results.append(run_prog(w, name))
            repeat_summary(tag, results)

        # ---- 10 ----
        if want(10):
            print("10: edges run; can_frame() and repeat=True are still refused (BP0099)")
            for n in ("r_rising", "r_falling", "r_edge_until"):
                res, exc = run_prog(w, n)
                if exc is not None:
                    print("   ", n, "->", f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc}"[:200])
                check(exc is None, f"10: {n} is accepted and runs (edge conditions are supported)")
            for n in ("r_can", "r_repeat"):
                res, exc = run_prog(w, n)
                if exc is None:
                    check(False, f"10: {n} was accepted (should be BP0099)")
                else:
                    print("   ", n, "->", f"{type(exc).__name__} {getattr(exc, 'code', '')} {exc}"[:200])
                    check(getattr(exc, "code", "") == "BP0099", f"10: {n} refused with BP0099 (got {getattr(exc, 'code', None)})")
    finally:
        if bp:
            for fn in (lambda: bp.sensors.stop(), lambda: c({"cmd": "can_fault", "clear": True}),
                       lambda: c({"cmd": "can_respond", "clear": True}), lambda: c({"cmd": "can_stop"}),
                       lambda: bp.dac_stop(), lambda: bp.release_gpio(13, 6)):
                try:
                    fn()
                except Exception as exc:   # noqa: BLE001
                    print("cleanup:", str(exc)[:100])
            bp.close()
            if sensor:
                print("NOTE: leave the pod this way: the sensor emulation FPGA image stays loaded.")
    print("FAILED:" if fails else "ALL PASS", *fails, sep="\n  " if fails else " ")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
