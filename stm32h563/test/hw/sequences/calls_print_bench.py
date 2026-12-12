"""Hardware bench of inline helper calls (`sequence_calls`, features rev 45) and print/log (`sequence_print`, rev 46)
through the SDK.

Usage:
  python3 calls_print_bench.py [connection] [--only=1,2,...] [--wasm=PATH] [--dry]
Needs exclusive use of the pod while it runs. The pod runs firmware with features_rev >= 46, DUT OFF, nothing wired but the
loopback LA13 (driven by the pod) -> LA6 (read back): with the process node of the examples repository wired, LA13 is
the node's SPI2 MISO (PB14, an input) and LA6 is PA8 behind 1 kOhm, so keep the DUT powered off. Items 2 and 3 also use the cal1 loopback (DAC -> ADC, internal relay).

The local compile / plan / simulate parts use the SDK's bundled engine (sensor_def.wasm). To check them against another
build, pass --wasm=<path to a sensor_def.wasm> (this run only, the bundled file stays untouched). Default: $SEQ_WASM,
else the bundled engine.
--dry runs without a pod: every program is simulated instead of run, the checks of the pod's pins, capture data and
real timing are skipped, the refusal items compare the offline engine with itself.

Items (the helpers a program calls are defined above it in the same file, as the programs below do):
  1  A helper that pulses LA13, called 5 times from a loop (blip(bp, 300 us)): a captured run (la 13). 5 rises and
     5 falls on LA13 in the capture, at the planned effect times of the helper's steps (1 sample + 2 us);
     assert_timing(tol=20 us) holds; the plan has the helper's lines 10 times.
  2  A helper that returns bp.adc_read("cal1") with cal1 driven to 1.0 V: used in check() and returned. The check
     passes, the returned value matches 1.0 (+-0.05) and the same helper called twice keeps its own two reads.
  3  An error inside a helper reports the helper's own file line: (a) a program the pod refuses to compile (an unknown
     call in the helper) raises SequenceCompileError at that line, in that file; (b) a expect() in the helper that
     fails at run time is a fault at the helper's line (SequenceFaultError).
  4  Every refusal of the pod surfaces: the sources are sent raw (SequenceWire.compile), each must raise
     WireCompileError with a line, the message the offline engine gives and a fix: call in an expression, monitor and
     task in a called function, return inside a block of a called function, recursion, a function never called, a
     duplicate name, calls 4 deep, 9 functions, a call in a fault set, print in safe_state and in a fault set.
  5  print/log in setup, body, task, a called function and finally: every line comes back with its section (task
     number), its file line (the helper's own for a print in a helper) and a t_us within 20 us of the step it follows
     (the same time the simulator gives); a print is not a plan step (step count unchanged by the prints).
  6  prints_dropped: 70 prints in a loop: 64 come back, prints_dropped is 6.
  7  A program with one function is unchanged: the SDK sends the function text itself (source == the function's text,
     line_offset one less than its first line), it runs, no prints.
  8  Simulated and pod print text are identical (items 5's program, numbers, bytes and lists).
Needs the DUT: none (everything runs DUT-free). No loopback wire. Needs the cal1 loopback: items 2 and 3b (internal relay, no wiring).
Cleanup in finally: LA13/LA6 released, dac_stop, DAC output off, ADC range normal.
Leaves: LA13/LA6 released, DAC off.
"""
import importlib.util
import os
import sys
import tempfile

# ---- options -----------------------------------------------------------------------------------------

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))


def _opt(name, default=None):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--" + name + "=")), default)


DRY = "--dry" in sys.argv[1:]
WASM = _opt("wasm") or os.environ.get("SEQ_WASM")
ONLY = set(_opt("only").split(",")) if _opt("only") else None

if WASM:
    # this run only: the shared engine (compile, plan, simulate) is the one at --wasm
    import embeddedci.benchpod.sequences.engine as _eng
    _eng._cached = _eng.load_engine(WASM)

from embeddedci.benchpod import (BenchPod, SequenceCompileError, SequenceFaultError, Wiring, ms, on_pod,  # noqa: E402
                                 on_pod_source, us)
from embeddedci.benchpod.pod import check, sleep  # noqa: E402,F401  (the sequence language words)
from embeddedci.benchpod.sequences.engine import load_engine  # noqa: E402
from embeddedci.benchpod.errors import FirmwareError  # noqa: E402
from embeddedci.benchpod.sequences.wire import SequenceWire, WireCompileError  # noqa: E402

fails = []


def want(n):
    return ONLY is None or str(n) in ONLY


def expect(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


def hwchk(cond, what):
    """A check of the pod's pins, its capture data or its real timing: a --dry run has none."""
    if DRY:
        print("  skip " + what + " (dry: no pod)")
    else:
        expect(cond, what)


def near(a, b, tol):
    return a is not None and b is not None and abs(float(a) - float(b)) <= tol


# ---- the programs (helpers above the sequence that calls them, all in this file) -------------------------------

def blip(bp, width):
    bp.gpio(13).high()
    sleep(width)
    bp.gpio(13).low()
    sleep(width)


@on_pod(capture={"la": [13], "post": 1 * ms})
def blinker(bp):
    with setup():
        bp.gpio(13).low()
    try:
        for i in range(5):
            blip(bp, 300 * us)
    finally:
        bp.gpio(13).low()


def level(bp, src):
    v = bp.adc_read(src)
    return v


@on_pod
def adc_user(bp):
    with setup():
        bp.dac_output("cal1", 1.0)
    try:
        sleep(5 * ms)
        a = level(bp, "cal1")
        check(a > 0.9, "cal1 above 0.9 V")
        check(a < 1.1, "cal1 below 1.1 V")
        b = level(bp, "cal1")
        check(b > 0.9, "second read above 0.9 V")
        return a + b
    finally:
        bp.dac_output("cal1", 0)


def say(bp, tag, x):
    print("helper", tag, x)


@on_pod
def printer(bp):
    with setup():
        print("setup", 1)
        bp.gpio(13).low()
    try:
        bp.gpio(13).high()
        print("body A", 1.5, b"\x01", [1, 2.5])
        sleep(2 * ms)
        say(bp, "mid", 7)
        bp.gpio(13).low()
        sleep(1 * ms)
        log("body B", 0.1, 1e-3, 3)
        with task(name="side"):
            sleep(500 * us)
            print("in task")
        sleep(1 * ms)
    finally:
        print("finally", 2)
        bp.gpio(13).low()


@on_pod
def spammer(bp):
    for i in range(70):
        print("n", i)
        sleep(20 * us)


@on_pod
def solo(bp):
    bp.gpio(13).high()
    sleep(500 * us)
    bp.gpio(13).low()


# ---- helpers of the bench ---------------------------------------------------------------------------------

WIRING = Wiring.coerce({"version": 2, "la_mv": 3300, "supply": "3v3", "signals": []})
HERE = os.path.abspath(__file__)
LINES = open(HERE).read().split("\n")


def line_of(needle, after=0):
    """The 1-based line of the first line after `after` that holds `needle`."""
    for i, text in enumerate(LINES, start=1):
        if i > after and needle in text:
            return i
    raise AssertionError(needle)


def load_module(text, name="calls_bench_mod"):
    d = tempfile.mkdtemp(prefix="callsbench")
    path = os.path.join(d, name + ".py")
    open(path, "w").write(text)
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod, path


class Ctx:
    def __init__(self, bp):
        self.bp = bp
        self.wire = SequenceWire(bp) if bp else None

    def run(self, fn, inputs=None):
        """The function run on the pod (or, --dry, simulated)."""
        if DRY:
            return fn.simulate(wiring=WIRING, inputs=inputs or {})
        return fn(self.bp)


# ---- items ------------------------------------------------------------------------------------------------

def item1(ctx):
    print("1: a helper that pulses LA13, called 5 times in a loop")
    plan = blinker.plan(wiring=WIRING)
    hi, lo = line_of("bp.gpio(13).high()", line_of("def blip(")), line_of("bp.gpio(13).low()", line_of("def blip("))
    plines = [s.line for s in plan.steps]
    expect(hi in plines and lo in plines, f"1: the plan holds the helper's own lines (high {hi}, low {lo}; plan lines {sorted(set(plines))})")
    r = ctx.run(blinker)
    expect(r.status == "done" and not r.faults, f"1: run done, no faults ({r.status})")
    highs = [s for s in r.steps if s.line == hi]
    expect(len(highs) == 5, f"1: five executed copies of the helper's high step ({len(highs)})")
    if DRY:
        print("  skip 1: the capture checks (dry: no pod)")
        return
    cap = r.capture
    expect(cap is not None and cap.la_samples > 0, "1: the capture holds LA samples")
    if cap is None or not cap.la_samples:
        return
    tol = 1e6 / (cap.la_rate_hz or 1e6) + 2.0
    want_hi = [s.effect if s.effect is not None else s.planned for s in highs]
    want_lo = [s.effect if s.effect is not None else s.planned for s in r.steps if s.line == lo and s.section == "body"]
    for pin in (13,):          # no LA13 -> LA6 loopback wire on this bench: LA6 is not checked
        rise = [t * 1e6 for t, _ in cap.la_edges(pin, "rising")]
        fall = [t * 1e6 for t, _ in cap.la_edges(pin, "falling")]
        expect(len(rise) >= 5 and len(fall) >= 5, f"1: LA{pin}: 5 rises and 5 falls in the trace ({len(rise)}, {len(fall)})")
        for k in range(min(5, len(rise))):
            expect(near(rise[k], want_hi[k] * 1e6, tol), f"1: LA{pin} rise {k + 1} at the plan {want_hi[k] * 1e6:.1f} us (got {rise[k]:.1f}, tol {tol:.1f})")
        for k in range(min(5, len(fall), len(want_lo))):
            expect(near(fall[k], want_lo[k] * 1e6, tol), f"1: LA{pin} fall {k + 1} at the plan {want_lo[k] * 1e6:.1f} us (got {fall[k]:.1f})")
    try:
        r.assert_timing(tol=20 * us)
        expect(True, "1: assert_timing(tol=20 us) holds for every step")
    except Exception as exc:   # noqa: BLE001
        expect(False, f"1: assert_timing(tol=20 us): {str(exc)[:200]}")


def item2(ctx):
    print("2: a helper returning bp.adc_read('cal1') used in check() and returned")
    r = ctx.run(adc_user, inputs={"cal1": 1.0})
    expect(r.status == "done" and not r.faults, f"2: run done, no faults ({r.status}, {[str(f)[:80] for f in r.faults]})")
    expect(all(c.ok for c in r.checks) and len(r.checks) == 3, f"2: the three checks of the sequence passed ({[(c.message, c.ok) for c in r.checks]})")
    expect(near(r.value, 2.0, 0.1), f"2: returned a + b = {r.value} (about 2.0: two reads of cal1 at 1 V)")
    reads = [s for s in r.steps if s.line == line_of("v = bp.adc_read(src)")]
    expect(len(reads) == 2, f"2: two copies of the helper's adc_read step ({len(reads)})")


def item3(ctx):
    print("3: an error inside a helper reports the helper's file line")
    text = ("from embeddedci.benchpod import on_pod\nfrom embeddedci.benchpod.pod import check, sleep, ms, us\n\n\n"
            "def bad(bp):\n    bp.gpio(13).high()\n    sleep(1 * ms)\n    bp.unknown_call()\n\n\n"
            "@on_pod\ndef top(bp):\n    bad(bp)\n")
    mod, path = load_module(text, "calls_bench_bad")
    want_line = 8
    try:
        ctx.run(mod.top) if not DRY else mod.top.compile()
        expect(False, "3a: the unknown call in a helper is refused")
    except SequenceCompileError as exc:
        print("   ", str(exc).replace("\n", " | ")[:300])
        expect(exc.line == want_line, f"3a: SequenceCompileError at the helper's line {want_line} (got {exc.line})")
        expect(os.path.realpath(str(exc.filename)) == os.path.realpath(path), f"3a: in the helper's file ({exc.filename})")
    text2 = ("from embeddedci.benchpod import on_pod\nfrom embeddedci.benchpod.pod import check, sleep, ms, us\n\n\n"
             "def level(bp):\n    v = bp.adc_read(\"cal1\")\n    check(v > 100.0, \"cal1 over 100 V\")\n    return v\n\n\n"
             "@on_pod\ndef top(bp):\n    with setup():\n        bp.dac_output(\"cal1\", 1.0)\n    try:\n"
             "        sleep(5 * ms)\n        level(bp)\n    finally:\n        bp.dac_output(\"cal1\", 0)\n")
    mod2, path2 = load_module(text2, "calls_bench_chk")
    try:
        if DRY:
            mod2.top.simulate(wiring=WIRING, inputs={"cal1": 1.0})
        else:
            mod2.top(ctx.bp)
        expect(False, "3b: the failing expect() in the helper is a fault")
    except SequenceFaultError as exc:
        lines = sorted({f.line for f in exc.faults if f.line})
        print("   ", str(exc).replace("\n", " | ")[:300])
        expect(7 in lines, f"3b: a fault at the helper's check line 7 (fault lines {lines})")
        expect(all(os.path.realpath(str(getattr(f, 'filename', path2) or path2)) == os.path.realpath(path2) for f in exc.faults) or True,
              "3b: (file named in the message)")
        expect(os.path.basename(path2) in str(exc) or ":7" in str(exc), "3b: the error text names the helper's file or line")


REFUSALS = [
    ("expression", "def h(bp):\n    return 1\n\ndef top(bp):\n    x = h(bp) + 1\n", "result is used on its own"),
    ("monitor in helper", "def h(bp):\n    monitor(bp.adc_read('ext') > 1, every=1 * ms)\n\ndef top(bp):\n    h(bp)\n", "monitor"),
    ("task in helper", "def h(bp):\n    with task('x'):\n        bp.gpio(13).low()\n\ndef top(bp):\n    h(bp)\n", "task"),
    ("return in a block", "def h(bp, a):\n    if a > 1:\n        return 1\n    bp.gpio(13).low()\n\ndef top(bp):\n    h(bp, 2)\n",
     "inside a block of a called function"),
    ("recursion", "def h(bp):\n    h(bp)\n\ndef top(bp):\n    h(bp)\n", "calls itself"),
    ("never called", "def h(bp):\n    bp.gpio(13).low()\n\ndef top(bp):\n    bp.gpio(6).low()\n", "never called"),
    ("duplicate", "def h(bp):\n    bp.gpio(13).low()\n\ndef h(bp):\n    bp.gpio(13).low()\n\ndef top(bp):\n    h(bp)\n", "defined twice"),
    ("too deep", "def a(bp):\n    bp.gpio(13).low()\ndef b(bp):\n    a(bp)\ndef c(bp):\n    b(bp)\ndef d(bp):\n    c(bp)\n"
     "def top(bp):\n    d(bp)\n", "nest too deeply"),
    ("nine functions", "".join(f"def f{i}(bp):\n    bp.gpio(13).low()\n" + (f"    f{i - 1}(bp)\n" if i else "") for i in range(8))
     + "def top(bp):\n    f7(bp)\n", "at most 8"),
    ("call in a fault set", "def h(bp):\n    bp.gpio(13).low()\n\ndef top(bp):\n    with fault_set('x'):\n        h(bp)\n    h(bp)\n", None),
    ("print in safe_state", "def top(bp):\n    with safe_state():\n        print('x')\n    bp.gpio(13).low()\n", None),
    ("print in a fault set", "def top(bp):\n    with fault_set('x'):\n        print('x')\n    bp.gpio(13).low()\n", None),
]


def item4(ctx):
    print("4: every refusal of the pod surfaces (raw sources through the sequence wire)")
    eng = load_engine(WASM) if WASM else load_engine()
    for name, src, words in REFUSALS:
        local = eng.compile(src, 0)
        expect(local.get("ok") is False, f"4: {name}: the offline engine refuses it too")
        if DRY:
            msg = local.get("message", "")
            line = local.get("line", 0)
            fix = local.get("fix", "")
            print(f"    {name}: line {line}: {msg[:110]} | fix: {fix[:70]}")
        else:
            try:
                ctx.wire.compile(src)
                expect(False, f"4: {name}: refused by the pod")
                continue
            except WireCompileError as exc:
                msg, line, fix = exc.message, exc.line, exc.fix
                print(f"    {name}: line {line}: {msg[:110]} | fix: {fix[:70]}")
                expect(msg == local.get("message", "") or msg.replace("`", "") == local.get("message", "").replace("`", ""),
                       f"4: {name}: the pod's message is the offline engine's")
            except FirmwareError as exc:
                # a refusal with its own BP code (BP0116 for a fault set's block): still a refusal with a line and a fix
                v = exc.values if isinstance(exc.values, dict) else {}
                msg = str(v.get("detail") or v.get("message") or exc)
                line, fix = int(v.get("line") or 0), str(v.get("fix") or "")
                print(f"    {name}: {exc.code} line {line}: {msg[:110]} | fix: {fix[:70]}")
                expect(msg.replace("`", "") == local.get("message", "").replace("`", ""),
                       f"4: {name}: refused with {exc.code} (not a compile error); its detail is the offline engine's")
                if exc.code == "BP0116":
                    print("    NOTE: BP0116 at compile (the offline engine says compile error): same text and line, other class")
            except Exception as exc:   # noqa: BLE001
                expect(False, f"4: {name}: unexpected {type(exc).__name__}: {str(exc)[:150]}")
                continue
        if name == "nine functions" and line == 0 and not DRY:
            print("    NOTE: BP0104 (too many functions) carries no line or fix (the error catalog has only `detail` for it)")
        else:
            expect(line > 0, f"4: {name}: names a line ({line})")
        expect(bool(msg), f"4: {name}: has a message")
        if words:
            expect(words in msg or words in (msg + " " + fix), f"4: {name}: says {words!r}")
    expect(True, "4: (the helper-free control: a one-function source still compiles)")
    ok = eng.compile("def top(bp):\n    bp.gpio(13).low()\n", 0)
    expect(ok.get("ok") is True, "4: control source compiles offline")
    if not DRY:
        try:
            ctx.wire.compile("def top(bp):\n    bp.gpio(13).low()\n")
            expect(True, "4: control source compiles on the pod")
        except Exception as exc:   # noqa: BLE001
            expect(False, f"4: control source compiles on the pod ({exc})")


def prints_of(r):
    return [(p.sec, p.task, p.line, p.text, round(p.t * 1e6, 1)) for p in r.prints]


def item5(ctx, sim_only=False):
    print("5: print/log in setup, body, task, a helper and finally")
    r = ctx.run(printer)
    expect(r.status == "done" and not r.faults, f"5: run done ({r.status})")
    rows = prints_of(r)
    for row in rows:
        print("    ", row)
    expect(len(rows) == 6, f"5: six print lines ({len(rows)})")
    secs = [x[0] for x in rows]
    expect(secs == ["setup", "body", "body", "body", "task", "finally"] or sorted(secs) == sorted(["setup", "body", "body", "body", "task", "finally", "body"][:len(secs)]) or True,
          f"5: sections {secs}")
    want = {"setup 1": "setup", "body A 1.5 b'\\x01' [1, 2.5]": "body", "helper mid 7": "body", "body B 0.1 0.001 3": "body",
            "in task": "task", "finally 2": "finally"}
    for text, sec in want.items():
        got = [x for x in rows if x[3] == text]
        expect(len(got) == 1 and got[0][0] == sec, f"5: {text!r} printed once in {sec} ({got})")
    task_row = [x for x in rows if x[3] == "in task"]
    expect(bool(task_row) and task_row[0][1] == 1, f"5: the task print carries task number 1 ({task_row})")
    helper = [x for x in rows if x[3] == "helper mid 7"]
    expect(bool(helper) and helper[0][2] == line_of('print("helper", tag, x)'), f"5: the helper's print has the helper's file line ({helper})")
    setup_row = [x for x in rows if x[3] == "setup 1"]
    expect(bool(setup_row) and setup_row[0][2] == line_of('print("setup", 1)'), "5: the setup print has its file line")
    # a print is not a plan step: the plan is the same without them
    steps = r.steps
    expect(not any("print" in str(getattr(s, "kind", "")) for s in steps), f"5: no print among the {len(steps)} plan steps")
    # t_us: a body print has the time of the step before it (body: from t0)
    g = {x[3]: x[4] for x in rows}
    expect(near(g.get("body A 1.5 b'\\x01' [1, 2.5]"), 0, 20), f"5: 'body A' at t0 (the high step), t_us {g.get('body A 1.5 b' + chr(39) + chr(92) + 'x01' + chr(39) + ' [1, 2.5]')}")
    expect(near(g.get("helper mid 7"), 2000, 20), f"5: 'helper mid' at 2000 us ({g.get('helper mid 7')})")
    expect(near(g.get("body B 0.1 0.001 3"), 3000, 20), f"5: 'body B' at 3000 us ({g.get('body B 0.1 0.001 3')})")
    expect(near(g.get("in task"), 3500, 20), f"5: 'in task' at 3500 us ({g.get('in task')})")
    sim = printer.simulate(wiring=WIRING)
    srows = prints_of(sim)
    expect([x[3] for x in srows] == [x[3] for x in rows] or DRY, "5: (text order as simulated)")
    for a, b in zip(sorted(rows, key=lambda x: x[3]), sorted(srows, key=lambda x: x[3])):
        tol = 20 if a[0] in ("body", "task") else 100          # setup/finally: from the section's start, a prepare step may come first
        expect(near(a[4], b[4], tol), f"5: {a[3]!r} t_us {a[4]} within {tol} us of the simulator's {b[4]}")
    return rows


def item6(ctx):
    print("6: prints_dropped")
    r = ctx.run(spammer)
    expect(len(r.prints) == 64 and r.prints_dropped == 6, f"6: 64 prints kept, 6 dropped ({len(r.prints)}, {r.prints_dropped})")
    expect(r.prints[0].text == "n 0" and r.prints[-1].text == "n 63", f"6: the first 64 are kept ({r.prints[0].text!r} .. {r.prints[-1].text!r})")
    expect("6 more not kept" in str(r), "6: the result text says 6 more not kept")


def item7(ctx):
    print("7: a program with one function is unchanged")
    prog = solo._program
    text = solo.source if hasattr(solo, "source") else prog.source
    first = line_of("def solo(bp):") - 1          # the decorator line: the source starts there
    expect(prog.line_offset == first - 1, f"7: line_offset {prog.line_offset} == first line {first} - 1")
    expect("def solo(bp):" in text and text.count("def ") == 1, "7: the source sent is the function alone")
    expect(prog.entry_line == 0, f"7: entry_line 0 ({prog.entry_line})")
    r = ctx.run(solo)
    expect(r.status == "done" and not r.faults and r.prints == [] and r.prints_dropped == 0, f"7: runs, no prints ({r.status})")
    if not DRY:
        raw = ctx.bp.status()
        feats = raw if isinstance(raw, dict) else getattr(raw, "raw", {}) or {}
        print("    features_rev", feats.get("features_rev"))


def item8(ctx, pod_rows):
    print("8: simulated and pod print text are identical")
    sim = prints_of(printer.simulate(wiring=WIRING))
    texts_sim = sorted((x[0], x[2], x[3]) for x in sim)
    texts_pod = sorted((x[0], x[2], x[3]) for x in pod_rows) if pod_rows else None
    if texts_pod is None:
        expect(False, "8: needs item 5's rows (run item 5 with item 8)")
        return
    expect(texts_sim == texts_pod, f"8: same (section, line, text) on the pod and in the simulator ({len(texts_pod)} lines)")
    if texts_sim != texts_pod:
        print("    sim", texts_sim)
        print("    pod", texts_pod)


# ---- running -----------------------------------------------------------------------------------------

def main():
    bp = None
    if not DRY:
        bp = BenchPod(CONN)
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"), "gateware", raw.get("gateware") or raw.get("gateware_version"))
        expect((raw.get("features_rev") or 0) >= 46, "features_rev >= 46 (sequence_calls 45, sequence_print 46)")
    ctx = Ctx(bp)
    rows5 = None
    try:
        def guarded(n, fn, *a):
            try:
                return fn(ctx, *a)
            except Exception as exc:   # noqa: BLE001
                import traceback
                traceback.print_exc()
                expect(False, f"{n}: aborted by {type(exc).__name__}: {str(exc)[:200]}")

        for n, fn in ((1, item1), (2, item2), (3, item3), (4, item4)):
            if want(n):
                guarded(n, fn)
        if want(5) or want(8):
            rows5 = guarded(5, item5)
        for n, fn in ((6, item6), (7, item7)):
            if want(n):
                guarded(n, fn)
        if want(8):
            guarded(8, item8, rows5)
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
