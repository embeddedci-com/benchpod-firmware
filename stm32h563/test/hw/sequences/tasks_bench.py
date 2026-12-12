"""Hardware bench of tasks (`with task(...)`) through the raw sequence wire.
Pins: LA13 (body), LA8 (task), LA6 (third / safe_state); DUT off. Needs exclusive use of the pod while it runs.

    python3 tasks_bench.py [connection]
"""
import json
import os
import sys

from embeddedci.benchpod import BenchPod
from embeddedci.benchpod.sequences.wire import SequenceWire

CONN = next((a for a in sys.argv[1:] if not a.startswith("--")), os.environ.get("BENCHPOD_CONNECTION", "usb"))
fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


T1 = """
def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(8).low()
    try:
        bp.gpio(13).high()
        with task(name="blink"%s):
            sleep(5 * ms)
            bp.gpio(8).high()
            sleep(10 * ms)
            bp.gpio(8).low()
        sleep(10 * ms)
        bp.gpio(13).low()
    finally:
        bp.gpio(8).low()
"""

T3 = """
def f(bp):
    with task(name="a"):
        bp.gpio(13).high()
    bp.gpio(13).low()
"""

T4 = """
def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(6).low()
    try:
        with task(name="ack", join=True):
            bp.wait_for(rising(5), timeout=%d * ms)
            bp.gpio(6).high()
        for i in range(20):
            bp.gpio(13).high()
            sleep(1 * ms)
            bp.gpio(13).low()
            sleep(1 * ms)
    finally:
        bp.gpio(6).low()
"""

T5 = """
def f(bp):
    with setup():
        bp.gpio(13).low()
        bp.gpio(8).low()
        bp.gpio(6).low()
    with safe_state():
        bp.gpio(6).high()
    try:
        monitor(bp.gpio(13).read() == 0, every=100 * us, on_fail="%s", name="m")
        with task(name="hb"):
            for i in range(50):
                bp.gpio(8).high()
                sleep(500 * us)
                bp.gpio(8).low()
                sleep(500 * us)
        sleep(%d * ms)
        bp.gpio(13).high()
        sleep(%d * ms)
    finally:
        bp.gpio(13).low()
        bp.gpio(8).low()
"""

T6 = """
def f(bp):
    with setup():
        bp.gpio(8).low()
        bp.gpio(6).low()
    try:
        with task(name="fast", join=True):
            for i in range(100):
                bp.gpio(8).high()
                sleep(45 * us)
                bp.gpio(8).low()
                sleep(45 * us)
        sleep(2 * ms)
        bp.gpio(6).high()
        sleep(10 * ms)
    finally:
        bp.gpio(6).low()
"""


def steps_of(r):
    return r.get("steps") or []


def show(r, n=6):
    print("   status", r.get("status"), "tasks", json.dumps(r.get("tasks")),
          "faults", [(f.get("cat"), f.get("code"), str(f.get("msg") or f.get("message") or "")[:120]) for f in r.get("faults") or []])
    t = r.get("timing") or {}
    print("   timing misses", t.get("misses"), "max_late_us", t.get("max_late_us"), "fpga", json.dumps({k: (t.get("fpga") or {}).get(k) for k in ("broken", "lead_min_ns", "slack_ns")}))


def run(w, src, opts=None, args=None):
    try:
        w.compile(src)
    except Exception as exc:   # noqa: BLE001
        return {"compile_error": f"{type(exc).__name__}: {exc}"}
    try:
        return w.run(args or {}, async_=False, **({"options": opts} if opts else {}))
    except TypeError:
        return w.run(args or {}, async_=False)
    except Exception as exc:   # noqa: BLE001
        return {"run_error": f"{type(exc).__name__}: {exc}"}


def by(r, task=None, cmd="gpio"):
    return [s for s in steps_of(r) if s.get("cmd", cmd) == cmd and s.get("task") == task]


def main():
    bp = BenchPod(CONN)
    try:
        st = bp.status()
        raw = st if isinstance(st, dict) else getattr(st, "raw", {}) or {}
        print("firmware", raw.get("version"), "features_rev", raw.get("features_rev"))
        check((raw.get("features_rev") or 0) >= 37, "features_rev 37 (sequence_tasks)")
        w = SequenceWire(bp)

        print("1: task joined")
        r = run(w, T1 % ", join=True")
        if "compile_error" in r or "run_error" in r:
            check(False, f"1: {r}")
        else:
            show(r)
            print("   first step keys", sorted(steps_of(r)[0].keys()) if steps_of(r) else None)
            for s in steps_of(r):
                print("   ", {k: s.get(k) for k in ("i", "task", "sec", "cmd", "line", "at_us", "t_us", "late_us", "collided_with")})
            tk = (r.get("tasks") or [{}])[0]
            check(r.get("status") == "done", "1: run done")
            check(tk.get("end") == "done" and abs(float(tk.get("end_us") or 0) - 15000) < 100, f"1: task done at ~15 ms (end_us {tk.get('end_us')})")
            check(not any(s.get("collided_with") for s in steps_of(r)), "1: no collided_with")
            check((r.get("timing") or {}).get("misses") in (0, None), "1: no timing misses")

        print("2: task not joined")
        r = run(w, T1 % "")
        if "compile_error" in r or "run_error" in r:
            check(False, f"2: {r}")
        else:
            show(r)
            tk = (r.get("tasks") or [{}])[0]
            check(tk.get("end") == "cancelled" and abs(float(tk.get("end_us") or 0) - 10000) < 200, f"2: task cancelled at ~10 ms (end {tk.get('end')}, {tk.get('end_us')})")
            check(r.get("status") == "done", "2: run done")

        print("3: shared pin refused")
        r = run(w, T3)
        print("   ", str(r)[:400])
        check("BP0114" in str(r), "3: BP0114 seq_resource_shared")

        print("4a: task waits (times out at 30 ms) while the body runs a 1 ms square wave")
        r = run(w, T4 % 30)
        if "compile_error" in r or "run_error" in r:
            print("   ", str(r)[:400])
            check("wait_timeout" in str(r) or "BP" in str(r), "4a: refused or timed out cleanly")
        else:
            show(r)
            tk = (r.get("tasks") or [{}])[0]
            body = by(r, None)
            lates = [abs(float(s.get("late_us") or 0)) for s in body if s.get("late_us") is not None]
            print("   body gpio steps", len(body), "max |late_us|", max(lates) if lates else None)
            check(any(f.get("cat") == "wait_timeout" for f in r.get("faults") or []), "4a: wait_timeout fault")
            check(tk.get("end") == "failed", f"4a: task failed (end {tk.get('end')})")
            check((r.get("timing") or {}).get("misses") in (0, None), "4a: body had no timing misses while the task polled")
        print("4b: task waits 100 ms (longer than the 40 ms body): joined body waits for it")
        r = run(w, T4 % 100)
        if "compile_error" not in r and "run_error" not in r:
            show(r)

        print("5a: monitor + task, no violation (monitor fault mode)")
        r = run(w, T5 % ("fault", 60, 1))
        if "compile_error" in r or "run_error" in r:
            print("   ", str(r)[:400])
            check(False, "5a ran")
        else:
            show(r)
            m = (r.get("monitors") or [{}])[0]
            print("   monitor", json.dumps({k: m.get(k) for k in ("samples", "violations", "max_gap_us", "slipped", "max_slip_us", "tripped")}))
            task_g = by(r, 1) or [s for s in steps_of(r) if s.get("task")]
            lates = [abs(float(s.get("late_us") or 0)) for s in task_g if s.get("late_us") is not None]
            print("   task steps", len(task_g), "max |late_us|", max(lates) if lates else None)
        print("5b: monitor -> safe_state with a task running (body drives LA13 high at 20 ms)")
        r = run(w, T5 % ("safe_state", 20, 20))
        if "compile_error" in r or "run_error" in r:
            print("   ", str(r)[:400])
            check(False, "5b ran")
        else:
            show(r)
            ss = r.get("safe_state") or {}
            print("   safe_state", json.dumps(ss))
            check(ss.get("reason") == "monitor" and (ss.get("reaction_us") or 1e9) <= 65, f"5b: safe_state by the monitor within 65 us ({ss.get('reaction_us')})")
            check(all(t.get("end") in ("cancelled", "failed", "stopped", "tripped") for t in r.get("tasks") or []) and r.get("tasks"), f"5b: the task stopped ({[t.get('end') for t in r.get('tasks') or []]})")

        print("5c: the same monitor -> safe_state with NO task (baseline)")
        lines = (T5 % ("safe_state", 20, 20)).splitlines()
        k = next(n for n, x in enumerate(lines) if "with task(" in x)
        src = "\n".join(lines[:k] + lines[k + 6:]) + "\n"
        r = run(w, src)
        print("   safe_state", json.dumps(r.get("safe_state")) if isinstance(r, dict) else r, str(r.get("compile_error") or r.get("run_error") or "")[:200])
        print("5d: steps of 5a that were late or missed")
        r = run(w, T5 % ("fault", 60, 1))
        if "compile_error" not in r and "run_error" not in r:
            for x in steps_of(r):
                if abs(float(x.get("late_us") or 0)) > 3 or x.get("guarantee_broken") or x.get("ran_bounded"):
                    print("    ", {k2: x.get(k2) for k2 in ("i", "task", "iter", "line", "level", "late_us", "guarantee_broken", "ran_bounded", "collided_with")})

        print("6: task with 45 us hard steps, body step at 2 ms")
        for opts in (None, {"require": "hard"}, {"require": "bounded"}):
            r = run(w, T6, opts)
            print("   options", opts)
            if "compile_error" in r or "run_error" in r:
                print("   ", str(r)[:400])
                continue
            show(r)
            ts = [s for s in steps_of(r) if s.get("task")]
            broken = [s.get("i") for s in ts if s.get("guarantee_broken")]
            coll = [(s.get("i"), s.get("collided_with")) for s in steps_of(r) if s.get("collided_with")]
            rb = [s.get("i") for s in ts if s.get("ran_bounded")]
            print("   task steps", len(ts), "broken", broken[:6], "collided", coll[:4], "ran_bounded", rb[:6])
            if not opts:
                check(r.get("status") == "done", "6: run done")
    finally:
        try:
            for la in (6, 8, 13):
                bp.release_gpio(la)
        except Exception as exc:   # noqa: BLE001
            print("cleanup:", exc)
        bp.close()
    print("FAILED:" if fails else "all checks passed", *fails, sep="\n  ")


if __name__ == "__main__":
    main()
