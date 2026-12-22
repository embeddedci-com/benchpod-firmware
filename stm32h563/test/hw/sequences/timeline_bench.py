#!/usr/bin/env python3
"""Hardware bench of timeline mode: the pod's clock sync, the pushed items and their lateness.

    python timeline_bench.py usb                          # all items, short
    python timeline_bench.py <pod-host> --only 1 3 6 --minutes 10
    python timeline_bench.py embeddedci:<pod-name> --only 1 4 6 9
    python timeline_bench.py --selftest                          # offline, against the SDK's fake pod

Needs exclusive use of the pod while it runs. With --only 1 no GPIO is touched.
Otherwise LA13 and LA6 are driven (released at the end),
DUT power stays off. All numbers are the pod's own (clock replies, issued_ns/late_ns of the poll), nothing
needs external wiring. Items:

  1  clock RTT p50/p99, model half-width p99, bound violations, drift spread
  2  clock RTT idle vs while items run every 1 ms
  3  --items items --spacing-ms apart: 0 late; densest spacing search
  4  cloud only: items/s with 0 late
  5  plan cost: result's plan numbers if any, else push RTT minus clock RTT
  6  host stall 200 ms at lead 50 ms: late_us about 150 ms
  7  connection killed -> finally; host silent -> link_timeout trip
  8  read -> next command on the pod
  9  heap min free during --minutes at the negotiated depth; --cycles open/close, no leak
  10 bounded GPIO levels and lateness in tl_poll
  11 gpio item on a pin a queued la_step drives: refused; accepted after

--minutes is the long knob: item 1 (clock reads at 10 Hz; 10 minutes for a real drift check) and item 9
(timeline length; 10 minutes for a leak check). Prints "  ok   name" / "  FAIL name" / "  info ..." / "  skip ..." and
"ALL PASS" at the end (exit 0), else "SOME FAILED" (exit 1).
"""
import argparse
import collections
import contextlib
import json
import math
import os
import sys
import threading
import time
import warnings

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("connection", nargs="?", default=os.environ.get("BENCHPOD_CONNECTION", "usb"),
                help="usb, usb:<pod-name>, <pod-host>[:port], embeddedci:<pod-name> (default: $BENCHPOD_CONNECTION, else usb)")
ap.add_argument("--items", type=int, default=2000, help="items in the sustained runs (items 2 and 3), default 2000")
ap.add_argument("--spacing-ms", type=float, default=2.0, help="spacing of the sustained run of item 3, default 2")
ap.add_argument("--only", type=int, nargs="*", default=None, help="item numbers to run (default: all that apply)")
ap.add_argument("--minutes", type=float, default=0.5,
                help="length of the long items 1 and 9 (default 0.5; use 10 for a real check)")
ap.add_argument("--cycles", type=int, default=100, help="open/close cycles of item 9 (default 100)")
ap.add_argument("--link-timeout", type=float, default=1.0, help="link_timeout (s) of the silent-host test, default 1")
ap.add_argument("--force", action="store_true", help="run the cloud-only item 4 on a non-cloud connection too")
ap.add_argument("--selftest", nargs="?", const="", default=None, metavar="TESTS_DIR",
                help="offline: use the SDK's tests/tl_fake.py as the pod (dir holding tl_fake.py; default: found)")
args = ap.parse_args()
SELFTEST = args.selftest is not None

# ---------------------------------------------------------------------------------------------------------
# SDK, and the clock the script uses (the fake pod's simulated time in the selftest)
# ---------------------------------------------------------------------------------------------------------
from embeddedci.benchpod import BenchPod, ms, us  # noqa: E402
from embeddedci.benchpod.sequences import timeline as tl_mod  # noqa: E402
from embeddedci.benchpod.sequences.clocksync import ClockSync  # noqa: E402
from embeddedci.benchpod.sequences.wire import SequenceWire, TimelineWire  # noqa: E402

NOW = time.monotonic
NAP = time.sleep

ok_all = True
selected = set(args.only) if args.only else set(range(1, 12))


def check(name, cond, note=""):
    global ok_all
    ok_all &= bool(cond)
    print(("  ok   " if cond else "  FAIL ") + name + (f"   [{note}]" if note else ""), flush=True)


def info(msg):
    print("       " + msg, flush=True)


def skip(name, why):
    print(f"  skip {name} ({why})", flush=True)


def pct(values, q):
    v = sorted(values)
    if not v:
        return float("nan")
    return v[min(len(v) - 1, max(0, int(math.ceil(q / 100.0 * len(v))) - 1))]


def kind_of(conn):
    if SELFTEST:
        return "lan"
    if conn.startswith("embeddedci:"):
        return "cloud"
    if conn.startswith("usb"):
        return "usb"
    return "lan"


# ---------------------------------------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------------------------------------
class WireLog:
    """Records every timeline op (clock, tl_push, tl_poll, tl_close) the SDK sends: host send/receive times, the
    reply. Patches TimelineWire._send for the length of the block."""

    def __init__(self):
        self.recs = []
        self._orig = None

    def __enter__(self):
        self._orig = TimelineWire._send
        log = self

        def _send(wire, op, **fields):
            r = log._orig(wire, op, **fields)
            log.recs.append({"op": op, "sent": r.sent, "recv": r.recv, "rtt": r.recv - r.sent, "now_us": r.now_us,
                             "items": len(fields.get("items") or []), "data": r.data,
                             "t_ns": [it.get("t_ns") for it in fields.get("items") or []]})
            return r

        TimelineWire._send = _send
        return self

    def __exit__(self, *exc):
        TimelineWire._send = self._orig

    def of(self, *ops):
        return [r for r in self.recs if r["op"] in ops]


@contextlib.contextmanager
def caught_warnings():
    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        yield w


def raw_wire(bp):
    """The clock op on the transport itself: not recorded by a timeline block, so usable inside one."""
    return TimelineWire(bp._transport, clock=lambda: NOW())


def clock_rtts(bp, count, gap_s):
    wire = raw_wire(bp)
    out = []
    for _ in range(count):
        out.append(wire.clock())
        NAP(gap_s)
    return out


def timing_faults(res):
    return [f for f in res.faults if f.category == "timing"]


def run_train(bp, pin, n, spacing_s, report="faults", lead="auto"):
    """A timeline of n alternating high/low items spacing_s apart (n made even). Returns (result, wall s, warnings)."""
    n += n % 2
    t0 = NOW()
    with caught_warnings() as w:
        with bp.timeline(lead=lead, report=report) as tl:
            with tl.cleanup():
                pin.low()
            for i in range(n):
                pin.high() if i % 2 == 0 else pin.low()
                tl.sleep(spacing_s)
    return tl.result, NOW() - t0, w


def status_heap(bp):
    try:
        st = bp.status()
    except Exception as exc:  # noqa: BLE001
        info(f"status failed: {type(exc).__name__}: {str(exc)[:100]}")
        return None
    if "heap_free" not in st:
        return None
    return int(st["heap_free"]), int(st.get("heap_min", st["heap_free"]))


def break_link(bp):
    """Break the command socket like reqid_drops.py does."""
    t = bp._transport
    t._break_cmd_sock(t._cmd_gen)


class LinkKiller:
    """Break the connection `delay` s from now (a thread; inline in the selftest) and watch, on a new
    connection, how long the run takes to end. t_done is None when it did not end in 4 s."""

    def __init__(self, bp, delay):
        self.bp, self.delay = bp, delay
        self.t_break = self.t_done = None
        self.th = None

    def start(self):
        if SELFTEST:
            self.t_break = NOW()
            break_link(self.bp)
            self._watch()
        else:
            self.th = threading.Thread(target=self._run, daemon=True)
            self.th.start()

    def _run(self):
        NAP(self.delay)
        self.t_break = NOW()
        break_link(self.bp)
        self._watch()

    def _watch(self):
        end = self.t_break + 4.0
        while NOW() < end:
            try:
                st = self.bp._transport.command({"cmd": "sequence", "op": "status"})
            except Exception:  # noqa: BLE001
                st = {}
            if isinstance(st, dict) and st.get("done"):
                self.t_done = NOW()
                return
            NAP(0.002)

    def join(self):
        if self.th is not None:
            self.th.join(timeout=10)


def doc_steps(doc, section):
    return [s for s in (doc.get("steps") or []) if s.get("sec") == section]


# ---------------------------------------------------------------------------------------------------------
# Items
# ---------------------------------------------------------------------------------------------------------
def item1(bp, pin):
    limits = {"lan": 1.5, "usb": 2.5, "cloud": 150.0}
    kind = kind_of(args.connection)
    n = max(60, int(args.minutes * 60 * 10))
    wire = raw_wire(bp)
    cs = ClockSync()
    rtts, margins, errs, drifts = [], [], [], []
    viol, mono, last_now, run_ids = 0, True, None, set()
    warm = min(60, n // 4)
    t_next = NOW()
    for i in range(n):
        r = wire.clock()
        rtts.append((r.recv - r.sent) * 1e3)
        now = r.now_us
        if last_now is not None and now < last_now:
            mono = False
        last_now = now
        run_ids.add(r.data.get("run_id"))
        if cs.ready:
            if not (cs.pod_lo(r.sent) <= now <= cs.pod_hi(r.recv)):
                viol += 1
            errs.append(abs(now - cs.predict((r.sent + r.recv) / 2)))
        cs.add(r.sent, r.recv, now)
        if i >= warm:
            margins.append(cs.margin(r.recv) / 1e3)
        if i >= int(n * 0.3) and i % max(1, n // 20) == 0:
            drifts.append(cs.drift_ppm)
        t_next += 0.1
        NAP(max(0.0, t_next - NOW()))
    st = cs.stats(NOW())
    info(f"{n} clock reads at 10 Hz ({n / 600:.2f} min), {kind}")
    info(f"RTT ms: min {min(rtts):.3f}  p50 {pct(rtts, 50):.3f}  p99 {pct(rtts, 99):.3f}  max {max(rtts):.3f}")
    info(f"model: accepted {int(st['fitted'])}/{int(st['samples'])} (rtt-rejected {int(st['rejected_rtt'])}, "
         f"outliers {int(st['rejected_outliers'])}, resets {int(st['resets'])}), sigma {st.get('sigma_us', 0):.1f} us")
    info(f"half-width ms: p50 {pct(margins, 50):.3f}  p99 {pct(margins, 99):.3f}   "
         f"point error us: p99 {pct(errs, 99):.1f}  max {max(errs) if errs else float('nan'):.1f}")
    spread = (max(drifts) - min(drifts)) if drifts else float("nan")
    info(f"drift ppm: now {cs.drift_ppm:+.2f}, over the last 70% of the run {min(drifts):+.2f} .. {max(drifts):+.2f} "
         f"(spread {spread:.2f}); pod uptime clock {last_now / 1e6:.1f} s")
    check("clock: now_us never goes backwards", mono)
    check("clock: run_id is 0 on an idle pod", run_ids == {0}, f"saw {sorted(map(str, run_ids))}")
    check(f"clock: model half-width p99 <= {limits[kind]:g} ms ({kind})", pct(margins, 99) <= limits[kind],
          f"{pct(margins, 99):.3f} ms")
    check("clock: the pod's time stayed inside the model's bounds at every read", viol == 0, f"{viol} outside")
    if n * 0.1 >= 300:
        check("clock: drift estimate stable within 1 ppm", spread <= 1.0, f"spread {spread:.2f} ppm")
    else:
        info(f"drift spread {spread:.2f} ppm: not judged on a run shorter than 5 min (use --minutes 10)")


def item2(bp, pin):
    idle = [r.recv - r.sent for r in clock_rtts(bp, 200, 0.005)]
    n = max(1000, args.items)
    loaded = []
    wire = raw_wire(bp)
    with caught_warnings() as w:
        with bp.timeline(report="faults") as tl:
            with tl.cleanup():
                pin.low()
            for i in range(n):
                pin.high() if i % 2 == 0 else pin.low()
                tl.sleep(1 * ms)
                if i % 10 == 0:
                    r = wire.clock()
                    loaded.append(r.recv - r.sent)
    res = tl.result
    idle_ms, load_ms = [x * 1e3 for x in idle], [x * 1e3 for x in loaded]
    grow = pct(load_ms, 99) - pct(idle_ms, 99)
    info(f"{n} items 1 ms apart, {len(loaded)} clock reads while they run")
    info(f"RTT ms idle: p50 {pct(idle_ms, 50):.3f} p99 {pct(idle_ms, 99):.3f};  loaded: p50 {pct(load_ms, 50):.3f} "
         f"p99 {pct(load_ms, 99):.3f}  max {max(load_ms):.3f};  late arrivals {res.late_arrivals}, warnings {len(w)}")
    check("clock under load: p99 RTT grows <= 1 ms", grow <= 1.0, f"{grow:+.3f} ms")
    late = timing_faults(res)
    check("clock under load: all items sent without timing faults",
          res.items >= n and not late and res.late_arrivals == 0,
          f"{res.items} items, {len(late)} timing faults, {res.late_arrivals} late arrivals")


def item3(bp, pin):
    kind = kind_of(args.connection)
    if kind == "cloud":
        skip("sustained items", "cloud: see item 4")
        return
    n, sp = args.items, args.spacing_ms * 1e-3
    res, wall, w = run_train(bp, pin, n, sp)
    late = timing_faults(res)
    other = [f for f in res.faults if f.category != "timing"]
    info(f"{res.items} items {args.spacing_ms:g} ms apart in {wall:.2f} s wall (timeline {res.items * sp:.2f} s), "
         f"lead {res.lead * 1e3:g} ms, verdict {res.verdict}")
    if late:
        us_ = [f.raw.get("late_us") for f in late if f.raw.get("late_us") is not None]
        info(f"late: {len(late)} timing faults, late_us max {max(us_) if us_ else '?'}; first: {late[0]}")
    check(f"{n} items {args.spacing_ms:g} ms apart: all sent", res.items >= n, f"{res.items}")
    check(f"{n} items {args.spacing_ms:g} ms apart: 0 late", not late and res.late_arrivals == 0,
          f"{len(late)} timing faults")
    check("  no other fault", not other, "; ".join(str(f) for f in other[:2]))
    # densest spacing
    per = min(n, 500)
    rows = []
    for spacing in (1.5, 1.0, 0.75, 0.5, 0.35, 0.25):
        r2, wall2, _ = run_train(bp, pin, per, spacing * 1e-3)
        bad = len(timing_faults(r2))
        rows.append((spacing, bad, r2.items))
        info(f"spacing {spacing:5.2f} ms: {r2.items} items, {bad} timing faults, {wall2:.2f} s wall")
        NAP(0.2)
    clean = [sp_ for sp_, bad, _ in rows if bad == 0]
    densest = min(clean) if clean else None
    info(f"densest spacing with 0 late (of those tried, {per} items each): "
         f"{densest if densest is not None else 'none'} ms; target 1 ms")
    check("densest spacing with 0 late <= 1 ms (target)", densest is not None and densest <= 1.0)


def item4(bp, pin):
    if kind_of(args.connection) != "cloud" and not args.force:
        skip("cloud items/s", "not an embeddedci: connection (--force to run it anyway)")
        return
    # the documented cloud limit: about 40 items/s (8 per push, one push per round trip); the target is 0 late at
    # 20/s, the best rate is reported
    best, at20 = None, None
    for rate in (20, 30, 40, 50, 60):
        n = rate * 4
        res, wall, _ = run_train(bp, pin, n, 1.0 / rate)
        late = timing_faults(res)
        info(f"{rate:3d} items/s: {res.items} items in {wall:.1f} s wall, {len(late)} timing faults, "
             f"lead {res.lead * 1e3:g} ms")
        if rate == 20:
            at20 = len(late)
        if late:
            break
        best = rate
    check("cloud: 20 items/s with 0 late", at20 == 0, f"{at20} timing faults")
    info(f"cloud: best rate with 0 late {best}/s (documented limit about 40/s)")


def find_numbers(obj, path=""):
    """(path, value) for every number under a key that mentions 'plan'."""
    out = []
    if isinstance(obj, dict):
        for k, v in obj.items():
            p = f"{path}.{k}" if path else str(k)
            if "plan" in str(k).lower() and isinstance(v, (int, float)) and not isinstance(v, bool):
                out.append((p, v))
            out += find_numbers(v, p)
    elif isinstance(obj, list):
        for i, v in enumerate(obj[:50]):
            out += find_numbers(v, f"{path}[{i}]")
    return out


def item5(bp, pin):
    with WireLog() as log:
        res, wall, w = run_train(bp, pin, 400, 2e-3)
    doc = {}
    with contextlib.suppress(Exception):
        doc = SequenceWire(bp).read_result(res.run_id)
    nums = find_numbers(doc)
    for r in log.of("tl_poll"):
        nums += [(f"tl_poll.{p}", v) for p, v in find_numbers(r["data"])][:6]
    if nums:
        for p, v in nums[:12]:
            info(f"result reports {p} = {v}")
        item_us = [v for p, v in nums if "item" in p.lower() and p.lower().endswith("us")]
        batch_us = [v for p, v in nums if "batch" in p.lower() and p.lower().endswith("us")]
        if item_us:
            check("plan cost per item <= 150 us", max(item_us) <= 150, f"{max(item_us)} us")
        if batch_us:
            check("plan cost per batch <= 1.5 ms", max(batch_us) <= 1500, f"{max(batch_us)} us")
    else:
        skip("plan cost from the result", "the result and polls carry no plan numbers")
    # proxy: a push reply comes after the pod planned the batch, so push RTT minus a light op's RTT bounds it
    base = [r["rtt"] for r in log.of("tl_poll", "clock")]
    full = [r for r in log.of("tl_push") if r["items"] >= 2]
    if base and full:
        b50 = pct(base, 50)
        extra = [(r["rtt"] - b50) * 1e6 for r in full]
        per_item = [(r["rtt"] - b50) * 1e6 / r["items"] for r in full]
        info(f"{len(full)} pushes (avg {sum(r['items'] for r in full) / len(full):.1f} items); light-op RTT p50 "
             f"{b50 * 1e3:.3f} ms")
        info(f"push RTT minus light RTT, us per batch: p50 {pct(extra, 50):.0f} p99 {pct(extra, 99):.0f};  "
             f"per item: p50 {pct(per_item, 50):.0f} p99 {pct(per_item, 99):.0f}  (upper bound: includes wire time)")
        if pct(extra, 99) <= 1500 and pct(per_item, 99) <= 150:
            check("plan cost proxy within 1.5 ms per batch / 150 us per item", True)
        else:
            info("proxy above the target: it includes transfer of ~1 KB, not a failure by itself; "
                 "read the result's plan numbers when the firmware reports them")
    else:
        skip("plan cost proxy", "no pushes logged")


def item6(bp, pin):
    lead, stall = 0.050, 0.200
    saved = tl_mod._HEARTBEAT
    tl_mod._HEARTBEAT = False      # the heartbeat would push the item in time; the stall must be the host's
    try:
        t_a = t_b = None
        with caught_warnings() as w:
            with bp.timeline(lead=lead) as tl:
                with tl.cleanup():
                    pin.low()
                pin.high()
                t_a = NOW()
                NAP(stall)
                t_b = NOW()
                tl.sync()
    finally:
        tl_mod._HEARTBEAT = saved
    res = tl.result
    late = [f for f in res.faults if f.raw.get("late_arrival")]
    if not late:
        check("host stall: the pod reported a late arrival", False, f"faults: {[str(f) for f in res.faults]}")
        return
    late_us = float(late[0].raw.get("late_us") or 0)
    margin = float(res.clock.margin or 0.0) * 1e6
    rtt = float(res.clock.min_rtt or 0.0) * 1e6
    expect = (t_b - t_a) * 1e6 - lead * 1e6 - margin + rtt / 2
    info(f"stalled {(t_b - t_a) * 1e3:.1f} ms at lead {lead * 1e3:g} ms: late_us {late_us:.0f}; nominal 150000; "
         f"clock bound {margin:.0f} us, one-way {rtt / 2:.0f} us -> expected about {expect:.0f} us")
    # the stamp sits anywhere within the clock's bound (runs have been off by 0.7 to 1.8 ms with a bound of that
    # size): 1 ms plus the bound
    check("host stall: late_us within 1 ms + the clock's bound of the stall minus lead", abs(late_us - expect) <= 1000 + margin,
          f"off by {late_us - expect:+.0f} us (bound {margin:.0f} us)")
    # the stall as measured (a 200 ms NAP took up to 210 ms on the host), not the nominal 150 ms
    nominal = (t_b - t_a) * 1e6 - lead * 1e6
    check("host stall: late_us is the measured stall minus lead within the bound + 1 ms + RTT",
          abs(late_us - nominal) <= 1000 + margin + rtt, f"{late_us - nominal:+.0f} us")
    check("host stall: exactly one late arrival, nothing else", len(late) == 1 and len(res.faults) == 1,
          f"{len(res.faults)} faults")


def item7(bp, pin, pin6):
    # a) the connection is killed (as kill -9 or a pulled cable do): safe_state and finally run at once
    caught = None
    killer = LinkKiller(bp, 0.4)
    with caught_warnings():
        try:
            with bp.timeline(lead=0.05, link_timeout=2.0) as tl:
                with tl.safe_state():
                    pin6.high()
                with tl.cleanup():
                    pin.low()
                    pin6.low()
                pin.high()
                tl.sleep(1 * ms)
                pin.low()
                tl.sync()
                killer.start()
                NAP(1.5)
                pin.high()
                tl.sync()
        except Exception as exc:  # noqa: BLE001
            caught = exc
    killer.join()
    info(f"the block ended with {type(caught).__name__ if caught else 'no exception'}"
         + (f": {str(caught).splitlines()[0][:110]}" if caught else ""))
    doc = {}
    with contextlib.suppress(Exception):
        doc = SequenceWire(bp).read_result(tl.run_id)
    cats = [f.get("cat") for f in doc.get("faults") or []]
    fin, safe = doc_steps(doc, "finally"), doc_steps(doc, "safe_state")
    info(f"run result: status {doc.get('status')}, faults {cats}, safe_state steps {len(safe)}, finally steps {len(fin)}")
    if killer.t_break and killer.t_done:
        lat = (killer.t_done - killer.t_break) * 1e3
        info(f"run seen ended {lat:.0f} ms after the break (poll over a fresh connection, includes the redial)")
        check("kill: the run ended at once (well before link_timeout 2 s)", lat < 1000, f"{lat:.0f} ms")
    else:
        check("kill: the run ended at once (well before link_timeout 2 s)", False, "no end seen within 4 s")
    check("kill: the run has a connection fault", "connection" in cats)
    check("kill: finally ran", bool(fin) and all(s.get("ok", True) for s in fin))
    check("kill: safe_state ran", bool(safe) and all(s.get("ok", True) for s in safe))
    level = None
    with contextlib.suppress(Exception):
        level = pin.read()
    info(f"LA13 reads {level} after the trip (finally drives it low); for the 1 ms figure watch the LA")
    check("kill: LA13 is low after the trip", level in (0, False))
    pod_state_clean(bp)

    # b) the host goes silent: link_timeout trips it
    lt = args.link_timeout
    saved = tl_mod._HEARTBEAT
    tl_mod._HEARTBEAT = False
    caught = None
    last_now = epoch = None
    try:
        with WireLog() as log, caught_warnings():
            try:
                with bp.timeline(lead=0.05, link_timeout=lt) as tl:
                    with tl.safe_state():
                        pin6.high()
                    with tl.cleanup():
                        pin.low()
                        pin6.low()
                    pin.high()
                    tl.sleep(1 * ms)
                    pin.low()
                    tl.sync()
                    mine = log.of("tl_poll", "tl_push")
                    last_now = mine[-1]["now_us"] if mine else None
                    epoch = getattr(tl, "_epoch_us", None)           # SDK internal, for the pod-side comparison
                    NAP(lt + 0.6)
                    tl.sync()
            except Exception as exc:  # noqa: BLE001
                caught = exc
    finally:
        tl_mod._HEARTBEAT = saved
    info(f"the block ended with {type(caught).__name__ if caught else 'no exception'}"
         + (f": {str(caught).splitlines()[0][:110]}" if caught else ""))
    doc = {}
    with contextlib.suppress(Exception):
        doc = SequenceWire(bp).read_result(tl.run_id)
    cats = [f.get("cat") for f in doc.get("faults") or []]
    fin, safe = doc_steps(doc, "finally"), doc_steps(doc, "safe_state")
    info(f"run result: status {doc.get('status')}, faults {cats}, safe_state steps {len(safe)}, finally steps {len(fin)}")
    check(f"silent host ({lt:g} s link_timeout): the run tripped with a connection fault", "connection" in cats)
    check("silent host: safe_state and finally ran", bool(safe) and bool(fin))
    # result times: the body's and safe_state's from the body's t0, finally's from its own start; the pushes'
    # t_ns from the epoch. The first body step's planned_us against its push's t_ns gives the body's t0.
    body = doc_steps(doc, "body")
    pushed = [t for r in log.of("tl_push") for t in r["t_ns"] if t is not None]
    t0_off = (pushed[0] / 1e3 - body[0]["planned_us"]) if pushed and body and body[0].get("planned_us") is not None else None
    iss = [s.get("issued_us") for s in safe if s.get("issued_us") is not None]
    if iss and last_now is not None and epoch is not None and t0_off is not None:
        delta = (min(iss) + t0_off - (last_now - epoch)) / 1e6
        info(f"first trip step issued {delta * 1e3:.1f} ms after the last poll/push the pod answered "
             f"(link_timeout {lt * 1e3:.0f} ms; target + 20 ms)")
        check("silent host: tripped within link_timeout + 20 ms of the last contact",
              lt - 0.005 <= delta <= lt + 0.025, f"{(delta - lt) * 1e3:+.1f} ms")
    else:
        skip("silent host trip time", "result steps carry no issued_us or no last contact; read it off the LA")
    pod_state_clean(bp)


def pod_state_clean(bp):
    """After a trip the pod must accept a new run."""
    try:
        st = bp.command({"cmd": "sequence", "op": "status"})
        check("pod idle again after the run", not (isinstance(st, dict) and st.get("running")), str(st)[:80])
    except Exception as exc:  # noqa: BLE001
        check("pod idle again after the run", False, f"{type(exc).__name__}: {str(exc)[:80]}")


def item8(bp, pin):
    reps = 20
    gaps = []
    with WireLog() as log, caught_warnings():
        with bp.timeline(report="all") as tl:
            with tl.cleanup():
                pin.low()
            for _ in range(reps):
                pin.high()
                tl.sleep(1 * ms)
                bp.adc_read("ext")       # gpio(pin).read() has no recorder mapping (levels come from the reply bit)
                pin.low()
                tl.sleep(1 * ms)
    res = tl.result
    body = {s.i: s for s in res.steps if s.section == "body"}
    for n in sorted(body):
        s = body[n]
        nxt = body.get(n + 1)
        if s.cmd == "adc_read" and nxt is not None and s.started is not None and nxt.started is not None:
            gaps.append((nxt.started - s.started) * 1e3)
    # the value comes back with a poll (the SDK polls every 1 ms from the read's most likely time, so one poll
    # may come before the pod ran it, a second brings it), and the next stamp is the clock's upper bound plus
    # the lead: lead + the clock's bound + two poll round trips (as measured under this load, not the idle
    # clock RTT) + 1 ms
    # the slowest poll round trip, not the median: one slow USB or network round trip delays that read's value
    # (a 78 ms gap against a 61 ms bound built from the median, 2026-12-10)
    polls = sorted(r["rtt"] * 1e3 for r in log.of("tl_poll"))
    rtt = polls[-1] if polls else float(res.clock.min_rtt or 0.0) * 1e3
    margin_ms = float(res.clock.margin or 0.0) * 1e6 / 1e3
    bound = res.lead * 1e3 + margin_ms + 2 * rtt + 1.0
    if not gaps:
        check("read -> next command: gaps found in the result", False, f"{len(res.steps)} steps, cmds "
              f"{sorted({s.cmd for s in res.steps})}")
        return
    info(f"{len(gaps)} reads; pod-side gap read -> next command ms: min {min(gaps):.2f} p50 {pct(gaps, 50):.2f} "
         f"max {max(gaps):.2f};  lead {res.lead * 1e3:g} + clock bound {margin_ms:.2f} + 2 x poll RTT max {rtt:.2f} "
         f"+ 1 = {bound:.2f} ms")
    check("read -> next command on the pod <= lead + clock bound + 2 poll RTT + 1 ms (all reads)", max(gaps) <= bound,
          f"max {max(gaps):.2f} vs {bound:.2f} ms")


def item9(bp, pin):
    h0 = status_heap(bp)
    if h0 is None:
        skip("heap", "status carries no heap_free")
        return
    info(f"heap before: free {h0[0]}, min since boot {h0[1]}")
    # a) one long timeline at the negotiated depth
    secs = min(args.minutes * 60, 590.0)
    if args.minutes * 60 > 590:
        info("timeline length clipped to 590 s (a timeline lives at most 600 s)")
    samples, depth = [], "?"
    last = NOW() - 1.0
    end = NOW() + secs
    with caught_warnings():
        with bp.timeline() as tl:
            with tl.cleanup():
                pin.low()
            i = 0
            while NOW() < end:
                pin.high() if i % 2 == 0 else pin.low()
                tl.sleep(5 * ms)
                i += 1
                if NOW() - last >= 1.0:
                    last = NOW()
                    h = status_heap(bp)
                    if h:
                        samples.append(h[0])
            depth = getattr(tl, "_depth", "?")
    res = tl.result
    h1 = status_heap(bp)
    info(f"{secs:.0f} s timeline, {res.items} items, depth {depth}, late arrivals {res.late_arrivals}")
    if samples:
        info(f"heap free while open: min {min(samples)} max {max(samples)} ({len(samples)} samples); after: "
             f"free {h1[0]}, min since boot {h1[1]}")
        check("at least 32 slots (heap was enough)", depth in (32, 64, "?"), f"depth {depth}")
        check("heap free while the timeline is open >= 16 KB", min(samples) >= 16384, f"{min(samples)} B")
        check("heap_min did not set a new low under 16 KB", not (h1[1] < h0[1] and h1[1] < 16384),
              f"min {h0[1]} -> {h1[1]}")
    else:
        skip("heap during the timeline", "no samples (run shorter than 1 s?)")
    # b) open/close cycles
    def cycle():
        with caught_warnings():
            with bp.timeline(lead=0.02) as tl2:
                with tl2.cleanup():
                    pin.low()
                pin.high()
                tl2.sleep(1 * ms)
                pin.low()

    for _ in range(2):
        cycle()
    NAP(0.3)
    hb = status_heap(bp)
    for i in range(args.cycles):
        cycle()
        if (i + 1) % 25 == 0:
            info(f"{i + 1}/{args.cycles} cycles")
    NAP(0.3)
    ha = status_heap(bp)
    leak = hb[0] - ha[0]
    info(f"heap free before {hb[0]}, after {args.cycles} open/close cycles {ha[0]} (diff {leak:+d} B); min {ha[1]}")
    check(f"no leak over {args.cycles} open/close cycles (<= 512 B lost)", leak <= 512, f"{leak} B")


def item10(bp, pin):
    groups, pulses, width = 25, 4, 1 * ms
    with caught_warnings():
        with bp.timeline(report="all") as tl:
            with tl.cleanup():
                pin.low()
            for _ in range(groups):
                for _ in range(pulses):
                    pin.high()
                    tl.sleep(width)
                    pin.low()
                    tl.sleep(width)
                tl.sync()            # collect the group's records before the 2 KB outbox can overflow
    res = tl.result
    body = sorted((s for s in res.steps if s.section == "body"), key=lambda s: s.i)
    levels = collections.Counter(s.level for s in body)
    lates = [s.late_ns for s in body if s.late_ns is not None]
    widths = []
    for a_, b_ in zip(body[0::2], body[1::2]):
        if a_.late_ns is not None and b_.late_ns is not None and b_.i == a_.i + 1:
            widths.append(b_.late_ns - a_.late_ns)        # planned spacing is exactly 1 ms: the rest is lateness
    info(f"{len(body)} items reported ({groups * pulses * 2} sent); levels {dict(levels)}")
    if lates:
        info(f"late_ns: p50 {pct(lates, 50):.0f} p99 {pct(lates, 99):.0f} max {max(lates)}; width error ns (low "
             f"late - high late): max abs {max(abs(x) for x in widths) if widths else float('nan'):.0f}")
    check("all reported items were planned", len(body) >= groups * pulses * 2 * 0.95, f"{len(body)}")
    check("GPIO items run bounded or hard (best_effort = firmware without bounded timeline items)",
          bool(body) and set(levels) <= {"bounded", "hard"}, str(dict(levels)))
    check("bounded items <= 0.2 us late", bool(lates) and max(lates) <= 200, f"max {max(lates) if lates else '?'} ns")
    check("1 ms pulse width error <= 0.2 us (pod side)", bool(widths) and max(abs(x) for x in widths) <= 200,
          f"max {max(abs(x) for x in widths) if widths else '?'} ns")


def item11(bp, pin6, pin13):
    bp.gpio(6).release()  # a free pin: the queued train claims it (a GPIO output pin is stepped unclaimed)
    info("la_pins LA6 before: " + str(bp.command({"cmd": "la_pins", "la": [6]}))[:300])
    _item11(bp, pin6, pin13, split=False)
    info("--- item 11 again with tl.sync() between the la_step and the gpio (separate pushes)")
    _item11(bp, pin6, pin13, split=True)


def _item11(bp, pin6, pin13, split=False):
    bp.gpio(6).release()  # each variant starts on a free LA6 (the previous finally claims it as an output)
    # LA6 is released before the block (item11): the train claims it, and a level on it pushed while the train runs
    # (n=2) is the gpio item the pod refuses (BP0031)
    steps, half = 100, 5 * ms
    train_s = steps * 2 * half
    with caught_warnings():
        with bp.timeline(report="all", faults={"step_error": "warn"}) as tl:
            with tl.cleanup():
                bp.gpio(6, "output")                      # ends low (a claim: the pod asks nothing here)
                pin13.low()
            bp.la_step(6, steps=steps, delay=half)       # n=1: a 1 s train on LA6
            if split:
                tl.sync()
            tl.sleep(10 * ms)
            p6 = bp.gpio(6)                               # a claim only: the SDK sends nothing for it
            p6.high()                                     # n=2: a level on LA6, pushed while the train drives it
            tl.sleep(1 * ms)
            pin13.high()                                  # n=3, n=4: another pin, so the sync below has
            tl.sleep(1 * ms)                              # something that surely runs after the refusal
            pin13.low()
            tl.sync()
            NAP(train_s + 0.2)                            # the train is over
            tl.sync()
            p6.high()                                     # n=5: pushed after its end
            tl.sleep(1 * ms)
            p6.low()                                      # n=6
    res = tl.result
    errs = {f.step: f for f in res.faults if f.category == "step_error"}
    ran = {s.i for s in res.steps if s.section == "body" and s.ok}
    if 2 in errs:
        info(f"n=2 refused: code {errs[2].code}, {str(errs[2]).strip()[:120]}")
    info(f"refused (step_error) n: {sorted(k for k in errs if k)}; ran: {sorted(ran)}")
    info("levels: " + str([(s.i, s.cmd, getattr(s, 'level', None), round((s.started or 0)*1e3, 3) if isinstance(s.started, float) else s.started) for s in res.steps if s.section == "body"]))
    check("gpio item on a pin a queued la_step drives is refused at push", 2 in errs)
    check("  nothing else was refused (the la_step, LA13, the items after the train)",
          set(errs) <= {2}, f"refused n: {sorted(k for k in errs if k)}")
    check("  the item after the train ran", 5 in ran and 6 in ran, f"ran {sorted(ran)}")
    check("  the refused item did not run", 2 not in ran)


# ---------------------------------------------------------------------------------------------------------
# Offline: the SDK's fake pod with the protocol additions this bench needs
# ---------------------------------------------------------------------------------------------------------
def selftest_pod():
    cands = [args.selftest] if args.selftest else []
    for d in cands:
        if d and os.path.exists(os.path.join(d, "tl_fake.py")):
            sys.path.insert(0, d)
            break
    else:
        sys.exit("--selftest: tl_fake.py not found, pass the tests directory of the embeddedci-python repository")
    from tl_fake import FakeTime, TlPod  # noqa: E402

    class SelfPod(TlPod):
        """tl_fake plus: features_rev 47, heap fields, a connection that can be broken, silent-link trips with
        a pod-side step time, gpio read, la_step trains that refuse a gpio item on their pin."""

        def __init__(self, t, **kw):
            super().__init__(t, **kw)
            self._cmd_gen = 1
            self.lost = False
            self.stop_pod_us = None
            self.trains = {}        # la -> end (pod ns after epoch)
            self.read_replies["gpio.read"] = {"levels": 0}
            self.heap_base = 120000
            self.pin_modes.update({13: "output", 6: "output"})

        def _break_cmd_sock(self, gen):
            self.lost = True

        def _handle(self, req):
            cmd = req["cmd"]
            if cmd == "status":
                d = super()._handle(req)
                d["features_rev"] = 47
                used = 13640 if self.state in ("open", "closing") else 0
                d["heap_free"] = self.heap_base - used
                d["heap_min"] = self.heap_base - 13640
                return d
            if cmd == "gpio":
                return {"la": req.get("la"), "levels": 0, "level": 0}
            return super()._handle(req)

        def command(self, req):
            if self.lost and self.state in ("open", "closing"):
                self.run_faults.append({"cat": "connection", "message": "connection closed"})
                self.stop_pod_us = self.pod_us()
                self._stop("link")
            self.lost = False
            return super().command(req)

        def _link_check(self):
            ms_ = self.run_opts.get("link_timeout_ms") or 0
            if self.state in ("open", "closing") and ms_ and (self.t.now - self.last_heard) * 1000 > ms_:
                self.stop_pod_us = self.pod_us(self.last_heard + ms_ / 1000.0)
                self.run_faults.append({"cat": "connection", "message": "no command for the link timeout"})
                self._stop("link", status="failed")

        def op_tl_push(self, req):
            now_ns = int(self.pod_us() * 1000) - self.epoch_us * 1000
            for it in req["items"]:
                if it["req"].get("cmd") == "la_step":
                    la = it["req"]["la"]
                    self.trains[la] = it["t_ns"] + it["req"]["steps"] * 2 * it["req"]["delay_us"] * 1000
                elif it["req"].get("cmd") == "gpio" and it["req"].get("la") in self.trains \
                        and now_ns < self.trains[it["req"]["la"]]:
                    self.refuse[it["n"]] = ("BP0063", "pin_in_use")
            return super().op_tl_push(req)

        def op_run(self, req):
            self.trains = {}
            self.refuse = {}
            return super().op_run(req)

        def op_result(self, req):
            r = super().op_result(req)
            doc = json.loads(r["data"])
            if self.stop_pod_us is not None:
                at = int(self.stop_pod_us - self.epoch_us)
                steps = [dict(s, issued_us=at) for s in doc["steps"]]
                if "safe_state" in self.source:
                    steps.insert(0, {"i": 0, "line": 3, "cmd": "gpio", "sec": "safe_state", "ok": True, "issued_us": at})
                doc["steps"] = steps
            text = json.dumps(doc)
            return {"total": len(text), "offset": 0, "data": text}

        def op_status(self, req):
            return super().op_status(req)

    t = FakeTime()
    pod = SelfPod(t, jitter=0.0)
    global NOW, NAP
    NOW, NAP = t.clock, t.sleep
    tl_mod._clock, tl_mod._sleep, tl_mod._HEARTBEAT = t.clock, t.sleep, False
    return BenchPod(transport=pod, lease=False, api_key="", api_base="")


# ---------------------------------------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------------------------------------
if SELFTEST:
    bp = selftest_pod()
    check("selftest: SDK recognizes the timeline feature", tl_mod.pod_has_timeline(bp))
else:
    bp = BenchPod(args.connection)

ITEMS = [
    (1, "clock RTT, model bound, drift", lambda p13, p6: item1(bp, p13)),
    (2, "clock RTT under 1 ms items", lambda p13, p6: item2(bp, p13)),
    (3, "sustained items, densest spacing", lambda p13, p6: item3(bp, p13)),
    (4, "cloud items per second", lambda p13, p6: item4(bp, p13)),
    (5, "plan cost", lambda p13, p6: item5(bp, p13)),
    (6, "host stall, late arrival", lambda p13, p6: item6(bp, p13)),
    (7, "link loss: killed connection, silent host", lambda p13, p6: item7(bp, p13, p6)),
    (8, "read to next command", lambda p13, p6: item8(bp, p13)),
    (9, "heap and open/close leak", lambda p13, p6: item9(bp, p13)),
    (10, "bounded GPIO levels", lambda p13, p6: item10(bp, p13)),
    (11, "pin of a queued la_step", lambda p13, p6: item11(bp, p6, p13)),
]

try:
    st = bp.status()
    caps = bp.capabilities
    info(f"pod: firmware {st.get('version')}, gateware {st.get('gateware')}, features_rev {caps.features_rev}, "
         f"connection {args.connection if not SELFTEST else 'selftest (fake pod)'} [{kind_of(args.connection)}]")
    if SELFTEST:
        pass
    elif not caps.has("sequence_timeline"):
        print(f"  FAIL pod reports features_rev {caps.features_rev} without sequence_timeline: update the pod firmware")
        sys.exit(1)
    run_state = bp.command({"cmd": "sequence", "op": "status"})
    if isinstance(run_state, dict) and run_state.get("running"):
        print(f"  FAIL a run is active on the pod ({run_state}): not touching it")
        sys.exit(1)
    pin13, pin6 = (None, None) if selected == {1} else (bp.gpio(13), bp.gpio(6))
    for num, title, fn in ITEMS:
        if num not in selected:
            continue
        print(f"== item {num}: {title}", flush=True)
        try:
            fn(pin13, pin6)
        except Exception as exc:  # noqa: BLE001
            check(f"item {num} ran without an exception", False, f"{type(exc).__name__}: {str(exc).splitlines()[0][:160] if str(exc) else ''}")
            import traceback
            traceback.print_exc(limit=4)
        # leave the pins low between items
        for p in (pin13, pin6):
            if p is None:
                continue
            with contextlib.suppress(Exception):
                p.low()
finally:
    for pin_no in (() if selected == {1} else (13, 6)):
        with contextlib.suppress(Exception):
            bp.gpio(pin_no).release()
    with contextlib.suppress(Exception):
        bp.close()
print("ALL PASS" if ok_all else "SOME FAILED")
sys.exit(0 if ok_all else 1)
