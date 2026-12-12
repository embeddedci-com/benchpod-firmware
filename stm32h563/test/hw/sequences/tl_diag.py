#!/usr/bin/env python3
"""Timeline diagnostic: where a dense timeline's time goes, push by push.

Runs one timeline of N alternating GPIO items (LA13 by default) and logs every tl_push and tl_poll the SDK sends:
host send/receive times, the pushes on the wire at once, and the pod's own numbers from the reply (plan_us, and with
firmware 4.1.0 and later the "pod" object: xip_us, reused, op_us, srv_est_us, served).

    python3 tl_diag.py usb                    # 500 items 2 ms apart
    python3 tl_diag.py usb --items 500 --spacing-ms 1
    python3 tl_diag.py embeddedci:<pod-name> --cloud     # 100 items at 20/s, lead 500 ms

Needs exclusive use of the pod while it runs. PYTHONPATH (or --sdk) can point at the SDK source to test.
"""
import argparse
import os
import statistics
import sys
import threading
import time

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("connection", nargs="?", default=os.environ.get("BENCHPOD_CONNECTION", "usb"),
                help="usb, usb:<pod-name>, <pod-host>[:port] or embeddedci:<pod-name> (default: $BENCHPOD_CONNECTION, else usb)")
ap.add_argument("--sdk", default=None, help="the SDK's src directory to import embeddedci from (default: the installed one)")
ap.add_argument("--items", type=int, default=None, help="items (default 500, cloud 100)")
ap.add_argument("--spacing-ms", type=float, default=None, help="spacing (default 2 ms, cloud 50 ms = 20/s)")
ap.add_argument("--lead-ms", type=float, default=None, help="lead (default: the SDK's: 50 ms local, 500 ms cloud)")
ap.add_argument("--pin", type=int, default=13)
ap.add_argument("--cloud", action="store_true", help="the cloud variant: 100 items at 20/s")
ap.add_argument("--rows", type=int, default=60, help="per-op rows to print (the rest only in the summary)")
args = ap.parse_args()
if args.sdk:
    sys.path.insert(0, args.sdk)

from embeddedci.benchpod import BenchPod  # noqa: E402
from embeddedci.benchpod.sequences import timeline as tl_mod  # noqa: E402
from embeddedci.benchpod.sequences import wire as wire_mod  # noqa: E402

items = args.items or (100 if args.cloud else 500)
items += items % 2
spacing = (args.spacing_ms if args.spacing_ms is not None else (50.0 if args.cloud else 2.0)) * 1e-3
lead = args.lead_ms * 1e-3 if args.lead_ms is not None else "auto"

log = []                 # (op, n_items, first_n, t_send, t_recv, inflight_at_send, reply or error)
mu = threading.Lock()
inflight = {"tl_push": 0, "all": 0}
t_origin = time.monotonic()
orig_send = wire_mod.TimelineWire._send


def traced_send(self, op, **fields):
    with mu:
        inflight["all"] += 1
        if op == "tl_push":
            inflight["tl_push"] += 1
        at_send = (inflight["tl_push"], inflight["all"])
    t0 = time.monotonic()
    err = None
    try:
        r = orig_send(self, op, **fields)
        return r
    except Exception as exc:  # noqa: BLE001
        err = exc
        raise
    finally:
        t1 = time.monotonic()
        with mu:
            inflight["all"] -= 1
            if op == "tl_push":
                inflight["tl_push"] -= 1
            its = fields.get("items") or []
            data = None if err is not None else locals().get("r").data
            log.append((op, len(its), its[0]["n"] if its else None, t0 - t_origin, t1 - t_origin, at_send,
                        data if err is None else f"{type(err).__name__}: {err}"))


wire_mod.TimelineWire._send = traced_send

bp = BenchPod(args.connection)
st = bp.status()
print(f"pod {st.get('name', '?')} fw {st.get('version', '?')} features_rev {st.get('features_rev', '?')}; "
      f"transport {type(bp._transport).__name__}; pipelined {tl_mod._pipelined(bp)}; PIPELINE {tl_mod.PIPELINE}")
pin = bp.gpio(args.pin)
t_start = time.monotonic()
with bp.timeline(lead=lead) as tl:
    with tl.cleanup():
        pin.low()
    for i in range(items):
        pin.high() if i % 2 == 0 else pin.low()
        tl.sleep(spacing)
wall = time.monotonic() - t_start
res = tl.result
late = [f for f in res.faults if f.category == "timing"]
arrivals = sum(1 for f in late if f.raw.get("late_arrival"))
print(f"\n{items} items {spacing * 1e3:g} ms apart, lead {res.lead * 1e3:g} ms, batch_max {tl._batch_max}: "
      f"wall {wall:.2f} s (timeline {items * spacing:.2f} s), timing faults {len(late)} ({arrivals} late arrivals), "
      f"verdict {res.verdict}")

pushes = [e for e in log if e[0] == "tl_push"]
polls = [e for e in log if e[0] == "tl_poll"]
print(f"\nper op (first {args.rows}): t_send ms, op, items@first n, rtt ms, in flight at send (pushes/all), pod numbers")
for op, n, first, t0, t1, fl, d in sorted(log, key=lambda e: e[3])[:args.rows]:
    if isinstance(d, dict):
        pod = d.get("pod") or {}
        extra = (f"plan_us {d.get('plan_us', '-')} acc {d.get('acc', '-')} free {d.get('free', '-')} " if op == "tl_push"
                 else f"done {d.get('done', '-')} out {len(d.get('out') or [])} faults {len(d.get('faults') or [])} ")
        extra += " ".join(f"{k} {v}" for k, v in pod.items())
    else:
        extra = str(d)[:100]
    print(f"{t0 * 1e3:9.1f}  {op:8s} {n:2d}@{first if first is not None else '-':<5} {(t1 - t0) * 1e3:7.2f}  {fl[0]}/{fl[1]}  {extra}")


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100 * (len(xs) - 1))))] if xs else float("nan")


def summ(name, xs, unit=""):
    if xs:
        print(f"  {name:28s} n {len(xs):4d}  min {min(xs):8.1f}  p50 {pct(xs, 50):8.1f}  p90 {pct(xs, 90):8.1f}  "
              f"max {max(xs):8.1f} {unit}")


print("\nsummary")
summ("push rtt", [(e[4] - e[3]) * 1e3 for e in pushes], "ms")
summ("push items", [e[1] for e in pushes])
summ("poll rtt", [(e[4] - e[3]) * 1e3 for e in polls], "ms")
ok = [e for e in pushes if isinstance(e[6], dict)]
summ("push plan_us", [e[6].get("plan_us", 0) for e in ok], "us")
summ("push plan_us per item", [e[6].get("plan_us", 0) / max(1, e[1]) for e in ok], "us")
for k in ("xip_us", "op_us", "srv_est_us", "gate_us", "split_us"):
    summ(f"push pod.{k}", [e[6]["pod"][k] for e in ok if k in (e[6].get("pod") or {})], "us")
# gate_us/split_us are the parts of plan_us; the rest is reading the items and the queue's bookkeeping
summ("push plan rest per item", [(e[6].get("plan_us", 0) - e[6]["pod"].get("gate_us", 0) - e[6]["pod"].get("split_us", 0))
                                 / max(1, e[1]) for e in ok if "gate_us" in (e[6].get("pod") or {})], "us")
summ("push op_us - plan_us", [e[6]["pod"]["op_us"] - e[6].get("plan_us", 0) for e in ok if "pod" in e[6]], "us")
sp = [e[6]["pod"]["srv_parts_us"] for e in ok if "srv_parts_us" in (e[6].get("pod") or {})]
if sp:
    print(f"  slowest answer between items (last reply), us: before {sp[-1][0]}, off the queue {sp[-1][1]}, "
          f"handling {sp[-1][2]}")
pv = [e[6]["pod"]["prev_us"] for e in ok if isinstance((e[6].get("pod") or {}).get("prev_us"), list)]
for i, nm in enumerate(("before the op", "the op", "after the op")):
    summ(f"prev_us {nm}", [x[i] for x in pv if len(x) > i], "us")
summ("poll pod.op_us", [e[6]["pod"]["op_us"] for e in polls if isinstance(e[6], dict) and "pod" in e[6]], "us")
reused = [e[6]["pod"]["reused"] for e in ok if "pod" in e[6]]
if reused:
    print(f"  push sessions reusing the code in RAM: {sum(reused)}/{len(reused)}")
fl = [e[5][0] for e in pushes]
print(f"  pushes in flight at send: max {max(fl) if fl else 0}; sent with another push in flight: "
      f"{sum(1 for x in fl if x >= 2)}/{len(fl)}")
errs = [e for e in pushes if not isinstance(e[6], dict)]
if errs:
    print(f"  push errors: {len(errs)}; first: {errs[0][6]}")
gaps = [(b[3] - a[3]) * 1e3 for a, b in zip(pushes, pushes[1:])]
summ("time between push sends", gaps, "ms")
if ok and ok[-1][6].get("pod"):
    print(f"  served between steps (last reply): {ok[-1][6]['pod'].get('served')}")
if late:
    us_ = [f.raw.get("late_us") for f in late if f.raw.get("late_us") is not None]
    print(f"  late_us max {max(us_) if us_ else '?'}; first fault: {late[0]}")
