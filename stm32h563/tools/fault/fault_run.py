#!/usr/bin/env python3
"""Inject faults into a BenchPod and measure how it recovers, from outside.

The pod runs a fault injection build (`make FAULT_INJECTION=1`, with or without `EMI_TEST=1`) and
hangs on this computer's USB. For every round the runner checks that the pod works, injects the fault
over the USB console, and then watches the console, the network API and captures it verifies itself.

  python3 fault_run.py --port /dev/cu.usbmodemXXXX --rounds 10 --out results/
  python3 fault_run.py --port ... --only crash,hang-hw --rounds 1
  python3 fault_run.py --list

Times are seconds from the moment the fault starts. A round passes when a verified capture works
again within --limit seconds (60, the lab's criterion B) and nobody touched the pod, or, for a fault
that stays, when every capture is refused with an error. A capture that returns wrong samples without
an error always fails, and so does a needless write of the FPGA's configuration flash.

Exit code: 0 every round passed, 1 a round failed, 2 the pod needs a person.
"""
import argparse
import datetime
import json
import os
import re
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pod import Api, Console              # noqa: E402
from scenarios import SCENARIOS           # noqa: E402

START_DELAY_S = 0.150        # fault_inject.h FI_START_DELAY_MS
# "Works again" has to last: this long, with this many verified captures in a row.
STABLE_S, STABLE_CAPTURES = 10.0, 5
HEALTHY_UPTIME_S = 17.0      # the pod calls a boot good after 15 s (boot_guard_healthy)
DETECTED = re.compile(r"stopped answering|recovery:|BP0127|SAFE MODE|timed out|NOT RESPONDING", re.I)
ACTION = re.compile(r"recovery: .*|BP0127.*|SAFE MODE.*|safe mode skipped.*", re.I)


class NeedsPerson(Exception):
    pass


class Pinger(threading.Thread):
    """Ping four times a second; when the pod went away and came back."""

    def __init__(self, api):
        super().__init__(daemon=True)
        self.api, self.log, self._halt = api, [], threading.Event()

    def run(self):
        while not self._halt.is_set():
            t = time.time()
            self.log.append((t, self.api.ping()))
            self._halt.wait(max(0.0, 0.25 - (time.time() - t)))

    def back_since(self, t):
        """The pod stopped answering after t and answers again."""
        since = [ok for at, ok in self.log if at >= t]
        return bool(since) and since[-1] and not all(since)

    def stop(self):
        self._halt.set()
        self.join(3)


def outage(pings, t0):
    """(lost, back): seconds from t0 to the first ping without an answer and to the first answer
    after the last such ping. None: never lost, or not back."""
    lost = [t for t, ok in pings if t >= t0 and not ok]
    if not lost:
        return None, None
    back = [t for t, ok in pings if ok and t > lost[-1]]
    return lost[0] - t0, (back[0] - t0 if back else None)


def judge(expect, r, limit):
    """The round's failures, worst first (empty: a pass). expect: Scenario.expected; r: the record."""
    bad = []
    if r["wrong_data"]:
        bad.append(f"{r['wrong_data']} captures returned wrong data without an error")
    if not r["effect_seen"]:
        bad.append("the fault had no visible effect")
    if expect == "recovers":
        if r["safe_mode"]:
            pass          # said below
        elif r["good_s"] is None:
            bad.append("did not recover")
        elif r["good_s"] > limit:
            bad.append(f"recovered only after {r['good_s']:.1f} s")
    else:
        if r["good_s"] is not None:
            bad.append("it worked while the fault lasted")
        if not r["refused"]:
            bad.append("no error was reported")
        if r["comms_lost_s"] is not None and r["comms_back_s"] is None:
            bad.append("the pod stopped answering")
    if r["unstable"]:
        bad.append(f"did not last: {r['unstable']}")
    if r["missing"]:
        bad.append(f"no proof of every fault: {', '.join(r['missing'])}")
    if r["flash_writes"]:
        bad.append(f"{r['flash_writes']} needless writes of the FPGA configuration flash")
    if r["safe_mode"]:
        bad.append("safe mode, which only a power cycle ends")
    if r["person"]:
        bad.append("needed a person")
    return bad


class Runner:
    def __init__(self, console, api, build, limit, eth=None, burst=False):
        self.con, self.api, self.build, self.limit, self.eth = console, api, build, limit, eth
        self.burst = burst          # no restart between rounds: the recovery's limits carry over
        self.pattern_at = 0.0       # when the capture pattern was last confirmed

    # ---- the pod between rounds ----

    def boot(self, timeout=2.0):
        """(boot id, uptime in s, capture pattern on), or None."""
        m = self.con.command("fault status", r"fault boot ([0-9a-f]+) uptime (\d+) pattern (\w+)", timeout)
        return (m[1], int(m[2]) / 1000.0, m[3] == "on") if m else None

    def ready(self, timeout=75.0):
        """Wait until the pod works: up long enough, no fault armed, a verified capture."""
        end, why = time.time() + timeout, "no answer"
        while time.time() < end:
            b = self.boot()
            if not b:
                why = "the USB console does not answer"
            elif b[1] < HEALTHY_UPTIME_S:
                why = "still starting"
                time.sleep(min(HEALTHY_UPTIME_S - b[1], 2.0))
                continue
            elif not self.pattern(b):
                why = "the capture pattern does not turn on"
            else:
                verdict, detail = self.api.capture()
                if verdict == "good":
                    return b
                why = f"capture {verdict}: {detail}"
            time.sleep(0.5)
        raise TimeoutError(why)

    def restore(self, way_out=0.0):
        """End the fault and get a working pod back. What it took."""
        how = "clear"
        if not self.con.command("fault clear", r"fault clear ok"):
            for how in ("usb_reattach", "reboot"):
                try:
                    self.api.call(how)
                    time.sleep(3)
                except OSError:
                    pass
                if self.con.command("fault clear", r"fault clear ok"):
                    break
            else:
                how = "the test's own reset"
                end = time.time() + way_out
                while time.time() < end and not self.con.command("fault clear", r"fault clear ok", 2.0):
                    time.sleep(1)
                if time.time() >= end:
                    raise NeedsPerson("nothing answers: remove the pod's power, then start again")
        try:
            if not self.safe_mode():
                self.ready()
                return how
        except TimeoutError:
            pass
        # A restart gives a pod its limits back (not safe mode); the power cycle needs a digital v4.
        for how, ask in (("reboot", lambda: self.api.call("reboot")),
                         ("power cycle", lambda: self.con.command("fault power-cycle", r"fault power-cycle ok"))):
            try:
                if not ask():
                    continue
                time.sleep(3)
                if not self.safe_mode():
                    self.ready()
                    return how
            except OSError:        # TimeoutError too: not ready
                pass
        raise NeedsPerson("the pod does not come back: remove its power, then start again")

    def prepare(self, sc, n):
        try:
            if sc.fresh == "reboot" and not (self.burst and n > 1):
                self.ready()   # after a USB fault the network is back later than the console
                # The EMC test build counts its recovery resets until the power goes.
                if self.build == "emi":
                    self.con.command("fault power-cycle", r"fault power-cycle ok")
                else:
                    self.api.call("reboot")
                time.sleep(3)
            return self.ready()
        except TimeoutError as e:
            print(f"    not ready ({e}): restoring")
            self.restore()
            return self.ready()

    # ---- the check a scenario repeats ----

    def pattern(self, boot=None):
        """The capture pattern is on (a power cycle turns it off: ask again after each restart)."""
        ups = [t for t, up in self.con.link_events(self.pattern_at) if up]
        if self.pattern_at and not ups and not boot:
            return True
        if not self.con.command("fault pattern on", r"fault pattern ok on", 1.0):
            return False
        self.pattern_at = time.time()
        return True

    def i2c_failures(self):
        try:
            return self.api.call("diag")[0]["data"]["failures"]["i2c_bus"]
        except (OSError, ValueError, KeyError):
            return None

    def probe(self, what, give_up):
        if what == "console":
            return ("good", "") if self.boot(1.5) else ("silent", "the console does not answer")
        if what == "ethernet":
            return ("good", "") if self.eth.answers_over_tls() else ("silent", "no answer over Ethernet")
        if what == "i2c":
            try:
                r = self.api.call("power_status")[0]
            except (OSError, ValueError) as e:
                return "silent", str(e)
            pod = (r.get("data") or {}).get("pod") or {}
            if r.get("status") != "ok" or not pod.get("ok"):
                return "refused", r.get("message") or "the supply monitor does not answer"
            mv = pod.get("bus_mv", 0)
            return ("good", "") if 4000 <= mv <= 5600 else ("wrong", f"the pod's supply reads {mv} mV")
        if not self.pattern():
            return "silent", "the capture pattern does not turn on"
        return self.api.capture(give_up=give_up)

    def stable(self, sc):
        """Watch a pod that works again: "" when it lasts, else what went wrong."""
        t0 = time.time()
        first, n = self.boot() or self.boot(4.0), 0
        if not first:
            return "the USB console does not answer"
        t1 = time.time()          # from the first answer on
        while time.time() - t1 < STABLE_S or n < STABLE_CAPTURES:
            t = time.time() - t1
            if t > 3 * STABLE_S:
                return f"only {n} verified captures in {t:.0f} s"
            verdict, detail = self.probe("capture", None)
            if verdict == "busy":           # the EMC test build's own capture
                time.sleep(0.1)
                continue
            if verdict == "good" and sc.probe != "capture":
                verdict, detail = self.probe(sc.probe, None)
                if verdict == "silent" and sc.probe == "ethernet":   # one packet lost on the way
                    verdict, detail = self.probe(sc.probe, None)
            if verdict != "good":
                return f"{verdict} after {t:.1f} s: {detail}"
            n += 1
            # Twice: another program on this computer (the desktop app, a CLI) that looks at the
            # console takes a reply now and then. A pod that left the bus shows in the links.
            b = self.boot() or self.boot(4.0)
            if not b or b[0] != first[0]:
                return f"{'restarted again' if b else 'the USB console stopped'} after {t:.1f} s"
            if any(not up for _, up in self.con.link_events(t0)):
                return f"left the USB bus again after {t:.1f} s"
            time.sleep(0.3)
        return "" if self.con.command("fault status", r"fault none") else "a fault is still active"

    # ---- one round ----

    def round(self, sc, n):
        expect = sc.expected(self.build)
        before = self.prepare(sc, n)
        i2c = self.i2c_failures() if sc.probe == "i2c" else None
        pinger = Pinger(self.api)
        pinger.start()
        t_cmd = time.time()
        for args in sc.inject:
            m = self.con.command("fault inject " + args, r"fault (inject ok|error) (.*)")
            if not m or m[1] != "inject ok":
                pinger.stop()
                raise RuntimeError(f"fault inject {args}: {m[2] if m else 'no answer'}")
        t0 = time.time() + START_DELAY_S
        if sc.reboot_after:
            self.api.call("reboot")
            t0 = time.time()
        caps, good, effect, safe, unstable = [], None, False, "", ""
        while time.time() - t0 < sc.watch_s:
            t = time.time()
            verdict, detail = self.probe(sc.probe, lambda: pinger.back_since(t))   # noqa: B023
            caps.append({"at_s": round(t - t0, 2), "end_s": round(time.time() - t0, 2),
                         "verdict": verdict, "detail": detail})
            if t > t0 and sc.effect == "probe" and verdict in ("refused", "silent", "wrong"):
                effect = True
            if sc.probe == "i2c" and t > t0 and not effect:
                effect = (self.i2c_failures() or 0) > (i2c or 0)
            if verdict == "good" and t > t0:
                if sc.effect == "reset" and not effect:
                    b = self.boot(1.0)
                    effect = bool(b and b[0] != before[0])
                if effect and expect == "recovers":
                    # Whatever the fault was, the whole pod has to work: a verified capture too.
                    if sc.probe != "capture" and self.probe("capture", None)[0] != "good":
                        time.sleep(0.2)
                        continue
                    good = time.time() - t0
                    unstable = self.stable(sc)
                    break
                if effect:
                    good = good or time.time() - t0
            if verdict != "good" and expect == "recovers" and sc.probe != "console":
                safe = self.safe_mode()
                if safe:          # it never leaves that by itself: no need to watch on
                    effect = True
                    break
            time.sleep(0.2)
        after = self.api.status()
        boot = self.boot()
        skipped = self.con.command("fault status", r"flash-writes-skipped (\d+)")
        reset = self.con.command("fault status", r"fault reset (\S+) crash (.*)")
        pinger.stop()
        return self.record(sc, n, t0, t_cmd, before, boot, after, skipped, reset, pinger.log, caps, good, effect, safe,
                           unstable)

    def safe_mode(self):
        """Why the pod is in safe mode, or "". From the console: safe mode can turn the network off."""
        m = self.con.command("fault status", r"fault safe-mode (.*)", 1.0)
        return m[1] if m and m[1] != "off" else ""

    def record(self, sc, n, t0, t_cmd, before, boot, after, skipped, reset, pings, caps, good, effect, safe,
               unstable=""):
        lines = self.con.since(t_cmd)
        log = [(t - t0, x) for t, x in lines]
        seen = [(t, x) for t, x in log if t > 0 and DETECTED.search(x)]
        gone = [t - t0 for t, up in self.con.link_events(t0) if not up]
        back = [t - t0 for t, up in self.con.link_events(t0) if up]
        restarted = bool(boot and boot[0] != before[0])
        lost_s, back_s = outage(pings, t0)
        switch = (after or {}).get("fpga_switch", {})
        rnd = lambda v: None if v is None else round(v, 1)   # noqa: E731
        first = (gone[0], "restart") if gone else None
        if seen and (first is None or seen[0][0] < first[0]):
            first = seen[0]
        r = {
            "scenario": sc.key, "test": sc.test, "title": sc.title, "build": self.build, "round": n,
            "injected_at": datetime.datetime.fromtimestamp(t0).isoformat(timespec="milliseconds"),
            "effect_seen": effect,
            "detected_s": rnd(first[0]) if first else None,
            "detected_by": first[1] if first else "",
            "actions": [ACTION.search(x)[0] for t, x in log if t > 0 and ACTION.search(x)]
                       + ([f"restart x{len(gone)}"] if restarted else []),
            "restarted": restarted, "restarts": len(gone),
            "console_gone_s": rnd(gone[0]) if gone else None,
            "console_back_s": rnd(back[-1]) if gone and back else None,
            "comms_lost_s": rnd(lost_s), "comms_back_s": rnd(back_s),
            "expect": sc.expected(self.build), "probe": sc.probe, "good_s": rnd(good),
            "reset_cause": reset[1] if restarted and reset else None,
            "last_crash": reset[2] if restarted and reset else None,
            "safe_mode": safe, "unstable": unstable,
            "missing": [p for p in sc.proof
                        if not any(re.search(p, x) for x in [x for t, x in log] + [reset[2] if reset else ""])],
            "refused": sum(c["verdict"] == "refused" for c in caps if c["end_s"] > 0),
            "wrong_data": sum(c["verdict"] == "wrong" for c in caps if c["end_s"] > 0),
            "flash_writes": flash_writes(switch.get("reflashes", 0), int(skipped[1]) if skipped else 0,
                                         sum("config flash skipped" in x for t, x in log if t > 0)),
            "person": False, "restored_by": "",
            "captures": caps, "log": [f"{t:8.2f} {x}" for t, x in log],
        }
        return r

    def run(self, sc, rounds, save):
        out = []
        for n in range(1, rounds + 1):
            r = self.round(sc, n)
            r["failures"] = judge(r["expect"], r, self.limit)
            if r["failures"] or r["expect"] != "recovers":
                try:
                    r["restored_by"] = self.restore(sc.way_out_s)
                except NeedsPerson:
                    r["person"] = True
                    r["failures"].append("needed a person")
                    save(r)
                    raise
            save(r)
            out.append(r)
            print(f"  {n:2}/{rounds} {'pass' if not r['failures'] else 'FAIL'}  "
                  f"works again {fmt(r['good_s'])}, detected {fmt(r['detected_s'])}, "
                  f"reset {r['reset_cause'] or '-'}, crash {(r['last_crash'] or '-')[:60]}"
                  + (f"  ({'; '.join(r['failures'])})" if r["failures"] else ""), flush=True)
        return out


def positive(text):
    n = int(text)
    if n < 1:
        raise argparse.ArgumentTypeError("1 or more")
    return n


def flash_writes(reflashes, skipped, skipped_in_log):
    """Writes of the FPGA configuration flash in a round, done or skipped. The pod counts both since
    its last boot (a skipped write of a whole image as a reflash too), the log has the skipped ones
    of the boots before."""
    return max(reflashes - skipped, 0) + max(skipped, skipped_in_log)


def fmt(v):
    return "-" if v is None else f"{v:.1f} s"


def table(records, limit):
    """The results as a Markdown table, one row per scenario and build."""
    rows = ["| Test | Fault | Build | Passed | Detected | Pod answers again | Works again, verified (median / worst) "
            "| Restart | FPGA flash writes | Problems |",
            "|---|---|---|---|---|---|---|---|---|---|"]
    groups = {}
    for r in records:
        groups.setdefault((r["scenario"], r["build"]), []).append(r)
    for rs in groups.values():
        col = lambda k: [r[k] for r in rs if r[k] is not None]   # noqa: E731
        med = lambda v: f"{statistics.median(v):.1f} s" if v else "-"   # noqa: E731
        good = col("good_s")
        why = sorted({f for r in rs for f in r["failures"]})
        rows.append("| " + " | ".join([
            rs[0]["test"], rs[0]["title"], rs[0]["build"],
            f"{sum(not r['failures'] for r in rs)}/{len(rs)}", med(col("detected_s")),
            med(col("comms_back_s")) if col("comms_lost_s") else "never lost",
            f"{statistics.median(good):.1f} / {max(good):.1f} s" if good else "-",
            ", ".join(sorted({r["reset_cause"] for r in rs if r["reset_cause"]})) or "none",
            str(sum(r["flash_writes"] for r in rs)), "; ".join(why) or "none"]) + " |")
    return "\n".join(rows) + f"\n\nTimes from the start of the fault; the limit is {limit:.0f} s.\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="the pod's USB console, /dev/cu.usbmodem...")
    ap.add_argument("--addr", help="the pod's JSON API (default: its USB network adapter)")
    ap.add_argument("--eth-addr", help="its address on Ethernet, for the Ethernet scenario")
    ap.add_argument("--only", help="scenarios, comma separated (see --list)")
    ap.add_argument("--rounds", type=positive, default=1)
    ap.add_argument("--burst", action="store_true",
                    help="the same fault again and again without a restart between rounds, as in an ESD test: "
                         "the recovery's own limits must not stop it")
    ap.add_argument("--limit", type=float, default=60.0, help="seconds to a good capture (60)")
    ap.add_argument("--out", default="fault-results", help="folder for the JSON file and the table")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list:
        for s in SCENARIOS:
            print(f"{s.test:4} {s.key:16} {s.title} ({', '.join(s.builds)})")
        return 0
    if not a.port:
        ap.error("--port is needed")
    con = Console(a.port)
    if not con.command("fault status", r"fault boot", 10):
        print("no fault injection build answers on this console (`make FAULT_INJECTION=1`)")
        return 2
    addr = a.addr
    if not addr:
        m = con.command("status", r"usb\s+: net on pod ([\d.]+)")
        addr = m[1] if m else ap.error("the pod's USB network is off: give --addr")
    m = None
    for _ in range(5):        # the console may just be back
        m = m or con.command("emi", r"emi: .*\bmode (\w+)|unknown command 'emi'")
    if not m:
        print("cannot tell which build this is: no answer to `emi`")
        return 2
    build = "emi" if m[1] else "normal"
    todo = [s for s in SCENARIOS if build in s.builds and (not a.only or s.key in a.only.split(","))]
    if not todo:
        ap.error("no such scenario for this build")
    if not a.eth_addr and any(s.probe == "ethernet" for s in todo):
        print("no --eth-addr: the Ethernet scenario is left out")
        todo = [s for s in todo if s.probe != "ethernet"]
    os.makedirs(a.out, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    path = os.path.join(a.out, f"faults-{build}-{stamp}.json")
    records, code = [], 0

    def save(r):
        records.append(r)
        with open(path, "w") as f:
            json.dump({"build": build, "limit_s": a.limit, "rounds": records}, f, indent=1)

    # A few tries: the pod may just have started, and a Wi-Fi bridge loses a packet now and then.
    if any(s.probe == "ethernet" for s in todo) and not any(Api(a.eth_addr).answers_over_tls() or time.sleep(1)
                                                            for _ in range(10)):
        print(f"the pod does not answer over Ethernet at {a.eth_addr} before any fault")
        return 2
    runner = Runner(con, Api(addr), build, a.limit, Api(a.eth_addr) if a.eth_addr else None, a.burst)
    try:
        for s in todo:
            print(f"{s.test} {s.title} [{build}]", flush=True)
            runner.run(s, a.rounds, save)
    except NeedsPerson as e:
        print(f"STOPPED: {e}")
        code = 2
    except KeyboardInterrupt:
        print("stopped")
        code = 1
    finally:
        con.command("fault clear", r"fault clear ok")
        con.command("fault pattern off", r"fault pattern ok")
        con.close()
    text = table(records, a.limit)
    with open(path[:-5] + ".md", "w") as f:
        f.write(text)
    print("\n" + text + f"\n{path}")
    return code or int(any(r["failures"] for r in records))


if __name__ == "__main__":
    sys.exit(main())
