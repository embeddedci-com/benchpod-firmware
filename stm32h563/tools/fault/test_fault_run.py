#!/usr/bin/env python3
"""Host tests for the fault runner: console lines, the capture check, the verdicts, the table."""
import argparse
import base64
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fault_run                                    # noqa: E402
from fault_run import flash_writes, judge, outage, positive, table  # noqa: E402
from pod import Api, LineBuffer, ramp_error         # noqa: E402
from scenarios import SCENARIOS                     # noqa: E402


def record(**kw):
    r = {"scenario": "x", "test": "1", "title": "X", "build": "normal", "wrong_data": 0, "effect_seen": True,
         "good_s": 5.0, "refused": 0, "comms_lost_s": None, "comms_back_s": None, "flash_writes": 0,
         "safe_mode": "", "unstable": "", "missing": [], "person": False, "detected_s": 1.0, "reset_cause": None, "failures": []}
    return {**r, **kw}


class Lines(unittest.TestCase):
    def test_pieces(self):
        b = LineBuffer()
        self.assertEqual(b.feed(b"> fault bo"), [])
        self.assertEqual(b.feed(b"ot 12 uptime 5\r\n\r\nhalf"), ["fault boot 12 uptime 5", ""])
        self.assertEqual(b.flush(), ["half"])
        self.assertEqual(b.flush(), [])


class Ramp(unittest.TestCase):
    def test_ramp(self):
        good = [((250 + i) & 0xFF) * 0x0101 for i in range(600)]      # over the byte's end
        self.assertIsNone(ramp_error(good))
        self.assertIn("sample 300", ramp_error(good[:300] + [good[300] ^ 0x10] + good[301:]))
        self.assertIn("sample 1 ", ramp_error([0x0D0D, 0x0D0D]))      # stuck
        self.assertIsNotNone(ramp_error([0x000F, 0x000E]))            # real ADC samples
        self.assertIsNotNone(ramp_error([]))


class Capture(unittest.TestCase):
    def verdict(self, raw, samples):
        api = Api.__new__(Api)
        api.call = lambda *a, **kw: [{"b64": base64.urlsafe_b64encode(raw).decode()}]
        return api.capture(samples)[0]

    def test_replies(self):
        self.assertEqual(self.verdict(b"\x01\x01\x02\x02", 2), "good")
        self.assertEqual(self.verdict(b"\x01\x01\x02", 2), "wrong")      # cut short
        self.assertEqual(self.verdict(b"\x01\x01", 2), "wrong")


class FlashWrites(unittest.TestCase):
    def test_counts(self):
        self.assertEqual(flash_writes(0, 0, 0), 0)
        self.assertEqual(flash_writes(1, 1, 1), 1)       # one skipped, seen three ways
        self.assertEqual(flash_writes(0, 0, 2), 2)       # before a power cycle
        self.assertEqual(flash_writes(1, 0, 1), 2)       # one skipped, a real one after the restart


class Rounds(unittest.TestCase):
    def test_none_is_no_run(self):
        self.assertEqual(positive("10"), 10)
        self.assertRaises(argparse.ArgumentTypeError, positive, "0")


class Outage(unittest.TestCase):
    def test_outage(self):
        self.assertEqual(outage([(1, True), (2, True)], 0), (None, None))
        self.assertEqual(outage([(1, True), (2, False), (3, False), (4, True)], 1), (1, 3))
        self.assertEqual(outage([(2, False), (3, True), (4, False)], 0), (2, None))
        self.assertEqual(outage([(0.5, False), (2, True)], 1), (None, None))   # before the fault


class Lasts(unittest.TestCase):
    def setUp(self):
        self.sleep, fault_run.time.sleep = fault_run.time.sleep, lambda s: None

    def tearDown(self):
        fault_run.time.sleep = self.sleep

    def test_lasts(self):
        r = fault_run.Runner(None, None, "normal", 60)
        r.probe, r.boot = lambda what, give_up: ("good", ""), lambda timeout=2.0: ("a", 20.0, True)
        limits = fault_run.STABLE_S, fault_run.STABLE_CAPTURES
        fault_run.STABLE_S = 0.05
        try:
            for none, want in ((True, ""), (None, "a fault is still active")):
                r.con = type("C", (), {"command": lambda *a, none=none: none, "link_events": lambda *a: []})()
                self.assertEqual(r.stable(type("S", (), {"probe": "capture"})), want)
        finally:
            fault_run.STABLE_S, fault_run.STABLE_CAPTURES = limits

    def test_fails_again(self):
        # The time limit of the watch is 3 x STABLE_S: give it some.
        r = fault_run.Runner(None, None, "normal", 60)
        r.con = type("C", (), {"command": lambda *a: True, "link_events": lambda *a: []})()
        for verdicts, boots, probe, word in ((["good", "refused"], "aaaa", "capture", "refused"),
                                             (["good", "good"], "aab", "capture", "restarted again"),
                                             (["good"], "aaaa", "ethernet", "silent")):
            v, b = iter(verdicts), iter(boots)
            r.probe = lambda what, give_up, v=v: (next(v), "") if what == "capture" else ("silent", "")
            r.boot = lambda timeout=2.0, b=b: (next(b), 20.0, True)
            self.assertIn(word, r.stable(type("S", (), {"probe": probe})))


class Judge(unittest.TestCase):
    def test_recovers(self):
        self.assertEqual(judge("recovers", record(), 60), [])
        for kw, word in (({"good_s": None}, "did not recover"), ({"good_s": 61.0}, "only after"),
                         ({"wrong_data": 2}, "wrong data"), ({"effect_seen": False}, "no visible effect"),
                         ({"flash_writes": 1}, "flash"), ({"unstable": "silent after 2.0 s"}, "did not last"),
                         ({"missing": ["hang-hw: hanging"]}, "proof"), ({"person": True}, "person"),
                         ({"safe_mode": "2 failed boots", "good_s": None}, "safe mode")):
            bad = judge("recovers", record(**kw), 60)
            self.assertEqual(len(bad), 1, (kw, bad))
            self.assertIn(word, bad[0])

    def test_bounded(self):
        ok = record(good_s=None, refused=3)
        self.assertEqual(judge("bounded", ok, 60), [])
        self.assertTrue(judge("bounded", {**ok, "refused": 0}, 60))
        self.assertTrue(judge("bounded", {**ok, "good_s": 9.0}, 60))
        self.assertTrue(judge("bounded", {**ok, "wrong_data": 1}, 60))
        self.assertTrue(judge("bounded", {**ok, "comms_lost_s": 1.0}, 60))


class Table(unittest.TestCase):
    def test_rows(self):
        text = table([record(good_s=4.0), record(good_s=8.0), record(good_s=None, failures=["did not recover"]),
                      record(build="emi")], 60)
        rows = [x for x in text.splitlines() if x.startswith("| 1 ")]
        self.assertEqual(len(rows), 2)
        self.assertIn("2/3", rows[0])
        self.assertIn("6.0 / 8.0 s", rows[0])
        self.assertIn("did not recover", rows[0])


class Scenarios(unittest.TestCase):
    def test_match_the_firmware(self):
        with open(os.path.join(HERE, "..", "..", "src", "fault_inject.c"), encoding="utf-8") as f:
            names = set(re.findall(r'\]\s*= \{ "([a-z0-9-]+)"', f.read()))
        self.assertGreater(len(names), 10)
        self.assertEqual(len({s.key for s in SCENARIOS}), len(SCENARIOS))
        used = set()
        for s in SCENARIOS:
            for b in s.builds:
                self.assertIn(s.expected(b), ("recovers", "bounded"))
            for args in s.inject:
                self.assertIn(args.split()[0], names)
                used.add(args.split()[0])
        self.assertEqual(names - used, set(), "a fault no scenario uses")


if __name__ == "__main__":
    unittest.main()
