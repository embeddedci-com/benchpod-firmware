"""Exercise the hardware bench verdicts in CI using synthetic LA transitions."""
import contextlib
import io
import unittest
from types import SimpleNamespace

import edge_bench as bench


class Trace:
    has_la = True
    error = None

    def __init__(self):
        # us, relative to t0. Two 3-byte frames spaced by 40 clocks.
        self.times = {(13, "rising"): 2000, (6, "falling"): 2001 + 1/3,
                      (7, "falling"): 2003, (7, "rising"): 3001 + 1/3, (6, "rising"): 3003}

    def la_edges(self, pin, kind):
        t = self.times.get((pin, kind))
        return [] if t is None else [(t / 1e6, kind == "rising")]


class RestoreTest(unittest.TestCase):
    def setUp(self):
        self.trace = Trace()
        self.on = dict(on=True, source="when", t_us=2000, edge=True, level="hard")
        self.off = dict(on=False, source="duration", t_us=3000, level="hard")

    def run_program(self, *args, **kwargs):
        result = dict(status="done", fault_sets=[dict(name="e", switches=[self.on, self.off])])
        return result, self.trace, None

    def verdict(self):
        with contextlib.redirect_stdout(io.StringIO()):
            ctx = SimpleNamespace(run=self.run_program)
            return bench.edge_runs(ctx, "6", "item6", 0, 1)["bad"]

    def test_expected(self):
        self.assertFalse(self.verdict())

    def test_v71_late_report_with_correct_pins(self):
        self.off.pop("level")
        self.off["t_us"] += 19
        self.assertTrue(self.verdict())

    def test_missing_classification(self):
        self.off.pop("level")
        self.assertTrue(self.verdict())

    def test_timestamp_limit(self):
        self.off["t_us"] += 0.22
        self.on["t_us"] += 0.22
        self.assertTrue(self.verdict())

    def test_wrong_restore_order(self):
        self.trace.times[6, "rising"] = 3001
        self.assertTrue(self.verdict())

    def test_missing_pin(self):
        del self.trace.times[7, "falling"]
        self.assertTrue(self.verdict())

    def test_shifted_outputs(self):
        for delay in (-0.2, 0.2):
            self.setUp()
            for e in self.trace.times:
                if e[0] != 13:
                    self.trace.times[e] += delay
            self.assertTrue(self.verdict())


if __name__ == "__main__":
    unittest.main()
