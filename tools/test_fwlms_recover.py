"""Tests for fwsign.py lms-recover-state: python3 -m unittest tools/test_fwlms_recover.py

A throwaway LMS key signs a few format 2 manifests; the counter is then lost, rebuilt from them,
checked, and never moved backward. Offline: the .sig2 files come from a directory (--from-dir),
the same code path as --from-releases after the download.
"""
import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fwlms  # noqa: E402

FWSIGN = [sys.executable, os.path.join(HERE, "fwsign.py")]


def run(*args, ok=True):
    r = subprocess.run(FWSIGN + list(args), capture_output=True, text=True)
    if ok and r.returncode != 0:
        raise AssertionError("fwsign %s: %s%s" % (" ".join(args), r.stdout, r.stderr))
    return r


class RecoverStateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = tempfile.mkdtemp()
        cls.key = os.path.join(cls.d, "k.lms")
        cls.ed = os.path.join(cls.d, "k.ed")
        fwlms.keygen(cls.key, seed=bytes(range(32)), I=bytes(range(16)))
        run("keygen", cls.ed)
        cls.pub = bytes.fromhex(fwlms.read_state(cls.key)["pub"])
        # three published manifests (q 0, 1, 2), the counter then at 3
        cls.sigs = os.path.join(cls.d, "published")
        os.makedirs(cls.sigs)
        for i in range(3):
            img = os.path.join(cls.sigs, "img%d.bin" % i)
            with open(img, "wb") as f:
                f.write(bytes([i]) * 100)
            run("sign", "--key", cls.ed, "--lms-key", cls.key, "--target", "firmware", "--release", "4.0.9", img)
        # one of another key, which says nothing about this counter
        other = os.path.join(cls.d, "other.lms")
        fwlms.keygen(other, seed=bytes(range(1, 33)), I=bytes(range(1, 17)))
        img = os.path.join(cls.sigs, "other.bin")
        with open(img, "wb") as f:
            f.write(b"x" * 10)
        run("sign", "--key", cls.ed, "--lms-key", other, "--target", "firmware", "--release", "4.0.9", img)

    def state(self):
        return fwlms.read_state(self.key)["next_q"]

    def set_state(self, q):
        st = fwlms.read_state(self.key)
        st["next_q"] = q
        with open(self.key + ".state", "w") as f:
            json.dump(st, f)

    def test_published_qs(self):
        items = []
        for n in sorted(os.listdir(self.sigs)):
            if n.endswith(".sig2"):
                with open(os.path.join(self.sigs, n), "rb") as f:
                    items.append((n, f.read()))
        qs, skipped = fwlms.published_qs(self.pub, items, b"benchpod-fw-sign:v2-lms\x00")
        self.assertEqual(qs, [0, 1, 2])
        self.assertEqual(skipped, ["other.bin.sig2"])
        # a manifest whose LMS part was changed does not verify: skipped, not counted
        bad = bytearray(items[0][1])
        bad[300] ^= 1
        qs, skipped = fwlms.published_qs(self.pub, [("bad", bytes(bad))], b"benchpod-fw-sign:v2-lms\x00")
        self.assertEqual((qs, skipped), ([], ["bad"]))

    def test_lost_state_is_rebuilt(self):
        os.rename(self.key + ".state", self.key + ".state.bak")
        try:
            r = run("lms-recover-state", self.key, "--from-dir", self.sigs)
            self.assertIn("highest q 2", r.stdout)
            self.assertEqual(self.state(), 2 + 1 + 50)
        finally:
            os.replace(self.key + ".state.bak", self.key + ".state")

    def test_never_backward(self):
        self.set_state(900)
        run("lms-recover-state", self.key, "--from-dir", self.sigs)
        self.assertEqual(self.state(), 900)
        self.set_state(3)
        run("lms-recover-state", self.key, "--from-dir", self.sigs, "--margin", "10")
        self.assertEqual(self.state(), 13)

    def test_check(self):
        self.set_state(2)   # behind: q 2 is published
        r = run("lms-recover-state", self.key, "--from-dir", self.sigs, "--check", ok=False)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("behind what is published", r.stderr)
        self.assertEqual(self.state(), 2)   # --check writes nothing
        self.set_state(3)
        run("lms-recover-state", self.key, "--from-dir", self.sigs, "--check")

    def test_past_the_last_key(self):
        # max published q + 1 + margin past the 1,024 one-time keys: a new key is needed
        self.set_state(3)
        r = run("lms-recover-state", self.key, "--from-dir", self.sigs, "--margin", str(fwlms.LEAVES), ok=False)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("past the last", r.stderr)


if __name__ == "__main__":
    unittest.main()
