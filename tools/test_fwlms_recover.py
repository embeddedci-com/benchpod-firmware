"""Tests for fwsign.py lms-recover-state: python3 -m unittest tools/test_fwlms_recover.py

A throwaway HSS root signs a release key, which signs a few format 2 manifests; each key's counter
is then lost, rebuilt from them, checked, and never moved backward. Offline: the .sig2 files come from a directory (--from-dir),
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
        cls.root = os.path.join(cls.d, "root.lms")
        cls.key = os.path.join(cls.d, "k.lms")          # the release key
        cls.ed = os.path.join(cls.d, "k.ed")
        fwlms.keygen(cls.root, seed=bytes(range(32)), I=bytes(range(16)))
        run("hss-new-release-key", cls.root, cls.key)
        run("keygen", cls.ed)
        cls.pub = bytes.fromhex(fwlms.read_state(cls.key)["pub"])
        cls.root_pub = bytes.fromhex(fwlms.read_state(cls.root)["pub"])
        # three published manifests (q 0, 1, 2), the counter then at 3
        cls.sigs = os.path.join(cls.d, "published")
        os.makedirs(cls.sigs)
        for i in range(3):
            img = os.path.join(cls.sigs, "img%d.bin" % i)
            with open(img, "wb") as f:
                f.write(bytes([i]) * 100)
            run("sign", "--key", cls.ed, "--lms-key", cls.key, "--target", "firmware", "--release", "4.0.9", img)
        # one of another key, which says nothing about this counter
        other_root = os.path.join(cls.d, "other-root.lms")
        other = os.path.join(cls.d, "other.lms")
        fwlms.keygen(other_root, seed=bytes(range(1, 33)), I=bytes(range(1, 17)))
        run("hss-new-release-key", other_root, other)
        img = os.path.join(cls.sigs, "other.bin")
        with open(img, "wb") as f:
            f.write(b"x" * 10)
        run("sign", "--key", cls.ed, "--lms-key", other, "--target", "firmware", "--release", "4.0.9", img)

    def state(self):
        return fwlms.read_state(self.key)["next_q"]

    def set_state(self, q):
        with open(self.key + ".state") as f:
            st = json.load(f)
        st["next_q"] = q
        with open(self.key + ".state", "w") as f:
            json.dump(st, f)

    def test_release_key_files(self):
        self.assertEqual(fwlms.read_state(self.root)["next_q"], 1)   # one root key per release key
        root_pub, pub, sig = fwlms.read_cert(self.key)
        self.assertEqual((root_pub, pub), (self.root_pub, self.pub))
        self.assertTrue(fwlms.verify(self.root_pub, self.pub, sig))
        r = run("hss-new-release-key", self.root, self.key, ok=False)   # never overwrite one
        self.assertNotEqual(r.returncode, 0)
        with open(os.path.join(self.sigs, "img0.bin.sig2"), "rb") as f:
            self.assertEqual(len(f.read()), 3100)

    def test_published_qs(self):
        items = []
        for n in sorted(os.listdir(self.sigs)):
            if n.endswith(".sig2"):
                with open(os.path.join(self.sigs, n), "rb") as f:
                    items.append((n, f.read()))
        ctx = b"benchpod-fw-sign:v2-lms\x00"
        qs, skipped, reused = fwlms.published_qs(self.pub, items, ctx)
        self.assertEqual((qs, reused), ([0, 1, 2], []))
        self.assertEqual(skipped, ["other.bin.sig2"])
        # the root: its one signature, over the release key (the same in every manifest)
        qs, skipped, reused = fwlms.published_qs(self.root_pub, items, ctx)
        self.assertEqual((qs, reused), ([0], []))
        # a manifest whose LMS part was changed does not verify: skipped, not counted
        bad = bytearray(items[0][1])
        bad[136 + fwlms.HSS_L1_SIG_OFF + 300] ^= 1   # in the release key's signature
        qs, skipped, _ = fwlms.published_qs(self.pub, [("bad", bytes(bad))], b"benchpod-fw-sign:v2-lms\x00")
        self.assertEqual((qs, skipped), ([], ["bad"]))

    def test_lost_state_is_rebuilt(self):
        os.rename(self.key + ".state", self.key + ".state.bak")
        try:
            r = run("lms-recover-state", self.key, "--from-dir", self.sigs)
            self.assertIn("highest q 2", r.stdout)
            self.assertEqual(self.state(), 2 + 1 + 50)
        finally:
            os.replace(self.key + ".state.bak", self.key + ".state")

    def test_lost_root_state_is_rebuilt(self):
        os.rename(self.root + ".state", self.root + ".state.bak")
        try:
            r = run("lms-recover-state", self.root, "--from-dir", self.sigs)
            self.assertIn("highest q 0", r.stdout)
            self.assertEqual(fwlms.read_state(self.root)["next_q"], 0 + 1 + 50)
        finally:
            os.replace(self.root + ".state.bak", self.root + ".state")

    def test_never_backward(self):
        self.set_state(900)
        run("lms-recover-state", self.key, "--from-dir", self.sigs)
        self.assertEqual(self.state(), 900)
        self.set_state(3)
        run("lms-recover-state", self.key, "--from-dir", self.sigs, "--margin", "10")
        self.assertEqual(self.state(), 13)

    def test_parallel_reservations(self):
        from concurrent.futures import ThreadPoolExecutor
        before = self.state()
        try:
            def reserve(_):
                return fwlms.Signer(self.key)._reserve()
            with ThreadPoolExecutor(max_workers=8) as pool:
                values = list(pool.map(reserve, range(32)))
            self.assertEqual(sorted(values), list(range(before, before + 32)))
            self.assertEqual(self.state(), before + 32)
        finally:
            self.set_state(before)  # disposable fixture, no signatures generated

    def test_invalid_recovery_inputs(self):
        before = self.state()
        with self.assertRaises(SystemExit):
            fwlms.recover_state(self.key, [3], margin=-1)
        for q in (-1, True, "3", 0.5):
            try:
                self.set_state(q)
                with self.assertRaises(SystemExit):
                    fwlms.read_state(self.key)
            finally:
                self.set_state(before)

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
