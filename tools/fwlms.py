#!/usr/bin/env python3
"""LMS hash-based signatures (RFC 8554, NIST SP 800-208) for firmware signing format 2.

One parameter set only, the one the firmware verifies (mbedTLS MBEDTLS_LMS_C):
LMS_SHA256_M32_H10 (1,024 one-time keys per key pair) with LMOTS_SHA256_N32_W8.
Pure Python (hashlib); used by fwsign.py, see docs/design/firmware-signing.md.

LMS is stateful: every signature uses one leaf (one-time key) q, and signing two messages with
the same q breaks the key. The private key file holds only the secret seed and the identifier I;
the next q lives in a separate state file that is advanced and synced to disk before a signature
is made, and the signer refuses to run without it or past the last leaf.

Private key file (JSON, mode 0600):  {"lms": 6, "lmots": 4, "I": "<32 hex>", "seed": "<64 hex>"}
State file (<key>.state, JSON):      {"next_q": N, "pub": "<112 hex>"}
Public key (56 bytes, as in RFC 8554): u32 lms type || u32 lmots type || I (16) || root (32)
"""
import hashlib
import json
import os
import struct

LMS_SHA256_M32_H10 = 0x00000006
LMOTS_SHA256_N32_W8 = 0x00000004
N = 32          # hash length
W = 8           # Winternitz parameter
P = 34          # chains: 32 message bytes + 2 checksum bytes
H = 10          # tree height
LEAVES = 1 << H
PUB_LEN = 56
LMOTS_SIG_LEN = 4 + N + P * N            # 1,124
SIG_LEN = 4 + LMOTS_SIG_LEN + 4 + H * N  # 1,452

D_PBLC = b"\x80\x80"
D_MESG = b"\x81\x81"
D_LEAF = b"\x82\x82"
D_INTR = b"\x83\x83"


def _u32(x):
    return struct.pack(">I", x)


def _u16(x):
    return struct.pack(">H", x)


def _sha(*parts):
    h = hashlib.sha256()
    for p in parts:
        h.update(p)
    return h.digest()


def _chain(I, q, i, start, stop, tmp):
    """Hash `tmp` from step `start` up to (not including) `stop` of chain i."""
    pre = I + _u32(q) + _u16(i)
    for j in range(start, stop):
        tmp = hashlib.sha256(pre + bytes([j]) + tmp).digest()
    return tmp


def _coefs(Q):
    cksm = sum(255 - b for b in Q)            # w = 8: one coefficient per byte, ls = 0
    return list(Q) + list(_u16(cksm))


def _x(I, seed, q, i):
    """RFC 8554 Appendix A: the i-th secret of one-time key q, from the seed."""
    return _sha(I, _u32(q), _u16(i), b"\xff", seed)


def ots_public(I, seed, q):
    ys = [_chain(I, q, i, 0, 255, _x(I, seed, q, i)) for i in range(P)]
    return _sha(I, _u32(q), D_PBLC, *ys)


def _tree(I, seed):
    """All 2^(H+1) nodes, T[1] = root (index 0 unused)."""
    T = [b""] * (2 * LEAVES)
    for q in range(LEAVES):
        r = LEAVES + q
        T[r] = _sha(I, _u32(r), D_LEAF, ots_public(I, seed, q))
    for r in range(LEAVES - 1, 0, -1):
        T[r] = _sha(I, _u32(r), D_INTR, T[2 * r], T[2 * r + 1])
    return T


def public_key(I, root):
    return _u32(LMS_SHA256_M32_H10) + _u32(LMOTS_SHA256_N32_W8) + I + root


def key_id(pub):
    """The 8-byte id a format 2 manifest names the LMS key by: SHA-256(public key)[:8]."""
    return hashlib.sha256(pub).digest()[:8]


def sign_q(I, seed, q, msg, tree, C=None):
    """The LMS signature of `msg` with one-time key q. Callers must never pass the same q twice:
    use Signer, which keeps the counter."""
    if not 0 <= q < LEAVES:
        raise ValueError("one-time key index out of range")
    if C is None:
        C = os.urandom(N)
    Q = _sha(I, _u32(q), D_MESG, C, msg)
    ys = [_chain(I, q, i, 0, a, _x(I, seed, q, i)) for i, a in enumerate(_coefs(Q))]
    ots = _u32(LMOTS_SHA256_N32_W8) + C + b"".join(ys)
    path = []
    r = LEAVES + q
    while r > 1:
        path.append(tree[r ^ 1])
        r //= 2
    return _u32(q) + ots + _u32(LMS_SHA256_M32_H10) + b"".join(path)


def verify(pub, msg, sig):
    """True when `sig` is a valid LMS signature of `msg` under the 56-byte public key `pub`."""
    if len(pub) != PUB_LEN or len(sig) != SIG_LEN:
        return False
    lms_t, ots_t = struct.unpack(">II", pub[:8])
    if lms_t != LMS_SHA256_M32_H10 or ots_t != LMOTS_SHA256_N32_W8:
        return False
    I, root = pub[8:24], pub[24:56]
    q = struct.unpack(">I", sig[:4])[0]
    if q >= LEAVES or struct.unpack(">I", sig[4:8])[0] != LMOTS_SHA256_N32_W8:
        return False
    C = sig[8:8 + N]
    ys = [sig[8 + N + i * N: 8 + N + (i + 1) * N] for i in range(P)]
    off = 4 + LMOTS_SIG_LEN
    if struct.unpack(">I", sig[off:off + 4])[0] != LMS_SHA256_M32_H10:
        return False
    path = [sig[off + 4 + i * N: off + 4 + (i + 1) * N] for i in range(H)]
    Q = _sha(I, _u32(q), D_MESG, C, msg)
    zs = [_chain(I, q, i, a, 255, ys[i]) for i, a in enumerate(_coefs(Q))]
    Kc = _sha(I, _u32(q), D_PBLC, *zs)
    r = LEAVES + q
    tmp = _sha(I, _u32(r), D_LEAF, Kc)
    for i in range(H):
        if r & 1:
            tmp = _sha(I, _u32(r // 2), D_INTR, path[i], tmp)
        else:
            tmp = _sha(I, _u32(r // 2), D_INTR, tmp, path[i])
        r //= 2
    return tmp == root


# ---- key files ----

def _write_private(path, data, mode=0o600):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
    with os.fdopen(fd, "w") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


def _write_atomic(path, data):
    tmp = path + ".tmp"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    dfd = os.open(os.path.dirname(os.path.abspath(path)), os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def keygen(path, seed=None, I=None):
    """Make a key pair: the private key at `path`, its state at `path`.state (next_q 0).
    Takes a few seconds (the whole tree). Returns the public key."""
    if os.path.exists(path) or os.path.exists(path + ".state"):
        raise FileExistsError(f"{path} or its state file already exists: never overwrite an LMS key")
    seed = seed if seed is not None else os.urandom(N)
    I = I if I is not None else os.urandom(16)
    root = _tree(I, seed)[1]
    pub = public_key(I, root)
    _write_private(path, json.dumps({"lms": LMS_SHA256_M32_H10, "lmots": LMOTS_SHA256_N32_W8,
                                     "I": I.hex(), "seed": seed.hex()}) + "\n")
    _write_private(path + ".state", json.dumps({"next_q": 0, "pub": pub.hex()}) + "\n")
    return pub


def load_private(path):
    with open(path) as f:
        k = json.load(f)
    if k.get("lms") != LMS_SHA256_M32_H10 or k.get("lmots") != LMOTS_SHA256_N32_W8:
        raise ValueError(f"{path}: not an LMS_SHA256_M32_H10 / LMOTS_SHA256_N32_W8 key")
    return bytes.fromhex(k["I"]), bytes.fromhex(k["seed"])


def read_state(path):
    with open(path + ".state") as f:
        return json.load(f)


class Signer:
    """Signs with the key at `path`, one fresh one-time key per message.

    The counter is advanced and synced to disk before the signature is computed, so a crash can
    only skip a one-time key, never reuse one. Run one Signer per key at a time (the release CI
    job is the only signer of a release key)."""

    def __init__(self, path):
        self.path = path
        self.I, self.seed = load_private(path)
        try:
            st = read_state(path)
        except FileNotFoundError:
            raise SystemExit(f"{path}.state is missing: refusing to sign (a lost counter could reuse "
                             "a one-time key; restore the state file, never recreate it)")
        self.pub = bytes.fromhex(st["pub"])
        self._tree = None
        if self.pub[8:24] != self.I:
            raise SystemExit(f"{path}.state belongs to another key")

    def remaining(self):
        return LEAVES - read_state(self.path)["next_q"]

    def sign(self, msg):
        st = read_state(self.path)
        q = int(st["next_q"])
        if q >= LEAVES:
            raise SystemExit(f"{self.path}: all {LEAVES} one-time keys are used: make a new LMS key")
        st["next_q"] = q + 1
        _write_atomic(self.path + ".state", json.dumps(st) + "\n")   # before the signature exists
        if self._tree is None:
            self._tree = _tree(self.I, self.seed)
            if self._tree[1] != self.pub[24:]:
                raise SystemExit(f"{self.path}: the key does not match the public key in its state file")
        sig = sign_q(self.I, self.seed, q, msg, self._tree)
        if not verify(self.pub, msg, sig):
            raise SystemExit("LMS self-check failed")
        return sig


# ---- counter recovery ----

def public_of(path):
    """The public key of the private key at `path`: from its state file, or (the state lost)
    recomputed from the key (a few seconds: the whole tree)."""
    I, seed = load_private(path)
    try:
        pub = bytes.fromhex(read_state(path)["pub"])
        if pub[8:24] == I:
            return pub
    except (FileNotFoundError, KeyError, ValueError):
        pass
    return public_key(I, _tree(I, seed)[1])


def published_qs(pub, items, context):
    """The q of every format 2 manifest in `items` ((name, bytes) pairs) whose LMS part verifies
    against `pub`: (sorted q list, names skipped). A manifest of another key, or one that does not
    verify, is skipped: it says nothing about this key's counter."""
    kid = key_id(pub)
    qs, skipped = [], []
    for name, m in items:
        if len(m) != 128 + 8 + SIG_LEN or m[4:6] != b"\x02\x00" or m[128:136] != kid:
            skipped.append(name)
            continue
        sig = m[136:]
        if not verify(pub, context + m[:64] + kid, sig):
            skipped.append(name)
            continue
        qs.append(int.from_bytes(sig[:4], "big"))
    return sorted(qs), skipped


def recover_state(path, qs, margin=50, write=True):
    """next_q from the published signatures: max(q) + 1 + margin (margin alone when none were
    published), never below the local counter. Returns (old next_q or None, new next_q). With
    write, the state file is (re)written atomically."""
    pub = public_of(path)
    try:
        st = read_state(path)
        old = int(st["next_q"])
    except FileNotFoundError:
        st, old = {}, None
    new = (max(qs) + 1 if qs else 0) + margin
    if old is not None and old > new:
        new = old
    if new >= LEAVES:
        raise SystemExit(f"{path}: the counter would be {new}, past the last of {LEAVES} one-time keys: "
                         "make a new LMS key")
    if write and new != old:
        st["next_q"] = new
        st["pub"] = pub.hex()
        _write_atomic(path + ".state", json.dumps(st) + "\n")
    return old, new

