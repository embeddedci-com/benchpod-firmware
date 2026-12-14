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
from contextlib import contextmanager
import hashlib
import tempfile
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
    fd, tmp = tempfile.mkstemp(prefix=".counter-", dir=os.path.dirname(os.path.abspath(path)))
    try:
        with os.fdopen(fd, "w") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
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
        st = json.load(f)
    q = st.get("next_q")
    if type(q) is not int or not 0 <= q <= LEAVES:
        raise SystemExit("invalid LMS counter")
    return st


@contextmanager
def _counter_lock(path):
    # Lock the immutable key inode. Atomic state replacement changes the state inode.
    try:
        import fcntl
    except ImportError:
        raise SystemExit("LMS signing and counter recovery require a POSIX signing host")
    with open(path, "rb") as key:
        if os.path.islink(path) or os.fstat(key.fileno()).st_nlink != 1 or os.path.islink(path + ".state"):
            raise SystemExit("refusing an aliased LMS key or counter")
        fcntl.flock(key.fileno(), fcntl.LOCK_EX)
        yield


class Signer:
    """Signs with the key at `path`, one fresh one-time key per message.

    The counter is advanced and synced to disk before the signature is computed, so a crash can
    only skip a one-time key, never reuse one. Counter reservations serialize locally. Never use copies of the same key on different hosts."""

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

    def _reserve(self):
        with _counter_lock(self.path):
            return self._advance()

    def _advance(self):
        st = read_state(self.path)
        if bytes.fromhex(st["pub"]) != self.pub:
            raise SystemExit("LMS public key changed before counter reservation")
        q = int(st["next_q"])
        if q >= LEAVES:
            raise SystemExit(f"{self.path}: all {LEAVES} one-time keys are used: make a new LMS key")
        st["next_q"] = q + 1
        _write_atomic(self.path + ".state", json.dumps(st) + "\n")   # before the signature exists
        return q

    def sign(self, msg):
        q = self._reserve()
        if self._tree is None:
            self._tree = _tree(self.I, self.seed)
            if self._tree[1] != self.pub[24:]:
                raise SystemExit(f"{self.path}: the key does not match the public key in its state file")
        sig = sign_q(self.I, self.seed, q, msg, self._tree)
        if not verify(self.pub, msg, sig):
            raise SystemExit("LMS self-check failed")
        return sig


# ---- HSS, two levels (RFC 8554 section 6, L = 2) ----
#
# The root key (offline, its public key built into the firmware) signs release keys; a release key
# signs the manifests. A release key file comes with <file>.cert: the root's LMS signature over its
# public key. The HSS signature: u32 Nspk (1) || root signature || release public key || release
# signature over the message.

HSS_L1_PUB_OFF = 4 + SIG_LEN
HSS_L1_SIG_OFF = HSS_L1_PUB_OFF + PUB_LEN
HSS_SIG_LEN = HSS_L1_SIG_OFF + SIG_LEN   # 2,964


def hss_verify(root_pub, msg, sig):
    if len(sig) != HSS_SIG_LEN or sig[:4] != _u32(1):
        return False
    l1 = sig[HSS_L1_PUB_OFF:HSS_L1_SIG_OFF]
    return verify(root_pub, l1, sig[4:HSS_L1_PUB_OFF]) and verify(l1, msg, sig[HSS_L1_SIG_OFF:])


def read_cert(path):
    with open(path + ".cert") as f:
        c = json.load(f)
    return bytes.fromhex(c["root_pub"]), bytes.fromhex(c["pub"]), bytes.fromhex(c["sig"])


def new_release_key(root_path, out):
    """A new release (level-1) key at `out` (+ .state), signed by the root key at `root_path`
    (one of the root's one-time keys): the root's signature goes in `out`.cert. Returns
    (root public key, release public key)."""
    if os.path.exists(out + ".cert"):
        raise FileExistsError(f"{out}.cert already exists: never overwrite an LMS key")
    root = Signer(root_path)
    pub = keygen(out)
    sig = root.sign(pub)
    if not verify(root.pub, pub, sig):
        raise SystemExit("root signature self-check failed")
    _write_private(out + ".cert", json.dumps({"root_pub": root.pub.hex(), "pub": pub.hex(),
                                              "sig": sig.hex()}) + "\n", mode=0o644)
    return root.pub, pub


class HssSigner:
    """Signs with a release key and its root certificate. `pub` is the ROOT public key (the trust
    anchor the manifest's key id names)."""

    def __init__(self, release_path):
        try:
            self.pub, l1_pub, self.cert = read_cert(release_path)
        except FileNotFoundError:
            raise SystemExit(f"{release_path}.cert is missing: not a release key (make one with "
                             "`fwsign.py hss-new-release-key <root key> <out>`)")
        self.l1 = Signer(release_path)
        if self.l1.pub != l1_pub:
            raise SystemExit(f"{release_path}.cert belongs to another release key")
        self.l1_pub = l1_pub

    def remaining(self):
        return self.l1.remaining()

    def sign(self, msg):
        sig = _u32(1) + self.cert + self.l1_pub + self.l1.sign(msg)
        if not hss_verify(self.pub, msg, sig):
            raise SystemExit("HSS self-check failed")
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
    """The one-time keys `pub` used in the format 2 manifests `items` ((name, bytes) pairs): for a
    root key the q of its signatures over release keys, for a release key the q of its signatures
    over manifests. Only signatures that verify count. Returns (sorted distinct q list, names
    skipped, reused q list: one q over two different messages)."""
    kid = key_id(pub)
    seen, skipped = {}, []
    for name, m in items:
        tail = m[136:]
        if len(m) != 128 + 8 + HSS_SIG_LEN or m[4:6] != b"\x02\x00" or tail[:4] != _u32(1):
            skipped.append(name)
            continue
        l1 = tail[HSS_L1_PUB_OFF:HSS_L1_SIG_OFF]
        if m[128:136] == kid:                       # pub is the root: its signature over l1
            msg, sig = l1, tail[4:HSS_L1_PUB_OFF]
        elif l1 == pub:                             # pub is the release key: over the manifest
            msg, sig = context + m[:64] + m[128:136], tail[HSS_L1_SIG_OFF:]
        else:
            skipped.append(name)
            continue
        if not verify(pub, msg, sig):
            skipped.append(name)
            continue
        seen.setdefault(int.from_bytes(sig[:4], "big"), set()).add(msg)
    reused = sorted(q for q, msgs in seen.items() if len(msgs) > 1)
    return sorted(seen), skipped, reused


def recover_state(path, qs, margin=50, write=True):
    """next_q from the published signatures: max(q) + 1 + margin (margin alone when none were
    published), never below the local counter. Returns (old next_q or None, new next_q). With
    write, the state file is (re)written atomically."""
    if type(margin) is not int or margin < 0:
        raise SystemExit("recovery margin must be non-negative")
    with _counter_lock(path):
        return _recover_locked(path, qs, margin, write)


def _recover_locked(path, qs, margin, write):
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

