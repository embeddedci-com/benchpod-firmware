#!/usr/bin/env python3
"""Sign and verify BenchPod firmware and blob images (docs/design/firmware-signing.md).

Every asset gets a detached 128-byte manifest, `<asset>.sig`:

  off size field
    0    4 magic "BPSG"
    4    2 format (1)
    6    1 target: 0 firmware, 1 gw0, 2 gw1, 3 esp, 6 bridge (the Wi-Fi bridge's firmware), 7 gw2,
           8 bridge-id (a Wi-Fi bridge's identity certificate: the "image" is the bridge's 32-byte
           Ed25519 identity public key; never an update, the pod and the bridge have no OTA target 8)
    7    1 flags: bit 0 = floor release (firmware: installing it raises the pod's rollback floor
           to its release, firmware 3.10.7+); other bits 0
    8    4 image size
   12   32 SHA-256 of the image
   44    4 asset version (firmware: packed major<<16|minor<<8|patch; gateware: its version)
   48    4 release: packed firmware version of the release the asset belongs to
   52    2 fw_info layout (firmware only, else 0)
   54    2 fw_info min_flash_kb (firmware only, else 0)
   56    8 key_id: first 8 bytes of SHA-512(public key)
   64   64 Ed25519 signature over CONTEXT || bytes 0..63

All integers little-endian. A key file holds the 32-byte Ed25519 seed as 64 hex characters.

Format 2 (`<asset>.sig2`, 3,100 bytes) is the same 128 bytes with format = 2, followed by a
post-quantum signature (hybrid: a pod that knows format 2 needs both to verify), two-level HSS
(RFC 8554 section 6; both levels LMS_SHA256_M32_H10, LMOTS_SHA256_N32_W8; tools/fwlms.py):

  128    8 lms_key_id: first 8 bytes of SHA-256(the HSS ROOT public key, the built-in anchor)
  136    4 Nspk = 1 (big-endian)
  140 1452 the root's LMS signature over the release key's public key
 1592   56 the release (level-1) LMS public key
 1648 1452 the release key's LMS signature over CONTEXT_LMS || bytes 0..63 || lms_key_id

LMS keys are stateful (tools/fwlms.py): `keygen-lms` writes a ROOT key and its `.state` counter
file; `hss-new-release-key` makes a release key signed by the root (`<file>.cert` next to it);
signing advances a counter first and refuses to reuse a one-time key. `--lms-key` names the
release key.

  fwsign.py keygen OUT                      new key (file mode 0600); prints the public key only
  fwsign.py pubkey KEY                      public key + key_id of a key file
  fwsign.py sign --key KEY [--lms-key LKEY] --target T --release X.Y.Z [--version N] [--floor] IMAGE [-o OUT]
                                            with --lms-key also IMAGE.sig2 (format 2)
  fwsign.py sign-blobs --key KEY [--lms-key LKEY] --release X.Y.Z blobs-manifest.json
  fwsign.py keygen-lms OUT                  new HSS root key + OUT.state (one-time key counter)
  fwsign.py pubkey-lms KEY                  LMS public key, key id, one-time keys left
  fwsign.py hss-new-release-key ROOT OUT    new release key + OUT.state + OUT.cert (uses one root key)
  fwsign.py lms-recover-state KEY --from-releases|--from-dir DIR [--check]   counter from published .sig2
  fwsign.py sign-bridge-id --key KEY --id HEX64 --release X.Y.Z -o OUT   a bridge's identity certificate
  fwsign.py verify-bridge-id --pub HEX|FILE [--pub ...] --id HEX64 CERT
  fwsign.py verify --pub HEX|FILE [--pub ...] [--lms-pub HEX|FILE ...] [--target T] IMAGE [SIG]
  fwsign.py keys-header --pub FILE [--pub FILE ...] [--lms-pub FILE ...] -o OUT.h
  fwsign.py vectors -o OUT.json [--c-header OUT.h]   deterministic test vectors for the C and Go checks

KEY may be `env:NAME` to read the seed from an environment variable (CI).
"""
import argparse
import hashlib
import json
import os
import struct
import sys

# `cryptography` is imported only by the commands that sign or verify, so the firmware build
# (keys-header) runs on a machine without it.
def _ed25519():
    try:
        from cryptography.hazmat.primitives import serialization
        from cryptography.hazmat.primitives.asymmetric import ed25519
        from cryptography.exceptions import InvalidSignature
    except ImportError:
        sys.exit("fwsign.py: this command needs the Python package `cryptography` (pip install cryptography)")
    return serialization, ed25519, InvalidSignature

MAGIC = b"BPSG"
FORMAT = 1
FORMAT2 = 2
CONTEXT = b"benchpod-fw-sign:v1\x00"
CONTEXT_LMS = b"benchpod-fw-sign:v2-lms\x00"
MANIFEST_LEN = 128
SIGNED_LEN = 64
LMS_KEY_ID_LEN = 8


def _lms():
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import fwlms
    return fwlms


def manifest2_len():
    return MANIFEST_LEN + LMS_KEY_ID_LEN + _lms().HSS_SIG_LEN   # 3,100
# ota_target_t numbering in the firmware (4 ca and 5 tls are configuration, never signed).
TARGETS = {"firmware": 0, "gw0": 1, "gw1": 2, "esp": 3, "bridge": 6, "gw2": 7, "bridge-id": 8, "xip": 9, "xip_prog": 10, "xip_seq": 11}
FW_INFO_OFFSET = 0x400
FW_INFO_MAGIC = 0x57465042  # "BPFW"


def pack_version(text):
    """'3.5.1' or 'v3.5.1' -> 0x030501."""
    parts = text.lstrip("v").split("-")[0].split(".")
    if len(parts) != 3 or not all(p.isdigit() for p in parts):
        raise ValueError("version must look like X.Y.Z: %r" % text)
    major, minor, patch = (int(p) for p in parts)
    if major > 0xFFFF or minor > 0xFF or patch > 0xFF:
        raise ValueError("version out of range: %r" % text)
    return (major << 16) | (minor << 8) | patch


def unpack_version(v):
    return "%d.%d.%d" % (v >> 16, (v >> 8) & 0xFF, v & 0xFF)


def raw_public(priv):
    serialization, _, _ = _ed25519()
    return priv.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)


def key_id(pub):
    return hashlib.sha512(pub).digest()[:8]


def load_seed(spec):
    if spec.startswith("env:"):
        text = os.environ.get(spec[4:], "")
        if not text:
            sys.exit("environment variable %s is empty" % spec[4:])
    else:
        with open(os.path.expanduser(spec)) as f:
            text = f.read()
    seed = bytes.fromhex(text.strip())
    if len(seed) != 32:
        sys.exit("a key is a 32-byte seed in hex")
    return _ed25519()[1].Ed25519PrivateKey.from_private_bytes(seed)


def load_pub(spec):
    if os.path.exists(os.path.expanduser(spec)):
        with open(os.path.expanduser(spec)) as f:
            spec = f.read().split()[0]
    pub = bytes.fromhex(spec.strip())
    if len(pub) != 32:
        sys.exit("a public key is 32 bytes in hex")
    return pub


def fw_info_of(image):
    """(layout, min_flash_kb) from a firmware image's fw_info block, (0, 0) without one."""
    blk = image[FW_INFO_OFFSET:FW_INFO_OFFSET + 16]
    if len(blk) < 16:
        return 0, 0
    magic, layout, min_kb = struct.unpack_from("<IHH", blk)
    return (layout, min_kb) if magic == FW_INFO_MAGIC else (0, 0)


FLAG_FLOOR = 0x01


def build_body(image, target, version, release, kid, flags=0, fmt=FORMAT):
    t = TARGETS[target]
    layout, min_kb = fw_info_of(image) if t == 0 else (0, 0)
    body = MAGIC + struct.pack("<HBBI", fmt, t, flags, len(image)) + hashlib.sha256(image).digest()
    body += struct.pack("<IIHH", version, release, layout, min_kb) + kid
    assert len(body) == SIGNED_LEN
    return body


def sign(priv, image, target, version, release, flags=0, lms=None):
    """Format 1, or format 2 when `lms` (an fwlms.HssSigner: .pub the root public key, .sign(msg)
    the HSS signature) is given."""
    fmt = FORMAT2 if lms is not None else FORMAT
    body = build_body(image, target, version, release, key_id(raw_public(priv)), flags, fmt)
    sig = body + priv.sign(CONTEXT + body)
    if lms is None:
        return sig
    lkid = _lms().key_id(lms.pub)
    return sig + lkid + lms.sign(CONTEXT_LMS + body + lkid)


def parse(sig):
    """The manifest's fields as a dict, or raise ValueError."""
    if len(sig) < MANIFEST_LEN or sig[:4] != MAGIC:
        raise ValueError("bad length or magic")
    fmt, target, flags, size = struct.unpack_from("<HBBI", sig, 4)
    want = {FORMAT: MANIFEST_LEN, FORMAT2: manifest2_len()}.get(fmt)
    if want is None:
        raise ValueError("unknown format %d" % fmt)
    if len(sig) != want:
        raise ValueError("format %d manifest is %d bytes, want %d" % (fmt, len(sig), want))
    version, release, layout, min_kb = struct.unpack_from("<IIHH", sig, 44)
    names = {v: k for k, v in TARGETS.items()}
    if target not in names:
        raise ValueError("unknown target %d" % target)
    return {
        "target": names[target], "flags": flags, "size": size, "sha256": sig[12:44].hex(),
        "version": version, "release": unpack_version(release), "layout": layout,
        "min_flash_kb": min_kb, "key_id": sig[56:64].hex(), "format": fmt,
        **({"lms_key_id": sig[128:136].hex()} if fmt == FORMAT2 else {}),
    }


def verify(sig, image, pubs, target=None, lms_pubs=()):
    """'ok', or the reason it fails (same words as the firmware and the Go check). Format 2 needs
    both signatures: an unknown LMS key is 'unknown-key', a bad LMS signature 'signature'."""
    try:
        m = parse(sig)
    except ValueError:
        return "format"
    pub = next((p for p in pubs if key_id(p).hex() == m["key_id"]), None)
    if pub is None:
        return "unknown-key"
    _, ed25519, InvalidSignature = _ed25519()
    try:
        ed25519.Ed25519PublicKey.from_public_bytes(pub).verify(sig[64:128], CONTEXT + sig[:64])
    except InvalidSignature:
        return "signature"
    if m["format"] == FORMAT2:
        lms = _lms()
        lpub = next((p for p in lms_pubs if lms.key_id(p).hex() == m["lms_key_id"]), None)
        if lpub is None:
            return "unknown-key"
        if not lms.hss_verify(lpub, CONTEXT_LMS + sig[:SIGNED_LEN] + sig[128:136], sig[136:]):
            return "signature"
    if target is not None and m["target"] != target:
        return "target"
    if m["size"] != len(image) or m["sha256"] != hashlib.sha256(image).hexdigest():
        return "image"
    return "ok"


def cmd_keygen(a):
    if os.path.exists(a.out):
        sys.exit("%s exists; not overwriting a key" % a.out)
    serialization, ed25519, _ = _ed25519()
    priv = ed25519.Ed25519PrivateKey.generate()
    seed = priv.private_bytes(serialization.Encoding.Raw, serialization.PrivateFormat.Raw,
                              serialization.NoEncryption())
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fd = os.open(a.out, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(seed.hex() + "\n")
    pub = raw_public(priv)
    print("%s key_id=%s" % (pub.hex(), key_id(pub).hex()))


def cmd_pubkey(a):
    pub = raw_public(load_seed(a.key))
    print("%s key_id=%s" % (pub.hex(), key_id(pub).hex()))


def cmd_sign(a):
    image = open(a.image, "rb").read()
    release = pack_version(a.release)
    # Firmware and the bridge's firmware carry their own version (the pod compares the bridge's).
    version = int(a.version, 0) if a.version is not None else (release if a.target in ("firmware", "bridge") else 0)
    if a.floor and a.target != "firmware":
        sys.exit("--floor is for the firmware target only")
    priv = load_seed(a.key)
    flags = FLAG_FLOOR if a.floor else 0
    sig = sign(priv, image, a.target, version, release, flags)
    out = a.out or a.image + ".sig"
    with open(out, "wb") as f:
        f.write(sig)
    print("%s: %s %s key_id=%s" % (out, a.target, a.release, sig[56:64].hex()))
    if a.lms_key:
        signer = _lms().HssSigner(os.path.expanduser(a.lms_key))
        sig2 = sign(priv, image, a.target, version, release, flags, lms=signer)
        out2 = (a.out + "2") if a.out else a.image + ".sig2"
        with open(out2, "wb") as f:
            f.write(sig2)
        print("%s: format 2, lms_key_id=%s, %d one-time keys left" % (out2, sig2[128:136].hex(), signer.remaining()))


def cmd_sign_blobs(a):
    """Sign every blob a blobs-manifest.json lists (tools/blob_manifest.py), next to the file."""
    m = json.load(open(a.manifest))
    base = os.path.dirname(os.path.abspath(a.manifest))
    priv = load_seed(a.key)
    signer = _lms().HssSigner(os.path.expanduser(a.lms_key)) if a.lms_key else None
    release = pack_version(a.release)
    for b in m["blobs"]:
        # A blob that was not built has "file": null in a dev tree (the release job refuses that).
        path = os.path.join(base, b["file"]) if b.get("file") else None
        if not path or not b.get("size") or not os.path.exists(path):
            print("%s: not built, not signed" % (b.get("file") or b["name"]))
            continue
        image = open(path, "rb").read()
        with open(path + ".sig", "wb") as f:
            f.write(sign(priv, image, b["name"], int(b.get("version") or 0), release))
        print("%s.sig: %s %s" % (b["file"], b["name"], a.release))
        if signer:
            with open(path + ".sig2", "wb") as f:
                f.write(sign(priv, image, b["name"], int(b.get("version") or 0), release, lms=signer))
            print("%s.sig2: format 2" % b["file"])


def cmd_verify(a):
    image = open(a.image, "rb").read()
    sig = open(a.sig or a.image + ".sig", "rb").read()
    result = verify(sig, image, [load_pub(p) for p in a.pub], a.target,
                    [load_lms_pub(p) for p in a.lms_pub or ()])
    if result == "ok":
        print("ok:", json.dumps(parse(sig)))
    else:
        sys.exit("signature check failed: " + result)


def bridge_id_key(text):
    """A bridge identity public key: exactly 64 hex digits (32 bytes)."""
    text = text.strip().lower()
    if len(text) != 64 or any(c not in "0123456789abcdef" for c in text):
        sys.exit("--id must be the bridge's identity public key, 64 hex digits")
    return bytes.fromhex(text)


def cmd_sign_bridge_id(a):
    """A certificate (wifi-bridge/components/bridge_core/include/bwp_id.h): the manifest format,
    target bridge-id, over the bridge's identity public key. Size 32, SHA-256 of the key."""
    pub = bridge_id_key(a.id)
    sig = sign(load_seed(a.key), pub, "bridge-id", 0, pack_version(a.release))
    with open(a.out, "wb") as f:
        f.write(sig)
    print("%s: bridge-id %s key_id=%s" % (a.out, a.id.strip().lower(), sig[56:64].hex()))
    print("hex: " + sig.hex())


def cmd_verify_bridge_id(a):
    pub = bridge_id_key(a.id)
    sig = open(a.cert, "rb").read()
    result = verify(sig, pub, [load_pub(p) for p in a.pub], "bridge-id")
    if result != "ok":
        sys.exit("certificate check failed: " + result)
    print("ok:", json.dumps(parse(sig)))


def load_lms_pub(spec):
    """An LMS public key: 112 hex digits, or a file holding them (first word)."""
    if os.path.exists(os.path.expanduser(spec)):
        with open(os.path.expanduser(spec)) as f:
            spec = f.read().split()[0]
    pub = bytes.fromhex(spec.strip())
    if len(pub) != _lms().PUB_LEN:
        sys.exit("an LMS public key is 56 bytes in hex")
    return pub


def cmd_keygen_lms(a):
    lms = _lms()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    try:
        pub = lms.keygen(a.out)
    except FileExistsError as e:
        sys.exit(str(e))
    print("%s lms_key_id=%s" % (pub.hex(), lms.key_id(pub).hex()))


def cmd_hss_new_release_key(a):
    lms = _lms()
    out = os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    try:
        root_pub, pub = lms.new_release_key(os.path.expanduser(a.root), out)
    except FileExistsError as e:
        sys.exit(str(e))
    left = lms.LEAVES - lms.read_state(os.path.expanduser(a.root))["next_q"]
    print("release key %s lms_key_id=%s, signed by root %s (%d root one-time keys left)"
          % (pub.hex(), lms.key_id(pub).hex(), lms.key_id(root_pub).hex(), left))


def cmd_pubkey_lms(a):
    lms = _lms()
    st = lms.read_state(os.path.expanduser(a.key))
    pub = bytes.fromhex(st["pub"])
    print("%s lms_key_id=%s left=%d" % (pub.hex(), lms.key_id(pub).hex(), lms.LEAVES - st["next_q"]))


def _release_sig2s(repo):
    """Every .sig2 published on `repo`'s releases, as (\"<tag>/<asset>\", bytes), through gh."""
    import subprocess, tempfile
    tags = json.loads(subprocess.check_output(
        ["gh", "release", "list", "--repo", repo, "--limit", "1000", "--json", "tagName"], text=True))
    out = []
    with tempfile.TemporaryDirectory() as d:
        if len(tags) >= 1000:
            sys.exit("release history may be truncated, check a complete offline archive")
        for index, t in enumerate(x["tagName"] for x in tags):
            dd = os.path.join(d, str(index))
            os.makedirs(dd)
            r = subprocess.run(["gh", "release", "download", t, "--repo", repo, "--pattern", "*.sig2",
                                "--dir", dd], capture_output=True, text=True)
            if r.returncode != 0 and "no assets match" not in (r.stderr + r.stdout).lower():
                sys.exit("gh release download %s: %s" % (t, r.stderr.strip()))
            for f in sorted(os.listdir(dd)):
                with open(os.path.join(dd, f), "rb") as fh:
                    out.append(("%s/%s" % (t, f), fh.read()))
    return out


def _dir_sig2s(path):
    if not os.path.isdir(path):
        sys.exit("missing release signature directory")
    out = []
    for root, _, files in os.walk(path):
        for f in sorted(files):
            if f.endswith(".sig2"):
                with open(os.path.join(root, f), "rb") as fh:
                    out.append((os.path.relpath(os.path.join(root, f), path), fh.read()))
    return out


def cmd_lms_recover_state(a):
    """Rebuild (or check) an LMS key's counter from the signatures already published."""
    lms = _lms()
    key = os.path.expanduser(a.key)
    if not (a.from_releases or a.from_dir):
        sys.exit("give --from-releases (gh, the published releases) or --from-dir DIR")
    items = _dir_sig2s(a.from_dir) if a.from_dir else _release_sig2s(a.repo)
    pub = lms.public_of(key)
    qs, skipped, reused = lms.published_qs(pub, items, CONTEXT_LMS)
    top = qs[-1] if qs else None
    print("%d .sig2 found, %d one-time keys of lms_key_id %s used (highest q %s), %d skipped"
          % (len(items), len(qs), lms.key_id(pub).hex(), "none" if top is None else top, len(skipped)))
    if reused:
        sys.exit("one-time key(s) %s signed two different messages (reused): replace this key" % reused)
    if a.check:
        try:
            have = int(lms.read_state(key)["next_q"])
        except FileNotFoundError:
            sys.exit("%s.state is missing: run lms-recover-state without --check" % key)
        if top is not None and have <= top:
            sys.exit("%s.state is behind what is published: next_q %d, published q up to %d. Do not sign: "
                     "run `fwsign.py lms-recover-state %s --from-releases`" % (key, have, top, a.key))
        print("counter ok: next_q %d" % have)
        return
    if not qs and not os.path.exists(key + ".state"):
        sys.exit("no verified history for this lost counter. Replace the key")
    old, new = lms.recover_state(key, qs, margin=a.margin)
    print("next_q %s -> %d (%d one-time keys left)" % ("none" if old is None else old, new, lms.LEAVES - new))


def cmd_keys_header(a):
    lines = ["/* Generated by tools/fwsign.py keys-header. Do not edit. */",
             "#ifndef FW_SIGN_KEYS_GEN_H", "#define FW_SIGN_KEYS_GEN_H",
             "#define FW_SIGN_KEY_COUNT %d" % len(a.pub), "#define FW_SIGN_KEYS_INIT { \\"]
    for spec in a.pub:
        pub = load_pub(spec)
        name = os.path.basename(spec)
        lines.append("    /* %s, key_id %s */ \\" % (name, key_id(pub).hex()))
        lines.append("    { %s }, \\" % ", ".join("0x%02x" % b for b in pub))
    lines += ["}"]
    lms_pubs = a.lms_pub or []
    lines += ["#define FW_SIGN_LMS_KEY_COUNT %d" % len(lms_pubs), "#define FW_SIGN_LMS_KEYS_INIT { \\"]
    for spec in lms_pubs:
        pub = load_lms_pub(spec)
        lines.append("    /* %s */ \\" % os.path.basename(spec))
        lines.append("    { %s }, \\" % ", ".join("0x%02x" % b for b in pub))
    if not lms_pubs:
        lines.append("    { 0 } \\")
    lines += ["}"]
    if a.require_pq is not None:  # only the Wi-Fi bridge's build asks
        lines.append("#define FW_SIGN_REQUIRE_PQ %d" % a.require_pq)
    lines += ["#endif", ""]
    text = "\n".join(lines)
    if not os.path.exists(a.out) or open(a.out).read() != text:
        with open(a.out, "w") as f:
            f.write(text)


class _FixedLms:
    """A deterministic LMS signer for test vectors only: fixed seed, I, C and leaf order.
    Never use this pattern with a real key."""

    def __init__(self, seed, I, first_q):
        lms = _lms()
        self._lms, self.seed, self.I, self.q = lms, seed, I, first_q
        self.tree = lms._tree(I, seed)
        self.pub = lms.public_key(I, self.tree[1])

    def sign(self, msg):
        q = self.q
        self.q += 1
        C = hashlib.sha256(b"vector-C" + bytes(self.I) + struct.pack(">I", q)).digest()
        return self._lms.sign_q(self.I, self.seed, q, msg, self.tree, C)


class _FixedHss:
    """Two fixed LMS keys as an HSS pair (test vectors only): `pub` is the root's public key."""

    def __init__(self, root, release):
        self.root, self.l1 = root, release
        self.pub = root.pub
        self.cert = root.sign(release.pub)

    def sign(self, msg):
        return struct.pack(">I", 1) + self.cert + self.l1.pub + self.l1.sign(msg)


def cmd_vectors(a):
    """Fixed test key and images, so every implementation checks the same bytes."""
    ed = _ed25519()[1].Ed25519PrivateKey
    priv = ed.from_private_bytes(bytes(range(32)))
    other = ed.from_private_bytes(bytes(range(32, 64)))
    pub = raw_public(priv)
    fw = bytearray(b"\x5a" * 0x420)
    struct.pack_into("<IHH", fw, FW_INFO_OFFSET, FW_INFO_MAGIC, 2, 1024)
    fw = bytes(fw)
    enforcing = bytearray(fw)
    struct.pack_into("<I", enforcing, FW_INFO_OFFSET + 8, 1)   # fw_info reserved[0]: enforces signatures
    enforcing = bytes(enforcing)
    blob = bytes((i * 7) & 0xFF for i in range(1000))
    good = sign(priv, fw, "firmware", pack_version("3.6.0"), pack_version("3.6.0"))
    good_blob = sign(priv, blob, "gw1", 45, pack_version("3.6.0"))
    flipped = bytearray(good)
    flipped[100] ^= 1
    body_flip = bytearray(good)
    body_flip[48] ^= 1   # release field changed after signing
    bad_magic = b"XPSG" + good[4:]
    images = {"firmware": fw, "blob": blob, "firmware_changed": fw[:-1] + b"\x00",
              "firmware_short": fw[:-1], "firmware_enforcing": enforcing}
    cases = [
        ("good firmware", good, "firmware", "firmware", "ok"),
        ("good gateware blob", good_blob, "blob", "gw1", "ok"),
        ("firmware manifest used for a blob", good, "firmware", "gw1", "target"),
        ("image changed", good, "firmware_changed", "firmware", "image"),
        ("image shorter", good, "firmware_short", "firmware", "image"),
        ("signature byte flipped", bytes(flipped), "firmware", "firmware", "signature"),
        ("signed field changed", bytes(body_flip), "firmware", "firmware", "signature"),
        ("other key", sign(other, fw, "firmware", 0, 0), "firmware", "firmware", "unknown-key"),
        ("bad magic", bad_magic, "firmware", "firmware", "format"),
        ("short manifest", good[:127], "firmware", "firmware", "format"),
        ("good firmware that enforces signatures",
         sign(priv, enforcing, "firmware", pack_version("3.7.0"), pack_version("3.7.0")),
         "firmware_enforcing", "firmware", "ok"),
    ]
    # Format 2 (hybrid Ed25519 + LMS). The LMS test key: fixed seed and I, leaves from 5 up.
    root = _FixedLms(bytes(range(64, 96)), bytes(range(96, 112)), 3)
    lms = _FixedHss(root, _FixedLms(bytes(range(160, 192)), bytes(range(192, 208)), 5))
    other_lms = _FixedHss(_FixedLms(bytes(range(112, 144)), bytes(range(144, 160)), 0),
                          _FixedLms(bytes(range(208, 240)), bytes(range(240, 256)), 0))
    L = _lms()
    T = MANIFEST_LEN + LMS_KEY_ID_LEN          # where the HSS signature starts
    good2 = sign(priv, enforcing, "firmware", pack_version("4.0.9"), pack_version("4.0.9"), lms=lms)
    good2_blob = sign(priv, blob, "gw1", 45, pack_version("4.0.9"), lms=lms)
    lms_flip = bytearray(good2)
    lms_flip[T + L.HSS_L1_SIG_OFF + 600] ^= 1   # inside the release key's one-time signature
    root_flip = bytearray(good2)
    root_flip[T + 4 + 600] ^= 1                 # inside the root's signature over the release key
    l1_flip = bytearray(good2)
    l1_flip[T + L.HSS_L1_PUB_OFF + 40] ^= 1     # the release public key
    nspk = bytearray(good2)
    nspk[T + 3] = 2                             # Nspk 2: not a two-level HSS signature
    # a release key the root never signed: another root's certificate and release key
    foreign = sign(priv, enforcing, "firmware", pack_version("4.0.9"), pack_version("4.0.9"), lms=other_lms)
    unsigned_l1 = good2[:T] + foreign[T:T + L.HSS_L1_SIG_OFF] + good2[T + L.HSS_L1_SIG_OFF:]
    path_flip = bytearray(good2)
    path_flip[-1] ^= 1                    # the last node of the authentication path
    lkid_flip = bytearray(good2)
    lkid_flip[128] ^= 1                   # LMS key id: no such key
    ed_flip2 = bytearray(good2)
    ed_flip2[70] ^= 1                     # the Ed25519 signature of a format 2 manifest
    swapped = good2[:136] + good2_blob[136:]   # (same LMS key and key id)   # the blob's LMS signature under the firmware's head
    as_format1 = bytearray(good2[:128])        # format 2 head without its LMS part
    cases2 = [
        ("format 2 good firmware", good2, "firmware_enforcing", "firmware", "ok"),
        ("format 2 good gateware blob", good2_blob, "blob", "gw1", "ok"),
        ("format 2 LMS signature byte flipped", bytes(lms_flip), "firmware_enforcing", "firmware", "signature"),
        ("format 2 LMS path byte flipped", bytes(path_flip), "firmware_enforcing", "firmware", "signature"),
        ("format 2 root signature byte flipped", bytes(root_flip), "firmware_enforcing", "firmware", "signature"),
        ("format 2 release key byte flipped", bytes(l1_flip), "firmware_enforcing", "firmware", "signature"),
        ("format 2 Nspk not 1", bytes(nspk), "firmware_enforcing", "firmware", "signature"),
        ("format 2 release key not signed by the root", unsigned_l1, "firmware_enforcing", "firmware", "signature"),
        ("format 2 Ed25519 byte flipped", bytes(ed_flip2), "firmware_enforcing", "firmware", "signature"),
        ("format 2 LMS signature of another manifest", swapped, "firmware_enforcing", "firmware", "signature"),
        ("format 2 unknown LMS key", bytes(lkid_flip), "firmware_enforcing", "firmware", "unknown-key"),
        ("format 2 other LMS key",
         sign(priv, fw, "firmware", 0, 0, lms=other_lms), "firmware", "firmware", "unknown-key"),
        ("format 2 without its LMS part", bytes(as_format1), "firmware_enforcing", "firmware", "format"),
        ("format 2 LMS part cut short", good2[:-1], "firmware_enforcing", "firmware", "format"),
        ("format 2 image changed", good2, "firmware_changed", "firmware", "image"),
        ("format 1 still accepted",
         sign(priv, enforcing, "firmware", pack_version("3.7.0"), pack_version("3.7.0")),
         "firmware_enforcing", "firmware", "ok"),
    ]
    if a.format == 2:
        cases = cases2
    out = {
        "context": CONTEXT.decode("ascii").rstrip("\x00"),
        "public_key": pub.hex(),
        "key_id": key_id(pub).hex(),
        **({"context_lms": CONTEXT_LMS.decode("ascii").rstrip("\x00"),
            "lms_public_key": lms.pub.hex(),
            "lms_key_id": _lms().key_id(lms.pub).hex(),
            "lms_release_public_key": lms.l1.pub.hex(),
            "lms_release_key_id": _lms().key_id(lms.l1.pub).hex()} if a.format == 2 else {}),
        "images": {k: v.hex() for k, v in images.items()},
        "cases": [],
    }
    for name, sig, image, target, want in cases:
        assert verify(sig, images[image], [pub], target, [lms.pub]) == want, name
        out["cases"].append({"name": name, "sig": sig.hex(), "image": image,
                             "target": target, "want": want})
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    if a.c_header:
        write_c_vectors(a.c_header, pub, images, out["cases"], lms.pub if a.format == 2 else None)


def c_bytes(b):
    return ", ".join("0x%02x" % x for x in b)


def write_c_vectors(path, pub, images, cases, lms_pub):
    names = list(images)
    lines = ["/* Generated by tools/fwsign.py vectors. Do not edit. */",
             "static const uint8_t vec_pub[32] = { %s };" % c_bytes(pub)]
    if lms_pub:
        lines.append("static const uint8_t vec_lms_pub[56] = { %s };" % c_bytes(lms_pub))
    for n in names:
        lines.append("static const uint8_t vec_img_%s[] = { %s };" % (n, c_bytes(images[n])))
    lines.append("static const struct { const uint8_t *data; size_t len; uint8_t sha256[32]; } vec_images[] = {")
    lines += ["    { vec_img_%s, sizeof(vec_img_%s), { %s } }," % (n, n, c_bytes(hashlib.sha256(images[n]).digest()))
              for n in names]
    lines.append("};")
    for i, c in enumerate(cases):
        lines.append("static const uint8_t vec_sig_%d[] = { %s };" % (i, c_bytes(bytes.fromhex(c["sig"]))))
    lines.append("static const struct { const char *name; const uint8_t *sig; size_t sig_len; "
                 "int image; uint8_t target; const char *want; } vec_cases[] = {")
    for i, c in enumerate(cases):
        lines.append('    { "%s", vec_sig_%d, sizeof(vec_sig_%d), %d, %d, "%s" },' % (
            c["name"], i, i, names.index(c["image"]), TARGETS[c["target"]], c["want"]))
    lines += ["};", ""]
    with open(path, "w") as f:
        f.write("\n".join(lines))


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("keygen"); s.add_argument("out"); s.set_defaults(fn=cmd_keygen)
    s = sub.add_parser("pubkey"); s.add_argument("key"); s.set_defaults(fn=cmd_pubkey)
    s = sub.add_parser("keygen-lms"); s.add_argument("out"); s.set_defaults(fn=cmd_keygen_lms)
    s = sub.add_parser("pubkey-lms"); s.add_argument("key"); s.set_defaults(fn=cmd_pubkey_lms)
    s = sub.add_parser("hss-new-release-key",
                       help="a new release (level-1) LMS key signed by the root key: OUT, OUT.state, OUT.cert")
    s.add_argument("root"); s.add_argument("out"); s.set_defaults(fn=cmd_hss_new_release_key)
    s = sub.add_parser("sign")
    s.add_argument("--key", required=True)
    s.add_argument("--lms-key", help="also write IMAGE.sig2, format 2 (uses one LMS one-time key)")
    s.add_argument("--target", required=True, choices=TARGETS)
    s.add_argument("--release", required=True, help="firmware release, X.Y.Z")
    s.add_argument("--version", help="asset version (default: the release for firmware and bridge, 0 else)")
    s.add_argument("--floor", action="store_true",
                   help="mark a firmware as a floor release: pods that install it refuse older signed firmware")
    s.add_argument("-o", "--out")
    s.add_argument("image")
    s.set_defaults(fn=cmd_sign)
    s = sub.add_parser("sign-blobs")
    s.add_argument("--key", required=True)
    s.add_argument("--lms-key", help="also write <blob>.sig2, format 2 (one LMS one-time key per blob)")
    s.add_argument("--release", required=True)
    s.add_argument("manifest")
    s.set_defaults(fn=cmd_sign_blobs)
    s = sub.add_parser("sign-bridge-id")
    s.add_argument("--key", required=True)
    s.add_argument("--id", required=True, help="the bridge's identity public key, 64 hex digits")
    s.add_argument("--release", required=True, help="firmware release, X.Y.Z (recorded in the certificate)")
    s.add_argument("-o", "--out", required=True)
    s.set_defaults(fn=cmd_sign_bridge_id)
    s = sub.add_parser("verify-bridge-id")
    s.add_argument("--pub", action="append", required=True)
    s.add_argument("--id", required=True)
    s.add_argument("cert")
    s.set_defaults(fn=cmd_verify_bridge_id)
    s = sub.add_parser("verify")
    s.add_argument("--pub", action="append", required=True)
    s.add_argument("--lms-pub", action="append", help="LMS public key (format 2)")
    s.add_argument("--target", choices=TARGETS)
    s.add_argument("image")
    s.add_argument("sig", nargs="?")
    s.set_defaults(fn=cmd_verify)
    s = sub.add_parser("lms-recover-state",
                       help="set an LMS key's counter past every published .sig2 it signed (+ a margin)")
    s.add_argument("key")
    s.add_argument("--from-releases", action="store_true", help="read the .sig2 of every release (gh)")
    s.add_argument("--from-dir", help="read .sig2 files under this directory instead")
    s.add_argument("--repo", default="embeddedci-com/benchpod-firmware")
    s.add_argument("--margin", type=int, default=50, help="one-time keys skipped past the highest published")
    s.add_argument("--check", action="store_true",
                   help="write nothing; fail when the local counter is not past every published q")
    s.set_defaults(fn=cmd_lms_recover_state)
    s = sub.add_parser("keys-header")
    s.add_argument("--pub", action="append", required=True)
    s.add_argument("--lms-pub", action="append", help="LMS public key file (format 2)")
    s.add_argument("--require-pq", type=int, choices=(0, 1), help="Wi-Fi bridge: define FW_SIGN_REQUIRE_PQ")
    s.add_argument("-o", "--out", required=True)
    s.set_defaults(fn=cmd_keys_header)
    s = sub.add_parser("vectors")
    s.add_argument("-o", "--out", required=True)
    s.add_argument("--c-header", help="also write the vectors as a C header (host tests)")
    s.add_argument("--format", type=int, choices=(1, 2), default=1,
                   help="2: the format 2 (Ed25519 + LMS) cases, kept in their own files")
    s.set_defaults(fn=cmd_vectors)
    a = p.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
