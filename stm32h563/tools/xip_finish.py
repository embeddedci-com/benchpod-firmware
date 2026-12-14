#!/usr/bin/env python3
"""After the link: extract the W25Q images (.xip, .xip_prog, .xip_seq, .xip_seqp, .xip_seqx and .xip_seqt, src/xip_image.h), patch
each one's length and SHA-256 into the firmware (.xip_hash, .xip_prog_hash, ...), and publish them as blobs.

A slot may hold several images (parts): xip_seq holds .xip_seq at offset 0, .xip_seqp at
XIP_SEQ_PART_OFF (64 KB) and .xip_seqx at XIP_SEQX_PART_OFF (128 KB), .xip_seqt at XIP_SEQT_PART_OFF (192 KB). The blob is the parts back to back,
each padded with 0xFF to its offset; each part's own length and hash go into its record (.xip_seqc_hash,
.xip_seqp_hash, .xip_seqx_hash), the blob's into
the slot's (.xip_seq_hash), which the manifest, OTA, signing and xip_keep use.

  usage: xip_finish.py build/bench_pod_stm32.elf build/blobs

Writes <blobs>/blob-xip.bin and blob-xip_prog.bin and adds or replaces the "xip" and "xip_prog"
entries in <blobs>/blobs-manifest.json (written before the link by tools/blob_manifest.py), so
installers send them like the other blobs. The ELF is patched in place; the .bin and .hex are
made from it afterwards.
"""
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile

OBJCOPY = os.environ.get("OBJCOPY", "arm-none-eabi-objcopy")
MAGIC = 0x48504958  # "XIPH", xip_hash_t.magic

SEQ_PART_OFF = 0x10000    # XIP_SEQ_PART_OFF in src/xip_image.h
SEQX_PART_OFF = 0x20000   # XIP_SEQX_PART_OFF
SEQT_PART_OFF = 0x30000   # XIP_SEQT_PART_OFF
SEQS_PART_OFF = 0x3A000   # XIP_SEQS_PART_OFF (the compiler's refusal texts, no part hash: the slot's covers them)

# (blob name = slot name, the blob's hash section, its parts: (image section, the part's hash section or
# None when the part is the whole blob, offset in the blob))
IMAGES = (("xip", ".xip_hash", ((".xip", ".xip_usb_hash", 0), (".xip_maint", ".xip_maint_hash", 0x10000))),
          ("xip_prog", ".xip_prog_hash", ((".xip_prog", None, 0),)),
          ("xip_seq", ".xip_seq_hash", ((".xip_seq", ".xip_seqc_hash", 0), (".xip_seqp", ".xip_seqp_hash", SEQ_PART_OFF),
                                            (".xip_seqx", ".xip_seqx_hash", SEQX_PART_OFF),
                                            (".xip_seqt", ".xip_seqt_hash", SEQT_PART_OFF),
                                            (".xip_seqs", None, SEQS_PART_OFF))))


def section_bin(elf, section):
    with tempfile.NamedTemporaryFile(delete=False) as t:
        path = t.name
    try:
        subprocess.run([OBJCOPY, "-O", "binary", "-j", section, elf, path], check=True)
        return open(path, "rb").read()
    finally:
        os.unlink(path)


def patch_hash(elf, hash_section, data):
    sha = hashlib.sha256(data).digest()
    with tempfile.NamedTemporaryFile(delete=False) as t:
        t.write(struct.pack("<III", MAGIC, len(data), 0) + sha)   # magic, len, version 0, sha256
    try:
        subprocess.run([OBJCOPY, "--update-section", hash_section + "=" + t.name, elf], check=True)
    finally:
        os.unlink(t.name)
    return sha


def finish(elf, blobs, name, hash_section, parts):
    blob = b""
    for section, part_hash, off in parts:
        data = section_bin(elf, section)
        if len(blob) > off:
            raise SystemExit("xip_finish: %s starts at %#x in blob-%s.bin, but what comes before it ends at %#x"
                             % (section, off, name, len(blob)))
        blob += b"\xff" * (off - len(blob)) + data
        if part_hash:
            patch_hash(elf, part_hash, data)
    out = os.path.join(blobs, "blob-%s.bin" % name)
    open(out, "wb").write(blob)
    sha = patch_hash(elf, hash_section, blob)
    return {"name": name, "file": "blob-%s.bin" % name, "size": len(blob), "sha256": sha.hex(), "version": 0}


def main():
    elf, blobs = sys.argv[1], sys.argv[2]
    os.makedirs(blobs, exist_ok=True)
    entries = [finish(elf, blobs, *img) for img in IMAGES]

    man_path = os.path.join(blobs, "blobs-manifest.json")
    if os.path.isfile(man_path):
        man = json.load(open(man_path))
        names = {e["name"] for e in entries}
        man["blobs"] = [b for b in man["blobs"] if b.get("name") not in names]
        man["blobs"].extend(entries)
        with open(man_path, "w") as f:
            json.dump(man, f, indent=2)
            f.write("\n")
    for e in entries:
        print(f"{e['name']}: {e['size']} bytes in the W25Q image (blob-{e['name']}.bin), "
              f"sha256 {e['sha256'][:16]}...")
    return 0


if __name__ == "__main__":
    sys.exit(main())
