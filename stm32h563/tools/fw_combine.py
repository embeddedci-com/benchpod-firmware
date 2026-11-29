#!/usr/bin/env python3
"""Build the release file: loader + app + the app's CRC trailer (src/fw_image.h).

    fw_combine.py build/loader/loader.bin build/bench_pod_stm32-app.bin build/bench_pod_stm32.bin
    fw_combine.py --self-test

Layout from 0x08000000: the loader (at most 24 KB), 0xFF up to 0x6000, the app, 0xFF up to a 16-byte boundary, then the
16-byte trailer: "BPTR", covered length, CRC32 as the STM32 CRC unit computes it (poly 0x04C11DB7,
init 0xFFFFFFFF, 32-bit little-endian words, no reflection, no final XOR), and its complement.
"""
import struct
import sys

LOADER_MAX = 0x6000
APP_OFF = 0x6000
APP_MAX = 0x080E0000 - 0x08006000
INFO_OFF = 0x400
INFO_MAGIC = b"BPFW"
LAYOUT = 3
FLAG_ENFORCES_SIG = 0x1
TRAILER_MAGIC = 0x52545042


def stm32_crc(data):
    assert len(data) % 4 == 0
    crc = 0xFFFFFFFF
    for (w,) in struct.iter_unpack("<I", data):
        crc ^= w
        for _ in range(32):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def info(blob, what):
    if len(blob) < INFO_OFF + 16 or blob[INFO_OFF:INFO_OFF + 4] != INFO_MAGIC:
        sys.exit("fw_combine: %s has no fw_info block at 0x400" % what)
    _, layout, min_kb, flags, length = struct.unpack_from("<IHHII", blob, INFO_OFF)
    return layout, min_kb, flags, length


def combine(loader, app):
    if len(loader) > LOADER_MAX:
        sys.exit("fw_combine: the loader is %d bytes, more than %d" % (len(loader), LOADER_MAX))
    layout, min_kb, flags, _ = info(loader, "the loader")
    if layout != LAYOUT or not flags & FLAG_ENFORCES_SIG or min_kb != 1024:
        sys.exit("fw_combine: the loader's fw_info is not layout 3 / 1024 KB / enforces signatures")
    layout, _, _, length = info(app, "the app")
    if layout != LAYOUT:
        sys.exit("fw_combine: the app's fw_info is layout %d, not %d" % (layout, LAYOUT))
    if length != len(app):
        sys.exit("fw_combine: the app says it is %d bytes, the file has %d" % (length, len(app)))
    covered = (len(app) + 15) & ~15
    body = app + b"\xff" * (covered - len(app))
    if covered + 16 > APP_MAX:
        sys.exit("fw_combine: the app (%d bytes with its trailer) does not fit %d" % (covered + 16, APP_MAX))
    crc = stm32_crc(body)
    trailer = struct.pack("<IIII", TRAILER_MAGIC, covered, crc, crc ^ 0xFFFFFFFF)
    return loader + b"\xff" * (APP_OFF - len(loader)) + body + trailer


def self_test():
    assert stm32_crc(struct.pack("<I", 0x12345678)) == 0xDF8A8A2B   # the STM32 CRC unit's answer
    loader = bytearray(b"\x00" * 0x500)
    loader[INFO_OFF:INFO_OFF + 16] = struct.pack("<IHHII", 0x57465042, 3, 1024, 1, 0)
    app = bytearray(b"\x11" * 0x413)
    app[INFO_OFF:INFO_OFF + 16] = struct.pack("<IHHII", 0x57465042, 3, 1024, 1, len(app))
    out = combine(bytes(loader), bytes(app))
    assert len(out) == APP_OFF + 0x420 + 16
    assert out[APP_OFF:APP_OFF + len(app)] == app
    magic, covered, crc, inv = struct.unpack_from("<IIII", out, APP_OFF + 0x420)
    assert magic == TRAILER_MAGIC and covered == 0x420 and crc ^ inv == 0xFFFFFFFF
    assert crc == stm32_crc(out[APP_OFF:APP_OFF + covered])
    print("fw_combine: self-test passed")


def main():
    if sys.argv[1:] == ["--self-test"]:
        self_test()
        return
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    loader = open(sys.argv[1], "rb").read()
    app = open(sys.argv[2], "rb").read()
    out = combine(loader, app)
    open(sys.argv[3], "wb").write(out)
    print("fw_combine: %s = loader %d B (version %d) + app %d B + trailer (%d B)" %
          (sys.argv[3], len(loader), struct.unpack_from("<I", loader, INFO_OFF + 12)[0], len(app), len(out)))


if __name__ == "__main__":
    main()
