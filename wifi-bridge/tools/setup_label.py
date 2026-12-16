"""Generate a private setup partition and printable QR for one switch bridge.

Run once per new board. The name identifies a local label directory, never
a MAC-derived password. Existing credentials are never overwritten.
"""
import argparse
import os
from pathlib import Path
import re
import secrets

from lan_identity import provision


def label(directory: Path):
    import qrcode
    from qrcode.image.svg import SvgPathFillImage

    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    binary = directory / "setup.bin"
    if not binary.exists():
        with binary.open("xb") as f:
            f.write(b"BPS1" + secrets.token_hex(13).encode() + b"\xff" * (4096 - 30))
    data = binary.read_bytes()
    if len(data) != 4096 or not re.fullmatch(rb"BPS1[0-9a-f]{26}", data[:30]):
        raise ValueError("Invalid label partition. Do not flash.")
    provision(directory)
    ssid = "BenchPod-Setup-" + data[4:10].decode()
    password = data[10:30].decode()
    qr = qrcode.make(f"WIFI:T:WPA;S:{ssid};P:{password};;", image_factory=SvgPathFillImage)
    qr.save(str(directory / "join.svg"))
    print(f"{ssid}  QR: {directory / 'join.svg'}")


if __name__ == "__main__":
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=lambda s: s if re.fullmatch(r"[A-Za-z0-9_-]+", s)
                        else parser.error("Use letters, digits, _ and -"))
    args = parser.parse_args()
    label(Path(__file__).resolve().parents[1] / "factory" / args.board)
