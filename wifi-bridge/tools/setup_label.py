"""Generate a private setup partition and printable label for one switch bridge.

Run once per new board. The name identifies a local label directory, never
a MAC-derived password. Existing credentials are never overwritten.
"""
import argparse
import os
from pathlib import Path
import re
import secrets

from lan_identity import provision


PAGE = "http://192.168.4.1"


def label_svg(ssid: str, password: str) -> str:
    """Two codes. An iPhone that joins with the first one often does not open the setup page by itself."""
    import qrcode

    out = []
    for x, text, title, below in (
            (0, f"WIFI:T:WPA;S:{ssid};P:{password};;", "1. Scan and join", ssid),
            (240, PAGE, "2. Then scan to set up", PAGE)):
        code = qrcode.QRCode(border=0)
        code.add_data(text)
        code.make()
        rows = code.get_matrix()
        path = "".join(f"M{c} {r}h1v1h-1z" for r, row in enumerate(rows) for c, dark in enumerate(row) if dark)
        out.append(f'<text x="{x + 120}" y="24">{title}</text>'
                   f'<path transform="translate({x + 30} 40) scale({180 / len(rows):.4f})" d="{path}"/>'
                   f'<text x="{x + 120}" y="246">{below}</text>')
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 480 260" width="60mm" height="32.5mm" '
            'shape-rendering="crispEdges" text-anchor="middle" font-family="Helvetica,Arial,sans-serif" '
            'font-size="16"><rect width="480" height="260" fill="white"/>' + "".join(out) + "</svg>\n")


def label(directory: Path):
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
    (directory / "label.svg").write_text(label_svg(ssid, data[10:30].decode()))
    print(f"{ssid}  label: {directory / 'label.svg'}")


if __name__ == "__main__":
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=lambda s: s if re.fullmatch(r"[A-Za-z0-9_-]+", s)
                        else parser.error("Use letters, digits, _ and -"))
    args = parser.parse_args()
    label(Path(__file__).resolve().parents[1] / "factory" / args.board)
