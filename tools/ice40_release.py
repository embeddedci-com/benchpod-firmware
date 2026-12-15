#!/usr/bin/env python3
"""Hardware-verified iCE40 images for firmware releases.

A release must embed the gateware images that were tested on hardware, not a fresh CI build:
the CI toolchain (OSS CAD Suite, Linux) places the design differently from a local build, so
the same sources give a different bitstream with different clk48 margin (v40: loop 56.95 MHz
locally, 48.84 MHz in CI).  So the tested images are committed in ice40/release/ with a
MANIFEST, and the release job ships those.  The firmware does not embed them: the pod keeps
them in config-flash blob slots, and the STM32 build puts them in its blob directory
(stm32h563/Makefile).

  promote  copy the current ice40 build (make -C ice40 images) into ice40/release/ and write the
           MANIFEST.  Run it AFTER that exact build passed on hardware; --hw-verified says how.
           Refuses an image older than any gateware source (a build from before the last edit).
           The MANIFEST records the toolchain (yosys, the nextpnr revision) and the synthesis and
           place-and-route flags the Makefile passes in, so a promoted image can be rebuilt, and
           each image's clk48 Fmax and untimed clk <-> clk48 crossing delays from its nextpnr log.
  check    fail unless ice40/release/ is complete, untampered (sha256) and still matches the
           gateware sources (a source hash + GATEWARE_VERSION).  A gateware change without a
           new promote fails here: build, test on hardware, promote.  Prints each image's
           recorded timing (a MANIFEST from before the crossing delays were recorded shows them
           as not recorded).
  install  check, then put the promoted images where the STM32 build picks them up
           (ice40/bench_pod_fpga_vbench_pod_{loop,deep,emu}.bin + .gwversion).

Three images: loop (closed-loop DAC), deep (deep DAC replay) and, from gateware v54, emu (the
sensor emulation image, W25Q slot gw2).

The source hash covers what determines the bitstream's logic: ice40/src/*.v and *.vh, the pin
constraints, ABC9 mapping script, clocks.py and pin_clkdiv.py.  It does not cover the Makefile (seeds, synthesis flags): a seed
change alone does not invalidate a promoted image, which stays the tested one.  `check` only
notes when the Makefile's flags no longer match the ones the promoted images were built with.
"""
import argparse
import datetime
import hashlib
import os
import pathlib
import re
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
ICE40 = ROOT / "ice40"
REL = ICE40 / "release"
MANIFEST = REL / "MANIFEST"
IMAGES = ("loop", "deep", "emu")


def image_path(kind, base=None):
    return (base or ICE40) / f"bench_pod_fpga_vbench_pod_{kind}.bin"


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_files():
    files = sorted((ICE40 / "src").glob("*.v")) + sorted((ICE40 / "src").glob("*.vh"))
    files += [ICE40 / "vbench_pod.pcf", ICE40 / "clocks.py", ICE40 / "pin_clkdiv.py", ICE40 / "synth" / "area.abc"]
    return files


def build_inputs():
    """Everything an image's .bin is built from: the hashed sources plus the synthesis helpers."""
    return source_files() + sorted((ICE40 / "synth").glob("*.v")) + [ICE40 / "synth" / "check_dsp.py"]


def stale_against_sources(img):
    """The newest build input that is newer than img, or None when img is newer than all of them."""
    built = img.stat().st_mtime
    newer = [f for f in build_inputs() if f.exists() and f.stat().st_mtime > built]
    return max(newer, key=lambda f: f.stat().st_mtime) if newer else None


def source_hash():
    h = hashlib.sha256()
    for f in source_files():
        h.update(f.relative_to(ICE40).as_posix().encode() + b"\0")
        h.update(f.read_bytes().replace(b"\r\n", b"\n") + b"\0")
    return h.hexdigest()


def source_gw_version():
    m = re.search(r"GATEWARE_VERSION\(8'd(\d+)\)", (ICE40 / "src" / "top_v2.v").read_text())
    if not m:
        sys.exit("ice40_release: cannot find GATEWARE_VERSION in ice40/src/top_v2.v")
    return m.group(1)


def read_manifest():
    if not MANIFEST.exists():
        return None
    out = {}
    for line in MANIFEST.read_text().splitlines():
        if line and not line.startswith("#") and "=" in line:
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def tool_version(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, check=True)
        return (r.stdout.strip() or r.stderr.strip()).splitlines()[0]   # nextpnr prints to stderr
    except Exception:
        return "unknown"


def nextpnr_revision(exe="nextpnr-ice40"):
    """The nextpnr revision: the version its --version prints, or, for a build that prints an
    empty one (Homebrew's prints "(Version )"), the package version from the install path.  The
    binary's sha256 is appended so two builds that report the same version stay distinguishable."""
    path = shutil.which(exe)
    if not path:
        return "unknown"
    rev = ""
    m = re.search(r"\(Version ([^)]*)\)", tool_version([path, "--version"]))
    if m:
        rev = m.group(1).strip()
    if not rev:
        real = pathlib.Path(os.path.realpath(path))
        parts = real.parts
        if "Cellar" in parts and parts.index("Cellar") + 2 < len(parts):
            i = parts.index("Cellar")
            rev = f"homebrew {parts[i + 1]} {parts[i + 2]}"
        else:
            rev = "unknown"
    try:
        rev += f" (sha256 {sha256(pathlib.Path(os.path.realpath(path)))[:16]})"
    except OSError:
        pass
    return rev


def pnr_log(kind):
    return ICE40 / f"bench_pod_fpga_vbench_pod_{kind}.asc.pnr.log"


def last_match(kind, pattern):
    """The last value pattern finds in the image's nextpnr log (the post-route figure), else "unknown"."""
    log = pnr_log(kind)
    if not log.exists():
        return "unknown"
    found = re.findall(pattern, log.read_text())
    return found[-1] if found else "unknown"


def clk48_fmax(kind):
    return last_match(kind, r"Max frequency for clock 'clk48[^:]*: *([0-9.]+) MHz")


def crossings(kind):
    """The untimed crossings' max delays (ns), read like the Makefile's pnr macro reads them:
    x48 = clk -> clk48 (MAX_X48_NS), x24 = clk48 -> clk (MAX_X24_NS)."""
    return (last_match(kind, r"Max delay posedge clk +-> posedge clk48[^:]*: *([0-9.]+) ns"),
            last_match(kind, r"Max delay posedge clk48[^ ]* +-> posedge clk +: *([0-9.]+) ns"))


def git_commit():
    try:
        rev = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                             capture_output=True, text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "--", "ice40/src",
                                "ice40/vbench_pod.pcf", "ice40/clocks.py", "ice40/pin_clkdiv.py"],
                               capture_output=True, text=True, check=True).stdout.strip()
        return rev + (" (gateware sources modified)" if dirty else "")
    except Exception:
        return "unknown"


def cmd_promote(args):
    if not args.hw_verified.strip():
        sys.exit("ice40_release promote: --hw-verified is required (what hardware test this exact build passed)")
    gw = source_gw_version()
    routes = {}
    for kind in IMAGES:
        img = image_path(kind)
        if not img.exists():
            sys.exit(f"ice40_release promote: {img.relative_to(ROOT)} missing; run `make -C ice40 images` first")
        tag = (img.parent / (img.name + ".gwversion"))
        if tag.exists() and tag.read_text().strip() != gw:
            sys.exit(f"ice40_release promote: {img.name} was built as gateware v{tag.read_text().strip()}, "
                     f"but the sources say v{gw}; rebuild with `make -C ice40 images`")
        newer = stale_against_sources(img)
        if newer is not None:
            sys.exit(f"ice40_release promote: {img.relative_to(ROOT)} is older than {newer.relative_to(ROOT)}, "
                     f"so it was not built from the current sources; rebuild with `make -C ice40 images`, "
                     f"test that build on hardware, then promote")
        if int(gw) >= 76:
            path = pathlib.Path(str(pnr_log(kind)) + ".lag")
            report = path.read_text() if path.exists() else ""
            placed = re.search(r"^placed_seed (\d+) pin_clkdiv ([01])$", report, re.M)
            route = re.search(r"^route_ns ([0-9]+\.[0-9]+) hops", report, re.M)
            pin = "1" if "pin_clkdiv.py" in args.pnr_flags.split() else "0"
            if not (placed and route and float(route[1]) > 0 and
                    placed.groups() == (str(getattr(args, f"seed_{kind}")), pin)):
                sys.exit(f"ice40_release promote: {kind} missing or mismatched divider report, "
                         "rebuild with PNR_STRICT=1 and retest")
            routes[kind] = route[1]
    REL.mkdir(exist_ok=True)
    lines = [
        "# Hardware-verified iCE40 images that firmware releases install as config-flash blobs (tools/ice40_release.py).",
        "# Written by `make -C ice40 promote`; checked by `make -C ice40 check-release`.",
        f"gateware_version={gw}",
        f"source_sha256={source_hash()}",
        f"built_from={git_commit()}",
        f"promoted={datetime.date.today().isoformat()}",
        f"yosys={tool_version(['yosys', '-V'])}",
        f"nextpnr={tool_version(['nextpnr-ice40', '--version'])}",
        f"nextpnr_revision={nextpnr_revision()}",
        f"synth_flags={args.synth_flags.strip() or 'unknown'}",
        f"pnr_flags={args.pnr_flags.strip() or 'unknown'}",
        f"hw_verified={args.hw_verified.strip()}",
    ]
    for kind in IMAGES:
        dst = image_path(kind, REL)
        shutil.copyfile(image_path(kind), dst)
        seed = getattr(args, f"seed_{kind}", "unknown")
        defines = getattr(args, f"defines_{kind}", "")
        x48, x24 = crossings(kind)
        lines += [f"{kind}.sha256={sha256(dst)}", f"{kind}.seed={seed}",
                  f"{kind}.defines={defines.strip() or 'unknown'}",
                  f"{kind}.clk48_mhz={clk48_fmax(kind)}",
                  f"{kind}.x48_ns={x48}", f"{kind}.x24_ns={x24}"]
        if kind in routes:
            lines.append(f"{kind}.divider_route_ns={routes[kind]}")
    MANIFEST.write_text("\n".join(lines) + "\n")
    print(f"promoted gateware v{gw} to {REL.relative_to(ROOT)}/ (commit it with the sources)")


def check():
    """Return a list of problems (empty = the promoted images are good to embed)."""
    m = read_manifest()
    if m is None:
        return [f"{MANIFEST.relative_to(ROOT)} missing: no hardware-verified images promoted"]
    problems = []
    gw = source_gw_version()
    if m.get("gateware_version") != gw:
        problems.append(f"promoted images are gateware v{m.get('gateware_version')}, the sources are v{gw}")
    if m.get("source_sha256") != source_hash():
        problems.append("the gateware sources changed since the images were promoted")
    for kind in IMAGES:
        img = image_path(kind, REL)
        if not img.exists():
            problems.append(f"{img.relative_to(ROOT)} missing")
        elif sha256(img) != m.get(f"{kind}.sha256"):
            problems.append(f"{img.relative_to(ROOT)} does not match its MANIFEST sha256")
    if not m.get("hw_verified"):
        problems.append("MANIFEST has no hw_verified record")
    return problems


def cmd_check(args):
    problems = check()
    if problems:
        for p in problems:
            print(f"ice40_release: {p}", file=sys.stderr)
        print("ice40_release: build (`make -C ice40 images`), test that build on hardware, then "
              "`make -C ice40 promote HW_VERIFIED=\"...\"` and commit ice40/release/.", file=sys.stderr)
        sys.exit(1)
    m = read_manifest()
    print(f"ice40_release: gateware v{m['gateware_version']} images match the sources "
          f"(hardware: {m['hw_verified']})")
    for line in timing_lines(m):
        print(f"ice40_release: {line}")
    for note in flag_notes(m, args):
        print(f"ice40_release: note: {note}")


def timing_lines(m):
    """One line per image with the timing its MANIFEST records.  The crossing delays (x48_ns,
    x24_ns) are optional: MANIFESTs promoted before they were recorded do not have them."""
    out = []
    for kind in IMAGES:
        def val(key, unit):
            v = m.get(f"{kind}.{key}")
            return f"{v} {unit}" if v and v != "unknown" else "not recorded"
        out.append(f"{kind}: seed {m.get(f'{kind}.seed', 'unknown')}, clk48 {val('clk48_mhz', 'MHz')}, "
                   f"clk -> clk48 {val('x48_ns', 'ns')}, clk48 -> clk {val('x24_ns', 'ns')}")
    return out


def flag_notes(m, args):
    """Where the Makefile's current flags differ from the ones the promoted images were built
    with.  Informational only: the promoted images stay the hardware-tested ones (see above)."""
    current = {"synth_flags": getattr(args, "synth_flags", ""), "pnr_flags": getattr(args, "pnr_flags", ""),
               "loop.defines": getattr(args, "defines_loop", ""),
               "deep.defines": getattr(args, "defines_deep", ""),
               "emu.defines": getattr(args, "defines_emu", "")}
    notes = []
    for key, now in current.items():
        now = (now or "").strip()
        if not now:
            continue
        if key not in m:
            notes.append(f"the MANIFEST predates recording {key}")
        elif m[key] != now:
            notes.append(f"{key} is now '{now}', the promoted images were built with '{m[key]}'")
    return notes


def cmd_install(args):
    cmd_check(args)
    gw = read_manifest()["gateware_version"]
    for kind in IMAGES:
        dst = image_path(kind)
        shutil.copyfile(image_path(kind, REL), dst)
        (dst.parent / (dst.name + ".gwversion")).write_text(gw + "\n")
    print(f"ice40_release: installed the promoted v{gw} images for the firmware build")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("promote")
    p.add_argument("--hw-verified", required=True)
    p.add_argument("--seed-loop", default="unknown")
    p.add_argument("--seed-deep", default="unknown")
    p.add_argument("--seed-emu", default="unknown")
    c = sub.add_parser("check")
    i = sub.add_parser("install")
    for q in (p, c, i):
        q.add_argument("--synth-flags", default="", help="yosys synth_ice40 flags (the Makefile's SYNTH_FLAGS)")
        q.add_argument("--pnr-flags", default="", help="nextpnr-ice40 flags without the seed")
        q.add_argument("--defines-loop", default="", help="Verilog defines of the loop image")
        q.add_argument("--defines-deep", default="", help="Verilog defines of the deep image")
        q.add_argument("--defines-emu", default="", help="Verilog defines of the emulation image")
    p.set_defaults(fn=cmd_promote)
    c.set_defaults(fn=cmd_check)
    i.set_defaults(fn=cmd_install)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
