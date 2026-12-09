#!/usr/bin/env python3
"""The firmware links newlib-nano, whose printf family has no `ll` length modifier: "%lld" prints "ld"
(and the rest of the arguments shift). The host tests use the system libc and never see it, so this
check fails on any %ll / %j conversion or PRI?64 / PRI?MAX macro in a string literal under src/.
Write 64-bit values by hand (seq_result.c fmt_i64, sensor_mgr.c, power_profile.c) or cast to long when
the value fits."""
import pathlib
import re
import sys

SRC = pathlib.Path(__file__).resolve().parent.parent / "src"
CONV = re.compile(r"%[-+ #0]*(\d+|\*)?(\.(\d+|\*))?(ll|j)[diouxX]")
MACRO = re.compile(r"\bPRI[diouxX](64|MAX)\b")
COMMENT = re.compile(r"//[^\n]*|/\*.*?\*/", re.S)
STRING = re.compile(r'"(\\.|[^"\\\n])*"')


def blank(m):   # keep the line numbers
    return re.sub(r"[^\n]", " ", m.group(0))


def main():
    bad = []
    for p in sorted(SRC.glob("*.[ch]")):
        text = p.read_text(errors="replace")
        code = COMMENT.sub(blank, text)   # strings with "//" or "/*" inside: rare, and none hold %ll
        for m in MACRO.finditer(code):
            bad.append((p.name, code.count("\n", 0, m.start()) + 1, m.group(0)))
        for s in STRING.finditer(code):
            for c in CONV.finditer(s.group(0)):
                bad.append((p.name, code.count("\n", 0, s.start()) + 1, c.group(0)))
    for name, line, what in bad:
        print(f"check_printf_ll: src/{name}:{line}: {what}: newlib-nano has no %ll/%j (it prints 'ld'); "
              "format 64-bit values by hand", file=sys.stderr)
    if bad:
        return 1
    print("check_printf_ll: PASS (no %ll/%j conversions in src/)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
