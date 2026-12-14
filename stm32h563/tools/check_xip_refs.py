#!/usr/bin/env python3
"""The rules for code that runs from the W25Q (src/xip_image.h), checked after every link.

  usage: check_xip_refs.py build/bench_pod_stm32.elf build
         check_xip_refs.py --self-test     (links two small ELFs and checks the checker on them)

1. Internal code and data never refer to an XIP symbol, except the table (xip_table): no direct
   branch into .xip, and no word in .text/.rodata/.data/.isr_vector that equals an XIP symbol's
   address (a function pointer or a constant's address). In .text the words are the data words
   the assembler marks with $d mapping symbols (the literal pools, which objdump prints as
   ".word"), not every halfword: two adjacent instructions read as one word can equal an address
   in an image (an IT then a MOVS reads 0x2009bfxx, inside the RAM-linked image), a false hit
   that comes and goes with the compiler version and the layout. A hit prints the disassembly
   around it. In the data sections a word counts only at a multiple of 4 in its input section (from
   the link map, when there is one): a pointer is aligned there, packed bytes across two entries
   are not (mbedTLS's md_info table reads 0x20098030, an address in the RAM window). A hit names
   its input section and object.
2. Only the dispatch table and the sequence hooks cleared before session exit may
   hold XIP function addresses.
3. XIP objects (xip_mod_*.o, the prog image's protocol files, sensor_def_compile.o and
   sensor_def_expr.o, the LAN certificate writer and the mbedTLS writers it alone uses) have no
   .data or .bss.
4. An image never calls into another one. Images at different addresses (memory-mapped builds):
   no word in one points into another. Images that share the RAM window (XIP_RAM=1, an overlay): no
   call (bl, or a b.w tail call) in one targets a function of another, unless the target is also a
   place in its own code (a function of its own, or for b.w a label inside one: a local jump) (the
   linker would resolve such a call to whatever the window holds at run time).
   In code, a word across two instructions (objdump's decoding) is no reference: only literal
   pools and data count.
"""
import glob
import os
import re
import struct
import subprocess
import sys
import tempfile

NM = os.environ.get("NM", "arm-none-eabi-nm")
OBJDUMP = os.environ.get("OBJDUMP", "arm-none-eabi-objdump")
OBJCOPY = os.environ.get("OBJCOPY", "arm-none-eabi-objcopy")
SIZE = os.environ.get("SIZE", "arm-none-eabi-size")
INTERNAL = (".isr_vector", ".text", ".rodata", ".data", ".xip_hash")


def sections(elf):
    out = subprocess.run([OBJDUMP, "-h", elf], capture_output=True, text=True, check=True).stdout
    return {m.group(1): (int(m.group(3), 16), int(m.group(2), 16))
            for m in re.finditer(r"^\s*\d+\s+(\S+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s", out, re.M)}


def section_bytes(elf, name):
    with tempfile.NamedTemporaryFile(delete=False) as t:
        path = t.name
    try:
        subprocess.run([OBJCOPY, "-O", "binary", "-j", name, elf, path], check=True)
        return open(path, "rb").read()
    finally:
        os.unlink(path)


def map_sections(elf):
    """The input sections of the link map next to the ELF: sorted (address, size, name, object); [] without a map."""
    path = os.path.splitext(elf)[0] + ".map"
    if not os.path.exists(path):
        return []
    out, name = [], None
    for line in open(path, errors="replace"):
        m = re.match(r"^ (\.\S+)\s*$", line)
        if m:
            name = m.group(1)
            continue
        m = re.match(r"^ (\.\S+)?\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S+)", line)
        if m:
            out.append((int(m.group(2), 16), int(m.group(3), 16), m.group(1) or name or "?", os.path.basename(m.group(4))))
            name = None
    out.sort(key=lambda x: (x[0], x[1]))
    return out


def map_owner(secs, addr):
    """(input section, object, offset in it) holding addr, or None."""
    import bisect
    k = bisect.bisect_right([x[0] for x in secs], addr) - 1
    for j in range(k, max(k - 16, -1), -1):   # empty sections (and fill) at the same address come first
        if secs[j][0] <= addr < secs[j][0] + secs[j][1]:
            return secs[j][2], secs[j][3], addr - secs[j][0]
    return None


def insn_bytes(elf, sec, lo, size):
    """A bytearray over the section: 1 where objdump decodes an instruction (code, not a literal pool or data)."""
    code = bytearray(size)
    d = subprocess.run([OBJDUMP, "-d", "-j", sec, elf], capture_output=True, text=True, check=True).stdout
    for line in d.splitlines():
        m = re.match(r"^\s*([0-9a-f]+):\t((?:[0-9a-f]{4} )+)\s*\t(\S+)", line)
        if m and not m.group(3).startswith("."):
            a = int(m.group(1), 16) - lo
            n = 2 * len(m.group(2).split())
            if 0 <= a and a + n <= size:
                code[a:a + n] = b"\x01" * n
    return code


# (name, output section, table symbol, start symbol): one entry per image (src/xip_image.h)
IMAGES = (
    ("usb", ".xip", "xip_table", "__xip_start"),
    ("maint", ".xip_maint", "xip_maint_table", "__xip_maint_start"),
    ("prog", ".xip_prog", "xip_prog_table", "__xip_prog_start"),
    ("seq", ".xip_seq", "xip_seq_table", "__xip_seq_start"),
    ("seqp", ".xip_seqp", "xip_seqp_table", "__xip_seqp_start"),
    ("seqx", ".xip_seqx", "xip_seqx_table", "__xip_seqx_start"),
    ("seqt", ".xip_seqt", "xip_seqt_table", "__xip_seqt_start"),
)
# The XIP objects of each image, by object file pattern, for the "no static state" rule.
OBJECTS = ("xip_mod_*.o", "xip_maint_mod.o", "cal_write.o", "xip_prog_mod.o", "prog_updi.o", "prog_pic.o", "prog_c2.o", "prog_tpi.o", "prog_pdi.o", "prog_sbw.o",
           "sensor_def_compile.o", "sensor_def_expr.o", "sensor_stim_cc.o", "sensor_def_up.o", "xip_seq_mod.o", "seq_compile.o", "seq_lex.o", "seq_prep.o", "seq_result.o", "seq_eval.o",
           "xip_seqp_mod.o", "seq_eval_cc.o", "seq_pod_wire.o", "seq_cap_json.o", "seq_cap.o", "seq_frame.o",
           "xip_seqx_mod.o", "seq_cap_plan.o", "seq_fset.o", "seq_stim.o", "seq_prep_end.o", "seq_eval_x.o", "seq_frame_x.o", "xip_seqt_mod.o", "seq_tl.o", "seq_split_t.o", "seq_eval_t.o", "seq_frame_t.o", "seq_fm_t.o",
           "lan_cert_writer.o", "x509write_crt.o", "x509write.o", "x509_create.o", "pkwrite.o")


def symbols(elf):
    """Symbols by section: {section: [(addr, name, is_function)]}, from objdump -t. (nm cannot say
    which of two images that share one RAM region a symbol belongs to.)"""
    out = subprocess.run([OBJDUMP, "-t", elf], capture_output=True, text=True, check=True).stdout
    res = {}
    for line in out.splitlines():
        if "\t" not in line or not re.match(r"^[0-9a-f]{8} ", line):
            continue
        left, right = line.split("\t", 1)
        sec, flags = left[17:].strip(), left[9:16]
        parts = right.split()
        if sec.startswith(".xip") and len(parts) >= 2:
            res.setdefault(sec, []).append((int(left[:8], 16), parts[-1], "F" in flags))
    return res


def cur_at(dis_lines, k):
    """The function (or section label) a disassembly line belongs to."""
    for ln in reversed(dis_lines[:k]):
        m = re.match(r"^[0-9a-f]{8} <(.+)>:", ln)
        if m:
            return m.group(1)
    return "?"


SELF_TEST_LD = """
SECTIONS {
  .text 0x08000000 : { *(.text*) }
  .rodata : { *(.rodata*) }
  .xip 0x2009b000 : { *(.xip) }
  .xip_maint 0x20080020 : AT(0x90211000) { *(.xip_maint) }
  .xip_prog 0x90241000 : { *(.xip_prog) }
  .xip_seq 0x20080000 : AT(0x90501000) { *(.xip_seq) }
  .xip_seqp 0x20080000 : AT(0x90511000) { *(.xip_seqp) }
  .xip_seqx 0x20080000 : AT(0x90521000) { *(.xip_seqx) }
  .xip_seqt 0x20080000 : AT(0x90531000) { *(.xip_seqt) }
}
"""
# Keep the synthetic wait address fixed with padding after a one-entry table at
# 0x2009b10c.
SELF_TEST_XIP = """
    .syntax unified
    .thumb
    .section .xip,"ax"
    .global xip_table, __xip_start, wait
__xip_start:
xip_table:
    .word 0x50495842, 1, 1, wait
    .space 4 * 63
    .type wait, %function
    .thumb_func
wait:
    bx lr
    .section .xip_maint,"ax"
    .global xip_maint_table, __xip_maint_start
__xip_maint_start:
xip_maint_table:
    .word 0x50495842, 1, 1, maint_fn
    .global maint_fn
    .thumb_func
maint_fn:
    bx lr
    .section .xip_prog,"ax"
    .global xip_prog_table, __xip_prog_start
__xip_prog_start:
xip_prog_table:
    .word 0x50495842, 1, 1, prog_fn
    .space 4 * 63
    .thumb_func
prog_fn:
    bx lr
    .section .xip_seq,"ax"
    .global xip_seq_table, __xip_seq_start, seq_only
__xip_seq_start:
xip_seq_table:
    .word 0x50495842, 1, 1, seq_only
    .space 4 * 63
    .space 64
    .type seq_only, %function
    .thumb_func
seq_only:
    bx lr
    .section .xip_seqp,"ax"
    .global xip_seqp_table, __xip_seqp_start, seqp_fn
__xip_seqp_start:
xip_seqp_table:
    .word 0x50495842, 1, 1, seqp_fn
    .space 4 * 63
    .type seqp_fn, %function
    .thumb_func
seqp_fn:
    XSEQP_BODY
    bx lr
    .section .xip_seqx,"ax"
    .global xip_seqx_table, __xip_seqx_start
__xip_seqx_start:
xip_seqx_table:
    .word 0x50495842, 1, 1, seqx_fn
    .space 4 * 63
    .thumb_func
seqx_fn:
    bx lr
    .section .xip_seqt,"ax"
    .global xip_seqt_table, __xip_seqt_start
__xip_seqt_start:
xip_seqt_table:
    .word 0x50495842, 1, 1, seqt_fn
    .space 4 * 63
    .thumb_func
seqt_fn:
    bx lr
"""
# What seqp_fn does in the default case (nothing), and in the overlay case (a call into the seq image,
# which shares its addresses).
XSEQP_DEFAULT = "nop"
XSEQP_CROSS = "bl seq_only"
WAIT = 0x2009b10c
SELF_TEST_CASES = (
    # (name, internal code, expected to fail, message the failure must carry); a name starting with
    # "overlay" links seqp_fn with a call into the seq image instead
    ("shifted overlay", ".thumb\n.text\n.global _start\n_start: bx lr\n", True, "calls maint_fn in the maint image"),
    ("callback just after table", ".thumb\n.text\n.global _start\n_start: bx lr\n", True, "callbacks are not allowed"),
    ("invalid table entry", ".thumb\n.text\n.global _start\n_start: bx lr\n", True, "invalid entry"),
    ("overlay: a call from one image into another at the same addresses", """
    .syntax unified
    .thumb
    .text
    .global _start
    .thumb_func
_start:
    bx lr
""", True, "calls seq_only in the seq image"),
    ("a literal-pool word holding wait's address", """
    .syntax unified
    .thumb
    .text
    .global _start
    .thumb_func
_start:
    ldr r0, =wait
    bx r0
    .ltorg
""", True, "holds the address of wait (a literal-pool word"),
    ("a .rodata word holding wait's address", """
    .syntax unified
    .thumb
    .text
    .global _start
    .thumb_func
_start:
    bx lr
    .section .rodata
    .word wait
""", True, "holds the address of wait"),
    # An even word at wait's address is a data pointer into the shared RAM window, not a
    # function pointer (those carry the Thumb bit): it links clean.
    ("an even data word at wait's address", """
    .syntax unified
    .thumb
    .text
    .global _start
    .thumb_func
_start:
    ldr r0, =0x2009b10c
    bx lr
    .ltorg
""", False, None),
    # Two instructions, at .text+2: as one word they read 0x2009b10c, wait's address. They are
    # code, not data, so this links clean (the halfword scan up to v64 flagged it).
    ("two instructions that read as wait's address", """
    .syntax unified
    .thumb
    .text
    .global _start
    .thumb_func
_start:
    nop
    .inst.n 0xb10c
    .inst.n 0x2009
    bx lr
""", False, None),
)


def self_test():
    import contextlib
    import io
    prefix = OBJDUMP[:-len("objdump")] if OBJDUMP.endswith("objdump") else "arm-none-eabi-"
    fails = 0
    with tempfile.TemporaryDirectory() as d:
        def path(n):
            return os.path.join(d, n)
        open(path("t.ld"), "w").write(SELF_TEST_LD)
        for body, fn in ((XSEQP_DEFAULT, "xip.s"), (XSEQP_CROSS, "xipx.s"),
                         ("bl maint_fn", "shifted.s"), (XSEQP_DEFAULT, "callback.s"), (XSEQP_DEFAULT, "invalid.s")):
            asm = SELF_TEST_XIP.replace("XSEQP_BODY", body)
            if fn == "callback.s":
                asm = asm.replace(".space 4 * 63", ".word wait\n    .space 4 * 62", 1)
            if fn == "invalid.s":
                asm = asm.replace("1, 1, wait", "1, 1, 0", 1)
            open(path(fn), "w").write(asm)
            subprocess.run([prefix + "as", "-mcpu=cortex-m33", "-o", path(fn[:-2] + ".o"), path(fn)], check=True)
        for i, (name, src, want_fail, want_msg) in enumerate(SELF_TEST_CASES):
            open(path(f"c{i}.s"), "w").write(src)
            subprocess.run([prefix + "as", "-mcpu=cortex-m33", "-o", path(f"c{i}.o"), path(f"c{i}.s")], check=True)
            elf = path(f"c{i}.elf")
            xo = path("xipx.o") if name.startswith("overlay") else path("xip.o")
            if name.startswith(("callback ", "invalid ", "shifted ")):
                xo = path(name.split()[0] + ".o")
            subprocess.run([prefix + "ld", "-T", path("t.ld"), "-o", elf, path(f"c{i}.o"), xo], check=True)
            if not want_fail and "two instructions" in name:
                # the case must really contain the look-alike word at a halfword offset
                b = section_bytes(elf, ".text")
                if struct.unpack_from("<I", b, 2)[0] != WAIT:
                    print(f"check_xip_refs self-test: '{name}': the instructions do not read as {WAIT:#x}")
                    fails += 1
                    continue
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = main(elf, d)
            ok = (rc != 0) == want_fail and (want_msg is None or want_msg in out.getvalue())
            if not ok:
                fails += 1
                print(f"check_xip_refs self-test: '{name}': want {'FAIL' if want_fail else 'pass'}, got rc {rc}:")
                print(out.getvalue())
    if fails:
        print(f"check_xip_refs self-test: {fails} of {len(SELF_TEST_CASES)} cases wrong")
        return 1
    print(f"check_xip_refs self-test: {len(SELF_TEST_CASES)} cases ok")
    return 0


def main(elf, build):
    secs = sections(elf)
    syms_by_sec = symbols(elf)
    bad = []
    all_syms = {}    # address -> name, over every image (internal code may hold none of them)
    all_funcs = set()  # the addresses in all_syms that are functions
    allowed = set()  # the tables and the images' first bytes
    ranges = []      # (lo, hi) of each image
    info = []
    for img, sec, table, start in IMAGES:
        if sec not in secs:
            print(f"check_xip_refs: no {sec} section")
            return 1
        lo, size = secs[sec]
        ranges.append((lo, lo + size))
        funcs, names = set(), {}
        for a, n, is_f in syms_by_sec.get(sec, []):
            if lo <= a < lo + size:
                all_syms.setdefault(a & ~1, n)
                names.setdefault(a & ~1, set()).add(n)
                if is_f:
                    funcs.add(a & ~1)
                    all_funcs.add(a & ~1)
        allowed |= {a for a, n in names.items() if n & {table, start}}
        tlo = next((a for a, n in names.items() if table in n), lo)
        info.append((img, sec, lo, size, funcs, all_syms, tlo))

    # Internal code and data: no branch into any image, no word equal to an image symbol's address.
    dis = subprocess.run([OBJDUMP, "-d", "--no-show-raw-insn"] + sum((["-j", s] for s in (".text", ".data", ".isr_vector") if s in secs), []) + [elf],
                         capture_output=True, text=True, check=True).stdout
    cur = None
    dis_lines = dis.splitlines()
    text_words = []  # (address, value, line index) of each data word in .text ($d: literal pools)
    dsec = None
    for k, line in enumerate(dis_lines):
        m = re.match(r"^Disassembly of section (\S+):", line)
        if m:
            dsec = m.group(1)
            continue
        m = re.match(r"^[0-9a-f]{8} <(.+)>:", line)
        if m:
            cur = m.group(1)
            continue
        m = re.match(r"^\s*([0-9a-f]+):\s+\.word\s+0x([0-9a-f]+)", line)
        if m:
            if dsec == ".text":
                text_words.append((int(m.group(1), 16), int(m.group(2), 16), k))
            continue
        m = re.match(r"^\s*[0-9a-f]+:\s+(b\S*|cb\S*)\s+([0-9a-f]+)\s", line)
        if m and any(lo <= int(m.group(2), 16) < hi for lo, hi in ranges):
            bad.append(f"branch from {cur} into an XIP image ({m.group(2)})")

    if ".text" in secs:
        vma, size = secs[".text"]
        b = section_bytes(elf, ".text")
        for a, v, k in text_words:
            # objdump's value must be the bytes there: a guard against a misparsed line
            if struct.unpack_from("<I", b, a - vma)[0] != v:
                bad.append(f".text+{a - vma:#x} ({a:#010x}): objdump says .word {v:#010x}, the bytes disagree")
                continue
            w = v & ~1
            # A pointer to Thumb code always has bit 0 set: an even word at a function's address
            # is a data pointer into the RAM window the images share (adc_pool), not a callback.
            if w in all_funcs and not (v & 1):
                continue
            if w in all_syms and w not in allowed:
                ctx = "\n".join("      " + ln for ln in dis_lines[max(0, k - 12):k + 3])
                bad.append(f".text+{a - vma:#x} ({a:#010x}) holds the address of {all_syms[w]} "
                           f"(a literal-pool word; the code around it, in {cur_at(dis_lines, k)}):\n{ctx}")
        if not text_words and size > 0x100:
            bad.append(".text has no .word in objdump's output: the literal pools were not found, so the check cannot run")
    msecs = map_sections(elf)
    for name in INTERNAL:
        if name not in secs or name == ".text":
            continue
        vma, _ = secs[name]
        b = section_bytes(elf, name)
        for i in range(0, len(b) - 3, 4):
            v = struct.unpack_from("<I", b, i)[0]
            w = v & ~1
            if w in all_funcs and not (v & 1):
                continue
            if w in all_syms and w not in allowed:
                own = map_owner(msecs, vma + i)
                # A pointer sits at a multiple of 4 in its input section (the compiler aligns both): bytes
                # elsewhere are packed data that equals an address by chance (mbedTLS's md_info entries
                # read 0x20098030 across two of them).
                if own and own[2] % 4:
                    continue
                where = f" (in {own[0]} of {own[1]}, +{own[2]:#x})" if own else ""
                bad.append(f"{name}+{i:#x} ({vma + i:#010x}) holds the address of {all_syms[w]}{where}")

    # These hooks live only inside prepare_entry and tl_entry. Match the actual
    # section's symbols because overlay addresses alias across different images.
    hooks = {
        "seqp": {"seq_pod_split_prep", "seq_pod_split_session", "seq_pod_wire", "seq_pod_pin_before"},
        "seqt": {"seq_pod_tl_plan", "seq_pod_split_prep_x"},
    }
    for img, sec, lo, size, funcs, _, tlo in info:
        b = section_bytes(elf, sec)
        local = {a & ~1: n for a, n, is_f in syms_by_sec[sec] if is_f}
        # The old 64-entry exemption also covered code and literals after short tables.
        if tlo != lo or len(b) < 12:
            bad.append(f"{sec}: missing or displaced dispatch table")
            continue
        magic, abi, count = struct.unpack_from("<III", b)
        tsize = 12 + 4 * count
        if magic != 0x50495842 or not abi or not count or tsize > len(b):
            bad.append(f"{sec}: invalid dispatch header")
            continue
        for i in range(count):
            entry = struct.unpack_from("<I", b, 12 + 4 * i)[0]
            if not (entry & 1) or (entry & ~1) not in funcs or (entry & ~1) < lo + tsize:
                bad.append(f"{sec}: invalid entry {i} ({entry:#x}), expected a local Thumb function")
        for i in range(tsize, len(b) - 3, 2):
            w = struct.unpack_from("<I", b, i)[0]
            if (w & 1) and (w & ~1) in funcs and local[w & ~1] not in hooks.get(img, ()):
                bad.append(f"{sec}+{i:#x} holds a pointer to the XIP function {local[w & ~1]} (callbacks are not allowed)")

    # Images that do not share addresses (memory-mapped builds) must not refer to each other at all;
    # the RAM overlay shares addresses, so the rule there is the table rule above plus the linker's
    # section-by-object assignment. Cross references show up as branches into the other image:
    for img, sec, lo, size, funcs, _, tlo in info:
        code = None   # the instruction bytes of this image: a word across two instructions is no reference
        for img2, sec2, lo2, size2, funcs2, _, _ in info:
            if img == img2 or (lo < lo2 + size2 and lo2 < lo + size):
                continue
            if code is None:
                code = insn_bytes(elf, sec, lo, size)
            b = section_bytes(elf, sec)
            for i in range(0, len(b) - 3, 2):
                if any(code[i:i + 4]):
                    continue
                w = struct.unpack_from("<I", b, i)[0]
                if lo2 <= (w & ~1) < lo2 + size2 and not (tlo <= lo + i < tlo + 12 + 4 * 64):
                    bad.append(f"{sec}+{i:#x} refers into the {img2} image")

    # Overlapping RAM overlays (including maintenance at +8 KiB): no call
    # from one into a function of another, even if their origins differ.
    tab = subprocess.run([OBJDUMP, "-t", elf], capture_output=True, text=True, check=True).stdout
    for img, sec, lo, size, funcs, _, tlo in info:
        own = {a & ~1 for a, n, f in syms_by_sec.get(sec, [])}
        extents = []   # (start, end) of each of its functions: a b.w into one is a local jump
        for line in tab.splitlines():
            m = re.match(r"^([0-9a-f]{8}) .{7} (\S+)\t([0-9a-f]{8}) ", line)
            if m and m.group(2) == sec and "F" in line[9:16]:
                a = int(m.group(1), 16) & ~1
                extents.append((a, a + int(m.group(3), 16)))
        others = [(img2, sec2, {a & ~1: n for a, n, f in syms_by_sec.get(sec2, []) if f})
                  for img2, sec2, lo2, size2, _, _, _ in info if img2 != img and lo < lo2 + size2 and lo2 < lo + size]
        if not others:
            continue
        d = subprocess.run([OBJDUMP, "-d", "--no-show-raw-insn", "-j", sec, elf], capture_output=True, text=True, check=True).stdout
        fn = "?"
        for line in d.splitlines():
            m = re.match(r"^[0-9a-f]{8} <(.+)>:", line)
            if m:
                fn = m.group(1)
                continue
            m = re.match(r"^\s*([0-9a-f]+):\s+(bl|b\.w|blx)\s+([0-9a-f]+)\b", line)
            if not m:
                continue
            t = int(m.group(3), 16) & ~1
            if t in own or (m.group(2) == "b.w" and any(s <= t < e for s, e in extents)):
                continue
            for img2, sec2, f2 in others:
                if t in f2:
                    bad.append(f"{sec} ({fn}, {m.group(1)}) calls {f2[t]} in the {img2} image: images never call each other")

    for pat in OBJECTS:
        for obj in sorted(glob.glob(os.path.join(build, pat))):
            out = subprocess.run([SIZE, "-A", obj], capture_output=True, text=True, check=True).stdout
            for line in out.splitlines():
                p = line.split()
                if len(p) >= 2 and p[0].startswith((".data", ".bss")) and p[1].isdigit() and int(p[1]) > 0:
                    bad.append(f"{os.path.basename(obj)} has {p[0]} ({p[1]} bytes): XIP modules keep no static state")

    if bad:
        print("check_xip_refs: FAIL (rules in src/xip_image.h)")
        for x in bad:
            print("  " + x)
        return 1
    for img, sec, lo, size, funcs, _, _ in info:
        print(f"check_xip_refs: {img}: {size} bytes in {sec}, only the table is referenced")
    return 0


if __name__ == "__main__":
    if sys.argv[1:] == ["--self-test"]:
        sys.exit(self_test())
    sys.exit(main(sys.argv[1], sys.argv[2]))
