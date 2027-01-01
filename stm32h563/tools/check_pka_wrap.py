#!/usr/bin/env python3
"""check_pka_wrap.py ELF: the TLS elliptic-curve calls really go to the PKA (src/pka_ecc.c).

The linker's --wrap says nothing when the library renames a function or moves its caller into the
same file: the image then quietly runs in software. This checks that each wrapped function's callers
in psa_crypto_ecp.c and ecdsa.c branch to the wrapper. NM and OBJDUMP name the tools."""
import os, re, subprocess, sys

WRAPS = ("mbedtls_ecp_mul", "mbedtls_ecdsa_verify")
CALLERS = {"mbedtls_ecp_mul": ("mbedtls_psa_ecp_export_public_key", "mbedtls_psa_key_agreement_ecdh"),
           "mbedtls_ecdsa_verify": ("mbedtls_psa_ecdsa_verify_hash",)}


def calls(text):
    out, cur = {}, None
    for line in text.splitlines():
        m = re.match(r"[0-9a-f]+ <([^>]+)>:", line)
        if m:
            cur = out.setdefault(m.group(1), set())
        elif cur is not None:
            m = re.search(r"\bbl?(?:\.w)?\s+[0-9a-f]+ <([^>+]+)>", line)
            if m:
                cur.add(m.group(1))
    return out


def reaches(graph, fn, target, depth=3):
    """fn branches to target, directly or through a helper the compiler split off."""
    seen, todo = set(), [(fn, 0)]
    while todo:
        f, d = todo.pop()
        if target in graph.get(f, ()):
            return True
        if d < depth:
            todo += [(c, d + 1) for c in graph.get(f, ()) if c not in seen and not seen.add(c)]
    return False


def main():
    text = subprocess.run([os.environ.get("OBJDUMP", "arm-none-eabi-objdump"), "-d", sys.argv[1]],
                          check=True, capture_output=True, text=True).stdout
    g = calls(text)
    bad = [f"{c} does not reach __wrap_{w}" for w in WRAPS for c in CALLERS[w] if not reaches(g, c, "__wrap_" + w)]
    if bad:
        sys.exit("check_pka_wrap: " + "; ".join(bad))
    print("check_pka_wrap: key agreement and ECDSA verification go through src/pka_ecc.c")


main()
