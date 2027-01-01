#!/usr/bin/env python3
"""Users download the pod's log and send it to support (the `log` command, log_keep.h), so no log line
may print a secret or a name that says where the pod is. This check reads every log call in src/
(log_printf, LOG_E/W/I/D, LOG_BOOT, log_lprintf, the repeat limiter) and fails when an argument is a
Wi-Fi name or password, a proxy setting, a token, key, nonce or signature, or the text of a command
or reply. Such text may go to the USB console with LOG_TRACE or log_reply, which the log does not keep."""
import pathlib
import re
import sys

SRC = pathlib.Path(__file__).resolve().parent.parent / "src"
CALL = re.compile(r"\b(?:log_printf|log_lprintf|log_vprintf|log_repeat_failf|log_repeat_okf|LOG_[EWID]|LOG_BOOT)\s*\(")
COMMENT = re.compile(r"//[^\n]*|/\*.*?\*/", re.S)
STRING = re.compile(r'"(?:\\.|[^"\\])*"')
SECRET = re.compile(
    r"ssid|passw|\bpsk\b|[.>]pass\b|[.>]user\b|auth_b64|proxy_auth|token|nonce|secret|seed|privkey|priv_key|secret_key|"
    r"key_pem|^\s*s_sig\s*$|payload|\bresp\b|\bjson\b|\bbuf\b(?!\[)|lease_id|(?:proxy|\bp)[.]host(?!\[0\])", re.I)
# x ? a : b prints a or b, never x: only what follows the (first) "?" is looked at.
CONDITION = re.compile(r"^[^?]*\?")


def call_text(code, i):
    """The call's text from its opening parenthesis at i - 1, and its arguments split at the top level."""
    depth, start, args, quote = 1, i, [], None
    while depth and i < len(code):
        c = code[i]
        if quote:
            if c == "\\":
                i += 1
            elif c == quote:
                quote = None
        elif c in "\"'":
            quote = c
        elif c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        elif c == "," and depth == 1:
            args.append(code[start:i])
            start = i + 1
        i += 1
    args.append(code[start:i - 1])
    return [re.sub(r"\s+", " ", a).strip() for a in args]


def secrets(args):
    for a in args:
        if SECRET.search(CONDITION.sub("", STRING.sub('""', a))):
            yield a


def scan(name, text):
    code = COMMENT.sub(lambda m: re.sub(r"[^\n]", " ", m.group(0)), text)
    calls, bad = 0, []
    for m in CALL.finditer(code):
        calls += 1
        for a in secrets(call_text(code, m.end())):
            bad.append((name, code.count("\n", 0, m.start()) + 1, a))
    return calls, bad


def self_test():
    """The lines this check was written for, as they were: a check that finds nothing proves nothing."""
    for line in ('log_printf("[wifi] configured for SSID \\"%s\\"\\n", s_cfg.ssid);',
                 'LOG_D("[cmd] -> ok  data=%s\\n", payload_json);',
                 'LOG_I("[cloud] proxy %s%s: reconnecting\\n", p.host[0] ? "set to " : "cleared", p.host);',
                 'LOG_I("[cloud] company CA %s, proxy %s\\n", "x", s_proxy.host[0] ? s_proxy.host : "none");',
                 'LOG_W("login %s", s_proxy.pass);'):
        if not scan("self-test", line)[1]:
            sys.exit(f"check_log_secrets: self-test: missed {line}")
    for line in ('LOG_I("[cloud] proxy %s\\n", s_proxy.host[0] ? "set" : "none");',
                 'LOG_TRACE("[cmd] -> ok  data=%s\\n", payload_json);'):
        if scan("self-test", line)[1]:
            sys.exit(f"check_log_secrets: self-test: refused {line}")


def main():
    self_test()
    calls, bad = 0, []
    for p in sorted(SRC.rglob("*.[ch]")):
        if p.name in ("bp_log.c", "bp_log.h"):
            continue
        n, b = scan(str(p.relative_to(SRC)), p.read_text(errors="replace"))
        calls += n
        bad += b
    for name, line, a in bad:
        print(f"check_log_secrets: src/{name}:{line}: logs `{a}`: the log is downloaded by users; leave it out, "
              "or use LOG_TRACE (console only)", file=sys.stderr)
    if bad:
        return 1
    print(f"check_log_secrets: PASS ({calls} log calls)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
