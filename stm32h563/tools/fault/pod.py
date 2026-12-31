"""The runner's two views of the pod, both from outside: the USB console and the JSON API.

Nothing here trusts the pod's own "recovered": a capture counts as good when this computer checked
every sample of it against the gateware's ramp (`fault pattern on`).
"""
import base64
import json
import re
import socket
import ssl
import struct
import threading
import time

try:
    import serial
except ImportError:          # the tests do not need it
    serial = None


class LineBuffer:
    """Console lines from chunks: one line can arrive in pieces, and a reset can cut one short."""

    def __init__(self):
        self.rest = b""

    def feed(self, data):
        self.rest += data
        *lines, self.rest = self.rest.split(b"\n")
        return [self.clean(x) for x in lines]

    def flush(self):
        rest, self.rest = self.clean(self.rest), b""
        return [rest] if rest else []

    @staticmethod
    def clean(raw):
        text = raw.decode("utf-8", "replace").replace("\r", "")
        return re.sub(r"^(> )+", "", text).rstrip()


class Console:
    """The USB console. It disappears at every reset, so a thread keeps opening it again."""

    def __init__(self, port):
        self.port = port
        self.lines = []            # (time, text)
        self.links = []            # (time, True: opened / False: gone)
        self._ser = None
        self._stop = False
        self._cv = threading.Condition()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        buf = LineBuffer()
        while not self._stop:
            try:
                ser = serial.Serial(self.port, 115200, timeout=0.05, write_timeout=2)
            except (OSError, serial.SerialException):
                time.sleep(0.05)
                continue
            self._link(ser, True)
            try:
                while not self._stop:
                    data = ser.read(ser.in_waiting or 1)
                    if data:
                        self._add(buf.feed(data))
            except (OSError, serial.SerialException, TypeError):
                pass
            self._add(buf.flush())
            self._link(None, False)
            try:
                ser.close()
            except OSError:
                pass

    def _link(self, ser, up):
        with self._cv:
            self._ser = ser
            self.links.append((time.time(), up))
            self._cv.notify_all()

    def _add(self, lines):
        if not lines:
            return
        now = time.time()
        with self._cv:
            self.lines += [(now, x) for x in lines]
            self._cv.notify_all()

    def since(self, t0):
        with self._cv:
            return [(t, x) for t, x in self.lines if t >= t0]

    def link_events(self, t0):
        with self._cv:
            return [(t, up) for t, up in self.links if t >= t0]

    def command(self, text, expect, timeout=3.0):
        """Send one command; the match of `expect` in a line that came after it, or None."""
        t0, pattern = time.time(), re.compile(expect)
        with self._cv:
            self._cv.wait_for(lambda: self._ser is not None, timeout)
            ser, start = self._ser, len(self.lines)
        if ser is None:
            return None
        try:
            ser.write((text + "\r").encode())
        except (OSError, serial.SerialException):
            return None
        with self._cv:
            while True:
                for _, line in self.lines[start:]:
                    m = pattern.search(line)
                    if m:
                        return m
                start = len(self.lines)
                left = timeout - (time.time() - t0)
                if left <= 0:
                    return None
                self._cv.wait(left)

    def close(self):
        self._stop = True
        self._thread.join(2)


def ramp_error(samples):
    """None when every sample is the next step of the gateware's ramp, else what is wrong."""
    if not samples:
        return "no samples"
    step = samples[0] & 0xFF
    for i, v in enumerate(samples):
        want = ((step + i) & 0xFF) * 0x0101
        if v != want:
            return f"sample {i} is 0x{v:04x}, not 0x{want:04x}"
    return None


class Api:
    """The JSON API over the pod's USB network adapter (or Ethernet): one connection per command."""

    def __init__(self, addr):
        host, _, port = addr.partition(":")
        self.addr = (host, int(port or 8080))

    def call(self, cmd, timeout=3.0, give_up=None, **args):
        """The reply packets. OSError when the pod does not answer. give_up(): True when waiting on
        makes no sense any more (the pod restarted, so this connection is dead)."""
        end = time.time() + timeout
        out, buf = [], b""
        # A connection attempt made while the pod is down waits long after it is back: keep it short.
        with socket.create_connection(self.addr, min(timeout, 1.0)) as s:
            s.sendall((json.dumps({"cmd": cmd, "client_api": 2, **args}) + "\n").encode())
            while True:
                s.settimeout(max(0.01, min(0.1, end - time.time())))
                try:
                    data = s.recv(65536)
                except TimeoutError:
                    if time.time() >= end or (give_up and give_up()):
                        raise
                    continue
                if not data:
                    raise ConnectionError("the pod closed the connection")
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if not line.strip():
                        continue
                    out.append(json.loads(line))
                    if not out[-1].get("more"):
                        return out

    def ping(self, timeout=0.5):
        try:
            return self.call("ping", timeout)[0].get("status") == "ok"
        except (OSError, ValueError):
            return False

    def answers_over_tls(self, timeout=2.0, port=8443):
        """The pod answers on its network port. Any reply counts: there it wants TLS and tells a
        computer that is not paired its status only. Its certificate is self-signed."""
        ctx = ssl.create_default_context()
        ctx.check_hostname, ctx.verify_mode = False, ssl.CERT_NONE
        try:
            with socket.create_connection((self.addr[0], port), min(timeout, 1.0)) as raw:
                raw.settimeout(timeout)
                with ctx.wrap_socket(raw) as s:
                    s.sendall(b'{"cmd":"status","client_api":2}\n')
                    return s.recv(1) == b"{"
        except OSError:
            return False

    def status(self, timeout=3.0):
        try:
            r = self.call("status", timeout)[0]
            return r.get("data") if r.get("status") == "ok" else None
        except (OSError, ValueError):
            return None

    def capture(self, samples=4096, timeout=9.0, give_up=None):
        """(verdict, detail): "good"; "wrong": the pod said ok and the samples are not the ramp;
        "refused": the pod reported an error; "busy": something else has the capture engine;
        "silent": no answer. The pod's own time limit for a capture is 3 to 5 s."""
        try:
            packets = self.call("capture", timeout, give_up, samples=samples, sample_rate_hz=400000)
        except (OSError, ValueError) as e:
            return "silent", str(e) or type(e).__name__
        got = []
        for p in packets:
            if p.get("status") == "error":
                text = p.get("message") or p.get("code") or "error"
                return ("busy" if p.get("code") == "BP0047" else "refused"), text
            raw = base64.urlsafe_b64decode(p.get("b64", "") + "=" * (-len(p.get("b64", "")) % 4))
            if len(raw) % 2:
                return "wrong", f"a packet of {len(raw)} bytes, half a sample"
            got += struct.unpack(f"<{len(raw) // 2}H", raw)
        if len(got) != samples:
            return "wrong", f"{len(got)} samples of {samples}"
        bad = ramp_error(got)
        return ("wrong", bad) if bad else ("good", "")
