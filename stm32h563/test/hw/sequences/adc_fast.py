"""v75+ internal DAC-to-ADC check. Take podlock, power off the DUT and stop other activity.

Run with an analog BenchPod, embeddedci and numpy. Uses cal1 only.
Includes a host-clock comparison on the loop image.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import time

import numpy as np
from embeddedci.benchpod import BenchPod, FpgaImage
from embeddedci.benchpod.sequences.wire import SequenceWire


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_square(bp, request, divider, count=64_000):
    expected = 24_000_000 / divider
    cap = bp.capture_adc(count, sample_rate_hz=request)
    require(abs(cap.sample_rate_hz - expected) <= 1, f"reported {cap.sample_rate_hz} vs {expected}")
    data = np.asarray(cap.counts, dtype=np.int64)
    low, high = np.percentile(data, [10, 90])
    require(len(data) == count and high - low > 800, "missing cal1 square")
    state = data > (low + high) / 2
    rises = np.flatnonzero(~state[:-1] & state[1:]) + 1
    rises = rises[np.insert(np.diff(rises) > 100, 0, True)]
    require(len(rises) >= count * 1000 / expected - 2, "missing cycles")
    # A 1 kHz square has 400 samples per cycle at the default rate.
    # Check each period too so a dropped conversion cannot hide in a mean.
    periods = np.diff(rises)
    measured = 1000 * periods.mean()
    require(abs(measured / expected - 1) < 0.002 and
            np.max(abs(periods - expected / 1000)) < 3, f"bad periods at {request} Hz")
    print(f"requested {request} reported {cap.sample_rate_hz:.2f} measured {measured:.2f} S/s")


def check_host_clock(bp):
    """Compare two million samples with independently timed DAC changes.

    Capture and generation share the oscillator, so counting periods
    alone cannot reveal common clock error. USB latency limits this
    check to gross rate errors, not oscillator calibration.
    """
    stamps = []
    with ThreadPoolExecutor(max_workers=1) as pool:
        capture = pool.submit(bp.capture_adc, 2_000_000, sample_rate_hz=444_444)
        start = time.monotonic() + 0.4
        for i in range(16):
            time.sleep(max(0, start + 0.25 * i - time.monotonic()))
            stamps.append(time.monotonic())
            if i % 2:
                bp.dac_stop()
            else:
                bp.generate("square", freq_hz=5000, amplitude=0.8, offset=1.5, route=False)
        cap = capture.result()
    data = np.asarray(cap.counts, dtype=np.int64).reshape(20_000, 100)
    # A 100-sample bin spans a cycle. Unwrap codes before testing swing.
    centered = (data - np.median(data, axis=1, keepdims=True) + 32768) % 65536 - 32768
    active = np.ptp(centered, axis=1) > 800
    events = (np.flatnonzero(active[1:] != active[:-1]) + 1) * 100
    require(len(events) == len(stamps), f"expected 16 DAC transitions, saw {len(events)}")
    elapsed = np.array(stamps) - stamps[0]
    rate = np.polyfit(elapsed, events, 1)[0]
    print(f"Host clock {rate:.2f} S/s over {len(events)} transitions")
    require(abs(rate / (24_000_000 / 54) - 1) < 0.005,
            f"host rate mismatch: {rate}, send times {elapsed}, observed samples {events}")


def run(bp):
    rails = bp.target_status().supplies
    require(all(not rails[k].enabled for k in ("5v", "external")), "DUT supplies must be off")
    with ExitStack() as cleanup:
        cleanup.callback(bp.fpga_image, FpgaImage.LOOP)
        cleanup.callback(bp.analog_path, "off")
        cleanup.callback(bp.dac_stop)
        for image in (FpgaImage.DEEP_REPLAY, FpgaImage.EMULATION, FpgaImage.LOOP):
            info = bp.fpga_image(image)
            require(info.image == image and info.version >= 75, f"unexpected image {info}")
            print(image.name)
            bp.analog_path("cal1")
            with bp.generate("square", freq_hz=1000, amplitude=0.8, offset=1.5, route=False):
                time.sleep(0.05)
                for divider in (60, 54, 59, 55, 58, 56, 57, 60):
                    check_square(bp, round(24_000_000 / divider), divider)
                check_square(bp, 444_444, 54, count=1_000_000)
            wire = SequenceWire(bp)
            wire.compile("def f(bp):\n    sleep(1 * ms)\n")
            capture = {"adc": {"source": "cal1", "rate_hz": 444444}, "post_us": 2000}
            # Passive LA input, internal DAC, and fastest ADC together.
            capture.update(la=[6], rate_hz=3_000_000)
            with bp.generate("square", freq_hz=1000, amplitude=0.8, offset=1.5, route=False):
                result = wire.run({}, async_=False, timeout_s=10, options={"capture": capture})
            c = result.get("capture") or {}
            require(result.get("status") == "done" and not c.get("error") and not c.get("truncated"),
                    str((result.get("faults"), c))[:800])
            # A sleep-only program has no scheduled steps. The window is
            # anchored to t0, not to the return time of the program.
            require(c["pre_us"] == 100 and c["post_us"] == 2000, str(c))
            # seq_cap_plan includes the first sample at or beyond the end.
            # LA sample 0 starts at -100 us, ADC sample 0 follows 46 clocks later.
            for stream, divider in (("la", 8), ("adc", 54)):
                clocks = 2100 * 24 - (divider - 8)
                require(abs(c[f"{stream}_rate_hz"] - 24_000_000 / divider) < 1, str(c))
                require(c[f"{stream}_samples"] == clocks // divider + 2, str(c))
            print(f"Concurrent LA {c['la_samples']} ADC {c['adc_samples']} samples")
        bp.analog_path("cal1")
        check_host_clock(bp)
    print("PASS fast ADC")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("connection")
    pod = BenchPod(parser.parse_args().connection)
    try:
        run(pod)
    finally:
        pod.close()
