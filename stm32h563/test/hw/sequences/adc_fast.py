"""v75 internal DAC-to-ADC check. Take podlock, power off the DUT and stop other activity.

Run with an analog BenchPod, embeddedci and numpy. Uses cal1 only.
The independent host-clock check should also run during board qualification.
"""
import argparse
from contextlib import ExitStack
import time

import numpy as np
from embeddedci.benchpod import BenchPod, FpgaImage
from embeddedci.benchpod.sequences.wire import SequenceWire


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_square(bp, request, divider):
    expected = 24_000_000 / divider
    cap = bp.capture_adc(64_000, sample_rate_hz=request)
    require(abs(cap.sample_rate_hz - expected) <= 1, f"reported {cap.sample_rate_hz} vs {expected}")
    data = np.asarray(cap.counts, dtype=np.int64)
    low, high = np.percentile(data, [10, 90])
    require(len(data) == 64_000 and high - low > 800, "missing cal1 square")
    state = data > (low + high) / 2
    rises = np.flatnonzero(~state[:-1] & state[1:]) + 1
    rises = rises[np.insert(np.diff(rises) > 100, 0, True)]
    require(len(rises) >= 140, "missing cycles")
    # A 1 kHz square has 400 samples per cycle at the default rate.
    # Check each period too so a dropped conversion cannot hide in a mean.
    periods = np.diff(rises)
    measured = 1000 * periods.mean()
    require(abs(measured / expected - 1) < 0.002 and
            np.max(abs(periods - expected / 1000)) < 3, f"bad periods at {request} Hz")
    print(f"requested {request} reported {cap.sample_rate_hz:.2f} measured {measured:.2f} S/s")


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
                for request, divider in [(400_000, 60), (444_444, 54), (420_000, 57), (400_000, 60)]:
                    check_square(bp, request, divider)
            wire = SequenceWire(bp)
            wire.compile("def f(bp):\n    sleep(1 * ms)\n")
            capture = {"adc": {"source": "cal1", "rate_hz": 444444}, "post_us": 2000}
            result = wire.run({}, async_=False, timeout_s=10, options={"capture": capture})
            c = result.get("capture") or {}
            require(result.get("status") == "done" and c.get("adc_samples", 0) > 0 and not c.get("error")
                    and abs(c.get("adc_rate_hz", 0) - 24_000_000 / 54) < 1, str(result)[:500])
    print("PASS fast ADC")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("connection")
    pod = BenchPod(parser.parse_args().connection)
    try:
        run(pod)
    finally:
        pod.close()
