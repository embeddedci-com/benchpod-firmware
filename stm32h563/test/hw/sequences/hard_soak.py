"""Exclusive analog BenchPod bench. Disconnect LA6 from the DUT, disable both
DUT supplies and stop other activity first. Uses internal cal1 and returns to loop.
"""
import argparse
import math
import time
from contextlib import ExitStack

from embeddedci.benchpod import BenchPod, FpgaImage
from embeddedci.benchpod.sequences.wire import SequenceWire


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def run(bp, cycles):
    # Two complete apply-count wraps per program, with enough time for status.
    program = "def f(bp):\n" + (
        "    bp.gpio(6).high()\n    sleep(200 * us)\n"
        "    bp.gpio(6).low()\n    sleep(200 * us)\n"
    ) * 16
    wire = SequenceWire(bp)
    rails = bp.target_status().supplies
    require(all(not rails[k].enabled for k in ("5v", "external")), "DUT supplies must be off")
    with ExitStack() as cleanup:
        cleanup.callback(bp.fpga_image, FpgaImage.LOOP)
        cleanup.callback(bp.analog_path, "off")
        cleanup.callback(bp.dac_stop)
        cleanup.callback(bp.release_gpio, 6)
        bp.fpga_image(FpgaImage.LOOP)
        for index in range(cycles):
            for image in (FpgaImage.DEEP_REPLAY, FpgaImage.EMULATION, FpgaImage.LOOP):
                info = bp.fpga_image(image)
                require(info.image == image and info.version >= 72, f"unexpected image {info}")
                wire.compile(program)
                result = wire.run({}, async_=False, timeout_s=10)
                timing = result.get("timing", {})
                clock = timing.get("fpga") or {}
                require(result.get("status") == "done" and result.get("faults") == []
                        and timing.get("hard_steps") == 32 and clock.get("clk_hz") == 24000000
                        and not clock.get("broken") and not result.get("timing_faults_cut"),
                        f"cycle {index + 1} {image.name}: {timing}, {result.get('faults')}")
                bp.release_gpio(6)
                if image == FpgaImage.DEEP_REPLAY:
                    # Same square wave and limits as the SDK deep replay E2E.
                    bp.analog_path("cal1")
                    wave = ([0.8] * 100 + [2.2] * 100) * 41
                    with bp.replay(wave, dac_path="5v", sample_rate_hz=20000, route=False) as handle:
                        require(handle.deep, "expected PSRAM replay")
                        time.sleep(0.5)
                        adc = bp.capture_adc(8192, sample_rate_hz=20000)
                    bp.analog_path("off")
                    frequency = adc.dominant_frequency()
                    spread = max(adc.counts) - min(adc.counts)
                    require(math.isfinite(frequency) and abs(frequency - 100) < 5 and spread > 800,
                            f"cycle {index + 1}: {frequency} Hz, {spread} counts")
            print(f"cycle {index + 1} passed, {(index + 1) * 96} hard steps", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("connection")
    parser.add_argument("--cycles", type=int, default=40)
    args = parser.parse_args()
    if args.cycles < 1:
        parser.error("--cycles must be positive")
    pod = BenchPod(args.connection)
    try:
        run(pod, args.cycles)
    finally:
        pod.close()
