# Hardware benches for timed sequences

Scripts that run timed sequences, fault sets, stimulus, tasks, timelines and the safety core on a real BenchPod and
check what the pod's pins, capture and clock actually did. The host tests in `stm32h563/test/` cover the compiler and
the run engine without hardware; these cover the part only a pod can show: edge timing, lateness, what the pins do
at the moment a monitor trips, and the link.

**They drive real hardware.** Run one at a time, with nothing else using the pod (no other session, no web app, no
CI job). Each script releases the pins it used and stops the DAC at the end, but a script that is interrupted can
leave a DAC output, a pull-up or a sensor emulation running: `dac_stop` and a power cycle of the pod clear it.

## What you need

- A BenchPod on the firmware under test (the script header names the minimum `features_rev` or gateware where it
  matters) and the `embeddedci` Python SDK, version 4.1 or later: `pip install embeddedci`.
- The connection: the first argument of every script, else `$BENCHPOD_CONNECTION`, else `usb`. Accepted values are
  `usb`, `usb:<pod-name>`, `<pod-host>[:port]` and `embeddedci:<pod-name>` (cloud).
- Most benches need no DUT: they drive and read the pod's own pins (LA13 and LA6, often a loopback between them),
  use the internal cal1 loopback for the DAC and ADC, and leave the DUT power off. Which pins a script uses is in its
  header. Keep nothing wired to LA13, LA6, LA7 and LA8 that does not tolerate being driven.
- Items that power a DUT (marked in the header, skipped by `--no-dut`) use the process node of the examples
  repository: `examples/process-node-stm32` with its wiring profile
  `wiring/process-node-stm32.json`. Pass the profile with `--wiring=FILE` or `$BENCHPOD_WIRING`.

## The scripts

| Script | What it checks |
| --- | --- |
| `timeline_bench.py` | Timeline mode: clock sync, pushed items, lateness, host stalls, link loss, heap. `--selftest` runs offline against the SDK's fake pod |
| `tl_diag.py` | Not a pass/fail bench: where a dense timeline's time goes, push by push |
| `safety_bench.py` | Monitors and their reaction time, safe_state, link loss, max_duration, max_misses, async runs, long runs |
| `tasks_bench.py` | `with task(...)`: bodies running next to the sequence, task limits |
| `flow_bench.py` | `if`, `for`, `while` with deadlines, UART and ADC waits |
| `wait_bench.py` | `wait_for` and `start_on` on edges, timeouts, refusals |
| `fset_bench.py` | Fault sets: `fault_on`/`fault_off`, `when=`/`until=`/`duration=` on sampled conditions, refusals |
| `edge_bench.py` | Edge-switched fault sets (`rising`/`falling`/`edge`), forced deferral, the edge latch, refusals, two-output timed restores (item 6) |
| `hard_soak.py` | Analog pod, LA6 isolated, both DUT supplies off. 40 cycles by default, each with 96 timed steps across all three images and deep replay during capture. Requires NumPy. |
| `stim_bench.py` | `stimulus(...)` on an emulated sensor |
| `dacstim_bench.py` | `stimulus(...)` on a DAC output |
| `capstep_bench.py` | `bp.capture(...)` as a step of a sequence |
| `capcol_bench.py` | A gpio step planned next to a trigger capture step: lateness sweep |
| `calls_print_bench.py` | Inline helper calls and `print`/`log`: lines, files, timing, refusals; `--dry` runs without a pod |

## Running

```bash
pip install embeddedci
cd stm32h563/test/hw/sequences

python3 safety_bench.py usb --no-dut                  # one script, no DUT
python3 safety_bench.py <pod-host> --only=1,2,5       # some items
python3 edge_bench.py embeddedci:<pod-name>           # over the cloud
BENCHPOD_CONNECTION=usb:<pod-name> python3 fset_bench.py
python3 flow_bench.py usb --wiring=/path/to/process-node-stm32.json
python3 timeline_bench.py --selftest                  # offline, no pod
```

Common options (see each header for the full list): `--only=1,2,...` or `--only 1 2` runs some items,
`--no-dut` skips the items that power a DUT, `--rail=5v` picks the DUT's supply rail, `--runs=N` sets the repeat
count of the statistical items, `--wiring=FILE` is the DUT's wiring profile.

Output is one line per check, `ok` or `FAIL`, then a summary. The exit code is 0 when every check passed, 1 when
one failed (`tl_diag.py` only prints). Numbers on `info` lines (latencies, offsets, percentiles) are for the log:
compare them between firmware builds.

`stim_bench.py`, `dacstim_bench.py`, `edge_bench.py`, `fset_bench.py` and `capstep_bench.py` also take
`--dump=DIR` (write the programs they send, an offline compile check) and `--replay=DIR` (check results saved
earlier instead of using a pod; the checks that need pins, capture data or real timing are skipped).

## Notes on specific checks

- `edge_bench.py` item 2 forces a deferral of the edge switch (a frame on LA7 is using the link at the edge). The
  switch is late by the deferral but keeps the edge's own timestamp, and `duration=` counts from the edge, so a
  deferred run's low time is shorter than the duration by exactly that deferral. The script asserts that.
- `fset_bench.py` item 10: edge conditions run; `can_frame()` and `repeat=True` on a fault set are still refused
  (BP0099).
- Timing limits in the scripts are what the hardware meets with margin, not the specified limits: a failure on a
  busy host or an overloaded link (a USB hub, Wi-Fi, a cloud round trip) is worth rerunning on a direct connection
  before treating it as a firmware problem.
