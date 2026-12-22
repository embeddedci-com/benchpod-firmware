# Notes for agents working on this firmware

## The hardware is NOT broken — assume firmware/gateware first

The BenchPod boards have been bring-up-tested and reworked many times and are
**known-good**. When a capture / PSRAM / serial-bus symptom appears (e.g. "the ADC
reads garbage / 0x5555", "capture returns stale data"), **do not blame the hardware
or reach for a reflow first.** Rule out firmware and gateware with a *test*, not a
guess. We once spent a very long time chasing a "dead ADC / cracked joint" that was
actually a single iCE40 timing bug.

## iCE40 timing is the usual suspect

Two classes of iCE40 timing bug have bitten this project; check for both on any
gateware change:

- **Clock-domain crossings.** Multi-bit buses crossing 24↔48 MHz mis-latch on some
  placements and pass on others. The capture datapath is now collapsed onto a
  single 24 MHz clock specifically to eliminate this — keep it that way.
  For control that must cross (a start pulse plus its arguments), use
  `ice40/src/cdc_pulse_payload.v` — don't hand-roll a sync chain. The rule it
  enforces: **the pulse that latches a crossed value must not be the pulse that
  consumes it.** Nonblocking assignment hands a consumer on that same edge the
  *previous* value. That was the v33 DAC bug: START_DAC's period was copied into
  clk48 on the engine's own start pulse, so every start ran its first waveform
  pass at the previous waveform's length.
- **Serial-output setup.** Anything you clock out (SCLK + data) must present the
  data a half-clock *ahead* of the sampling edge. An SB_IO-registered data output
  that changes on the *same* edge as its clock has **zero setup** and is
  placement-fragile — it "works" on one build and silently fails on the next. This
  was the PSRAM-write root cause (`ice40/src/psram_dual_writer.v`). The same goes for
  frame signals: the DAC8551 engine used to raise SYNC on the same edge as the 24th
  SCLK fall (datasheet t7 ≥ 0 ns, so skew decided it). Check a new serial peripheral
  against its datasheet timing table, and assert it on the pins in sim like
  `tb_dac8551` does (t5–t9).

Two more that RTL simulation cannot catch:

- **Explicit DSP primitives.** yosys 0.65's `ice40_dsp` pass (run by `synth_ice40 -dsp`)
  treats every `SB_MAC16` as a multiplier and rewrote the `dsp_counter` cells (clock tied to
  0, load inputs zeroed) while every bench passed. The Makefile hides explicit `SB_MAC16`
  cells from that step (`synth/sb_mac16_keep.v`) and `synth/check_dsp.py` checks the netlist.
  Instantiate new DSP cells through `dsp_counter`, or extend that check.
- **Half-cycle pad paths.** The SCLK pad is DDR: it captures `D_OUT_1` on the clk48 falling
  edge, so logic in front of it has half a period. That capped the deep image near 51 MHz
  until v41 (`src/psram_pads.v` retimes every PSRAM output by one clk48 and feeds the pad
  from flops; the reader samples one clk48 later, `PAD_PIPE=1`). Keep logic out of any
  `D_OUT_1` path, and run reader changes through `tb_dac_psram_skew`, which now drives the
  real pads.

Note the PnR seed in `ice40/Makefile` is a *placement* pin, not a timing crutch.
The capture datapath's single 24 MHz `clk` closes with margin (~26-28 MHz at the v59 pins vs a
24 MHz target; `MIN_CLK_MHZ` gates it at 25.5), so **a `clk` timing failure is a real bug, not a reason to try another
seed**. Two things are genuinely seed-sensitive and are handled by the Makefile, not
by you re-rolling seeds by hand:

- **Placement.** At ~87% LC roughly half of all seeds failed to place at all, and the images
  will get there again if features are added without reclaiming LC. Read the current
  utilization from the nextpnr log of `make -C ice40 images`.
  Each PnR therefore tries the pinned seed first and falls back down
  `SEED_FALLBACK` until one both places and closes timing, printing a loud warning
  when a fallback is used (that bitstream is *not* the placement verified on hardware).
  Fallbacks firing routinely means the image is out of room — do an LC-reduction pass,
  don't just extend the seed list.
- **`clk48`.** The DAC8551 sequencer and the PSRAM serializer run on the 48 MHz domain,
  whose margin is thin and placement-dependent; a seed change there has historically
  regressed deep DAC PSRAM replay on hardware even with green static timing.
  Re-verify on hardware after any seed change.

A pinned seed is also **not portable across toolchain builds**: the CI Linux
OSS-CAD-Suite and a local macOS Homebrew yosys 0.71 emit slightly different netlists
from identical sources, which is enough at this fill to flip a seed between "places"
and "unable to find legal placement". That divergence is why the fallback list exists.

Gates, so you don't have to read PnR logs to notice:

- `MIN_CLK48_MHZ` (default 50) warns when the routed clk48 Fmax is below it.
  nextpnr itself only fails below 48.00 MHz.
- `MAX_X48_NS` (default 15) warns when the clk -> clk48 paths take longer than that.
  clocks.py declares the two clocks unrelated, so nextpnr does not time these paths (the PSRAM
  writer's and reader's gearboxes into the clk48 serializers), yet `clk` is clk48 / 2 and they
  must fit in one clk48 period minus clk's lag through its divider and global buffer. nextpnr
  still reports their max delay; hardware-verified placements sit at 10-14.5 ns.
- `MIN_CLK_MHZ` (default 25.5) is the same margin gate for the 24 MHz `clk` domain, where nextpnr
  only fails below 24.00 MHz. The emulation image is bound by `clk`, not clk48.
- `MAX_X24_NS` (default 15) is the other crossing direction, clk48 -> clk (also untimed): the
  48 MS/s LA sample pairs must stay flop-to-flop.
- `PNR_STRICT=1` turns those warnings and a fallback seed into build failures.
  CI always runs with it (test.yml, since v47; before that the `ICE40_PNR_STRICT` repo variable).
  A nextpnr log without the clk48 Fmax or the clk -> clk48 max-delay line fails the build in
  either mode.
- After any gateware change, sweep seeds for all three images in BOTH toolchains and pin a seed good
  in both: `make -C ice40 seed-sweep IMAGE=loop|deep|emu SWEEP="1 64"` locally, and
  `gh workflow run ice40-seed-sweep.yml --ref <branch> -f first=1 -f last=64` for CI's OSS CAD
  Suite (local nextpnr on CI's netlist does NOT reproduce CI's results; both tools differ).
- A seed sweep that suddenly gets much worse after a small change is a structural warning, not
  bad luck. Find the binding path (`Critical path report` in the nextpnr log) before re-pinning:
  v42's loop image fell to 2/48 seeds because a reset sat in the clock-enable cone of ~35 DAC
  datapath flops, and fixing that in the RTL took it to 61/64.
- Pods run three images (loop, deep, emu) from `make images`, which the release builds. `make`
  alone builds one image, and it now shares the loop seed.

## Releases embed hardware-tested gateware, not a CI build

The CI toolchain places the design differently from a local build, so the same sources give
a different bitstream with different clk48 margin (v40: loop 56.95 MHz locally, 48.84 MHz in
CI). The firmware release job therefore never builds gateware: it embeds the images committed
in `ice40/release/` (`make -C ice40 release-images`), and fails if they no longer match the
gateware sources. After a gateware change:

1. `make -C ice40 images`, build the firmware, flash it, run the hardware suite on it.
2. `make -C ice40 promote HW_VERIFIED="<which test passed, on which pod>"`: copies that exact
   build to `ice40/release/` and writes the MANIFEST (source hash, sha256s, seeds, clk48,
   toolchain, the hardware record).
3. Commit `ice40/release/` with the sources. `make -C ice40 check-release` (a CI warning until
   then) passes again.

## Test the second run, not just the first

Both v32's divider off-by-one and v33's DAC restart bug passed benches that start once from
reset and check data. When you add or change anything that is armed with parameters (a
capture, a DAC mode, the loop), make the bench **re-arm it with different parameters** and
check the second run uses them (`tb_top_capture` DAC restart / capture re-arm / MEASURE / loop,
`tb_dac_psram_replay` re-arm). Check timing, not only values: tb_top_capture's sample-period
monitor and tb_dac8551's clk-per-sample check. On hardware, the host-clock tests
(`test_*_sample_rate_matches_the_host_clock` in embeddedci-python) are the independent reference.

This pays off. The first run of the deep-replay re-arm pass found the same bug in
`dac_psram_reader`: it reloaded its address only while `run` was low, and `run` rises on the
edge that writes the new base. So every re-arm's first burst read the previous replay's region.

Benches report through `sim/run_vvp.sh`. A bench must print a line *starting with* `PASS` (or
`ALL TESTS PASSED`) and no line starting with `FAIL`, or its make target fails. `vvp` itself
exits 0 whatever a bench prints, so before v34 `make test` in CI only caught compile errors.
Report expected-failure rows indented, as `tb_adc_timing` does.

## Built-in diagnostics — use these before touching a scope

- `psram-selftest` (console): 3 layers — STM32↔PSRAM, iCE40→PSRAM write, and
  per-line iCE40→PSRAM `/CS`/`SCLK`/`IO0-3` reach. Runs at boot; result is on the
  `status` line and in JSON `status.psram`.
- `psram_ping` (JSON) / `cap-selftest` (console): iCE40 writes a known ramp through
  the real writer→PSRAM path; the STM32 verifies it. `hwe2e TestHW_V2_PsramPing`.
- No-write sentinel detector: every `adc_capture_psram` stamps `DEAD BEEF CAFE F00D`
  and flags "iCE40 did NOT write … NOT the analog ADC" if it survives.
- `adc-spi` (console): read the ADC directly over SPI, bypassing PSRAM — proves the
  analog ADC independently of the capture path.
- `ice40/sim/tb_psram_dual_writer.v` (`make dualwrtest` in `ice40/`): now asserts write-data setup
  before the SCLK edge, so the zero-setup class fails in sim.

## Flashing

Software DFU: `dfu` console cmd → `make flash-dfu` (~20 s, a ~0.5 MB image). The
gateware images live in W25Q blob slots, not in the image, and the ESP32-C3 image is written
straight into the C3 (the pod keeps no copy: c3_update.c, c3_image.h): after a gateware or C3
rebuild, `benchpod install-blobs --dir stm32h563/build/blobs` sends the changed ones (a gateware
blob that matches the firmware updates the running iCE40 at once; an esp blob takes about 2 minutes
in the C3).
`flash-ice40` reprograms the iCE40 config flash from slot gw0. A DFU reflash does NOT reconfigure the iCE40; if a bad firmware
left it unconfigured, run `flash-ice40` or power-cycle.

## Optimization and how firmware is installed

`stm32h563/Makefile` builds with `OPT := -O2 -g3`, releases included.

The first-stage loader (`stm32h563/loader/`, 24 KB in flash sectors 0..2) starts the app at
0x08006000 (872 KB max, `src/fw_image.h`). An update is verified, written to one of two signed
firmware slots in the W25Q, and installed by the loader on the next reset; a new image that fails
its boot checks rolls back to the previous slot (`src/ota_commit.c`, `docs/design/ota-fallback.md`).
The app never rewrites its own flash. The release file puts the loader in front of the app.

## Generated files and where things live

- `errors/catalog.toml` is the source of the error codes. `python3 tools/gen_errors.py` writes
  `stm32h563/src/bp_errors.h`, `errors/errors.json` and `errors/ERRORS.md`; never edit those. CI
  runs it with `--check`.
- `features/features.toml` says which firmware and gateware have which feature (rules in its
  header). `python3 tools/gen_features.py` writes `features/features.json`; CI runs `--check`.
- The firmware version is `FIRMWARE_VERSION` in `stm32h563/src/version.h`. The release pull
  request bumps it and runs `gen_features.py --release` and `gen_errors.py --release`.
