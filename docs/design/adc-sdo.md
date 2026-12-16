# ADC SDO bias qualification

The [R194 schematic](https://github.com/embeddedci-com/benchpod/commit/2d6f73b) needs a different static configuration on U1.18. One pull-up setting cannot keep the idle high on an older module and remove the powered source on an unpowered new one. Pin 18 lacks runtime pull-up control. Driving the ADC output low risks contention. A power-off isolator could support one image but introduces another part and propagation delay in the sampling path.

## Pilot builds only

Use one STM32 build for mixed fleets during qualification. Production remains on internal bias. The build rejects combining the trial with BENCHPOD_RELEASE. No new blob names, provisioning clients, signature scheme, gateware version or published images.

1. Run `make -C ice40 check-release` and `make -C ice40 test` on the pinned toolchain.
2. Run `python3 tools/ice40_sdo.py --simulate`. It elaborates a temporary copy with only the static SB_IO pull-up parameter changed and builds all three images with strict timing. It checks every unpacked configuration bit against the promoted images, then checks the packed XOR delta and both SHA-256 values. The two changed configuration bits are at tile (22,0), rows 6 and 12, columns 2 and 15 respectively. The other two changed bytes are the CRC. DDR mode, sampling phase and routing stay identical.
3. Run `make -C stm32h563/test`, then `make -C ice40 release-images` and `make -C stm32h563 ADC_SDO_TRIAL=1`. Use the normal firmware and blob installation path. Keep the pilot off release channels.
4. For a later gateware promotion, review both placements and the delta before using `--generate` to refresh the trial hashes. A changed packet format or pad configuration requires explicit review of the C transform too. Never promote pilot images as the legacy set.

## Manufacturing and boot

Reserve U61 layout 1, analog type 1, revision **4.1** only for the inspected 10 kΩ R194 assembly. Check continuity to U36.7 and switched DVIO, preserve calibration and serial, read back the header and CRC, then cold boot. Do not relabel 4.0, even on a digital v4 board. An integrated board, no module, failed read, unknown layout or any other revision uses the original images. Power down to exchange modules. The choice is latched at initialization and survives rail cycling and EEPROM edits until reset.

The FPGA can boot the previous module's loop image before STM32 detection. The worker compares slot, length and SHA-256, including when both variants report v76. It corrects offset zero on a mismatch and uses the selected image for runtime loads, comparisons, recovery and reflash. It refuses a requested 4.1 shutdown if the boot identity is unconfirmed. Configuration/reset weak pulls and the time before reconciliation remain possible injection windows. The six-output lines-low bit cannot measure SDO or rail voltage.

The signed firmware pins exact input and output hashes. Only manifest-matching canonical blobs can supply the derived images. Direct SPI slave loading wires W25Q output to FPGA input, so the STM32 cannot patch an in-flight transfer. Build each copy on demand using the existing read-back hash and commit-last store. Each occupies 128 KiB including a 4 KiB header at 0x080000, 0x0A0000 or 0x0C0000 inside the former boot reservation. Boot writes are bounded below the caches. The identity sector remains at 0x0FF000. Matching caches survive reset without writes. A cut or bad cache triggers regeneration. An invalid source with no usable cache requires reinstalling the matching blobs.

Downgrading to firmware with the existing identity policy restores legacy loop from gw0 when the canonical set is available. Older recovery tools may overwrite the disposable caches. Until a qualified firmware and its matching blobs return, assume backfeed on 4.1 and leave the module powered. Do not ship until cross-revision swaps, interrupted installs, downgrade, startup, calibration, maximum-rate capture and measured off-state voltage pass on physical hardware.
