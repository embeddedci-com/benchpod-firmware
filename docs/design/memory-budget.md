# Memory budget (STM32H563)

Where the RAM and flash go, what each pool really uses, and where to find room when a feature
needs more. Update the tables when a change moves a number.

- **Link-time sizes** (flash, static RAM, the FreeRTOS heap size) are from the build of firmware
  3.10.13 (main `a594c0e`, 2026-11-19), except where a section says otherwise; the flash and
  main-stack figures in "Headroom, 2026-11-30" are from main `41370ca8` plus the headroom changes.
- **Run-time peaks** (heap and pool high-water marks, task stack low-water marks) are from
  2026-11-20 on benchpod-c2f662 (v3 board with an analog module), firmware 4.0.0 and then 4.0.0
  with this page's heap split: the SDK LAN e2e suite over TLS with two more LAN TLS sessions held
  open, then the SDK cloud tier (tunnel captures, UART, waveform replay) with three LAN TLS
  sessions open. Not covered yet: Wi-Fi traffic through the ESP32-C3.

## Read the numbers on a pod

- JSON `diag` (firmware 3.10.9+; `status` up to 3.10.8): `heap_free`, `heap_min` (lowest since boot), `stack_min`, `stacks` (free bytes per
  task, lowest since boot), `lwip_mem_max` / `lwip_mem_size` / `lwip_mem_err`, `pbuf_pool_max` / `pbuf_pool_size` /
  `pbuf_pool_err` (the `_err` counters, firmware 4.0.10+, count allocations that found the pool empty).
- Console `status`: the same as `stack`, `lwip` and `heap` lines.
- Build: `arm-none-eabi-size -A build/bench_pod_stm32.elf`, and the largest symbols with
  `arm-none-eabi-nm -S --size-sort -t d build/bench_pod_stm32.elf | tail -30`.

The `_min` / `_max` values are since boot. Read them after the workload you care about.

## Flash (2 MB part; a 1 MB part has the same code budget)

| Region | Size | Use |
|---|---|---|
| Code (`.text` + `.rodata` + vectors) | 832,988 B of 896 KB (90.8%, 84,516 B left) in a release build (2026-11-25, with the small wins, the images over the adc_pool, the sensor compiler and the ESP/`usb_check` code in the images); 846,220 B (92.2%, 71,284 B left) in a dev build | Firmware only. `0x08000000`-`0x080DFFFF`, cached by the ICACHE. |
| Persistence records | top 128 KB of the chip | Config, cloud config, identity, ADC calibration, DAC limits, pod policy, LAN TLS certificate, OTA self-test scratch. Not cached (MPU); `flash_compat` refuses writes anywhere else. |

**Headroom, 2026-11-30 (main `41370ca8`, the headroom quick wins).** The CI floor is 24 KB:
`FLASH_FLOOR_KB=24` in `.github/workflows/stm32-build.yml` fails a release build with less than
that left of the 872 KB app region (`tools/flash_left.sh`). Flash left, "flash left" as the build
prints it:

| Step | Release | Dev |
|---|---|---|
| main `41370ca8` | 29,084 B | 10,748 B |
| `send_ok_large` for the ESP status and `fpga_image` replies, compile-time `send_ok_str` guard | 29,092 B | 10,756 B |
| mbedTLS at `-Os` except AES, GCM, SHA-256 and `constant_time` (+16.8 KB), monocypher (+2.8 KB), more cold files (+4.7 KB) | 53,348 B | 35,348 B |
| MD5 in the usb XIP image (`xip_mod_esp_rom.c`), `MBEDTLS_MD5_C` off | 55,820 B | 37,820 B |
| `pka-selftest` off by default in dev builds (`PKA_SELFTEST=1` turns it on) | 55,820 B | 42,788 B |
| scratch buffers shared, main stack 8 KB, FreeRTOS heap +7 KB, `MSPLIM` (about 8 B of code) | 55,828 B | 42,796 B |

**lwIP's assertion texts (2026-12-30, `stm32h563/port/lwip/arch/cc.h`):** 214 strings (6.9 KB) and a three-argument
`printf` at 282 sites became one call with the file and the line (`bp_lwip_assert`). Every assertion
is still checked, prints on the console and carries on as before: look the line up in the file for
its text. Release build, GCC 15.2: 23,988 to 34,420 B left (+10,432 B).

The `-Os` set is `COLD_OS_OBJS` and `COLD_OS_OBJS2` plus the mbedTLS and monocypher lines in the
Makefile. What stays `-O2` on purpose: AES, GCM and SHA-256 (record throughput), the sensor engine
(`sensor_def_vm.c` 10.3 KB, `sensor_mgr.c` 3.4 KB at stake: it answers a bus in real time), the
capture, DAP and UART proxy handlers, `signal_engine.c`, and lwIP's tcp, ip and pbuf. The TLS
handshake may take longer with bignum, ecp, PSA and the SSL state machine at `-Os` (the PKA
does the P-256/P-384 curve work on a `PKA=1` build, the rest is software): bench a TLS 1.3 handshake on
the LAN and the cloud link before trusting a release (figure to be added here). The `TLS12=1` dev build, which overflowed the region by 4.9 KB before,
fits again. The usb XIP image is 32,496 B of 64 KB (31,488 B before MD5 moved in; 32,536 B before
the `-Os` mbedTLS writers).

**The loader (2026-11-28, docs/design/ota-fallback.md):** the code region is now 872 KB,
`0x08006000`-`0x080DFFFF`: the first 24 KB hold the first-stage loader (17.6 KB used, its own link,
`loader/`). On main `f19c78c7` against the loader change: release build 58,412 to 31,460 B left,
dev build 45,180 to 18,236 B left; static RAM 585,000 to 575,560 B (release) as the RAM-resident
OTA writer and its 8 KB sector buffer went. The figures below are from before.

**PKA for TLS (2026-11-29, `PKA=1`, the default):** the release build takes 2,312 B more flash (28,412
to 26,100 B left against the 24 KB floor; the HAL PKA driver, `pka_ecc.c`, and the mbedTLS software
ECDSA verify it replaces) and 40 B more static RAM (the PKA handle and lock). `PKA_SELFTEST=1` (the
`pka-selftest` command) adds 5 KB (about 3 KB linked) to either build; since 2026-11-30 it is off
by default in development builds too. `PKA=0` builds the same image as before.

**C library diet (2027-01-02).** One call can link several KB of newlib. Release build, GCC 15.2: 24,640 to
35,324 B left (+10,684 B), dev build 21,404 B left; 240 B more static RAM (the `printf` buffer).

| Was | Now |
|---|---|
| `sinf` in three waveform fills | `sd_sin`, the sensor engine's own sine |
| `sscanf` in three places | `bp_scan.c` |
| `printf` through newlib's FILE layer (fault hooks, boot self-tests) | wrapped at link time, straight to the console (`console_io.c`) |
| `rand` (lwIP) and `strtok` (console): both bring in newlib's `assert`, `malloc` and FILE layer | the hardware RNG (`bp_lwip_rand`) and `strtok_r` |
| 24 boot, per-command and slow-event files at `-O2` | `-Os` (`COLD_OS_OBJS8`) |

`make` refuses these calls in `src/` and `port/` (`check-libc`). `-Oz` gives the same image as `-Os` on this core.

**The `log` command (2027-01-01, `log_ring.c`, `log_keep.c`, `handle_log`):** on main `7f682849`, 584 B
of flash in a release build (31,328 to 30,744 B left) with the log files and `bp_log.c` at `-Os`, and
4,104 B of static RAM: the two log rings went from 1 to 3 KB. That RAM comes from what newlib's heap may
grow into (the link-time figure below), not from the FreeRTOS heap. A reply takes 2.5 KB of the FreeRTOS
heap for the length of the command. Not in the PSRAM (captures own it) or an XIP image (a session refuses
captures, and the log must be readable during one).

**The 3.3 V sag record (2026-12-01, `vdd_sag.c`, `die_health.c`):** on main `f4fccc82`, 1,912 B of
flash in a release build (46,300 to 44,388 B left against the 24 KB floor; 1,920 B in a dev build,
33,268 to 31,348 B) and 80 B of static RAM: 48 B of `.bss` and 32 B of `.noinit` (2,336 to 2,368 B).
No heap and no new task. `diag`'s reply buffer, on the hw worker's stack, grew from 1,152 to 1,536 B:
its worst case with a full crash log is 1,343 B in the host test.

Measured 2026-11-19 on main `a594c0e` (firmware 3.10.13): the release build is
`make -C ice40 release-images && make -C stm32h563 RELEASE=1`, the dev build `make -C stm32h563`.
Measured 2026-11-25 on main `4b3d6cd` (firmware 4.0.6), "flash left" as the build prints it:
895,820 of 917,504 B used (21,684 left, below the 24 KB floor) before, 865,572 B used (51,932 left)
after three no-behavior-change steps:

| Step | Flash left | Change |
|---|---|---|
| main `4b3d6cd` | 21,684 B | |
| `wave16.c` uses `sd_sin` (the sensor engine's own sine) instead of libm `sin`: no double-precision libm in the image; 0 of 6e8 samples differ in the 16-bit codes | 26,644 B | +4,960 |
| `-Wl,--wrap=HAL_RCCEx_GetPeriphCLKFreq` (`src/uart_clk.c`): the two HAL-initialized UARTs (USART2 console, USART1 C3 flasher) are on their PCLK kernel clock; drops the HAL clock-tree walker and `HAL_RCCEx_GetPLLxClockFreq` | 33,740 B | +7,096 |
| Cold files at `-Os` (`COLD_OS_OBJS` in the Makefile: console, calibration/limits, OTA, Wi-Fi bridge, usb_check, LAN TLS setup, sensor compile/expr/json, lwIP dhcp and mDNS); `scpi_server.c`, `cloud_client.c` and everything on a data path stay `-O2` | 51,932 B | +18,192 |

The 3.10.10 release build was 839,216 B: 20 KB more in three patch releases.
The gateware images and the ESP32-C3 image are not in this region: they are blobs in the W25Q
slots, which the firmware build stages in `build/blobs/` and an installer writes to the pod
(`stm32h563/Makefile`).

The largest flash users in the release build:

| What | Size |
|---|---|
| Merged string literals (`.rodata.str1.1`) | about 133.8 KB |
| `signal_engine` | 28 KB |
| `sensor_def_vm` | 20 KB |
| `sensor_def_compile` | 19.6 KB (in the `xip_prog` image since 2026-11-25, with `sensor_def_expr`) |
| `sensor_mgr` | 18.4 KB |
| `monocypher` | 17 KB |

The 896 KB code limit is fixed by the linker script and by the start of the non-cacheable region
(`main.c icache_init`, a linker `ASSERT` keeps the two together). Large data (DAC waveforms,
captures, the EMI run log, staged OTA images, gateware blobs) lives in the 8 MB PSRAM or the W25Q.

## Code that runs from the W25Q (XIP): two images, one RAM region (the adc_pool)

Rarely used code is linked into images that live in W25Q blob slots instead of internal flash
(`src/xip_image.h`, `src/xip_session.h`). There are two, each with its own table, expected hash
(patched into internal flash by `tools/xip_finish.py`) and blob slot:

| Image | Section | Slot (W25Q) | Code | Size (release = dev build) | Of the 64 KB region |
|---|---|---|---|---|---|
| usb | `.xip` | `xip` (0x200000) | the USB flash protocols, the ESP32 ROM-loader protocol (`xip_mod_esp_rom.c`), the `usb_check` steps (`xip_mod_usb_check.c`) (`xip_mod_*.c`) and the LAN TLS certificate writer with the mbedTLS writers only it uses (`lan_cert_writer.c`, post-quantum.md) | 32,536 B (24,056 B before the certificate writer) | 49.6% |
| prog | `.xip_prog` | `xip_prog` (0x240000) | the six `prog_flash` pin programmers (`prog_updi.c`, `prog_pic.c`, `prog_c2.c`, `prog_tpi.c`, `prog_pdi.c`, `prog_sbw.c`), the sensor definition compiler (`sensor_def_compile.c`, `sensor_def_expr.c`) and the dispatch (`xip_prog_mod.c`) | 46,320 B (16,340 B before the compiler) | 70.7% |

- **XIP_RAM=1 (the release default, every board shipped so far):** both images are linked over
  `adc_pool` (the 64 KB shared sample buffer, below), an overlay of all three. From 2026-11-25 the
  pool has a fixed region of its own at the end of RAM (linker region `POOL`, 64 KB at
  `0x20090000`, a NOLOAD `.adc_pool` section; RAM is 576 KB, `_estack` is the pool's start), and
  `XIP` and `XIP_PROG` are linked at that same address with the pool's length. Until then the
  images had a separate 20 KB region (`0x2009B000`) taken from the FreeRTOS heap: that is back in
  the heap, and an image may now be up to 64 KB (`XIP_RAM_KB` in the Makefile; the link asserts it
  equals the pool's size, that both images start at the pool and that each fits it). A session names
  its image and `xip_session_begin(img)` copies that image's slot over the pool after checking
  its length and SHA-256. Only one session runs at a time (a `usb_flash` or a `prog_flash` job
  holds its image until it ends), so the second image costs no RAM.
  The pool is idle then: `heavy_in_flight()` includes `xip_session_active()`, so every pool user
  that runs under the heavy gate is refused (BP0048); `adc_pool_overlay_begin()` makes begin refuse
  (`XIP_ERR_POOL_BUSY`) while a capture, a paced send or a `load_bin` upload is mid-way, and takes a
  new pool generation so a kept trace (a SCPI `READ?`, a JSON `capture`/`load`) is gone: its replay
  says "nothing to replay" or refuses. The pool does not feed the DAC or any DMA after the call
  that arms it (`fpga_load_wave` copies it into the FPGA BRAM with a blocking SPI write). Code that
  must survive a session may not keep data in the pool.
- **XIP_RAM=0 (memory-mapped, digital v4):** each image at its own W25Q address (usb
  `0x90201000`, prog `0x90241000`), no copy. The linker script keeps three regions for this: `XIP`,
  `XIP_PROG`, and the RAM build's sed swaps both for the pool's RAM region (and adds `POOL`).
- Moving the protocols out of internal flash saved about 10 KB of code in both builds, and no static RAM:

| Build | Internal flash before | after | Static RAM before | after |
|---|---|---|---|---|
| release (`make RELEASE=1`) | 896,884 B (97.75%) | 886,708 B (96.64%) | 630,152 B | 630,152 B |
| dev (`make`) | 910,412 B (99.23%) | 900,228 B (98.12%) | 634,472 B | 634,472 B |

  (Measured 2026-11-23 on the branch that adds the second image, on top of the `reset` pin
  change of PR 239. The expected-hash records of the two images are in internal flash and are
  also the blobs' manifest entries, so the image bookkeeping takes no RAM.) The EMC test build
  (`EMI_TEST=1`) overflows its RAM by 24 B before and after this change.
- Images over the adc_pool (2026-11-25, main `4b3d6cd` plus this change; the table is the 20 KB
  region against the pool overlay):

| Build | FreeRTOS heap before | after | Static RAM before (of) | after (of) | Internal flash left before | after |
|---|---|---|---|---|---|---|
| release (`make RELEASE=1`) | 233 KB | 253 KB | 629,672 B (620 KB) | 584,616 B (576 KB) | 21,684 B | 21,508 B |
| dev (`make`) | 233 KB | 253 KB | 634,024 B (620 KB) | 588,968 B (576 KB) | about 8,020 B | 7,844 B |

  Static RAM now excludes the pool (it is its own 64 KB region), so the free RAM at link time is the
  same as before (5,208 B release): the 20 KB moved from the region to the heap, the pool moved
  from `.bss` to `POOL`. Flash grew by 176 B (the pool takeover and one error code).
- The sensor definition compiler in the prog image (2026-11-25, `XIP_PROG_ABI` 2, table entry
  `XIP_PROG_FN_SD_COMPILE`): `sensor_def_compile.c` and `sensor_def_expr.c` (about 37.6 KB of code
  and strings) leave internal flash. They run only when a definition is uploaded
  (`sensor_define`, `sm_define_chunk` on the hw worker), inside one prog-image session
  (`sensor_port_compile` in `sensor_port.c`). They have no mutable statics (their working memory is
  the 20 KB work buffer the caller allocates), and call the JSON reader, the VM and the instance
  code, which stay internal, as ordinary calls. Stayed internal: `sensor_def_json.c` (the stimulus
  compiler and `sensor_fault` use it; `sdj_path_at` and `sd_err_format` moved there from the
  compiler's file), `sensor_def_vm.c`, `sensor_def_math.c`, `sensor_def_inst.c`, `sensor_def_regs.c`,
  `sensor_def_uart.c`, `sensor_def_analog.c`, `sensor_stim.c` (the stimulus compiler: a stimulus
  upload compiles in internal flash) and the sensor manager. The EMC test build (`EMI_TEST=1`) keeps
  the compiler internal (its linker script drops the `XIP_PROG_SENSOR_COMPILE` lines), because it
  defines its UART sensor without a session on boards that cannot map the W25Q.

| Build | Internal flash left before | after | `xip_prog` image |
|---|---|---|---|
| release (`make RELEASE=1`) | 21,508 B (895,996 B used, 97.66%) | 56,420 B (861,084 B used, 93.85%) | 16,340 B -> 53,064 B (81.0% of 64 KB) |
| dev (`make`) | about 7,844 B (the table above) | 42,756 B (874,748 B used, 95.34%) | 16,340 B -> 53,064 B |

  Static RAM and the FreeRTOS heap do not change. A session copies the image over the adc_pool and
  checks its SHA-256 first: for 53 KB that is about 8.5 ms of W25Q read (1-line read at the 50 MHz
  operation clock, 256-byte reads), about 2 ms of command overhead and about 7 ms of software
  SHA-256 (est., 30 to 40 cycles per byte at 250 MHz): roughly 20 ms per definition, estimated, not
  yet measured (`{"cmd":"xip","selftest":true,"image":"prog"}` reports `begin_us` on a pod). While
  the session runs the pod answers busy to captures (BP0048), and a `sensor_define` while a capture
  or upload runs answers busy; a pod without the matching `xip_prog` blob cannot compile a
  definition at all (BP0083: install the blobs). Every emulated sensor, the library's included, is a
  definition, so such a pod cannot start one.

- ESP ROM flashing and `usb_check` into the usb image (2026-11-25, on top of the images over the
  adc_pool; `XIP_ABI` 2 to 3; numbers below measured without the sensor compiler move): the usb image grew from 17,700 B to 24,056 B (36.7% of the pool).
  Moved: `esp_rom_job.c` (now `xip_mod_esp_rom.c`: the SLIP framing, the ROM command sequence and the MD5 check,
  3.5 KB) and the step of the `usb_check` job (`uc_job_step` and its helpers, now
  `xip_mod_usb_check.c`, 3.3 KB). Stayed internal: the hardware halves (`esp_rom_flash.c`: USART1
  ISR, straps; `esp_dut_flash.c`: the FPGA soft UART, pins; `usb_flash.c`'s esp glue), the name
  tables (`esp_rom_names.c`), and for `usb_check` the argument parser, statistics, verdicts, reply
  and names (`usb_check_core.c`: the command handler calls them outside a session). `usb_hid_core.c`
  and `usb_serial_con.c` stay too: they are the rings TinyUSB callbacks fill and the JSON of
  commands, not a job that runs to completion. Each ESP job (the C3 flash, the wiring sync, the NVS
  erase, `esp_flash`, `usb_flash` mode `esp`) and each `usb_check` run holds a usb-image session
  from before it touches a pin until it ends; the ESP jobs' buffers (`esp_rom_work_t`, 3.4 KB) are
  allocated on the heap per job, so static RAM went down by that much.

| Build | Internal flash left before | after | Static RAM before | after |
|---|---|---|---|---|
| release (`make RELEASE=1`) | 21,508 B | 26,172 B (+4,664 B) | 584,616 B | 581,288 B |
| dev (`make`) | 7,844 B | 12,404 B (+4,560 B) | | |

  Per step, release: refactor into context structs 21,276 B (-232 B, the names file and the run
  helper), ESP ROM loader into the image 23,484 B, `usb_check` 26,172 B.
- All four together (2026-11-25, main with the small wins, the images over the adc_pool, the
  sensor compiler in the prog image and the ESP/`usb_check` code in the usb image): internal flash
  left 84,516 B release (832,988 B used, 90.79%) and 71,284 B dev (846,220 B used, 92.23%), from
  21,684 B and about 8,020 B on main `4b3d6cd`. Static RAM 581,280 B release (98.55% of 576 KB).
  Images: usb 24,056 B (36.7% of the pool), prog 46,320 B (70.7%; the compiler's step above
  measured 53,064 B before the cold files were built with `-Os`). The section sizes above are each
  step's own measurement, on its own base.
- What stays in internal flash: the protocol metadata (`prog_flash.c`: name, uart, uses_nrst,
  mems), `prog_job.c`, `prog_wire.c` (its functions are the callbacks the job stores in
  `prog_wire_ops_t`, and internal code may not hold pointers to XIP functions) and the command.
- Rules for XIP code are in `xip_image.h` and checked after every link by
  `tools/check_xip_refs.py`: internal code reaches an image only through its table, an image
  hands out no pointer to its own functions, XIP objects have no `.data`/`.bss`.

## RAM: 640 KB, 99.1% assigned at link time (576 KB + the 64 KB adc_pool region in XIP_RAM builds)

Static RAM is 649,296 B (99.07%) in the release build and 653,424 B (99.70%) in the dev build
(main `a594c0e`). Almost all of it is pools sized at build time. What matters is how full each
pool gets. The "Peak used" column and the stack figures below are from the 2026-11-20 run (see the
top of this page).

| Pool | Size | Peak used | Notes |
|---|---|---|---|
| FreeRTOS heap (`ucHeap`, `configTOTAL_HEAP_SIZE`) | 282 KB before the build's deductions, 279 KB in a release, 273 KB in a dev build with USB host mode (2026-11-30: +7 KB from the shared scratch buffers; 4.0.10: +16 KB from the lwIP heap; 259 / 256 / 250 KB before; 243 KB up to 4.0.0) | 209 KB of 259 KB (49.9 KB free at worst; 33.5 KB of 243 KB on 4.0.0); 4.0.9 with three LAN sessions: `heap_min` about 36 KB | mbedTLS (cloud link, LAN TLS: 26,680 B per open LAN session on 4.0.9), task stacks, cloud buffers. 164.8 KB free when idle and connected (148.4 KB on 4.0.0). |
| lwIP heap (`ram_heap`, `MEM_SIZE`) | 32 KB (48 KB up to 4.0.9, 64 KB up to 4.0.0) | 19.4 KB | TCP send data (`PBUF_RAM`), altcp/TLS state, the TLS configuration objects. |
| Ethernet RX pool (`RX_POOL`) | 25 KB | | 16 x 1.5 KB zero-copy receive buffers (`ETH_RX_BUFFER_CNT`). |
| lwIP PBUF pool (`PBUF_POOL`) | 24.8 KB (`PBUF_POOL_SIZE` 16, back at lwIP's default: the TLS layer takes the decrypted plaintext of every connection, Ethernet included, from this pool, see `lwipopts.h`) | 2 of 16 | 16 x 1.5 KB. |
| `adc_pool` | 64 KB | full by design | The one sample/trace buffer shared by JSON, SCPI and the console. In XIP_RAM=1 builds also where the W25Q images run (above): its own `POOL` region at 0x20090000, 64 KB. |
| Other fixed buffers | about 100 KB | | Largest: per-connection TX rings (`conn_tx.c s_rings`, 16 KB), cloud receive buffer (`cloud_client.c s_rx`, 16 KB), JSON line assembly per connection (`command_handler_transport.c line_asm`, 12.6 KB), ESP32-C3 SPI TX (`esp_hosted_spi.c`, 9.4 KB), USB NCM endpoints (9.4 KB), USB CDC RX + TX (8.9 KB), signal engine sample buffers (16 KB), the shared scratch of the cloud client (3.6 KB) and the SPI handlers (4.4 KB). There is no OTA sector copy any more (the loader does the commit). |

**The main stack and newlib's heap (2026-11-30).** What static RAM leaves above `end` is shared:
the main stack takes the top `_Min_Stack_Size` (now 8 KB, 4 KB before) with the MPU's 32-byte guard
below it, newlib's heap (`snprintf` with floats, stdio) grows up from `end` and stops under the
guard. `MSPLIM` (`startup_stm32h563zitx.s`) sits at the stack's bottom, so a stack overflow is a
UsageFault (CFSR.STKOF, `fault.c` records `UsageFault ... cfsr=0x00100000`), also for a frame that
would jump over the guard; see `mpu.md`. What is left for newlib's heap at link time
(`_estack - end - _Min_Stack_Size - 32`): release 14.1 KB (13.8 KB before), dev 9.8 KB (9.5 KB
before); `diag libc_heap` is what it really uses, `diag msp_min` the main stack's free bytes. The
link fails when static RAM leaves less than `_Min_Stack_Size` plus 0x200.

Task stacks (free bytes at worst, 2026-11-20 run): `IDLE` 400, `usb` 2,672, `console` 2,208,
`hw` 4,924, `net` 11,936 (of a 16 KB stack; the net task has 10 KB from 4.0.10, see below).

## Floors that must hold

- **Cloud reconnect room: 48 KB of FreeRTOS heap** (`TLS_ADMIT_FREE_FLOOR`, `tls_admit.h`). A new
  LAN TLS session is admitted only while the free heap, after the session is set up, stays above the
  floor plus 2 KB for the handshake, and the largest free block is at least 18 KB (the cloud
  link's reconnect needs one 16 KB record buffer in one piece; `diag` shows it as `heap_largest`).
  The decision is made before anything is allocated (4.0.10: `tls_pre_accept` in `net_server.c`, asked
  by `altcp_mbedtls_lower_accept`): free heap must cover the floor plus `TLS_ADMIT_SESSION_BYTES`
  (29,800 B, or 39,500 B while the post-quantum key exchange is switched on: the peak of a handshake plus 1.5 KB; 26,700 B up to 4.2.9), and when all three slots are taken the longest-idle connection (idle 2 s or more) is
  closed first, which frees its TLS state before the new one is allocated. A refused client costs no
  heap (before 4.0.10 the refusal came after `mbedtls_ssl_setup` and still cost the heap low-water
  mark 18.9 KB per refusal). `lan_tls.refused` counts the refusals. Lowest seen: 49.9 KB with the
  259 KB heap, just above the floor. With the old 243 KB heap the same load went down to 33.5 KB,
  under the floor, and new LAN TLS clients were refused until it recovered.
- **LAN TLS sessions: at most 3** (`LAN_TLS_MAX_SESSIONS`). A 4th costs up to 37.5 KB the heap does not
  have at worst, so it stays at 3. The SDK opens one connection per command and keeps one per UART
  session or capture, so a test that holds two sessions needs both free slots.
- **Stacks:** keep every task at 256 B free or more at worst. `IDLE` (400 B) is the closest. The net
  task has 10 KB from 4.0.10 (16 KB before): it read 4.4 KB used at worst with TLS 1.3, the PKA and
  the cloud tunnel, and the largest `-fstack-usage` frames on its paths add up to 5 to 6 KB.

## What one LAN TLS connection costs

Measured over the USB network on 2027-01-01 (bytes of FreeRTOS heap), 4.2.9 on a v4 pod, 4.1.2 on benchpod-30a9f1:

| | Open | Peak of the handshake |
|---|---|---|
| Firmware 4.2.9 (Mbed TLS 3.6.8), P-256 | 22,592 | 27,456 |
| Mbed TLS 4.1.2, P-256 | 21,512 | 28,304 |
| Mbed TLS 4.1.2, X25519MLKEM768 | 21,512 | 37,968 |

Everything is given back on close: none missing after 40 connections. ML-KEM's own buffers (up to 13 KB) are
held only inside one call, so handshakes that run at the same time do not add them up.

### The parts (4.0.9 measured, 4.0.10 expected)

An open LAN TLS 1.3 connection took 26,680 B of FreeRTOS heap on 4.0.9 and gave all of it back on
close. Where it goes:

| Part | Bytes | 4.0.10 |
|---|---|---|
| Input record buffer (`MBEDTLS_SSL_IN_CONTENT_LEN` 16,384 + header) | 16,429 | same: Python's `ssl` and Go's `crypto/tls` do not negotiate a smaller maximum fragment length |
| Output record buffer | 4,141 | same |
| TLS 1.3 handshake state (`ssl->handshake`, the handshake transform) | about 3 KB (3,260 B in the host test build) | freed when the handshake is over (`tls13_hs_free.c`). mbedTLS 3.6 frees it for TLS 1.2 only |
| Client certificate kept in the session (`MBEDTLS_SSL_KEEP_PEER_CERTIFICATE`) | about 1.3 KB for a P-256 certificate (host build) | freed after the pairing hash is read; a resumed connection gets it back from its ticket |
| Session, altcp state, rest | the remainder | same |

A settled connection is therefore about 4.5 KB lighter, 22 KB; the handshake itself still peaks at
the old figure. The cloud client's TLS state loses the same handshake state, and the server
certificate chain (a few KB) once its validity dates were checked.

Nothing reads the handshake state after the handshake: the server's NewSessionTickets are written
and flushed before the state machine reaches `MBEDTLS_SSL_HANDSHAKE_OVER`; mbedTLS 3.6 answers a
KeyUpdate with an `unexpected_message` alert whether or not the state is there; and a client only
needs it for a NewSessionTicket if it asked for them (`mbedtls_ssl_conf_tls13_enable_signal_new_session_tickets`),
which the cloud client does not. `test_lan_tls_resume` runs its resume and pairing scenarios with
both releases on.

## Where to find room later (not done; measure first)

In order of how cheap they are. Each needs the worst case measured before shrinking: a cloud
bulk capture (the second cloud TLS session), Wi-Fi traffic through the ESP32-C3, three LAN TLS
sessions and a deep capture at once.

1. **lwIP heap: done (32 KB to the FreeRTOS heap: 16 KB in 4.0.1, 16 KB in 4.0.10).** Peak 19.4 KB
   of 32 KB with LAN TLS, SDK and cloud tunnel captures. Do not go lower: `lwip_mem_err` must stay 0
   after a run with three busy LAN connections and the cloud link.
2. **lwIP PBUF pool: 12 was tried in 4.0.10 and is back to 16.** The pool is also what TLS allocates
   the decrypted plaintext from, on Ethernet too; if it runs dry while encrypted segments wait,
   no connection can drain them (`lwipopts.h`). Do not shrink it without a run with three busy
   LAN TLS sessions and the cloud link and `pbuf_pool_err` staying 0.
3. **LAN TLS input buffer.** 16 KB per session (`MBEDTLS_SSL_IN_CONTENT_LEN`), because Python's
   `ssl` and Go's `crypto/tls` do not negotiate a smaller maximum fragment length. Only an option
   if the clients change.
4. **OTA commit sector copy: gone.** The loader does the copy now (2026-11-28); the 8 KB buffer
   no longer exists in the app.
5. **Scratch buffers (done for two files, 2026-11-30).** `cloud_client.c` (the tunnel.data and
   ota.data base64 and bytes, a command object, the capabilities frame: 10.5 KB in six statics, now one
   3.6 KB union `s_scratch`) and `command_handler_spi.c` (spi_xfer, spi_flash read and write: 9.0 KB
   in eight statics, now 4.4 KB). Net-task and hw-worker functions that run whole, one at a time, and
   keep no pointer after they return. Not shared: the cloud client's WS frame, the two reply frames
   (a reply that met a full buffer is resent from the poll) and `msg`. More of the same: the
   1.8 KB reply buffers of `command_handler_net.c` and `command_handler_ota.c` (hw worker) could
   join the SPI union; `command_handler_transport.c line_asm` (12.6 KB) is per connection, not shareable.
6. **The `.noinit` log rings (6.4 KB) in the backup SRAM (4 KB, so one of the two): not done.** Open questions that need the
   reference manual and a bench: whether the backup SRAM is readable after a reset without VBAT
   (VBAT may be unconnected), how `RCC_AHB1ENR.BKPRAMEN` and `PWR_DBPCR.DBP` are set before
   `log_keep_boot()` runs, and what a read of never-written backup SRAM does if its ECC is on. It
   frees 3 KB and risks a fault in the first instructions of every boot.
7. **Other fixed buffers.** Sized for the worst concurrent case; review each before shrinking.

The FreeRTOS heap is what features normally grow into. Room taken from a static pool can be
given to it through `configTOTAL_HEAP_SIZE`.
