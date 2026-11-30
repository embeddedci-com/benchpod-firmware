# Memory protection (MPU)

What the Cortex-M33 MPU protects on the STM32H563 build, what it leaves open, and what comes
next. The regions are set once in `main.c` (`mpu_init`), and `src/mpu_layout.h` lists them.

## Regions in force (firmware 4.0.8)

| # | Range | Attributes | Why |
|---|---|---|---|
| 0 | `0x080E0000` to `0x08FFFFFF` | Normal, non-cacheable | Flash the firmware erases and programs at run time. The instruction cache must not keep lines of it. |
| 1 | end of `.data` to the stack guard | read/write, execute-never | `.bss`, the heap and the data buffers never hold code. |
| 2 | `0x40000000` to `0x5FFFFFFF` | Device, execute-never | Peripherals. The architecture's default map already says this; the region keeps it true if the default changes. |
| 3 | 32 bytes below the main stack's guaranteed 4 KB | read-only | A push past the main stack faults instead of corrupting the heap. |
| 4 | stack guard to `_estack` | read/write, execute-never | The main stack, same attributes as region 1. |

ARMv8-M regions must not overlap, which is why the guard is a hole between regions 1 and 4.
`MemManage` is enabled, so a violation is a `MemManage` fault that `fault.c` records, not an
escalated `HardFault`.

### What must stay executable in SRAM

Two things run from SRAM, so region 1 starts after them and region 4 stops before them:

- `.RamFunc` (inside `.data`, at the start of SRAM): the flash-programming code of the in-place
  OTA commit, which cannot run from the flash it erases.
- The `adc_pool` (from `_estack` up, 64 KB): the XIP images (`xip`, `xip_prog`) are copied
  there and run on a build with `XIP_RAM=1`.

A new feature that copies code into SRAM has to go in one of those two places, or the MPU map
has to change with it. The host build cannot see this, so a hardware boot is the check.

### The stack guard, and what a hit looks like

The linker script reserves `_Min_Stack_Size` (8 KB since 2026-11-30, 4 KB before) for the main stack (`main()` before the
scheduler, then every interrupt), and newlib's heap stops `MPU_STACK_GUARD_BYTES` (32) below it
(`libc_heap.c`). The guard is those 32 bytes. A real overflow pushes the exception frame onto the
same stack, which then also faults: the core can lock up instead of reporting the fault, and the
watchdog resets the pod. That is still better than silent corruption, but the crash record may
be missing. `diag msp_min` (the main stack watermark) counts the 32 guard bytes as free.

`MSPLIM` (set in `Reset_Handler` to `_estack - _Min_Stack_Size`, the stack's bottom) catches what
the guard cannot: a frame that moves SP past the 32 bytes without writing to them. A push below it
raises a UsageFault with `CFSR.STKOF` (bit 20; `USGFAULTENA` is set in `mpu_init`, so `fault.c`
records `UsageFault ... cfsr=0x00100000`). The exception frame is then stacked at the limit as
well, so the lock-up case above still applies; it is not bench-tested yet (next step 1). The
first-stage loader has neither the guard nor `MSPLIM`.

## Left open, on purpose

- **Flash is executable and writable by privileged code.** The code region has to be writable
  for the in-place OTA commit. A boot-time region that makes the running image read-only would
  fault the commit.
- **Everything runs privileged.** Moving tasks to unprivileged mode needs the FreeRTOS MPU port
  and a system-call layer for every driver. That is a redesign, not a hardening step.
- **No guards on task stacks.** FreeRTOS checks them with its own overflow hook (a canary check
  at context switch). Per-task MPU regions come with the MPU port above.
- **No read-only `.rodata` region.** It is in flash, where writes already fail unless the flash
  controller is unlocked.

## Next steps

1. A MemManage test on the bench: write one word into the guard on a development build and check
   the crash record (and the lock-up case above).
2. Put the exception stack for faults on its own region (`MSPLIM` plus a separate fault stack) so
   a stack overflow is always reported.
3. Once a bootloader owns the commit (see `ota-fallback.md`), make the application flash
   read-only at run time.
