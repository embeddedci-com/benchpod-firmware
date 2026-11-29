#ifndef MPU_LAYOUT_H
#define MPU_LAYOUT_H

/* What the MPU protects (main.c mpu_init). Regions, in order:
 *
 *   0  0x080E0000-0x08FFFFFF  flash the firmware erases at run time: Normal, non-cacheable
 *      (the ICACHE must not keep lines of it; see the comment on icache_init).
 *   1  .bss .. guard          SRAM that never holds code: read/write, execute-never. The start
 *      is the end of .data, which carries .RamFunc (ota_commit.c's flash-programming code runs
 *      from SRAM); the end is _estack, where the adc_pool begins on a XIP_RAM build, and the
 *      pool is where the W25Q images (xip, xip_prog) are copied to and run. A data corruption
 *      that redirects a call or return into a buffer, the heap or the stack now faults instead
 *      of executing the bytes.
 *   2  0x40000000-0x5FFFFFFF  peripherals: Device, execute-never. The architecture's default
 *      map already makes this range execute-never; the region states it so the rule survives a
 *      change of the default (PRIVDEFENA) and reads as intent.
 *   4  guard .. _estack       the rest of that SRAM, the main stack (same attributes as 1).
 *      ARMv8-M regions must not overlap, so the guard below is a hole between 1 and 4.
 *   3  stack guard            32 bytes just below the main stack's guaranteed 4 KB (the linker's
 *      _Min_Stack_Size): read-only, so a push into it faults. newlib's heap stops below it
 *      (libc_heap.c), so nothing but a stack overflow ever writes there.
 *
 * Not covered, on purpose (docs/design/mpu.md says why and what comes next): flash is left
 * executable and writable by privileged code, the FreeRTOS task stacks have no guard (they are
 * checked by FreeRTOS's own stack overflow hook), and nothing runs unprivileged.
 */

/* Size of the stack guard: the MPU's region granularity (32 bytes). */
#define MPU_STACK_GUARD_BYTES 32u

#endif /* MPU_LAYOUT_H */
