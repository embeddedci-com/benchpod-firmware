/* libc_heap.c — newlib's own heap (what snprintf's float conversion and stdio buffers allocate with
 * malloc; the firmware itself uses the FreeRTOS heap).
 *
 * newlib grows its heap up from the end of static data with _sbrk, and libnosys's _sbrk has no
 * limit, while the main stack (main() before the scheduler, then every interrupt) grows down to
 * meet it from _estack. Before this file the two could collide unseen. Here _sbrk stops where the
 * linker script's _Min_Stack_Size begins (less the 32-byte MPU guard, mpu_layout.h) (malloc then returns NULL, which newlib handles), and the
 * lock hooks make newlib's malloc safe from several tasks (it is not by itself). */
#include "sys_health.h"
#include "mpu_layout.h"      /* the stack guard sits between the heap and the main stack */

#include "FreeRTOS.h"
#include "task.h"

#include <errno.h>
#include <reent.h>
#include <stddef.h>
#include <stdint.h>

extern uint8_t end[];               /* linker: end of .bss */
extern uint8_t _estack[];           /* linker: top of the main stack */
extern uint8_t _Min_Stack_Size[];   /* linker: an absolute symbol, its address is its value */

static uint8_t *s_brk;

/* The heap stops one MPU guard (32 B, mpu_layout.h) below the main stack's guaranteed 4 KB, so the
   read-only guard region has nothing of newlib's in it. */
uint8_t *libc_heap_limit(void) { return _estack - (uintptr_t)_Min_Stack_Size - MPU_STACK_GUARD_BYTES; }

void *_sbrk(ptrdiff_t incr)
{
    if (!s_brk) s_brk = end;
    uint8_t *prev = s_brk;
    if (incr > 0 && (uintptr_t)(libc_heap_limit() - s_brk) < (uintptr_t)incr) {
        errno = ENOMEM;
        return (void *)-1;
    }
    s_brk += incr;
    return prev;
}

unsigned sys_health_libc_heap_used(void) { return s_brk ? (unsigned)(s_brk - end) : 0u; }

/* newlib calls these around malloc/free. No allocation happens in an interrupt. */
void __malloc_lock(struct _reent *r)   { (void)r; vTaskSuspendAll(); }
void __malloc_unlock(struct _reent *r) { (void)r; (void)xTaskResumeAll(); }
