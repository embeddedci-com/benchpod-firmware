/* The report of a failed LWIP_ASSERT (arch/cc.h here). */
#include "pico/rand.h"

#include <stdint.h>
#include <stdio.h>

#include "arch/cc.h"

void bp_lwip_assert(const char *file, int line)
{
    printf("lwIP assertion failed at line %d in %s\n", line, file);
}

/* The hardware RNG. It returns 0 when it is dead, and lwIP asks again until a port is free, so a counter is mixed
   in: the numbers still change then. */
unsigned bp_lwip_rand(void)
{
    static uint32_t n;
    n = n * 1664525u + 1013904223u;
    return (unsigned)(get_rand_32() ^ n);
}
