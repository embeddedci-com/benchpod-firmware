/* The report of a failed LWIP_ASSERT (arch/cc.h here). */
#include <stdio.h>

#include "arch/cc.h"

void bp_lwip_assert(const char *file, int line)
{
    printf("lwIP assertion failed at line %d in %s\n", line, file);
}
