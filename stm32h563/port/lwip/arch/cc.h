/* lwIP's compiler port: ST's arch/cc.h, with a smaller LWIP_PLATFORM_ASSERT.
 *
 * Every LWIP_ASSERT stays checked, and a failed one still prints a line on the console and carries
 * on. ST's version also links each assertion's text (6.9 KB of strings) and calls printf with three
 * arguments at every site; the file and the line find the same text in the source. The host tests keep
 * ST's version. */
#ifndef BP_ARCH_CC_H
#define BP_ARCH_CC_H

#include_next <arch/cc.h>

void bp_lwip_assert(const char *file, int line) __attribute__((cold));

#undef LWIP_PLATFORM_ASSERT
#define LWIP_PLATFORM_ASSERT(x) bp_lwip_assert(__FILE_NAME__, __LINE__)

#endif
