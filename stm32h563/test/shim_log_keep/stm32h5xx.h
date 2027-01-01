#pragma once
#include <stdint.h>
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
/* log_keep.c puts its rings in a section only the pod has. The system headers it includes come first:
   they need their attributes. */
#include <stdio.h>
#include <string.h>
#define __attribute__(x)
