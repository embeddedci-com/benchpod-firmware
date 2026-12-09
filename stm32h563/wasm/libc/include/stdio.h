/* stdio.h for the freestanding WASM build: only the formatted-print functions (libc/shim_stdio.c). */
#pragma once
#include <stdarg.h>
#include <stddef.h>
#include "../stdio_shim.h"
#define snprintf  sdw_snprintf
#define vsnprintf sdw_vsnprintf
