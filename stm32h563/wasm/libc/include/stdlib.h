/* stdlib.h for the freestanding WASM build: the number parsers (libc/shim_stdio.c). */
#pragma once
#include <stddef.h>
#include "../stdio_shim.h"
#define strtol  sdw_strtol
#define strtoul sdw_strtoul
#define strtod  sdw_strtod
