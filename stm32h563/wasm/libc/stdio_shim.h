/* The names of shim_stdio.c, so the host test can build it next to the real libc. */
#pragma once
#include <stdarg.h>
#include <stddef.h>
int           sdw_vsnprintf(char *buf, size_t n, const char *fmt, va_list ap);
int           sdw_snprintf(char *buf, size_t n, const char *fmt, ...);
long          sdw_strtol(const char *s, char **end, int base);
unsigned long sdw_strtoul(const char *s, char **end, int base);
double        sdw_strtod(const char *s, char **end);
