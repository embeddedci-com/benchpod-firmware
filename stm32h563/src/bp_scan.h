/*
 * bp_scan.h - the two things the firmware read with sscanf: a dotted version and the next word.
 * sscanf alone is about 2.5 KB of flash. Pure functions, host-tested (test_bp_scan.c).
 */
#ifndef BP_SCAN_H
#define BP_SCAN_H

#include <stddef.h>

/* "1.2.3" into out[0..n-1], each 0..255. Returns the text after the last number, NULL when a number
   is missing or over 255. The caller decides what may follow. */
const char *bp_scan_dotted(const char *s, unsigned n, unsigned *out);

/* The next word (up to white space) into out, cut at cap - 1 characters. Returns the text after the
   word; out is "" at the end of s. */
const char *bp_scan_word(const char *s, char *out, size_t cap);

#endif
