/*
 * bp_strtod: strtod for the firmware's own inputs (JSON numbers, wiring and sensor values), on
 * the sensor engine's number parser (sd_parse_number) instead of newlib's: newlib's strtod
 * (_strtod_l with its bignum helpers, hex floats, nan/inf) is about 6 KB of resident flash.
 *
 * Reads: leading white space, a sign, decimal numbers with a fraction and an exponent
 * (correctly rounded up to 19 significant digits and |exponent| <= 60, within a few ulps beyond),
 * 0x hex integers (sensor_cmd: "0xF4") and 0b binary. Not: hex floats, "inf", "nan" (a JSON
 * value never is one). *end is the first character not read, s itself when there was no number.
 *
 * On the pod strtod, strtof and atof are these, so nothing pulls newlib's in. Host builds keep
 * libc's; test_bp_strtod compares the two.
 */
#include "bp_strtod.h"
#include "sensor_def_int.h"
#include <string.h>

double bp_strtod(const char *s, char **end)
{
    const char *p = s;
    while (*p == ' ' || (*p >= '\t' && *p <= '\r')) p++;
    bool neg = false;
    if (*p == '+' || *p == '-') { neg = *p == '-'; p++; }
    if (*p == '+' || *p == '-') { if (end) *end = (char *)s; return 0.0; }   /* "--1": no number */
    size_t used = 0;
    const double v = sd_parse_number(p, strlen(p), &used);
    if (end) *end = (char *)(used ? p + used : s);
    if (!used) return 0.0;
    return neg ? -v : v;
}

#if defined(__arm__) && !defined(BP_STRTOD_NO_OVERRIDE)
double strtod(const char *s, char **end) { return bp_strtod(s, end); }
float strtof(const char *s, char **end) { return (float)bp_strtod(s, end); }
double atof(const char *s) { return bp_strtod(s, NULL); }
#endif
