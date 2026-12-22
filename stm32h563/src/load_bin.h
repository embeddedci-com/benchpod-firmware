#ifndef LOAD_BIN_H
#define LOAD_BIN_H

#include "bp_json.h"
#include <string.h>

/* The device gate and transfer handler must agree on the destination.
   Only PSRAM staging works without the analog module. */
static inline bool cmd_load_bin_psram(const char *json) {
    char value[8];
    return json && bp_json_get_top(json, "psram", value, sizeof(value)) &&
           (!strcmp(value, "true") || !strcmp(value, "1"));
}

#endif
