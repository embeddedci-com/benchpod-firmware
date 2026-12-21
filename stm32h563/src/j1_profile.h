#ifndef J1_PROFILE_H
#define J1_PROFILE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint16_t mv, up, down;
    bool aux_3v3, aux_1v8, can;
} j1_profile_t;

/* Read only literal, top-level pin settings from the bounded W25Q record. */
bool j1_profile_parse(const uint8_t *data, size_t len, j1_profile_t *out);
bool j1_profile_idle(void);
bool j1_profile_apply(const j1_profile_t *pins);
void j1_profile_boot(void);
#endif
