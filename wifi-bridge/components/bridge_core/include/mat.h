#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define MAT_CLIENTS 32
typedef struct {
    uint8_t ip[4], mac[6];
    uint32_t seen;
} mat_client_t;
typedef struct {
    uint8_t station[6];
    mat_client_t clients[MAT_CLIENTS];
} mat_t;
// Serialize callers. Packet storage remains with the driver.
bool mat_out(mat_t *m, uint8_t *f, size_t n, uint32_t now);
bool mat_in(mat_t *m, uint8_t *f, size_t n, uint32_t now);
