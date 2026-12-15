#pragma once
#include <stdbool.h>
typedef bool *SemaphoreHandle_t;
static bool alloc_fail, token;
static unsigned allocations, blocked;
static inline SemaphoreHandle_t xSemaphoreCreateBinary(void) {
    allocations++;
    return alloc_fail ? NULL : &token;
}
static inline int xSemaphoreTake(SemaphoreHandle_t s, unsigned ticks) {
    if (!*s && ticks) blocked++;
    int ok = *s;
    *s = false;
    return ok;
}
#define xSemaphoreGive(s) (*(s) = true)
#define xSemaphoreGiveFromISR(s, w) (*(s) = true)
#define portYIELD_FROM_ISR(w) ((void)(w))
