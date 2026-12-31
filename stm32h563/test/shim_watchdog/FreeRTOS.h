/* Host stand-in for FreeRTOS: the tick test_watchdog.c drives. */
#ifndef SHIM_WD_FREERTOS_H
#define SHIM_WD_FREERTOS_H
#include <stdint.h>
typedef uint32_t TickType_t;
#define portTICK_PERIOD_MS 1u
#endif
