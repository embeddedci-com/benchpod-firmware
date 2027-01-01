/* heat_off.c — when the pod shuts its outputs down for heat, and when it takes commands again
   (pure, host-tested). See heat_off.h. */
#include "heat_off.h"

bool heat_off_step(heat_off_t *s, int temp_c)
{
    const bool other = s->off ? temp_c <= HEAT_ON_C : temp_c >= HEAT_OFF_C;
    s->run = other ? (uint8_t)(s->run + 1u) : 0u;
    if (s->run < HEAT_READINGS) return false;
    s->run = 0;
    s->off = !s->off;
    if (s->off) s->trips++;
    return true;
}
