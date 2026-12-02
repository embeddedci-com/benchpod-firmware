/* la_pull_auto.c: see la_pull_auto.h. */
#include "la_pull_auto.h"
#include "la_io.h"
#include "la_pins.h"
#include "la_pull.h"

static uint16_t s_pending;   /* pull-ups wanted but not on yet (pin 21 down, no I/O voltage): bit la-1 */

void la_pull_auto_sync(unsigned la)
{
    if (la < 1u || la > LA_PULL_CHANNELS) return;
    pull_str_t str = PULL_STR_NONE;
    if (!la_pins_pull_auto(la, la_io_get_mv(), &str)) str = PULL_STR_NONE;
    int rc = la_pull_auto_set(la, str);
    uint16_t bit = (uint16_t)(1u << (la - 1u));
    /* No rail or no voltage yet: try again once the pull can be engaged.  A failed write is
       retried by the next pull request (pull_exp_recover), not here. */
    if (rc == LA_PULL_ERR_RAIL || rc == LA_PULL_ERR_VOLTAGE) s_pending = (uint16_t)(s_pending | bit);
    else                                                    s_pending = (uint16_t)(s_pending & ~bit);
}

void la_pull_auto_sync_all(void)
{
    for (unsigned la = 1; la <= LA_PULL_CHANNELS; la++) la_pull_auto_sync(la);
}

static void poll(void)
{
    if (!s_pending || !la_pull_available()) return;
    for (unsigned la = 1; la <= LA_PULL_CHANNELS; la++)
        if (s_pending & (1u << (la - 1u))) la_pull_auto_sync(la);
}

void la_pull_auto_init(void)
{
    s_pending = 0;
    la_pins_set_changed_hook(la_pull_auto_sync);
    la_pull_set_poll_hook(poll);
}
