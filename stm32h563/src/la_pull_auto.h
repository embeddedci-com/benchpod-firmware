#ifndef LA_PULL_AUTO_H
#define LA_PULL_AUTO_H

/*
 * la_pull_auto, the automatic pull-up of digital v4 in 5 V mode.
 *
 * The LSF0108 level shifters only pull low.  In 5 V mode the high on the J1 side comes from a
 * pull-up to pin 21, so a pod output without one floats when high.  Whenever the pod drives a
 * line push-pull (la_pins_pull_auto: the pin's function drives it and the wiring does not say
 * the DUT does too) and the I/O voltage is 5 V, the pod pulls that line up by itself: 10k, or
 * 2.2k for the SPI clock and data above LA_PULL_FAST_SPI_HZ (la_pull_strength_for).  Everything
 * else stays as it is: lines the DUT drives or shares, unclaimed lines and the open-drain rules
 * (I2C, one-wire, open-drain gpio, which the host pulls up itself).
 *
 * The pull is a real pull: la_pins and la_pull show it, and it follows the pull expanders'
 * hold and restore (pin 21 down, DUT power off).  A pull the host sets, "off" too, is explicit
 * and always wins (la_pull.h); `"pull":"auto"` gives the channel back.
 *
 * Boards before digital v4 have no pull strengths and never get an automatic pull.  hw worker
 * only, like everything that touches the LA bank.
 */
#include <stdbool.h>

/* Register with the pin table and the pull poll.  Once at boot, after la_pull_init(). */
void la_pull_auto_init(void);
/* Bring `la`'s automatic pull in line with its pin function, direction and the I/O voltage. */
void la_pull_auto_sync(unsigned la);
/* The same for every channel (the I/O voltage changed). */
void la_pull_auto_sync_all(void);

#endif /* LA_PULL_AUTO_H */
