#ifndef PWR_CYCLE_H
#define PWR_CYCLE_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * pwr_cycle — the pod switches its own power off and on (reboot mode "hard").
 *
 * Digital v4 only (board_caps()->power_cycle): PC10 /PWR_CYCLE drives Q2, which
 * pulls the USB-C input eFuse U57's EN low.  +5V_EFUSE, the pod's own supply,
 * goes off; C297 on EN keeps it off for ~0.6 s after the STM32 loses power, then
 * the eFuse turns on again and the pod boots from power-on (fresh boot-guard
 * count, iCE40 reloaded).  A pod fed on +5V_EFUSE directly (the pogo fixture's
 * J12 pads) does not lose power: see pwr_cycle_now().
 * ==========================================================================*/

/* True when this board can power-cycle itself. */
bool pwr_cycle_supported(void);

/* Switch the pod's power off.  On a working board this does not return: the
   STM32 loses power within milliseconds.  If the pod is still running after
   wait_ms (circuit not fitted, fed on +5V_EFUSE by a fixture), PC10 is released and
   the function returns false so the caller can restart the processor instead.
   Returns false at once when the board has no power-cycle circuit. */
bool pwr_cycle_now(uint32_t wait_ms);

#endif
