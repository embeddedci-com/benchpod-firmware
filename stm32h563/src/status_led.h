#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdint.h>
#include <stdbool.h>

/*
 * status_led — what the pod's RGB status LED shows.
 *
 * The LED hangs off the iCE40's RGB driver pads; the STM32 sets it with SET_LED (0x42, a 3-bit
 * mask, one bit per pad). The gateware only dims it. Everything below is decided here, on the
 * hw worker, and only a change of colour goes out over SPI (plus a slow refresh, since loading
 * gateware resets the mask).
 *
 * What it shows, first match wins:
 *
 *   boot failed           solid red      iCE40 or PSRAM self-test failed, or safe mode
 *   target power fault    red, blinking  an eFuse reports FLT, or a heat limit switched supplies off
 *   booting               off            until the iCE40/PSRAM bring-up ends
 *   boot OK               3 green blinks once bring-up ends with a working iCE40 and PSRAM
 *   update                blue, slow blink  firmware or gateware staging / verify (OTA); 0.5 s on, 0.5 s off
 *   busy                  blue           a capture, upload or other PSRAM-bus job in flight
 *   command               cyan flash     a command that drives the pod (not polled reads)
 *   EMI test build        green / red / blue, one die at a time (the LED's dies sit side by side
 *                                        with no diffuser, so a mix such as yellow shows as red
 *                                        next to green). Made for a test lab to read at a glance:
 *                                        solid green: the loop starts in a moment;
 *                                        green blinking (1 s on, 1 s off): it runs, no failure
 *                                        since power-on;
 *                                        red, fast blink: a function is failing now (a command or
 *                                        capture failed in the last 5 s, or Ethernet has no link
 *                                        or could not send a frame);
 *                                        blue blinking (1 s): it runs again after an earlier
 *                                        failure or an unexpected restart; stays until power is
 *                                        removed. (emi_test.h; never in other builds)
 *   busy                  blue           (repeated from above: below the EMI pattern)
 *   target power on       green          an eFuse is on, nothing else going on
 *   idle                  off
 *
 * A pod whose iCE40 never configured cannot light the LED at all: dark after boot means that.
 *
 * Pure logic, host-tested (test_status_led.c); status_led_hw.c feeds it the pod's state.
 */

/* SET_LED mask bit per colour. The bits are the iCE40 pads (bit0 = RGB0 pad 39, bit1 = RGB1 pad
   40, bit2 = RGB2 pad 41), which colour sits on which pad is the LED's pinout (LED1,
   S4-3528RGBTA-A), checked on a rev3 pod with `led 1|2|4`. The gateware's names for the bits
   (green/yellow/red) are from the v1 board.
   Mixes: the LED has no diffuser and its red die sits apart from green and blue. Only cyan
   (green + blue) blends; anything with red shows a separate red dot at any brightness (tested
   2026-12-02). So the states use red, green, blue and cyan only;
   MAGENTA, YELLOW and WHITE stay for the dev `led` console command. */
#define STATUS_LED_BLUE     0x01u
#define STATUS_LED_GREEN    0x02u
#define STATUS_LED_RED      0x04u
#define STATUS_LED_CYAN     (STATUS_LED_GREEN | STATUS_LED_BLUE)
#define STATUS_LED_MAGENTA  (STATUS_LED_RED | STATUS_LED_BLUE)
#define STATUS_LED_YELLOW   (STATUS_LED_RED | STATUS_LED_GREEN)
#define STATUS_LED_OFF      0x00u

#define STATUS_LED_BOOT_BLINKS     3u
#define STATUS_LED_BOOT_BLINK_MS   200u    /* on, then off, per blink */
#define STATUS_LED_FAULT_BLINK_MS  250u
#define STATUS_LED_CMD_FLASH_MS    150u
#define STATUS_LED_UPDATE_BLINK_MS 500u   /* update: blue, 0.5 s on, 0.5 s off */
#define STATUS_LED_REFRESH_MS      1000u   /* resend an unchanged mask this often */
#define STATUS_LED_EMI_BLINK_MS    1000u

/* The EMI test build's activity loop (emi_test.h), for status_led_in_t.emi. */
typedef enum {
    STATUS_LED_EMI_NONE = 0,   /* not the EMI build, or the loop is stopped */
    STATUS_LED_EMI_WAITING,    /* starts in a moment (the boot delay): solid green */
    STATUS_LED_EMI_RUNNING,    /* runs, no failure since power-on: green blinking */
    STATUS_LED_EMI_FAILING,    /* failing for longer than the lab allows to recover (criterion B: 60 s),
                                  or out of recovery steps: red, fast blink. A fail in any test */
    STATUS_LED_EMI_RECOVERED,  /* runs (or starts) after an earlier failure or restart: blue blinking */
    STATUS_LED_EMI_RECOVERING, /* a function fails now, still inside the time to recover: blue, fast
                                  blink. (Added last: the run log stores these values.) */
} status_led_emi_t;

/* The EMI pattern from the loop's state. `failing_now`: a failure in the last few seconds or one
   that lasts (no Ethernet link); `failing_too_long`: it has been failing for longer than the
   recovery window, or the recovery is out of steps; `failed_before`: any failure or an unexpected
   restart since power-on. So the color is the verdict: green passes every test, blue passes
   criterion B (recovered, or recovering), red fails. */
status_led_emi_t status_led_emi_state(bool booted, bool running, bool failing_now, bool failing_too_long,
                                      bool failed_before);

/* The pod's state, sampled once per poll. */
typedef struct {
    bool boot_done;     /* the iCE40/PSRAM bring-up has finished (or was skipped) */
    bool hw_ok;         /* iCE40 configured, PSRAM datapath OK, not in safe mode */
    bool power_fault;   /* an eFuse reports FLT, the heat limit keeps external off (ext_heat.h),
                           or the pod shut down for heat (heat_off.h) */
    bool power_on;      /* an eFuse is on */
    bool updating;      /* firmware or gateware staging / verify */
    bool busy;          /* a capture, upload or other PSRAM-bus job */
    uint8_t emi;        /* status_led_emi_t */
} status_led_in_t;

/* Reset all state (boot). */
void status_led_reset(void);

/* A command that drives the pod ran: flash for STATUS_LED_CMD_FLASH_MS from now_ms. */
void status_led_command(uint32_t now_ms);

/* The colour for `in` at now_ms (one of the STATUS_LED_* masks). Call it every poll: the boot
   blinks start at the first call that sees boot_done. */
uint8_t status_led_color(const status_led_in_t *in, uint32_t now_ms);

/* The mask to send at now_ms, or -1 when the LED already shows it and the refresh is not due.
   Call once per poll with status_led_color's result. */
int status_led_next_write(uint8_t color, uint32_t now_ms);
/* Forget what the LED shows, so the next status_led_next_write sends. */
void status_led_reset_write(void);

/* Hardware glue (status_led_hw.c, hw worker only): sample the pod, write SET_LED on a change. */
void status_led_service(void);
/* The iCE40/PSRAM bring-up has finished (boot_deferred_hw_init returned). */
void status_led_boot_finished(void);
/* A command was dispatched; `drives` is false for read-only and polled commands. */
void status_led_note_command(bool drives);
/* Show `mask` for hold_ms (the `led` console command), then go back to the status. */
void status_led_override(uint8_t mask, uint32_t hold_ms);

#endif /* STATUS_LED_H */
