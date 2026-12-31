#ifndef EMI_TEST_H
#define EMI_TEST_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "emi_sched.h"

/*
 * emi_test — the EMC pre-compliance build (`make EMI_TEST=1`, never with RELEASE=1).
 *
 * From boot the pod runs the activity of the lab's operating mode (benchpod-compliance
 * emc/test-plan.md, "Operating mode") by itself, so a spectrum analyser can watch it without a
 * laptop driving the pod. What it runs is a mode (emi_sched.h, `emi mode <name>`), taken from how
 * customers use the pod; the boot mode is `ci` (`make EMI_TEST=1 EMI_MODE=<name>` builds another):
 *
 *   - LA voltage 3.3 V, target power on at both eFuses (J5 internal 5 V, J6 from J4)
 *   - the DAC: on a quad-DAC board (DAC8554, analog v3r2 and the v4 analog module) all at once by
 *     default (`all`): the 1 kHz sine on 0-3.3 V, 3.0 V DC on 0-5 V and 12 mA on the 4-20 mA
 *     output; the +-12 V output stays at 0 V. The single-DAC boards (analog v3r1) have one DAC
 *     behind muxes, so one output at a time there, the sine by default. Either can pick one
 *     output (`emi dac sine|dc|current`) or none. The sensor mode plays the DC level
 *   - captures, each read back over the PSRAM bus and formatted like a client's, then thrown away:
 *     in `ci` a small one every 500 ms (4,096 samples: LA only at 12 MS/s, then ADC + LA), read
 *     back at a LAN client's pace (4 MB/s); every 10 s in `interactive` and `sensor`; in `stress`
 *     deep ones back to back (200k ADC + LA, then 1 M LA), as fast as the worker allows.
 *     `emi period <ms>` changes the period. A/B switches (bench only) pick the blocks:
 *     `emi cap both|la|adc|off`, `emi readback on|off`, `emi adcclk fast|slow` (the ADC's
 *     free-running conversions), `emi power on|off`, `emi dac rate <Hz>|auto` (the sine's sample
 *     rate), with `emi uart/net` (`emi dac` lasts until the next `emi mode`); `emi defaults`
 *     drops them (but the DAC rate). `emi dac off` leaves the DAC's SPI idle (the engine sends no frames)
 *   - NMEA at 115200 baud out of LA8 (an emulated GPS, two sentences every 100 ms) in `ci` and
 *     `sensor`; `emi uart <la>|off` picks another pin or none. It drives a pin of the I/O header.
 *     The first start loads the emulation image (a UART sensor needs it), about 2 s, once: the
 *     image stays in the iCE40's config flash
 *
 *   - a stream of raw Ethernet frames out of the Ethernet port (10 Mbit/s in `ci`, `interactive`
 *     and `sensor`, 20 in `stress`; full 1514-byte frames, EtherType 0x88B6, to a link-local
 *     address), so the wired link carries traffic with no laptop script. Layer 2 only: it needs a
 *     link, not an IP address, DHCP or a peer. Through a Wi-Fi bridge it keeps the bridge's radio
 *     transmitting too. Each frame starts with "BPEMI", a sequence number and the pod's uptime, so
 *     a capture (`tcpdump ether proto 0x88b6`) can count losses. `emi net <mbit>|off` sets the rate
 *
 * The rest of the network runs as usual (cloud, LAN, USB network).
 *
 * The loop drives the pod with its own JSON commands on the pseudo-connection CH_EMI_CONN,
 * whose replies go to emi_test_reply() instead of a socket: every check and gate a client meets
 * applies here too. A heavy command from a client meanwhile gets "busy"; `emi stop` hands the
 * pod back. All of it runs on the hw worker (console commands do too).
 *
 * The USB console prints a monitor line every EMI_TEST_REPORT_MS and `emi` shows the state. The
 * same line goes out of the Ethernet port as a broadcast frame on the stream's EtherType, starting
 * with "BPMON" (plus the run number, reset cause, uptime and the stream's sequence number), from
 * boot on and whether the loop runs or not: a laptop on the cable reads it in Wireshark or with
 * tools/emi/emi_watch.py, with no IP address. With an address, port 80 serves a page for the lab
 * (emi_http.h) that shows the state and keeps a copy of the run log in the browser.
 *
 * Every run is also kept in the run log in the W25Q (emi_log.h): a RUN_START at boot, an EVENT on
 * every LED or link change, a CHECKPOINT on a change (at most every 10 s) or once a minute.
 * `emi log` prints it, the JSON command emi_log reads it out (tools/emi/emi_log_dump.py). Log writes go between two captures (the W25Q
 * shares the PSRAM bus); the DAC outputs keep running through them.
 */

/* Wait this long after boot before starting, so the network and cloud link come up first. */
#define EMI_TEST_START_DELAY_MS  10000u
/* After a reset the recovery ladder made (recovery.h), start sooner: the lab's 60 s for
   criterion B count from the failure, not from this boot. */
#define EMI_TEST_RECOVERY_START_MS 2000u
/* A monitor line on the USB console this often. */
#define EMI_TEST_REPORT_MS       5000u
/* The Ethernet stream: the rate before the first start (the mode's rate from then on, emi_sched.h),
   top rate, frame size (a full 1500-byte MTU plus the 14-byte header), EtherType (IEEE 802 local
   experimental 2; 0x88B5 is the Wi-Fi bridge's control channel) and destination (below). The lab
   modes send 10 Mbit/s, the "at least 10 % of line rate" CISPR 32 asks of a LAN port on a
   100 Mbit/s link; `stress` sends 20. */
#define EMI_NET_DEFAULT_MBIT     10u
#define EMI_NET_MAX_MBIT         50u
#define EMI_NET_FRAME            1514u
#define EMI_NET_ETHERTYPE        0x88B6u
/* The stream's destination: 01-80-C2-00-00-0F, in the IEEE 802.1 range of link-local addresses
   (01-80-C2-00-00-00 to -0F) that a standard switch never forwards, and an unassigned one (the others
   are STP, pause, LACP, 802.1X, LLDP ...). So the stream loads the pod's cable as CISPR 32 wants,
   and stops at the first switch instead of flooding the lab's network (an address nobody owns, as
   before, is sent out of every port). A laptop cabled straight to the pod still sees it. The BPMON
   status frame stays broadcast: small, once every 5 s, it reaches a laptop anywhere on the network. */
#define EMI_NET_DST_MAC          { 0x01, 0x80, 0xC2, 0x00, 0x00, 0x0F }
/* An Ethernet problem (no link, or a frame the pod could not send) counts as a failure like a
   failed capture (red now, blue afterwards, status_led.h), so a lab watching only the LED sees the
   LAN port fail during an immunity test. A link that has not come up yet after a start is given this long
   (autonegotiation) before it counts. */
#define EMI_NET_LINK_GRACE_MS    10000u

typedef enum {
    EMI_DAC_SINE = 0,   /* 1 kHz sine, 0.15-3.15 V on the 0-3.3 V output (to the BNC) */
    EMI_DAC_DC,         /* 3.0 V DC on the 0-5 V output (J11 to J8: 12 mA in the loop input) */
    EMI_DAC_CURRENT,    /* 12 mA held on the 4-20 mA output (J9) */
    EMI_DAC_OFF,
    EMI_DAC_ALL,        /* quad DAC only: the sine, the DC and the 12 mA together */
} emi_dac_mode_t;

/* Hw worker loop, every pass: start after the boot delay, then keep the activity running. */
void emi_test_poll(void);

/* Replies to the loop's commands (at_send_data for CH_EMI_CONN): counts errors, keeps the last. */
void emi_test_reply(const uint8_t *buf, size_t len);
/* What a bulk read-back may still send to CH_EMI_CONN in this worker pass (at_send_avail): a
   budget per pass, so a deep read-back is spread over passes like a real socket's. */
size_t emi_test_avail(void);

/* Console `emi mode <name>`: switch the mode (emi_sched.h), applied at once when running: its
   captures and its DAC (an `emi dac` choice ends here), and its NMEA pin and stream rate where no
   switch below chose them. The other switches (A/B tests of which block emits) survive a mode
   change; `emi defaults` drops them (all but `emi dac rate`). */
void emi_test_set_mode(emi_mode_t mode);
emi_mode_t emi_test_mode(void);
/* Console `emi defaults`: every switch back to the mode's (captures both, read-back on, ADC clock
   fast, power on, the mode's DAC, NMEA, rate and period). */
void emi_test_defaults(void);
/* Console `emi cap both|la|adc|off` (`on` = both): the mode's pair (LA only, then ADC + LA), LA
   only (PSRAM writes, the ADC's clock untouched), ADC only (ADC + PSRAM writes), or none. False for
   an ADC kind on a board without the ADC. */
bool emi_test_set_captures(emi_cap_sel_t sel);
/* Console `emi readback on|off`: off leaves each capture in the PSRAM (the STM32's 50 MHz bus
   read-back skipped); the capture still runs. command_handler_capture asks emi_test_readback_on. */
void emi_test_set_readback(bool on);
/* Console `emi dac rate <Hz>|auto`: the sample rate of the 1 kHz sine (in `sine` and `all`), or 0
   for the generator's own choice (the highest rate whose period fits its table, about 870 kS/s).
   Each sample is a 24-bit frame at 24 MHz SCLK on the cable to the analog module, so the rate is
   the DAC SPI's activity. Kept across `emi mode` and `emi defaults`; applied at once. False out
   of EMI_DAC_RATE_MIN_HZ..EMI_DAC_RATE_MAX_HZ or without a DAC. */
#define EMI_DAC_RATE_MIN_HZ  2000u
#define EMI_DAC_RATE_MAX_HZ  1000000u
bool emi_test_set_dac_rate(uint32_t hz);
bool emi_test_readback_on(void);
/* Console `emi adcclk fast|slow`: the ADC's free-running conversions (12 MHz SCLK frames on the
   analog module's cable, all the time) at 400 kS/s (fast, the gateware's reset rate) or 400 S/s
   (slow), set by a capture of 4 ADC samples at that rate. While slow, no ADC capture runs (it
   would set the rate back). False on a board without the ADC. */
bool emi_test_set_adc_clock(bool slow);
/* Console `emi power on|off`: target power at both eFuses. */
void emi_test_set_power(bool on);
/* Console `emi period <ms>|0`: the capture period instead of the mode's (100 ms to 10 min; 0 = the
   mode's). False outside that range. */
bool emi_test_set_period(uint32_t ms);

/* Console `emi start|stop`: start the activity now / stop it and switch outputs and power off. */
void emi_test_start(void);
void emi_test_stop(void);
bool emi_test_running(void);
/* Console `emi dac <mode>`: change the DAC activity (applied at once when running). Returns
   false for `all` on a board without the quad DAC, and for anything but `off` on a digital-only
   board (no DAC or ADC: the loop there runs the LA captures only). */
bool emi_test_set_dac(emi_dac_mode_t mode);
/* Console `emi uart <1-14>|off`: NMEA out of an LA pin while running; 0 = off. */
void emi_test_set_uart(int la);
/* Console `emi net <mbit>|off`: the Ethernet stream's rate, 0 = off; false above
   EMI_NET_MAX_MBIT. */
bool emi_test_set_net_rate(unsigned mbit);

struct netif;
/* Net task, every net_poll pass: send the stream's frames that are due, on `eth` only.
   lwIP is NO_SYS and owned by the net task, so the stream lives there, not on the hw worker. */
void emi_test_net_poll(struct netif *eth);

/* "sine", "dc", "current", "off", "all"; -1 for anything else. */
int  emi_test_dac_from_name(const char *name);

/* What the status LED shows for the loop (a status_led_emi_t, status_led.h). */
uint8_t emi_test_led_state(void);

/* The run log (emi_log.h). This boot's run number, 0 when the log is not available. */
uint32_t emi_test_run(void);
/* Console `emi log [n|all]`: print the last n records (0 = all) on the device log, a few lines
   per worker pass; false when there is no log. */
bool   emi_test_log_print(uint32_t n);
#if defined(EMI_LOG_TEST_SECTORS)
void   emi_test_log_fill(uint32_t n);   /* test builds only: `emi log fill <n>` */
#endif
/* "run log: run 12, 345 records in 7040 slots (...), ..." for `emi log`. */
size_t emi_test_log_describe(char *buf, size_t cap);

/* One-line state for the console (`emi`) and the monitor line. */
size_t emi_test_describe(char *buf, size_t cap);
/* The same as a JSON object, in the emi_log reply ("emi_test"):
   {"running":true,"dac":"sine","uart_la":0,"core_mhz":250,"uptime_s":12,"captures":40,"errors":0,
    "net_mbit":10,"net_sent":12000,"net_drops":0,"net_link":true,"net_link_losses":0,
    "led":"green","failed_since_power_on":false,"reset_cause":"power-on"} */
size_t emi_test_json(char *buf, size_t cap);
/* The short form for `status` ("emi_test"), whose LAN reply has to fit one connection's 2 KB TX
   ring whole (conn_tx): {"running":true,"led":"green","failed_since_power_on":false,
   "captures":40,"errors":0,"net_link":true,"run":3} */
size_t emi_test_json_short(char *buf, size_t cap);

/* Test the recovery ladder with a failure made on purpose (console `emi fault`): "ice40" holds the
   iCE40 in reset once (as if an ESD hit unconfigured it: captures fail, the ladder reloads it);
   "ice40-stuck" holds it again after every reload and across the ladder's STM32 resets, to see
   the reset and the power cycle, which ends it (as "off" does); "adc" fails every capture with the
   ADC the same way, while the LA ones go on working. false for an unknown name. */
bool emi_test_fault(const char *name);

#endif
