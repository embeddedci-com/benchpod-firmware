#ifndef FAULT_INJECT_H
#define FAULT_INJECT_H

/*
 * fault_inject — recreate what an ESD hit leaves behind (a crash, a hung task, an FPGA that lost
 * its configuration) without an ESD gun, to test the recovery: console `fault`.
 *
 * Only in a build made with `make FAULT_INJECTION=1` (a development build or the EMC test build;
 * refused with RELEASE=1). In every other build the functions below are empty inline functions that
 * the compiler removes. The recovery code is the same in all of them: a hook makes the hardware or
 * a driver fail, and never tells the recovery about it.
 *
 * A fault is armed for one of these:
 *   once             it happens one time (the default)
 *   count=<n>        it happens in the next n boots (the boot faults only)
 *   duration=<ms>    it lasts that long, or until a reset
 *   persistent       it lasts until `fault clear` or until the power is removed, through resets
 *
 * fault_inject.c holds the bookkeeping (no hardware: test/test_fault_inject.c); fault_inject_hw.c
 * the actions that need the chip.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    FI_CRASH = 0,     /* a CPU fault in the hw worker */
    FI_HANG_NET,      /* the net task spins, interrupts on */
    FI_HANG_HW,       /* the hw worker spins, interrupts on */
    FI_IRQ_OFF,       /* interrupts off for good, in the hw worker */
    FI_ICE40_HOLD,    /* the iCE40 held in reset; not `once`: held again at every reload */
    FI_ADC_FAIL,      /* captures with the ADC fail in the driver, LA-only ones work */
    FI_CAP_STUCK,     /* no capture ever finishes, the iCE40 answers; once: until it is reloaded */
    FI_PSRAM_FLIP,    /* a flipped bit in capture data read back from the PSRAM */
    FI_ETH_MUTE,      /* the MAC neither sends nor receives, the link stays up; once: until it is set up again */
    FI_USB_FREEZE,    /* the console's USB endpoints answer NAK; once: until the pod enumerates again */
    FI_I2C_STUCK,     /* SDA of the power bus (I2C1) held low; once: until a bus clear */
    FI_I2C_SCL,       /* SCL of the power bus held low: no bus clear frees that */
    FI_HOT,           /* the die temperature reads too high; once: one reading */
    FI_CLOCK_STOP,    /* the microsecond timer behind HAL_GetTick stops, until a reset */
    FI_CRASH_RELOAD,  /* a crash in the middle of the next iCE40 reload: a second hit during a recovery */
    FI_BOOT_NET,      /* a crash in the net task's bring-up */
    FI_BOOT_HW,       /* a crash in the iCE40/PSRAM bring-up */
    FI_COUNT
} fi_id_t;

#define FI_START_DELAY_MS 150u   /* armed to active: the console's reply goes out first */
#define FI_BOOTS_MAX      10u    /* count=<n>: a boot fault can never keep the pod down for good */

#if defined(BENCHPOD_FAULT_INJECTION)

/* Once, early in boot. power_lost: the last reset was a loss of power, which ends every fault. */
void fi_boot(bool power_lost);
/* The boot came up in safe mode: the boot faults have done their job. */
void fi_boot_faults_done(void);

/* Arm `name` with `opt` ("once", "count=3", "duration=5000", "persistent"; NULL: once).
   NULL when armed, else why not. */
const char *fi_arm(const char *name, const char *opt);
void fi_clear(void);
/* Fault `i` (0 to FI_COUNT-1) as one console line; false when it is not armed. */
bool fi_describe(unsigned i, char *buf, size_t cap);
const char *fi_name(unsigned i);

/* A hook that fails for as long as the fault lasts. */
bool fi_on(fi_id_t id);
/* A hook that fails one operation: uses up a `once`. */
bool fi_hit(fi_id_t id);
/* What a `once` left behind, until its hook sees it repaired or `fault clear`. */
void fi_latch(fi_id_t id, bool on);
bool fi_latched(fi_id_t id);
/* The clock stopped: armed faults cannot wait for their start delay any more. */
void fi_no_delay(void);
/* True one time when the fault begins, and one time when it ended (over, or cleared). */
bool fi_begins(fi_id_t id);
bool fi_ends(fi_id_t id);

/* Writes of the iCE40's config flash that were skipped because the iCE40 is only held in reset
   (FI_ICE40_HOLD): the image in the flash is fine, and each write wears it. Since boot. */
void fi_note_flash_skipped(void);
uint32_t fi_flash_skipped(void);

/* Every ADC capture stores the gateware's ramp (capture_ramp.h) in place of the ADC's samples, so a
   host can check each one: through resets, until it is turned off or the power is removed. */
void fi_set_pattern(bool on);
bool fi_pattern(void);

/* The hw worker's and the net task's hooks, every pass. The worker's also runs once at the start
   of the iCE40/PSRAM bring-up. fault_inject_hw.c. */
void fi_worker_poll(void);
void fi_net_poll(void);
/* The usb task's hook, every pass; fi_usb_enumerated when a computer configured the pod. */
void fi_usb_poll(void);
void fi_usb_enumerated(void);
/* i2c_bus.c: SDA of I2C1 held low, or let go. */
void i2c_bus_fault_hold_sda(bool low);
void i2c_bus_fault_hold_scl(bool low);
/* The crash points in the bring-up. */
void fi_boot_point(fi_id_t id);

#else

static inline void fi_boot(bool power_lost) { (void)power_lost; }
static inline void fi_boot_faults_done(void) { }
static inline bool fi_on(fi_id_t id) { (void)id; return false; }
static inline bool fi_hit(fi_id_t id) { (void)id; return false; }
static inline void fi_latch(fi_id_t id, bool on) { (void)id; (void)on; }
static inline bool fi_latched(fi_id_t id) { (void)id; return false; }
static inline void fi_note_flash_skipped(void) { }
static inline bool fi_pattern(void) { return false; }
static inline void fi_worker_poll(void) { }
static inline void fi_net_poll(void) { }
static inline void fi_usb_poll(void) { }
static inline void fi_usb_enumerated(void) { }
static inline void fi_boot_point(fi_id_t id) { (void)id; }

#endif

#endif /* FAULT_INJECT_H */
