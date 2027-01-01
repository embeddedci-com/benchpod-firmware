/*
 * fault_inject.c — which faults are armed, for how long, and what survives a reset
 * (fault_inject.h). No hardware here.
 */
#include "fault_inject.h"

#if defined(BENCHPOD_FAULT_INJECTION)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint32_t HAL_GetTick(void);

typedef enum { M_OFF = 0, M_ONCE, M_COUNT, M_DURATION, M_PERSISTENT } fi_mode_t;
#define CAN(m) (1u << (m))

static const struct { const char *name; uint8_t modes; } k_faults[FI_COUNT] = {
    [FI_CRASH]      = { "crash",      CAN(M_ONCE) },
    [FI_HANG_NET]   = { "hang-net",   CAN(M_ONCE) },
    [FI_HANG_HW]    = { "hang-hw",    CAN(M_ONCE) },
    [FI_IRQ_OFF]    = { "irq-off",    CAN(M_ONCE) },
    [FI_ICE40_HOLD] = { "ice40-hold", CAN(M_ONCE) | CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_ADC_FAIL]   = { "adc-fail",   CAN(M_ONCE) | CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_CAP_STUCK]  = { "cap-stuck",  CAN(M_ONCE) | CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_PSRAM_FLIP] = { "psram-flip", CAN(M_ONCE) | CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_ETH_MUTE]   = { "eth-mute",   CAN(M_ONCE) | CAN(M_DURATION) },
    [FI_USB_FREEZE] = { "usb-freeze", CAN(M_ONCE) | CAN(M_DURATION) },
    [FI_I2C_STUCK]  = { "i2c-stuck",  CAN(M_ONCE) | CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_I2C_SCL]    = { "i2c-scl",    CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_HOT]        = { "hot",        CAN(M_ONCE) | CAN(M_DURATION) | CAN(M_PERSISTENT) },
    [FI_CLOCK_STOP] = { "clock-stop", CAN(M_ONCE) },
    [FI_CRASH_RELOAD] = { "crash-reload", CAN(M_ONCE) },
    [FI_BOOT_NET]   = { "boot-net",   CAN(M_COUNT) },
    [FI_BOOT_HW]    = { "boot-hw",    CAN(M_COUNT) },
};

/* What a reset must not lose: .noinit is random after power-on, so the magic and the check say
   whether this is ours. */
#define FI_MAGIC 0x464A3031u
static struct {
    uint32_t magic;
    uint8_t  mode[FI_COUNT];
    uint8_t  left[FI_COUNT];   /* M_ONCE, M_COUNT: how many times it still happens */
    uint8_t  pattern;          /* fi_set_pattern */
    uint32_t check;
} s_keep __attribute__((section(".noinit")));

/* This boot's. */
static struct {
    uint32_t from_ms, ms;      /* active from; for how long (M_DURATION) */
    uint32_t hits;
    bool     begun, over;      /* fi_begins said so; it ended since */
    bool     latched;          /* fi_latch */
} s_f[FI_COUNT];
static uint32_t s_flash_skipped;
static bool     s_no_delay;

static uint32_t keep_check(void) {
    uint32_t h = 2166136261u;
    for (unsigned i = 0; i < FI_COUNT; i++)
        h = (((h ^ s_keep.mode[i]) * 16777619u) ^ s_keep.left[i]) * 16777619u;
    return (h ^ s_keep.pattern) * 16777619u;
}

static void set(unsigned i, fi_mode_t m, uint8_t left) {
    s_keep.mode[i] = (uint8_t)m;
    s_keep.left[i] = left;
    s_keep.check = keep_check();
}

static void end(unsigned i) {
    if (s_keep.mode[i] == M_OFF) return;
    set(i, M_OFF, 0);
    if (s_f[i].begun) s_f[i].over = true;
}

void fi_boot(bool power_lost) {
    memset(s_f, 0, sizeof(s_f));
    s_flash_skipped = 0;
    s_no_delay = false;
    const bool ours = !power_lost && s_keep.magic == FI_MAGIC && s_keep.check == keep_check();
    s_keep.magic = FI_MAGIC;
    if (!ours) s_keep.pattern = 0;
    for (unsigned i = 0; i < FI_COUNT; i++) {
        const uint8_t m = ours ? s_keep.mode[i] : (uint8_t)M_OFF;
        if (m != M_PERSISTENT && m != M_COUNT) set(i, M_OFF, 0);
    }
    s_keep.check = keep_check();
}

void fi_boot_faults_done(void) {
    end(FI_BOOT_NET);
    end(FI_BOOT_HW);
}

/* A whole decimal number in lo..hi. */
static bool number(const char *s, uint32_t lo, uint32_t hi, uint32_t *out) {
    char *stop;
    if (*s < '0' || *s > '9') return false;
    const unsigned long v = strtoul(s, &stop, 10);
    if (*stop || v < lo || v > hi) return false;
    *out = (uint32_t)v;
    return true;
}

const char *fi_arm(const char *name, const char *opt) {
    unsigned i = 0;
    while (i < FI_COUNT && strcmp(name, k_faults[i].name)) i++;
    if (i == FI_COUNT) return "no such fault";
    const uint8_t modes = k_faults[i].modes;
    fi_mode_t m = M_ONCE;
    uint32_t n = 1;
    if (opt && !strncmp(opt, "duration=", 9)) {
        m = M_DURATION;
        if (!number(opt + 9, 1u, 600000u, &n)) return "duration=<ms>: 1 to 600000";
    } else if (opt && !strncmp(opt, "count=", 6)) {
        m = M_COUNT;
        if (!number(opt + 6, 1u, FI_BOOTS_MAX, &n)) return "count=<n>: 1 to 10 boots";
    } else if (opt && !strcmp(opt, "persistent")) {
        m = M_PERSISTENT;
    } else if (opt && strcmp(opt, "once")) {
        return "once, count=<n>, duration=<ms> or persistent";
    }
    if (m == M_ONCE && !(modes & CAN(M_ONCE))) m = M_COUNT;   /* a boot fault, once */
    if (!(modes & CAN(m))) return "this fault cannot last that way";
    memset(&s_f[i], 0, sizeof(s_f[i]));
    s_f[i].from_ms = HAL_GetTick() + FI_START_DELAY_MS;
    s_f[i].ms = m == M_DURATION ? n : 0u;
    set(i, m, m == M_ONCE || m == M_COUNT ? (uint8_t)n : 0u);
    return NULL;
}

void fi_clear(void) {
    for (unsigned i = 0; i < FI_COUNT; i++) { end(i); s_f[i].latched = false; }
}

const char *fi_name(unsigned i) { return i < FI_COUNT ? k_faults[i].name : ""; }

/* Armed and past its start delay; ends a duration that is over. */
static bool active(unsigned i) {
    if (i >= FI_COUNT || s_keep.mode[i] == M_OFF) return false;
    const int32_t in = (int32_t)(HAL_GetTick() - s_f[i].from_ms);
    if (in < 0) return s_no_delay;
    if (s_keep.mode[i] == M_DURATION && (uint32_t)in >= s_f[i].ms) { end(i); return false; }
    return true;
}

void fi_no_delay(void) { s_no_delay = true; }

static void use_up(unsigned i) {
    if (s_keep.mode[i] != M_ONCE && s_keep.mode[i] != M_COUNT) return;
    if (s_keep.left[i] > 1u) set(i, (fi_mode_t)s_keep.mode[i], (uint8_t)(s_keep.left[i] - 1u));
    else set(i, M_OFF, 0);
}

bool fi_on(fi_id_t id) {
    if (!active(id)) return false;
    s_f[id].hits++;
    return true;
}

bool fi_hit(fi_id_t id) {
    if (!fi_on(id)) return false;
    use_up(id);
    return true;
}

bool fi_begins(fi_id_t id) {
    if (!active(id) || s_f[id].begun) return false;
    s_f[id].begun = true;
    s_f[id].hits++;
    use_up(id);
    return true;
}

void fi_latch(fi_id_t id, bool on) { s_f[id].latched = on; }
bool fi_latched(fi_id_t id) { return s_f[id].latched; }

bool fi_ends(fi_id_t id) {
    (void)active(id);
    if (!s_f[id].over) return false;
    s_f[id].over = s_f[id].begun = false;
    return true;
}

bool fi_describe(unsigned i, char *buf, size_t cap) {
    if (i >= FI_COUNT || s_keep.mode[i] == M_OFF) return false;
    char how[24];
    switch (s_keep.mode[i]) {
    case M_COUNT:      snprintf(how, sizeof(how), "count=%u", (unsigned)s_keep.left[i]); break;
    case M_DURATION:   snprintf(how, sizeof(how), "duration=%lu", (unsigned long)s_f[i].ms); break;
    case M_PERSISTENT: snprintf(how, sizeof(how), "persistent"); break;
    default:           snprintf(how, sizeof(how), "once"); break;
    }
    snprintf(buf, cap, "%s %s hits=%lu", k_faults[i].name, how, (unsigned long)s_f[i].hits);
    return true;
}

void fi_set_pattern(bool on) {
    s_keep.pattern = on;
    s_keep.check = keep_check();
}
bool fi_pattern(void) { return s_keep.pattern != 0; }

void fi_note_flash_skipped(void) { s_flash_skipped++; }
uint32_t fi_flash_skipped(void) { return s_flash_skipped; }

#endif /* BENCHPOD_FAULT_INJECTION */
