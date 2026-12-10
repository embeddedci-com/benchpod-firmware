/* ============================================================================
 * seq_split.c: see seq_split.h. Platform-free: the pod links it into the xip_seq image (it runs before
 * t0 only), the WASM planner and the host tests build it as is.
 * ========================================================================== */
#include "seq_split.h"
#include "bp_json.h"
#include "b64url.h"
#include "cmd_opcodes.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>


/* The split verbs. late_max_ns: phase 0 measured 0.2 us start jitter masked; 2 us is the bench target. */
static const seq_split_def_t k_split[] = {
    { "gpio",    SEQ_FK_FPGA, SEQ_RES_FPGA, 2000u },
    { "la_step", SEQ_FK_FPGA, SEQ_RES_FPGA, 2000u },
    { "dac_out", SEQ_FK_FPGA, SEQ_RES_FPGA, 2000u },
    { "target_power", SEQ_FK_I2C, SEQ_RES_POWER_I2C, 2000u },   /* the bound is on the START */
    { "can_write", SEQ_FK_CAN, SEQ_RES_CAN1, 2000u },             /* the bound is on the add request */
    { "adc_read", SEQ_FK_FPGA, SEQ_RES_ADC, 2000u },              /* the bound is on the capture command */
    { "spi_xfer", SEQ_FK_FPGA, SEQ_RES_BUS, 2000u },              /* the bound is on CS */
    { "i2c_xfer", SEQ_FK_FPGA, SEQ_RES_BUS, 2000u },              /* the bound is on the feed (START follows) */
    { "sensor_fault", SEQ_FK_FPGA, SEQ_RES_FPGA, 2000u },         /* the emulation's config write (bus faults) */
    { "sensor_fault_clear", SEQ_FK_FPGA, SEQ_RES_FPGA, 2000u },
};

const seq_split_def_t *seq_split_def(const char *verb)
{
    for (unsigned i = 0; i < sizeof(k_split) / sizeof(k_split[0]); i++)
        if (!strcmp(k_split[i].verb, verb)) return &k_split[i];
    return NULL;
}

/* [n][SWD_FEED][count][0][START token]...: an i2c.write feed frame (the SPI one starts with data) */
bool seq_is_i2c_feed(const uint8_t *fr) { return fr[0] > SEQ_I2C_FEED_START_BYTES && fr[1] == CMD_SWD_FEED && fr[4] == 1u; }

void seq_frame_cost(const seq_frame_t *f, uint32_t bit_ns, uint32_t *lat_ns, uint32_t *exec_ns)
{
    if (!bit_ns) bit_ns = SEQ_FPGA_BIT_NS;
    uint32_t t = 0, lat = 0;
    unsigned k = 0;
    for (unsigned o = 0; o < f->len && k < 16u; k++) {
        const unsigned n = f->b[o];
        if (k == 0 && f->kind == SEQ_FK_I2C) {          /* START and the bytes up to the last one's acknowledge */
            t = SEQ_I2C_START_NS;
            lat = t + (1u + 9u * n) * SEQ_I2C_BIT_NS;
        } else if (k == 0 && f->kind == SEQ_FK_CAN) {   /* the element into the message RAM, then the start of frame */
            t = SEQ_CAN_PUT_NS;
            lat = t + SEQ_CAN_SOF_NS;
        } else {
            if (k == 0) t = SEQ_SPLIT_CALL_NS;   /* the executor's spin to the call */
            if (k == f->eff && seq_is_i2c_feed(f->b + o)) {
                /* i2c.write on the LA pins: the engine takes the START token (the 4th byte) while the rest
                   still shifts; the START condition is its two half bits later (extra_us) */
                lat = t + SEQ_FPGA_SETUP_NS + 8u * SEQ_I2C_FEED_START_BYTES * bit_ns + SEQ_FPGA_DECODE_NS +
                      (uint32_t)f->extra_us * 1000u + SEQ_I2C_START_FIX_NS;
                t += SEQ_FPGA_SETUP_NS + 8u * n * bit_ns + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS;
                o += 1u + n;
                continue;
            }
            if (k == 0 && (f->flags & SEQ_FF_READ)) lat = t + SEQ_FPGA_SETUP_NS + 8u * bit_ns + SEQ_FPGA_DECODE_NS;   /* latched at the opcode */
            t += SEQ_FPGA_SETUP_NS + 8u * n * bit_ns;
            if (k == f->eff && !(f->flags & SEQ_FF_READ)) lat = t + (f->b[o + 1u] == CMD_GPIO_STEP ? SEQ_FPGA_STEP_DECODE_NS : SEQ_FPGA_DECODE_NS) + (uint32_t)f->extra_us * 1000u + ((f->flags & SEQ_FF_DAC) ? SEQ_DAC_UPDATE_NS : 0u);
            t += SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS;
        }
        o += 1u + n;
    }
    *lat_ns = lat;
    *exec_ns = t;
}

bool seq_hard_fits(const seq_frame_t *f)
{
    if (f->kind != SEQ_FK_FPGA || (f->flags & SEQ_FF_READ) || f->len == 0u || f->len + 1u > SEQ_HARD_BUF) return false;
    for (unsigned o = 0; o < f->len;) {   /* every frame 1..63 bytes (a 0 length would end the replay) */
        const unsigned n = f->b[o];
        if (n == 0u || n > 63u) return false;
        o += 1u + n;
        if (o > f->len) return false;
    }
    return true;
}

uint32_t seq_hard_lat_hclk(const seq_frame_t *f)
{
    uint32_t h = 0;
    unsigned k = 0;
    for (unsigned o = 0; o < f->len; k++) {
        const unsigned n = f->b[o];
        if (k == f->eff) {
            /* the replay: the effect after the frame's last byte, or an i2c.write's START token (the 4th) plus
               the START condition. GPIO_STEP: the replayed stepper's first edge comes with GPIO_SET's (bench
               c20f84c8: trigger_out hard 0.25 us early against SEQ_FPGA_STEP_DECODE_NS, gpio +0.05; the
               stepper drives its pin the clock after its start, as GPIO_SET does) */
            const bool i2c = seq_is_i2c_feed(f->b + o);
            h += 2u * (i2c ? SEQ_I2C_FEED_START_BYTES : n) * SEQ_HARD_P + SEQ_HARD_DECODE_HCLK;
            const uint32_t ns = (uint32_t)f->extra_us * 1000u + (i2c ? SEQ_I2C_START_FIX_NS : 0u) + ((f->flags & SEQ_FF_DAC) ? SEQ_DAC_UPDATE_NS : 0u);
            return h + (uint32_t)(((uint64_t)ns * 2u * SEQ_HARD_CLK_HZ + 500000000u) / 1000000000u);
        }
        h += 2u * (n + 2u) * SEQ_HARD_P;
        o += 1u + n;
    }
    return h;
}

uint32_t seq_hard_arm_ns(const seq_frame_t *f, uint32_t bit_ns)
{
    if (!bit_ns) bit_ns = SEQ_FPGA_BIT_NS;
    return SEQ_FPGA_SETUP_NS + 8u * (f->len + 2u) * bit_ns + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS + SEQ_HARD_ARM_MARGIN_NS;
}

uint32_t seq_wait_detect_ns(uint32_t timeout_us, uint32_t bit_ns)
{
    const uint32_t poll = seq_hard_status_ns(bit_ns) - SEQ_HARD_REPLAY_WAIT_NS;
    return 2u * poll + SEQ_WAIT_CPU_NS + (timeout_us > SEQ_WAIT_SPIN_MAX_US ? SEQ_WAIT_SLOW_NS : 0u);
}

uint32_t seq_wait_react_ns(uint32_t timeout_us)
{
    return SEQ_WAIT_REACT_NS + (timeout_us > SEQ_WAIT_SPIN_MAX_US ? SEQ_WAIT_SLOW_NS : 0u);
}

uint32_t seq_hard_status_ns(uint32_t bit_ns)
{
    if (!bit_ns) bit_ns = SEQ_FPGA_BIT_NS;
    return SEQ_HARD_REPLAY_WAIT_NS + SEQ_FPGA_SETUP_NS + 8u * (1u + SEQ_HARD_STATUS_BYTES) * bit_ns + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS +
           SEQ_HARD_STAT_MARGIN_NS;
}

bool seq_frame_add(seq_frame_t *f, const uint8_t *bytes, unsigned n)
{
    if (f->plen || f->len + 1u + n > SEQ_FRAME_MAX) return false;   /* frames come before the post ops */
    f->b[f->len] = (uint8_t)n;
    memcpy(f->b + f->len + 1u, bytes, n);
    f->len = (uint8_t)(f->len + 1u + n);
    return true;
}

bool seq_frame_post(seq_frame_t *f, const uint8_t *bytes, unsigned n)
{
    if ((unsigned)f->len + f->plen + n > SEQ_FRAME_MAX) return false;
    memcpy(f->b + f->len + f->plen, bytes, n);
    f->plen = (uint8_t)(f->plen + n);
    return true;
}

uint16_t seq_step_wire(uint32_t us, unsigned gw_version)
{
    if (gw_version == 0u || gw_version >= 40u) us = us > 1u ? us - 1u : 0u;
    return (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
}

/* A whole number member, or -1 (missing, null, not a plain decimal). */
static long get_int(const char *json, const char *key)
{
    char v[16];
    if (!bp_json_get(json, key, v, sizeof(v)) || !v[0] || !strcmp(v, "null")) return -1;
    char *end;
    long x = strtol(v, &end, 10);
    return (*end || x < 0) ? -1 : x;
}

uint16_t seq_req_pins(const char *json)
{
    uint16_t m = 0;
    static const char *const keys[] = { "la", "dir_la" };
    for (unsigned k = 0; k < 2u; k++) {
        char v[64];
        if (!bp_json_get(json, keys[k], v, sizeof(v))) continue;
        const char *p = v;
        while (*p) {
            while (*p && (*p < '0' || *p > '9')) p++;
            if (!*p) break;
            long x = strtol(p, (char **)&p, 10);
            if (x >= 1 && x <= 14) m |= (uint16_t)(1u << (x - 1));
        }
    }
    return m;
}

/* dac_out with a level on a voltage output: one DAC_CTRL frame (analog v3r2 and later, dac_quad.h), the
   channel's control byte 0x10 | ch << 1; the code is the pod's calibration, 0 here (the cost is the same).
   Without a level the step only routes: best effort. */
static int split_dac(const char *json, seq_frame_t *f)
{
    static const char *const k_path[] = { "3v3", "5v", "12v", "cal1", "dac_3v3", "dac_5v", "dac_12v" };
    static const uint8_t k_ch[] = { 0, 1, 2, 1, 0, 1, 2 };
    char path[16], v[24];
    if (!bp_json_get(json, "path", path, sizeof(path)) || !bp_json_get(json, "v", v, sizeof(v)) || !v[0] || !strcmp(v, "null")) return 0;
    for (unsigned i = 0; i < sizeof(k_ch); i++) {
        if (strcmp(path, k_path[i])) continue;
        const uint8_t fr[5] = { CMD_DAC_CTRL, 0x02u, (uint8_t)(0x10u | (k_ch[i] << 1)), 0, 0 };
        f->flags |= SEQ_FF_DAC;
        return seq_frame_add(f, fr, sizeof(fr)) ? 1 : 0;
    }
    return 0;
}

/* target_power on the 5v (eFuse 1, EN on P7) or external (eFuse 2, EN on P0) supply, now: one write of the
   power expander's output register (handler: tca9554_write_pin, a read-modify-write; the pod reads the
   register before the run). The J1 supplies and a delay run best effort. */
#define SEQ_PWR_I2C_ADDR 0x22u   /* I2C_ADDR_TCA9554_PWR (i2c_bus.h; test_seq_split checks it) */
static int split_power(const char *json, seq_frame_t *f)
{
    char sup[12], en[8];
    if (!bp_json_get(json, "supply", sup, sizeof(sup)) || !bp_json_get(json, "enabled", en, sizeof(en))) return 0;
    if (get_int(json, "delay_ms") > 0 || strstr(json, "\"profile\"")) return 0;   /* a profile name: the handler records it */
    const uint8_t bit = !strcmp(sup, "5v") ? 0x80u : !strcmp(sup, "external") ? 0x01u : 0u;
    if (!bit || (strcmp(en, "true") && strcmp(en, "false"))) return 0;
    const uint8_t fr[3] = { SEQ_PWR_I2C_ADDR, 0x01u, !strcmp(en, "true") ? bit : 0u };
    f->flags |= SEQ_FF_ASYNC;
    f->dur_ns = SEQ_POWER_GAP_NS;
    return seq_frame_add(f, fr, sizeof(fr)) ? 1 : 0;
}

/* can_write: the request as a head (seq_split.h); what it means on the bus (FD by default on an FD bus, the
   refusals) is decided at the step, as the handler decides it when it runs. */
static int split_can(const char *json, seq_frame_t *f)
{
    char id[14], t[8];
    uint8_t h[7u + SEQ_CAN_DATA_MAX + 1u];
    int n = 0;
    if (!bp_json_get(json, "id", id, sizeof(id))) return 0;
    (void)bp_json_byte_array(json, "data", h + 7, (int)SEQ_CAN_DATA_MAX + 1, &n);
    if (n > (int)SEQ_CAN_DATA_MAX) return 0;
    const uint32_t v = (uint32_t)strtoul(id, NULL, 0);
    h[0] = (uint8_t)(6 + n);
    for (unsigned k = 0; k < 4u; k++) h[1 + k] = (uint8_t)(v >> (8u * k));
    uint8_t fl = (bp_json_flag(json, "ext") ? SEQ_CAN_EXT : 0u) | (bp_json_flag(json, "rtr") ? SEQ_CAN_RTR : 0u);
    if (bp_json_get(json, "fd", t, sizeof(t))) fl |= SEQ_CAN_FD_SET | (bp_json_flag(json, "fd") ? SEQ_CAN_FD : 0u);
    if (!bp_json_get(json, "brs", t, sizeof(t)) || bp_json_flag(json, "brs")) fl |= SEQ_CAN_BRS;
    h[5] = fl;
    h[6] = (uint8_t)n;
    return seq_frame_add(f, h + 1, (unsigned)h[0]) ? 1 : 0;
}

/* adc_read without a range: the capture command of 16 samples (the pod writes the real one: its divider and
   gateware, adc_seq_frame; gateware v40 and later take the 11-byte CMD_CAPTURE, as here), the capture armed
   before the window, the value read back after it. The source must be routed 20 ms before (the pod checks). */
static int split_adc(const char *json, seq_frame_t *f, unsigned gw_version)
{
    char src[16] = "ext", t[8] = "";
    if (!bp_json_get(json, "source", src, sizeof(src)) || !strcmp(src, "null")) memcpy(src, "ext", 4);
    static const char *const ok[] = { "ext", "sma", "adc_ext", "cal1", "cal2", "current_in", 0 };
    unsigned k = 0;
    while (ok[k] && strcmp(ok[k], src)) k++;
    if (!ok[k] || (bp_json_get(json, "range", t, sizeof(t)) && strcmp(t, "null"))) return 0;
    const bool op = gw_version == 0 || gw_version >= 40u;
    const uint8_t fr[11] = { op ? 0x31u : 0x20u, 16u };   /* CMD_CAPTURE / CMD_START_CAPTURE, 16 samples */
    f->flags |= SEQ_FF_PRE | SEQ_FF_VALUE;
    f->extra_us = SEQ_ADC_START_US;
    f->dur_ns = SEQ_ADC_BUSY_NS;
    return seq_frame_add(f, fr, op ? 11u : 5u) ? 1 : 0;
}

/* spi.xfer (CS released after it, the default) of at most SEQ_SPI_TX_MAX bytes, or i2c.write (no read) of
   1..SEQ_I2C_W_MAX bytes: handle_spi_xfer's first two writes (CMD_SPI_CS 1, then SWD_FEED with the bytes
   bit-reversed: the engine shifts bit 0 first), or i2c_txn_xfer's tokens in one SWD_FEED. The pod checks the
   session and adds the tail (seq_pod.c); dur_ns assumes 1 MHz SPI and 100 kHz I2C until it knows the clock. */
static uint8_t rev8(uint8_t b)
{
    b = (uint8_t)((b & 0xF0u) >> 4 | (b & 0x0Fu) << 4);
    b = (uint8_t)((b & 0xCCu) >> 2 | (b & 0x33u) << 2);
    return (uint8_t)((b & 0xAAu) >> 1 | (b & 0x55u) << 1);
}
static int split_bus(const char *json, seq_frame_t *f, bool spi)
{
    char b64[24], t[12];
    uint8_t d[SEQ_SPI_TX_MAX + 2], fr[3u + 4u + 2u * SEQ_I2C_W_MAX];
    size_t n = 0;
    if (bp_json_get_fit(json, spi ? "tx" : "write", b64, sizeof(b64)) != 1 || b64url_decode(b64, d, sizeof(d), &n) != 0 || n == 0) return 0;
    unsigned k = 3;
    if (spi) {
        if (n > SEQ_SPI_TX_MAX || (bp_json_get(json, "cs", t, sizeof(t)) && strcmp(t, "release"))) return 0;
        static const uint8_t cs[2] = { CMD_SPI_CS, 1u };
        (void)seq_frame_add(f, cs, sizeof(cs));
        for (size_t i = 0; i < n; i++) fr[k++] = rev8(d[i]);
        f->dur_ns = (uint32_t)n * 8000u;
    } else {
        const long a = get_int(json, "addr");
        if (n > SEQ_I2C_W_MAX || a < 0 || a > 0x7F || bp_json_get(json, "read", t, sizeof(t))) return 0;
        fr[k++] = 1u;                    /* START, address + W, the bytes, STOP (i2c_txn.c's tokens) */
        fr[k++] = 3u; fr[k++] = (uint8_t)(a << 1);
        for (size_t i = 0; i < n; i++) { fr[k++] = 3u; fr[k++] = d[i]; }
        fr[k++] = 2u;
        f->dur_ns = (uint32_t)(4u + 9u * (n + 1u)) * 10000u;
        f->extra_us = SEQ_I2C_START_US_DEF;   /* the START condition; prep_bus sets the session's */
    }
    fr[0] = CMD_SWD_FEED; fr[1] = (uint8_t)(k - 3u); fr[2] = 0;
    f->flags |= SEQ_FF_PRE;
    return seq_frame_add(f, fr, k) ? 1 : 0;
}

/* sensor_fault no_response / bus_stuck, and sensor_fault_clear: one write of the emulation's config (I2C_CONFIG,
   9 bytes; SPIT_CONFIG 8), whose bytes the pod fills from the running instance (sm_seq_config_frame). The start
   is bounded; a duration ends at the sensor manager's poll, as without a sequence. The other faults reach the
   bus at the manager's next update: best effort. */
static int split_sensor(const char *json, seq_frame_t *f, bool clear)
{
    char ty[16] = "";
    if (!clear && (!bp_json_get(json, "type", ty, sizeof(ty)) || (strcmp(ty, "no_response") && strcmp(ty, "bus_stuck")))) return 0;
    const uint8_t fr[9] = { CMD_I2C_CONFIG };
    return seq_frame_add(f, fr, sizeof(fr)) ? 1 : 0;
}

int seq_split_static(const char *json, seq_frame_t *f, unsigned gw_version)
{
    memset(f, 0, sizeof(*f));
    char verb[24];
    if (!bp_json_get(json, "cmd", verb, sizeof(verb))) return 0;
    const seq_split_def_t *d = seq_split_def(verb);
    if (!d) return 0;
    f->kind = d->kind;
    f->res = d->res;
    if (bp_json_flag(json, "trigger")) f->flags |= SEQ_FF_TRIGGER;
    if (!strcmp(verb, "dac_out")) return split_dac(json, f);
    if (!strcmp(verb, "target_power")) return split_power(json, f);
    if (!strcmp(verb, "can_write")) return split_can(json, f);
    if (!strcmp(verb, "adc_read")) return split_adc(json, f, gw_version);
    if (!strcmp(verb, "spi_xfer") || !strcmp(verb, "i2c_xfer")) return split_bus(json, f, verb[0] == 's');
    if (!strncmp(verb, "sensor_fault", 12)) return split_sensor(json, f, verb[12] != '\0');
    if (!strcmp(json, "{\"cmd\":\"gpio\"}")) {   /* gpio.read: GPIO_GET, the reply the value (the step picks its pin's bit) */
        static const uint8_t fr[3] = { CMD_GPIO_GET, 0, 0 };
        static const uint8_t po[SEQ_PO_READ_LEN] = { SEQ_PO_READ };
        f->flags |= SEQ_FF_READ | SEQ_FF_VALUE;
        return seq_frame_add(f, fr, 3) && seq_frame_post(f, po, sizeof(po)) ? 1 : 0;
    }
    const long la = get_int(json, "la");
    if (la < 1 || la > 14) return 0;              /* lists, "all", names: best effort */
    if (!strcmp(verb, "gpio")) {
        char mode[16] = "";
        const bool has_mode = bp_json_get(json, "mode", mode, sizeof(mode)) && strcmp(mode, "null");
        const long level = get_int(json, "level");
        if (!has_mode && level < 0) return 0;     /* a read */
        int drive;
        if (!has_mode || !strcmp(mode, "output")) drive = level > 0 ? 1 : 0;
        else if (!strcmp(mode, "open_drain")) drive = level == 0 ? 0 : 2;
        else if (!strcmp(mode, "input") || !strcmp(mode, "off")) drive = 2;
        else return 0;
        const uint8_t fr[3] = { CMD_GPIO_SET, (uint8_t)(la - 1), (uint8_t)drive };
        return seq_frame_add(f, fr, 3) ? 1 : 0;
    }
    /* la_step */
    const long steps = get_int(json, "steps"), us = get_int(json, "delay_us"), dir_la = get_int(json, "dir_la");
    if (steps < 1 || steps > 65535 || us < 1 || us > 65535) return 0;
    if (dir_la >= 1 && dir_la <= 14) {
        const uint8_t fr[3] = { CMD_GPIO_SET, (uint8_t)(dir_la - 1), get_int(json, "direction") > 0 ? 1u : 0u };
        if (!seq_frame_add(f, fr, 3)) return 0;
        f->eff = 1;
    }
    const uint16_t w = seq_step_wire((uint32_t)us, gw_version);
    const uint8_t fr[6] = { CMD_GPIO_STEP, (uint8_t)(la - 1), (uint8_t)steps, (uint8_t)(steps >> 8), (uint8_t)w, (uint8_t)(w >> 8) };
    if (!seq_frame_add(f, fr, 6)) return 0;
    f->dur_ns = (uint32_t)((uint64_t)steps * 2u * (uint64_t)us * 1000u > 0xFFFFFFFFull ? 0xFFFFFFFFull : (uint64_t)steps * 2u * (uint64_t)us * 1000u);
    {
        char pol[8];
        if (bp_json_get(json, "polarity", pol, sizeof(pol)) && !strcmp(pol, "low")) f->extra_us = (uint16_t)us;
    }
    return 1;
}

int seq_trigger_rewrite(const char *json, char *out, size_t cap, char *why, size_t wcap)
{
    const long la = get_int(json, "la"), pulse = get_int(json, "pulse_us"), level = get_int(json, "level");
    char pol[8] = "high";
    (void)bp_json_get(json, "polarity", pol, sizeof(pol));
    const bool low = !strcmp(pol, "low");
    int n;
    if (la < 1 || la > 14) { snprintf(why, wcap, "trigger_out needs a pin 1..14"); return -1; }
    if (pulse >= 0 && level >= 0) { snprintf(why, wcap, "trigger_out takes pulse or level, not both"); return -1; }
    if (level > 1) { snprintf(why, wcap, "trigger_out: level must be 0 or 1"); return -1; }
    if (level >= 0) {
        n = snprintf(out, cap, "{\"cmd\":\"gpio\",\"la\":%ld,\"mode\":\"output\",\"level\":%d,\"trigger\":true}", la,
                     (int)((level != 0) != low));
    } else {
        const long w = pulse >= 0 ? pulse : 1;
        if (w < 1 || w > 65535) { snprintf(why, wcap, "trigger_out: pulse must be 1 us to 65.535 ms"); return -1; }
        n = snprintf(out, cap, "{\"cmd\":\"la_step\",\"la\":%ld,\"steps\":1,\"delay_us\":%ld,\"trigger\":true%s}", la, w,
                     low ? ",\"polarity\":\"low\"" : "");
    }
    if (n < 0 || (size_t)n >= cap) { snprintf(why, wcap, "trigger_out: the request does not fit"); return -1; }
    return 0;
}
