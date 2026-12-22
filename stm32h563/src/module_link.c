/*
 * module_link.c — digital v3r3's analog-module link and power switches. See module_link.h.
 */
#include "module_link.h"
#include "board_variant.h"
#include "i2c_bus.h"
#include "signal_engine.h"   /* dac_stop, dac_quad_boot */
#include "stm32h5xx_hal.h"
#include "board_pins.h"
#include "pico_compat.h"
#include "bp_log.h"
#include "board_caps.h"
#include "dac_link.h"
#include "ice40_flash.h"
#include "sdo_bias.h"

#include <stdio.h>

#include <string.h>

#define EE_READ_CHUNK   32u    /* one transfer: ~3 ms at 100 kHz, inside the 20 ms HAL timeout */
#define EE_WRITE_POLLS  10u    /* 1 ms apart; the 24C32 write cycle is 5 ms max */
#define MOD_POWER_SETTLE_MS 20u
/* The MCP33131D calibrates itself after power-up: 500 ms typical, 650 ms at most (tCAL, DS20005947B).
   Until then it drives nothing on SDO and, with the FPGA's pull-up, every sample reads 65535
   (measured: 490 ms after the 5 V).  650 ms plus 50 ms for the rails, from the 5 V on. */
#define MOD_ADC_READY_MS    700u

static bool s_link;            /* digital v3r3 */
static bool s_external_sdo;
bool module_external_sdo_bias(void) { return s_external_sdo; }
static bool s_present;         /* MOD_PRESENT# low at boot */
static int  s_id_rc = MOD_EE_NO_CHIP;
static module_id_t s_id;
static bool s_cal_valid;

static void pin_mode(uint16_t pin, uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef gp = {0};
    gp.Pin = pin;
    gp.Mode = mode;
    gp.Pull = pull;
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MOD_GPIO_PORT, &gp);
}

static bool pin_high(uint16_t pin) { return (MOD_GPIO_PORT->IDR & pin) != 0u; }

/* Driven low when off; on is the released pin, its 10k pull-up enables the switch, the same
   state as at power-up. */
static void rail_drive(uint16_t pin, bool on)
{
    if (on) {
        pin_mode(pin, GPIO_MODE_INPUT, GPIO_NOPULL);
    } else {
        MOD_GPIO_PORT->BSRR = (uint32_t)pin << 16;   /* ODR low before the switch to output */
        pin_mode(pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    }
}

static int ee_read_hdr(void)
{
    uint8_t hdr[MOD_EE_HDR_LEN];
    s_cal_valid = false;
    if (module_eeprom_read(0, hdr, sizeof(hdr)) != 0) return s_id_rc = MOD_EE_NO_CHIP;
    s_id_rc = module_ee_decode(hdr, sizeof(hdr), &s_id);
    if (s_id_rc == MOD_EE_OK && s_id.cal_len > 0 && s_id.cal_len <= MOD_EE_CAL_MAX) {
        uint16_t crc = 0xFFFFu;
        uint8_t buf[EE_READ_CHUNK];
        bool ok = true;
        for (uint16_t off = 0; off < s_id.cal_len && ok; off += EE_READ_CHUNK) {
            size_t left = (size_t)s_id.cal_len - off, n = left < EE_READ_CHUNK ? left : EE_READ_CHUNK;
            ok = module_eeprom_read((uint16_t)(MOD_EE_CAL_ADDR + off), buf, n) == 0;
            crc = module_ee_crc16(buf, n, crc);
        }
        s_cal_valid = ok && crc == s_id.cal_crc;
    }
    return s_id_rc;
}

void module_link_init(void)
{
    MOD_GPIO_CLK_EN();
    /* The enables with the internal pull-down on: the board's 10k pull-ups hold them high on
       digital v3r3 (the rails stay on), a header pin on any earlier board reads low. */
    pin_mode(MOD_PWR_EN_PIN | BRIDGE_PWR_EN_PIN, GPIO_MODE_INPUT, GPIO_PULLDOWN);
    busy_wait_us(50);
    s_link = pin_high(MOD_PWR_EN_PIN) && pin_high(BRIDGE_PWR_EN_PIN);
    if (!s_link) {
        pin_mode(MOD_PWR_EN_PIN | BRIDGE_PWR_EN_PIN, GPIO_MODE_ANALOG, GPIO_NOPULL);   /* as at reset */
        return;
    }
    pin_mode(MOD_PWR_EN_PIN | BRIDGE_PWR_EN_PIN, GPIO_MODE_INPUT, GPIO_NOPULL);
    pin_mode(MOD_PRESENT_PIN, GPIO_MODE_INPUT, GPIO_NOPULL);   /* 10k pull-up on the board */
    busy_wait_us(10);
    s_present = !pin_high(MOD_PRESENT_PIN);
    log_printf("[module] digital v3r3: module %s, module power %s, bridge power %s\n",
           s_present ? "present" : "not plugged in",
           module_power_on() ? "on" : "off", bridge_power_on() ? "on" : "off");
    if (s_present) {
        /* U66 delays the module's U30. PF0/PF1 have no host pull-ups.
           This runs before the scheduler, including on a warm MCU reset. */
        busy_wait_us(MOD_POWER_SETTLE_MS * 1000u);
        (void)i2c_bus_init_on(I2C_BUS_MODULE);
        int rc = ee_read_hdr();
        s_external_sdo = module_ee_has_sdo_bias(rc, &s_id);
        if (rc == MOD_EE_OK) {
            log_printf("[module] EEPROM: %s rev %u.%u serial \"%s\", calibration %s (%u bytes)\n",
                   module_ee_type_str(s_id.type), s_id.rev_major, s_id.rev_minor, s_id.serial,
                   s_id.cal_len == 0 ? "none" : s_cal_valid ? "ok" : "CRC mismatch",
                   (unsigned)s_id.cal_len);
        } else {
            log_printf("[module] EEPROM: %s\n",
                   rc == MOD_EE_NO_CHIP ? "no answer at 0x50" : module_ee_result_str(rc));
        }
        if (module_dac_pinout_mismatch()) {
            char m[20];
            log_printf("[module] DAC off: digital %s and module %s use different flat-cable pinouts "
                       "(BP0080)\n", module_dac_pinout_digital(), module_dac_pinout_module(m, sizeof(m)));
        }
    }
}

bool module_link_board(void) { return s_link; }
bool module_present(void)    { return s_present; }
bool module_present_now(void) { return s_link && !pin_high(MOD_PRESENT_PIN); }
bool module_power_on(void)   { return s_link && pin_high(MOD_PWR_EN_PIN); }
bool bridge_power_on(void)   { return s_link && pin_high(BRIDGE_PWR_EN_PIN); }

int bridge_power_set(bool on)
{
    if (!s_link) return -1;
    rail_drive(BRIDGE_PWR_EN_PIN, on);
    log_printf("[module] bridge port power %s\n", on ? "on" : "off");
    return 0;
}

/* ---- module power: the operations module_power.c orders ---- */

static module_power_t s_power;

static uint64_t s_rail_on_us;   /* when op_rail switched the 5 V on */

static bool op_rail_is_on(void) { return module_power_on(); }

static void op_rail(bool on)
{
    /* Switching on again after ERR_NOT_UP finds it on already: the ADC's time keeps running. */
    const bool rising = on && !module_power_on();
    rail_drive(MOD_PWR_EN_PIN, on);
    if (rising) s_rail_on_us = time_us_64();
    log_printf("[module] module power %s\n", on ? "on" : "off");
}

static module_power_rc_t op_lines_supported(void)
{
    /* Do not report a clean shutdown while a partial install still boots
       legacy gateware. Runtime loads use the same immutable boot decision. */
    if (s_external_sdo && !sdo_boot_ready(ice40_ident())) {
        LOG_W("[module] R194 gateware not confirmed, leaving power on\n");
        return MODULE_POWER_ERR_GATEWARE;
    }
    const int rc = fpga_module_lines_supported();
    return rc == 0 ? MODULE_POWER_OK : rc == -2 ? MODULE_POWER_ERR_GATEWARE : MODULE_POWER_ERR_FPGA;
}

static void op_i2c_low(bool low)
{
    if (!s_present) return;
    if (low) i2c_bus_hold_low(I2C_BUS_MODULE);
    else     (void)i2c_bus_release_low(I2C_BUS_MODULE);
}

/* Check the module side after releasing I2C, before allowing any FPGA
   high level. PG monitors U50, so allow downstream AVDD to settle too.
   Older integrated boards have no module switch or PG indication. */
static bool interface_ready(void)
{
    if (!s_link) return true;
    if (!s_present) return true;  /* the empty connector stays parked */
    if (!module_present_now() || !module_power_on() ||
        !board_caps()->analog.module) return false;
    if (!board_caps()->analog.ana_5v5_pg && !s_external_sdo)
        return i2c_bus_probe_on(I2C_BUS_MODULE, I2C_ADDR_TCA9554_ANASW);
    if (ana_5v5_read() != ANA_5V5_GOOD) return false;
    busy_wait_us(1000);
    return ana_5v5_read() == ANA_5V5_GOOD;
}

static int op_lines_low(bool low)
{
    return fpga_module_lines_low(low || (s_link && !s_present));
}

static void op_analog_off(void)
{
    if (!board_caps()->analog.module) return;
    dac_stop();               /* nothing streams into an unpowered DAC */
    if (ana14_set(false) != 0)   /* +-14 V off before its input goes */
        LOG_W("[module] WARNING: switching the +-14 V supply off failed\n");
}

static void op_analog_parked(void)
{
    if (board_caps()->analog.module) dac_quad_boot();
}

static module_power_rc_t op_analog_on(void)
{
    if (!s_present) return MODULE_POWER_OK;
    (void)ee_read_hdr();
    board_variant_module_reread();   /* the module's facts for analog_switch_init */
    if (!board_caps()->analog.module) return MODULE_POWER_OK;
    /* U58 powered up with its outputs as inputs (relays off, +-14 V off): set it up as at boot,
       then park the DAC and switch the +-14 V supply on again. */
    bool u58 = false;
    for (unsigned i = 0; i < BOARD_VARIANT_PROBE_TRIES && !u58; i++)
        u58 = i2c_bus_probe_on(I2C_BUS_MODULE, I2C_ADDR_TCA9554_ANASW);
    if (!u58) {
        LOG_W("[module] WARNING: U58 does not answer after power-on\n");
        return MODULE_POWER_ERR_U58;
    }
    analog_switch_init();
    dac_quad_boot();
    ana_5v5_report("module power on");   /* analog module v4: U58 P6 */
    return MODULE_POWER_OK;
}

static void op_settle(void) { sleep_min_ms(MOD_POWER_SETTLE_MS); }

static void op_adc_ready(void)
{
    const uint64_t since = time_us_64() - s_rail_on_us;
    const uint32_t ready_us = MOD_ADC_READY_MS * 1000u;
    if (since <= ready_us) sleep_us(ready_us + 1u - since);
}

static void op_lines_lost(bool lost)
{
    if (lost) LOG_E("[module] module power is off, but the FPGA does not hold its lines low: they may "
                    "feed the module. Trying again every second; switching the module on is safe\n");
    else      LOG_W("[module] the FPGA holds the module's lines low again\n");
}

static const module_power_ops_t k_power_ops = {
    .rail_is_on = op_rail_is_on, .rail = op_rail, .lines_supported = op_lines_supported,
    .lines_low = op_lines_low, .i2c_low = op_i2c_low, .analog_off = op_analog_off,
    .analog_parked = op_analog_parked, .analog_on = op_analog_on, .settle = op_settle,
    .adc_ready = op_adc_ready, .lines_lost = op_lines_lost,
    .interface_ready = interface_ready, .now_us = time_us_64, .sleep_min_ms = sleep_min_ms,
};

module_power_rc_t module_power_set(bool on)
{
    if (!s_link) return MODULE_POWER_ERR_LINK;
    return on ? module_power_seq_on(&s_power, &k_power_ops) : module_power_seq_off(&s_power, &k_power_ops);
}

bool module_is_off(void)   { return s_power.blocked; }
bool module_lines_ok(void) { return !s_power.blocked || s_power.lines_ok; }

void module_on_gateware_reconfigured(void)
{
    if (s_power.blocked && !module_power_on()) {
        module_power_reloaded(&s_power, &k_power_ops);
        return;
    }
    /* All three parked images need an explicit release, including on
       integrated pods. Keep a missing module parked without disabling LA. */
    bool park = s_power.blocked || !interface_ready();
    if (op_lines_low(park) != 0 || park) {
        LOG_W("[module] interface not ready after FPGA configuration\n");
        if (s_link && s_present) s_power.blocked = true;
    }
}

void module_link_poll(uint32_t now_ms, bool fpga_free)
{
    if (s_link) module_power_poll(&s_power, &k_power_ops, now_ms, fpga_free);
}

int module_eeprom_read(uint16_t addr, uint8_t *buf, size_t len)
{
    if (!s_link || (size_t)addr + len > MOD_EE_SIZE) return -1;
    while (len) {
        size_t n = len < EE_READ_CHUNK ? len : EE_READ_CHUNK;
        uint8_t a[2] = { (uint8_t)(addr >> 8), (uint8_t)addr };
        if (i2c_bus_write_read_on(I2C_BUS_MODULE, I2C_ADDR_MOD_EEPROM, a, 2, buf, n) != 0) return -1;
        addr = (uint16_t)(addr + n); buf += n; len -= n;
    }
    return 0;
}

int module_eeprom_write(uint16_t addr, const uint8_t *buf, size_t len)
{
    if (!s_link || (size_t)addr + len > MOD_EE_SIZE) return -1;
    while (len) {
        size_t n = module_ee_chunk(addr, len);
        uint8_t tx[2 + MOD_EE_PAGE];
        tx[0] = (uint8_t)(addr >> 8);
        tx[1] = (uint8_t)addr;
        memcpy(tx + 2, buf, n);
        if (i2c_bus_write_on(I2C_BUS_MODULE, I2C_ADDR_MOD_EEPROM, tx, 2 + n) != 0) return -1;
        /* The chip NACKs its address until the write cycle is done. */
        bool done = false;
        for (unsigned i = 0; i < EE_WRITE_POLLS && !done; i++) {
            sleep_ms(1);
            done = i2c_bus_probe_on(I2C_BUS_MODULE, I2C_ADDR_MOD_EEPROM);
        }
        if (!done) return -1;
        addr = (uint16_t)(addr + n); buf += n; len -= n;
    }
    return 0;
}

bool module_adc_low_range(void)
{
    return s_link && s_present && module_ee_has_low_range(s_id_rc, &s_id);
}

bool module_current_in_100r(void)
{
    return s_link && s_present && module_ee_has_100r_shunt(s_id_rc, &s_id);
}

bool module_ana_5v5_pg(void)
{
    return s_link && s_present && module_ee_has_5v5_pg(s_id_rc, &s_id);
}

bool module_dac_io_5v(void)
{
    /* The one place for the analog module revision that moves the DAC8554's IOVDD to its AVDD
       (4.5/5 V) behind a 3.3 -> 5 V buffer, so t2/t3 drop to 10 ns and 24 MHz is always in spec.
       When that revision is fixed: add MOD_DAC_IO5V_REV_MAJOR/MINOR and a module_ee_has_dac_io_5v()
       to module_eeprom.h/.c and return s_link && s_present && module_ee_has_dac_io_5v(s_id_rc, &s_id)
       here, like module_current_in_100r() above. */
    return false;
}

bool module_dac_pinout_mismatch(void)
{
    return dac_link_mismatch(s_link, s_present, board_caps()->cn1_dac_swap,
                             module_ee_has_cn1_dac_swap(s_id_rc, &s_id));
}

const char *module_dac_pinout_digital(void) { return board_caps()->cn1_dac_swap ? "v4+" : "v3r3"; }

const char *module_dac_pinout_module(char *buf, size_t cap)
{
    if (s_id_rc == MOD_EE_OK) snprintf(buf, cap, "%u.%u", s_id.rev_major, s_id.rev_minor);
    else snprintf(buf, cap, "%s", s_id_rc == MOD_EE_BLANK   ? "not programmed"
                                 : s_id_rc == MOD_EE_NO_CHIP ? "unreadable"
                                 : module_ee_result_str(s_id_rc));
    return buf;
}

int module_id(module_id_t *id)
{
    if (id) *id = s_id;
    return s_id_rc;
}

int  module_id_reload(void) { return s_link ? ee_read_hdr() : MOD_EE_NO_CHIP; }
bool module_cal_valid(void) { return s_cal_valid; }

static int write_hdr(const module_id_t *id)
{
    uint8_t hdr[MOD_EE_HDR_LEN];
    module_ee_encode(id, hdr);
    int rc = module_eeprom_write(0, hdr, sizeof(hdr));
    (void)ee_read_hdr();
    return rc;
}

int module_id_write(uint8_t type, uint8_t rev_major, uint8_t rev_minor, const char *serial)
{
    if (!s_link) return -1;
    module_id_t id = {0};
    if (ee_read_hdr() == MOD_EE_OK) id = s_id;   /* keep the calibration fields */
    else { id.cal_len = 0; id.cal_crc = 0; }
    id.type = type;
    id.rev_major = rev_major;
    id.rev_minor = rev_minor;
    memset(id.serial, 0, sizeof(id.serial));
    strncpy(id.serial, serial ? serial : "", MOD_EE_SERIAL_LEN);
    return write_hdr(&id);
}

int module_cal_commit(uint16_t len)
{
    if (!s_link || len > MOD_EE_CAL_MAX) return -1;
    module_id_t id = {0};
    if (ee_read_hdr() == MOD_EE_OK) id = s_id;
    uint16_t crc = 0xFFFFu;
    uint8_t buf[EE_READ_CHUNK];
    for (uint16_t off = 0; off < len; off += EE_READ_CHUNK) {
        size_t left = (size_t)len - off, n = left < EE_READ_CHUNK ? left : EE_READ_CHUNK;
        if (module_eeprom_read((uint16_t)(MOD_EE_CAL_ADDR + off), buf, n) != 0) return -1;
        crc = module_ee_crc16(buf, n, crc);
    }
    id.cal_len = len;
    id.cal_crc = len ? crc : 0;
    return write_hdr(&id);
}

int module_cal_save(const uint8_t *blob, uint16_t len)
{
    if (!s_link || !s_present || len > MOD_EE_CAL_MAX || (len && !blob)) return -1;
    if (ee_read_hdr() == MOD_EE_OK && s_id.cal_len != 0 && module_cal_commit(0) != 0) return -1;
    if (len == 0) return module_cal_commit(0);
    if (module_eeprom_write(MOD_EE_CAL_ADDR, blob, len) != 0) return -1;
    if (module_cal_commit(len) != 0) return -1;
    return (s_id_rc == MOD_EE_OK && s_id.cal_len == len && s_cal_valid) ? 0 : -1;
}

int module_cal_load(uint8_t *buf, size_t cap, uint16_t *len)
{
    if (!s_link || !s_present) return -1;
    int rc = ee_read_hdr();
    if (rc == MOD_EE_BLANK) return -1;
    if (rc != MOD_EE_OK) return -2;
    if (s_id.cal_len == 0) return -1;
    if (!s_cal_valid || s_id.cal_len > cap) return -2;
    if (module_eeprom_read(MOD_EE_CAL_ADDR, buf, s_id.cal_len) != 0) return -2;
    if (module_ee_crc16(buf, s_id.cal_len, 0xFFFFu) != s_id.cal_crc) return -2;
    if (len) *len = s_id.cal_len;
    return 0;
}

