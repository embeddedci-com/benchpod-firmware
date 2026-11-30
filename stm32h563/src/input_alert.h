/*
 * input_alert.h — the input power monitor's ALERT on digital v4 (INA3_ALERT, PE10).
 *
 * U35 (INA226 at 0x41, I2C_ADDR_INA_POD) measures the pod's own current on +5V_IN, behind the
 * USB-C input eFuse U57.  On digital v4 its open-drain ALERT pin reaches the MCU on PE10 (R245 10k
 * to +3V3, active low).  Older boards have no such wire: the whole module is off unless
 * board_caps()->input_alert, and PE10 is never touched there.
 *
 * What it alerts on.  The INA226 alerts on one function at a time (its Mask/Enable register).
 * This firmware uses Bus Under-Voltage at INPUT_ALERT_LIMIT_MV: the USB-C input sagging below what
 * the pod's 5 V loads and the DUT's 5v supply need.  An overload of the input shows up there too:
 * U57 limits the current and +5V_IN drops.  A shunt over-voltage limit (a current threshold) would
 * miss a source that sags on its own (a weak USB port, a long thin cable), the commoner case.
 *
 * Latched.  The alert is latched (LEN): a dip shorter than the poll stays on the pin until the
 * firmware reads Mask/Enable.  That also carries a dip across an MCU-only reset (a crash, the
 * watchdog, a brown-out of the MCU the INA226 rode through): the INA226 keeps its registers, so a
 * latched alert at boot says the input was low before this boot (before_boot).  A power cut that
 * takes the INA226 down too clears its registers; status `reset` ("power-on") tells that one.
 *
 * Events.  One event is one episode: it starts when the pin is seen low and ends once the pin has
 * stayed high for INPUT_ALERT_QUIET_MS (a sustained undervoltage re-asserts the latch after every
 * conversion, ~2.2 ms, so a short high gap is the same episode).  Counted since boot, with the
 * lowest bus voltage read during them.  Reported in power_status (pod.input_alert).
 *
 * Polled from the hw worker (I2C only happens there), like target_power_poll: a GPIO read per
 * loop, I2C only while the pin is low (at most every INPUT_ALERT_READ_MS) and a configuration
 * check every INPUT_ALERT_CHECK_MS.
 */
#ifndef INPUT_ALERT_H
#define INPUT_ALERT_H

#include <stdbool.h>
#include <stdint.h>

#define INPUT_ALERT_LIMIT_MV   4500u    /* +5V_IN undervoltage threshold */
#define INPUT_ALERT_QUIET_MS   500u     /* pin high this long: the episode is over */
#define INPUT_ALERT_READ_MS    10u      /* I2C reads while the pin is low, at most this often */
#define INPUT_ALERT_CHECK_MS   10000u   /* re-check Mask/Enable (an INA226 reset clears it) */

/* INA226 registers and Mask/Enable bits (datasheet SBOS547, 7.6.1.7). */
#define INA226_REG_MASK_ENABLE 0x06u
#define INA226_REG_ALERT_LIMIT 0x07u
#define INA226_ME_SOL          0x8000u  /* shunt over-voltage */
#define INA226_ME_SUL          0x4000u  /* shunt under-voltage */
#define INA226_ME_BOL          0x2000u  /* bus over-voltage */
#define INA226_ME_BUL          0x1000u  /* bus under-voltage */
#define INA226_ME_POL          0x0800u  /* power over-limit */
#define INA226_ME_CNVR         0x0400u  /* conversion ready */
#define INA226_ME_AFF          0x0010u  /* alert function flag (read-only, cleared by the read when latched) */
#define INA226_ME_APOL         0x0002u  /* alert polarity: 0 = active low */
#define INA226_ME_LEN          0x0001u  /* latch enable */
#define INA226_ME_CONFIG_BITS  0xFC03u  /* the function, APOL and LEN bits (what we write) */
#define INA226_BUS_LSB_UV      1250u

/* The Mask/Enable value this firmware writes: bus undervoltage, active low, latched. */
#define INPUT_ALERT_MASK_ENABLE (INA226_ME_BUL | INA226_ME_LEN)

/* The Alert Limit register for a bus voltage in mV (the bus LSB, 1.25 mV).  Pure. */
static inline uint16_t input_alert_limit_reg(uint32_t mv)
{
    uint32_t r = (mv * 1000u) / INA226_BUS_LSB_UV;
    return (uint16_t)(r > 0x7FFFu ? 0x7FFFu : r);
}

/* A Mask/Enable value read at boot, before this firmware writes it: our function was set and its
   alert fired (latched) before this boot.  After a power-on the register reads 0.  Pure. */
static inline bool input_alert_boot_latched(uint16_t me)
{
    return (me & INA226_ME_BUL) && (me & INA226_ME_AFF);
}

/* Mask/Enable still holds our configuration (an INA226 power-on reset clears it).  Pure. */
static inline bool input_alert_config_ok(uint16_t me)
{
    return (me & INA226_ME_CONFIG_BITS) == INPUT_ALERT_MASK_ENABLE;
}

typedef struct {
    bool     enabled;       /* the board has the wire and U35 took the configuration */
    bool     before_boot;   /* the latch was set at boot: the input was low before this boot */
    bool     active;        /* an episode is going on */
    bool     high_seen;     /* during an episode: the pin is high since high_since */
    uint32_t events;        /* episodes since boot */
    uint32_t last_ms;       /* tick the last episode started (events > 0) */
    uint32_t start_ms;      /* tick the current (or last) episode started */
    uint32_t high_since;
    int      min_mv;        /* lowest bus voltage read during the episodes since boot, -1 none */
    int      ep_min_mv;     /* the same for the current (or last) episode */
} input_alert_t;

/* What one poll did (input_alert_step). */
typedef enum {
    INPUT_ALERT_NONE = 0,
    INPUT_ALERT_STARTED,    /* a new episode: log it */
    INPUT_ALERT_ENDED,      /* the episode is over: log its lowest voltage */
} input_alert_edge_t;

/* One poll (pure, host-tested).  pin_low: the alert is asserted now (the pin, or AFF seen in a
   Mask/Enable read); bus_mv: the bus voltage read with it, -1 when not read. */
input_alert_edge_t input_alert_step(input_alert_t *s, bool pin_low, int bus_mv, uint32_t now_ms);

/* Configure PE10 and U35 (digital v4 only; nothing on other boards).  After i2c_bus_init() and
   ina_pod_present().  Reads the latch first (before_boot). */
void input_alert_init(void);

/* The hw worker's poll (cheap when nothing happens). */
void input_alert_poll(void);

/* The state, NULL when the board has no input alert (or U35 did not answer).  RAM only. */
const input_alert_t *input_alert_get(void);

#endif /* INPUT_ALERT_H */
