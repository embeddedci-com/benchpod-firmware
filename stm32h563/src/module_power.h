#ifndef MODULE_POWER_H
#define MODULE_POWER_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * module_power: the order in which the analog module's power goes off and on (host tests:
 * test_module_power.c).  module_link.c owns the one instance and the real operations.
 *
 * With the module's 5 V off, a line the pod drives high feeds the module's 3.3 V rail through its
 * input clamps.  So the FPGA's six lines into it (DAC SCLK, DIN, SYNC; ADC SCLK, SDI, CNVST) and
 * the module's I2C lines are low the whole time it is off:
 *
 *   off: check that the FPGA can do it (nothing is touched if it cannot)
 *        -> DAC and +-14 V off (the I2C still works) -> block every use of the module
 *        -> FPGA lines low, read back -> SCL and SDA held low -> 5 V off
 *   on:  finish the 100 ms off interval -> 5 V on -> settle -> SCL, then SDA released (an I2C stop), I2C set up again
 *        -> check U58 and PG when fitted -> FPGA lines active, read back -> unblock -> set the module up as at boot
 *        -> wait until the ADC has calibrated itself (the hw worker is busy until then, so
 *           nothing reads it earlier)
 *
 * An FPGA that does not confirm "low" leaves the module on, and the DAC outputs parked.
 * The iCE40 loses the setting with every load, so it is set again after each one
 * (module_power_reloaded), and the poll reads it back once a second: an FPGA that restarted by
 * itself is caught there.  Through v76 the lines can be active during that gap.
 *
 * ADC_SDO bias is static. Legacy configurations retain the internal pull-up
 * (11 to 128 uA). Revision 4.1 selects external bias before allowing power-off.
 * Runs on the hw worker only, like everything that uses the FPGA and the module.
 * ==========================================================================*/

typedef enum {
    MODULE_POWER_OK = 0,
    MODULE_POWER_ERR_LINK     = -1,   /* not a two-board pod */
    MODULE_POWER_ERR_U58      = -2,   /* on, but U58 does not answer */
    MODULE_POWER_ERR_GATEWARE = -3,   /* off refused: the gateware is too old; nothing changed */
    MODULE_POWER_ERR_FPGA     = -4,   /* off refused: the FPGA does not answer; nothing changed */
    MODULE_POWER_ERR_NOT_LOW  = -5,   /* off refused: the FPGA did not confirm; still on, DAC parked */
    MODULE_POWER_ERR_NOT_UP   = -6,   /* on, but the FPGA lines did not come back: still blocked,
                                         switching it on again tries once more */
} module_power_rc_t;

typedef struct {
    bool (*rail_is_on)(void);
    void (*rail)(bool on);
    /* MODULE_POWER_OK, ERR_GATEWARE or ERR_FPGA, from a live read of the FPGA. */
    module_power_rc_t (*lines_supported)(void);
    /* Set the FPGA's lines low or active and read it back.  0 = confirmed.  Active on a gateware
       without the setting is confirmed by the FPGA answering. */
    int  (*lines_low)(bool low);
    void (*i2c_low)(bool low);        /* hold SCL and SDA low; false = release and set up the bus */
    void (*analog_off)(void);         /* DAC stopped, +-14 V off */
    void (*analog_parked)(void);      /* after a refused off: DAC parked, +-14 V on, as at boot */
    module_power_rc_t (*analog_on)(void);   /* the module set up as at boot: OK or ERR_U58 */
    void (*settle)(void);             /* the module's rails after its 5 V comes on */
    void (*adc_ready)(void);          /* wait out the ADC's power-up self-calibration */
    void (*lines_lost)(bool lost);    /* log: the FPGA does not hold the lines low / does again */
    uint64_t (*now_us)(void);
    void (*sleep_min_ms)(uint32_t ms);
    bool (*interface_ready)(void);   /* I2C up, FPGA still parked */
} module_power_ops_t;

typedef struct {
    bool     blocked;    /* nothing may use the module (module_is_off) */
    bool     lines_ok;   /* off: the FPGA confirmed "low" at the last read */
    uint32_t next_ms;    /* the next poll */
    uint64_t off_us;     /* rail cut time, valid while blocked with the rail off */
} module_power_t;

#define MODULE_POWER_POLL_MS 1000u

module_power_rc_t module_power_seq_off(module_power_t *m, const module_power_ops_t *ops);
module_power_rc_t module_power_seq_on(module_power_t *m, const module_power_ops_t *ops);

/* The iCE40 was configured again (also a failed try): set the lines low again if the module is off.
   Call before anything else uses the FPGA. */
void module_power_reloaded(module_power_t *m, const module_power_ops_t *ops);

/* Read the setting back once a second while off, and set it again when it is lost.  fpga_free:
   nothing else uses the FPGA now. */
void module_power_poll(module_power_t *m, const module_power_ops_t *ops, uint32_t now_ms, bool fpga_free);

#endif /* MODULE_POWER_H */
