/*
 * cal_data.h — baked-in calibration, one set per board revision.  Linear: value = a + b*x.
 *
 * Each set was measured on ONE board of that revision against an HP 34401A, and every pod of
 * the revision uses it.  cal_data_use() picks the set at boot from the revision strap
 * (board_caps()->cal_set); DAC_CAL / ADC_CAL_* below then read the selected set, so callers do not care
 * which revision they run on.
 *
 * Source of truth / re-runnable: benchpod-firmware/calibration/ ({dac_cal,adc_cal}.json for v2,
 * rev3/ for rev3).  Regenerate there and update the tables in cal_data.c.
 */
#ifndef CAL_DATA_H
#define CAL_DATA_H

#include <stdint.h>

#include "board_caps.h"   /* board_cal_set_t */

typedef struct { float a, b; } cal_lin_t;

typedef struct {
    /* DAC output paths, indexed by dacmux CTRL1 sel: 0=3V3, 1=5V, 2=12V(bipolar).
     * volts = a + b*code ; to command a voltage: code = (volts - a) / b.
     * (The 12V path is differential and also needs CTRL2 -> TO_ADC's VMID.) */
    cal_lin_t dac[3];

    /* ADC calibration — volts = a + b*count, one linear fit per ADC source.  Every
     * source shares the same OPA810 + THS4551 front end, so the coefficients agree
     * to about 0.2%.  The BIPOLAR sources (cal2, ext) WRAP at the 16-bit top for negative
     * inputs — unwrap the count first:  count_uw = count + 65536 when count < 32768.
     *
     * IMPORTANT: the front-SMA input is high-Z (~1 MOhm series via R90) but is NOT
     * attenuated relative to the internal cal node.  The front-end ÷12 is common to
     * every path and is already absorbed into these fits, so do NOT apply an extra
     * divider to `ext` readings.  (An earlier ADC_FRONT_SMA_DIV did, and was wrong —
     * a ±12 V DAC→SMA loopback proved `ext` tracks the cal node 1:1.) */
    cal_lin_t adc_cal1;   /* 5V loop; no wrap over 0..5V */
    cal_lin_t adc_cal2;   /* ±12V diff loop; wraps */
    cal_lin_t adc_ext;    /* front SMA; wraps (ref: DAC 12V) */

    /* 4-20 mA output (J9, current_out.h): microamps = a + b*code for the 16-bit DAC code.
     * The line holds above the output floor: the DAC buffer cannot go below a few mV, so the
     * lowest codes all give current_out_floor_ua.  0 = no floor, the line holds down to code 0
     * (then `a` is the live zero). */
    cal_lin_t current_out;
    float     current_out_floor_ua;

    /* The cal1 fit a version-1 per-pod record (adc_cal.h, firmware 3.4.0 to 3.9.3) was measured
     * with. Those records hold an offset in microvolts on this fit, not the raw count, so it is
     * kept here as it was even when adc_cal1 is measured again: the record converts exactly. */
    cal_lin_t adc_cal1_v1;

    /* The ADC low range (analog module v3r4, relay K5, i2c_bus.h): what the low range reads per
     * volt the normal range reads at the same count, the same for every source (K5 only swaps
     * the divider's bottom leg; the offset arises after it, so it stays in counts).  0 = the
     * nominal ADC_LOW_RANGE_RATIO_NOMINAL. */
    float adc_low_ratio;
} cal_set_t;

/* The low range's ratio from the resistors: (82.5k / (910k + 82.5k)) / (910k / (910k + 910k)).
   Replace with a measured adc_low_ratio once a v3r4 module has been swept (adc16_sweep.py --range
   low); until then each pod's `calibrate` low-range gain corrects the resistor tolerances. */
#define ADC_LOW_RANGE_RATIO_NOMINAL (82.5f / 992.5f / 0.5f)
float cal_adc_low_ratio(void);

/* Use a calibration set (board_caps()->cal_set).  Call once at boot, right after board_rev_init()
   and before anything converts a voltage.  Until then the v2 set is active. */
void cal_data_use(board_cal_set_t set);

/* The set of a board revision: cal_data_use(board_caps_for_rev(board_rev).cal_set), where the
   revision-to-set mapping lives (v3 and v4 -> rev3, v3r2 -> v3r2, anything else -> v2).  For host
   tests. */
void cal_data_select(int board_rev);

/* The active set.  A plain RAM read, safe from any task. */
const cal_set_t *cal_data(void);

/* The DAC output lines every DAC user converts with (DAC_CAL): the revision's compiled ones, with
   this pod's own DMM-measured line in place of any path that has one (adc_cal.h, set at boot and
   on every `calibrate` that changes them).  Two tables and a pointer swap, so a reader on another
   task never sees half a line. */
typedef struct {
    int32_t uv[5];
    uint16_t code[5];
    uint16_t count;  /* 0 or 5 */
} bipolar_curve_t;

void cal_data_set_dac_map(const cal_lin_t pod[3], uint8_t mask, const bipolar_curve_t *curve);
const bipolar_curve_t *dac_bipolar_curve(void);
double dac_code_exact(int path, double volts);
double dac_volts_exact(int path, double code);
const cal_lin_t *cal_dac_active(void);

/* Put this pod's lines in: bit n of `mask` set = path n uses pod[n], else the compiled line.
   mask 0 (or pod NULL) = the compiled lines.  Call after cal_data_select(). */
void cal_data_set_pod_dac(const cal_lin_t pod[3], uint8_t mask);

#define DAC_CAL           (cal_dac_active())
#define DAC_CAL_COMPILED  (cal_data()->dac)
#define ADC_CAL_CAL1  (cal_data()->adc_cal1)
#define ADC_CAL_CAL2  (cal_data()->adc_cal2)
#define ADC_CAL_EXT   (cal_data()->adc_ext)
#define CURRENT_OUT_CAL (cal_data()->current_out)
#define CURRENT_OUT_CAL_FLOOR_UA (cal_data()->current_out_floor_ua)

/* The DAC output paths at the DAC8551's full 16 bits.  `dac[]` is fitted on 8-bit codes, which
   drive the DAC in its high byte, so a 16-bit code is code8 * 256 on the same line:
   volts = a + b * code16 / 256.  `path` is the dac[] index (0 = 3v3, 1 = 5v, 2 = 12v). */
uint16_t dac_code16_for_volts(int path, float volts);   /* nearest code, clamped to 0..65535 */
float    dac_volts_for_code16(int path, uint16_t code);

#endif /* CAL_DATA_H */
