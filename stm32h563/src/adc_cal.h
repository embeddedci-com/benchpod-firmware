#ifndef ADC_CAL_H
#define ADC_CAL_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "adc_scale.h"
#include "cal_data.h"

/* ---- Per-pod ADC calibration ---------------------------------------------------------------
 *
 * cal_data.h holds the ADC fits (volts = a + b*count) measured on one board and compiled into
 * every pod. This is the per-pod layer on top: values a pod measures on itself with the
 * `calibrate` command and keeps in flash. A source without a stored value uses cal_data.h
 * unchanged.
 *
 * Today it holds one value: the offset of the ADC front end, measured on the `current_in` source
 * (J8, the 4-20 mA terminal). It differs per pod: +4 mV on pod .220, about 0 on .215 (2026-10-01),
 * +13 mV on benchpod-bca439 and -50 mV on benchpod-445e46 (2026-10-19, DMM-checked).
 *
 * Every ADC source shares one chain: the relays (K4, K3) only choose what enters R90, and from
 * there the 910k/82.5k divider (about /12), the OPA810 buffer (U40), the THS4551 driver (U37,
 * gain 1.5, output common mode 2.05 V) and the ADC (U36) are the same for ext, current_in, cal1
 * and cal2. The offset comes from that chain: 1 % gain resistors around the driver turn part of
 * its 2.05 V common mode into a differential offset, about 8x larger referred to the input. So
 * one offset, measured where the input is a known 0 V, corrects every source.
 *
 * J8 pin 1 goes through R81 (249 ohm; 100 ohm from module v4) to pod GND, so with nothing connected the terminal is
 * exactly 0 V and the pod needs no reference: `calibrate` reads `current_in` with J8 open and stores
 * what it reads as the offset. Every source's fit is then its cal_data.h fit with that offset
 * taken out of `a` (adc_cal_fit), and every reader uses that fit: adc_read, the capabilities
 * the server and SDK scale captures with, and the control loop's input map. Measured on
 * 445e46 against a DMM: ext and current_in exact, cal1 and cal2 within a few mV (their own
 * DAC-side stages add a little).
 *
 * Only the offset needs nothing but an open J8. The rest is the optional DMM-guided calibration
 * (embeddedci-server/docs/benchpod-dmm-calibration.md), firmware 3.9.4:
 *   - DAC: this pod's own line per output path (3v3, 5v, 12v), from two set points the pod drove
 *     and a DMM read on that output's SMA (adc_cal_dac_store). It replaces the compiled line for
 *     every DAC user through cal_data_set_pod_dac (DAC_CAL): dac_out, the calibrated generate,
 *     the DAC output limits.
 *   - ADC gain per source (cal1, cal2, ext), measured through a loopback against a DAC path that
 *     has its DMM line (adc_cal_gain_store). `current_in` is scaled with the cal1 fit and follows
 *     its gain. With offset and gain a source reads volts = g * (a + b*count - offset): 0 V stays
 *     0 V, and the gain does not depend on the offset, so either can be redone alone.
 *
 * The record holds RAW MEASUREMENTS, never a fit: the mean ADC count with J8 open (the zero), the
 * DAC codes the pod drove with what the DMM read, and the ADC counts a loopback read with the
 * voltage the DAC put in. Every fit is derived from them at boot, on top of the compiled general
 * fits (cal_data.h). So a general fit measured again in a later firmware never changes what a
 * stored value means (an offset in microvolts on the old fit did: #45 moved baea06 from +4.4 to
 * -1.1 mV), and a gain is not frozen at calibration day.
 *
 *   offset    = general cal1 fit at the zero count, taken out of every source's fit (the model
 *               of 3.9.3, so a migrated pod reads exactly as it did there)
 *   DAC line  = the line through the two (code16, DMM uV) points of the path
 *   ADC gain  = the slope of the two (count, input uV) points of the source, over the slope the
 *               source's general fit (offset removed) gives between the same counts
 *
 * Stored in its own power-loss-safe A/B store (config_store.h), sectors s116/s117
 * (0x1E8000 / 0x1EA000), carved from the top of FLASH_BLOBS, as a PAIR: every save writes the
 * version-2 or version-3 record and then a version-1 record (the offset in uV from the zero and the current
 * cal1 fit) into the other slot. Firmware 3.4.0 to 3.9.3 reads only the newest record and only
 * version 1, so a downgraded pod keeps its offset. This firmware takes the version-2 or version-3 record when
 * it is the newest or exactly one save behind the version-1 copy; a version-1 record that older
 * firmware wrote after a downgrade (or its clear) is newer than that and wins. A pod that only has
 * a version-1 record converts it at load through the fit it was measured with (adc_cal1_v1); the
 * next save writes the pair.
 * ------------------------------------------------------------------------------------------*/

#define ADC_CAL_SLOT_A_OFFSET  0x1EA000u
#define ADC_CAL_SLOT_B_OFFSET  0x1E8000u
#define ADC_CAL_RECORD_MAGIC   0x4C414341u   /* "ACAL" */
#define ADC_CAL_VERSION        3u
#define ADC_CAL_V2_SIZE 116u
#define ADC_CAL_VERSION_1      1u            /* the offset-only record, loaded for migration */

/* R81, the sense resistor from J8 pin 1 to pod GND: `current_in` reads the voltage across it.
 *
 * Up to analog module v3r4 it is 249 ohm, straight on J8.  From v4 it is 100 ohm 0.1 %, behind a
 * series diode (D23) and a 30 mA current limiter (U62, 28.5 to 31.5 mA in its datasheet), so the
 * loop sees about 4.3 V at 20 mA instead of the 7.2 V the limiter would cost with 249 ohm (both
 * calculated; no v4 module is measured yet).  The ADC taps the top of
 * R81 (after the limiter), so the drop across D23 and U62 does not enter the reading.
 *
 * K3 puts that node into the same 910k divider as the BNC input, and the divider's current comes
 * from the loop too: the loop current is V / (R81 || divider).  With 249 ohm that is 251 ppm and
 * was never counted (kept so, so old modules read exactly as before).  From v4 the conversion
 * uses R81 in parallel with the divider of the range in use: 992.5k in the normal range (101 ppm),
 * 1.82M in the low range (55 ppm). */
#define CURRENT_IN_SENSE_MOHM_249    249000u   /* module up to v3r4 */
#define CURRENT_IN_SENSE_MOHM_100    100000u   /* module v4 and later */
#define CURRENT_IN_DIV_NORMAL_OHMS   992500.0  /* R90 + R91 */
#define CURRENT_IN_DIV_LOW_OHMS     1820000.0  /* R90 + R182 (K5) */

/* Resistor tolerances put a pod's offset within tens of mV (worst case with 1 % parts is
   larger, but measured pods sit within +/-50 mV). More than this means something is driving
   the terminal. */
#define ADC_CAL_MAX_OFFSET_UV  150000

/* The measurement: 32 of the 16-sample bursts adc_read takes, spread over about 100 ms.
   It has to be the SAME burst, not one long slow capture: the front end reads lower at lower
   sample rates (measured on pod .220, J8 open: count 65535.4 at 400 kS/s, 65531.6 at
   100 kS/s, 65530.6 at 10 kS/s, about 5 mV apart), and the first samples of a burst sit
   about 1 count under the rest. An offset taken any other way is off by that much. */
#define ADC_CAL_BURST    16u
#define ADC_CAL_BURSTS   32u
#define ADC_CAL_SAMPLES  (ADC_CAL_BURST * ADC_CAL_BURSTS)
#define ADC_CAL_GAP_MS   3u

/* DMM limits. A DAC reading must lie within ADC_CAL_DAC_TOL_UV + ADC_CAL_DAC_TOL_PPM of what the
   compiled line gives at that code (measured pods: under 30 mV and 0.3 %), the two codes at least
   ADC_CAL_DAC_MIN_SPAN apart, and every gain within ADC_CAL_MAX_GAIN_PPM of the compiled one. */
#define ADC_CAL_DAC_TOL_UV      100000
#define ADC_CAL_DAC_TOL_PPM     20000
#define ADC_CAL_DAC_MIN_SPAN    16384u
#define ADC_CAL_MAX_GAIN_PPM    20000

/* DAC output paths: the DAC_CAL index (cal_data.h). */
#define ADC_CAL_DAC_PATHS  3
/* ADC sources with a gain of their own (current_in follows cal1). */
enum { ADC_CAL_SRC_CAL1 = 0, ADC_CAL_SRC_CAL2 = 1, ADC_CAL_SRC_EXT = 2, ADC_CAL_SRCS = 3 };

/* Two points a DAC line is derived from: the 16-bit codes the pod drove and what the DMM read. */
typedef struct {
    uint16_t code16[2];
    int32_t  uv[2];
} adc_cal_dac_pts_t;

/* Two points an ADC gain is derived from: the mean count the loopback read, unwrapped, in
   thousandths of a count, and the voltage the DAC put in (from its DMM line at the time). */
typedef struct {
    int32_t count_mc[2];
    int32_t uv[2];
} adc_cal_gain_pts_t;

typedef struct {
    uint8_t  zero_set;                /* 1 = zero_count_mc holds a measured zero */
    uint8_t  dac_set;                 /* bit n = dac[n] holds points (0 3v3, 1 5v, 2 12v) */
    uint8_t  gain_set;                /* bit n = gain[n] holds points (ADC_CAL_SRC_*) */
    uint8_t  low_set;                 /* 1 = gain_low holds points (was reserved, 0 before 3.9.5) */
    int32_t  zero_count_mc;           /* mean count with J8 open (0 V), unwrapped, milli-counts */
    adc_cal_dac_pts_t  dac[ADC_CAL_DAC_PATHS];
    adc_cal_gain_pts_t gain[ADC_CAL_SRCS];
    adc_cal_gain_pts_t gain_low;      /* the low range through cal1 (was reserved[0..3]) */
    uint16_t comp_hf_dc_e4;           /* ADC divider sweep: HF/DC gain x 10000, 0 = not measured
                                         (was reserved, 0 before 3.9.5). Only recorded, not applied */
    uint16_t comp_c_top_ff;           /* the same sweep's fitted top-leg capacitance, femtofarads */
    uint32_t reserved[1];             /* room for more (the 4-20 mA output, ...) */
    bipolar_curve_t bipolar; /* version 3 extension */
} adc_cal_t;

/* Version 1, as firmware 3.4.0 to 3.9.3 stored it. */
typedef struct {
    uint8_t  current_in_set;
    uint8_t  rsvd8[3];
    int32_t  current_in_offset_uv;
    uint32_t reserved[6];
} adc_cal_v1_t;

/* A second copy of the record, kept with the analog front end: the analog module's EEPROM on
   digital v3r3 (adc_cal_hw.c). Registered before adc_cal_load().
   load: 0 = a record in *out, -1 = none stored there, -2 = unreadable (corrupt, no answer).
   save: 0 / -1; rec NULL = drop the copy. */
typedef struct {
    int (*load)(adc_cal_t *out);
    int (*save)(const adc_cal_t *rec);
} adc_cal_mirror_t;
void adc_cal_set_mirror(const adc_cal_mirror_t *m);
/* adc_cal_hw.c: use the analog module's EEPROM as the mirror (module_link.h). */
void adc_cal_hw_use_module(void);

/* Where the calibration in use came from. */
typedef enum { ADC_CAL_FROM_NONE = 0, ADC_CAL_FROM_POD, ADC_CAL_FROM_MODULE } adc_cal_from_t;
adc_cal_from_t adc_cal_from(void);
const char    *adc_cal_from_str(adc_cal_from_t f);   /* "none", "pod", "module" */
/* The module copy matched the record in use at the last load or save (false without a mirror). */
bool adc_cal_mirror_ok(void);

/* Load into the active copy and put this pod's DAC lines in (cal_data_set_pod_dac). With a mirror
   (an analog module), the module's record wins: the calibration belongs to the analog front end.
   A module with no record yet gets the pod's (a pod calibrated before its module stored one).
   0 = a calibration was loaded, -1 = none stored (or one out of range, ignored as a whole). */
int adc_cal_load(void);

/* The `current_in` offset of this pod (derived from the zero count). 0 uV when it was never
   calibrated. */
bool    adc_cal_current_in_is_set(void);
int32_t adc_cal_current_in_offset_uv(void);
int32_t adc_cal_current_in_offset_mv(void);   /* rounded, for replies */

/* A compiled-in fit with this pod's offset removed, no gain (unchanged when never calibrated). */
cal_lin_t adc_cal_fit(cal_lin_t base);

/* The fit a source is scaled with on this pod: its cal_data.h fit (cal1, cal2, ext), offset
   removed and gain applied. ADC_CAL_SRC_*. */
cal_lin_t adc_cal_source_fit(int src);

/* The fit to scale `current_in` counts with on this pod: cal1's (adc_cal_source_fit). */
cal_lin_t adc_cal_current_in_fit(void);

/* The resistance a `current_in` voltage is turned into the loop current with, in milliohms:
   249000 on a module before v4 (R81 alone, as before), else 100 ohm in parallel with the ADC
   divider of the range (99990 normal, 99995 low).  Pure. */
static inline uint32_t current_in_sense_mohm(bool shunt_100r, bool low_range) {
    if (!shunt_100r) return CURRENT_IN_SENSE_MOHM_249;
    double r = CURRENT_IN_SENSE_MOHM_100 / 1000.0;
    double d = low_range ? CURRENT_IN_DIV_LOW_OHMS : CURRENT_IN_DIV_NORMAL_OHMS;
    return (uint32_t)lround(r * d / (r + d) * 1000.0);
}

/* A calibrated `current_in` reading in volts as the loop current in microamps, through
   current_in_sense_mohm: 0.996 V is 4000 uA at 249 ohm, 0.4 V is 4000 uA at 100 ohm. Integer,
   because newlib-nano's printf has no %f.  249 ohm keeps the exact expression of earlier firmware. */
static inline long current_in_ua(float volts, uint32_t sense_mohm) {
    if (sense_mohm == CURRENT_IN_SENSE_MOHM_249) return lroundf(volts * 1000000.0f / 249.0f);
    return lround((double)volts * 1e9 / (double)sense_mohm);
}

/* The zero: the mean count `current_in` read with J8 open, unwrapped, in milli-counts. */
int32_t adc_cal_zero_count_mc(void);

/* Store a reading of `current_in` taken with J8 open and scaled with ADC_CAL_CAL1 (NOT with
   adc_cal_current_in_fit): its count is the zero. NULL = stored, else why it was refused (not
   settled, or outside +/-ADC_CAL_MAX_OFFSET_UV). A refusal keeps the old calibration. */
const char *adc_cal_current_in_store(const adc_reading_t *rd);

/* ---- DMM parts ---- */

/* This pod's DMM line for a DAC path, and whether it has one. */
bool      adc_cal_dac_is_set(int path);
cal_lin_t adc_cal_dac_line(int path);

/* Store this pod's line for `path` (0 3v3, 1 5v, 2 12v) from two points: the 16-bit code the pod
   drove and what the DMM read, in microvolts. NULL = stored and in use, else why it was refused. */
const char *adc_cal_bipolar_store(const bipolar_curve_t *p);
const char *adc_cal_dac_store(int path, uint16_t code1, int32_t uv1, uint16_t code2, int32_t uv2);

/* A source's gain correction, and whether it was measured. */
bool  adc_cal_gain_is_set(int src);
float adc_cal_gain(int src);

/* The DAC path that drives a source's loopback (cal1: 5v, cal2 and ext: 12v), and its two set
   points in volts. */
int   adc_cal_gain_path(int src);
float adc_cal_gain_point(int src, int i);

/* NULL when a gain measurement of `src` may run: the offset is calibrated and the driving path
   has its DMM line. Else why not. */
const char *adc_cal_gain_ready(int src);

/* A gain measurement: what the DAC put out at the two set points (v, volts, from its DMM line)
   and the mean count the ADC read there (count, unwrapped). adc_cal_gain_store fills the rest. */
typedef struct {
    float v[2];
    float count[2];
    float r[2];          /* what the source read before the gain (general fit, offset removed) */
    float gain;
    float residual_v;    /* what is left at the set points after the gain, mean, volts */
} adc_cal_gain_meas_t;

/* Store a measurement's points and use the gain they give. NULL = stored, else why it was refused. */
const char *adc_cal_gain_store(int src, adc_cal_gain_meas_t *m);

/* The ADC input divider's frequency response on this pod, from adc_comp_sweep.py on the host.
   Recorded for reference: nothing scales a reading with it. A stored value outside the limits
   reads as not measured and never affects the rest of the calibration. */
#define ADC_CAL_COMP_HF_DC_MIN_E4  5000
#define ADC_CAL_COMP_HF_DC_MAX_E4  15000
#define ADC_CAL_COMP_C_TOP_MIN_FF  1000
#define ADC_CAL_COMP_C_TOP_MAX_FF  65000
bool     adc_cal_comp_is_set(void);
uint16_t adc_cal_comp_hf_dc_e4(void);
uint16_t adc_cal_comp_c_top_ff(void);
/* Store a sweep's result. NULL = stored, else why it was refused. */
const char *adc_cal_comp_store(long hf_dc_e4, long c_top_ff);

/* ---- The ADC low range (analog module v3r4, i2c_bus.h adc_range_t) ----
 *
 * The low range reads volts = ratio * g_low * (the normal fit of the source), where ratio is the
 * revision's (cal_adc_low_ratio) and g_low this pod's low-range gain.  The offset needs nothing
 * new: it arises after the divider, so the zero count measured on the normal range is the zero
 * of the low range too, and taking it out of the normal fit takes it out of the low one.  g_low
 * corrects the divider's resistor tolerances.  K5 swaps the same leg for every source, so one
 * gain, measured through the cal1 loopback (the 5 V output at 1 V and 4 V, inside the low
 * range's +-5.46 V), serves ext, cal1 and current_in.  Its points sit in gain_low and it is
 * derived, like the others, against the cal1 fit in use (its own gain included). */
#define ADC_CAL_MAX_LOW_GAIN_PPM  50000   /* four 1 % resistors */

/* The fit a source is scaled with on this pod in a range: adc_cal_source_fit for the normal
   range, times ratio and the low-range gain for the low one.  range: 0 normal, 1 low. */
cal_lin_t adc_cal_range_fit(int src, int range);
bool      adc_cal_low_gain_is_set(void);
float     adc_cal_low_gain(void);
/* Store a low-range measurement through cal1 (adc_cal_measure_gain with low set).  Needs what a
   cal1 gain needs (adc_cal_gain_ready).  NULL = stored, else why it was refused. */
const char *adc_cal_low_gain_store(adc_cal_gain_meas_t *m);

/* The input full scale of a fit in millivolts: half the 16-bit circle, |b| * 32768. */
long adc_cal_fullscale_mv(cal_lin_t fit);

/* The range self-test (`adc_range` test): the cal1 loopback at ADC_RANGE_TEST_V, read in both
   ranges.  A point passes when the two readings agree within ADC_RANGE_TEST_TOL_PPM of the set
   point plus ADC_RANGE_TEST_TOL_MV (an uncalibrated low range is within a few %; a K5 that does
   not move reads 6x off), and both are within that of the set point.  Pure. */
#define ADC_RANGE_TEST_POINTS  2
#define ADC_RANGE_TEST_TOL_PPM 50000
#define ADC_RANGE_TEST_TOL_MV  30
extern const float ADC_RANGE_TEST_V[ADC_RANGE_TEST_POINTS];   /* 1.0 V and 3.5 V: under 4 V */
bool adc_range_test_point_ok(float set_v, float normal_v, float low_v);

/* Names for replies and requests: "3v3"/"5v"/"12v" and "cal1"/"cal2"/"ext" (-1 = unknown). */
const char *adc_cal_src_name(int src);
int         adc_cal_src_index(const char *name);

/* Remove the per-pod calibration (flash and active copy), or one part of it: "offset", "dac"
   or "adc" (the gains, the low range's included) (NULL = all). 0 on success, -1 failed, -2 unknown part,
   -3 module save failed, -4 legacy offset backup failed after saving. */
int adc_cal_clear(void);
int adc_cal_clear_part(const char *part);

/* Hardware (adc_cal_hw.c, not in the host tests): route `current_in`, let it settle and take the
   bursts, scaled with ADC_CAL_CAL1. 0 = *out filled (check out->valid), -1 = route failed,
   -2 = capture failed. Needs the iCE40 up; the caller owns the ADC. */
int adc_cal_measure_current_in(adc_reading_t *out);

/* Hardware: drive the source's two set points through its loopback and fill m->v and m->count.
   low: in the low range (cal1 only; -1 otherwise or without K5).
   0 = done, -1 = route or DAC failed, -2 = capture failed, -3 = a burst was not settled
   (*span_out = its span). Leaves the outputs off and the range normal. The caller owns the ADC. */
int adc_cal_measure_gain(int src, bool low, adc_cal_gain_meas_t *m, uint32_t *span_out);

/* Hardware: the range self-test.  For each ADC_RANGE_TEST_V point, drive it on the 5 V output
   into cal1 and read it in the normal range (normal_v) and the low range (low_v), each with its
   fit (adc_cal_range_fit).  Same return codes as adc_cal_measure_gain; leaves the outputs off and
   the range normal. */
typedef struct { float set_v, normal_v, low_v; bool ok; } adc_range_test_pt_t;
int adc_range_selftest(adc_range_test_pt_t pts[ADC_RANGE_TEST_POINTS], uint32_t *span_out);

#endif /* ADC_CAL_H */
