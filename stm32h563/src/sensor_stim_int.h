/* sensor_stim_int.h: the stimulus program's layout, shared by its compiler (sensor_stim_cc.c, in the prog XIP
 * image on the pod) and its player and fault parser (sensor_stim.c, internal flash). */
#ifndef SENSOR_STIM_INT_H
#define SENSOR_STIM_INT_H
#include "sensor_def_int.h"

#define STP_MAGIC 0x5453u   /* "ST" */
#define STIM_POINTS_MAX 1024u

enum { SH_HOLD = 1, SH_STEP, SH_RAMP, SH_SINE, SH_SAW, SH_PULSE, SH_NOISE, SH_DATA, SH_REPEAT };

typedef struct {
    uint8_t  shape;
    uint8_t  has_start;     /* ramp start / noise mean given */
    uint8_t  interp_step;   /* data: step interpolation */
    uint8_t  pad;
    uint16_t span;          /* records this one covers, itself included */
    uint16_t items;         /* repeat: top-level items in the body */
    uint16_t points;        /* data: offset of the [t, v] pairs */
    uint16_t npoints;
    uint32_t count;         /* repeat */
    uint64_t seed;
    double   a, b, c, d;    /* shape fields (see seg_value) */
    double   dur;           /* this record's whole duration (repeat: count * body) */
    double   body_dur;      /* repeat: one pass of the body */
} st_seg_t;

typedef struct {
    uint16_t name;          /* string record: "env.temperature_c" */
    uint16_t first;         /* first segment record */
    uint16_t items;         /* top-level segments */
    uint16_t pad;
    double   dur;
} st_sig_t;

typedef struct {
    uint16_t magic, version;
    uint8_t  n_signals, n_faults, repeat, pad;
    uint32_t size;
    double   rate_hz, duration;
    uint16_t signals, faults, segs, n_segs;
} st_hdr_t;

/* the fault parser (sensor_stim.c): the compiler's faults list and sd_fault_from_json */
bool sd_stim_name_ok(const char *s, size_t n);
bool sd_stim_word_field(const sdj_t *j, uint32_t obj, const char *key, char *buf, size_t cap, uint32_t *at);
int  sd_stim_parse_fault(const sdj_t *j, uint32_t obj, sd_fault_t *f, uint32_t *bad_off, const char **why);

#endif
