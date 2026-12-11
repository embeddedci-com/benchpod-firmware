/* seq_prep_int.h: helpers the planner's two parts share (seq_prep.c in the seqp image, seq_prep_end.c in seqx). Each
 * image has its own copy: one W25Q image never calls into another (xip_image.h). */
#ifndef SEQ_PREP_INT_H
#define SEQ_PREP_INT_H

#include "seq_run.h"
#include "seq_split.h"

#include <stdio.h>
#include <string.h>

static inline int perr(seq_err_t *e, int code, const seq_pstep_t *st, int step, const char *m1, const char *m2, const char *m3,
                const char *fix)
{
    if (e->code) return code;
    e->code = code;
    e->step = (int16_t)step;
    if (st) { e->line = st->line; e->col = st->col; }
    snprintf(e->msg, sizeof(e->msg), "%s%s%s", m1 ? m1 : "", m2 ? m2 : "", m3 ? m3 : "");
    snprintf(e->fix, sizeof(e->fix), "%s", fix ? fix : "");
    return code;
}

static inline const char *str_at(const seq_run_t *r, uint16_t off) { return off == SQ_NONE ? "" : (const char *)r->prog + off + 4; }

static inline void req_verb(const seq_run_t *r, const seq_pstep_t *st, char *out, size_t cap)
{
    const char *v = r->pool + st->req_off + 8;   /* the request begins {"cmd":"<verb>" */
    size_t n = 0;
    while (v[n] && v[n] != '"' && n + 1u < cap) { out[n] = v[n]; n++; }
    out[n] = '\0';
}

/* The schedulability check over a section: bounded FPGA windows may not overlap, nor two step trains;
   a masked window stays under SEQ_WINDOW_MAX_NS. Step -1 is the trigger_out pulse. */
static inline int conflict(seq_run_t *r, seq_err_t *e, int i, int j, unsigned res, const char *detail)
{
    if (r->opts.allow_overlap && i >= 0 && i != j) {
        if (r->steps[i].conflict < 0) r->steps[i].conflict = (int16_t)j;
        return 0;
    }
    const seq_pstep_t *st = i >= 0 ? &r->steps[i] : NULL;
    perr(e, SEQ_E_SCHEDULE, st, i, detail, NULL, NULL, "leave more time between them, use another resource, or allow_overlap=True");
    e->other = (int16_t)j;
    e->res = (uint8_t)res;
    snprintf(e->bp, sizeof(e->bp), "%.11s", seq_res_name(res));   /* the resource's name, for the error's args */
    return e->code;
}

/* SEQ_NS_PER_TICK is exact (4): ticks * 1e9 would pass 2^64 after 73.8 s */
static inline int64_t ns_of(uint64_t ticks) { return (int64_t)(ticks * SEQ_NS_PER_TICK); }

/* The pre-window work of a bounded step (SEQ_FF_PRE), in ns; 0 for other steps. */
static inline int64_t pre_ns(const seq_run_t *r, const seq_pstep_t *st)
{
    if (st->level != SEQ_LV_BOUNDED || st->frame == SQ_NONE) return 0;
    const seq_frame_t *f = (const seq_frame_t *)(const void *)(r->pool + st->frame);
    return !(f->flags & SEQ_FF_PRE) ? 0 : f->res == SEQ_RES_ADC ? (int64_t)SEQ_PRE_ADC_NS : (int64_t)SEQ_PRE_BUS_NS;
}


/* A wait's detection and reaction after its time. A UART or CAN wait's time is when the executor saw the bytes (no
   edge before it to catch up with, slow polls or not): the executor's few us, then the fast reaction. */
static inline int64_t wait_det(const seq_pstep_t *st, uint32_t bit_ns)
{
    return st->wedge >= SEQ_EDGE_UART ? (int64_t)SEQ_WAIT_CPU_NS : (int64_t)seq_wait_detect_ns(st->dur_us, bit_ns);
}

/* A for loop over a range known to be non-empty: its entry is no decision (it never jumps), so the first iteration is
   planned like straight-line code, as its unrolled form. */
static inline bool loop_enters(const seq_pstep_t *st)
{
    return st->kind == SQ_K_LOOP && !(st->flags & SQ_SF_WHILE) && (st->inc > 0 ? st->lo < st->hi : st->lo > st->hi);
}

/* The cursor of a step: 0 the body, k task k, -1 none (setup, finally, safe_state; a monitor's read: -2) */
static inline int lane_of(const seq_pstep_t *st)
{
    return st->sec == SQ_SEC_BODY ? 0 : st->sec >= SEQ_SEC_T0 ? (int)(st->sec - SEQ_SEC_T0) + 1 : st->sec == SQ_SEC_MON ? -2 : -1;
}

static inline void lane_name(const seq_run_t *r, int l, char *out, size_t cap)
{
    const uint16_t nm = l > 0 ? r->steps[r->tk->task_step[l - 1]].expr : SQ_NONE;
    if (l <= 0) snprintf(out, cap, "body");
    else if (nm != SQ_NONE) snprintf(out, cap, "%s", str_at(r, nm));
    else snprintf(out, cap, "task %d", l);
}

#endif
