/* ============================================================================
 * seq_fset.c: the fault sets' table (phase 5c), between prepare's two parts.
 *
 * Runs in the seqx image on the pod (seq_run.h SEQ_PREP_MORE), with the capture's plan. Prepare (seqp) planned the
 * sets' steps (program section 6: FSET, the actions, FSET_OFF, the restores) like safe_state's; this pass finds the
 * lists, checks the switches (FSW) name a set, and allocates the table the executor and the result use.
 * ========================================================================== */
#include "seq_run.h"

#include <stdio.h>
#include <string.h>

int seq_fs_prep(seq_run_t *r, seq_err_t *e)
{
    unsigned n = 0, first = r->nsteps;
    for (unsigned i = 0; i < r->nsteps; i++) if (r->steps[i].kind == SQ_K_FSET) { n++; if (first == r->nsteps) first = i; }
    if (!n) return 0;
    seq_fsets_t *fs = r->h.alloc(sizeof(seq_fsets_t));
    if (!fs) {
        e->code = SEQ_E_TOO_MANY_STEPS;
        snprintf(e->msg, sizeof(e->msg), "the pod is out of memory");
        return e->code;
    }
    memset(fs, 0, sizeof(*fs));
    r->fsx = fs;
    fs->n = (uint8_t)n;
    fs->safe_end = (uint16_t)first;
    int k = -1;
    for (unsigned i = first; i < r->nsteps && r->steps[i].sec == SQ_SEC_FSET; i++) {
        const seq_pstep_t *st = &r->steps[i];
        if (st->kind == SQ_K_FSET) {
            if (st->id != (unsigned)(k + 1) || st->id >= n) goto bad;
            k = st->id;
            fs->s[k].fset = fs->s[k].off0 = (uint16_t)i;
            fs->s[k].dur = (uint32_t)((uint64_t)st->dur_us * SEQ_TICKS_PER_S / 1000000u);
            fs->s[k].off_due = UINT64_MAX;
        } else if (st->kind == SQ_K_FSET_OFF) {
            if (k < 0 || st->id != (unsigned)k) goto bad;
            fs->s[k].off0 = (uint16_t)i;
        } else if (st->kind != SQ_K_CALL || k < 0) goto bad;
        fs->s[k].end = (uint16_t)(i + 1u);
    }
    if (k + 1 != (int)n) goto bad;
    fs->epoll = UINT64_MAX;
    if (r->fs_edge >= 0) {   /* the edge set's arm images */
        const seq_fset_t *f = &fs->s[r->fs_edge];
        const seq_pstep_t *fst = &r->steps[f->fset];
        for (unsigned d = 0; d < 2u; d++) {
            const unsigned ek = (fst->wedge >> (2u * d)) & 3u, la = (unsigned)(d ? fst->hi : fst->lo);
            if (!ek && !(d && f->dur)) continue;   /* duration= with no until= edge: the off image for its hard end */
            if (ek) fs->ecfg[d] = (uint8_t)((la - 1u) | (ek << 4) | 0x40u);
            const unsigned a = d ? f->off0 + 1u : f->fset + 1u, b = d ? f->end : f->off0;
            for (unsigned i = a, j = 0; i < b; i++, j++) {
                const seq_pstep_t *st = &r->steps[i];
                const seq_frame_t *fr = st->frame != SQ_NONE ? (const seq_frame_t *)(const void *)(r->pool + st->frame) : NULL;
                if (st->level != SEQ_LV_BOUNDED || !fr || !seq_hard_fits(fr) || (fr->flags & SEQ_FF_ASYNC) || fs->elen[d] + fr->len > SEQ_FRAME_MAX) continue;
                memcpy(fs->eimg[d] + fs->elen[d], fr->b, fr->len);
                fs->elen[d] = (uint8_t)(fs->elen[d] + fr->len);
                fs->ecov[d] |= (uint8_t)(1u << j);
            }
            fs->replay_ns[d] = seq_replay_ns(fs->eimg[d], fs->elen[d]);
        }
    }
    for (unsigned j = 0; j < n; j++) if (fs->s[j].off0 == fs->s[j].fset) goto bad;
    for (unsigned i = 0; i < r->nsteps; i++)
        if (r->steps[i].kind == SQ_K_FSW && (r->steps[i].id >= n || r->steps[i].sec == SQ_SEC_FSET || r->steps[i].sec == SQ_SEC_SETUP)) goto bad;
    /* a when=/until= sample may switch its set: the executor gives it room for the switch too (bench 7/9: a switch
       right before a step's window made the step late, and a hard one ran bounded) */
    for (unsigned j = 0; j < r->nmon; j++) {
        seq_mon_t *m = &r->mon[j];
        if (m->on_fail != SQ_MON_SWITCH) continue;
        const unsigned flags = r->steps[m->step].flags, s = SQ_SF_SLOT(flags);
        if (s >= n) goto bad;
        const bool on = (flags & SQ_SF_WHEN) != 0u;
        uint64_t ns = 0;
        for (unsigned i = (on ? fs->s[s].fset : fs->s[s].off0) + 1u, end = on ? fs->s[s].off0 : fs->s[s].end; i < end; i++) {
            const seq_pstep_t *st = &r->steps[i];
            ns += st->frame != SQ_NONE && st->level == SEQ_LV_BOUNDED ? (uint64_t)st->comp_ns + SEQ_GUARD_NS + SEQ_FS_POST_NS : SEQ_FS_BEST_NS;
        }
        m->sw_ns = (uint32_t)(ns > 0xFFFFFFFFu ? 0xFFFFFFFFu : ns);
    }
    return 0;
bad:
    e->code = SEQ_E_TABLE;
    snprintf(e->msg, sizeof(e->msg), "the program's fault sets are not valid");
    snprintf(e->fix, sizeof(e->fix), "compile the sequence again");
    return e->code;
}
