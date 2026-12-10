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
        } else if (st->kind == SQ_K_FSET_OFF) {
            if (k < 0 || st->id != (unsigned)k) goto bad;
            fs->s[k].off0 = (uint16_t)i;
        } else if (st->kind != SQ_K_CALL || k < 0) goto bad;
        fs->s[k].end = (uint16_t)(i + 1u);
    }
    if (k + 1 != (int)n) goto bad;
    for (unsigned j = 0; j < n; j++) if (fs->s[j].off0 == fs->s[j].fset) goto bad;
    for (unsigned i = 0; i < r->nsteps; i++)
        if (r->steps[i].kind == SQ_K_FSW && (r->steps[i].id >= n || r->steps[i].sec == SQ_SEC_FSET || r->steps[i].sec == SQ_SEC_SETUP)) goto bad;
    return 0;
bad:
    e->code = SEQ_E_TABLE;
    snprintf(e->msg, sizeof(e->msg), "the program's fault sets are not valid");
    snprintf(e->fix, sizeof(e->fix), "compile the sequence again");
    return e->code;
}

int seq_prep_x(seq_run_t *r, seq_err_t *e)
{
    int rc = seq_fs_prep(r, e);
    if (rc == 0 && r->cap.state) rc = seq_cap_prep(r, e);
    return rc;
}
