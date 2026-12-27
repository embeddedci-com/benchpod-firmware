#include "dac_rearm.h"

int dac_rearm_quiesce(const dac_rearm_ops_t *ops, bool force, bool cotrig_pending) {
    uint8_t st = 0;
    if (!force) {
        for (unsigned i = 0; i < DAC_REARM_STATUS_TRIES; i++)
            if (ops->status_read(&st) == 0) {
                if (!(st & DAC_REARM_STATUS_DAC_RUN)) return 0;   /* nothing running: no stop, no extra bus time */
                break;
            }
        /* Never readable: it may be running, so stop it and find out below. */
    }
    for (unsigned i = 0; i < DAC_REARM_STOP_TRIES; i++)
        if (ops->stop() == 0) break;
    int rc = -1;
    for (unsigned i = 0; i < DAC_REARM_MAX_POLLS; i++) {
        if (ops->status_read(&st) == 0 && !(st & DAC_REARM_STATUS_DAC_RUN)) { rc = 0; break; }
    }
    /* STOP_DAC cancelled it. Not after a failure: the caller starts nothing, and a co-trigger left
       staged would start the old waveform at the next capture. */
    if (rc == 0 && cotrig_pending && !ops->arm_cotrig()) rc = -1;
    return rc;
}
