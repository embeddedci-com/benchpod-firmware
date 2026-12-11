/* seq_fm_text.h: what the result (seqx) and a timeline's ops (seqt) both need, included once per image: seq_result.c
   and seq_fm_t.c (renamed by SEQ_EVAL_T in seq_run.h, seq_tl.h). seq_fm_text, seq_fault_text, seq_tl_polled. Not a
   header for callers (seq_run.h and seq_tl.h declare them). */
/* The executor's own fault texts (fault_id), written here, in the XIP image: the plain ones ("" for the others). */
const char *seq_fm_text(unsigned id)
{
    static const char *const k[] = {
        [SEQ_FM_REFUSED] = "the command was refused",
        [SEQ_FM_NO_VALUE] = "the reply has no value",
        [SEQ_FM_CHECK_EVAL] = "a check could not be evaluated",
        [SEQ_FM_PIN_TABLE] = "the pin table refused the step after its write",
        [SEQ_FM_I2C_LATE] = "the I2C transfer did not end in time",
        [SEQ_FM_I2C_FAIL] = "the I2C transfer failed (no acknowledge or a bus error)",
        [SEQ_FM_MARK] = "mark_steps: the FPGA write timed out",
        [SEQ_FM_ABORTED] = "aborted",
        [SEQ_FM_TIMEOUT] = "the run exceeded its timeout",
        [SEQ_FM_START_LATCH] = "start_on: the FPGA's edge latch could not be set",
        [SEQ_FM_TRIGGER] = "trigger_out: the FPGA write timed out",
        [SEQ_FM_WAIT_LATCH] = "bp.wait_for: the FPGA's edge latch could not be set",
        [SEQ_FM_ENGINE] = "the step's engine was not ready at its time (the ADC busy, or the bus session gone)",
        [SEQ_FM_FPGA] = "the FPGA write timed out",
        [SEQ_FM_CAN] = "the CAN frame was refused at the step's time (CAN not started, bus off, TX FIFO full or an invalid frame)",
        [SEQ_FM_I2C_BUSY] = "the I2C bus was not free at the step's time",
        [SEQ_FM_BRANCH_EVAL] = "a condition could not be evaluated",
        [SEQ_FM_DEADLINE] = "the deadline ran out",
        [SEQ_FM_WAIT_POLL] = "bp.wait_for: the condition was not met within its timeout",
        [SEQ_FM_SET_EVAL] = "an assignment's value could not be evaluated (a name not assigned on this path, or a failed read)",
        [SEQ_FM_UART_ARM] = "bp.uart.wait_for: the UART could not be armed (a UART session took it)",
        [SEQ_FM_UART_READ] = "bp.uart.wait_for: reading the UART failed",
        [SEQ_FM_UART_TIMEOUT] = "bp.uart.wait_for: the bytes did not come within the timeout",
        [SEQ_FM_CAN_ARM] = "bp.can.wait_for: CAN is not started (bp.can.start before the wait)",
        [SEQ_FM_CAN_TIMEOUT] = "bp.can.wait_for: the frame did not come within the timeout",
        [SEQ_FM_ARG_EVAL] = "an argument could not be evaluated (a name not assigned on this path, or a failed read)",
        [SEQ_FM_MONITOR] = "a monitor's condition was not met",
        [SEQ_FM_LINK_CLOSED] = "the run's connection closed",
        [SEQ_FM_LINK_TIMEOUT] = "no command came on the run's connection within link_timeout_ms",
        [SEQ_FM_MAX_DURATION] = "an output was held past its max_duration",
        [SEQ_FM_MAX_MISSES] = "more timing misses than max_misses",
        [SEQ_FM_CAP_TRIGGER] = "bp.capture: the trigger's edge did not come within its timeout (require_trigger=True)",
        [SEQ_FM_CAP_LATCH] = "bp.capture: the FPGA's edge latch could not be set for the trigger",
    };
    return id < sizeof(k) / sizeof(k[0]) && k[id] ? k[id] : "";
}


static const char *fm_str_at(const seq_run_t *r, uint16_t off) { return off == SQ_NONE ? "" : (const char *)r->prog + off + 4; }

/* The fault's text: the executor's own (fault_id) or its fault_msg. */
const char *seq_fault_text(const seq_run_t *r, char *m, size_t cap)
{
    const unsigned id = r->fault_id;
    const bool start = id == SEQ_FM_START_STATUS || id == SEQ_FM_START_EDGE;
    const seq_pstep_t *st = r->fault_step < r->nsteps ? &r->steps[r->fault_step] : NULL;
    if (id == SEQ_FM_NONE || id > SEQ_FM_LAST) return r->fault_msg;
    if (seq_fm_text(id)[0]) snprintf(m, cap, "%s", seq_fm_text(id));
    else if (id == SEQ_FM_WAIT_STATUS || id == SEQ_FM_START_STATUS)
        snprintf(m, cap, "%s: the FPGA's edge latch did not answer", start ? "start_on" : "bp.wait_for");
    else if (!start && !st) m[0] = '\0';
    else if (id == SEQ_FM_CHECK) snprintf(m, cap, "check failed: %s", fm_str_at(r, st->id));
    else if (id == SEQ_FM_FAIL) snprintf(m, cap, "%s", fm_str_at(r, st->id));
    else if (id == SEQ_FM_WAIT_DRIVES) snprintf(m, cap, "bp.wait_for: the pod drives LA%d (a step before made it an output)", st->pin);
    else {
        const uint8_t ed = start ? r->start_edge : st->wedge;
        snprintf(m, cap, "%s: no %s edge on LA%d within %lu us", start ? "start_on" : "bp.wait_for",
                 ed == SEQ_EDGE_FALLING ? "falling" : ed == SEQ_EDGE_EITHER ? "rising or falling" : "rising",
                 start ? r->start_la : st->pin, (unsigned long)(start ? r->start_to_us : st->dur_us));
    }
    return m;
}

/* Did the run's first fault go out through tl_poll (an item's, a monitor's, a task step's)? Then the result leaves it
   out. Its two users: the result (seqx) and guard_faults (seqt). */
bool seq_tl_polled(const seq_run_t *r)
{
    const unsigned i = r->fault_step;
    if (r->aborted || r->timed_out || r->trip == SEQ_TRIP_MAX_MISSES || r->fcat == SEQ_FC_CONNECTION || r->fcat == SEQ_FC_MAX_DURATION) return false;
    if (i >= r->tl->base || r->fcat == SEQ_FC_MONITOR) return true;
    for (unsigned k = 0; r->tk && k < r->tk->ntask; k++)
        if (i > r->tk->task_step[k] && i <= r->tk->end_step[k]) return true;
    return false;
}
