/* seq_fm_text.h: seq_fm_text, the executor's fault texts, included once per image that writes them: seq_result.c (seqx)
   and seq_fm_t.c (seqt, renamed by SEQ_EVAL_T in seq_run.h). Not a header for callers (seq_run.h declares it). */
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
    };
    return id < sizeof(k) / sizeof(k[0]) && k[id] ? k[id] : "";
}

