/* seq_sim.h: the fake pod behind seq_simulate (seq_sim.c). Host-side only (the WASM engine and the host tests):
 * nothing here goes into the pod's images. */
#ifndef SEQ_SIM_H
#define SEQ_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "seq_run.h"

/* Why a simulated run stopped on its own (not a fault of the program): an input the program needs is missing. */
enum { SEQSIM_OK = 0, SEQSIM_NO_PIN, SEQSIM_NO_SOURCE, SEQSIM_NO_EDGE_PIN, SEQSIM_NO_UART, SEQSIM_NO_CAN, SEQSIM_TOO_LONG };
typedef struct {
    int      kind;        /* SEQSIM_* */
    char     name[24];    /* the pin ("LA4") or the source ("ext") */
    int      step;        /* the program's step index, -1 unknown */
    uint16_t line;
} seqsim_err_t;

/* Forget everything and read the scripted world (the stimulus text, see seq_sim.c). 0, or -1 with `msg` for a
   malformed line. */
int seqsim_load(const char *stim, size_t n, char *msg, size_t cap);
/* The hooks of a simulated pod. The seq_run_t is bound after prepare (and before the run), unbound after it. */
const seq_hooks_t *seqsim_hooks(void);
void seqsim_bind(const seq_run_t *r);
const seqsim_err_t *seqsim_error(void);
/* The run's wiring text for prepare (seq_opts_t.wiring). */
char *seqsim_wiring_buf(size_t *cap);

#endif
