/* seq_pod.h: the pod's side of split sequence steps (phase 2).
 *
 *   seq_split_pod.c (the seqp image, before t0): seq_hooks_t.split_prep and .split_session, installed by
 *     xip_seq_mod.c around prepare.
 *   command_handler_sequence.c (internal flash, during the run): mask, unmask, split_exec, split_post.
 *   signal_engine.c: fpga_seq_write, the frames written with direct register access. */
#ifndef SEQ_POD_H
#define SEQ_POD_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "seq_split.h"

int  seq_pod_split_prep(void *ctx, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t cc,
                        char *why, size_t wc);
void seq_pod_split_session(void *ctx, bool begin);
/* The seqx image's copy (seq_split_pod_x.c): a timeline's items, and its plan around a push (seq_tl.h). */
struct seq_tl;
int  seq_pod_split_prep_x(void *ctx, const char *json, uint8_t sec, uint64_t t, seq_frame_t *f, char *code, size_t cc,
                          char *why, size_t wc);
void seq_pod_tl_plan(struct seq_tl *tl, int op);
/* seq_hooks_t.pin_before (prepare only): an LA pin's state when prepare began (max_duration's default). */
int  seq_pod_pin_before(void *ctx, unsigned la);
/* A wiring name from the pod's default profile (seq_pod_wire.c, the seqp image): seq_hooks_t.wire_profile. */
int  seq_pod_wire(const char *name, char *out, size_t cap);
/* The post operations of a frame (SEQ_PO_*): what the handler records after its write. 0, or <0 with why
   (the pin table refused: the wire is put back to what the table says). */
int  seq_pod_post(const seq_frame_t *f, double *value, char *why, size_t wc);
/* SEQ_FF_READ: the 14 pins' levels the last read frame got (bit la - 1), split_exec's to the post. */
extern volatile uint16_t seq_pod_levels;
/* SEQ_FF_PRE: an adc_read's capture armed before its window (0, -1 the ADC is busy); undo releases it. */
int  seq_pod_pre(const seq_frame_t *f, bool undo);

/* SPI frames [n][bytes]... to the FPGA, chip select toggled per frame, interrupts expected masked: direct
   register writes, every wait bounded on TIM5 (the sequence clock, running during a run). 0, or -1 when a
   frame did not finish in time (the transfer is stopped, chip select released). */
int  fpga_seq_write(const uint8_t *b, unsigned len);
#ifndef BENCHPOD_RELEASE
/* Development builds: TIM5 at fpga_seq_write's entry, at CSTART and when it saw EOT (the last frame). */
extern volatile uint32_t fpga_seq_w_stamp[3];
#endif
/* The SPI1 divider of the FPGA link now (64 or 128). */
unsigned fpga_link_div(void);

/* Hard timing (gateware v70): the apply pulse on PF15 (signal_engine.c). init: PF15 low, the DMA channel.
   fire: the rising edge at TIM5 tick `at` by DMA (-1: less than min_ahead ticks away). done: 1 the edge went
   out (the line is low again), 0 not yet, -1 it did not (more than late_ticks after `at`). xfer: one
   full-duplex frame [op][tx...], rx[i] the reply during tx[i] (tx NULL: zeros). */
int  fpga_strobe_init(void);
int  fpga_strobe_fire(uint32_t at, uint32_t min_ahead);
int  fpga_strobe_done(uint32_t at, uint32_t late_ticks);
int  fpga_strobe_xfer(uint8_t op, const uint8_t *tx, unsigned n, uint8_t *rx);
/* The BUSY line (PG1) as it is: gateware v71 shows the edge latch there while STROBE_EDGE bit 6 is set (high = fired). */
bool signal_engine_busy_line(void);
#endif
