/* ============================================================================
 * seq_split.h: timed sequences, phase 2: split commands (docs/API.md "Timing levels").
 *
 * A split command is prepared before t0 into a hardware frame (here: the FPGA SPI frames the command's
 * handler would write) and executed at its deadline with interrupts masked, from that frame only. Its
 * step runs "bounded": the pod promises a worst case and checks it on every run. Any other step runs
 * "best effort" (the whole handler at its deadline, as in phase 1).
 *
 * This header and seq_split.c are platform-free: the class table, the cost model of a frame, the static
 * split of a request (no pod state, for the WASM planner) and the schedulability check, so the SDK's
 * timeline and the pod give the same levels and the same conflicts. The pod adds its state checks
 * (pin ownership, pulls, the stepper) through seq_hooks_t.split_prep (seq_split_pod.c).
 * ========================================================================== */
#ifndef SEQ_SPLIT_H
#define SEQ_SPLIT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(SEQ_EVAL_X)
/* The seqx image's copies (seq_frame_x.c): one W25Q image never calls into another (xip_image.h). */
#define seq_frame_cost  seq_frame_cost_x
#define seq_is_i2c_feed seq_is_i2c_feed_x
#define seq_frame_add   seq_frame_add_x
#define seq_hard_fits       seq_hard_fits_x
#define seq_hard_lat_hclk   seq_hard_lat_hclk_x
#define seq_hard_arm_ns     seq_hard_arm_ns_x
#define seq_wait_detect_ns  seq_wait_detect_ns_x
#define seq_wait_react_ns   seq_wait_react_ns_x
#define seq_hard_status_ns  seq_hard_status_ns_x
#elif defined(SEQ_EVAL_T)
/* The seqt image's copies (seq_frame_t.c): one W25Q image never calls into another (xip_image.h). */
#define seq_frame_cost  seq_frame_cost_xt
#define seq_is_i2c_feed seq_is_i2c_feed_xt
#define seq_frame_add   seq_frame_add_xt
/* and of the static split (seq_split_t.c): a timeline's items are planned there (seq_tl.c) */
#define seq_split_def       seq_split_def_xt
#define seq_hard_fits       seq_hard_fits_xt
#define seq_hard_lat_hclk   seq_hard_lat_hclk_xt
#define seq_hard_arm_ns     seq_hard_arm_ns_xt
#define seq_wait_detect_ns  seq_wait_detect_ns_xt
#define seq_wait_react_ns   seq_wait_react_ns_xt
#define seq_hard_status_ns  seq_hard_status_ns_xt
#define seq_frame_post      seq_frame_post_xt
#define seq_step_wire       seq_step_wire_xt
#define seq_req_pins        seq_req_pins_xt
#define seq_split_static    seq_split_static_xt
#define seq_trigger_rewrite seq_trigger_rewrite_xt
#endif

#define SEQ_FRAME_MAX 48u

/* One prepared step. b[0..len) holds frames, each [n][n bytes]. FPGA kind: every frame is an SPI frame to the
   FPGA, written with chip select toggled between them. Other kinds: frame 0 is the kind's own (the head,
   below), any frames after it are FPGA frames written right after it (the mark_steps toggle). b[len..len+plen)
   holds post operations (SEQ_PO_*), applied on the worker after the masked window (the state the unsplit
   handler records).
   Heads: I2C   [addr][bytes...]           a write started under the mask (first byte and START), the rest fed
                                           with interrupts on (SEQ_FF_ASYNC)
          CAN   [id x4 LE][SEQ_CAN_*][len][data...]   the can_write request (at most SEQ_CAN_DATA_MAX bytes); the pod
                                           resolves it against the bus at the step (can_seq_decode, as the
                                           handler does) and queues it in the TX FIFO */
typedef struct {
    uint8_t  kind;          /* SEQ_FK_*: which exec */
    uint8_t  res;           /* SEQ_RES_* */
    uint8_t  len;           /* bytes of hardware frames */
    uint8_t  plen;          /* bytes of post operations after them */
    uint8_t  eff;           /* FPGA: the frame (0-based) whose last bit is the step's effect */
    uint8_t  flags;         /* SEQ_FF_* */
    uint16_t extra_us;      /* the effect is this long after that frame (trigger_out with polarity low) */
    uint32_t dur_ns;        /* the resource stays busy this long after the effect (a step train) */
    uint8_t  b[SEQ_FRAME_MAX];
} seq_frame_t;

enum { SEQ_FK_NONE = 0, SEQ_FK_FPGA, SEQ_FK_I2C, SEQ_FK_CAN };
#define SEQ_FF_TRIGGER  0x01u   /* a trigger_out step */
#define SEQ_FF_DAC      0x02u   /* a DAC level: the DAC's own serial update comes after the frame (SEQ_DAC_UPDATE_NS) */
#define SEQ_FF_ASYNC    0x04u   /* the transfer goes on after the masked window: the executor polls it to its end */
#define SEQ_FF_PRE      0x08u   /* the pod prepares the hardware before the window, unmasked (split_pre: adc_read) */
#define SEQ_FF_VALUE    0x10u   /* the post operations give the step's value (adc_read's "mv") */
#define SEQ_FF_READ     0x20u   /* frame 0 is a read [n][op][0...]: full duplex, the reply kept for SEQ_PO_READ (gpio.read: GPIO_GET,
                                   the levels latched at the opcode's decode) */
/* the CAN head's flags: ext, rtr, fd (and whether the request gave it: else the bus decides), brs */
#define SEQ_CAN_EXT     0x01u
#define SEQ_CAN_RTR     0x02u
#define SEQ_CAN_FD      0x04u
#define SEQ_CAN_FD_SET  0x08u
#define SEQ_CAN_BRS     0x10u
#define SEQ_CAN_DATA_MAX 32u    /* a longer can_write (48 or 64 FD bytes) runs best effort */

/* Resources: two steps on one resource may not overlap (the schedulability check). New engines (power
   I2C, CAN, UART, ADC, the LA bus master) take the names already listed here. */
enum { SEQ_RES_NONE = 0, SEQ_RES_FPGA, SEQ_RES_STEPPER, SEQ_RES_POWER_I2C, SEQ_RES_CAN1, SEQ_RES_CAN2, SEQ_RES_UART,
       SEQ_RES_ADC, SEQ_RES_BUS, SEQ_RES__N };
/* Inline: the result (the compiler's image) and prepare (the planner's) both name them. */
static inline const char *seq_res_name(unsigned res)
{
    static const char *const k[SEQ_RES__N] = { "", "fpga", "stepper", "power_i2c", "can1", "can2", "uart", "adc", "bus" };
    return res < SEQ_RES__N ? k[res] : "";
}

/* Post operations, [op][bytes...]:
   GPIO  [mask lo][mask hi][mode: 0 keep, 1 + la_gpio_mode_t][level: 0 keep, 1 + level]  the gpio request
   STEP  [la][dir_la][flags: 1 claim step, 2 claim dir, 4 dir level][us: 4 bytes LE]     a step train started
   LEVEL [la][level]                                                                      a gpio output's new level (mark_steps)
   DAC   [channel][code lo][code hi]                                                      a DAC8554 channel holds the code (dac_out)
   POWER [efuse][on]                                                                      an eFuse switched (target_power)
   ADC   [path]                                                                           the capture read back and scaled (adc_read's value)
   SPI   [n]                                                                              the transfer waited for, read back, CS released (spi.xfer)
   I2C   [nw]                                                                             the write waited for, the bus recovered on a failure (i2c.write)
   SENSOR [slot][type][duration us x4 LE]                                                 the sensor manager's faults as the handler leaves them (sensor.fault, type 0: fault_clear)
   READ  (none)                                                                           the read's reply (SEQ_FF_READ) is the value: the 14 pins' levels
   DACSTIM [channel]                                                                      a DAC8554 channel streams the waveform memory (a DAC stimulus's start)
   GPIO mask hi bit 7 and STEP flags bit 7: the plan put an ended step train away before this step. */
enum { SEQ_PO_GPIO = 1, SEQ_PO_STEP, SEQ_PO_LEVEL, SEQ_PO_DAC, SEQ_PO_POWER, SEQ_PO_ADC, SEQ_PO_SPI, SEQ_PO_I2C, SEQ_PO_SENSOR, SEQ_PO_READ,
       SEQ_PO_DACSTIM };
#define SEQ_PO_GPIO_LEN   5u
#define SEQ_PO_STEP_LEN   8u
#define SEQ_PO_LEVEL_LEN  3u
#define SEQ_PO_DAC_LEN    4u
#define SEQ_PO_POWER_LEN  3u
#define SEQ_PO_ADC_LEN    2u
#define SEQ_PO_BUS_LEN    2u   /* SPI, I2C */
#define SEQ_PO_SENSOR_LEN 7u
#define SEQ_PO_READ_LEN   1u
#define SEQ_PO_DACSTIM_LEN 2u

/* A stimulus on a DAC output (phase 5c-2b; analog v3r2, the DAC8554). Its start writes what dac_start_prep and
   fpga_start_dac write: DAC_CTRL flags 1 (the stream's control byte, the channel's), DAC_CTRL with the SCLK mode (flags
   4, bit 3 the 24 MHz mode; flags 0 on gateware without the switch: it changes nothing), then START_DAC [period LE]
   [divider on the wire LE]; the effect is START_DAC's. Its end or stop writes STOP_DAC, then the channel's level
   (DAC_CTRL flags 2, as dac_quad_hold after a stop): the engine stops at once and an idle engine sends the level at once.
   Built inline: the planner, the third part and the executor each use them (one W25Q image never calls another). */
#define SEQ_DACSTIM_START_LEN 18u
#define SEQ_DACSTIM_END_LEN    8u
static inline void seq_dacstim_start(seq_frame_t *f, unsigned ch, uint16_t period, uint16_t div, uint8_t sclk)
{
    const uint8_t ctrl = (uint8_t)(0x10u | (ch << 1));
    const uint8_t b[SEQ_DACSTIM_START_LEN] = { 5, 0x38u, 0x01u, ctrl, 0, 0,   5, 0x38u, sclk, 0, 0, 0,
                                               5, 0x11u, (uint8_t)period, (uint8_t)(period >> 8), (uint8_t)div, (uint8_t)(div >> 8) };
    for (unsigned i = 0; i < sizeof(*f); i++) ((uint8_t *)f)[i] = 0;
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_FPGA;
    f->flags = SEQ_FF_DAC;
    f->eff = 2;
    for (unsigned i = 0; i < SEQ_DACSTIM_START_LEN; i++) f->b[i] = b[i];
    f->len = SEQ_DACSTIM_START_LEN;
    f->b[f->len] = SEQ_PO_DACSTIM;
    f->b[f->len + 1u] = (uint8_t)ch;
    f->plen = SEQ_PO_DACSTIM_LEN;
}
static inline void seq_dacstim_end(seq_frame_t *f, unsigned ch, uint16_t code)
{
    const uint8_t b[SEQ_DACSTIM_END_LEN] = { 1, 0x12u,   5, 0x38u, 0x02u, (uint8_t)(0x10u | (ch << 1)), (uint8_t)code, (uint8_t)(code >> 8) };
    for (unsigned i = 0; i < sizeof(*f); i++) ((uint8_t *)f)[i] = 0;
    f->kind = SEQ_FK_FPGA;
    f->res = SEQ_RES_FPGA;
    f->flags = SEQ_FF_DAC;
    f->eff = 1;
    for (unsigned i = 0; i < SEQ_DACSTIM_END_LEN; i++) f->b[i] = b[i];
    f->len = SEQ_DACSTIM_END_LEN;
    const uint8_t po[SEQ_PO_DAC_LEN] = { SEQ_PO_DAC, (uint8_t)ch, (uint8_t)code, (uint8_t)(code >> 8) };
    for (unsigned i = 0; i < SEQ_PO_DAC_LEN; i++) f->b[f->len + i] = po[i];
    f->plen = SEQ_PO_DAC_LEN;
}

/* Levels of a step (seq_pstep_t.level). */
enum { SEQ_LV_BEST_EFFORT = 0, SEQ_LV_BOUNDED = 1, SEQ_LV_HARD = 2 };

/* ---- hard timing (gateware v70, strobe_apply.v; phase 4) ----
   The step's FPGA frames are ARMED over SPI before the deadline (interrupts on); at the deadline a TIM5
   compare + DMA raises PF15 (FPGA pin 48) and the gateware replays the armed frames into its command decoder,
   one byte every SEQ_HARD_P clocks, each frame [n bytes] taking (n + 2) * SEQ_HARD_P clocks. The FPGA
   timestamps the replay start on its own 24 MHz counter (16 bits, extended by the executor): the executor
   compares it with the plan. */
#define SEQ_HARD_CLK_HZ       24000000u
#define SEQ_HARD_P            8u       /* clocks a replayed byte */
/* The strobe edge to the effect of a 3-byte GPIO_SET replayed first: 3 * P + 7.5 clocks (simulation of
   tb_top_strobe: 31.1 to 31.8). The constant: the synchronizer, the replay start, the decode. In half clocks. */
#define SEQ_HARD_DECODE_HCLK  15u
#define SEQ_HARD_GW_MIN       70u
#define SEQ_HARD_BUF          64u      /* the gateware's buffer: the frames and the end byte */
/* The link time of the arm (STROBE_ARM [frames][0]) and of the status read (STROBE_STATUS + 4 bytes), plus
   room for the executor. Both run with interrupts on. The arm's margin: the fire's set up (the compare and the
   DMA, under 1 us), its minimum lead (SEQ_HARD_FIRE_AHEAD_TICKS) and an interrupt or two; an arm that ends
   later still runs the step, bounded and late (ran_bounded). The status read starts at least SEQ_HARD_REPLAY_WAIT_NS
   after the effect and always after the last replayed frame. Bench (#339): timing.fpga reports
   the longest arm and status read and the least slack.
   Interrupts stay on through the preparation, the arm and the status read, so the chain of the three must
   absorb one interrupt: an interrupt anywhere in it pushes the arm's end later, and only the time after the
   arm's start protects the edge. So the arm's margin holds it (bench 89096f30: an outlier of 3.6 us in
   prep_ns; the arm itself 0.7 us over its link model with the hook and the copy, the fire's set up 0.47 us,
   its lead 0.4 us: 6 us leaves 4.4 us for an interrupt), and the status read's margin only its own overrun
   (12.70 us against 12.54). Bench 89096f30 at 40 us with a 4 us arm margin: slack 0 once, one step late. */
#define SEQ_HARD_ARM_MARGIN_NS   6000u
#define SEQ_HARD_STAT_MARGIN_NS  500u
#define SEQ_HARD_REPLAY_WAIT_NS  2000u
/* A validated [length][frame] list, without its terminator. Budget three
   synchronizer clocks, two to start and seven for pad/DMA skew and rounding.
   Even 31 one-byte frames fit in 16 bits of ns. */
static inline uint16_t seq_replay_ns(const uint8_t *b, unsigned len)
{
    unsigned clocks = 12u;
    for (unsigned i = 0; i < len; i += 1u + b[i]) clocks += (b[i] + 2u) * SEQ_HARD_P;
    return (uint16_t)((clocks * 1000u + SEQ_HARD_CLK_HZ / 1000000u - 1u) / (SEQ_HARD_CLK_HZ / 1000000u));
}

#define SEQ_HARD_FIRE_AHEAD_TICKS 100u   /* 400 ns: the compare is armed this far ahead at least */
/* The executor's preparation of a hard step before its arm starts: the previous hard step's checks after its
   status read, the strobe's tick, the loop. The plan keeps this much free before every arm (prep_ns in
   timing.fpga reports the longest). Integer math since the bench showed the double-precision version (software
   on the M33) at 24-28 us a step; b2c82039 had also recomputed the tick inside the arm's window. */
#define SEQ_HARD_PREP_NS         3300u    /* bench 89096f30: 3124 ns without an interrupt */
#define SEQ_HARD_STATUS_BYTES 4u
/* One FPGA clock, and the counter's synchronizer (the strobe and the sync edges each have one clock of
   uncertainty): a hard step further off its plan than this breaks the guarantee. */
#define SEQ_HARD_TOL_NS       84u

/* ---- waits on an LA edge (wait_for, start_on; gateware v70's edge latch, STROBE_EDGE 0x48) ----
   STROBE_EDGE's byte: [3:0] the pin's wire (LA n is n - 1), [5:4] 1 rising, 2 falling, 3 either, 0 off. Its bit 6
   (the edge also replays the armed frames) is not used: v70 defers that replay while the MCU's chip select is low,
   which the polling makes likely, and the replay's start then overwrites the edge's timestamp. The FPGA timestamps the
   first matching edge after the write (STROBE_STATUS flag 0x20, the same timestamp as an apply) 2 to 3 clocks after
   the pin. The executor polls STROBE_STATUS and puts every step after the wait on the edge's time (Q16 FPGA clocks,
   as the hard steps' plan): the steps after it keep their offsets from the edge, hard where they fit.
   A wait whose timeout is at most SEQ_WAIT_SPIN_MAX_US polls without a break (the worker keeps the CPU, as it does
   near a deadline) and sees the edge within two status reads. A longer one lets the pod do other work between two
   polls (an idle of the worker, a 1 ms tick), so it sees the edge up to SEQ_WAIT_SLOW_NS later.
   The first step after the edge comes at least the reaction time after it: the detection, the executor, and the
   arm of a GPIO_SET at /64 (so a gpio step there still runs hard). A step planned closer moves there (the result
   marks it), and every later step moves with it until the next at(). */
#define SEQ_WAIT_SPIN_MAX_US     100000u
#define SEQ_UART_LINGER_NS       300000u    /* a UART/CAN wait polls without a break while bytes arrive and this long
                                               after the last ones (the worker's sleep between polls is a 1 ms tick) */
#define SEQ_UART_SPIN_MAX_NS     20000000u  /* at most this long without a break: the network and the watchdog run */
#define SEQ_UART_END_GAP_NS      3000000u   /* a UART wait's teardown (pins, the pull-up over I2C: about 1.5 ms) runs in a
                                               gap this long before the next timed step, or before a best-effort one */
#define SEQ_WAIT_REACT_NS        60000u     /* the reaction of a polled wait: 2 status reads 26 us, a hard GPIO_SET 24 */
/* a GPIO monitor's reaction, from the violating sample to safe_state's first bounded GPIO write on the wire (bench
   30a9f1, 181e34ef, 20 runs: 43.7 to 43.9 us; the detection after the pin's edge 29 to 34 us at every=100 us) */
#define SEQ_MON_REACT_NS         50000u
#define SEQ_WAIT_SLOW_NS         2000000u   /* the slow wait's extra detection time (the idle between polls) */
#define SEQ_WAIT_CPU_NS          2000u      /* the executor from the status read to the next step's work */
#define SEQ_WAIT_LATCH_LEAD_NS   6000u      /* a step right before a wait: its latch is written this long before the step */
#define SEQ_WAIT_TIMEOUT_MAX_US  600000000u /* 600 s, the longest run */
/* STROBE_EDGE opt-in. Earlier images ignore bit 7 and return zero phase. */
#define SEQ_EDGE_FINE 0x80u
#define SEQ_PHASE_VALID 0x40u
#define SEQ_PHASE_EARLY 0x20u
/* The reference strobe and the pin both traverse two synchronizer stages.
 * Center each half of the coarse tick around the reference midpoint.
 * Retain the old mapping on images without phase information. */
static inline int64_t seq_edge_q16(int64_t ts, uint8_t status1)
{
    const int32_t offset = !(status1 & SEQ_PHASE_VALID) ? -5 * 32768 :
                           (status1 & SEQ_PHASE_EARLY) ? -16384 : 16384;
    return ts * 65536 + offset;
}
#define SEQ_EDGE_RISING  1u
#define SEQ_EDGE_FALLING 2u
#define SEQ_EDGE_EITHER  3u
#define SEQ_EDGE_UART    4u    /* not an edge: bp.uart.wait_for (bytes on the soft UART, seq_hooks_t.uart) */
#define SEQ_UART_PAT_MAX 32u   /* bytes of its pattern */
#define SEQ_EDGE_CAN     5u    /* not an edge: bp.can.wait_for (a received CAN frame, seq_hooks_t.can) */
#define SEQ_UART_DETECT_NS 200000u   /* from the last byte's stop bit to the executor seeing it (FIFO polls) */
/* the latch's detection time (from the edge to the end of the status read that sees it) and the reaction (to the
   earliest step after it) of a wait with this timeout */
uint32_t seq_wait_detect_ns(uint32_t timeout_us, uint32_t bit_ns);
uint32_t seq_wait_react_ns(uint32_t timeout_us);

/* ---- the FPGA link, as measured ----
   SPI1 runs at 250 MHz / 64 = 3.906 MHz with gateware 52 and later (256 ns a bit), /128 before. A frame
   (fpga_seq_write, and fpga_strobe_xfer the same way) costs: the register set up and a 200 ns settle before
   CSTART, the SPI master's own start (CSTART to the first clock), 8 bits a byte, the end of transfer (flags,
   SPI off, chip select high) and 200 ns of chip select high for the fabric's 24 MHz synchronizer. The fabric
   latches a GPIO_SET a few control clocks after its last bit.
   Bench 2026-12-09, benchpod-30a9f1 (gw 70), seq-phase4 a10dce28, probe_hard's link sweep (3 to 24 bytes in
   one chip select, 3 rounds, identical): CSTART to EOT = 1166 ns + 2049.3 ns a byte, so the bit is the 256 ns
   it should be and the extra is one constant per transfer; entry to CSTART 771 ns + 5.9 a byte; EOT to the
   return 404 ns. The pin of a GPIO_SET moves 7344..7384 ns after CSTART for 3 bytes (6144 on the wire): the
   constant is before the first clock (CSTART to SCK), and the fabric's decode is the 80..120 ns modeled.
   The start is not a configured delay: CFG2's MSSI (SS to the first data) and MIDI (between data) are 0, NSS is
   software, the data are in the FIFO before CSTART; it is the master's own start through its kernel clock
   domain at /64 (about 4.3 bit times). Until a10dce28 the model had it as 200 ns, so every bounded write (and
   the capture's start write with it) landed about 1.6 us after its plan, which the capture could not see. */
#define SEQ_FPGA_BIT_NS       256u     /* default link: 250 MHz / 64 */
#define SEQ_FPGA_SW_NS        800u     /* entry to CSTART: chip select, CR2, SPE, the FIFO (APB2), the 200 ns settle */
#define SEQ_FPGA_START_NS     1100u    /* CSTART to the first clock: the SPI master's start at /64 */
#define SEQ_FPGA_SETUP_NS     (SEQ_FPGA_SW_NS + SEQ_FPGA_START_NS)   /* the call to the first clock */
/* In a run a bounded frame's issue tick is the executor's spin reaching its target, not the call: the spin's
   last pass (the ticks hook, 100 ns or so) and the split_exec hook into fpga_seq_write come first. Every
   bounded FPGA frame (the capture's start write too) goes that way, so the capture's t0 and the bounded steps
   moved together and only the hard steps (the timer) showed it: bench 89096f30, hard1 at 34 and 50 us, a
   capture at 12 MS/s, hard steps 0.19..0.31 us early against bounded ones at +-0.08, while probe_hard (which
   calls fpga_seq_write itself) puts both within 53 ns of their models. */
#define SEQ_SPLIT_CALL_NS     270u
#define SEQ_FPGA_TAIL_NS      200u     /* last bit to chip select high (EOT, flags, SPI off) */
#define SEQ_FPGA_GAP_NS       200u     /* chip select high between two frames */
#define SEQ_FPGA_DECODE_NS    125u     /* last bit to the pin, GPIO_SET (3 clocks at 24 MHz) */
/* GPIO_STEP (la_step, trigger_out's pulse): the stepper's first edge comes about 5 clocks after GPIO_SET's.
   Measured relative to GPIO_SET: bench 2026-12-09, benchpod-30a9f1 (gw 68), seq-phase3 2ffe6bc4, a run's
   capture at 12 and 6 MS/s, 5 runs each: a trigger_out pulse landed 0.21 us later than a gpio step against
   the same model (mean of -0.12 and -0.33 us). */
#define SEQ_FPGA_STEP_DECODE_NS 335u
/* dac_out: the fabric sends the 24-bit DAC8554 frame after the DAC_CTRL frame (about 1.2 us when the DAC
   is idle), then the output moves (its slew and settling are not in this number). Phase 0 measured the
   whole DAC_CTRL write through the HAL path at 10.8 us typical, 11.7 us p99. */
#define SEQ_DAC_UPDATE_NS     1200u

/* target_power: the power expander (TCA9554) on I2C1 at 100 kHz. The exec preloads the register byte and
   sets START (register writes only); the expander's output moves at the data byte's acknowledge: START, the
   address, the register and the data byte, 28 bit times after the issue. The bus is busy to the STOP. Phase 0
   measured a whole expander read at 0.43 ms typ, 0.58 ms max; power steps stay 0.6 ms apart. */
#define SEQ_I2C_BIT_NS        10000u   /* 100 kHz */
#define SEQ_I2C_START_NS      1000u    /* the exec: flags, the first byte, START */
/* i2c.write on the LA pins (bus engine, i2c_master.v): the engine takes its START token as soon as it is in
   the queue, the 4th byte of the SWD_FEED frame ([SWD_FEED][count][0][START]...), while the rest still comes;
   the START condition (SDA falling with SCL high) follows after its own two half bits of the bus's clock
   (i2c_master: a LOW half released, a HIGH half, then SDA pulled), plus the synchronizers. The frame's
   extra_us carries the two half bits (prep_bus, from the session's rate; 10 us at 100 kHz).
   Bench 2026-12-09, 30a9f1, gw 68, SPI link: START 4.03 us before the frame's end for 2 data bytes, 20.28 us
   for 6 (#338 fitted that as "9 bytes in"): 18.7 us after the first clock = 4 bytes (8.19 us) + 10.5 us. Hard
   (c20f84c8, the replay at 8 clocks a byte): START 7.8 us after a model that waited for the whole frame,
   11.8 us after the strobe = 4 replayed bytes + the decode (1.64 us) + 10.2 us. The 2 half bits are 10 us at
   100 kHz; the rest, SEQ_I2C_START_FIX_NS. */
#define SEQ_I2C_FEED_START_BYTES 4u
#define SEQ_I2C_START_FIX_NS  300u
#define SEQ_I2C_START_US_DEF  10u      /* two half bits at 100 kHz, when the session's rate is not known */
#define SEQ_POWER_GAP_NS      600000u  /* power steps at least this far apart (resource power_i2c) */
#define SEQ_ASYNC_MAX_NS      2000000u /* an I2C transfer that has not ended by then is stopped (a fault) */
/* can.write: the frame resolved and put into the FDCAN TX FIFO (HAL_FDCAN_AddMessageToTxFifoQ, register and
   message RAM writes); the frame's start depends on the bus (idle, arbitration): SEQ_CAN_SOF_NS is the idle-bus
   case at 500 kbit/s (the add request is taken, then the start of frame at the next bit boundary). The real
   start of frame is not reported (no TX event FIFO or timestamp counter is set up). */
#define SEQ_CAN_PUT_NS        2000u
/* adc_read: the capture command's last bit to the first conversion (one sample period at 400 kS/s, rounded up:
   the frame's extra_us), the 16-sample burst plus the read-back that keep the ADC busy, and how long before
   the step its input must have been routed (the handler's 20 ms relay and front-end settle). */
#define SEQ_ADC_START_US      3u
#define SEQ_ADC_BUSY_NS       200000u
#define SEQ_ADC_SETTLE_NS     20000000u
/* SEQ_FF_PRE: the time the pod's work before the window takes (unmasked, but it holds the worker): the ADC's
   arm (sentinel write over OCTOSPI, the bus handed to the iCE40: 23 us measured on the bench), a bus write's
   session check. The section's lead and the chained spacing include it, so a step at t0 is on time. */
#define SEQ_PRE_ADC_NS        40000u
#define SEQ_PRE_BUS_NS        5000u
/* Bus writes on the LA pins (the FPGA's bus engine): the window holds the frames the handler writes first
   (spi.xfer: CS asserted, then the SWD_FEED frame that starts the clock; i2c.write: the SWD_FEED frame of
   the tokens, START first), so the data must fit one frame and the window. */
#define SEQ_SPI_TX_MAX        12u
#define SEQ_I2C_W_MAX         6u
#define SEQ_CAN_SOF_NS        4000u

#define SEQ_GUARD_NS          5000u    /* interrupts are masked this long before the issue time */
#define SEQ_CAP_ARM_ROOM_NS 30000u /* a trigger capture's start write is followed by the edge latch's arm (an FPGA strobe
                                      transfer) and the started hook, unmasked: a step within 23 us after the start ran 2.6 to
                                      6.3 us late (bench, 4.1.0). The planner keeps the steps' windows out of it. */
#define SEQ_CHAIN_MARGIN_NS 2500u /* room for the executor's loop between two windows (bench: 0 left it 1.7 us late) */
#define SEQ_WINDOW_MAX_NS     60000u   /* a masked window is never longer */
#define SEQ_POST_GAP_NS       50000u   /* post operations run when the next window is further away */
#define SEQ_BE_SLACK_NS       300000u  /* a best-effort step train starts within this of its deadline */

/* One row per split verb. late_max_ns: a bounded step later than this adds a `timing` fault. */
typedef struct {
    const char *verb;
    uint8_t     kind, res;
    uint16_t    late_max_ns;
} seq_split_def_t;

/* The row of a verb, or NULL (the verb is never split). */
const seq_split_def_t *seq_split_def(const char *verb);

/* The cost of a frame: issue to effect (lat) and issue to the end of the last write (exec), at
   bit_ns per bit (0: SEQ_FPGA_BIT_NS). */
void seq_frame_cost(const seq_frame_t *f, uint32_t bit_ns, uint32_t *lat_ns, uint32_t *exec_ns);
/* fr at a frame's length byte: an i2c.write feed frame (its START token the 4th byte) */
bool seq_is_i2c_feed(const uint8_t *fr);

/* Hard timing: can this frame be armed (FPGA kind, fits the gateware's buffer)? Its effect after the strobe
   edge in half FPGA clocks (hclk), and the link time of its arm and of the status read after it (ns, at
   bit_ns per bit, the margin included). */
bool seq_hard_fits(const seq_frame_t *f);
uint32_t seq_hard_lat_hclk(const seq_frame_t *f);
uint32_t seq_hard_arm_ns(const seq_frame_t *f, uint32_t bit_ns);
uint32_t seq_hard_status_ns(uint32_t bit_ns);

/* Append one SPI frame / one post operation. false when it does not fit. */
bool seq_frame_add(seq_frame_t *f, const uint8_t *bytes, unsigned n);
bool seq_frame_post(seq_frame_t *f, const uint8_t *bytes, unsigned n);

/* The static split of a request: the frame the command would write when nothing on the pod is in the
   way (no ownership, pull or stepper check). 1 split (f filled), 0 runs best effort. The pod's
   split_prep hook does the checks and may refuse or fall back. gw_version 0: the newest encoding. */
int seq_split_static(const char *json, seq_frame_t *f, unsigned gw_version);

/* The pins (bit la-1) a request names in "la", "dir_la" (and "la" arrays). */
uint16_t seq_req_pins(const char *json);

/* trigger_out: a gpio request with "trigger":true becomes the request it runs as:
     pulse (or neither pulse nor level): {"cmd":"la_step","la":P,"steps":1,"delay_us":W,"trigger":true[,"polarity":"low"]}
     level:                              {"cmd":"gpio","la":P,"mode":"output","level":L,"trigger":true}
   (level is the asserted state: with polarity low, level 1 drives the pin low). 0, or -1 with why. */
int seq_trigger_rewrite(const char *json, char *out, size_t cap, char *why, size_t wcap);

/* The GPIO_STEP half-phase field for a width in us (gateware 40 and later: width - 1). */
uint16_t seq_step_wire(uint32_t us, unsigned gw_version);

#endif /* SEQ_SPLIT_H */
