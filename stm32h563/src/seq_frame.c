/* ============================================================================
 * seq_frame.c: a frame's cost and its frames (seq_split.h). Platform-free. On the pod the planner (seqp image)
 * links it, and the seqx image its own copy (seq_frame_x.c, built with SEQ_EVAL_X: the capture's plan uses it);
 * one W25Q image never calls into another (xip_image.h).
 * ========================================================================== */
#include "seq_split.h"
#include "cmd_opcodes.h"

#include <string.h>

/* [n][SWD_FEED][count][0][START token]...: an i2c.write feed frame (the SPI one starts with data) */
bool seq_is_i2c_feed(const uint8_t *fr) { return fr[0] > SEQ_I2C_FEED_START_BYTES && fr[1] == CMD_SWD_FEED && fr[4] == 1u; }

void seq_frame_cost(const seq_frame_t *f, uint32_t bit_ns, uint32_t *lat_ns, uint32_t *exec_ns)
{
    if (!bit_ns) bit_ns = SEQ_FPGA_BIT_NS;
    uint32_t t = 0, lat = 0;
    unsigned k = 0;
    for (unsigned o = 0; o < f->len && k < 16u; k++) {
        const unsigned n = f->b[o];
        if (k == 0 && f->kind == SEQ_FK_I2C) {          /* START and the bytes up to the last one's acknowledge */
            t = SEQ_I2C_START_NS;
            lat = t + (1u + 9u * n) * SEQ_I2C_BIT_NS;
        } else if (k == 0 && f->kind == SEQ_FK_CAN) {   /* the element into the message RAM, then the start of frame */
            t = SEQ_CAN_PUT_NS;
            lat = t + SEQ_CAN_SOF_NS;
        } else {
            if (k == 0) t = SEQ_SPLIT_CALL_NS;   /* the executor's spin to the call */
            if (k == f->eff && seq_is_i2c_feed(f->b + o)) {
                /* i2c.write on the LA pins: the engine takes the START token (the 4th byte) while the rest
                   still shifts; the START condition is its two half bits later (extra_us) */
                lat = t + SEQ_FPGA_SETUP_NS + 8u * SEQ_I2C_FEED_START_BYTES * bit_ns + SEQ_FPGA_DECODE_NS +
                      (uint32_t)f->extra_us * 1000u + SEQ_I2C_START_FIX_NS;
                t += SEQ_FPGA_SETUP_NS + 8u * n * bit_ns + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS;
                o += 1u + n;
                continue;
            }
            if (k == 0 && (f->flags & SEQ_FF_READ)) lat = t + SEQ_FPGA_SETUP_NS + 8u * bit_ns + SEQ_FPGA_DECODE_NS;   /* latched at the opcode */
            t += SEQ_FPGA_SETUP_NS + 8u * n * bit_ns;
            if (k == f->eff && !(f->flags & SEQ_FF_READ)) lat = t + (f->b[o + 1u] == CMD_GPIO_STEP ? SEQ_FPGA_STEP_DECODE_NS : SEQ_FPGA_DECODE_NS) + (uint32_t)f->extra_us * 1000u + ((f->flags & SEQ_FF_DAC) ? SEQ_DAC_UPDATE_NS : 0u);
            t += SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS;
        }
        o += 1u + n;
    }
    *lat_ns = lat;
    *exec_ns = t;
}

bool seq_frame_add(seq_frame_t *f, const uint8_t *bytes, unsigned n)
{
    if (f->plen || f->len + 1u + n > SEQ_FRAME_MAX) return false;   /* frames come before the post ops */
    f->b[f->len] = (uint8_t)n;
    memcpy(f->b + f->len + 1u, bytes, n);
    f->len = (uint8_t)(f->len + 1u + n);
    return true;
}

/* The hard steps' and the waits' timing (seq_split.h): the planner and the seqx part after the schedule. */
bool seq_hard_fits(const seq_frame_t *f)
{
    if (f->kind != SEQ_FK_FPGA || (f->flags & SEQ_FF_READ) || f->len == 0u || f->len > sizeof(f->b) || f->len + 1u > SEQ_HARD_BUF) return false;
    for (unsigned o = 0; o < f->len;) {   /* every frame 1..63 bytes (a 0 length would end the replay) */
        const unsigned n = f->b[o];
        /* Replay owns the loader's RAM and counters. Never arm the loader itself. */
        if (n == 0u || n > 63u || n >= f->len - o || f->b[o + 1u] == CMD_STROBE_ARM) return false;
        o += 1u + n;
    }
    return true;
}

uint32_t seq_hard_lat_hclk(const seq_frame_t *f)
{
    uint32_t h = 0;
    unsigned k = 0;
    for (unsigned o = 0; o < f->len; k++) {
        const unsigned n = f->b[o];
        if (k == f->eff) {
            /* the replay: the effect after the frame's last byte, or an i2c.write's START token (the 4th) plus
               the START condition. GPIO_STEP: the replayed stepper's first edge comes with GPIO_SET's (bench
               c20f84c8: trigger_out hard 0.25 us early against SEQ_FPGA_STEP_DECODE_NS, gpio +0.05; the
               stepper drives its pin the clock after its start, as GPIO_SET does) */
            const bool i2c = seq_is_i2c_feed(f->b + o);
            h += 2u * (i2c ? SEQ_I2C_FEED_START_BYTES : n) * SEQ_HARD_P + SEQ_HARD_DECODE_HCLK;
            const uint32_t ns = (uint32_t)f->extra_us * 1000u + (i2c ? SEQ_I2C_START_FIX_NS : 0u) + ((f->flags & SEQ_FF_DAC) ? SEQ_DAC_UPDATE_NS : 0u);
            return h + (uint32_t)(((uint64_t)ns * 2u * SEQ_HARD_CLK_HZ + 500000000u) / 1000000000u);
        }
        h += 2u * (n + 2u) * SEQ_HARD_P;
        o += 1u + n;
    }
    return h;
}

uint32_t seq_hard_arm_ns(const seq_frame_t *f, uint32_t bit_ns)
{
    if (!bit_ns) bit_ns = SEQ_FPGA_BIT_NS;
    return SEQ_FPGA_SETUP_NS + 8u * (f->len + 2u) * bit_ns + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS + SEQ_HARD_ARM_MARGIN_NS;
}

uint32_t seq_wait_detect_ns(uint32_t timeout_us, uint32_t bit_ns)
{
    const uint32_t poll = seq_hard_status_ns(bit_ns) - SEQ_HARD_REPLAY_WAIT_NS;
    return 2u * poll + SEQ_WAIT_CPU_NS + (timeout_us > SEQ_WAIT_SPIN_MAX_US ? SEQ_WAIT_SLOW_NS : 0u);
}

uint32_t seq_wait_react_ns(uint32_t timeout_us)
{
    return SEQ_WAIT_REACT_NS + (timeout_us > SEQ_WAIT_SPIN_MAX_US ? SEQ_WAIT_SLOW_NS : 0u);
}

uint32_t seq_hard_status_ns(uint32_t bit_ns)
{
    if (!bit_ns) bit_ns = SEQ_FPGA_BIT_NS;
    return SEQ_HARD_REPLAY_WAIT_NS + SEQ_FPGA_SETUP_NS + 8u * (1u + SEQ_HARD_STATUS_BYTES) * bit_ns + SEQ_FPGA_TAIL_NS + SEQ_FPGA_GAP_NS +
           SEQ_HARD_STAT_MARGIN_NS;
}
