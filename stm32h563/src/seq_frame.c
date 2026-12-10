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
