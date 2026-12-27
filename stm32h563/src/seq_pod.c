/* seq_pod.c: see seq_pod.h: the post step of a bounded sequence step (internal flash: it runs during the
   run, on the hw worker, interrupts on, right after the masked window or at the next quiet moment). */
#include "seq_pod.h"
#include "la_pins.h"
#include "command_handler_internal.h"   /* la_pins_drive_mask, la_step_* */
#include "signal_engine.h"              /* dac_quad_hold_note */
#include "target_power.h"
#include "command_handler.h"             /* target_power_rail_profile_clear */
#include "sensor_mgr.h"                  /* sm_seq_fault_post */

#include <stdio.h>

volatile uint16_t seq_pod_levels;

/* By the frame's tail: an adc_read arms its capture; a bus write checks its session is still there (the
   executor ran the earlier steps' tails first, so the engine is idle). */
int seq_pod_pre(const seq_frame_t *f, bool undo)
{
    const uint8_t op = f->plen ? f->b[f->len] : 0u;
    if (op == SEQ_PO_ADC) {
        if (undo) { adc_read_seq_undo(); return 0; }
        return adc_read_seq_pre();
    }
    if (op == SEQ_PO_SPI) {
        if (undo) fpga_spi_cs(false);
        return fpga_spi_armed() ? 0 : -1;
    }
    return op == SEQ_PO_I2C && fpga_i2c_armed() ? 0 : -1;
}

int seq_pod_post(const seq_frame_t *f, double *value, char *why, size_t wc)
{
    const uint8_t *p = f->b + f->len, *end = p + f->plen;
    while (p < end) {
        if (p[0] == SEQ_PO_GPIO && p + SEQ_PO_GPIO_LEN <= end) {
            const uint16_t mask = (uint16_t)(p[1] | ((p[2] & 0x3Fu) << 8));
            if (p[2] & 0x80u) la_step_finish_now();   /* the plan put an ended train away before this step */
            la_gpio_req_t req = { .has_mode = p[3] != 0u, .mode = p[3] ? (la_gpio_mode_t)(p[3] - 1u) : LA_GPIO_NONE,
                                  .has_level = p[4] != 0u, .level = p[4] ? (uint8_t)(p[4] - 1u) : 0u };
            for (unsigned la = 1; la <= LA_PINS_COUNT; la++)
                if (mask & (1u << (la - 1u))) req.las[req.n++] = (uint8_t)la;
            char err[LA_PINS_ERR_MAX];
            uint16_t changed = 0, affected = 0;
            if (!la_pins_gpio_apply(&req, la_pull_mask_now(), &changed, &affected, err, sizeof(err))) {
                (void)la_pins_drive_mask(mask);   /* the wire back to what the table says */
                snprintf(why, wc, "%.80s", err);
                return -1;
            }
            p += SEQ_PO_GPIO_LEN;
        } else if (p[0] == SEQ_PO_STEP && p + SEQ_PO_STEP_LEN <= end) {
            const uint32_t us = (uint32_t)p[4] | ((uint32_t)p[5] << 8) | ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
            la_step_commit_split(p[1], p[2], p[3] & 0x7Fu, us);
            p += SEQ_PO_STEP_LEN;
        } else if (p[0] == SEQ_PO_LEVEL && p + SEQ_PO_LEVEL_LEN <= end) {
            la_pins_set_level(p[1], p[2]);
            p += SEQ_PO_LEVEL_LEN;
        } else if (p[0] == SEQ_PO_ADC && p + SEQ_PO_ADC_LEN <= end) {
            double mv = 0;
            if (adc_read_seq_post(p[1], &mv, why, wc) != 0) return -1;
            if (value) *value = mv;
            p += SEQ_PO_ADC_LEN;
        } else if ((p[0] == SEQ_PO_SPI || p[0] == SEQ_PO_I2C) && p + SEQ_PO_BUS_LEN <= end) {
            if ((p[0] == SEQ_PO_SPI ? spi_seq_post(p[1], why, wc) : i2c_seq_post(p[1], why, wc)) != 0) return -1;
            p += SEQ_PO_BUS_LEN;
        } else if (p[0] == SEQ_PO_POWER && p + SEQ_PO_POWER_LEN <= end) {
            target_power_split_done(p[1], p[2] != 0u);   /* as target_power_enable after its write */
            target_power_rail_profile_clear(p[1]);       /* the handler's s_rail_profile: no profile named */
            p += SEQ_PO_POWER_LEN;
        } else if (p[0] == SEQ_PO_SENSOR && p + SEQ_PO_SENSOR_LEN <= end) {
            const uint32_t us = (uint32_t)p[3] | ((uint32_t)p[4] << 8) | ((uint32_t)p[5] << 16) | ((uint32_t)p[6] << 24);
            if (sm_seq_fault_post(p[1], p[2], us) != 0) { snprintf(why, wc, "the sensor emulation stopped before its fault was recorded"); return -1; }
            p += SEQ_PO_SENSOR_LEN;
        } else if (p[0] == SEQ_PO_READ) {
            if (value) *value = (double)seq_pod_levels;
            p += SEQ_PO_READ_LEN;
        } else if (p[0] == SEQ_PO_DAC && p + SEQ_PO_DAC_LEN <= end) {
            dac_quad_hold_note(p[1], (uint16_t)(p[2] | (p[3] << 8)));
            p += SEQ_PO_DAC_LEN;
        } else if (p[0] == SEQ_PO_DACSTIM && p + SEQ_PO_DACSTIM_LEN <= end) {
            dac_quad_stream_note(p[1]);
            p += SEQ_PO_DACSTIM_LEN;
        } else {
            snprintf(why, wc, "internal error: a bad post operation");
            return -1;
        }
    }
    return 0;
}
