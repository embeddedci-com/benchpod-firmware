/* ============================================================================
 * seq_cap_plan.c: the run's own capture (seq_cap.h): the plan, after prepare's schedule. Platform-free; on the
 * pod it is in the seqx image (built with SEQ_EVAL_X: its own copy of the frame helpers, seq_frame_x.c), run
 * between prepare's two parts (seq_run.h SEQ_PREP_MORE), and the WASM planner and the host tests link it.
 * ========================================================================== */
#include "seq_cap.h"
#include "seq_run.h"
#include "seq_prog.h"
#include "la_rate.h"
#include "psram_alloc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- time ---- */

#define CLK_NS SEQ_CAP_CLK_NS

static uint32_t first_div(const seq_cap_t *c) { return c->la_div ? c->la_div : c->adc_div; }


/* The start edge: sample 0 of a stream with period div is the pin (div - 3) clocks after it. */
static int64_t start_for(const seq_cap_t *c)
{
    const double s = -(double)c->pre_ns - ((double)first_div(c) - SEQ_CAP_FIRST_CLK) * CLK_NS;
    return (int64_t)(s - 0.5);
}

/* Samples from sample 0 of a stream (period div) through end_ns. */
static uint32_t want_n(const seq_cap_t *c, uint32_t div, int64_t end_ns)
{
    const double s0 = seq_cap_sample_ns(c, 0, div, 0);
    if ((double)end_ns <= s0) return 1;
    const double n = ((double)end_ns - s0) / (CLK_NS * (double)div);
    return n >= 4e9 ? 0xFFFFFFFFu : (uint32_t)n + 2u;   /* through the sample at or after end_ns */
}

static uint32_t div_of(uint32_t hz, uint32_t lo)
{
    uint32_t d = (uint32_t)((double)SEQ_CAP_CLK_HZ / (double)hz + 0.5);
    if (d < lo) d = lo;
    if (d > SEQ_CAP_DIV_MAX) d = SEQ_CAP_DIV_MAX;
    return d;
}

static int refuse(char *reason, size_t rcap, const char *r, char *msg, size_t mcap, const char *m)
{
    snprintf(reason, rcap, "%s", r);
    snprintf(msg, mcap, "%s", m);
    return -1;
}

static void put_frame(seq_cap_t *c, seq_frame_t *fr, unsigned gw)
{
    const uint16_t aw = c->adc_n ? cap_divider_wire(c->adc_div, (uint8_t)gw) : 0u;
    const uint16_t lw = c->la_n ? la_divider_wire(c->la_div, (uint8_t)gw) : 0u;
    const uint8_t b[11] = { SEQ_CAP_OPCODE,
                            (uint8_t)c->adc_n, (uint8_t)(c->adc_n >> 8), (uint8_t)(c->adc_n >> 16), (uint8_t)aw, (uint8_t)(aw >> 8),
                            (uint8_t)c->la_n, (uint8_t)(c->la_n >> 8), (uint8_t)(c->la_n >> 16), (uint8_t)lw, (uint8_t)(lw >> 8) };
    memset(fr, 0, sizeof(*fr));
    fr->kind = SEQ_FK_FPGA;
    fr->res = SEQ_RES_FPGA;
    (void)seq_frame_add(fr, b, sizeof(b));
}

int seq_cap_plan(seq_cap_t *c, const seq_cap_facts_t *f, int64_t first_win_ns, uint32_t bit_ns, seq_frame_t *fr,
                 char *reason, size_t rcap, char *msg, size_t mcap)
{
    char m[SEQ_MSG_MAX];
    const unsigned gw = f->gw ? f->gw : 255u;
    if (gw < SEQ_CAP_MIN_GW) {
        snprintf(m, sizeof(m), "capture: a run's capture needs gateware %u or later; this pod runs %u", SEQ_CAP_MIN_GW, gw);
        return refuse(reason, rcap, "gateware", msg, mcap, m);
    }
    if (c->adc_on && !f->adc)
        return refuse(reason, rcap, "board", msg, mcap, "capture: this pod cannot capture the ADC (a digital board, or the analog module is off)");
    const uint32_t top_hz = (c->adc_on && gw < SEQ_CAP_FULL_GW) ? SEQ_CAP_LA_OLD_DUAL_HZ : SEQ_CAP_LA_MAX_HZ;
    const uint32_t min_div = SEQ_CAP_CLK_HZ / top_hz;
    if (c->la_mask) {
        if (c->la_req_hz && (double)c->la_req_hz > (double)top_hz * 1.001) {
            snprintf(m, sizeof(m), "capture: the LA runs at most %lu MS/s in a run's capture%s (asked %lu Hz)", (unsigned long)(top_hz / 1000000u),
                     top_hz < SEQ_CAP_LA_MAX_HZ ? " with the ADC on this gateware" : "", (unsigned long)c->la_req_hz);
            return refuse(reason, rcap, "rate", msg, mcap, m);
        }
        c->la_div = c->la_req_hz ? div_of(c->la_req_hz, min_div) : min_div;
    }
    if (c->adc_on) {
        const bool fast = gw >= ADC_FAST_MIN_GW;
        if (c->adc_req_hz > (fast ? 444444u : 400500u))
            return refuse(reason, rcap, "rate", msg, mcap, fast ? "capture: ADC maximum is 444444 S/s"
                                                               : "capture: the ADC runs at most 400000 S/s");
        c->adc_div = c->adc_req_hz ? div_of(c->adc_req_hz, fast ? ADC_FAST_DIV : ADC_DEFAULT_DIV)
                                     : ADC_DEFAULT_DIV;
    }
    /* the start write's cost (its length does not depend on the counts) */
    c->la_n = c->adc_n = 1;
    put_frame(c, fr, gw);
    uint32_t exec = 0;
    seq_frame_cost(fr, bit_ns, &c->comp_ns, &exec);
    c->comp_ns += SEQ_CAP_START_LAT_NS;
    c->win_ns = exec + SEQ_GUARD_NS;
    if (c->win_ns > SEQ_WINDOW_MAX_NS) {
        snprintf(m, sizeof(m), "capture: the start write would mask interrupts for %lu us, at most %u (a slow FPGA link: update the gateware)",
                 (unsigned long)(c->win_ns / 1000u), SEQ_WINDOW_MAX_NS / 1000u);
        return refuse(reason, rcap, "gateware", msg, mcap, m);
    }
    const uint32_t avail = f->dac_bytes >= PSRAM_USABLE_BYTES ? 0u : PSRAM_USABLE_BYTES - f->dac_bytes;
    const int64_t end = c->body_end_ns + (int64_t)c->post_us * 1000;
    for (;;) {
        c->pre_ns = c->pre_req_us * 1000u;
        c->start_ns = start_for(c);
        /* the start's window ends a loop's margin before the body's first window (the trigger, a step at t0) */
        const int64_t over = c->start_ns - (int64_t)c->comp_ns + (int64_t)exec + SEQ_CHAIN_MARGIN_NS - first_win_ns;
        if (over > 0) {
            c->pre_ns += (uint32_t)((over + 999) / 1000 * 1000);
            c->start_ns = start_for(c);
        }
        c->adc_want = c->adc_div ? want_n(c, c->adc_div, end) : 0u;
        c->adc_n = c->adc_want;
        if (c->adc_n > SEQ_CAP_STREAM_MAX_N) c->adc_n = SEQ_CAP_STREAM_MAX_N;
        if (c->adc_n > avail / 2u) c->adc_n = avail / 2u;
        c->la_want = c->la_div ? want_n(c, c->la_div, end) : 0u;
        c->la_n = 0;
        if (c->la_div) {
            uint32_t room = (avail - 2u * c->adc_n) / 2u;
            if (room > SEQ_CAP_STREAM_MAX_N) room = SEQ_CAP_STREAM_MAX_N;
            /* the burst buffer: a raw capture longer than it holds at this rate would overflow */
            const uint32_t most = la_psram_max_samples_at(SEQ_CAP_CLK_HZ, (float)SEQ_CAP_CLK_HZ / (float)c->la_div, room);
            c->la_n = c->la_want < most ? c->la_want : most;
            /* no rate given: the fastest that holds the whole window */
            const uint32_t dmax = c->auto_div_max ? c->auto_div_max : SEQ_CAP_DIV_MAX;
            if (c->auto_rate && c->la_n < c->la_want && c->la_div < dmax) {
                uint32_t d = c->la_div + (c->la_div < 16u ? 1u : c->la_div / 16u);
                c->la_div = d > dmax ? dmax : d;
                continue;
            }
        }
        break;
    }
    /* the bus: the streams together, a resident DAC waveform playing */
    psram_request_t rq = { .la_samples = c->la_n, .adc_samples = c->adc_n, .dac_bytes = f->dac_bytes,
                           .la_rate_hz = c->la_div ? SEQ_CAP_CLK_HZ / c->la_div : 0u,
                           .adc_rate_hz = c->adc_div ? SEQ_CAP_CLK_HZ / c->adc_div : 0u,
                           .dac_rate_hz = f->dac_bytes ? 873000u : 0u };
    if (rq.la_rate_hz > (uint32_t)LA_PSRAM_DRAIN_HZ) rq.la_rate_hz = (uint32_t)LA_PSRAM_DRAIN_HZ;
    const psram_layout_t lo = psram_plan(&rq);
    if (lo.status == PSRAM_ALLOC_ERR_BANDWIDTH)
        return refuse(reason, rcap, "bandwidth", msg, mcap, "capture: the streams together (with the DAC waveform playing from the PSRAM) are more than the PSRAM bus takes; lower a rate or stop the DAC");
    c->adc_base = lo.adc_base;
    /* it must reach t0: what comes after is the run */
    if ((c->la_div && (double)c->la_n <= seq_cap_t0_sample(c, 0, c->la_div) + 1.0) ||
        (c->adc_div && (double)c->adc_n <= seq_cap_t0_sample(c, 0, c->adc_div) + 1.0) || lo.status != PSRAM_ALLOC_OK) {
        snprintf(m, sizeof(m), "capture: the sample memory%s does not reach t0 at this rate; lower the rate or pre",
                 f->dac_bytes ? " (less a resident DAC waveform)" : "");
        return refuse(reason, rcap, "memory", msg, mcap, m);
    }
    c->err = (c->la_n < c->la_want || c->adc_n < c->adc_want) ? SEQ_CAPE_MEMORY : SEQ_CAPE_NONE;
    c->back_ns = (uint32_t)(-c->start_ns) + c->comp_ns;
    const uint64_t la_clk = (uint64_t)c->la_n * c->la_div, adc_clk = (uint64_t)c->adc_n * c->adc_div;
    c->dur_ms = (uint32_t)(((la_clk > adc_clk ? la_clk : adc_clk) + SEQ_CAP_CLK_HZ / 1000u - 1u) / (SEQ_CAP_CLK_HZ / 1000u));
    put_frame(c, fr, gw);
    return 0;
}

/* Prepare's capture step (seq_run.h): the plan from what prepare left in c (x_first, x_bit, x_f), its start frame
   into the run's pool. 0, or SEQ_E_CAPTURE / SEQ_E_TOO_MANY_STEPS with e filled (the caller frees the run). */
int seq_cap_prep(seq_run_t *r, seq_err_t *e)
{
    seq_cap_t *c = &r->cap;
    seq_frame_t fr;
    char why[SEQ_MSG_MAX] = "", reason[12] = "";
    if (seq_cap_plan(c, &c->x_f, c->x_first, c->x_bit, &fr, reason, sizeof(reason), why, sizeof(why)) != 0) {
        if (e->code) return e->code;
        e->code = SEQ_E_CAPTURE;
        e->step = -1;
        snprintf(e->msg, sizeof(e->msg), "%s", why);
        snprintf(e->fix, sizeof(e->fix), "%s", !strcmp(reason, "rate") ? "lower the rate" :
                 !strcmp(reason, "memory") ? "lower the rate, pre or post" :
                 !strcmp(reason, "bandwidth") ? "lower a rate, or stop the DAC waveform" :
                 !strcmp(reason, "gateware") ? "update the pod's firmware and gateware" : "capture the LA only, or switch the analog module on");
        snprintf(e->bp, sizeof(e->bp), "%s", reason);
        return e->code;
    }
    r->pool_len = (r->pool_len + 3u) & ~3u;   /* as prepare's frame_store */
    const size_t n = offsetof(seq_frame_t, b) + fr.len + fr.plen;
    if (r->pool_len + n > r->pool_cap || r->pool_len + n >= SQ_NONE - 1u) {
        if (e->code) return e->code;
        e->code = SEQ_E_TOO_MANY_STEPS;
        e->step = -1;
        snprintf(e->msg, sizeof(e->msg), "the pod is out of memory");
        snprintf(e->fix, sizeof(e->fix), "try again");
        return e->code;
    }
    memcpy(r->pool + r->pool_len, &fr, n);
    c->frame = (uint16_t)r->pool_len;
    r->pool_len += (uint32_t)n;
    return 0;
}
