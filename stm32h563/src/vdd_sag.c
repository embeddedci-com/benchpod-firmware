/* vdd_sag.c: see vdd_sag.h. */
#include "vdd_sag.h"

#include <stddef.h>
#include <string.h>

#define VDD_SAG_MAGIC   0x56445331u   /* "VDS1": change it with the struct */
#define VREFINT_CAL_MV  3300u         /* VREF+ when ST measured VREFINT_CAL (DS14258 table 27) */

_Static_assert(offsetof(vdd_sag_t, check) % 4u == 0u &&
               sizeof(vdd_sag_t) == offsetof(vdd_sag_t, check) + 4u, "no padding in the checked words");

/* Rotate and xor over the words before `check`: a few cycles each, for the interrupt. */
static uint32_t checksum(const vdd_sag_t *r)
{
    uint32_t h = 0x5A6E1D27u;
    for (size_t i = 0; i < offsetof(vdd_sag_t, check); i += 4u) {
        uint32_t w;
        memcpy(&w, (const uint8_t *)r + i, sizeof(w));
        h = ((h << 5) | (h >> 27)) ^ w;
    }
    return h;
}

static void seal(vdd_sag_t *r) { r->check = checksum(r); }

static void start(vdd_sag_t *r, uint32_t now_ms)
{
    if (r->low) return;
    r->low = 1u;
    r->pvd = 0u;
    r->sags++;
    r->last_ms = now_ms;
    r->sag_mv = 0u;
    r->vin_mv = 0u;
}

uint16_t vdd_sag_mv(uint16_t cal, uint32_t raw)
{
    if (cal == 0u || cal == 0xFFFFu || raw == 0u || raw > 4095u) return 0u;
    uint32_t mv = (VREFINT_CAL_MV * cal) / raw;
    return (mv < VDD_SAG_MIN_VALID_MV || mv > VDD_SAG_MAX_VALID_MV) ? 0u : (uint16_t)mv;
}

vdd_level_t vdd_sag_level(uint32_t mv)
{
    if (mv == 0u) return VDD_LEVEL_UNKNOWN;
    if (mv < VDD_SAG_LOW_MV) return VDD_LEVEL_LOW;
    return mv < VDD_SAG_OK_MV ? VDD_LEVEL_MARGINAL : VDD_LEVEL_OK;
}

bool vdd_sag_boot(vdd_sag_t *r, bool power_lost, vdd_sag_t *prev)
{
    const bool kept = r->magic == VDD_SAG_MAGIC && r->check == checksum(r);
    if (kept) *prev = *r;
    else      memset(prev, 0, sizeof(*prev));
    const bool brownout = kept && power_lost;
    memset(r, 0, sizeof(*r));
    r->magic = VDD_SAG_MAGIC;
    r->brownouts = prev->brownouts + (brownout ? 1u : 0u);
    seal(r);
    return brownout;
}

void vdd_sag_note_pvd(vdd_sag_t *r, uint32_t now_ms)
{
    start(r, now_ms);
    r->pvd_trips++;
    r->pvd = 1u;
    seal(r);
}

void vdd_sag_step(vdd_sag_t *r, bool pvd_low, uint32_t mv, uint32_t now_ms)
{
    const vdd_level_t lvl = vdd_sag_level(mv);
    /* The PVD was already low when its interrupt was turned on: there was no edge to count. */
    if (pvd_low && !(r->low && r->pvd)) vdd_sag_note_pvd(r, now_ms);
    if (lvl == VDD_LEVEL_LOW) start(r, now_ms);
    if (mv != 0u && (r->min_mv == 0u || mv < r->min_mv)) r->min_mv = (uint16_t)mv;
    if (r->low) {
        /* A reading back at a normal level says nothing about how deep the sag went. */
        if ((lvl == VDD_LEVEL_LOW || lvl == VDD_LEVEL_MARGINAL) && (r->sag_mv == 0u || mv < r->sag_mv))
            r->sag_mv = (uint16_t)mv;
        if (!pvd_low && (lvl == VDD_LEVEL_OK ||
                         (lvl == VDD_LEVEL_UNKNOWN && r->min_mv == 0u &&
                          (uint32_t)(now_ms - r->last_ms) >= VDD_SAG_NO_ADC_MS)))
            r->low = 0u;
    }
    seal(r);
}

void vdd_sag_note_vin(vdd_sag_t *r, uint32_t sag, uint32_t vin_mv)
{
    if (r->sags != sag || vin_mv > 0xFFFFu) return;
    r->vin_mv = (uint16_t)vin_mv;
    seal(r);
}

/* `"key":1234` or `"key":null` for 0 (not measured). */
static void emit_mv(bp_emit_t *e, const char *key, unsigned mv)
{
    if (mv) bp_emit(e, "\"%s\":%u", key, mv);
    else    bp_emit(e, "\"%s\":null", key);
}

/* What the two boots share: the lowest reading, the count, and the last sag's numbers. */
static void emit_record(bp_emit_t *e, const vdd_sag_t *r)
{
    emit_mv(e, "min_mv", r->min_mv);
    bp_emit(e, ",\"low\":%s,\"sags\":%lu", r->low ? "true" : "false", (unsigned long)r->sags);
    if (r->sags == 0u) return;
    bp_emit_raw(e, ",");
    emit_mv(e, "sag_mv", r->sag_mv);
    bp_emit_raw(e, ",");
    emit_mv(e, "sag_vin_mv", r->vin_mv);
    bp_emit(e, ",\"sag_pvd\":%s", r->pvd ? "true" : "false");
}

void vdd_sag_emit(bp_emit_t *e, const vdd_sag_t *r, const vdd_sag_t *prev, bool brownout,
                  uint32_t now_ms)
{
    bp_emit_raw(e, "\"vdd\":{");
    emit_record(e, r);
    if (r->sags) bp_emit(e, ",\"sag_s_ago\":%lu", (unsigned long)((now_ms - r->last_ms) / 1000u));
    bp_emit(e, ",\"brownout\":%s,\"brownouts\":%lu,\"prev\":", brownout ? "true" : "false",
            (unsigned long)r->brownouts);
    if (prev->magic == VDD_SAG_MAGIC) {
        bp_emit_raw(e, "{");
        emit_record(e, prev);
        if (prev->sags) bp_emit(e, ",\"sag_uptime_s\":%lu", (unsigned long)(prev->last_ms / 1000u));
        bp_emit_raw(e, "}");
    } else {
        bp_emit_raw(e, "null");
    }
    bp_emit_raw(e, "}");
}
