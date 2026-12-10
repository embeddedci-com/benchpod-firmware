/* ============================================================================
 * sensor_def_up.c: sensor_define and sensor_stimulus after their upload (sensor_port.h).
 *
 * Runs from the W25Q on the pod (the prog image, with the compilers: xip_prog_mod.c), so none of it takes
 * internal flash: compile, keep the program at its own size, initialize the instance (or the stimulus) and write
 * the reply. The manager (sensor_mgr.c) keeps the upload before and installs the result after. No static state;
 * the JSON writer, the allocator and the instance code are internal and called as usual.
 * ========================================================================== */
#include "sensor_port.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *kind_name(sd_kind_t k)
{
    static const char *const n[] = { [SD_KIND_I2C] = "i2c", [SD_KIND_SPI] = "spi", [SD_KIND_UART] = "uart", [SD_KIND_ANALOG] = "analog" };
    return (unsigned)k < sizeof(n) / sizeof(n[0]) && n[k] ? n[k] : "none";
}

/* An unsigned 64-bit value in decimal (newlib-nano printf has no %lld). */
static void u64_dec(unsigned long long v, char *out, size_t cap, unsigned min_digits)
{
    char t[24];
    unsigned n = 0;
    do { t[n++] = (char)('0' + (int)(v % 10u)); v /= 10u; } while (v && n < sizeof(t));
    while (n < min_digits && n < sizeof(t)) t[n++] = '0';
    size_t i = 0;
    while (n && i + 1 < cap) out[i++] = t[--n];
    out[i] = '\0';
}

/* A double as JSON, as sensor_mgr.c writes it: integers as integers, else up to 6 decimals, NaN/inf null. */
static void emit_num(bp_emit_t *e, double v)
{
    if (!(v == v) || v > 9.0e15 || v < -9.0e15) { bp_emit_raw(e, "null"); return; }
    const bool neg = v < 0;
    const double a = neg ? -v : v;
    unsigned long long whole = (unsigned long long)floor(a);
    unsigned long long frac = (unsigned long long)llround((a - (double)whole) * 1e6);
    if (frac >= 1000000u) { whole++; frac -= 1000000u; }
    char w[24], f[24];
    u64_dec(whole, w, sizeof(w), 1);
    if (frac == 0) { bp_emit(e, "%s%s", (neg && whole) ? "-" : "", w); return; }
    u64_dec(frac, f, sizeof(f), 6);
    for (int i = 5; i > 0 && f[i] == '0'; i--) f[i] = '\0';
    bp_emit(e, "%s%s.%s", neg ? "-" : "", w, f);
}

static void emit_strn(bp_emit_t *e, const char *s, size_t n)
{
    char tmp[136];
    if (n >= sizeof(tmp)) n = sizeof(tmp) - 1;
    if (n) memcpy(tmp, s, n);
    tmp[n] = '\0';
    bp_emit_jstr(e, tmp);
}

static void emit_params(bp_emit_t *e, sd_inst_t *in)
{
    const unsigned np = sd_n_params(in);
    bp_emit_raw(e, ",\"params\":[");
    for (unsigned i = 0; i < np; i++) {
        sd_param_info_t pi;
        if (sd_param_info(in, i, &pi) != SD_OK) continue;
        /* the reply must stay whole: cut the list (and say so) before it would not fit */
        if (e->cap - e->len < 160u) { bp_emit_raw(e, "],\"params_cut\":true"); return; }
        bp_emit_raw(e, i ? ",{\"key\":" : "{\"key\":");
        emit_strn(e, pi.key, pi.key_len);
        bp_emit_raw(e, ",\"unit\":");
        emit_strn(e, pi.unit ? pi.unit : "", pi.unit ? pi.unit_len : 0);
        bp_emit_raw(e, ",\"min\":"); emit_num(e, pi.min);
        bp_emit_raw(e, ",\"max\":"); emit_num(e, pi.max);
        bp_emit_raw(e, ",\"default\":"); emit_num(e, pi.def);
        bp_emit_raw(e, "}");
    }
    bp_emit_raw(e, "]");
}

/* The compiler's error as the reply's text. */
static int bad(char *err, size_t cap, const char *what, const sd_err_t *se)
{
    char m[160];
    if (se) sd_err_format(se, m, sizeof(m));
    snprintf(err, cap, "invalid %s%s%s", what, se ? ": " : "", se ? m : "");
    return -1;
}

int sd_define_up(sd_define_args_t *a)
{
    a->prog = NULL;
    a->plen = 0;
    void *prog = sensor_port_alloc(SD_PROG_MAX);
    void *work = sensor_port_alloc(SD_COMPILE_WORK);
    if (!prog || !work) {
        sensor_port_free(prog); sensor_port_free(work);
        snprintf(a->err, a->cap, "out of memory: compiling needs %lu bytes, %lu free",
                 (unsigned long)(SD_PROG_MAX + SD_COMPILE_WORK + sizeof(sd_inst_t)), (unsigned long)sensor_port_heap_free());
        return -1;
    }
    size_t plen = 0;
    sd_err_t se;
    int rc = sd_compile(a->json, a->json_len, prog, SD_PROG_MAX, work, SD_COMPILE_WORK, &plen, &se);
    sensor_port_free(work);
    if (rc != SD_OK) { sensor_port_free(prog); return bad(a->err, a->cap, "definition", &se); }
    uint8_t *p = sensor_port_alloc(plen);   /* the program at its own size */
    if (!p) {
        sensor_port_free(prog);
        snprintf(a->err, a->cap, "out of memory: the program needs %lu bytes", (unsigned long)plen);
        return -1;
    }
    memcpy(p, prog, plen);
    sensor_port_free(prog);
    if (sd_inst_init(a->in, p, plen, &se) != SD_OK) { sensor_port_free(p); return bad(a->err, a->cap, "definition", &se); }
    a->prog = p;
    a->plen = plen;

    bp_emit_t *e = a->e;
    const sd_kind_t kind = sd_kind(a->in);
    size_t nl = 0, ll = 0;
    const char *nm = sd_name(a->in, &nl), *lb = sd_label(a->in, &ll);
    bp_emit_raw(e, "\"instance\":");
    bp_emit_jstr(e, a->inst);
    bp_emit(e, ",\"kind\":\"%s\",\"name\":", kind_name(kind));
    emit_strn(e, nm, nl);
    bp_emit_raw(e, ",\"label\":");
    emit_strn(e, lb, ll);
    bp_emit(e, ",\"program_bytes\":%lu", (unsigned long)plen);
    if (a->dry_run) bp_emit_raw(e, ",\"dry_run\":true");
    if (kind == SD_KIND_I2C || kind == SD_KIND_SPI) {
        sd_bus_info_t bi;
        if (sd_bus_info(a->in, &bi) == SD_OK && kind == SD_KIND_I2C) {
            bp_emit(e, ",\"i2c\":{\"address\":\"0x%02X\",\"alt_addresses\":[", bi.address);
            for (unsigned k = 0; k < bi.n_alt; k++) bp_emit(e, "%s\"0x%02X\"", k ? "," : "", bi.alt[k]);
            bp_emit_raw(e, "]}");
        } else if (kind == SD_KIND_SPI) {
            bp_emit(e, ",\"spi\":{\"mode\":%u}", bi.spi_mode);
        }
    } else if (kind == SD_KIND_UART) {
        sd_uart_info_t ui;
        if (sd_uart_info(a->in, &ui) == SD_OK)
            bp_emit(e, ",\"uart\":{\"baud\":%lu,\"format\":\"%u%c%u\"}", (unsigned long)ui.baud, ui.data_bits,
                    ui.parity ? ui.parity : 'N', ui.stop_bits);
    } else if (kind == SD_KIND_ANALOG) {
        sd_analog_info_t ai;
        if (sd_analog_info(a->in, &ai) == SD_OK) {
            bp_emit(e, ",\"analog\":{\"output\":\"%s\",\"min\":", ai.current ? "current" : "voltage");
            emit_num(e, ai.min);
            bp_emit_raw(e, ",\"max\":");
            emit_num(e, ai.max);
            bp_emit_raw(e, "}");
        }
    }
    emit_params(e, a->in);
    return 1;
}

int sd_stim_define_up(sd_stim_define_args_t *a)
{
    a->prog = NULL;
    a->plen = 0;
    void *prog = sensor_port_alloc(SD_STIM_MAX);
    if (!prog) { snprintf(a->err, a->cap, "out of memory: compiling needs %u bytes", SD_STIM_MAX); return -1; }
    size_t plen = 0;
    sd_err_t se;
    if (sd_stim_compile(a->json, a->json_len, prog, SD_STIM_MAX, &plen, &se) != SD_OK) { sensor_port_free(prog); return bad(a->err, a->cap, "stimulus", &se); }
    sd_stim_t st;
    if (sd_stim_init(&st, prog, plen) != SD_OK) { sensor_port_free(prog); return bad(a->err, a->cap, "stimulus", NULL); }
    bp_emit_t *e = a->e;
    bp_emit(e, "\"program_bytes\":%lu,\"signals\":[", (unsigned long)plen);
    const unsigned ns = sd_stim_n_signals(&st);
    for (unsigned i = 0; i < ns; i++) {
        const char *ip, *pp;
        size_t il, pl;
        if (sd_stim_signal(&st, i, &ip, &il, &pp, &pl) != SD_OK) continue;
        char sig[72];
        snprintf(sig, sizeof(sig), "%.*s%s%.*s", (int)il, ip ? ip : "", il ? "." : "", (int)pl, pp);
        if (i) bp_emit_raw(e, ",");
        bp_emit_jstr(e, sig);
    }
    bp_emit(e, "],\"faults\":%u,\"duration_s\":", sd_stim_n_faults(&st));
    emit_num(e, sd_stim_duration_s(&st));
    bp_emit(e, ",\"repeat\":%s", sd_stim_repeats(&st) ? "true" : "false");
    if (a->dry_run) { bp_emit_raw(e, ",\"dry_run\":true"); sensor_port_free(prog); return 1; }
    uint8_t *p = sensor_port_alloc(plen);   /* at its own size when the heap has it */
    if (p) { memcpy(p, prog, plen); sensor_port_free(prog); } else p = prog;
    a->prog = p;
    a->plen = plen;
    return 1;
}
