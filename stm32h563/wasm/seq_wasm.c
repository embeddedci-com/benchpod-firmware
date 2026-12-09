/* seq_wasm.c: the timed-sequence compiler (../src/seq_compile.c, seq_lex.c, seq_eval.c) behind the
 * same WASM ABI as sd_wasm.c (README.md). One export:
 *
 *   seq_compile(src_ptr, len, line_offset) -> out_len     JSON at out_ptr():
 *     {"ok":true,"prog_bytes":N,"steps":N,"params":[{"name":"x","required":true}]}
 *     {"ok":false,"code":"seq_compile_error","line":L,"col":C,"message":"...","fix":"..."}
 *
 * The pod runs the same C in its xip_seq image, so the SDK reports the pod's own messages before
 * anything is sent. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "sd_wasm.h"
#include "seq_prog.h"
#include "seq_run.h"
#include "seq_builtins.h"
#include "bp_json.h"
#include <stdio.h>

#if defined(__wasm__)
#define EXPORT(name) __attribute__((export_name(name)))
#else
#define EXPORT(name)
#endif

uint32_t sdw_out_text(const char *s, size_t n);
void sdw_out_begin(void);
void sdw_out_put(const char *s, size_t n);
uint32_t sdw_out_finish(void);
void *sdw_alloc(uint32_t n);
void sdw_free(void *p);

static _Alignas(8) uint8_t g_work[SEQ_CC_WORK];
static _Alignas(8) uint8_t g_prog[SQ_PROG_MAX];
static char g_text[2048 + 64 * 40];
static size_t g_n;

static void ch(char c) { if (g_n + 1 < sizeof(g_text)) g_text[g_n++] = c; }
static void lit(const char *s) { while (*s) ch(*s++); }
static void num(unsigned u) {
    char d[12]; unsigned n = 0;
    do { d[n++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    while (n) ch(d[--n]);
}
static void jstr(const char *s) {
    ch('"');
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { ch('\\'); ch((char)c); }
        else if (c == '\n') lit("\\n");
        else if (c < 0x20) { lit("\\u00"); ch("0123456789abcdef"[c >> 4]); ch("0123456789abcdef"[c & 15]); }
        else ch((char)c);
    }
    ch('"');
}

static const char *code_name(int c)
{
    switch (c) {
    case SEQ_E_SYNTAX: return "seq_compile_error";
    case SEQ_E_UNKNOWN_BUILTIN: return "seq_unknown_builtin";
    case SEQ_E_NOT_YET: return "seq_not_supported_yet";
    case SEQ_E_BAD_ARG: return "seq_bad_argument";
    case SEQ_E_TOO_MANY_STEPS: return "seq_too_many_steps";
    case SEQ_E_NOT_TIMED: return "seq_step_not_timed";
    case SEQ_E_TIME_BACKWARDS: return "seq_time_backwards";
    case SEQ_E_TOO_LONG: return "seq_too_long";
    default: return "seq_compile_error";
    }
}

EXPORT("seq_compile") uint32_t seqw_compile(const char *src, uint32_t len, int32_t line_offset)
{
    size_t plen = 0;
    seq_err_t err;
    memset(&err, 0, sizeof(err));
    g_n = 0;
    int rc = seq_compile(g_work, sizeof(g_work), src, len, line_offset, g_prog, sizeof(g_prog), &plen, &err);
    if (rc != 0) {
        lit("{\"ok\":false,\"code\":"); jstr(code_name(rc));
        lit(",\"line\":"); num(err.line); lit(",\"col\":"); num(err.col);
        lit(",\"message\":"); jstr(err.msg); lit(",\"fix\":"); jstr(err.fix); ch('}');
    } else {
        lit("{\"ok\":true,\"prog_bytes\":"); num((unsigned)plen);
        lit(",\"steps\":"); num(sq_nsteps(g_prog)); lit(",\"params\":[");
        bool first = true;
        uint32_t o = SQ_HDR_SIZE;
        while (o + 4u <= plen) {
            const uint8_t *r = g_prog + o;
            if (sq_u16(r) < 4u) break;
            if (r[2] == SQ_REC_PARAM) {
                if (!first) ch(',');
                first = false;
                lit("{\"name\":"); jstr((const char *)g_prog + sq_u16(r + 4) + 4);
                lit(",\"required\":"); lit(sq_u16(r + 6) == SQ_NONE ? "true" : "false"); ch('}');
            }
            o += sq_u16(r);
        }
        lit("]}");
    }
    g_text[g_n] = 0;
    return sdw_out_text(g_text, g_n);
}

/* ---- seq_plan: compile, bind the arguments, resolve the names, build every command, plan the times ----
 *
 *   seq_plan(src, len, args, args_len, wiring, wiring_len) -> out_len     JSON at out_ptr():
 *     {"ok":true,"steps":[{"i":0,"line":5,"builtin":"gpio.high","cmd":"gpio","class":"F","section":"body",
 *                          "planned_us":0,"request":{...}}],"total_us":N}
 *     {"ok":false,"code":"seq_bad_argument","step":2,"line":7,"col":5,"message":"...","fix":"..."}
 *
 * Everything that needs no live pod: no gate checks (those need the pod's state), no clock. args is the run
 * request's args object, wiring a map of names to "LA5" or "3v3" (either may be empty). */
static char g_args[4096], g_wiring[4096];

static void *plan_alloc(size_t n) { void *p = sdw_alloc((uint32_t)n); if (p) memset(p, 0, n); return p; }
static void plan_release(void *p) { sdw_free(p); }
static int plan_wire(void *ctx, const char *name, char *out, size_t cap)
{
    (void)ctx;
    return g_wiring[0] && bp_json_get(g_wiring, name, out, cap) && out[0] ? 0 : -1;
}

static void put(const char *s) { sdw_out_put(s, strlen(s)); }
static void putn(unsigned long v) { char t[24]; snprintf(t, sizeof(t), "%lu", v); put(t); }
static void putj(const char *s)
{
    char t[2];
    sdw_out_put("\"", 1);
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') sdw_out_put("\\", 1);
        if ((unsigned char)*s < 0x20) { put("?"); continue; }
        t[0] = *s; sdw_out_put(t, 1);
    }
    sdw_out_put("\"", 1);
}

EXPORT("seq_plan") uint32_t seqw_plan(const char *src, uint32_t len, const char *args, uint32_t alen, const char *wiring, uint32_t wlen)
{
    size_t plen = 0;
    seq_err_t err;
    memset(&err, 0, sizeof(err));
    sdw_out_begin();
    g_args[0] = g_wiring[0] = '\0';
    if (args && alen && alen < sizeof(g_args)) { memcpy(g_args, args, alen); g_args[alen] = '\0'; }
    if (wiring && wlen && wlen < sizeof(g_wiring)) { memcpy(g_wiring, wiring, wlen); g_wiring[wlen] = '\0'; }
    int rc = seq_compile(g_work, sizeof(g_work), src, len, 0, g_prog, sizeof(g_prog), &plen, &err);
    seq_run_t r;
    memset(&r, 0, sizeof(r));
    if (rc == 0) {
        const seq_hooks_t h = { NULL, NULL, NULL, NULL, NULL, NULL, plan_wire, plan_alloc, plan_release, NULL };
        rc = seq_prepare(&r, &h, g_prog, plen, g_args[0] ? g_args : NULL, &err);
    }
    if (rc != 0) {
        put("{\"ok\":false,\"code\":"); putj(code_name(rc));
        put(",\"step\":"); putn(err.step < 0 ? 0ul : (unsigned long)err.step);
        put(",\"line\":"); putn(err.line); put(",\"col\":"); putn(err.col);
        put(",\"message\":"); putj(err.msg); put(",\"fix\":"); putj(err.fix); put("}");
        return sdw_out_finish();
    }
    static const char *const sec[] = { "setup", "body", "finally" };
    put("{\"ok\":true,\"steps\":[");
    bool first = true;
    uint64_t end_ticks = 0;
    for (unsigned i = 0; i < r.nsteps; i++) {
        const seq_pstep_t *st = &r.steps[i];
        if (st->sec != SQ_SEC_SETUP && st->t > end_ticks) end_ticks = st->t;
        if (st->kind != SQ_K_CALL) continue;
        const seq_bname_t *bn = &k_seq_names[st->bi];
        const char *req = r.pool + st->req_off;
        char verb[24];
        unsigned vn = 0;
        while (req[8 + vn] && req[8 + vn] != '"' && vn + 1 < sizeof(verb)) { verb[vn] = req[8 + vn]; vn++; }
        verb[vn] = '\0';
        if (!first) put(",");
        first = false;
        put("{\"i\":"); putn(i); put(",\"line\":"); putn(st->line); put(",\"builtin\":");
        putj(bn->name);
        put(",\"cmd\":"); putj(verb);
        put(",\"class\":\""); { char c[2] = { "FBPRWS"[bn->cls < 6 ? bn->cls : 0], 0 }; put(c); }
        put("\",\"section\":"); putj(sec[st->sec < 3 ? st->sec : 2]);
        put(",\"planned_us\":"); putn((unsigned long)(st->sec == SQ_SEC_SETUP ? 0 : st->t * 1000000ull / SEQ_TICKS_PER_S));
        put(",\"request\":");
        sdw_out_put(req, st->req_len);
        put("}");
    }
    put("],\"total_us\":"); putn((unsigned long)(end_ticks * 1000000ull / SEQ_TICKS_PER_S)); put("}");
    seq_run_free(&r);
    return sdw_out_finish();
}
