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

#if defined(__wasm__)
#define EXPORT(name) __attribute__((export_name(name)))
#else
#define EXPORT(name)
#endif

uint32_t sdw_out_text(const char *s, size_t n);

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
