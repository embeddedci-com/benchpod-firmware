/* seq_lex.c — see seq_lex.h. Runs from the xip_seq image (no .data, no .bss). */
#include "seq_lex.h"
#include "sensor_def_int.h"   /* sd_parse_number */

#include <string.h>

void seq_lex_init(seq_lex_t *lx, const char *src, size_t len)
{
    memset(lx, 0, sizeof(*lx));
    lx->src = src;
    lx->len = (uint32_t)len;
    lx->line = 1;
    lx->col = 1;
    lx->depth = 1;                 /* indent[0] = 0 */
    lx->at_line_start = 1;
    lx->nl_emitted = 1;
}

static int is_id0(int c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
static int is_dig(int c) { return c >= '0' && c <= '9'; }

static int peekc(const seq_lex_t *lx, uint32_t off)
{
    return lx->pos + off < lx->len ? (unsigned char)lx->src[lx->pos + off] : -1;
}

static void adv(seq_lex_t *lx)
{
    if (lx->pos >= lx->len) return;
    if (lx->src[lx->pos] == '\n') { lx->line++; lx->col = 1; }
    else lx->col++;
    lx->pos++;
}

static void fail(seq_lex_t *lx, seq_tok_t *t, const char *msg)
{
    t->k = TK_ERR;
    t->line = lx->line; t->col = lx->col;
    lx->err = msg;
    lx->err_line = lx->line; lx->err_col = lx->col;
}

/* Measure the indentation of the next logical line, skipping blank and comment-only lines.
   Returns 1 with the indent in *ind and the position at the first real character, 0 at EOF. */
static int line_indent(seq_lex_t *lx, unsigned *ind)
{
    for (;;) {
        unsigned col = 0;
        for (;;) {
            int c = peekc(lx, 0);
            if (c == ' ') { col++; adv(lx); }
            else if (c == '\t') { col = (col + 8u) & ~7u; adv(lx); }
            else if (c == '\r' || c == '\f') adv(lx);
            else break;
        }
        int c = peekc(lx, 0);
        if (c < 0) return 0;
        if (c == '#') { while (peekc(lx, 0) >= 0 && peekc(lx, 0) != '\n') adv(lx); c = peekc(lx, 0); }
        if (c == '\n') { adv(lx); continue; }
        *ind = col;
        return 1;
    }
}

void seq_lex_next(seq_lex_t *lx, seq_tok_t *t)
{
    memset(t, 0, sizeof(*t));
    if (lx->err) { t->k = TK_ERR; t->line = lx->err_line; t->col = lx->err_col; return; }
    if (lx->pending_dedent) {
        lx->pending_dedent--;
        t->k = TK_DEDENT; t->line = lx->line; t->col = lx->col;
        return;
    }
    if (lx->at_line_start && lx->paren == 0) {
        unsigned ind;
        lx->at_line_start = 0;
        if (!line_indent(lx, &ind)) {
            /* EOF: close the open blocks */
            if (!lx->nl_emitted) { lx->nl_emitted = 1; t->k = TK_NL; t->line = lx->line; t->col = lx->col; lx->at_line_start = 1; return; }
            lx->pending_dedent = (uint8_t)(lx->depth - 1u);
            lx->depth = 1;
            if (lx->pending_dedent) { lx->pending_dedent--; t->k = TK_DEDENT; t->line = lx->line; t->col = lx->col; return; }
            t->k = TK_EOF; t->line = lx->line; t->col = lx->col;
            return;
        }
        if (ind > lx->indent[lx->depth - 1u]) {
            if (lx->depth >= SEQ_LEX_INDENTS) { fail(lx, t, "the code is nested too deeply"); return; }
            lx->indent[lx->depth++] = (uint16_t)ind;
            t->k = TK_INDENT; t->line = lx->line; t->col = lx->col;
            return;
        }
        if (ind < lx->indent[lx->depth - 1u]) {
            unsigned n = 0;
            while (lx->depth > 1u && ind < lx->indent[lx->depth - 1u]) { lx->depth--; n++; }
            if (ind != lx->indent[lx->depth - 1u]) { fail(lx, t, "the indentation does not match an outer block"); return; }
            lx->pending_dedent = (uint8_t)(n - 1u);
            t->k = TK_DEDENT; t->line = lx->line; t->col = lx->col;
            return;
        }
    }

    for (;;) {
        int c = peekc(lx, 0);
        if (c == ' ' || c == '\t' || c == '\r' || c == '\f') { adv(lx); continue; }
        if (c == '#') { while (peekc(lx, 0) >= 0 && peekc(lx, 0) != '\n') adv(lx); continue; }
        if (c == '\\' && (peekc(lx, 1) == '\n' || (peekc(lx, 1) == '\r' && peekc(lx, 2) == '\n'))) {
            adv(lx); if (peekc(lx, 0) == '\r') adv(lx); adv(lx); continue;
        }
        if (c == '\n') {
            adv(lx);
            if (lx->paren) continue;
            if (lx->nl_emitted) continue;
            lx->nl_emitted = 1;
            lx->at_line_start = 1;
            t->k = TK_NL; t->line = lx->line - 1u; t->col = 1;
            return;
        }
        break;
    }

    const int c = peekc(lx, 0);
    t->line = lx->line; t->col = lx->col; t->pos = lx->pos;
    if (c < 0) {
        if (lx->paren) {   /* the end of the source inside a bracket: an error, not another NL (it looped forever) */
            fail(lx, t, "this bracket is never closed");
            lx->err_line = t->line = lx->paren_line; lx->err_col = t->col = lx->paren_col;
            return;
        }
        if (!lx->nl_emitted) { lx->nl_emitted = 1; lx->at_line_start = 1; t->k = TK_NL; return; }
        lx->at_line_start = 1;
        seq_lex_next(lx, t);   /* paren is 0: the indent branch above ends it (DEDENT or EOF), one level deep */
        return;
    }
    lx->nl_emitted = 0;

    /* strings: "..." '...' """...""" and a b prefix */
    int bytes = 0;
    uint32_t q0 = 0;
    if ((c == 'b' || c == 'B') && (peekc(lx, 1) == '"' || peekc(lx, 1) == '\'')) { bytes = 1; q0 = 1; }
    else if ((c == 'r' || c == 'R' || c == 'f' || c == 'F' || c == 'u' || c == 'U') &&
             (peekc(lx, 1) == '"' || peekc(lx, 1) == '\'')) {
        fail(lx, t, "only plain strings and b\"\" bytes are supported"); return;
    }
    if (c == '"' || c == '\'' || bytes) {
        const int q = peekc(lx, q0);
        const int triple = peekc(lx, q0 + 1) == q && peekc(lx, q0 + 2) == q;
        for (uint32_t i = 0; i < q0 + (triple ? 3u : 1u); i++) adv(lx);
        for (;;) {
            int d = peekc(lx, 0);
            if (d < 0 || (!triple && d == '\n')) { fail(lx, t, "the string is not closed"); t->line = lx->line; return; }
            if (d == '\\') { adv(lx); if (peekc(lx, 0) >= 0) adv(lx); continue; }
            if (d == q) {
                if (!triple) { adv(lx); break; }
                if (peekc(lx, 1) == q && peekc(lx, 2) == q) { adv(lx); adv(lx); adv(lx); break; }
            }
            adv(lx);
        }
        t->k = bytes ? TK_BYTES : TK_STR;
        t->len = lx->pos - t->pos;
        return;
    }

    if (is_id0(c)) {
        while (is_id0(peekc(lx, 0)) || is_dig(peekc(lx, 0))) adv(lx);
        t->k = TK_NAME; t->len = lx->pos - t->pos;
        if (t->len > SEQ_LEX_NAME_MAX) {   /* cut, two long names with the same start would be one */
            lx->err = "this name is too long: at most 31 characters";
            lx->err_line = t->line; lx->err_col = t->col;
            t->k = TK_ERR;
        }
        return;
    }

    if (is_dig(c) || (c == '.' && is_dig(peekc(lx, 1)))) {
        char buf[48];
        unsigned n = 0;
        if (c == '0' && (peekc(lx, 1) == 'x' || peekc(lx, 1) == 'X')) {
            adv(lx); adv(lx);
            double v = 0; unsigned digits = 0;
            for (;;) {
                int d = peekc(lx, 0), h;
                if (d == '_') { adv(lx); continue; }
                if (d >= '0' && d <= '9') h = d - '0';
                else if (d >= 'a' && d <= 'f') h = d - 'a' + 10;
                else if (d >= 'A' && d <= 'F') h = d - 'A' + 10;
                else break;
                v = v * 16.0 + h; digits++; adv(lx);
            }
            if (!digits || is_id0(peekc(lx, 0))) { fail(lx, t, "this is not a valid number"); return; }
            if (!(v <= 1.0e308)) { fail(lx, t, "this number is too large"); return; }
            t->k = TK_NUM; t->num = v; t->len = lx->pos - t->pos;
            return;
        }
        while (is_dig(peekc(lx, 0)) || peekc(lx, 0) == '_') { if (peekc(lx, 0) != '_' && n < sizeof(buf) - 1u) buf[n++] = (char)peekc(lx, 0); adv(lx); }
        if (peekc(lx, 0) == '.') { if (n < sizeof(buf) - 1u) buf[n++] = '.'; adv(lx);
            while (is_dig(peekc(lx, 0)) || peekc(lx, 0) == '_') { if (peekc(lx, 0) != '_' && n < sizeof(buf) - 1u) buf[n++] = (char)peekc(lx, 0); adv(lx); } }
        if (peekc(lx, 0) == 'e' || peekc(lx, 0) == 'E') {
            int s = peekc(lx, 1);
            if (is_dig(s) || ((s == '+' || s == '-') && is_dig(peekc(lx, 2)))) {
                if (n < sizeof(buf) - 1u) buf[n++] = 'e';
                adv(lx);
                if (peekc(lx, 0) == '+' || peekc(lx, 0) == '-') { if (n < sizeof(buf) - 1u) buf[n++] = (char)peekc(lx, 0); adv(lx); }
                while (is_dig(peekc(lx, 0))) { if (n < sizeof(buf) - 1u) buf[n++] = (char)peekc(lx, 0); adv(lx); }
            }
        }
        if (is_id0(peekc(lx, 0))) { fail(lx, t, "this is not a valid number (write the unit as `* ms`)"); return; }
        if (n >= sizeof(buf) - 1u) { fail(lx, t, "this number has too many digits: at most 46 characters"); return; }   /* it was cut */
        buf[n] = '\0';
        size_t used = 0;
        double v = sd_parse_number(buf, n, &used);
        if (used != n) { fail(lx, t, "this is not a valid number"); return; }
        if (!(v <= 1.0e308)) { fail(lx, t, "this number is too large"); return; }   /* 1e400 parses as infinity */
        t->k = TK_NUM; t->num = v; t->len = lx->pos - t->pos;
        return;
    }

    /* operators */
    t->k = TK_OP;
    const int d = peekc(lx, 1);
    uint32_t n = 1;
    switch (c) {
    case '(': case '[':
        t->op = c == '(' ? LX_LP : LX_LB;
        if (lx->paren == 0u) { lx->paren_line = lx->line; lx->paren_col = lx->col; }
        if (lx->paren == 255u) { fail(lx, t, "brackets nest too deeply"); return; }   /* the counter would wrap */
        lx->paren++;
        break;
    case ')': t->op = LX_RP; if (lx->paren) lx->paren--; break;
    case ']': t->op = LX_RB; if (lx->paren) lx->paren--; break;
    case '{': case '}': t->op = LX_OTHER; break;
    case ',': t->op = LX_COMMA; break;
    case '.': t->op = LX_DOT; break;
    case ':': t->op = d == '=' ? LX_OTHER : LX_COLON; if (d == '=') n = 2; break;
    case ';': t->op = LX_OTHER; break;
    case '@': t->op = LX_AT; break;
    case '+': t->op = d == '=' ? LX_OTHER : LX_PLUS; if (d == '=') n = 2; break;
    case '-': if (d == '>') { t->op = LX_ARROW; n = 2; } else if (d == '=') { t->op = LX_OTHER; n = 2; } else t->op = LX_MINUS; break;
    case '*': if (d == '*') { t->op = LX_POW; n = 2; } else if (d == '=') { t->op = LX_OTHER; n = 2; } else t->op = LX_STAR; break;
    case '/': if (d == '/') { t->op = LX_DSLASH; n = 2; } else if (d == '=') { t->op = LX_OTHER; n = 2; } else t->op = LX_SLASH; break;
    case '%': t->op = d == '=' ? LX_OTHER : LX_PERCENT; if (d == '=') n = 2; break;
    case '=': if (d == '=') { t->op = LX_EQ; n = 2; } else t->op = LX_ASSIGN; break;
    case '!': if (d == '=') { t->op = LX_NE; n = 2; } else t->op = LX_OTHER; break;
    case '<': if (d == '=') { t->op = LX_LE; n = 2; } else if (d == '<') { t->op = peekc(lx, 2) == '=' ? LX_OTHER : LX_SHL; n = peekc(lx, 2) == '=' ? 3 : 2; } else t->op = LX_LT; break;
    case '>': if (d == '=') { t->op = LX_GE; n = 2; } else if (d == '>') { t->op = peekc(lx, 2) == '=' ? LX_OTHER : LX_SHR; n = peekc(lx, 2) == '=' ? 3 : 2; } else t->op = LX_GT; break;
    case '&': case '|': case '^':
        if (d == '=') { t->op = LX_OTHER; n = 2; } else t->op = c == '&' ? LX_AMP : c == '|' ? LX_PIPE : LX_CARET;
        break;
    case '~': t->op = LX_TILDE; break;
    default: fail(lx, t, "this character is not supported in sequences"); return;
    }
    for (uint32_t i = 0; i < n; i++) adv(lx);
    t->len = n;
}

int seq_lex_string(const seq_lex_t *lx, const seq_tok_t *t, uint8_t *out, size_t cap)
{
    const char *s = lx->src + t->pos;
    const char *e = s + t->len;
    if (t->k == TK_BYTES) s++;
    const char q = *s;
    unsigned ql = (e - s >= 6 && s[1] == q && s[2] == q) ? 3u : 1u;
    s += ql; e -= ql;
    size_t n = 0;
    while (s < e) {
        int c = (unsigned char)*s++;
        if (c == '\\' && s < e) {
            int x = (unsigned char)*s++;
            switch (x) {
            case 'n': c = '\n'; break;
            case 'r': c = '\r'; break;
            case 't': c = '\t'; break;
            case '0': c = 0; break;
            case '\\': c = '\\'; break;
            case '\'': c = '\''; break;
            case '"': c = '"'; break;
            case '\n': continue;
            case 'x': {
                if (e - s < 2) return -1;
                int v = 0;
                for (int i = 0; i < 2; i++) {
                    int h = (unsigned char)*s++;
                    int d = h >= '0' && h <= '9' ? h - '0' : h >= 'a' && h <= 'f' ? h - 'a' + 10 : h >= 'A' && h <= 'F' ? h - 'A' + 10 : -1;
                    if (d < 0) return -1;
                    v = v * 16 + d;
                }
                c = v; break;
            }
            default: return -1;
            }
        }
        if (n >= cap || (!c && t->k != TK_BYTES)) return -1;   /* a 0 byte would end a text: bytes only */
        out[n++] = (uint8_t)c;
    }
    return (int)n;
}
