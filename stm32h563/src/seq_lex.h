/* seq_lex.h — the tokenizer of timed sequences: Python tokens with INDENT and DEDENT. Pure C11, no
   heap, no globals (the state lives in the compiler's work memory). Part of the xip_seq image. */
#ifndef SEQ_LEX_H
#define SEQ_LEX_H

#include <stddef.h>
#include <stdint.h>

enum { TK_EOF = 0, TK_NL, TK_INDENT, TK_DEDENT, TK_NAME, TK_NUM, TK_STR, TK_BYTES, TK_OP, TK_ERR };
enum {
    LX_LP = 1, LX_RP, LX_LB, LX_RB, LX_COMMA, LX_DOT, LX_COLON, LX_ASSIGN, LX_AT, LX_PLUS, LX_MINUS, LX_STAR,
    LX_SLASH, LX_DSLASH, LX_PERCENT, LX_POW, LX_EQ, LX_NE, LX_LT, LX_LE, LX_GT, LX_GE, LX_ARROW,
    LX_AMP, LX_PIPE, LX_CARET, LX_TILDE, LX_SHL, LX_SHR, LX_OTHER
};

typedef struct {
    uint8_t  k, op;
    uint16_t line, col;     /* 1-based, in the source text */
    uint32_t pos, len;      /* the token's text in the source (a string: with its quotes) */
    double   num;           /* TK_NUM */
} seq_tok_t;

#define SEQ_LEX_INDENTS 16u
#define SEQ_LEX_NAME_MAX 31u        /* the longest name (SQ_NAME_MAX - 1): a longer one is an error, never cut */

typedef struct {
    const char *src;
    uint32_t    len, pos;
    uint16_t    line, col;          /* of src[pos] */
    uint16_t    indent[SEQ_LEX_INDENTS];
    uint8_t     depth;              /* indent stack depth (indent[0] is column 0) */
    uint8_t     paren;              /* open brackets */
    uint16_t    paren_line, paren_col;   /* of the outermost open bracket */
    uint8_t     pending_dedent;
    uint8_t     at_line_start;
    uint8_t     nl_emitted;         /* the last token was NL (or nothing yet) */
    const char *err;                /* set with TK_ERR: the text */
    uint16_t    err_line, err_col;
} seq_lex_t;

void seq_lex_init(seq_lex_t *lx, const char *src, size_t len);
void seq_lex_next(seq_lex_t *lx, seq_tok_t *t);
/* Decode a TK_STR or TK_BYTES token's text into out (cap bytes, no NUL counted). Returns the length,
   or -1 when it does not fit or has a bad escape. A bytes token's escapes are \xNN, \n, \r, \t, \\, \', \". */
int seq_lex_string(const seq_lex_t *lx, const seq_tok_t *t, uint8_t *out, size_t cap);

#endif /* SEQ_LEX_H */
