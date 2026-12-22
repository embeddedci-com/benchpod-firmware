#ifndef BP_JSON_H
#define BP_JSON_H

/*
 * bp_json: the one flat-JSON parser + bounds-tracked emitter for the firmware.
 *
 * The parser reads the OUTERMOST object only.  It walks the object member by member and skips
 * each value wholesale (a small tokenizer: no allocation, no recursion), so a key nested inside
 * a member never matches, a value that merely equals the key text is never a hit, and backslash
 * escapes inside strings are honored.  A key that appears twice in the object is refused: the
 * getters report it as absent, and bp_json_check() names it so the command dispatcher can
 * answer with one error (BP0094) before any handler runs.
 *
 * The emitter is a bounds-tracked string builder: on overflow it latches ok=false
 * and stops writing, so a reply that does not fit is reported as a failure instead
 * of being silently clipped into malformed JSON.  bp_emit_jstr() escapes arbitrary
 * text into a JSON string, which is what lets error messages carry quotes safely.
 *
 * The _top getters are the same strict lookup under their older name, kept so envelope code
 * (the cloud frames) still reads as intent.  Pure C, no platform deps, so it is unit-tested
 * on the host (test_json.c).
 */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ---- parser --------------------------------------------------------------- */

/* bp_json_check results. */
#define BP_JSON_OK        0
#define BP_JSON_MALFORMED 1   /* not an object, or a member that is not "key":value */
#define BP_JSON_DUP_KEY   2   /* a key appears twice in the outermost object */
/* bp_json_check remembers up to this many keys of one object while it looks for a repeat
   (stack, 4 bytes each plus a pointer: no allocation).  Keys past it are still read, just not
   compared: no command comes near it. */
#define BP_JSON_MAX_KEYS  48

/* Validate the outermost object of a command: well-formed members, no repeated key.  On
   BP_JSON_DUP_KEY the repeated key's name is copied to dup_key (NUL-terminated, may be NULL).
   Trailing bytes after the closing brace are ignored (the line framing owns them). */
int bp_json_check(const char *json, char *dup_key, size_t cap);

/* The worker can reuse the first array boundary from duplicate checking
   during one dispatch (notably a timeline's items). Keep the line immutable
   until leave, including on error. Scopes may nest. */
/* Reuse key spans only for a complete, duplicate-free small object. */
#define BP_JSON_INDEX_KEYS 8u
typedef struct bp_json_scope {
    struct { const char *key, *value; size_t len; } fields[BP_JSON_INDEX_KEYS];
    size_t count;
    const char *json, *array, *end;
    struct bp_json_scope *previous;
} bp_json_scope_t;
int bp_json_enter(bp_json_scope_t *scope, const char *json, char *dup_key, size_t cap);
void bp_json_leave(bp_json_scope_t *scope);


/* Copy the value of `key` (string or scalar) into out as a NUL-terminated string.
   String values are unescaped (\" \\ \/ \n \r \t \b \f, and \uXXXX -> '?').
   Returns true if the key was found (a present empty string "" counts as found);
   false if the key is absent or (for a bare scalar) empty. out is always
   NUL-terminated. */
bool bp_json_get(const char *json, const char *key, char *out, size_t out_len);
/* Like bp_json_get, but reports a value that did not fit: 1 = found and whole, 0 = missing,
   -1 = present but longer than out_len - 1 (out holds the truncated prefix).  For values that
   must not be stored cut short (SSID, password, cloud host). */
int  bp_json_get_fit(const char *json, const char *key, char *out, size_t out_len);

/* Same lookup as bp_json_get (both match the outermost object only); the name marks an
   ENVELOPE field of a frame that carries another object (the cloud frames' "type" /
   "request_id" / "command"). See find_key in bp_json.c for the cloud-command outage this
   prevents. */
bool bp_json_get_top(const char *json, const char *key, char *out, size_t out_len);

/* Truthy flag: true when `key` is present and its value begins 1/t/T/y/Y.
   false when absent or false-ish. */
bool bp_json_flag(const char *json, const char *key);

/* Copy the brace-matched object value {...} of `key` (verbatim, including the
   braces) into out.  String/escape aware so a '}' inside a string does not end
   it early.  Returns true on success, false if absent / not an object / too big
   for cap. */
bool bp_json_object(const char *json, const char *key, char *out, size_t cap);

/* Same lookup as bp_json_object, under the envelope name (see bp_json_get_top). */
bool bp_json_object_top(const char *json, const char *key, char *out, size_t cap);

/* Parse "key":[b0,b1,...] of up to `cap` unsigned bytes (strtoul base 0, so
   decimal or 0x..).  Writes the parsed count (clamped to cap) to *len.  Returns
   1 when the key is present as an array, else 0 (with *len = 0). */
int bp_json_byte_array(const char *json, const char *key,
                       uint8_t *out, int cap, int *len);

/* A "key":"value" string anywhere in buf[0..n) (not NUL-terminated, any size), for a frame too
   large to copy for the helpers above. No unescaping and no nesting awareness: for plain ids and
   type names next to base64 data. Returns false (out = "") when absent or cut short. */
bool bp_json_scan_str(const char *buf, size_t n, const char *key, char *out, size_t cap);

/* One hex digit (0-9, a-f, A-F) -> 0..15; -1 for anything else. */
int bp_hex_nibble(char c);

/* ---- emitter -------------------------------------------------------------- */

/* Bounds-tracked builder.  Never overruns buf; sets ok=false the first time an
   append would not fit (and thereafter is a no-op), so callers can gate the send
   on bp_emit_ok(). */
typedef struct {
    char  *buf;
    size_t cap;   /* total buffer size incl. the NUL slot */
    size_t len;   /* bytes written so far (excl. NUL)      */
    bool   ok;    /* false once anything was truncated     */
} bp_emit_t;

void bp_emit_init(bp_emit_t *e, char *buf, size_t cap);
/* printf-style append for literal/number fields (no untrusted %s — use
   bp_emit_jstr for arbitrary text). */
void bp_emit(bp_emit_t *e, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));
/* Append a raw, already-valid fragment verbatim. */
void bp_emit_raw(bp_emit_t *e, const char *s);
/* Append `s` as a quoted, escaped JSON string value (surrounding quotes
   included), so arbitrary text can't break out of the string. */
void bp_emit_jstr(bp_emit_t *e, const char *s);

static inline bool   bp_emit_ok(const bp_emit_t *e)  { return e->ok; }
/* Drop everything after the first `len` bytes (a length bp_emit_len gave earlier), clearing a
   truncation that happened after it: for replies that try one more entry and take it back. */
static inline void bp_emit_rewind(bp_emit_t *e, size_t len) {
    if (len < e->len) { e->len = len; e->buf[len] = '\0'; }
    e->ok = true;
}
static inline size_t bp_emit_len(const bp_emit_t *e) { return e->len; }

#endif /* BP_JSON_H */
