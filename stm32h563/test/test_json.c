/*
 * test_json.c — host unit tests for bp_json (the shared flat-JSON parser and the
 * bounds-tracked emitter).  Covers the behaviours the old per-file parsers had
 * to get right: key-position matching (no value false hits), escaped quotes in
 * string values, brace-matched objects, byte arrays, and emitter truncation +
 * string escaping.
 */
#include "bp_json.h"

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

static void test_get_basic(void) {
    char v[32];
    CHECK(bp_json_get("{\"cmd\":\"status\"}", "cmd", v, sizeof(v)) && !strcmp(v, "status"));
    CHECK(bp_json_get("{\"samples\":256}", "samples", v, sizeof(v)) && !strcmp(v, "256"));
    CHECK(!bp_json_get("{\"cmd\":\"status\"}", "missing", v, sizeof(v)));
    /* scalar with trailing space / brace terminators */
    CHECK(bp_json_get("{\"a\": 12 , \"b\":3}", "a", v, sizeof(v)) && !strcmp(v, "12"));
    CHECK(bp_json_get("{\"a\":12,\"b\":3}", "b", v, sizeof(v)) && !strcmp(v, "3"));
}

/* The key must be matched as a key, not where the same text appears as a value. */
static void test_key_vs_value(void) {
    char v[32];
    /* looking up "la" must not stop on the "la" that is cmd's value */
    CHECK(bp_json_get("{\"cmd\":\"la\",\"la\":3}", "la", v, sizeof(v)) && !strcmp(v, "3"));
    /* key present only as a value -> not found */
    CHECK(!bp_json_get("{\"cmd\":\"la\"}", "la", v, sizeof(v)));
}

static void test_escapes(void) {
    char v[64];
    /* an escaped quote inside the value must not terminate the string early */
    CHECK(bp_json_get("{\"msg\":\"a\\\"b\"}", "msg", v, sizeof(v)) && !strcmp(v, "a\"b"));
    CHECK(bp_json_get("{\"p\":\"x\\\\y\"}", "p", v, sizeof(v)) && !strcmp(v, "x\\y"));
    CHECK(bp_json_get("{\"p\":\"a\\nb\"}", "p", v, sizeof(v)) && !strcmp(v, "a\nb"));
}

static void test_flag(void) {
    CHECK(bp_json_flag("{\"term\":true}", "term"));
    CHECK(bp_json_flag("{\"term\":1}", "term"));
    CHECK(!bp_json_flag("{\"term\":false}", "term"));
    CHECK(!bp_json_flag("{\"x\":1}", "term"));
}

static void test_object(void) {
    char o[64];
    CHECK(bp_json_object("{\"command\":{\"cmd\":\"ping\"},\"id\":1}", "command", o, sizeof(o))
          && !strcmp(o, "{\"cmd\":\"ping\"}"));
    /* a '}' inside a string value must not end the object early */
    CHECK(bp_json_object("{\"c\":{\"s\":\"a}b\"}}", "c", o, sizeof(o))
          && !strcmp(o, "{\"s\":\"a}b\"}"));
    /* too small for cap -> false */
    char small[4];
    CHECK(!bp_json_object("{\"c\":{\"s\":\"abcdef\"}}", "c", small, sizeof(small)));
}

static void test_byte_array(void) {
    uint8_t b[8]; int len = -1;
    CHECK(bp_json_byte_array("{\"data\":[1,2,3]}", "data", b, 8, &len) == 1);
    CHECK(len == 3 && b[0] == 1 && b[1] == 2 && b[2] == 3);
    CHECK(bp_json_byte_array("{\"data\":[0x50,0x03]}", "data", b, 8, &len) == 1);
    CHECK(len == 2 && b[0] == 0x50 && b[1] == 0x03);
    /* overflow the cap: count keeps going but writes clamp */
    CHECK(bp_json_byte_array("{\"data\":[1,2,3,4,5]}", "data", b, 2, &len) == 1 && len == 2);
    /* absent */
    CHECK(bp_json_byte_array("{\"x\":1}", "data", b, 8, &len) == 0 && len == 0);
}

static void test_emit(void) {
    char buf[64];
    bp_emit_t e;
    bp_emit_init(&e, buf, sizeof(buf));
    bp_emit(&e, "{\"a\":%d,", 5);
    bp_emit_raw(&e, "\"b\":");
    bp_emit_jstr(&e, "he\"llo");
    bp_emit_raw(&e, "}");
    CHECK(bp_emit_ok(&e));
    CHECK(!strcmp(buf, "{\"a\":5,\"b\":\"he\\\"llo\"}"));

    /* truncation is reported, not silently clipped */
    char tiny[8];
    bp_emit_t t;
    bp_emit_init(&t, tiny, sizeof(tiny));
    bp_emit(&t, "%s", "0123456789");
    CHECK(!bp_emit_ok(&t));
    CHECK(strlen(tiny) < sizeof(tiny));   /* NUL-terminated, no overrun */
}

/* Regression: envelope fields must not be shadowable by a CARRIED object's keys.
   The exact frame the server sends — Go marshals map[string]any with keys SORTED,
   so "command" precedes "type" on the wire and the command's own "type" comes
   FIRST in the byte stream. The flat getter returns that inner value; the _top
   getter must return the envelope's. Reading it flat made the device route the
   frame as type "bmp280", match no branch, and drop it without a reply — every
   sensor_start over the cloud hung until the 30 s timeout and returned 504. */
static void test_top_level_not_shadowed_by_payload(void) {
    const char *frame =
        "{\"command\":{\"cmd\":\"sensor_start\",\"type\":\"bmp280\",\"sda\":1,\"scl\":2},"
        "\"device_id\":\"dev-1\",\"request_id\":\"req-9\",\"timeout_ms\":30000,"
        "\"type\":\"command.request\"}";
    char v[32];

    /* the plain getter reads the outermost object only, so it is not shadowed either: the
       lookup that caused the outage (a strstr scan) is gone */
    CHECK(bp_json_get(frame, "type", v, sizeof(v)));
    CHECK(!strcmp(v, "command.request"));
    CHECK(!bp_json_get(frame, "cmd", v, sizeof(v)));   /* nested only: not visible */

    /* the top-level getter reads the envelope, whatever the payload carries */
    CHECK(bp_json_get_top(frame, "type", v, sizeof(v)));
    CHECK(!strcmp(v, "command.request"));

    /* other envelope fields still resolve, and past a nested object */
    CHECK(bp_json_get_top(frame, "request_id", v, sizeof(v)));
    CHECK(!strcmp(v, "req-9"));
    CHECK(bp_json_get_top(frame, "device_id", v, sizeof(v)));
    CHECK(!strcmp(v, "dev-1"));
    CHECK(bp_json_get_top(frame, "timeout_ms", v, sizeof(v)));
    CHECK(!strcmp(v, "30000"));

    /* a key that exists ONLY inside the payload must not be found at top level */
    CHECK(!bp_json_get_top(frame, "cmd", v, sizeof(v)));
    CHECK(!bp_json_get_top(frame, "sda", v, sizeof(v)));

    /* the carried object still extracts whole, and its own keys read flat */
    char obj[128];
    CHECK(bp_json_object_top(frame, "command", obj, sizeof(obj)));
    CHECK(bp_json_get(obj, "type", v, sizeof(v)));
    CHECK(!strcmp(v, "bmp280"));
    CHECK(bp_json_get(obj, "cmd", v, sizeof(v)));
    CHECK(!strcmp(v, "sensor_start"));

    /* nested ARRAYS and strings containing braces/quotes must be skipped too */
    const char *tricky =
        "{\"command\":{\"data\":[1,2,3],\"note\":\"}{\\\"type\\\":\\\"nope\\\"\"},"
        "\"type\":\"command.request\"}";
    CHECK(bp_json_get_top(tricky, "type", v, sizeof(v)));
    CHECK(!strcmp(v, "command.request"));
}

/* bp_json_get_fit: provisioning values (SSID, password, cloud host) must never be stored cut short. */
static void test_get_fit(void) {
    char v[6];
    CHECK(bp_json_get_fit("{\"ssid\":\"abcde\"}", "ssid", v, sizeof(v)) == 1 && !strcmp(v, "abcde"));
    CHECK(bp_json_get_fit("{\"ssid\":\"abcdef\"}", "ssid", v, sizeof(v)) == -1);   /* one too long */
    CHECK(bp_json_get_fit("{\"ssid\":\"\"}", "ssid", v, sizeof(v)) == 1 && v[0] == '\0');
    CHECK(bp_json_get_fit("{\"x\":1}", "ssid", v, sizeof(v)) == 0);
    CHECK(bp_json_get_fit("{\"ssid\":\"a\\\"b\"}", "ssid", v, sizeof(v)) == 1 && !strcmp(v, "a\"b"));
    CHECK(bp_json_get_fit("{\"port\":12345}", "port", v, sizeof(v)) == 1 && !strcmp(v, "12345"));
    CHECK(bp_json_get_fit("{\"port\":123456}", "port", v, sizeof(v)) == -1);
}

/* ---- strict top-level lookup (shadowing, duplicates, tokenizer edges) ------------------ */

static void test_strict_shadowing(void) {
    char v[32];
    int dn = 0;
    /* a nested key never answers for the outer one, in either order */
    const char *a = "{\"cfg\":{\"baud\":9600,\"cmd\":\"evil\"},\"baud\":115200,\"cmd\":\"uart\"}";
    CHECK(bp_json_get(a, "baud", v, sizeof(v)) && !strcmp(v, "115200"));
    CHECK(bp_json_get(a, "cmd", v, sizeof(v)) && !strcmp(v, "uart"));
    /* key only inside a nested object: absent at the top */
    CHECK(!bp_json_get("{\"cfg\":{\"baud\":9600}}", "baud", v, sizeof(v)));
    /* key text inside a string value, an array of objects, or an escaped string */
    CHECK(!bp_json_get("{\"msg\":\"\\\"baud\\\":1\"}", "baud", v, sizeof(v)));
    CHECK(!bp_json_get("{\"list\":[{\"baud\":1},{\"baud\":2}]}", "baud", v, sizeof(v)));
    CHECK(bp_json_get("{\"list\":[{\"baud\":1}],\"baud\":3}", "baud", v, sizeof(v)) && !strcmp(v, "3"));
    /* braces and quotes inside strings do not end a value early */
    CHECK(bp_json_get("{\"s\":\"}{\\\"\",\"n\":7}", "n", v, sizeof(v)) && !strcmp(v, "7"));
    /* byte arrays and objects follow the same rule */
    uint8_t b[4]; int n;
    CHECK(bp_json_byte_array("{\"x\":{\"data\":[9,9]},\"data\":[1,2]}", "data", b, 4, &n) && n == 2 && b[0] == 1);
    CHECK(!bp_json_byte_array("{\"x\":{\"data\":[9,9]}}", "data", b, 4, &n));
    char o[48];
    CHECK(bp_json_object("{\"x\":{\"p\":{\"k\":1}},\"p\":{\"k\":2}}", "p", o, sizeof(o)) && !strcmp(o, "{\"k\":2}"));
    (void)dn;
}

static void test_strict_duplicates(void) {
    char v[32], k[16];
    const char *d = "{\"cmd\":\"status\",\"a\":1,\"a\":2}";
    /* the getters refuse a repeated key: absent, never "first wins" or "last wins" */
    CHECK(!bp_json_get(d, "a", v, sizeof(v)));
    CHECK(bp_json_get(d, "cmd", v, sizeof(v)) && !strcmp(v, "status"));
    CHECK(bp_json_check(d, k, sizeof(k)) == BP_JSON_DUP_KEY && !strcmp(k, "a"));
    /* the same name at two depths is fine */
    CHECK(bp_json_check("{\"a\":1,\"n\":{\"a\":2}}", k, sizeof(k)) == BP_JSON_OK);
    /* escaped and plain spellings are different keys (no unescaping), documented */
    CHECK(bp_json_check("{\"a\":1,\"\\u0061\":2}", k, sizeof(k)) == BP_JSON_OK);
    /* a key cut to a short buffer still ends in NUL */
    char tiny[3];
    CHECK(bp_json_check("{\"longkey\":1,\"longkey\":2}", tiny, sizeof(tiny)) == BP_JSON_DUP_KEY && !strcmp(tiny, "lo"));
    CHECK(bp_json_check("{\"a\":1,\"a\":2}", NULL, 0) == BP_JSON_DUP_KEY);
}

static void test_strict_malformed(void) {
    CHECK(bp_json_check("{}", NULL, 0) == BP_JSON_OK);
    CHECK(bp_json_check("  {\"a\" : [1, {\"b\":2}] , \"c\":\"x\"}  tail", NULL, 0) == BP_JSON_OK);
    CHECK(bp_json_check("", NULL, 0) == BP_JSON_MALFORMED);
    CHECK(bp_json_check("[1]", NULL, 0) == BP_JSON_MALFORMED);
    CHECK(bp_json_check("{\"a\" 1}", NULL, 0) == BP_JSON_MALFORMED);
    CHECK(bp_json_check("{a:1}", NULL, 0) == BP_JSON_MALFORMED);
    CHECK(bp_json_check("{\"a\":{\"b\":1}", NULL, 0) == BP_JSON_MALFORMED);   /* never closed */
    CHECK(bp_json_check("{\"a\":\"open", NULL, 0) == BP_JSON_MALFORMED);
    /* more distinct keys than the check remembers: still reads, never overruns */
    char big[1024] = "{";
    for (int i = 0; i < 80; i++) {
        char t[16]; snprintf(t, sizeof(t), "%s\"k%d\":%d", i ? "," : "", i, i);
        strcat(big, t);
    }
    strcat(big, "}");
    CHECK(bp_json_check(big, NULL, 0) == BP_JSON_OK);
    char v[8];
    CHECK(bp_json_get(big, "k79", v, sizeof(v)) && !strcmp(v, "79"));
}

/* Deterministic mutation fuzz: random edits of valid commands must never crash, never read past
   the NUL, and never let a getter return text from outside the outermost object's own keys. The
   reference is a plain list of the keys the generator wrote at the top level. */
static unsigned rng_state = 12345u;
static unsigned rnd(void) { rng_state = rng_state * 1664525u + 1013904223u; return rng_state >> 8; }

static void test_strict_fuzz(void) {
    static const char *names[] = {"cmd", "type", "pin", "baud", "data", "profile", "opts"};
    for (int iter = 0; iter < 4000; iter++) {
        char js[256] = "{";
        int top[8]; int tops = 0;     /* which names were written at the top level */
        int nkeys = 1 + (int)(rnd() % 5);
        for (int i = 0; i < nkeys; i++) {
            int nm = (int)(rnd() % 7);
            char t[96];
            if (i) strcat(js, ",");
            if (rnd() % 3 == 0)
                snprintf(t, sizeof(t), "\"%s\":{\"%s\":%u,\"in\":[{\"%s\":1}]}", names[nm], names[(nm + 1) % 7], rnd() % 100, names[(nm + 2) % 7]);
            else
                snprintf(t, sizeof(t), "\"%s\":%u", names[nm], rnd() % 100);
            strcat(js, t);
            top[tops++] = nm;
        }
        strcat(js, "}");
        char v[32];
        for (int nm = 0; nm < 7; nm++) {
            int count = 0;
            for (int i = 0; i < tops; i++) count += (top[i] == nm);
            bool got = bp_json_get(js, names[nm], v, sizeof(v));
            if (count != 1) CHECK(!got);                    /* absent or duplicated */
            else if (!got) { /* an object value reads as "{": found */ CHECK(0); }
        }
        CHECK(bp_json_check(js, NULL, 0) == ((tops > 0) ? (0) : 0) || bp_json_check(js, NULL, 0) == BP_JSON_DUP_KEY);
        /* corrupt it: truncate at a random point or flip a byte; nothing may crash or overrun */
        size_t len = strlen(js);
        char m[256];
        memcpy(m, js, len + 1);
        if (rnd() & 1) m[rnd() % (len ? len : 1)] = "{}[],:\"\\x"[rnd() % 9];
        else m[rnd() % (len + 1)] = '\0';
        (void)bp_json_check(m, NULL, 0);
        for (int nm = 0; nm < 7; nm++) {
            (void)bp_json_get(m, names[nm], v, sizeof(v));
            uint8_t b[4]; int n; (void)bp_json_byte_array(m, names[nm], b, 4, &n);
            char o[64]; (void)bp_json_object(m, names[nm], o, sizeof(o));
        }
    }
}

static void test_dispatch_scope(void) {
    char line[192] = "{\"items\":[{\"op\":\"wrong\",\"s\":\"a]b\"}],\"op\":\"tl_push\",\"b\":[1],\"id\":3}";
    char out[16];
    bp_json_scope_t outer, inner;
    CHECK(bp_json_enter(&outer, line, NULL, 0) == BP_JSON_OK);
    CHECK(outer.count == 4);
    CHECK(outer.array && outer.end && *outer.end == ',');
    CHECK(bp_json_get(line, "op", out, sizeof(out)) && !strcmp(out, "tl_push"));
    CHECK(bp_json_get(line, "id", out, sizeof(out)) && !strcmp(out, "3"));
    CHECK(!bp_json_get(line, "s", out, sizeof(out)));
    const char *dup = "{\"op\":1,\"items\":[1],\"op\":2}";
    CHECK(bp_json_enter(&inner, dup, out, sizeof(out)) == BP_JSON_DUP_KEY && !strcmp(out, "op"));
    CHECK(!inner.array && !bp_json_get(dup, "op", out, sizeof(out)));
    bp_json_leave(&inner);
    CHECK(bp_json_get(line, "op", out, sizeof(out)) && !strcmp(out, "tl_push"));
    bp_json_leave(&outer);
    /* The next command reuses the same line buffer with a shorter array. */
    strcpy(line, "{\"items\":[],\"op\":\"x\"}");
    CHECK(bp_json_get(line, "op", out, sizeof(out)) && !strcmp(out, "x"));
    CHECK(bp_json_enter(&outer, "{\"items\":[1],", NULL, 0) == BP_JSON_MALFORMED);
    CHECK(!outer.count && !outer.array);
    bp_json_leave(&outer);
    strcpy(line, "{\"a\":1,\"b\":2,\"c\":3,\"d\":4,\"e\":5,\"f\":6,\"g\":7,\"h\":8,\"id\":9}");
    CHECK(bp_json_enter(&outer, line, NULL, 0) == BP_JSON_OK);
    CHECK(!outer.count && bp_json_get(line, "id", out, sizeof(out)) && !strcmp(out, "9"));
    bp_json_leave(&outer);
}

int main(void) {
    test_dispatch_scope();
    test_get_fit();
    test_get_basic();
    test_top_level_not_shadowed_by_payload();
    test_key_vs_value();
    test_escapes();
    test_flag();
    test_object();
    test_byte_array();
    test_emit();
    test_strict_shadowing();
    test_strict_duplicates();
    test_strict_malformed();
    test_strict_fuzz();
    if (failures) { printf("FAILED — %d json checks\n", failures); return 1; }
    printf("PASS — all json tests\n");
    return 0;
}
