/* Request ids for safe resends (req_ids.h): a recorded id never runs twice, its repeat gets the
   first run's outcome, reads are not recorded, and the table keeps the last 8. */
#include "req_ids.h"

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

static uint32_t g_live;
uint32_t seq_cmd_live_run(void) { return g_live; }

static bool req_ids_running(const char *j) { return req_ids_running_raw((const uint8_t *)j, strlen(j)); }

static char g_rep[REQ_REPLY_MAX];
static size_t g_len;

static int begin(const char *json, bool record, int *slot) {
    g_rep[0] = '\0'; g_len = 0;
    return req_ids_begin(json, record, slot, g_rep, &g_len);
}
static void reply(int slot, const char *line) { req_ids_reply(slot, (const uint8_t *)line, strlen(line)); }
static void repeat_is(const char *json, const char *want) {
    int slot = 9;
    const int r = begin(json, true, &slot);
    CHECK(r == 2 && slot == -1, "%s: r=%d slot=%d", json, r, slot);
    CHECK(!strcmp(g_rep, want) && g_len == strlen(want), "%s:\n got  %s want %s", json, g_rep, want);
}

static void test_no_id(void) {
    req_ids_reset();
    int slot = 9;
    CHECK(begin("{\"cmd\":\"gpio_write\",\"pin\":1}", true, &slot) == 0 && slot == -1, "no req_id: run, nothing recorded");
}

static void test_bad_id(void) {
    req_ids_reset();
    int slot;
    CHECK(begin("{\"cmd\":\"x\",\"req_id\":\"\"}", true, &slot) == -1, "empty");
    char j[200], id[80];
    memset(id, 'a', 65); id[65] = '\0';
    snprintf(j, sizeof(j), "{\"cmd\":\"x\",\"req_id\":\"%s\"}", id);
    CHECK(begin(j, true, &slot) == -1, "65 characters");
    CHECK(begin(j, false, &slot) == -1, "65 characters on a read too");
    id[64] = '\0';
    snprintf(j, sizeof(j), "{\"cmd\":\"x\",\"req_id\":\"%s\"}", id);
    CHECK(begin(j, true, &slot) == 1 && slot >= 0, "64 characters");
}

static void test_ok_repeat(void) {
    req_ids_reset();
    int slot;
    const char *j = "{\"cmd\":\"sequence\",\"op\":\"run\",\"req_id\":\"r-1\"}";
    CHECK(begin(j, true, &slot) == 1 && slot >= 0, "new id");
    CHECK(req_ids_running(j), "running while its handler runs");
    reply(slot, "{\"status\":\"ok\",\"data\":{\"run_id\":17,\"status\":\"done\",\"total\":3,\"offset\":0,\"data\":\"abc\"}}\n");
    reply(slot, "{\"status\":\"error\",\"code\":\"BP0002\"}\n");   /* a second line: ignored */
    req_ids_end(slot);
    CHECK(!req_ids_running(j), "done");
    repeat_is(j, "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"done\",\"ok\":true,\"run_id\":17}}\n");
    /* spaces (json.dumps) and the other keys do not matter: the id does */
    repeat_is("{\"cmd\": \"gpio_write\", \"req_id\": \"r-1\"}",
              "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"done\",\"ok\":true,\"run_id\":17}}\n");
}

static void test_error_repeat(void) {
    req_ids_reset();
    int slot;
    const char *j = "{\"cmd\":\"gpio_write\",\"req_id\":\"e1\"}";
    CHECK(begin(j, true, &slot) == 1, "new id");
    reply(slot, "{\"status\":\"error\",\"message\":\"Busy\",\"code\":\"BP0005\",\"args\":{}}\n");
    req_ids_end(slot);
    repeat_is(j, "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"done\",\"ok\":false,\"run_id\":0,\"code\":\"BP0005\"}}\n");
}

static void test_no_reply(void) {
    req_ids_reset();
    int slot;
    const char *j = "{\"cmd\":\"x\",\"req_id\":\"n1\"}";
    CHECK(begin(j, true, &slot) == 1, "new id");
    req_ids_end(slot);
    repeat_is(j, "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"done\",\"ok\":null,\"run_id\":0}}\n");
}

static void test_running_repeat(void) {
    req_ids_reset();
    int slot;
    const char *j = "{\"cmd\":\"sequence\",\"op\":\"run\",\"req_id\":\"s9\"}";
    CHECK(begin(j, true, &slot) == 1, "new id");
    g_live = 42;   /* the sync run started: its id, before its reply */
    repeat_is(j, "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"running\",\"ok\":null,\"run_id\":42}}\n");
    reply(slot, "{\"status\":\"ok\",\"data\":{\"run_id\":42,\"status\":\"failed\"}}\n");
    req_ids_end(slot);
    g_live = 0;
    repeat_is(j, "{\"status\":\"ok\",\"data\":{\"repeat\":true,\"state\":\"done\",\"ok\":true,\"run_id\":42}}\n");
}

static void test_reads_not_recorded(void) {
    req_ids_reset();
    int slot;
    const char *j = "{\"cmd\":\"status\",\"req_id\":\"q\"}";
    CHECK(begin(j, false, &slot) == 0 && slot == -1, "a read runs");
    CHECK(begin(j, false, &slot) == 0 && slot == -1, "and runs again");
    CHECK(!req_ids_running(j), "not recorded");
}

static void test_numeric_id(void) {
    req_ids_reset();
    int slot;
    CHECK(begin("{\"cmd\":\"x\",\"req_id\":1234}", true, &slot) == 1, "a number is an id");
    req_ids_end(slot);
    CHECK(begin("{\"cmd\":\"x\",\"req_id\":1234}", true, &slot) == 2, "its repeat");
    CHECK(begin("{\"cmd\":\"x\",\"req_id\":1235}", true, &slot) == 1, "another number");
}

static void test_keeps_last_8(void) {
    req_ids_reset();
    int slot, run_slot;
    CHECK(begin("{\"req_id\":\"run\"}", true, &run_slot) == 1, "a running one");
    char j[64];
    for (int i = 0; i < 12; i++) {   /* 12 more, done */
        snprintf(j, sizeof(j), "{\"req_id\":\"id%d\"}", i);
        CHECK(begin(j, true, &slot) == 1 && slot != run_slot, "id%d: a slot that is not the running one", i);
        req_ids_end(slot);
    }
    CHECK(begin("{\"req_id\":\"run\"}", true, &slot) == 2, "the running one is kept");
    for (int i = 0; i < 12; i++) {
        snprintf(j, sizeof(j), "{\"req_id\":\"id%d\"}", i);
        const int want = i >= 12 - (int)(REQ_IDS_N - 1u) ? 2 : 1;
        int s2;
        g_rep[0] = '\0';
        const int r = req_ids_begin(j, true, &s2, g_rep, &g_len);
        CHECK(r == want, "id%d: %d, want %d", i, r, want);
        if (r == 1) break;   /* recording it evicts another: stop here */
    }
}

/* The raw check: spaces as sent, a number, escapes and a nested look-alike. */
static void test_running_raw(void) {
    req_ids_reset();
    int slot;
    CHECK(begin("{\"req_id\":\"ab-1\"}", true, &slot) == 1, "record");
    CHECK(req_ids_running("{\"cmd\": \"sequence\", \"req_id\" : \"ab-1\"}"), "spaces around the colon");
    CHECK(!req_ids_running("{\"req_id\":\"ab-1"), "no closing quote");
    CHECK(!req_ids_running("{\"req_id\":\"ab\\-1\"}"), "an escape is not light");
    CHECK(!req_ids_running("{\"req_id\":\"ab-12\"}") && !req_ids_running("{\"req_id\":\"\"}"), "another or empty id");
    CHECK(begin("{\"req_id\":77}", true, &slot) == 1, "record a number");
    CHECK(req_ids_running("{\"req_id\": 77,\"cmd\":\"x\"}") && !req_ids_running("{\"req_id\":\"77x\"}"), "a number");
}

int main(void) {
    test_no_id();
    test_bad_id();
    test_ok_repeat();
    test_error_repeat();
    test_no_reply();
    test_running_repeat();
    test_reads_not_recorded();
    test_numeric_id();
    test_keeps_last_8();
    test_running_raw();
    if (failures) { printf("test_req_ids: %d FAILED\n", failures); return 1; }
    printf("test_req_ids: all passed\n");
    return 0;
}
