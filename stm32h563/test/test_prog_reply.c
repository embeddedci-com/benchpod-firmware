/*
 * test_prog_reply.c — host tests for the prog_flash replies (src/prog_reply.c): the decision for a
 * data line the pod cannot pull up, the warning texts, the start/info and status replies with and
 * without the warning fields, the hint on a "no answer" / "protocol error" result, and the sizes
 * of the worst-case replies.
 */
#include "prog_reply.h"
#include "bp_errors.h"
#include "reply_budget.h"
#include "bp_limits.h"

#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); \
        printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static const char *k_none_text =
    "LA14 has no pull-up resistor on this board: the data line floats when released. "
    "Use a channel with a pull-up for data (la_pins shows them) or add a 10k pull-up on the target.";

static void test_decide(void)
{
    CHECK(prog_pull_decide(true, true, false) == PROG_PULL_OK, "held");
    CHECK(prog_pull_decide(true, true, true) == PROG_PULL_OK, "held, both ways (v4)");
    CHECK(prog_pull_decide(false, false, false) == PROG_PULL_NONE, "LA9-LA14: no resistor");
    CHECK(prog_pull_decide(false, false, true) == PROG_PULL_DOWN_ONLY, "LA7-LA8: down only");
    CHECK(prog_pull_decide(false, true, false) == PROG_PULL_FAILED, "can pull up, not engaged");
    CHECK(prog_pull_decide(false, true, true) == PROG_PULL_FAILED, "v4: both ways, not engaged");
}

static void test_texts(void)
{
    char w[PROG_PULL_WARN_MAX];
    size_t n = prog_pull_warning(w, sizeof(w), PROG_PULL_NONE, 14);
    CHECK(n == strlen(k_none_text) && strcmp(w, k_none_text) == 0, "none text: %s", w);
    n = prog_pull_warning(w, sizeof(w), PROG_PULL_DOWN_ONLY, 7);
    CHECK(strncmp(w, "LA7 can only pull down on this board: the data line floats when released.", 70) == 0 && n == strlen(w),
          "down text: %s", w);
    n = prog_pull_warning(w, sizeof(w), PROG_PULL_FAILED, 3);
    CHECK(strncmp(w, "LA3 pull-up is not on", 21) == 0 && n == strlen(w), "failed text: %s", w);
    CHECK(prog_pull_warning(w, sizeof(w), PROG_PULL_OK, 3) == 0 && w[0] == '\0', "ok has no text");
    char small[20];
    CHECK(prog_pull_warning(small, sizeof(small), PROG_PULL_NONE, 14) == 0 && small[0] == '\0', "too small");
    for (int k = 1; k <= 3; k++) {
        prog_pull_warning(w, sizeof(w), (prog_pull_t)k, 14);
        CHECK(!strchr(w, '"') && !strchr(w, '\\'), "text needs no JSON escaping");
        CHECK(strlen(w) + 1 < PROG_PULL_WARN_MAX - 20, "text %d length %zu leaves room", k, strlen(w));
    }
}

static prog_status_t base(void)
{
    prog_status_t st;
    memset(&st, 0, sizeof(st));
    st.op = "start"; st.proto = "pic"; st.phase = "enter";
    return st;
}

static void test_started(void)
{
    char b[PROG_REPLY_MAX];
    prog_status_t st = base();
    size_t n = prog_reply_started(b, sizeof(b), &st);
    CHECK(n && strcmp(b, "{\"started\":true,\"op\":\"start\",\"proto\":\"pic\"}") == 0, "plain: %s", b);
    CHECK(!strstr(b, "warning"), "no warning fields when held");

    st.op = "info"; st.pull_kind = PROG_PULL_NONE; st.pull_la = 14;
    n = prog_reply_started(b, sizeof(b), &st);
    char want[400];
    snprintf(want, sizeof(want), "{\"started\":true,\"op\":\"info\",\"proto\":\"pic\",\"warning\":\"%s\","
             "\"warning_code\":\"BP0095\"}", k_none_text);
    CHECK(n == strlen(want) && strcmp(b, want) == 0, "info with warning: %s", b);
    CHECK(BP_E_PROG_DATA_NO_PULL == 95, "code is BP0095");

    char small[50];
    CHECK(prog_reply_started(small, sizeof(small), &st) == 0, "too small is refused");
}

static void test_status(void)
{
    char b[PROG_REPLY_MAX];
    prog_status_t st = base();
    st.have_result = true; st.rc = PROG_OK; st.result = "ok"; st.phase = "done"; st.id[0] = 0x30; st.id_len = 1;
    CHECK(prog_reply_status(b, sizeof(b), &st) > 0, "status fits");
    CHECK(strstr(b, "\"id\":\"30\"") && strstr(b, "\"result\":\"ok\"}") && !strstr(b, "warning"), "ok, no warning: %s", b);

    st.running = true; st.have_result = false; st.result = NULL;
    st.pull_kind = PROG_PULL_NONE; st.pull_la = 14;
    prog_reply_status(b, sizeof(b), &st);
    CHECK(strstr(b, "\"running\":true") && strstr(b, "\"result\":null,\"warning\":\"LA14 has no pull-up") &&
          strstr(b, "\"warning_code\":\"BP0095\"}"), "running carries the warning: %s", b);

    /* no answer / protocol error: same prefix, the hint at the end */
    st.running = false; st.have_result = true; st.phase = "enter";
    int rcs[] = { PROG_E_NO_ANSWER, PROG_E_PROTOCOL };
    for (int i = 0; i < 2; i++) {
        st.rc = rcs[i]; st.result = prog_rc_str(rcs[i]);
        prog_reply_status(b, sizeof(b), &st);
        char want[300];
        snprintf(want, sizeof(want), "\"result\":\"%s; %s\",\"warning\"", st.result, k_none_text);
        CHECK(strstr(b, want), "hint on rc %d: %s", rcs[i], b);
    }
    st.rc = PROG_E_NO_ANSWER; st.result = prog_rc_str(st.rc);
    prog_reply_status(b, sizeof(b), &st);
    CHECK(strstr(b, "\"result\":\"no answer (wiring, power or I/O voltage); LA14"), "prefix kept: %s", b);

    /* other failures: no hint in the result, the warning field only */
    int others[] = { PROG_E_WRONG_CHIP, PROG_E_LOCKED, PROG_E_VERIFY, PROG_E_TIMEOUT, PROG_E_ARGS,
                     PROG_E_SRC, PROG_E_ABORTED, PROG_E_UNSUPPORTED };
    for (size_t i = 0; i < sizeof(others) / sizeof(others[0]); i++) {
        st.rc = others[i]; st.result = prog_rc_str(others[i]);
        prog_reply_status(b, sizeof(b), &st);
        char want[200];
        snprintf(want, sizeof(want), "\"result\":\"%s\",\"warning\"", st.result);
        CHECK(strstr(b, want), "no hint on rc %d: %s", others[i], b);
    }

    /* pull held: no hint on a no-answer either */
    st.pull_kind = PROG_PULL_OK;
    st.rc = PROG_E_NO_ANSWER; st.result = prog_rc_str(st.rc);
    prog_reply_status(b, sizeof(b), &st);
    CHECK(strstr(b, "\"result\":\"no answer (wiring, power or I/O voltage)\"}"), "held: unchanged: %s", b);

    /* down-only and failed kinds reach the reply */
    st.pull_kind = PROG_PULL_DOWN_ONLY; st.pull_la = 8;
    prog_reply_status(b, sizeof(b), &st);
    CHECK(strstr(b, "LA8 can only pull down"), "down only: %s", b);
}

static void test_sizes(void)
{
    char b[PROG_REPLY_MAX];
    size_t worst = 0;
    int rcs[] = { PROG_OK, PROG_E_NO_ANSWER, PROG_E_WRONG_CHIP, PROG_E_LOCKED, PROG_E_VERIFY, PROG_E_TIMEOUT,
                  PROG_E_PROTOCOL, PROG_E_ARGS, PROG_E_SRC, PROG_E_ABORTED, PROG_E_UNSUPPORTED };
    for (int k = 0; k <= 3; k++)
        for (size_t i = 0; i < sizeof(rcs) / sizeof(rcs[0]); i++)
            for (int vals = 0; vals < 2; vals++) {
                prog_status_t st = base();
                st.have_result = true; st.rc = rcs[i]; st.result = prog_rc_str(rcs[i]);
                st.phase = "verify"; st.done = 4294967295u; st.total = 4294967295u; st.ms = 4294967295u;
                st.at_addr = 4294967295u; st.at_read = 4294967295u; st.at_expected = 4294967295u; st.at_vals = vals;
                st.id_len = 8; memset(st.id, 0xff, 8);
                st.pull_kind = (uint8_t)k; st.pull_la = 14;
                size_t n = prog_reply_status(b, sizeof(b), &st);
                CHECK(n > 0, "rc %d kind %d fits PROG_REPLY_MAX", rcs[i], k);
                if (n > worst) worst = n;
            }
    /* send_ok_large wraps it ({"status":"ok","data": ... }\n): 24 bytes */
    CHECK(reply_budget_ok("prog_flash status, worst case", worst + 24u, REPLY_LIMIT_CLOUD, REPLY_BUDGET_MARGIN),
          "prog_flash status reply of %zu bytes is too close to the cloud limit", worst + 24u);
    CHECK(worst + 64u <= PROG_REPLY_MAX, "status buffer has room (worst %zu of %u)", worst, PROG_REPLY_MAX);

    prog_status_t st = base();
    st.pull_kind = PROG_PULL_FAILED; st.pull_la = 14;
    size_t n = prog_reply_started(b, sizeof(b), &st);
    CHECK(n > 0 && n + 24u + REPLY_BUDGET_MARGIN <= REPLY_LIMIT_CLOUD, "start reply %zu", n);
}

int main(void)
{
    test_decide();
    test_texts();
    test_started();
    test_status();
    test_sizes();
    if (fails) { printf("%d FAILED\n", fails); return 1; }
    printf("test_prog_reply: OK\n");
    return 0;
}
