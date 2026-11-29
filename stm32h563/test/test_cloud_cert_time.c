/* test_cloud_cert_time.c: certificate date checks for the cloud link (cloud_cert_time.h). */
#include "cloud_cert_time.h"

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

static void test_epoch(void) {
    CHECK(cct_epoch(1970, 1, 1, 0, 0, 0) == 0);
    CHECK(cct_epoch(2000, 3, 1, 0, 0, 0) == 951868800LL);
    CHECK(cct_epoch(2026, 11, 28, 0, 0, 0) == 1795824000LL);
    CHECK(cct_epoch(2024, 2, 29, 12, 0, 0) == 1709208000LL);   /* leap day */
    CHECK(cct_epoch(2038, 1, 19, 3, 14, 8) == 2147483648LL);   /* past 2^31 */
    CHECK(CLOUD_TIME_FLOOR_EPOCH % 86400 == 0);                /* a whole UTC day */
    CHECK(CLOUD_TIME_FLOOR_EPOCH > cct_epoch(2026, 1, 1, 0, 0, 0));
}

static void test_http_date(void) {
    int64_t e = 0;
    const char *h = "HTTP/1.1 200 OK\r\nServer: x\r\nDate: Sat, 28 Nov 2026 12:30:05 GMT\r\nContent-Length: 5\r\n\r\n";
    CHECK(cct_http_date(h, strlen(h), &e) && e == cct_epoch(2026, 11, 28, 12, 30, 5));
    const char *lc = "HTTP/1.1 200 OK\r\ndate:Sun, 06 Nov 1994 08:49:37 GMT\r\n\r\n";
    CHECK(cct_http_date(lc, strlen(lc), &e) && e == 784111777LL);
    /* "date:" inside another header's value is not the Date header */
    const char *sneaky = "HTTP/1.1 200 OK\r\nX-Note: date: Sat, 28 Nov 2026 12:30:05 GMT\r\n\r\n";
    CHECK(!cct_http_date(sneaky, strlen(sneaky), &e));
    /* a header name that merely ends in "date" is not it either */
    const char *upd = "HTTP/1.1 200 OK\r\nLast-Update: Sat, 28 Nov 2026 12:30:05 GMT\r\n\r\n";
    CHECK(!cct_http_date(upd, strlen(upd), &e));
    CHECK(!cct_http_date("HTTP/1.1 200 OK\r\n\r\n", 19, &e));
    const char *bad[] = {
        "Date: Sat, 28 Foo 2026 12:30:05 GMT\r\n", "Date: Sat, 28 Nov 2026 25:30:05 GMT\r\n",
        "Date: Sat, 32 Nov 2026 12:30:05 GMT\r\n", "Date: garbage\r\n", "Date: Sat, 28 Nov 2026 12:30\r\n", "Date:\r\n",
        "Date: Sat, 28 Nov 20",
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) CHECK(!cct_http_date(bad[i], strlen(bad[i]), &e));
}

static void test_accept(void) {
    CHECK(cct_accept_date(CLOUD_TIME_FLOOR_EPOCH - 1) == 0);               /* before the build: bogus */
    CHECK(cct_accept_date(CLOUD_TIME_FLOOR_EPOCH) == CLOUD_TIME_FLOOR_EPOCH);
    CHECK(cct_accept_date(CLOUD_TIME_FLOOR_EPOCH + 86400LL * 400) != 0);
    CHECK(cct_accept_date(CLOUD_TIME_FLOOR_EPOCH + CLOUD_TIME_MAX_AHEAD_S + 1) == 0);
    CHECK(cct_accept_date(0) == 0);
}

static void test_check(void) {
    int64_t f = CLOUD_TIME_FLOOR_EPOCH, day = 86400;
    /* with a believable Date */
    CHECK(cct_check(f - 90 * day, f + 30 * day, f + 1 * day) == CCT_OK);
    CHECK(cct_check(f - 90 * day, f + 1 * day, f + 2 * day) == CCT_EXPIRED);
    CHECK(cct_check(f + 5 * day, f + 90 * day, f + 1 * day) == CCT_NOT_YET);
    CHECK(cct_check(f + 1 * day, f + 90 * day, f + 1 * day - 3600) == CCT_OK);   /* skew */
    /* no Date: only the floor. A cert that expired before the build is refused ... */
    CHECK(cct_check(f - 400 * day, f - 1, 0) == CCT_EXPIRED);
    /* ... one valid at the build date is accepted, and notBefore is not judged */
    CHECK(cct_check(f - 30 * day, f + 60 * day, 0) == CCT_OK);
    CHECK(cct_check(f + 30 * day, f + 60 * day, 0) == CCT_OK);
    /* a Date older than the floor cannot pull the floor back (accept_date drops it to 0) */
    CHECK(cct_check(f - 400 * day, f - 10 * day, cct_accept_date(f - 20 * day)) == CCT_EXPIRED);
    /* a forged Date inside an old certificate's window still loses to the floor */
    CHECK(cct_check(f - 400 * day, f - 10 * day, f - 100 * day) == CCT_EXPIRED);
    /* a 90-day certificate's normal life */
    CHECK(cct_check(f - 60 * day, f + 30 * day, f) == CCT_OK);
}

int main(void) {
    test_epoch();
    test_http_date();
    test_accept();
    test_check();
    if (failures) { printf("FAILED — %d cloud_cert_time checks\n", failures); return 1; }
    printf("PASS — all cloud_cert_time tests\n");
    return 0;
}
