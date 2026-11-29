#include "cloud_cert_time.h"

#include <string.h>

/* Days from 1970-01-01 to a civil date (Howard Hinnant's algorithm). */
static int64_t days_from_civil(int64_t y, int m, int d) {
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    int64_t yoe = y - era * 400;
    int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

int64_t cct_epoch(int year, int mon, int day, int hour, int min, int sec) {
    return days_from_civil(year, mon, day) * 86400 + hour * 3600 + min * 60 + sec;
}

static char lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c; }

static bool num(const char **p, const char *end, int digits, int *out) {
    int v = 0;
    for (int i = 0; i < digits; i++) {
        if (*p >= end || **p < '0' || **p > '9') return false;
        v = v * 10 + (**p - '0');
        (*p)++;
    }
    *out = v;
    return true;
}

bool cct_http_date(const char *hdrs, size_t n, int64_t *epoch) {
    static const char key[] = "date:";
    static const char *const mons[12] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                         "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    const char *end = hdrs + n;
    for (size_t i = 0; i + sizeof(key) - 1 < n; i++) {
        /* only at the start of a header line */
        if (i && hdrs[i - 1] != '\n') continue;
        size_t k = 0;
        while (k < sizeof(key) - 1 && lower(hdrs[i + k]) == key[k]) k++;
        if (k != sizeof(key) - 1) continue;
        const char *p = hdrs + i + k;
        while (p < end && (*p == ' ' || *p == '\t')) p++;
        /* "Sun, " weekday is skipped */
        while (p < end && *p != ',' && *p != '\r' && *p != '\n') p++;
        if (p >= end || *p != ',') return false;
        p++;
        while (p < end && *p == ' ') p++;
        int day, year, hh, mm, ss, mon = 0;
        if (!num(&p, end, 2, &day)) return false;
        if (p >= end || *p != ' ') return false;
        p++;
        if (end - p < 3) return false;
        for (int m = 0; m < 12; m++)
            if (!strncmp(p, mons[m], 3)) { mon = m + 1; break; }
        if (!mon) return false;
        p += 3;
        if (p >= end || *p != ' ') return false;
        p++;
        if (!num(&p, end, 4, &year)) return false;
        if (p >= end || *p != ' ') return false;
        p++;
        if (!num(&p, end, 2, &hh) || p >= end || *p != ':') return false;
        p++;
        if (!num(&p, end, 2, &mm) || p >= end || *p != ':') return false;
        p++;
        if (!num(&p, end, 2, &ss)) return false;
        if (day < 1 || day > 31 || hh > 23 || mm > 59 || ss > 60) return false;
        *epoch = cct_epoch(year, mon, day, hh, mm, ss);
        return true;
    }
    return false;
}

int64_t cct_accept_date(int64_t date_epoch) {
    if (date_epoch < CLOUD_TIME_FLOOR_EPOCH) return 0;
    if (date_epoch > CLOUD_TIME_FLOOR_EPOCH + CLOUD_TIME_MAX_AHEAD_S) return 0;
    return date_epoch;
}

cct_result_t cct_check(int64_t not_before, int64_t not_after, int64_t now) {
    int64_t eff = now > CLOUD_TIME_FLOOR_EPOCH ? now : CLOUD_TIME_FLOOR_EPOCH;
    if (not_after < eff) return CCT_EXPIRED;
    if (now && not_before > now + 86400) return CCT_NOT_YET;
    return CCT_OK;
}
