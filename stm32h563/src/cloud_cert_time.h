#ifndef CLOUD_CERT_TIME_H
#define CLOUD_CERT_TIME_H

/* Certificate validity dates for the outbound cloud link.
 *
 * The pod has no clock (no RTC, no SNTP), and mbedTLS is built without MBEDTLS_HAVE_TIME_DATE,
 * so the handshake alone never looks at notBefore / notAfter. This module supplies the missing
 * check from two sources:
 *
 *   1. The HTTP "Date" header of the authenticated challenge response (the server's own clock,
 *      read over the TLS link that was just verified).
 *   2. A floor: CLOUD_TIME_FLOOR_EPOCH, the date this firmware was built. The real time is never
 *      earlier than the build, so a certificate that expired before the build is expired
 *      whatever a Date header says, and a pod that has no Date yet still rejects it.
 *
 * Be clear about what this is: the Date header comes from the peer, so a peer holding a stolen
 * certificate could also forge a Date inside that certificate's window. The floor bounds that
 * (a certificate that expired before this firmware was built is refused regardless), and an
 * honest server with an expired certificate is now caught. It is not a trusted clock.
 *
 * Pure C, no platform dependencies: host-tested (test_cloud_cert_time.c). */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Seconds since 1970-01-01 UTC of the day this firmware was built (0:00 UTC). Raise it with
 * every release (the release checklist): a stale floor only weakens the check, it never makes a
 * valid certificate fail. */
#define CLOUD_TIME_FLOOR_EPOCH 1795910400LL   /* 2026-11-29 */

/* A Date that is earlier than the floor, or this far past it, is not believed (a wrong server
   clock must not lock every pod out, and a far-future Date must not expire real certificates). */
#define CLOUD_TIME_MAX_AHEAD_S (10LL * 365 * 86400)

/* Seconds since the epoch of a calendar date (proleptic Gregorian, UTC). */
int64_t cct_epoch(int year, int mon, int day, int hour, int min, int sec);

/* Find the "Date:" header in an HTTP response header block of n bytes and parse its IMF-fixdate
   ("Sun, 06 Nov 1994 08:49:37 GMT"). Returns true and the epoch on success. */
bool cct_http_date(const char *hdrs, size_t n, int64_t *epoch);

/* The time to judge certificates by: the Date when it is believable (see above), else 0 meaning
   "no real time, only the floor". */
int64_t cct_accept_date(int64_t date_epoch);

typedef enum { CCT_OK = 0, CCT_EXPIRED, CCT_NOT_YET } cct_result_t;

/* Judge one certificate's validity window. now = 0 means no believable Date: only the floor
   applies, so notAfter is checked against the floor and notBefore is not checked. With a Date,
   notAfter is checked against max(Date, floor) and notBefore against the Date (one day of skew
   allowed). */
cct_result_t cct_check(int64_t not_before, int64_t not_after, int64_t now);

#endif /* CLOUD_CERT_TIME_H */
