/*
 * net_reload.c — see net_reload.h.
 *
 * Lock-free between the two tasks: the worker writes the tick and the bits, then bumps the
 * sequence; the net task snapshots the sequence and only reads what the worker wrote before it.
 * Bits requested while a reload is being taken are OR-ed in and taken on the next poll. The
 * two tasks share a priority (time-sliced), so either can be preempted between a load and the
 * store that follows it: s_bits is only ever changed by one atomic read-modify-write (OR in the
 * worker, exchange-with-zero in the net task), so a bit set during a take is neither lost nor
 * taken twice.
 */
#include "net_reload.h"

static volatile uint32_t s_bits;          /* requested, not yet taken                     */
static volatile uint32_t s_req_seq;       /* bumped by every request                       */
static volatile uint32_t s_req_ms;        /* tick of the first request since the last take */
static volatile uint32_t s_commit_seq;    /* the request sequence the worker committed     */
static volatile uint32_t s_commit_ms;
static volatile uint32_t s_taken_seq;     /* the request sequence the net task last took   */

void net_reload_request(uint32_t what, uint32_t now_ms) {
    if (!what) return;
    if (s_req_seq == s_taken_seq) s_req_ms = now_ms;   /* the first one starts the clock */
    __atomic_fetch_or(&s_bits, what, __ATOMIC_ACQ_REL);
    s_req_seq = s_req_seq + 1u;
}

void net_reload_commit(uint32_t now_ms) {
    uint32_t seq = s_req_seq;
    if (seq == s_taken_seq || seq == s_commit_seq) return;
    s_commit_ms  = now_ms;
    s_commit_seq = seq;
}

uint32_t net_reload_take(uint32_t now_ms, bool tx_busy) {
    uint32_t seq = s_req_seq;
    if (seq == s_taken_seq) return 0;
    bool due = (uint32_t)(now_ms - s_req_ms) >= NET_RELOAD_MAX_WAIT_MS;
    if (!due && s_commit_seq == seq)
        due = (uint32_t)(now_ms - s_commit_ms) >= NET_RELOAD_SETTLE_MS && !tx_busy;
    if (!due) return 0;
    /* Atomic take-all: a plain load then s_bits &= ~bits could wipe a bit the worker ORed in
       between (a lost reload). A bit that lands after this exchange waits for the next take. */
    uint32_t bits = __atomic_exchange_n(&s_bits, 0u, __ATOMIC_ACQ_REL);
    s_taken_seq = seq;
    return bits;
}

bool net_reload_pending(void) {
    return s_req_seq != s_taken_seq;
}
