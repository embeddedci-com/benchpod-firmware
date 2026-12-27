/* test_swd_ll.c — host unit tests for the SWD line-protocol codec (swd_ll.c).
 * A fake fpga_swd_feed() records the emitted remote_bitbang bytes and feeds back
 * programmed sample bits, so we can check that a transfer encodes the request and
 * decodes ACK + data correctly — without any FPGA.  Ported from
 * rp2350/test/test_swd_ll.c to the lightweight CHECK() harness (no Unity).
 */
#include "swd_ll.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

/* ---- fake FPGA feed ----------------------------------------------------- */
#define REC_MAX 4096
static uint8_t rec[REC_MAX];
static size_t  rec_n;
static int     samp_q[512];   /* programmed sample bits, consumed per 'c' */
static int     samp_n, samp_idx;

static int     feeds;          /* fpga_swd_feed calls: each is SPI transactions on the pod */
static void fake_reset(void) { rec_n = 0; samp_n = 0; samp_idx = 0; feeds = 0; }
static void push_bit(int b)  { samp_q[samp_n++] = b & 1; }

/* ACK lands s_turnaround samples into the read stream — the standard SWD
 * turnaround, no sampling-latency compensation (w_read_bit samples after the
 * rising edge, so reads are in phase; see swd_ll.c).  With the default turnaround
 * of 1 that's 1 leading sample before ACK; the codec samples and discards it.
 * Push it so ACK and data land where swd_ll.c reads them. */
#define ACK_LEAD 1
static void push_lead(void) { for (int k = 0; k < ACK_LEAD; k++) push_bit(1); }
static void push_ack(uint8_t ack) {   /* 3 bits, LSB first */
    push_bit(ack >> 0); push_bit(ack >> 1); push_bit(ack >> 2);
}
static void push_word(uint32_t v) {   /* 32 data bits LSB-first + even parity */
    int parity = 0;
    for (int k = 0; k < 32; k++) { int b = (v >> k) & 1; push_bit(b); parity += b; }
    push_bit(parity & 1);
}

/* matches signal_engine.h prototype; swd_ll.c links against this */
size_t fpga_swd_feed(const uint8_t *in, size_t len, char *reply, size_t reply_cap,
                     size_t *reply_len, bool *exit_to_json, bool *quit) {
    *exit_to_json = false; *quit = false;
    feeds++;
    size_t r = 0;
    for (size_t k = 0; k < len; k++) {
        uint8_t b = in[k];
        if (rec_n < REC_MAX) rec[rec_n++] = b;
        if (b == 'c') {
            int bit = (samp_idx < samp_n) ? samp_q[samp_idx++] : 0;
            if (reply && r < reply_cap) reply[r] = bit ? '1' : '0';
            r++;
        }
    }
    *reply_len = r;
    return len;
}

/* ---- fake NRST pin ------------------------------------------------------ */
/* Since rev3, swd_ll_nreset() drives the pod's dedicated /NRST_CONTROL pin
 * (nrst_ctrl.c) instead of emitting 's'/'r' to the FPGA SWD engine.  Record the
 * calls so the tests can assert that nRESET never reaches the wire stream. */
static int  nrst_calls;
static bool nrst_state;
void nrst_ctrl_assert(bool asserted) { nrst_calls++; nrst_state = asserted; }

/* ---- fake SWD queue (swd_ll_batch) --------------------------------------- */
static uint8_t  gw_version = 44;
uint8_t signal_engine_fpga_version(void) { return gw_version; }
uint8_t signal_engine_fpga_features_cached(void) { return 0; }
static uint8_t  qbytes[4096];
static size_t   qbytes_n;
static int      q_runs, q_cfgs;
static int      q_wait_first;          /* answer WAIT at op 1 of the first run(s) */
int fpga_swdq_config(unsigned half, unsigned idle) { (void)half; (void)idle; q_cfgs++; return 0; }
static int      q_wait_at;             /* answer WAIT once at this op of a run (0: never) */
int fpga_swdq_run(const uint8_t *q, size_t len, uint16_t *consumed, uint8_t *flags) {
    memcpy(qbytes + qbytes_n, q, len); qbytes_n += len; q_runs++;
    if (q_wait_first > 0) {                 /* op 0 (a read) done, op 1's request byte taken */
        q_wait_first--; *consumed = 2; *flags = (uint8_t)(0x02 | (0x02 << 2)); return 0;
    }
    if (q_wait_at > 0) {
        size_t off = 0; int op = 0;
        while (off < len && op < q_wait_at) { off += (q[off] & 0x04u) ? 1u : 5u; op++; }
        if (off < len) {
            q_wait_at = 0; *consumed = (uint16_t)((off + 1u) & 0x1FFu);   /* 9 bits, as the gateware */
            *flags = (uint8_t)(0x02 | (0x02 << 2)); return 0;
        }
        q_wait_at -= op;
    }
    *consumed = (uint16_t)len; *flags = (uint8_t)(0x01 << 2);
    return 0;
}
int fpga_swdq_read(uint8_t *buf, size_t n) {
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)(0x10 + i);
    return 0;
}

static void setup(void) { fake_reset(); nrst_calls = 0; nrst_state = false; swd_ll_reset(); }

/* ---- tests -------------------------------------------------------------- */

static void test_request_encoding(void) {
    setup();
    push_lead();
    push_ack(SWD_ACK_OK);
    push_word(0);
    uint32_t data = 0;
    swd_ll_transfer(SWD_REQ_RnW, &data);
    /* phase 1 starts: drive ('O'), then start bit = write_bit(1) = 'e','g' */
    CHECK(rec[0] == 'O');
    CHECK(rec[1] == 'e');
    CHECK(rec[2] == 'g');
}

static void test_read_returns_value(void) {
    setup();
    push_lead();
    push_ack(SWD_ACK_OK);
    push_word(0xA5A50F0F);
    uint32_t data = 0;
    uint8_t ack = swd_ll_transfer(SWD_REQ_RnW, &data);
    CHECK(ack == SWD_ACK_OK);
    CHECK(data == 0xA5A50F0F);
}

static void test_read_parity_error(void) {
    setup();
    push_lead();
    push_ack(SWD_ACK_OK);
    /* push a word but flip the parity bit -> swd_ll flags SWD_ACK_PERR */
    for (int k = 0; k < 32; k++) push_bit((0xA5A50F0F >> k) & 1);
    int parity = 0; for (int k = 0; k < 32; k++) parity += (0xA5A50F0F >> k) & 1;
    push_bit((parity & 1) ^ 1);   /* wrong parity */
    uint32_t data = 0;
    uint8_t ack = swd_ll_transfer(SWD_REQ_RnW, &data);
    CHECK(ack & SWD_ACK_PERR);
}

static void test_wait_ack(void) {
    setup();
    push_lead();
    push_ack(SWD_ACK_WAIT);       /* no data phase samples needed */
    uint32_t data = 0;
    uint8_t ack = swd_ll_transfer(SWD_REQ_RnW, &data);
    CHECK(ack == SWD_ACK_WAIT);
}

static void test_write_encodes_value(void) {
    setup();
    push_lead();
    push_ack(SWD_ACK_OK);         /* write needs only the 3 ACK samples */
    uint32_t val = 0xC3C30FF0;
    uint8_t ack = swd_ll_transfer(0 /* DP write addr0 */, &val);
    CHECK(ack == SWD_ACK_OK);

    /* decode the 32 write bits after the last 'O' (drive-enable before data). */
    size_t last_O = 0;
    for (size_t k = 0; k < rec_n; k++) if (rec[k] == 'O') last_O = k;
    size_t j = last_O + 1;
    uint32_t got = 0;
    for (int b = 0; b < 32; b++) {
        /* each bit is a pair: 'e'/'g' => 1, 'd'/'f' => 0 */
        int one = (rec[j] == 'e');
        if (one) got |= (uint32_t)1 << b;
        j += 2;
    }
    CHECK(got == 0xC3C30FF0);
}

/* nRESET is a dedicated GPIO now, not an LA channel: swd_ll_nreset() must reach
 * nrst_ctrl_assert() and must NOT put anything on the remote_bitbang stream. */
static void test_nreset_uses_dedicated_pin(void) {
    setup();
    swd_ll_nreset(true);
    CHECK(nrst_calls == 1);
    CHECK(nrst_state == true);
    CHECK(rec_n == 0);          /* nothing emitted to the FPGA */

    swd_ll_nreset(false);
    CHECK(nrst_calls == 2);
    CHECK(nrst_state == false);
    CHECK(rec_n == 0);
}

/* Feeds per transfer: an AP read keeps its request in a feed of its own (the gap lets a slow AP
 * latch the posted data before the ACK is sampled); a DP read is one feed; a write is the request
 * with its ACK, then the data. */
static void test_feeds_per_transfer(void) {
    setup(); push_lead(); push_ack(SWD_ACK_OK); push_word(1);
    uint32_t d = 0;
    CHECK(swd_ll_transfer(SWD_REQ_APnDP | SWD_REQ_RnW, &d) == SWD_ACK_OK);
    CHECK(feeds == 2);
    setup(); push_lead(); push_ack(SWD_ACK_OK); push_word(2);
    CHECK(swd_ll_transfer(SWD_REQ_RnW, &d) == SWD_ACK_OK && d == 2);
    CHECK(feeds == 1);
    setup(); push_lead(); push_ack(SWD_ACK_OK);
    d = 3;
    CHECK(swd_ll_transfer(SWD_REQ_APnDP, &d) == SWD_ACK_OK);
    CHECK(feeds == 2);
}

/* Batches: the request packets the gateware gets, the 5-byte writes, and WAIT re-queues the
 * rest (the op that WAITed first). */
static void test_batch_bytes_and_wait(void) {
    setup();
    gw_version = 44;
    CHECK(!swd_ll_batch_supported());
    gw_version = 45;
    CHECK(swd_ll_batch_supported());
    swd_op_t ops[3] = {
        { SWD_REQ_RnW, 0 },                                                   /* DP IDR read   */
        { SWD_REQ_APnDP | SWD_REQ_A2 | SWD_REQ_A3, 0xDEADBEEF },              /* AP DRW write  */
        { SWD_REQ_APnDP | SWD_REQ_RnW | SWD_REQ_A2 | SWD_REQ_A3, 0 },         /* AP DRW read   */
    };
    uint32_t rd[3] = { 0 };
    uint8_t ack = 0;
    qbytes_n = 0; q_runs = 0; q_cfgs = 0;
    CHECK(swd_ll_batch(ops, 3, rd, &ack) == 3);
    CHECK(ack == SWD_ACK_OK);
    CHECK(q_cfgs == 1 && q_runs == 1);
    CHECK(qbytes_n == 7);
    CHECK(qbytes[0] == 0xA5);
    CHECK(qbytes[1] == 0xBB && qbytes[2] == 0xEF && qbytes[3] == 0xBE && qbytes[4] == 0xAD && qbytes[5] == 0xDE);
    CHECK(qbytes[6] == 0x9F);
    CHECK(rd[0] == 0x13121110u && rd[1] == 0x17161514u);

    /* WAIT on op 1 of the first run: op 0 is kept, ops 1.. are queued again */
    qbytes_n = 0; q_runs = 0; q_wait_first = 1;
    CHECK(swd_ll_batch(ops, 3, rd, &ack) == 3);
    CHECK(ack == SWD_ACK_OK);
    CHECK(q_runs == 2);
    CHECK(qbytes_n == 7 + 6);           /* the rerun starts at the write */
    CHECK(qbytes[7] == 0xBB);
    /* 102 writes and 2 reads are 512 bytes; the last read WAITs. Every write goes out once. */
    static swd_op_t big[104];
    uint32_t brd[104];
    for (int i = 0; i < 104; i++)
        big[i] = (swd_op_t){ SWD_REQ_APnDP | SWD_REQ_A2 | SWD_REQ_A3 | (i >= 102 ? SWD_REQ_RnW : 0), (uint32_t)i };
    for (int at = 101; at <= 103; at++) {
        qbytes_n = 0; q_wait_at = at;
        CHECK(swd_ll_batch(big, 104, brd, &ack) == 104 && ack == SWD_ACK_OK);
        int writes = 0;
        for (size_t k = 0; k < qbytes_n; k += (qbytes[k] & 0x04u) ? 1u : 5u) if (!(qbytes[k] & 0x04u)) writes++;
        CHECK(writes == 102 + (at == 101));   /* only the write that WAITed itself goes again */
    }
    q_wait_at = 0;
    gw_version = 44;
}

int main(void) {
    test_nreset_uses_dedicated_pin();
    test_request_encoding();
    test_read_returns_value();
    test_read_parity_error();
    test_wait_ack();
    test_write_encodes_value();
    test_feeds_per_transfer();
    test_batch_bytes_and_wait();
    if (failures == 0) { printf("PASS — all swd_ll tests\n"); return 0; }
    printf("FAILED — %d check(s)\n", failures);
    return 1;
}
