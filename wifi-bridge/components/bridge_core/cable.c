// Direct cable or switch. See cable.h.
#include "cable.h"

#include <string.h>

void cable_init(cable_t *c, bool shared)
{
    memset(c, 0, sizeof(*c));
    c->shared = shared;
}

void cable_link(cable_t *c, bool up, int64_t now_us)
{
    if (!up) {
        cable_init(c, false);
    } else if (!c->link) {
        c->link = true;
        c->up_us = now_us;
        c->ping_us = now_us + 500000;
    }
}

void cable_rx(cable_t *c, const uint8_t own[6], const uint8_t *f, size_t len, int64_t now_us)
{
    static const uint8_t zero[6], group[5] = {0x01, 0x80, 0xC2, 0x00, 0x00};
    if (len < 14 || c->shared) {
        return;
    }
    const uint8_t *src = f + 6;
    if ((src[0] & 1) || !memcmp(src, zero, 6) || !memcmp(src, own, 6)) {
        return;
    }
    // STP, and LLDP by its EtherType. Not the whole 01-80-C2-00-00-0x range: a pod on a direct cable
    // sends its EMI test stream to -0F, and any device may send pause frames to -01.
    if ((!memcmp(f, group, 5) && f[5] == 0) || (f[12] == 0x88 && f[13] == 0xCC)) {
        c->shared = c->switch_frame = true;
        memcpy(c->mac[1], src, 6);
        c->have[1] = true;
    } else if (!c->have[0]) {
        memcpy(c->mac[0], src, 6);
        c->have[0] = true;
        c->first_us = now_us;
    } else if (memcmp(c->mac[0], src, 6)) {
        memcpy(c->mac[1], src, 6);
        c->have[1] = c->shared = true;
    }
}

cable_verdict_t cable_verdict(const cable_t *c, int64_t now_us)
{
    if (c->shared) {
        return CABLE_SHARED;
    }
    if (!c->link) {
        return CABLE_DOWN;
    }
    if (now_us - c->up_us < CABLE_LISTEN_US || (c->have[0] && now_us - c->first_us < CABLE_QUIET_US)) {
        return CABLE_LISTENING;
    }
    return CABLE_DIRECT;
}

bool cable_ping_due(cable_t *c, int64_t now_us)
{
    if (cable_verdict(c, now_us) != CABLE_LISTENING || now_us < c->ping_us) {
        return false;
    }
    c->ping_us = now_us + 1500000;
    return true;
}

void cable_build_ping(const uint8_t own[6], uint8_t out[CABLE_PING_LEN])
{
    static const uint8_t head[] = {0x33, 0x33, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0x86, 0xDD,  // to all nodes
                                   0x60, 0, 0, 0, 0, 8, 58, 255,                           // ICMPv6, 8 bytes
                                   0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFE, 0, 0, 0,
                                   0xFF, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1,
                                   128, 0, 0, 0, 0x42, 0x57, 0, 1};                        // echo request
    _Static_assert(sizeof(head) == CABLE_PING_LEN, "ping length");
    memcpy(out, head, sizeof(head));
    memcpy(out + 6, own, 6);
    out[30] = own[0] ^ 2;
    memcpy(out + 31, own + 1, 2);
    memcpy(out + 35, own + 3, 3);
    uint32_t sum = 8 + 58;  // the pseudo header's length and next header
    for (int i = 22; i < CABLE_PING_LEN; i += 2) {
        sum += (uint32_t)(out[i] << 8 | out[i + 1]);
    }
    sum = (sum & 0xFFFF) + (sum >> 16);
    sum = ~(sum + (sum >> 16));
    out[56] = (uint8_t)(sum >> 8);
    out[57] = (uint8_t)sum;
}
