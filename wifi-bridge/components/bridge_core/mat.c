// IPv4 pseudo-bridge. Only Ethernet and ARP addresses change. DHCP keeps
// chaddr and the client ID, but requests broadcast delivery before binding.
#include "mat.h"
#include <string.h>

static unsigned be16(const uint8_t *p) { return (p[0] << 8) | p[1]; }
static bool unicast(const uint8_t *a) { return !(a[0] & 1) && memcmp(a, (uint8_t[6]){0}, 6); }
static mat_client_t *lookup(mat_t *m, const uint8_t *ip, uint32_t now, bool create)
{
    if (!ip[0] || ip[0] >= 224 || ip[0] == 127)
        return NULL;
    mat_client_t *old = m->clients;
    for (int i = 0; i < MAT_CLIENTS; i++) {
        mat_client_t *c = &m->clients[i];
        if (c->ip[0] && now - c->seen > 3600)
            c->ip[0] = 0;
        if (!memcmp(c->ip, ip, 4))
            return c;
        if (!c->ip[0] || (old->ip[0] && now - c->seen > now - old->seen))
            old = c;
    }
    if (!create)
        return NULL;
    memcpy(old->ip, ip, 4);
    return old;
}

static bool arp(const uint8_t *f, size_t n)
{
    return n >= 42 && !memcmp(f + 14, (uint8_t[]){0, 1, 8, 0, 6, 4, 0}, 7) && (f[21] == 1 || f[21] == 2);
}
static bool ipv4(const uint8_t *f, size_t n)
{
    if (n < 34 || f[14] >> 4 != 4)
        return false;
    unsigned h = (f[14] & 15) * 4, total = be16(f + 16);
    return h >= 20 && total >= h && total <= n - 14;
}
static uint8_t *bootp(uint8_t *f, bool request)
{
    unsigned h = (f[14] & 15) * 4, total = be16(f + 16);
    if (f[23] != 17 || (be16(f + 20) & 0x3fff) || total < h + 8 + 236)
        return NULL;
    uint8_t *udp = f + 14 + h, *b = udp + 8;
    if (be16(udp) != (request ? 68 : 67) || be16(udp + 2) != (request ? 67 : 68) ||
        be16(udp + 4) != total - h || b[0] != (request ? 1 : 2) || b[1] != 1 || b[2] != 6)
        return NULL;
    return b;
}
bool mat_out(mat_t *m, uint8_t *f, size_t n, uint32_t now)
{
    if (!f || !m || n < 14 || n > 1514)
        return false;
    if (!unicast(f + 6) || !memcmp(f + 6, m->station, 6) || !memcmp(f, f + 6, 6) ||
        !memcmp(f, (uint8_t[]){1, 0x80, 0xc2, 0, 0}, 5))
        return false;
    uint8_t *src;
    switch (be16(f + 12)) {
    case 0x0806:
        if (!arp(f, n) || memcmp(f + 22, f + 6, 6))
            return false;
        memcpy(f + 22, m->station, 6);
        src = f + 28;
        break;
    case 0x0800: {
        if (!ipv4(f, n))
            return false;
        uint8_t *b = bootp(f, true);
        if (b && !memcmp(b + 12, (uint8_t[4]){0}, 4)) {
            if (memcmp(b + 28, f + 6, 6))
                return false;
            b[10] |= 0x80;
            b[-2] = b[-1] = 0; // IPv4 permits an omitted UDP checksum
        }
        src = f + 26;
        break;
    }
    default:
        return false;
    }
    mat_client_t *c = lookup(m, src, now, true);
    if (c) {
        memcpy(c->mac, f + 6, 6);
        c->seen = now;
    }
    memcpy(f + 6, m->station, 6);
    return true;
}
bool mat_in(mat_t *m, uint8_t *f, size_t n, uint32_t now)
{
    if (!f || !m || n < 14 || n > 1514)
        return false;
    if (!unicast(f + 6) || !memcmp(f + 6, m->station, 6))
        return false;
    bool group = f[0] & 1;
    if (!group && memcmp(f, m->station, 6))
        return false;
    bool is_arp = be16(f + 12) == 0x0806;
    if (is_arp) {
        if (!arp(f, n))
            return false;
    } else if (be16(f + 12) == 0x0800) {
        if (!ipv4(f, n))
            return false;
        uint8_t *b = bootp(f, false);
        if (b && unicast(b + 28) && memcmp(b + 28, m->station, 6)) {
            if (!group)
                memcpy(f, b + 28, 6);
            return true;
        }
    } else
        return false;
    if (group)
        return true;
    mat_client_t *c = lookup(m, f + (is_arp ? 38 : 30), now, false);
    if (!c)
        return false;
    memcpy(f, c->mac, 6);
    if (is_arp)
        memcpy(f + 32, c->mac, 6);
    return true;
}
