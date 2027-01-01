#include "lms.h"

#include <string.h>

#include "hmac_sha256.h"

#define LMS_TYPE   6u   // LMS_SHA256_M32_H10
#define OTS_TYPE   4u   // LMOTS_SHA256_N32_W8
#define N          32
#define H          10
#define P          34   // 32 digest bytes and a 16-bit checksum, one chain each
#define D_PBLC     0x8080u
#define D_MESG     0x8181u
#define D_LEAF     0x8282u
#define D_INTR     0x8383u

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

// Every hash starts with I || u32(q or node number) || u16(domain or chain number).
static void start(sha256_ctx_t *c, const uint8_t *id, uint32_t n, uint16_t d)
{
    const uint8_t h[6] = {(uint8_t)(n >> 24), (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n,
                          (uint8_t)(d >> 8), (uint8_t)d};
    sha256_init(c);
    sha256_update(c, id, 16);
    sha256_update(c, h, sizeof(h));
}

bool lms_verify(const uint8_t pub[LMS_PUB_LEN], const uint8_t *msg, size_t msg_len,
                const uint8_t sig[LMS_SIG_LEN])
{
    const uint8_t *id = pub + 8, *root = pub + 24;
    const uint32_t q = be32(sig);
    const uint8_t *ots = sig + 4;            // type, C, y[0..P-1]
    const uint8_t *y = ots + 4 + N;
    const uint8_t *type = y + P * N, *path = type + 4;
    if (be32(pub) != LMS_TYPE || be32(pub + 4) != OTS_TYPE || be32(ots) != OTS_TYPE ||
        be32(type) != LMS_TYPE || q >= (1u << H)) {
        return false;
    }

    // Q = H(I || q || D_MESG || C || message), then its checksum
    sha256_ctx_t c, k;
    uint8_t d[N + 2];
    start(&c, id, q, D_MESG);
    sha256_update(&c, ots + 4, N);
    sha256_update(&c, msg, msg_len);
    sha256_final(&c, d);
    unsigned sum = 0;
    for (int i = 0; i < N; i++) {
        sum += 255u - d[i];
    }
    d[N] = (uint8_t)(sum >> 8);
    d[N + 1] = (uint8_t)sum;

    // The one-time public key: finish each chain, hash the ends
    uint8_t t[N];
    start(&k, id, q, D_PBLC);
    for (int i = 0; i < P; i++) {
        memcpy(t, y + i * N, N);
        for (unsigned j = d[i]; j < 255; j++) {
            const uint8_t step = (uint8_t)j;
            start(&c, id, q, (uint16_t)i);
            sha256_update(&c, &step, 1);
            sha256_update(&c, t, N);
            sha256_final(&c, t);
        }
        sha256_update(&k, t, N);
    }
    sha256_final(&k, t);

    // Its leaf, then up the tree to the root
    uint32_t node = (1u << H) + q;
    start(&c, id, node, D_LEAF);
    sha256_update(&c, t, N);
    sha256_final(&c, t);
    for (int i = 0; i < H; i++, node >>= 1) {
        const uint8_t *side = path + i * N;
        start(&c, id, node >> 1, D_INTR);
        sha256_update(&c, node & 1 ? side : t, N);
        sha256_update(&c, node & 1 ? t : side, N);
        sha256_final(&c, t);
    }
    return memcmp(t, root, N) == 0;
}

bool hss_verify(const uint8_t pub[LMS_PUB_LEN], const uint8_t *msg, size_t msg_len,
                const uint8_t sig[HSS_SIG_LEN])
{
    const uint8_t *release = sig + HSS_L1_PUB_OFF;
    return be32(sig) == 1 && lms_verify(pub, release, LMS_PUB_LEN, sig + 4) &&
           lms_verify(release, msg, msg_len, sig + HSS_L1_SIG_OFF);
}
