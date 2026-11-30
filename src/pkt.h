/* pkt.h - packet integrity (CRC-32) and a deterministic noise source.  Educational simulation only. */
#ifndef PKT_H
#define PKT_H
#include <stdint.h>
#include <stddef.h>

/* CRC-32 (IEEE 802.3, reflected, polynomial 0xEDB88320), bitwise: small and table-free. */
static inline uint32_t crc32_buf(const void *buf, size_t n) {
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(c & 1u)));
    }
    return ~c;
}

/* xorshift32 and an approximately Gaussian sample (sum of 4 uniforms, unit variance). */
typedef struct { uint32_t s; } rng_t;
static inline double rng_u(rng_t *r) {
    uint32_t x = r->s ? r->s : 2463534242u;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5; r->s = x;
    return (x >> 8) * (1.0 / 16777216.0);
}
static inline double rng_g(rng_t *r) { return (rng_u(r) + rng_u(r) + rng_u(r) + rng_u(r) - 2.0) * 1.7320508075688772; }
#endif
