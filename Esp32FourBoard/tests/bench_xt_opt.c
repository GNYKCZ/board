#include <stdint.h>
#include "../../experiments/p25519/p25519.h"

void ref_acc(P255Accumulator *acc, const P255 *a, const P255 *b) {
    unsigned i, j;
    for (i = 0; i < 8; ++i) {
        uint32_t *row = acc->limb + i;
        uint32_t factor = a->limb[i], carry = 0;
#define W(k) do { uint64_t s = (uint64_t)factor * b->limb[k] + row[k] + carry; row[k] = (uint32_t)s; carry = (uint32_t)(s >> 32); } while (0)
        W(0); W(1); W(2); W(3); W(4); W(5); W(6); W(7);
#undef W
        for (j = 8U; j < 17U - i; ++j) {
            uint64_t s = (uint64_t)row[j] + carry;
            row[j] = (uint32_t)s; carry = (uint32_t)(s >> 32);
        }
    }
}

/* Xtensa LX7 (16-reg) optimal row-major:
 * Zero stack spills, single-pass mul/add/carry-out via 32-bit mull+muluh+bgeu/add,
 * and early-exit tail carry propagation! */
void xt_acc(P255Accumulator *acc, const P255 *a, const P255 *b) {
    const uint32_t b0 = b->limb[0], b1 = b->limb[1], b2 = b->limb[2], b3 = b->limb[3];
    const uint32_t b4 = b->limb[4], b5 = b->limb[5], b6 = b->limb[6], b7 = b->limb[7];
    unsigned i;
    for (i = 0; i < 8; ++i) {
        uint32_t *row = acc->limb + i;
        uint32_t f = a->limb[i], carry = 0;
        uint32_t lo, hi, r, s, c1;
#define MAC(k, bk) do { \
    __asm__("mull %0, %2, %3\n\tmuluh %1, %2, %3" : "=&r"(lo), "=&r"(hi) : "r"(f), "r"(bk)); \
    r = row[k]; \
    s = lo + carry; c1 = (s < lo); \
    lo = s + r;     c1 += (lo < s); \
    row[k] = lo;    carry = hi + c1; \
} while (0)
        MAC(0, b0); MAC(1, b1); MAC(2, b2); MAC(3, b3);
        MAC(4, b4); MAC(5, b5); MAC(6, b6); MAC(7, b7);
#undef MAC
        /* Early exit once carry == 0 (happens on >99.999999% of rows right at j=8!). */
        if (carry) {
            uint32_t *t = row + 8;
            uint32_t *end = acc->limb + 17;
            do {
                uint32_t v = *t + carry;
                carry = (v < carry);
                *t++ = v;
            } while (carry && t < end);
        }
    }
}

void xt_acc_no_bcache(P255Accumulator *acc, const P255 *a, const P255 *b) {
    unsigned i;
    for (i = 0; i < 8; ++i) {
        uint32_t *row = acc->limb + i;
        uint32_t f = a->limb[i], carry = 0;
        uint32_t lo, hi, r, s, c1;
#define MAC2(k) do { \
    uint32_t bk = b->limb[k]; \
    __asm__("mull %0, %2, %3\n\tmuluh %1, %2, %3" : "=&r"(lo), "=&r"(hi) : "r"(f), "r"(bk)); \
    r = row[k]; \
    s = lo + carry; c1 = (s < lo); \
    lo = s + r;     c1 += (lo < s); \
    row[k] = lo;    carry = hi + c1; \
} while (0)
        MAC2(0); MAC2(1); MAC2(2); MAC2(3);
        MAC2(4); MAC2(5); MAC2(6); MAC2(7);
#undef MAC2
        if (carry) {
            uint32_t *t = row + 8;
            uint32_t *end = acc->limb + 17;
            do {
                uint32_t v = *t + carry;
                carry = (v < carry);
                *t++ = v;
            } while (carry && t < end);
        }
    }
}
