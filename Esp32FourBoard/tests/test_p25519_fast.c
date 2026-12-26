#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#define NS_PREFIX ref_
#include "../../experiments/p25519/p25519.h"

/* Compile reference and fast backends separately via wrapper functions below. */
extern void ref_add(P255 *, const P255 *, const P255 *);
extern void ref_sub(P255 *, const P255 *, const P255 *);
extern void ref_acc_add(P255Accumulator *, const P255 *, const P255 *);
extern void ref_acc_finish(P255 *, const P255Accumulator *);

extern void fast_add(P255 *, const P255 *, const P255 *);
extern void fast_sub(P255 *, const P255 *, const P255 *);
extern void fast_acc_add(P255Accumulator *, const P255 *, const P255 *);
extern void fast_acc_finish(P255 *, const P255Accumulator *);

static uint64_t rng_s = UINT64_C(0x9e3779b97f4a7c15);
static uint32_t rnd32(void) {
    uint64_t x = rng_s;
    x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
    rng_s = x;
    return (uint32_t)((x * UINT64_C(2685821657736338717)) >> 32);
}
static void rand_canon(P255 *x) {
    for (int i = 0; i < 8; ++i) x->limb[i] = rnd32();
    x->limb[7] &= 0x7fffffffU;
    /* Keep < p = 2^255 - 19 */
    int all1 = (x->limb[7] == 0x7fffffffU);
    for (int i = 1; i <= 6; ++i) all1 &= (x->limb[i] == 0xffffffffU);
    if (all1 && x->limb[0] >= 0xffffffedU) x->limb[0] -= 19U;
}

static int eq(const P255 *a, const P255 *b) {
    return memcmp(a, b, sizeof(P255)) == 0;
}
static int eq_acc(const P255Accumulator *a, const P255Accumulator *b) {
    return memcmp(a, b, sizeof(P255Accumulator)) == 0;
}

static void check_pair(const P255 *a, const P255 *b, const char *tag) {
    P255 r1, r2;
    ref_add(&r1, a, b); fast_add(&r2, a, b);
    if (!eq(&r1, &r2)) { fprintf(stderr, "FAIL add %s\n", tag); exit(1); }
    ref_sub(&r1, a, b); fast_sub(&r2, a, b);
    if (!eq(&r1, &r2)) { fprintf(stderr, "FAIL sub %s\n", tag); exit(1); }

    /* Aliasing checks */
    r1 = *a; r2 = *a;
    ref_add(&r1, &r1, b); fast_add(&r2, &r2, b);
    if (!eq(&r1, &r2)) { fprintf(stderr, "FAIL add alias a %s\n", tag); exit(1); }
    r1 = *a; r2 = *a;
    ref_sub(&r1, &r1, b); fast_sub(&r2, &r2, b);
    if (!eq(&r1, &r2)) { fprintf(stderr, "FAIL sub alias a %s\n", tag); exit(1); }
    r1 = *b; r2 = *b;
    ref_sub(&r1, a, &r1); fast_sub(&r2, a, &r2);
    if (!eq(&r1, &r2)) { fprintf(stderr, "FAIL sub alias b %s\n", tag); exit(1); }

    P255Accumulator a1, a2;
    memset(&a1, 0, sizeof(a1)); memset(&a2, 0, sizeof(a2));
    ref_acc_add(&a1, a, b); fast_acc_add(&a2, a, b);
    if (!eq_acc(&a1, &a2)) { fprintf(stderr, "FAIL acc_add %s\n", tag); exit(1); }
    ref_acc_finish(&r1, &a1); fast_acc_finish(&r2, &a2);
    if (!eq(&r1, &r2)) { fprintf(stderr, "FAIL acc_finish %s\n", tag); exit(1); }
}

static double sec_now(void) {
    return (double)clock() / (double)CLOCKS_PER_SEC;
}

int main(void) {
    const P255 edges[] = {
        {{0,0,0,0,0,0,0,0}},
        {{1,0,0,0,0,0,0,0}},
        {{19,0,0,0,0,0,0,0}},
        {{0xffffffecU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}}, /* p-1 */
        {{0xffffffebU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}}, /* p-2 */
        {{0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0x3fffffffU}},
        {{0xffffffffU,0,0xffffffffU,0,0xffffffffU,0,0xffffffffU,0x7fff0000U}},
        {{0,0xffffffffU,0,0xffffffffU,0,0xffffffffU,0,0x40000000U}},
    };
    size_t ne = sizeof(edges) / sizeof(edges[0]);
    for (size_t i = 0; i < ne; ++i)
        for (size_t j = 0; j < ne; ++j)
            check_pair(&edges[i], &edges[j], "edge");

    /* Max carry: 10 products of (p-1)*(p-1) + base (p-1) */
    P255Accumulator m1, m2;
    memset(&m1, 0, sizeof(m1));
    memcpy(&m1, &edges[3], sizeof(P255));
    m2 = m1;
    for (int k = 0; k < 10; ++k) {
        ref_acc_add(&m1, &edges[3], &edges[3]);
        fast_acc_add(&m2, &edges[3], &edges[3]);
        if (!eq_acc(&m1, &m2)) { fprintf(stderr, "FAIL 10x(p-1)^2 step %d\n", k); return 1; }
    }
    P255 f1, f2;
    ref_acc_finish(&f1, &m1); fast_acc_finish(&f2, &m2);
    if (!eq(&f1, &f2)) { fprintf(stderr, "FAIL 10x finish\n"); return 1; }
    /* Mathematical check: (p-1) + 10*(p-1)^2 == (-1) + 10*1 == 9 mod p! */
    if (f2.limb[0] != 9U || f2.limb[1] || f2.limb[7]) { fprintf(stderr, "FAIL algebraic 9 mod p\n"); return 1; }

    /* 50,000 random pairs + 5,000 random 10-product dot products */
    for (int i = 0; i < 50000; ++i) {
        P255 a, b; rand_canon(&a); rand_canon(&b);
        check_pair(&a, &b, "rand");
    }
    for (int i = 0; i < 5000; ++i) {
        P255 base; rand_canon(&base);
        memset(&m1, 0, sizeof(m1)); memcpy(&m1, &base, sizeof(P255));
        m2 = m1;
        int len = 1 + (int)(rnd32() % 10U);
        for (int k = 0; k < len; ++k) {
            P255 a, b; rand_canon(&a); rand_canon(&b);
            ref_acc_add(&m1, &a, &b); fast_acc_add(&m2, &a, &b);
        }
        ref_acc_finish(&f1, &m1); fast_acc_finish(&f2, &m2);
        if (!eq_acc(&m1, &m2) || !eq(&f1, &f2)) { fprintf(stderr, "FAIL rand dot %d\n", i); return 1; }
    }

    /* Speed benchmark (8-product dot like P1/P2 prefix) */
    const int iters = 200000;
    P255 va[8], vb[8];
    for (int k = 0; k < 8; ++k) { rand_canon(&va[k]); rand_canon(&vb[k]); }
    volatile uint32_t sink = 0;

    double t0 = sec_now();
    for (int i = 0; i < iters; ++i) {
        P255Accumulator acc = {{0}};
        for (int k = 0; k < 8; ++k) ref_acc_add(&acc, &va[k], &vb[k]);
        P255 o; ref_acc_finish(&o, &acc);
        sink ^= o.limb[0];
        va[0].limb[0] = (va[0].limb[0] + 1U) & 0x7fffffffU;
    }
    double t1 = sec_now();
    for (int i = 0; i < iters; ++i) {
        P255Accumulator acc = {{0}};
        for (int k = 0; k < 8; ++k) fast_acc_add(&acc, &va[k], &vb[k]);
        P255 o; fast_acc_finish(&o, &acc);
        sink ^= o.limb[0];
        va[0].limb[0] = (va[0].limb[0] + 1U) & 0x7fffffffU;
    }
    double t2 = sec_now();
    printf("PASS p25519_fast: 64 edge + 10x(p-1)^2(=9 mod p) + 50000 rand + 5000 dot products\n");
    printf("Host GCC -O3 200k x 8-term dots: ref=%.3fs fast=%.3fs speedup=%.2fx (sink=%u)\n",
           t1 - t0, t2 - t1, (t1 - t0) / (t2 - t1 > 0 ? t2 - t1 : 1e-9), (unsigned)sink);
    return 0;
}
