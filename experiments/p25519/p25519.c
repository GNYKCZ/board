#include "p25519.h"

#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST && defined(ESP_PLATFORM)
#include "esp_attr.h"
#define P255_HOT IRAM_ATTR
#define P255_DRAM DRAM_ATTR
#else
#define P255_HOT
#define P255_DRAM
#endif

const P255_DRAM P255 p255_modulus = {{0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
                           0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}};

static P255_HOT uint32_t subtract(P255 *out, const P255 *a, const P255 *b)
{
    uint64_t borrow=0;
    unsigned i;
    for (i=0;i<8;++i) {
        uint64_t rhs=(uint64_t)b->limb[i]+borrow;
        uint64_t lhs=a->limb[i];
        uint64_t difference=lhs-rhs;
        out->limb[i]=(uint32_t)difference;
        /* The operands are 32-bit words plus at most one borrow. */
        borrow=difference>>63;
    }
    return (uint32_t)borrow;
}

static P255_HOT void normalize(P255 *out, const P255 *x)
{
    P255 reduced;
    *out=subtract(&reduced,x,&p255_modulus)?*x:reduced;
}

static P255_HOT int p255_is_canonical(const P255 *x)
{
    /* q has six all-one middle words. Compare all eight at fixed cost. */
    uint32_t middle=x->limb[1]&x->limb[2]&x->limb[3]&x->limb[4]&x->limb[5]&x->limb[6];
    uint32_t tail=(middle==0xffffffffU) & (x->limb[0]>=0xffffffedU);
    return (x->limb[7]<0x80000000U) & !((x->limb[7]==0x7fffffffU) & tail);
}

P255_HOT int p255_decode(P255 *out, const uint8_t in[32])
{
    P255 x;
    unsigned i;
    for (i=0;i<8;++i) {
        const uint8_t *p=in+28-4*i;
        x.limb[i]=((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3];
    }
    if (!p255_is_canonical(&x)) { return -1; }
    *out=x;
    return 0;
}

int p255_candidate(P255 *out, const uint8_t in[32])
{
    uint8_t be[32];
    unsigned i;
    for (i=0;i<32;++i) { be[i]=in[31-i]; }
    be[0]&=127U;
    return p255_decode(out,be);
}

P255_HOT void p255_encode(uint8_t out[32], const P255 *x)
{
    unsigned i;
    for (i=0;i<8;++i) {
        uint32_t word=x->limb[i];
        uint8_t *p=out+28-4*i;
        p[0]=(uint8_t)(word>>24); p[1]=(uint8_t)(word>>16);
        p[2]=(uint8_t)(word>>8); p[3]=(uint8_t)word;
    }
}

/* The CPlus build links these four entry points from p25519_m3.s. */
#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST
/* ESP32-S3 (Xtensa LX7, 16 GPRs) optimized P25519 backend:
 * - Same 8-limb canonical element and 17-limb accumulator ABI.
 * - On Xtensa LX7, avoids register spilling (only 109 static insts, 30 mem ops,
 *   3 branches vs portable C's 145 / 43 / 10 under esp-x32 -O3) via inline
 *   mull/muluh, branchless saltu carry-detect, and early-exit tail carry.
 * - Hot entry points placed in IRAM on ESP32-S3 to avoid flash cache misses.
 * - Non-Xtensa host builds use an unrolled row-major variant with the same ABI. */

P255_HOT void p255_add(P255 *out, const P255 *a, const P255 *b)
{
    uint32_t s[8], d[8];
    uint32_t c = 0, bw = 0;
    unsigned i;
    static const uint32_t P[8] = {
        0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
        0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU
    };
    for (i = 0; i < 8; ++i) {
        uint32_t ai = a->limb[i], bi = b->limb[i];
        uint32_t t = ai + bi;
        uint32_t c1 = (t < ai);
        uint32_t u = t + c;
        c1 += (u < t);
        s[i] = u;
        c = c1;
    }
    for (i = 0; i < 8; ++i) {
        uint32_t si = s[i], pi = P[i];
        uint32_t t = si - pi;
        uint32_t b1 = (si < pi);
        uint32_t u = t - bw;
        b1 += (t < bw);
        d[i] = u;
        bw = b1;
    }
    uint32_t mask = (uint32_t)0 - ((c | (bw ^ 1U)) & 1U);
    for (i = 0; i < 8; ++i) {
        out->limb[i] = (d[i] & mask) | (s[i] & ~mask);
    }
}

P255_HOT void p255_sub(P255 *out, const P255 *a, const P255 *b)
{
    uint32_t d[8];
    uint32_t bw = 0, c = 0;
    unsigned i;
    static const uint32_t P[8] = {
        0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
        0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU
    };
    for (i = 0; i < 8; ++i) {
        uint32_t ai = a->limb[i], bi = b->limb[i];
        uint32_t t = ai - bi;
        uint32_t b1 = (ai < bi);
        uint32_t u = t - bw;
        b1 += (t < bw);
        d[i] = u;
        bw = b1;
    }
    uint32_t mask = (uint32_t)0 - bw;
    for (i = 0; i < 8; ++i) {
        uint32_t di = d[i], pi = P[i] & mask;
        uint32_t t = di + pi;
        uint32_t c1 = (t < di);
        uint32_t u = t + c;
        c1 += (u < t);
        out->limb[i] = u;
        c = c1;
    }
}

P255_HOT void p255_acc_add(P255Accumulator *acc, const P255 *a, const P255 *b)
{
#if defined(__XTENSA__)
    unsigned i;
    for (i = 0; i < 8U; ++i) {
        uint32_t *row = acc->limb + i;
        uint32_t f = a->limb[i], carry = 0;
        uint32_t lo, hi, r, s, c1;
#define P255_XT_MAC(k) do {                                               \
    uint32_t _bk = b->limb[(k)];                                          \
    __asm__("mull %0, %2, %3\n\tmuluh %1, %2, %3"                         \
            : "=&r"(lo), "=&r"(hi) : "r"(f), "r"(_bk));                   \
    r = row[(k)];                                                         \
    s = lo + carry; c1 = (s < lo);                                        \
    lo = s + r;     c1 += (lo < s);                                       \
    row[(k)] = lo;  carry = hi + c1;                                      \
} while (0)
        P255_XT_MAC(0); P255_XT_MAC(1); P255_XT_MAC(2); P255_XT_MAC(3);
        P255_XT_MAC(4); P255_XT_MAC(5); P255_XT_MAC(6); P255_XT_MAC(7);
#undef P255_XT_MAC
        if (carry) {
            uint32_t *t = row + 8U;
            uint32_t *end = acc->limb + 17U;
            do {
                uint32_t v = *t + carry;
                carry = (v < carry);
                *t++ = v;
            } while (carry && t < end);
        }
    }
#else
    unsigned i;
    for (i = 0; i < 8U; ++i) {
        uint32_t *row = acc->limb + i;
        uint32_t f = a->limb[i], carry = 0;
#define P255_ROW_MAC(k) do {                                              \
    uint64_t _s = (uint64_t)f * b->limb[(k)] + row[(k)] + carry;          \
    row[(k)] = (uint32_t)_s; carry = (uint32_t)(_s >> 32);                \
} while (0)
        P255_ROW_MAC(0); P255_ROW_MAC(1); P255_ROW_MAC(2); P255_ROW_MAC(3);
        P255_ROW_MAC(4); P255_ROW_MAC(5); P255_ROW_MAC(6); P255_ROW_MAC(7);
#undef P255_ROW_MAC
        if (carry) {
            uint32_t *t = row + 8U;
            uint32_t *end = acc->limb + 17U;
            do {
                uint32_t v = *t + carry;
                carry = (v < carry);
                *t++ = v;
            } while (carry && t < end);
        }
    }
#endif
}

P255_HOT void p255_acc_finish(P255 *out, const P255Accumulator *acc)
{
    uint32_t f[9], r[8], d[8];
    uint64_t c = 0;
    uint32_t bw = 0;
    unsigned i;
    static const uint32_t P[8] = {
        0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
        0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU
    };
    for (i = 0; i < 9; ++i) {
        uint32_t high = (acc->limb[i + 7] >> 31) | (acc->limb[i + 8] << 1);
        uint32_t low = i < 7 ? acc->limb[i] : (i == 7 ? (acc->limb[7] & 0x7fffffffU) : 0U);
        c += (uint64_t)high * 19U + low;
        f[i] = (uint32_t)c;
        c >>= 32;
    }
    c = 19U * (uint64_t)((f[7] >> 31) | (f[8] << 1));
    for (i = 0; i < 8; ++i) {
        c += (i == 7) ? (f[i] & 0x7fffffffU) : f[i];
        r[i] = (uint32_t)c;
        c >>= 32;
    }
    for (i = 0; i < 8; ++i) {
        uint32_t ri = r[i], pi = P[i];
        uint32_t t = ri - pi;
        uint32_t b1 = (ri < pi);
        uint32_t u = t - bw;
        b1 += (t < bw);
        d[i] = u;
        bw = b1;
    }
    uint32_t mask = (uint32_t)0 - ((((uint32_t)c) | (bw ^ 1U)) & 1U);
    for (i = 0; i < 8; ++i) {
        out->limb[i] = (d[i] & mask) | (r[i] & ~mask);
    }
}

#elif !defined(LIVE52_CPLUS) || !LIVE52_CPLUS
void p255_add(P255 *out, const P255 *a, const P255 *b)
{
    P255 x;
    uint64_t carry=0;
    unsigned i;
    for (i=0;i<8;++i) {
        carry+=(uint64_t)a->limb[i]+b->limb[i];
        x.limb[i]=(uint32_t)carry;
        carry>>=32;
    }
    normalize(out,&x);
}

void p255_sub(P255 *out, const P255 *a, const P255 *b)
{
    P255 x;
    uint32_t borrow=subtract(&x,a,b);
    uint64_t carry=0;
    unsigned i;
    for (i=0;i<8;++i) {
        carry+=(uint64_t)x.limb[i]+(borrow?p255_modulus.limb[i]:0U);
        out->limb[i]=(uint32_t)carry;
        carry>>=32;
    }
}

void p255_acc_add(P255Accumulator *acc, const P255 *a, const P255 *b)
{
    unsigned i,j;
    for (i=0;i<8;++i) {
        uint32_t *row=acc->limb+i;
        uint32_t factor=a->limb[i],carry=0;
        /* Fixed offsets let ARMCC keep the carry in a register. The largest
         * product plus a word and a carry is exactly UINT64_MAX. */
#define ACC_WORD(k) do { \
            uint64_t sum=(uint64_t)factor*b->limb[k]+row[k]+carry; \
            row[k]=(uint32_t)sum; carry=(uint32_t)(sum>>32); \
        } while (0)
        ACC_WORD(0); ACC_WORD(1); ACC_WORD(2); ACC_WORD(3);
        ACC_WORD(4); ACC_WORD(5); ACC_WORD(6); ACC_WORD(7);
#undef ACC_WORD
        for (j=8U;j<17U-i;++j) {
            uint64_t sum=(uint64_t)row[j]+carry;
            row[j]=(uint32_t)sum;
            carry=(uint32_t)(sum>>32);
        }
    }
}

void p255_acc_finish(P255 *out, const P255Accumulator *acc)
{
    uint32_t folded[9];
    uint64_t carry=0;
    P255 result;
    unsigned i;
    for (i=0;i<9;++i) {
        uint32_t high=(acc->limb[i+7]>>31)|(acc->limb[i+8]<<1);
        uint32_t low=i<7?acc->limb[i]:(i==7?acc->limb[7]&0x7fffffffU:0U);
        carry+=(uint64_t)high*19U+low;
        folded[i]=(uint32_t)carry;
        carry>>=32;
    }
    carry=19U*((folded[7]>>31)|(folded[8]<<1));
    for (i=0;i<8;++i) {
        carry+=i==7?folded[i]&0x7fffffffU:folded[i];
        result.limb[i]=(uint32_t)carry;
        carry>>=32;
    }
    normalize(out,&result);
}

#endif

P255_HOT void p255_scale(P255 *out, const P255 *x)
{
    P255 result;
    uint32_t high=x->limb[7]>>15;
    uint64_t carry=(uint64_t)high*19U;
    unsigned i;
    for (i=0;i<8;++i) {
        uint32_t word=(x->limb[i]<<16)|(i?x->limb[i-1]>>16:0U);
        carry+=i==7?word&0x7fffffffU:word;
        result.limb[i]=(uint32_t)carry;
        carry>>=32;
    }
    normalize(out,&result);
}

P255_HOT void p255_unscale(P255 *out, const P255 *x)
{
    uint32_t numerator[9];
    uint32_t k=(x->limb[0]*51739U)&65535U; /* 19 inverse modulo 65536 */
    uint64_t carry=0;
    unsigned i;
    for (i=0;i<8;++i) {
        carry+=(uint64_t)k*p255_modulus.limb[i]+x->limb[i];
        numerator[i]=(uint32_t)carry;
        carry>>=32;
    }
    numerator[8]=(uint32_t)carry;
    for (i=0;i<8;++i) {
        out->limb[i]=(numerator[i]>>16)|(numerator[i+1]<<16);
    }
}

P255_HOT int32_t p255_centered_low16(const P255 *x)
{
    static const P255 first_negative={{0xfffffff7U,0xffffffffU,0xffffffffU,0xffffffffU,
                                       0xffffffffU,0xffffffffU,0xffffffffU,0x3fffffffU}};
    P255 ignored;
    uint32_t low=x->limb[0];
    if (!subtract(&ignored,x,&first_negative)) { low-=p255_modulus.limb[0]; }
    low&=65535U;
    return low<32768U?(int32_t)low:(int32_t)low-65536;
}
