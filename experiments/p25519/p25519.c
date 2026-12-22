#include "p25519.h"

const P255 p255_modulus = {{0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
                           0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}};

static uint32_t subtract(P255 *out, const P255 *a, const P255 *b)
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

static void normalize(P255 *out, const P255 *x)
{
    P255 reduced;
    *out=subtract(&reduced,x,&p255_modulus)?*x:reduced;
}

static int p255_is_canonical(const P255 *x)
{
    /* q has six all-one middle words. Compare all eight at fixed cost. */
    uint32_t middle=x->limb[1]&x->limb[2]&x->limb[3]&x->limb[4]&x->limb[5]&x->limb[6];
    uint32_t tail=(middle==0xffffffffU) & (x->limb[0]>=0xffffffedU);
    return (x->limb[7]<0x80000000U) & !((x->limb[7]==0x7fffffffU) & tail);
}

int p255_decode(P255 *out, const uint8_t in[32])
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

void p255_encode(uint8_t out[32], const P255 *x)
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
#if !defined(LIVE52_CPLUS) || !LIVE52_CPLUS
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

void p255_scale(P255 *out, const P255 *x)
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

void p255_unscale(P255 *out, const P255 *x)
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

int32_t p255_centered_low16(const P255 *x)
{
    static const P255 first_negative={{0xfffffff7U,0xffffffffU,0xffffffffU,0xffffffffU,
                                       0xffffffffU,0xffffffffU,0xffffffffU,0x3fffffffU}};
    P255 ignored;
    uint32_t low=x->limb[0];
    if (!subtract(&ignored,x,&first_negative)) { low-=p255_modulus.limb[0]; }
    low&=65535U;
    return low<32768U?(int32_t)low:(int32_t)low-65536;
}
