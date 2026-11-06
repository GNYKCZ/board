#include "p25519.h"

const P255 p255_modulus = {{0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
                           0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}};

static uint32_t subtract(P255 *out, const P255 *a, const P255 *b)
{
    uint64_t borrow=0;
    unsigned i;
    for (i=0;i<8;++i) {
        uint64_t rhs=(uint64_t)b->word[i]+borrow;
        uint64_t lhs=a->word[i];
        out->word[i]=(uint32_t)(lhs-rhs);
        borrow=lhs<rhs;
    }
    return (uint32_t)borrow;
}

static void normalize(P255 *out, const P255 *x)
{
    P255 reduced;
    *out=subtract(&reduced,x,&p255_modulus)?*x:reduced;
}

int p255_decode(P255 *out, const uint8_t in[32])
{
    P255 x, ignored;
    unsigned i,j;
    for (i=0;i<8;++i) {
        uint32_t word=0;
        for (j=0;j<4;++j) { word=(word<<8)|in[28-4*i+j]; }
        x.word[i]=word;
    }
    if (!subtract(&ignored,&x,&p255_modulus)) { return -1; }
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
    for (i=0;i<32;++i) { out[31-i]=(uint8_t)(x->word[i/4]>>(8*(i%4))); }
}

void p255_add(P255 *out, const P255 *a, const P255 *b)
{
    P255 x;
    uint64_t carry=0;
    unsigned i;
    for (i=0;i<8;++i) {
        carry+=(uint64_t)a->word[i]+b->word[i];
        x.word[i]=(uint32_t)carry;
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
        carry+=(uint64_t)x.word[i]+(borrow?p255_modulus.word[i]:0U);
        out->word[i]=(uint32_t)carry;
        carry>>=32;
    }
}

void p255_acc_add(P255Accumulator *acc, const P255 *a, const P255 *b)
{
    unsigned i,j;
    for (i=0;i<8;++i) {
        uint64_t carry=0;
        for (j=0;j<8;++j) {
            carry+=(uint64_t)a->word[i]*b->word[j]+acc->word[i+j];
            acc->word[i+j]=(uint32_t)carry;
            carry>>=32;
        }
        for (j=i+8;j<17;++j) {
            carry+=acc->word[j];
            acc->word[j]=(uint32_t)carry;
            carry>>=32;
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
        uint32_t high=(acc->word[i+7]>>31)|(acc->word[i+8]<<1);
        uint32_t low=i<7?acc->word[i]:(i==7?acc->word[7]&0x7fffffffU:0U);
        carry+=(uint64_t)high*19U+low;
        folded[i]=(uint32_t)carry;
        carry>>=32;
    }
    carry=19U*((folded[7]>>31)|(folded[8]<<1));
    for (i=0;i<8;++i) {
        carry+=i==7?folded[i]&0x7fffffffU:folded[i];
        result.word[i]=(uint32_t)carry;
        carry>>=32;
    }
    normalize(out,&result);
}

void p255_scale(P255 *out, const P255 *x)
{
    P255 result;
    uint32_t high=x->word[7]>>15;
    uint64_t carry=(uint64_t)high*19U;
    unsigned i;
    for (i=0;i<8;++i) {
        uint32_t word=(x->word[i]<<16)|(i?x->word[i-1]>>16:0U);
        carry+=i==7?word&0x7fffffffU:word;
        result.word[i]=(uint32_t)carry;
        carry>>=32;
    }
    normalize(out,&result);
}

void p255_unscale(P255 *out, const P255 *x)
{
    uint32_t numerator[9];
    uint32_t k=(x->word[0]*51739U)&65535U; /* 19 inverse modulo 65536 */
    uint64_t carry=0;
    unsigned i;
    for (i=0;i<8;++i) {
        carry+=(uint64_t)k*p255_modulus.word[i]+x->word[i];
        numerator[i]=(uint32_t)carry;
        carry>>=32;
    }
    numerator[8]=(uint32_t)carry;
    for (i=0;i<8;++i) {
        out->word[i]=(numerator[i]>>16)|(numerator[i+1]<<16);
    }
}

int32_t p255_centered_low16(const P255 *x)
{
    static const P255 first_negative={{0xfffffff7U,0xffffffffU,0xffffffffU,0xffffffffU,
                                       0xffffffffU,0xffffffffU,0xffffffffU,0x3fffffffU}};
    P255 ignored;
    uint32_t low=x->word[0];
    if (!subtract(&ignored,x,&first_negative)) { low-=p255_modulus.word[0]; }
    low&=65535U;
    return low<32768U?(int32_t)low:(int32_t)low-65536;
}
