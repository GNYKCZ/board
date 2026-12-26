#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "../../experiments/p25519/p25519.h"

static void ref_acc(P255Accumulator *acc, const P255 *a, const P255 *b) {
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

/* Variant A: load acc once, 8x8 row-major with single carry per step, defer tail carry! */
static void varA_acc(P255Accumulator *acc, const P255 *a, const P255 *b) {
    const uint32_t b0=b->limb[0],b1=b->limb[1],b2=b->limb[2],b3=b->limb[3];
    const uint32_t b4=b->limb[4],b5=b->limb[5],b6=b->limb[6],b7=b->limb[7];
    uint32_t r0=acc->limb[0],r1=acc->limb[1],r2=acc->limb[2],r3=acc->limb[3];
    uint32_t r4=acc->limb[4],r5=acc->limb[5],r6=acc->limb[6],r7=acc->limb[7];
    uint32_t r8=acc->limb[8],r9=acc->limb[9],r10=acc->limb[10],r11=acc->limb[11];
    uint32_t r12=acc->limb[12],r13=acc->limb[13],r14=acc->limb[14],r15=acc->limb[15];
    uint32_t r16=acc->limb[16];
    uint32_t c8=0,c9=0,c10=0,c11=0,c12=0,c13=0,c14=0,c15=0;
    uint32_t f, c;
    uint64_t s;
#define R(k, x, y) do { s=(uint64_t)f*(y)+(x)+c; (x)=(uint32_t)s; c=(uint32_t)(s>>32); } while(0)
#define ROW(ai, d0,d1,d2,d3,d4,d5,d6,d7, cout) do { \
    f = (ai); c = 0; \
    R(0,d0,b0); R(1,d1,b1); R(2,d2,b2); R(3,d3,b3); \
    R(4,d4,b4); R(5,d5,b5); R(6,d6,b6); R(7,d7,b7); \
    (cout) = c; \
} while(0)
    ROW(a->limb[0], r0,r1,r2,r3,r4,r5,r6,r7, c8);
    ROW(a->limb[1], r1,r2,r3,r4,r5,r6,r7,r8, c9);
    ROW(a->limb[2], r2,r3,r4,r5,r6,r7,r8,r9, c10);
    ROW(a->limb[3], r3,r4,r5,r6,r7,r8,r9,r10, c11);
    ROW(a->limb[4], r4,r5,r6,r7,r8,r9,r10,r11, c12);
    ROW(a->limb[5], r5,r6,r7,r8,r9,r10,r11,r12, c13);
    ROW(a->limb[6], r6,r7,r8,r9,r10,r11,r12,r13, c14);
    ROW(a->limb[7], r7,r8,r9,r10,r11,r12,r13,r14, c15);
#undef ROW
#undef R
    /* Single deferred carry sweep across columns 8..16! Each c_k <= 2^32-1. */
    s=(uint64_t)r8+c8; r8=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r9+c9+c; r9=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r10+c10+c; r10=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r11+c11+c; r11=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r12+c12+c; r12=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r13+c13+c; r13=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r14+c14+c; r14=(uint32_t)s; c=(uint32_t)(s>>32);
    s=(uint64_t)r15+c15+c; r15=(uint32_t)s; c=(uint32_t)(s>>32);
    r16+=c;
    acc->limb[0]=r0;acc->limb[1]=r1;acc->limb[2]=r2;acc->limb[3]=r3;
    acc->limb[4]=r4;acc->limb[5]=r5;acc->limb[6]=r6;acc->limb[7]=r7;
    acc->limb[8]=r8;acc->limb[9]=r9;acc->limb[10]=r10;acc->limb[11]=r11;
    acc->limb[12]=r12;acc->limb[13]=r13;acc->limb[14]=r14;acc->limb[15]=r15;
    acc->limb[16]=r16;
}

/* Variant B: row-major with inline tail carry folded immediately into next row's top limb!
 * Zero extra c8..c15 registers needed — ideal for 16-register Xtensa LX7! */
static void varB_acc(P255Accumulator *acc, const P255 *a, const P255 *b) {
    const uint32_t b0=b->limb[0],b1=b->limb[1],b2=b->limb[2],b3=b->limb[3];
    const uint32_t b4=b->limb[4],b5=b->limb[5],b6=b->limb[6],b7=b->limb[7];
    uint32_t *p = acc->limb;
    uint32_t r0=p[0],r1=p[1],r2=p[2],r3=p[3],r4=p[4],r5=p[5],r6=p[6],r7=p[7];
    uint32_t r8=p[8],r9=p[9],r10=p[10],r11=p[11],r12=p[12],r13=p[13],r14=p[14],r15=p[15],r16=p[16];
    uint32_t f, c; uint64_t s;
#define R(x,y) do { s=(uint64_t)f*(y)+(x)+c; (x)=(uint32_t)s; c=(uint32_t)(s>>32); } while(0)
#define ROW(i,d0,d1,d2,d3,d4,d5,d6,d7,t0) do { \
    f=a->limb[i]; c=0; \
    R(d0,b0); R(d1,b1); R(d2,b2); R(d3,b3); R(d4,b4); R(d5,b5); R(d6,b6); R(d7,b7); \
    s=(uint64_t)(t0)+c; (t0)=(uint32_t)s; c=(uint32_t)(s>>32); \
} while(0)
    /* Store high carry cleanly via uint64_t addition for rows 0..7 */
    uint64_t t;
    f=a->limb[0]; c=0; R(r0,b0);R(r1,b1);R(r2,b2);R(r3,b3);R(r4,b4);R(r5,b5);R(r6,b6);R(r7,b7);
    t=(uint64_t)r8+c; r8=(uint32_t)t; if(t>>32){ if(!++r9)if(!++r10)if(!++r11)if(!++r12)if(!++r13)if(!++r14)if(!++r15)++r16; }
    f=a->limb[1]; c=0; R(r1,b0);R(r2,b1);R(r3,b2);R(r4,b3);R(r5,b4);R(r6,b5);R(r7,b6);R(r8,b7);
    t=(uint64_t)r9+c; r9=(uint32_t)t; if(t>>32){ if(!++r10)if(!++r11)if(!++r12)if(!++r13)if(!++r14)if(!++r15)++r16; }
    f=a->limb[2]; c=0; R(r2,b0);R(r3,b1);R(r4,b2);R(r5,b3);R(r6,b4);R(r7,b5);R(r8,b6);R(r9,b7);
    t=(uint64_t)r10+c; r10=(uint32_t)t; if(t>>32){ if(!++r11)if(!++r12)if(!++r13)if(!++r14)if(!++r15)++r16; }
    f=a->limb[3]; c=0; R(r3,b0);R(r4,b1);R(r5,b2);R(r6,b3);R(r7,b4);R(r8,b5);R(r9,b6);R(r10,b7);
    t=(uint64_t)r11+c; r11=(uint32_t)t; if(t>>32){ if(!++r12)if(!++r13)if(!++r14)if(!++r15)++r16; }
    f=a->limb[4]; c=0; R(r4,b0);R(r5,b1);R(r6,b2);R(r7,b3);R(r8,b4);R(r9,b5);R(r10,b6);R(r11,b7);
    t=(uint64_t)r12+c; r12=(uint32_t)t; if(t>>32){ if(!++r13)if(!++r14)if(!++r15)++r16; }
    f=a->limb[5]; c=0; R(r5,b0);R(r6,b1);R(r7,b2);R(r8,b3);R(r9,b4);R(r10,b5);R(r11,b6);R(r12,b7);
    t=(uint64_t)r13+c; r13=(uint32_t)t; if(t>>32){ if(!++r14)if(!++r15)++r16; }
    f=a->limb[6]; c=0; R(r6,b0);R(r7,b1);R(r8,b2);R(r9,b3);R(r10,b4);R(r11,b5);R(r12,b6);R(r13,b7);
    t=(uint64_t)r14+c; r14=(uint32_t)t; if(t>>32){ if(!++r15)++r16; }
    f=a->limb[7]; c=0; R(r7,b0);R(r8,b1);R(r9,b2);R(r10,b3);R(r11,b4);R(r12,b5);R(r13,b6);R(r14,b7);
    t=(uint64_t)r15+c; r15=(uint32_t)t; r16+=(uint32_t)(t>>32);
#undef ROW
#undef R
    p[0]=r0;p[1]=r1;p[2]=r2;p[3]=r3;p[4]=r4;p[5]=r5;p[6]=r6;p[7]=r7;
    p[8]=r8;p[9]=r9;p[10]=r10;p[11]=r11;p[12]=r12;p[13]=r13;p[14]=r14;p[15]=r15;p[16]=r16;
}

int main(void) {
    P255 a = {{0xffffffecU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}};
    P255 b = {{0x12345678U,0x9abcdef0U,0xfedcba98U,0x76543210U,0xdeadbeefU,0xcafebabeU,0x01234567U,0x55aa55aaU}};
    P255Accumulator ar={{0}}, aa={{0}}, ab={{0}};
    memcpy(&ar, &a, sizeof(a)); aa = ab = ar;
    for (int k=0;k<10;++k) { ref_acc(&ar,&a,&b); varA_acc(&aa,&a,&b); varB_acc(&ab,&a,&b); }
    if (memcmp(&ar,&aa,sizeof(ar)) || memcmp(&ar,&ab,sizeof(ar))) { fprintf(stderr,"MISMATCH!\n"); return 1; }
    volatile uint32_t sink = 0;
    const int N = 500000;
    clock_t t0 = clock();
    for (int i=0;i<N;++i){ P255Accumulator x={{0}}; for(int k=0;k<8;++k) ref_acc(&x,&a,&b); sink^=x.limb[0]^x.limb[16]; __asm__ volatile(""::"m"(x):"memory"); a.limb[0]=(a.limb[0]+1U)&0x7fffffffU; }
    clock_t t1 = clock();
    for (int i=0;i<N;++i){ P255Accumulator x={{0}}; for(int k=0;k<8;++k) varA_acc(&x,&a,&b); sink^=x.limb[0]^x.limb[16]; __asm__ volatile(""::"m"(x):"memory"); a.limb[0]=(a.limb[0]+1U)&0x7fffffffU; }
    clock_t t2 = clock();
    for (int i=0;i<N;++i){ P255Accumulator x={{0}}; for(int k=0;k<8;++k) varB_acc(&x,&a,&b); sink^=x.limb[0]^x.limb[16]; __asm__ volatile(""::"m"(x):"memory"); a.limb[0]=(a.limb[0]+1U)&0x7fffffffU; }
    clock_t t3 = clock();
    printf("ref=%.3fs  varA=%.3fs (%.2fx)  varB=%.3fs (%.2fx) sink=%u\n",
        (double)(t1-t0)/CLOCKS_PER_SEC,
        (double)(t2-t1)/CLOCKS_PER_SEC, (double)(t1-t0)/(t2-t1>0?t2-t1:1),
        (double)(t3-t2)/CLOCKS_PER_SEC, (double)(t1-t0)/(t3-t2>0?t3-t2:1), (unsigned)sink);
    return 0;
}
