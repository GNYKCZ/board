#include "wire_identity.h"
#include "dealer.h"
#include <string.h>
int host_stream(const uint8_t *key,uint64_t step,unsigned id,uint8_t *out,unsigned *stats)
{
    WireSeedStream s; unsigned i; FieldElement f; int status;
    if (wire_seed_stream_init_id(&s,key,step,id)!=0) { return -1; }
    for (i=0;i<s.limit;++i) {
        do { status=wire_seed_field(&s,&f); } while (status==0);
        if (status<0 || field_to_bytes_be(out+16U*i,&f)!=0) { return -1; }
    }
    stats[0]=s.counter-1U; stats[1]=s.bytes; return 0;
}
static int mask_bytes(void *context,uint8_t *out,size_t length)
{ if (!context || length!=64U) { return -1; } memcpy(out,context,64U); return 0; }
int host_dealer(const uint8_t *key1,const uint8_t *key2,const uint8_t *raw,uint64_t step,uint8_t *out)
{
    ClientDealer job={0}; RuntimeCorrection correction;
    DealerSeed seeds[2]={{key1,key1},{key2,key2}}; unsigned calls=0,i; int status;
    if (client_dealer_begin(&job,seeds,step,mask_bytes,(void *)raw)!=0) { return -1; }
    do { status=client_dealer_poll(&job); ++calls; } while (!status && calls<400U);
    if (status!=1 || client_dealer_take(&job,&correction)!=0) { return -1; }
    for (i=0;i<13U;++i) {
        const FieldElement *p=i<5U?&correction.w[i]:&correction.masks[(i-5U)/2U][(i-5U)&1U];
        if (field_to_bytes_be(out+16U*i,p)!=0) { return -1; }
    }
    return (int)calls;
}
int host_failure_tests(void)
{
    WireSeedStream s; FieldElement out={{17U}},bad=FIELD_MODULUS;
    uint8_t key[32]={0},raw[64]; unsigned i;
    ClientDealer job={0}; RuntimeCorrection correction; uint8_t other[32]={1};
    DealerSeed seeds[2]={{key,key},{other,other}}; int status;
    for (i=0;i<4U;++i) {
        unsigned j;
        (void)wire_seed_stream_init_id(&s,key,0,1);
        memset(s.block,255,64); memset(s.block+16U*i,0,16); s.used=0;
        for (j=0;j<i;++j) { if (wire_seed_field(&s,&out)!=0) { return 1; } }
        if (wire_seed_field(&s,&out)!=1 || out.limb[0]!=0 || s.fields!=1U) { return 2; }
    }
    (void)wire_seed_stream_init_id(&s,key,0,1); s.used=0; memset(s.block,255,64);
    out.limb[0]=17;
    for (i=0;i<3U;++i) { if (wire_seed_field(&s,&out)!=0) { return 3; } }
    if (wire_seed_field(&s,&out)!=-1 || !s.failed || out.limb[0]!=17 || s.bytes!=64U ||
        wire_seed_field(&s,&out)!=-1) { return 4; }
    (void)wire_seed_stream_init_id(&s,key,0,4);
    if (wire_seed_read(&s,raw,64)!=0 || wire_seed_read(&s,raw,1)!=-1 || !s.failed) { return 5; }
    (void)wire_seed_stream_init_id(&s,key,0,1); s.counter=0;
    if (wire_seed_field(&s,&out)!=-1 || !s.failed) { return 6; }
    (void)wire_seed_stream_init_id(&s,key,0,1);
    if (wire_seed_attempt(&s,WIRE_SEED_V,0,0,&out)!=-1 || !s.failed) { return 7; }
    if (wire_seed_stream_init_id(&s,key,1,5)!=-1 || !s.failed) { return 8; }
    if (field_acc_product(NULL,&out,&bad)!=-1) { return 9; }
    /* Fail late, after all 85 field shares: no partial correction can be taken. */
    if (client_dealer_begin(&job,seeds,0,mask_bytes,NULL)!=0) { return 10; }
    for (i=0;i<400U;++i) { status=client_dealer_poll(&job); if (status<0) { break; } }
    if (i==400U || client_dealer_take(&job,&correction)!=-1 || client_dealer_poll(&job)!=-1 ||
        client_dealer_begin(&job,seeds,0,mask_bytes,raw)!=-1) { return 11; }
    return 0;
}
