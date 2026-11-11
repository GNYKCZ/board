#include "dealer.h"
#include "refill.h"
#include <assert.h>
#include <string.h>

int host_read_parts(const uint8_t key[32], uint64_t step, const unsigned *parts,
                    unsigned count, uint8_t *out)
{
    WireSeedStream stream;
    unsigned i, at=0U;
    if (wire_seed_stream_init_id(&stream,key,step,1U)!=0) { return -1; }
    for (i=0U;i<count;++i) {
        if (wire_seed_read(&stream,out+at,parts[i])!=0) { return -1; }
        at+=parts[i];
    }
    return (int)at;
}
int host_fields(const uint8_t key[32], uint64_t step, unsigned id, uint8_t *out)
{
    WireSeedStream stream;
    unsigned i;
    if (wire_seed_stream_init_id(&stream,key,step,id)!=0) { return -1; }
    for (i=0U;i<stream.limit;++i) {
        FieldElement value;
        int status;
        do { status=wire_seed_field(&stream,&value); } while (status==0);
        if (status!=1 || field_to_bytes_be(out+FIELD_BYTES*i,&value)!=FIELD_OK) { return -1; }
    }
    return (int)stream.fields;
}
static int masks(void *context, uint8_t *out, size_t length)
{
    if (context==NULL || length!=64U) { return -1; }
    memcpy(out,context,64U);
    return 0;
}
int host_dealer_store(const uint8_t keys[64], const uint8_t raw[64], uint64_t step, uint8_t *out)
{
    ClientDealer dealer={0};
    MaterialRefill cache;
    DealerSeed seeds[2]={{keys,keys},{keys+32U,keys+32U}};
    const RuntimeCorrection *material;
    unsigned calls=0U;
    int status;
    refill_init(&cache,step,step+1U);
    if (client_dealer_begin(&dealer,seeds,step,masks,(void *)raw)!=0) { return -1; }
    assert(client_dealer_peek(&dealer)==NULL);
    do { status=client_dealer_poll(&dealer); ++calls; } while (status==0 && calls<400U);
    material=client_dealer_peek(&dealer);
    if (status!=1 || material==NULL || refill_store(&cache,step,material)!=0) { return -1; }
    memcpy(out,cache.slots[step%4U].bytes,REFILL_BYTES);
    client_dealer_clear(&dealer);
    assert(client_dealer_peek(&dealer)==NULL);
    assert(cache.next_generate==step+1U && cache.slots[step%4U].state==1U);
    return 0;
}
int host_failure_bounds(void)
{
    uint8_t key[32]={0}, raw[64], other[32]={1};
    unsigned rejected, i;
    WireSeedStream stream;
    FieldElement value={{17U}};
    RuntimeCorrection material={0};
    MaterialRefill cache;
    ClientDealer dealer={0};
    DealerSeed seeds[2]={{key,key},{other,other}};
    for (rejected=0U;rejected<4U;++rejected) {
        assert(wire_seed_stream_init_id(&stream,key,0U,1U)==0);
        for (i=0U;i<rejected;++i) {
            memset(stream.block,255,sizeof(stream.block)); stream.used=0U;
            assert(wire_seed_field(&stream,&value)==0);
        }
        memset(stream.block,0,sizeof(stream.block)); stream.used=0U;
        assert(wire_seed_field(&stream,&value)==1 && stream.fields==1U && stream.retry==0U);
    }
    assert(wire_seed_stream_init_id(&stream,key,0U,1U)==0);
    value.limb[0]=17U;
    for (i=0U;i<4U;++i) {
        memset(stream.block,255,sizeof(stream.block)); stream.used=0U;
        assert(wire_seed_field(&stream,&value)==(i==3U?-1:0));
    }
    assert(stream.failed && value.limb[0]==17U);
    assert(wire_seed_stream_init_id(&stream,key,0U,4U)==0);
    assert(wire_seed_read(&stream,raw,64U)==0);
    memset(raw,0x55,sizeof(raw));
    assert(wire_seed_read(&stream,raw,1U)==-1 && raw[0]==0x55U);
    assert(wire_seed_stream_init_id(&stream,key,0U,1U)==0);
    stream.counter=0U;
    assert(wire_seed_field(&stream,&value)==-1);
    assert(wire_seed_stream_init_id(&stream,key,0U,1U)==0);
    stream.counter=stream.max_blocks;
    stream.bytes=(stream.max_blocks-1U)*64U;
    assert(wire_seed_read(&stream,raw,64U)==0);
    assert(wire_seed_read(&stream,raw,1U)==-1);
    assert(wire_seed_stream_init_id(&stream,key,0U,1U)==0);
    stream.counter=UINT32_MAX;
    assert(wire_seed_read(&stream,raw,1U)==-1);

    refill_init(&cache,1U,2U);
    material.masks[3][1]=FIELD_MODULUS;
    assert(refill_store(&cache,1U,&material)==-1 && cache.next_generate==1U && cache.slots[1].state==0U);
    for (i=0U;i<REFILL_BYTES;++i) { assert(cache.slots[1].bytes[i]==0U); }
    memset(&material,0,sizeof(material));
    assert(refill_store(&cache,1U,&material)==0 && cache.next_generate==2U);

    assert(client_dealer_begin(&dealer,seeds,0U,masks,NULL)==0);
    for (i=0U;i<400U && client_dealer_poll(&dealer)>=0;++i) { }
    assert(i<400U && client_dealer_peek(&dealer)==NULL);
    {
        uint64_t first=(UINT64_C(1)<<32)-4U, step;
        uint8_t frame[71], body[12], credit[31];
        memset(&material,0,sizeof(material));
        refill_init(&cache,first,first+16U);
        for (step=first;step<first+16U;++step) {
            assert(refill_store(&cache,step,&material)==0);
            assert(cache.slots[step%4U].step==step);
            for (i=0;i<4U;++i) {
                assert(refill_encode_fragment(&cache,key,frame)==0);
                assert(refill_fragment_sent(&cache)==0);
            }
            assert(refill_encode_query(&cache,key,frame)==0);
            memset(body,0,sizeof(body));
            for (i=0;i<8U;++i) { body[7U-i]=(uint8_t)(step>>(8U*i)); }
            body[8]=0x8fU;
            assert(wire_p2_compact_encode(credit,sizeof(credit),key,WIRE_P2_COMPACT_STATUS,
                                         cache.query,body,sizeof(body))==0);
            assert(refill_credit(&cache,key,credit,sizeof(credit))==0);
            assert(refill_consume(&cache,step+4U)==-1);
            assert(refill_consume(&cache,step)==0);
            assert(cache.base==step+1U && cache.slots[step%4U].state==0U);
        }
    }
    return 0;
}
