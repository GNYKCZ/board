/* P25519 v1 material stream. Included by wire_identity.c to share SHA256. */
#include "control_dimensions.h"
#include <string.h>

static uint32_t read_le(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
#if defined(__CC_ARM)
#define STREAM_INLINE static __forceinline
#else
#define STREAM_INLINE static inline
#endif
STREAM_INLINE uint32_t rol(uint32_t x,unsigned n) { return (x<<n)|(x>>(32U-n)); }
/* Each quarter touches four distinct words. Keep the intermediate
 * values in registers, with constant rotation distances on Cortex-M3. */
STREAM_INLINE void quarter(uint32_t *x,unsigned a,unsigned b,unsigned c,unsigned d)
{
    uint32_t va=x[a], vb=x[b], vc=x[c], vd=x[d];
    va+=vb; vd=rol(vd^va,16); vc+=vd; vb=rol(vb^vc,12);
    va+=vb; vd=rol(vd^va,8);  vc+=vd; vb=rol(vb^vc,7);
    x[a]=va; x[b]=vb; x[c]=vc; x[d]=vd;
}
#undef STREAM_INLINE
int wire_chacha_block(uint8_t out[64],const uint8_t key[32],const uint8_t nonce[12],uint32_t counter)
{
    uint32_t initial[16],x[16]; unsigned i;
    if (out==NULL || key==NULL || nonce==NULL) { return -1; }
    initial[0]=0x61707865U; initial[1]=0x3320646eU;
    initial[2]=0x79622d32U; initial[3]=0x6b206574U;
    for (i=0;i<8U;++i) { initial[4U+i]=read_le(key+4U*i); }
    initial[12]=counter;
    for (i=0;i<3U;++i) { initial[13U+i]=read_le(nonce+4U*i); }
    memcpy(x,initial,sizeof(x));
    for (i=0;i<10U;++i) {
        quarter(x,0,4,8,12); quarter(x,1,5,9,13); quarter(x,2,6,10,14); quarter(x,3,7,11,15);
        quarter(x,0,5,10,15); quarter(x,1,6,11,12); quarter(x,2,7,8,13); quarter(x,3,4,9,14);
    }
    for (i=0;i<16U;++i) {
        uint32_t v=x[i]+initial[i]; unsigned j;
        for (j=0;j<4U;++j) { out[4U*i+j]=(uint8_t)(v>>(8U*j)); }
    }
    clear_secret((volatile uint8_t *)x,sizeof(x));
    clear_secret((volatile uint8_t *)initial,sizeof(initial));
    return 0;
}

static void hmac32(uint8_t out[32],const uint8_t key[32],const uint8_t *message,size_t length)
{
    Sha256 s; uint8_t hash[32]; unsigned i;
    init(&s);
    for (i=0;i<64U;++i) { put(&s,(uint8_t)((i<32U?key[i]:0U)^0x36U)); }
    for (i=0;i<length;++i) { put(&s,message[i]); }
    finish(&s,hash); init(&s);
    for (i=0;i<64U;++i) { put(&s,(uint8_t)((i<32U?key[i]:0U)^0x5cU)); }
    for (i=0;i<32U;++i) { put(&s,hash[i]); }
    finish(&s,out);
    clear_secret(hash,sizeof(hash)); clear_secret((volatile uint8_t *)&s,sizeof(s));
}
int wire_m127_key(uint8_t out[32],const uint8_t root[32],const uint8_t session[32],
                   const uint8_t controller[32],unsigned id)
{
    uint8_t profile[32];
    static const char domain[]="SC-P25519-v1/key";
    uint8_t salt[32],prk[32],info[sizeof(domain)+66U];
    Sha256 s; unsigned i;
    if (!out || !root || !session || !controller || id<1U || id>5U) { return -1; }
    init(&s); text_bytes(&s,SC_TRUNC_PROFILE); finish(&s,profile);
    init(&s); text_bytes(&s,"SC-P25519-v1/salt"); put(&s,0);
    for (i=0;i<32U;++i) { put(&s,session[i]); }
    finish(&s,salt); hmac32(prk,salt,root,32U);
    memcpy(info,domain,sizeof(domain)); memcpy(info+sizeof(domain),profile,32U);
    memcpy(info+sizeof(domain)+32U,controller,32U);
    info[sizeof(domain)+64U]=(uint8_t)id; info[sizeof(domain)+65U]=1U;
    hmac32(out,prk,info,sizeof(info));
    clear_secret(prk,sizeof(prk)); clear_secret(salt,sizeof(salt));
    clear_secret((volatile uint8_t *)&s,sizeof(s)); return 0;
}
int wire_seed_stream_init_id(WireSeedStream *s,const uint8_t key[32],uint64_t step,unsigned id)
{
    static const unsigned counts[]={0,SC_P1_WORDS,SC_UV_WORDS,SC_INPUT,0,SC_PREFIX_WORDS}; unsigned i;
    if (!s) { return -1; }
    memset(s,0,sizeof(*s)); s->failed=1U;
    if (!key || id<1U || id>5U || (id==5U && step!=0U)) { return -1; }
    memcpy(s->key,key,32); memcpy(s->nonce,"SC25",4);
    for (i=0;i<8U;++i) { s->nonce[4U+i]=(uint8_t)(step>>(8U*i)); }
    s->limit=counts[id]; s->max_blocks=id==4U?SC_TRUNC_MASK_BLOCKS:2U*counts[id];
    s->used=64U; s->counter=1U; s->id=id; s->failed=0U; return 0;
}
void wire_seed_stream_init(WireSeedStream *s,const uint8_t key[32],const uint8_t digest[32],uint64_t step)
{ (void)digest; (void)wire_seed_stream_init_id(s,key,step,1U); }

int wire_seed_read(WireSeedStream *s,uint8_t *out,unsigned count)
{
    unsigned i;
    if (!s || !out || s->failed) { return -1; }
    if (count>s->max_blocks*64U-s->bytes) { s->failed=1U; return -1; }
    i=0U;
    while (i<count) {
        unsigned amount;
        if (s->used==64U) {
            if (!s->counter || s->counter>s->max_blocks) { s->failed=1U; return -1; }
            if (wire_chacha_block(s->block,s->key,s->nonce,s->counter++)!=0) { s->failed=1U; return -1; }
            s->used=0U;
        }
        amount=64U-s->used;
        if (amount>count-i) { amount=count-i; }
        memcpy(out+i,s->block+s->used,amount);
        i+=amount; s->used+=amount; s->bytes+=amount;
    }
    return 0;
}
int wire_seed_field(WireSeedStream *s,FieldElement *out)
{
    uint8_t bytes[FIELD_BYTES]; FieldElement value; unsigned i;
    if (!s || !out || s->failed) { return -1; }
    if (s->fields>=s->limit || s->retry>=4U) { s->failed=1U; return -1; }
    if (wire_seed_read(s,bytes,sizeof(bytes))!=0) { return -1; }
    ++s->retry;
    for (i=0;i<FIELD_LIMBS;++i) { value.limb[i]=read_le(bytes+4U*i); }
    value.limb[FIELD_LIMBS-1U]&=0x7fffffffU;
    clear_secret(bytes,sizeof(bytes));
    if (!field_is_canonical(&value)) {
        if (s->retry==4U) { s->failed=1U; return -1; }
        return 0;
    }
    *out=value; ++s->fields; s->retry=0U; return 1;
}
int wire_seed_attempt(WireSeedStream *s,enum WireSeedLabel label,uint32_t index,unsigned retry,FieldElement *out)
{
    unsigned expected;
    if (!s || !out || s->failed) { return -1; }
    if ((label==WIRE_SEED_U && index>=SC_MATRIX_WORDS) || (label==WIRE_SEED_V && index>=SC_INNER) ||
        (label==WIRE_SEED_W && index>=SC_ROWS) || ((label==WIRE_SEED_R || label==WIRE_SEED_R_PRIME) && index>=SC_STATE) ||
        (unsigned)label>WIRE_SEED_R_PRIME) { s->failed=1U; return -1; }
    expected=label==WIRE_SEED_U?index:label==WIRE_SEED_V?SC_MATRIX_WORDS+index:label==WIRE_SEED_W?SC_UV_WORDS+index:
             SC_UV_WORDS+SC_ROWS+2U*index+(label==WIRE_SEED_R_PRIME?1U:0U);
    if ((s->id!=1U && s->id!=2U) || expected!=s->fields || retry!=s->retry) { s->failed=1U; return -1; }
    return wire_seed_field(s,out);
}
int wire_seeded_measurement_shares(FieldElement out[2],const uint8_t key[32],const uint8_t binding[32],uint64_t step)
{
    WireSeedStream stream; FieldElement values[2]; unsigned i; int status=0;
    if (!out || !binding || wire_seed_stream_init_id(&stream,key,step,3U)!=0) { return -1; }
    for (i=0;i<2U;++i) {
        do { status=wire_seed_field(&stream,&values[i]); } while (status==0);
        if (status<0) { break; }
    }
    if (i==2U) { memcpy(out,values,sizeof(values)); }
    clear_secret((volatile uint8_t *)&stream,sizeof(stream));
    clear_secret((volatile uint8_t *)values,sizeof(values));
    return i==2U?0:-1;
}
