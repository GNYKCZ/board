#include "wire_identity.h"
#include <stddef.h>

typedef WireSha256State Sha256;

static uint32_t rotate(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32U - n));
}

static void compress(Sha256 *sha)
{
    /* SHA-256 round constants, FIPS 180-4. */
    static const uint32_t k[64] = {
        0x428a2f98U,0x71374491U,0xb5c0fbcfU,0xe9b5dba5U,0x3956c25bU,0x59f111f1U,0x923f82a4U,0xab1c5ed5U,
        0xd807aa98U,0x12835b01U,0x243185beU,0x550c7dc3U,0x72be5d74U,0x80deb1feU,0x9bdc06a7U,0xc19bf174U,
        0xe49b69c1U,0xefbe4786U,0x0fc19dc6U,0x240ca1ccU,0x2de92c6fU,0x4a7484aaU,0x5cb0a9dcU,0x76f988daU,
        0x983e5152U,0xa831c66dU,0xb00327c8U,0xbf597fc7U,0xc6e00bf3U,0xd5a79147U,0x06ca6351U,0x14292967U,
        0x27b70a85U,0x2e1b2138U,0x4d2c6dfcU,0x53380d13U,0x650a7354U,0x766a0abbU,0x81c2c92eU,0x92722c85U,
        0xa2bfe8a1U,0xa81a664bU,0xc24b8b70U,0xc76c51a3U,0xd192e819U,0xd6990624U,0xf40e3585U,0x106aa070U,
        0x19a4c116U,0x1e376c08U,0x2748774cU,0x34b0bcb5U,0x391c0cb3U,0x4ed8aa4aU,0x5b9cca4fU,0x682e6ff3U,
        0x748f82eeU,0x78a5636fU,0x84c87814U,0x8cc70208U,0x90befffaU,0xa4506cebU,0xbef9a3f7U,0xc67178f2U
    };
    uint32_t w[64], a,b,c,d,e,f,g,h;
    unsigned i;
    for (i=0; i<16U; ++i) {
        const uint8_t *p = sha->block + 4U*i;
        w[i] = ((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | p[3];
    }
    for (; i<64U; ++i) {
        uint32_t x=w[i-15U], y=w[i-2U];
        w[i]=w[i-16U]+(rotate(x,7)^rotate(x,18)^(x>>3))+w[i-7U]+(rotate(y,17)^rotate(y,19)^(y>>10));
    }
    a=sha->state[0]; b=sha->state[1]; c=sha->state[2]; d=sha->state[3];
    e=sha->state[4]; f=sha->state[5]; g=sha->state[6]; h=sha->state[7];
    for (i=0; i<64U; ++i) {
        uint32_t t1=h+(rotate(e,6)^rotate(e,11)^rotate(e,25))+((e&f)^(~e&g))+k[i]+w[i];
        uint32_t t2=(rotate(a,2)^rotate(a,13)^rotate(a,22))+((a&b)^(a&c)^(b&c));
        h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    sha->state[0]+=a; sha->state[1]+=b; sha->state[2]+=c; sha->state[3]+=d;
    sha->state[4]+=e; sha->state[5]+=f; sha->state[6]+=g; sha->state[7]+=h;
}

static void init(Sha256 *sha)
{
    static const uint32_t iv[] = {0x6a09e667U,0xbb67ae85U,0x3c6ef372U,0xa54ff53aU,
                                  0x510e527fU,0x9b05688cU,0x1f83d9abU,0x5be0cd19U};
    unsigned i;
    for (i=0; i<8U; ++i) { sha->state[i]=iv[i]; }
    sha->used=0;
    sha->length=0;
}

static void put(Sha256 *sha, uint8_t byte)
{
    sha->block[sha->used++]=byte;
    ++sha->length;
    if (sha->used==64U) {
        compress(sha);
        sha->used=0;
    }
}

static void finish(Sha256 *sha, uint8_t out[32])
{
    uint64_t bits=sha->length*8U;
    unsigned i;
    put(sha,0x80U);
    while (sha->used!=56U) { put(sha,0); }
    for (i=64U; i!=0U; i-=8U) { put(sha,(uint8_t)(bits>>(i-8U))); }
    for (i=0; i<32U; ++i) { out[i]=(uint8_t)(sha->state[i/4U]>>(24U-8U*(i%4U))); }
}

static void text_bytes(Sha256 *sha, const char *str)
{
    while (*str!='\0') { put(sha,(uint8_t)*str++); }
}

static const char hex[]="0123456789abcdef";

/* 与 ensure_ascii=False、紧凑分隔符一致，保留 UTF-8。 */
static void json_string(Sha256 *sha, const char *str)
{
    put(sha,'"');
    while (*str!='\0') {
        uint8_t ch=(uint8_t)*str++;
        switch (ch) {
        case '"': case '\\': put(sha,'\\'); put(sha,ch); break;
        case 8: text_bytes(sha,"\\b"); break;
        case 9: text_bytes(sha,"\\t"); break;
        case 10: text_bytes(sha,"\\n"); break;
        case 12: text_bytes(sha,"\\f"); break;
        case 13: text_bytes(sha,"\\r"); break;
        default:
            if (ch<32U) {
                text_bytes(sha,"\\u00");
                put(sha,(uint8_t)hex[ch>>4]);
                put(sha,(uint8_t)hex[ch&15U]);
            } else { put(sha,ch); }
        }
    }
    put(sha,'"');
}

static void decimal(Sha256 *sha, uint64_t number)
{
    uint8_t digits[20];
    unsigned n=0;
    do {
        digits[n++]=(uint8_t)('0'+number%10U);
        number/=10U;
    } while (number!=0U);
    while (n!=0U) { put(sha,digits[--n]); }
}

int wire_round_id(char out[WIRE_ROUND_ID_BYTES], const char *session, uint64_t step)
{
    Sha256 sha;
    uint8_t digest[32];
    unsigned i;
    if (out==NULL || session==NULL) { return -1; }
    init(&sha);
    text_bytes(&sha,"minimal-round-v1");
    put(&sha,0);
    put(&sha,'[');
    json_string(&sha,session);
    put(&sha,',');
    decimal(&sha,step);
    put(&sha,']');
    finish(&sha,digest);
    for (i=0; i<6U; ++i) { out[i]="round-"[i]; }
    for (i=0; i<16U; ++i) {
        out[6U+2U*i]=hex[digest[i]>>4];
        out[7U+2U*i]=hex[digest[i]&15U];
    }
    out[38]='\0';
    return 0;
}

int wire_binding(uint8_t out[32], const uint8_t context_digest[32], uint64_t capacity)
{
    Sha256 sha;
    unsigned i;
    if (out==NULL || context_digest==NULL || capacity==0U) { return -1; }
    init(&sha);
    text_bytes(&sha,"minimal-wire-v1");
    put(&sha,0);
    for (i=0; i<32U; ++i) { put(&sha,context_digest[i]); }
    decimal(&sha,capacity);
    finish(&sha,out);
    return 0;
}

int wire_context_digest_role(uint8_t out[32], const char *run, const char *session,
                             const char *epoch, unsigned party)
{
    Sha256 sha;
    if (out==NULL || run==NULL || session==NULL || epoch==NULL || party>1U) { return -1; }
    init(&sha);
    text_bytes(&sha,"secure-control.seeded-material.v1");
    put(&sha,0);
    text_bytes(&sha,"[\"" SC_TRUNC_PROFILE "\",");
    json_string(&sha,run);
    put(&sha,',');
    json_string(&sha,session);
    put(&sha,',');
    json_string(&sha,epoch);
    put(&sha,',');
    put(&sha,(uint8_t)('0'+party));
    text_bytes(&sha,",\"57896044618658097711785492504343953926634992332820282019728792003956564819949\",[4,2,1],"
                    "[16,16,16,16,16,16,32,16,32,32],");
    decimal(&sha,SC_TRUNC_LAMBDA); text_bytes(&sha,",[");
    decimal(&sha,SC_TRUNC_KAPPA); put(&sha,',');
    decimal(&sha,SC_TRUNC_R_BITS); put(&sha,',');
    decimal(&sha,SC_TRUNC_ELL); put(&sha,',');
    decimal(&sha,SC_TRUNC_MASK_BYTES); text_bytes(&sha,"]]");
    finish(&sha,out);
    return 0;
}

int wire_context_digest(uint8_t out[32], const char *run, const char *session, const char *epoch)
{
    return wire_context_digest_role(out, run, session, epoch, 0U);
}

static const char measurement_profile[] = "p2-i2c-seeded-measurement-v1";

static int measurement_binding(uint8_t out[32], const uint8_t minimal_binding[32], const char *profile)
{
    Sha256 sha;
    unsigned i;
    if (out == NULL || minimal_binding == NULL) { return -1; }
    init(&sha);
    text_bytes(&sha, profile);
    put(&sha, 0);
    for (i = 0U; i < 32U; ++i) { put(&sha, minimal_binding[i]); }
    finish(&sha, out);
    return 0;
}

int wire_seeded_measurement_binding(uint8_t out[32], const uint8_t minimal_binding[32])
{
    return measurement_binding(out, minimal_binding, measurement_profile);
}

int wire_p2_compact_binding(uint8_t out[32], const uint8_t minimal_binding[32])
{
    return measurement_binding(out, minimal_binding, "p2-spi2-compact123-v1");
}

static void clear_secret(volatile uint8_t *data, size_t length)
{
    while (length-- != 0U) { *data++ = 0U; }
}

#include "m127_stream.inc"
