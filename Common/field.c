#include "field.h"
#include <stddef.h>
#include <limits.h>
#include <string.h>
#include "../experiments/p25519/p25519.c"

#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST && defined(ESP_PLATFORM)
#define FC_IRAM IRAM_ATTR
#define FC_DRAM DRAM_ATTR
#else
#define FC_IRAM
#define FC_DRAM
#endif

const FC_DRAM FieldElement FIELD_MODULUS={{0xffffffedU,0xffffffffU,0xffffffffU,0xffffffffU,
                                  0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}};
static const FC_DRAM FieldElement HALF_MODULUS={{0xfffffff6U,0xffffffffU,0xffffffffU,0xffffffffU,
                                        0xffffffffU,0xffffffffU,0xffffffffU,0x3fffffffU}};

static FC_IRAM int compare(const FieldElement *a,const FieldElement *b)
{
    unsigned i;
    for (i=FIELD_LIMBS;i>0;--i) {
        if (a->limb[i-1]!=b->limb[i-1]) { return a->limb[i-1]<b->limb[i-1]?-1:1; }
    }
    return 0;
}

FC_IRAM int field_is_canonical(const FieldElement *value)
{
    /* Same most-significant-word comparison as compare(). The top word
     * alone decides all but the boundary case. */
    if (!value) { return 0; }
    if (value->limb[7] != FIELD_MODULUS.limb[7]) { return value->limb[7] < FIELD_MODULUS.limb[7]; }
    return p255_is_canonical(value);
}

static FC_IRAM int check_binary(FieldElement *out,const FieldElement *a,const FieldElement *b)
{
    if (!out || !a || !b) { return FIELD_ERR_ARGUMENT; }
    return field_is_canonical(a)&&field_is_canonical(b)?FIELD_OK:FIELD_ERR_CANONICAL;
}

FC_IRAM int field_add(FieldElement *out,const FieldElement *a,const FieldElement *b)
{
    int rc=check_binary(out,a,b);
    if (!rc) { p255_add(out,a,b); }
    return rc;
}

FC_IRAM int field_sub(FieldElement *out,const FieldElement *a,const FieldElement *b)
{
    int rc=check_binary(out,a,b);
    if (!rc) { p255_sub(out,a,b); }
    return rc;
}

int field_neg(FieldElement *out,const FieldElement *value)
{
    static const FieldElement zero={{0}};
    return field_sub(out,&zero,value);
}

FC_IRAM void field_acc_init(FieldAccumulator *acc,const FieldElement *base)
{
    memset(acc,0,sizeof(*acc));
    if (base) { memcpy(acc->value.limb,base->limb,sizeof(*base)); }
}

FC_IRAM void field_acc_product_canonical(FieldAccumulator *acc,const FieldElement *a,const FieldElement *b)
{
    p255_acc_add(&acc->value,a,b);
    ++acc->terms;
}

int field_acc_product(FieldAccumulator *acc,const FieldElement *a,const FieldElement *b)
{
    if (!acc || acc->terms>=10U || !field_is_canonical(a) || !field_is_canonical(b)) { return -1; }
    field_acc_product_canonical(acc,a,b);
    return 0;
}

FC_IRAM int field_acc_finish(FieldElement *out,const FieldAccumulator *acc)
{
    if (!out || !acc || acc->terms>10U) { return -1; }
    p255_acc_finish(out,&acc->value);
    return 0;
}

int field_mul(FieldElement *out,const FieldElement *a,const FieldElement *b)
{
    FieldAccumulator acc;
    int rc=check_binary(out,a,b);
    if (rc) { return rc; }
    field_acc_init(&acc,NULL);
    field_acc_product_canonical(&acc,a,b);
    return field_acc_finish(out,&acc);
}

FC_IRAM int field_from_bytes_be(FieldElement *out,const uint8_t bytes[FIELD_BYTES])
{
    if (!out || !bytes) { return FIELD_ERR_ARGUMENT; }
    return p255_decode(out,bytes)==0?FIELD_OK:FIELD_ERR_CANONICAL;
}

FC_IRAM int field_to_bytes_be(uint8_t bytes[FIELD_BYTES],const FieldElement *value)
{
    if (!bytes || !value) { return FIELD_ERR_ARGUMENT; }
    if (!field_is_canonical(value)) { return FIELD_ERR_CANONICAL; }
    p255_encode(bytes,value);
    return FIELD_OK;
}

FC_IRAM int field_scale_q16(FieldElement *out,const FieldElement *in)
{
    int rc=check_binary(out,in,in);
    if (!rc) { p255_scale(out,in); }
    return rc;
}

FC_IRAM int field_unscale_q16(FieldElement *out,const FieldElement *in)
{
    int rc=check_binary(out,in,in);
    if (!rc) { p255_unscale(out,in); }
    return rc;
}

FC_IRAM int field_from_i64(FieldElement *out, int64_t value)
{
    FieldElement result = {{0U, 0U, 0U, 0U}};
    uint64_t magnitude;
    if (out == NULL) { return FIELD_ERR_ARGUMENT; }
    /* 不直接对INT64_MIN取负，避免C有符号溢出。固定q大于所有uint64值。 */
    magnitude = value < 0 ? (uint64_t)(-(value + 1)) + 1U : (uint64_t)value;
    result.limb[0] = (uint32_t)magnitude;
    result.limb[1] = (uint32_t)(magnitude >> 32);
    if (value < 0) { static const FieldElement zero = {{0}}; (void)p255_sub(&result, &zero, &result); }
    *out = result;
    return FIELD_OK;
}

int field_to_i64(int64_t *out, const FieldElement *value)
{
    FieldElement magnitude;
    uint64_t number;
    int negative;
    if (out == NULL || value == NULL) { return FIELD_ERR_ARGUMENT; }
    if (!field_is_canonical(value)) { return FIELD_ERR_CANONICAL; }
    negative = compare(value, &HALF_MODULUS) > 0;
    if (negative) { static const FieldElement zero = {{0}}; (void)p255_sub(&magnitude, &zero, value); }
    else { magnitude = *value; }
    for (unsigned i=2; i<FIELD_LIMBS; ++i) { if (magnitude.limb[i]) { return FIELD_ERR_RANGE; } }
    number = ((uint64_t)magnitude.limb[1] << 32) | magnitude.limb[0];
    if (negative) {
        if (number > (UINT64_C(1) << 63)) { return FIELD_ERR_RANGE; }
        *out = number == (UINT64_C(1) << 63) ? INT64_MIN : -(int64_t)number;
    } else {
        if (number > (uint64_t)INT64_MAX) { return FIELD_ERR_RANGE; }
        *out = (int64_t)number;
    }
    return FIELD_OK;
}

FC_IRAM int field_centered_low_bits(int32_t *out, const FieldElement *value, uint32_t bits)
{
    uint32_t low, base;
    if (out == NULL || value == NULL) { return FIELD_ERR_ARGUMENT; }
    if (!field_is_canonical(value)) { return FIELD_ERR_CANONICAL; }
    if (bits == 0U || bits > 31U) { return FIELD_ERR_RANGE; }
    low = value->limb[0];
    /* 对负中心代表元，先按模2^32减q；再取低位，与精确负整数的低位一致。 */
    if (compare(value, &HALF_MODULUS) > 0) { low -= FIELD_MODULUS.limb[0]; }
    base = UINT32_C(1) << bits;
    low &= base - 1U;
    *out = low >= (base >> 1) ? (int32_t)((int64_t)low - base) : (int32_t)low;
    return FIELD_OK;
}

uint32_t field_self_test(void)
{
    FieldElement a,b,c;
    int64_t decoded;
    field_from_i64(&a,-1);
    field_mul(&b,&a,&a);
    if (field_to_i64(&decoded,&b)!=0 || decoded!=1) { return 1U; }
    field_scale_q16(&b,&a);
    field_unscale_q16(&c,&b);
    if (compare(&c,&a)!=0) { return 2U; }
    return 0;
}
