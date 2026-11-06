#include "field.h"
#include <stddef.h>
#include <limits.h>

/* M127 canonical residues, little-endian limbs. */
const FieldElement FIELD_MODULUS = {{0xffffffffU,0xffffffffU,0xffffffffU,0x7fffffffU}};
static const FieldElement HALF_MODULUS = {{0xffffffffU,0xffffffffU,0xffffffffU,0x3fffffffU}};

static int compare(const FieldElement *left, const FieldElement *right)
{
    uint32_t i;
    for (i = FIELD_LIMBS; i != 0U; --i) {
        if (left->limb[i - 1U] > right->limb[i - 1U]) { return 1; }
        if (left->limb[i - 1U] < right->limb[i - 1U]) { return -1; }
    }
    return 0;
}

static uint32_t subtract_raw(FieldElement *out, const FieldElement *left,
                             const FieldElement *right)
{
    uint32_t i;
    uint64_t borrow = 0U;
    for (i = 0U; i < FIELD_LIMBS; ++i) {
        uint64_t a = left->limb[i];
        uint64_t b = (uint64_t)right->limb[i] + borrow;
        out->limb[i] = (uint32_t)(a - b);
        borrow = a < b ? 1U : 0U;
    }
    return (uint32_t)borrow;
}

static uint32_t add_raw(FieldElement *out, const FieldElement *left,
                        const FieldElement *right)
{
    uint32_t i;
    uint64_t carry = 0U;
    for (i = 0U; i < FIELD_LIMBS; ++i) {
        uint64_t sum = (uint64_t)left->limb[i] + right->limb[i] + carry;
        out->limb[i] = (uint32_t)sum;
        carry = sum >> 32;
    }
    return (uint32_t)carry;
}

int field_is_canonical(const FieldElement *value)
{
    return value != NULL && compare(value, &FIELD_MODULUS) < 0;
}

static int check_binary(FieldElement *out, const FieldElement *left,
                         const FieldElement *right)
{
    if (out == NULL || left == NULL || right == NULL) { return FIELD_ERR_ARGUMENT; }
    if (!field_is_canonical(left) || !field_is_canonical(right)) {
        return FIELD_ERR_CANONICAL;
    }
    return FIELD_OK;
}

int field_add(FieldElement *out, const FieldElement *left, const FieldElement *right)
{
    FieldElement result;
    uint32_t carry;
    int status = check_binary(out, left, right);
    if (status != FIELD_OK) { return status; }
    carry = add_raw(&result, left, right);
    /* canonical输入的和<2q，仅减一次。carry保留第129位，不能丢弃。 */
    if (carry != 0U || compare(&result, &FIELD_MODULUS) >= 0) {
        (void)subtract_raw(&result, &result, &FIELD_MODULUS);
    }
    *out = result;
    return FIELD_OK;
}

int field_sub(FieldElement *out, const FieldElement *left, const FieldElement *right)
{
    FieldElement result;
    int status = check_binary(out, left, right);
    if (status != FIELD_OK) { return status; }
    if (subtract_raw(&result, left, right) != 0U) {
        (void)add_raw(&result, &result, &FIELD_MODULUS);
    }
    *out = result;
    return FIELD_OK;
}

/* Nine limbs retain all carries for <=10 canonical products plus one base. */
void field_acc_init(FieldAccumulator *acc, const FieldElement *base)
{
    unsigned i;
    for (i=0U;i<9U;++i) { acc->limb[i]=i<4U && base!=NULL ? base->limb[i] : 0U; }
    acc->terms=0U;
}
void field_acc_product_canonical(FieldAccumulator *acc,const FieldElement *a,const FieldElement *b)
{
    unsigned i,j,k;
    for (i=0U;i<4U;++i) {
        uint64_t carry=0U;
        for (j=0U;j<4U;++j) {
            uint64_t t=(uint64_t)a->limb[i]*b->limb[j]+acc->limb[i+j]+carry;
            acc->limb[i+j]=(uint32_t)t; carry=t>>32;
        }
        for (k=i+4U;k<9U;++k) {
            uint64_t t=(uint64_t)acc->limb[k]+carry;
            acc->limb[k]=(uint32_t)t; carry=t>>32;
        }
    }
    ++acc->terms;
}
int field_acc_product(FieldAccumulator *acc,const FieldElement *a,const FieldElement *b)
{
    if (acc==NULL || !field_is_canonical(a) || !field_is_canonical(b) || acc->terms>=10U) { return -1; }
    field_acc_product_canonical(acc,a,b); return 0;
}
int field_acc_finish(FieldElement *out, const FieldAccumulator *acc)
{
    uint32_t folded[5]; unsigned i;
    uint64_t carry=0U;
    FieldElement result;
    if (out==NULL || acc==NULL || acc->terms>10U) { return -1; }
    /* First fold: <=258 bits becomes <=132 bits (five limbs). */
    for (i=0U;i<5U;++i) {
        uint32_t hi=(acc->limb[i+3U]>>31)|(acc->limb[i+4U]<<1);
        uint32_t lo=i<3U?acc->limb[i]:(i==3U?acc->limb[3]&0x7fffffffU:0U);
        uint64_t sum=(uint64_t)lo+hi+carry;
        folded[i]=(uint32_t)sum; carry=sum>>32;
    }
    /* Second fold: upper <=5 bits, then at most one subtraction. */
    carry=(folded[3]>>31)|((uint64_t)folded[4]<<1);
    for (i=0U;i<4U;++i) {
        uint64_t sum=(uint64_t)(i==3U?folded[i]&0x7fffffffU:folded[i])+carry;
        result.limb[i]=(uint32_t)sum; carry=sum>>32;
    }
    if (compare(&result,&FIELD_MODULUS)>=0) { (void)subtract_raw(&result,&result,&FIELD_MODULUS); }
    *out=result; return 0;
}
int field_mul(FieldElement *out, const FieldElement *left, const FieldElement *right)
{
    FieldAccumulator acc;
    int status=check_binary(out,left,right);
    if (status!=FIELD_OK) { return status; }
    field_acc_init(&acc,NULL);
    (void)field_acc_product(&acc,left,right);
    return field_acc_finish(out,&acc);
}
int field_rotate127(FieldElement *out,const FieldElement *in,unsigned shift)
{
    FieldElement result={{0U}};
    unsigned i,w,b,right=127U-shift,rw,rb;
    if (out==NULL || in==NULL) { return FIELD_ERR_ARGUMENT; }
    if (!field_is_canonical(in)) { return FIELD_ERR_CANONICAL; }
    if (shift==0U || shift>=127U) { return FIELD_ERR_RANGE; }
    w=shift/32U; b=shift%32U; rw=right/32U; rb=right%32U;
    for (i=0U;i<4U;++i) {
        uint32_t lo=0U,hi=0U;
        if (i>=w) {
            lo=in->limb[i-w]<<b;
            if (b && i>w) { lo|=in->limb[i-w-1U]>>(32U-b); }
        }
        if (i+rw<4U) {
            hi=in->limb[i+rw]>>rb;
            if (rb && i+rw+1U<4U) { hi|=in->limb[i+rw+1U]<<(32U-rb); }
        }
        result.limb[i]=lo|hi;
    }
    result.limb[3]&=0x7fffffffU;
    *out=result; return FIELD_OK;
}

int field_neg(FieldElement *out, const FieldElement *value)
{
    static const FieldElement zero = {{0U, 0U, 0U, 0U}};
    return field_sub(out, &zero, value);
}

int field_from_bytes_be(FieldElement *out, const uint8_t bytes[FIELD_BYTES])
{
    FieldElement result;
    uint32_t i;
    if (out == NULL || bytes == NULL) { return FIELD_ERR_ARGUMENT; }
    for (i = 0U; i < FIELD_LIMBS; ++i) {
        uint32_t offset = (FIELD_LIMBS - 1U - i) * 4U;
        result.limb[i] = ((uint32_t)bytes[offset] << 24)
                      | ((uint32_t)bytes[offset + 1U] << 16)
                      | ((uint32_t)bytes[offset + 2U] << 8)
                      | bytes[offset + 3U];
    }
    if (!field_is_canonical(&result)) { return FIELD_ERR_CANONICAL; }
    *out = result;
    return FIELD_OK;
}

int field_to_bytes_be(uint8_t bytes[FIELD_BYTES], const FieldElement *value)
{
    uint8_t result[FIELD_BYTES];
    uint32_t i;
    if (bytes == NULL || value == NULL) { return FIELD_ERR_ARGUMENT; }
    if (!field_is_canonical(value)) { return FIELD_ERR_CANONICAL; }
    for (i = 0U; i < FIELD_LIMBS; ++i) {
        uint32_t word = value->limb[FIELD_LIMBS - 1U - i];
        result[i * 4U] = (uint8_t)(word >> 24);
        result[i * 4U + 1U] = (uint8_t)(word >> 16);
        result[i * 4U + 2U] = (uint8_t)(word >> 8);
        result[i * 4U + 3U] = (uint8_t)word;
    }
    for (i = 0U; i < FIELD_BYTES; ++i) { bytes[i] = result[i]; }
    return FIELD_OK;
}

int field_from_i64(FieldElement *out, int64_t value)
{
    FieldElement result = {{0U, 0U, 0U, 0U}};
    uint64_t magnitude;
    if (out == NULL) { return FIELD_ERR_ARGUMENT; }
    /* 不直接对INT64_MIN取负，避免C有符号溢出。固定q大于所有uint64值。 */
    magnitude = value < 0 ? (uint64_t)(-(value + 1)) + 1U : (uint64_t)value;
    result.limb[0] = (uint32_t)magnitude;
    result.limb[1] = (uint32_t)(magnitude >> 32);
    if (value < 0) { (void)subtract_raw(&result, &FIELD_MODULUS, &result); }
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
    if (negative) { (void)subtract_raw(&magnitude, &FIELD_MODULUS, value); }
    else { magnitude = *value; }
    if (magnitude.limb[2] != 0U || magnitude.limb[3] != 0U) { return FIELD_ERR_RANGE; }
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

int field_centered_low_bits(int32_t *out, const FieldElement *value, uint32_t bits)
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
    static const FieldElement one = {{1U, 0U, 0U, 0U}};
    static const FieldElement minus_one = {{0xfffffffeU, 0xffffffffU, 0xffffffffU, 0x7fffffffU}};
    static const FieldElement a = {{0xf8a432eaU, 0xffffffffU, 0xffffffffU, 0x7fffffffU}};
    static const FieldElement b = {{0xc521974eU, 0xffffffffU, 0xffffffffU, 0x7fffffffU}};
    static const FieldElement expected = {{0xFBFF5385UL, 0x01B13114UL, 0U, 0U}};
    FieldElement result, decoded;
    uint8_t bytes[FIELD_BYTES];
    int64_t integer;
    int32_t low;
    uint32_t errors = 0U;
    if (field_add(&result, &minus_one, &one) != FIELD_OK ||
        result.limb[0] != 0U || result.limb[1] != 0U || result.limb[2] != 0U || result.limb[3] != 0U) { errors |= 1U; }
    if (field_mul(&result, &minus_one, &minus_one) != FIELD_OK || compare(&result, &one) != 0) { errors |= 2U; }
    if (field_mul(&result, &a, &b) != FIELD_OK || compare(&result, &expected) != 0) { errors |= 4U; }
    if (field_to_bytes_be(bytes, &a) != FIELD_OK || field_from_bytes_be(&decoded, bytes) != FIELD_OK ||
        compare(&decoded, &a) != 0) { errors |= 8U; }
    if (field_from_i64(&result, INT64_MIN) != FIELD_OK || field_to_i64(&integer, &result) != FIELD_OK ||
        integer != INT64_MIN) { errors |= 16U; }
    if (field_centered_low_bits(&low, &minus_one, 16U) != FIELD_OK || low != -1) { errors |= 32U; }
    return errors;
}
