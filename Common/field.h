#ifndef SECURE_CONTROL_FIELD_H
#define SECURE_CONTROL_FIELD_H

#include "../experiments/p25519/p25519.h"

/* 固定MCU候选素域。内部小端分段，线上大端；不表示明文定点尺度。 */
#define FIELD_LIMBS 8U
#define FIELD_BYTES 32U
#define FIELD_OK 0
#define FIELD_ERR_ARGUMENT (-1)
#define FIELD_ERR_CANONICAL (-2)
#define FIELD_ERR_RANGE (-3)

typedef P255 FieldElement;

extern const FieldElement FIELD_MODULUS;
typedef struct { P255Accumulator value; unsigned terms; } FieldAccumulator;
/* Internal workspace only: init with canonical base, <=10 products, then finish. */
void field_acc_init(FieldAccumulator *acc, const FieldElement *base);
int field_acc_product(FieldAccumulator *acc,const FieldElement *a,const FieldElement *b);
/* INTERNAL: canonical operands, valid accumulator with <10 terms; no boundary checks. */
void field_acc_product_canonical(FieldAccumulator *acc,const FieldElement *a,const FieldElement *b);
int field_acc_finish(FieldElement *out,const FieldAccumulator *acc);
int field_scale_q16(FieldElement *out,const FieldElement *in);
int field_unscale_q16(FieldElement *out,const FieldElement *in);

/* 空指针返回0；合法份额允许覆盖整个[0,q)，不按明文payload限幅。 */
int field_is_canonical(const FieldElement *value);

/* 以下运算允许out与输入为同一对象；失败时输出保持不变。 */
int field_add(FieldElement *out, const FieldElement *left, const FieldElement *right);
int field_sub(FieldElement *out, const FieldElement *left, const FieldElement *right);
int field_mul(FieldElement *out, const FieldElement *left, const FieldElement *right);
int field_neg(FieldElement *out, const FieldElement *value);

/* 输入必须恰好具有32个可访问字节；拒绝非canonical数据，不自动取模。 */
int field_from_bytes_be(FieldElement *out, const uint8_t bytes[FIELD_BYTES]);
int field_to_bytes_be(uint8_t bytes[FIELD_BYTES], const FieldElement *value);

/* 仅转换整数代表元，不包含实数编码、定点缩放或协议截断。 */
int field_from_i64(FieldElement *out, int64_t value);
int field_to_i64(int64_t *out, const FieldElement *value);

/* 恢复中心化代表元的中心化低bits位。bits仅支持1..31；不是安全截断协议。 */
int field_centered_low_bits(int32_t *out, const FieldElement *value, uint32_t bits);

/* 固定公开已知向量自检；0表示通过，位掩码表示失败项。无外设、无随机源。 */
uint32_t field_self_test(void);

#endif
