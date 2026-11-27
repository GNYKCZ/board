#ifndef SECURE_CONTROL_MATERIAL_POOL_H
#define SECURE_CONTROL_MATERIAL_POOL_H
#include "secure_compute.h"
#include "wire_identity.h"

#define MATERIAL_SLOTS 4U /* P2 status frame width and default capacity. */
#ifndef MATERIAL_POOL_SLOTS
#define MATERIAL_POOL_SLOTS MATERIAL_SLOTS
#endif
#if MATERIAL_POOL_SLOTS < 1U || MATERIAL_POOL_SLOTS > MATERIAL_SLOTS
#error Invalid local material pool capacity
#endif
typedef struct {
    FieldElement w[SC_ROWS];
    FieldElement masks[SC_STATE][2]; /* 每行 r, r' */
} RuntimeCorrection;

typedef struct {
    RuntimeCorrection data;
    uint64_t step;
    uint8_t phase;
} MaterialSlot;

typedef struct {
    MaterialSlot slots[MATERIAL_POOL_SLOTS];
    uint8_t binding[WIRE_DIGEST_BYTES];
    uint64_t next_step;
    uint8_t active;
} MaterialPool;

/* 单一主循环 owner。重置仅用于已验证的新会话。 */
void material_init(MaterialPool *pool, const uint8_t binding[WIRE_DIGEST_BYTES], uint64_t step);
void material_abort(MaterialPool *pool);
/* 接收完整且已校验链路的记录。校验会话、窗口、规范残基与重复填充。 */
int material_stage(MaterialPool *pool, const uint8_t binding[WIRE_DIGEST_BYTES],
                   uint64_t step, const RuntimeCorrection *data);
/* 仅领取当前步且只能领取一次。指针借用至 material_release/abort。 */
const RuntimeCorrection *material_claim(MaterialPool *pool, uint64_t step);
int material_release(MaterialPool *pool, uint64_t step);
int material_advance(MaterialPool *pool, uint64_t step);
/* 尚未占用且处于可执行步号范围内的槽。 */
unsigned material_credit(const MaterialPool *pool);
#endif
