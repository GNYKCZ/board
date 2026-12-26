#ifndef SECURE_CONTROL_ROUND_RUNTIME_H
#define SECURE_CONTROL_ROUND_RUNTIME_H
#include "material_pool.h"
#include "wire.h"

typedef struct {
    FieldElement matrix[SC_ROWS * SC_INNER];
    FieldElement state[SC_PREFIX_INPUTS];
#if LIVE52_RECEIPT
    uint8_t receipt_ready;
#endif
    uint64_t step;
    uint64_t state_version;
    WireRole role;
    uint8_t phase;
    uint8_t ready_flags;
    MaterialPool *pool;
    const RuntimeCorrection *correction;
    union {
        SecureMatrixRound matrix;
        SecureTruncationRound truncation;
    } compute;
    FieldElement masks[SC_STATE][2];
    FieldElement pending[SC_STATE];
    FieldElement output;
} RoundRuntime;

/* 单一主循环 owner。传入的 RX 帧必须已经由调用方绑定到当前会话。
 * TX/RX 缓冲、材料及运行对象不得重叠；U/V 借用至接收对方前缀。
 * P1 独占所传材料池，禁止将运行对象或材料池复制到另一个执行者。
 * 返回 -1 时封闭会话。重建对象仅用于新会话和新鲜材料。 */
int runtime_init(RoundRuntime *rt, WireRole role, uint64_t step,
                 const FieldElement *matrix, const FieldElement *state,
                 MaterialPool *pool, const uint8_t binding[WIRE_DIGEST_BYTES]);
int runtime_ready_to_start(const RoundRuntime *rt);
#if LIVE52_RECEIPT
/* Zero pre-start voltage, then one receipt per subsequent prefix. */
int runtime_set_receipt(RoundRuntime *rt, uint64_t step, const FieldElement *share);
#endif
int runtime_start(RoundRuntime *rt, uint64_t material_step, const FieldElement *u,
                  const FieldElement *v, uint8_t *tx, size_t cap, size_t *written);
/* Owner-only precomputed local M-U, same material_step; NULL uses normal path. */
int runtime_start_cached(RoundRuntime *rt,uint64_t material_step,const FieldElement *u,
                         const FieldElement *v,uint8_t *tx,size_t cap,size_t *written,
                         const FieldElement *cached);
/* tag 1: P1 使用已领取的池材料；P2 保持原 profile 的内联校正。
 * P1 必须在 init 提供池和已验证的 binding；P2 两参数均为 NULL。 */
int runtime_input(RoundRuntime *rt, const uint8_t *rx, size_t len,
                  uint8_t *tx, size_t cap, size_t *written);
/* P2 seeded adapter: already reassembled correction in W, (r,r') order. */
#define RUNTIME_CORRECTION_WORDS SC_CORRECTION_WORDS
int runtime_input_p2(RoundRuntime *rt, uint64_t step, const FieldElement values[SC_INPUT],
                     const FieldElement correction[RUNTIME_CORRECTION_WORDS],
                     uint8_t *tx, size_t cap, size_t *written);
/* 接收对方 tag 2/3/4/5，按阶段及步号验证。 */
int runtime_peer(RoundRuntime *rt, const uint8_t *rx, size_t len);
/* 按状态导出一次 tag 4（P2）、tag 5 或 tag 6。 */
int runtime_emit(RoundRuntime *rt, uint8_t tag, uint8_t *tx, size_t cap, size_t *written);
/* tag 2/3/4/5/6 的实际传输完成，由链路 owner 报告，不能用 DMA 启动代替。
 * SPI 同事务的 TX 完成与 RX 都就绪时，先处理 TX 完成再交付对方帧。 */
int runtime_sent(RoundRuntime *rt, uint8_t tag, uint64_t step);
void runtime_abort(RoundRuntime *rt);
#endif
