#ifndef SECURE_CONTROL_WIRE_H
#define SECURE_CONTROL_WIRE_H

#include <stddef.h>
#include "field.h"
#include "control_dimensions.h"

typedef enum { WIRE_CLIENT, WIRE_P1, WIRE_P2 } WireRole;
enum { WIRE_INPUT = 1, WIRE_PREFIX, WIRE_SUFFIX, WIRE_TRUNCATION, WIRE_READY, WIRE_OUTPUT };

#if LIVE52_COMPACT
#if !LIVE52_RECEIPT
#error Short headers require RT07 receipt
#endif
/* Fixed Live52 window. Only the wire representation changes. */
#define WIRE_FIRST_STEP UINT64_C(4294967296)
#define WIRE_STEP_COUNT 4096U
#define WIRE_STEP_BYTES 2U
static inline int wire_step_valid(uint64_t step)
{
    return step>=WIRE_FIRST_STEP && step-WIRE_FIRST_STEP<WIRE_STEP_COUNT;
}
#else
#define WIRE_STEP_BYTES 8U
#endif
#define WIRE_HEADER_BYTES (1U + WIRE_STEP_BYTES)
#define WIRE_MAX_TX_BYTES (WIRE_HEADER_BYTES + SC_PREFIX_WORDS * FIELD_BYTES)
#define WIRE_REFERENCE_OUTPUT_LIMIT (512UL * 1024UL)

typedef struct {
    uint8_t tag;
    uint64_t step;
    const uint8_t *body;
    size_t body_length;
} WireFrame;

/* 应用 body 不含 TCP 的四字节长度前缀。解码视图借用源缓存。 */
int wire_decode(WireFrame *out, WireRole sender, WireRole recipient,
                const uint8_t *data, size_t length);
/* 仅发送长度精确的合法份额。values 可在 READY 时为空，且不得与 out 重叠。 */
int wire_encode(uint8_t *out, size_t capacity, size_t *length, WireRole sender,
                WireRole recipient, uint8_t tag, uint64_t step,
                const FieldElement *values, size_t count);
/* 业务层校验份额。目标数组不得与帧重叠。tag 6 须在记录提交事实后才调用此函数。 */
int wire_decode_values(const WireFrame *frame, WireRole sender, WireRole recipient,
                       FieldElement *values, size_t count);

#define WIRE_P2_RESULT_BYTES (28U + FIELD_BYTES)
#define WIRE_P2_COMPACT_OVERHEAD (WIRE_HEADER_BYTES + 8U + 2U)
#define WIRE_P2_COMPACT_CHUNK_BYTES (SC_CORRECTION_WORDS * FIELD_BYTES / SC_REFILL_FRAGMENTS)
#define WIRE_P2_COMPACT_MAX_BYTES (WIRE_P2_COMPACT_OVERHEAD + WIRE_P2_COMPACT_CHUNK_BYTES)
#if THREE_BOARD_IP570_STATE3
#define WIRE_DRIVE_SHARE_HEADER_BYTES (WIRE_HEADER_BYTES + 8U)
#define WIRE_P2_DRIVE_SHARE_BYTES (WIRE_DRIVE_SHARE_HEADER_BYTES + SC_DRIVE_WORDS * FIELD_BYTES + 2U)
#endif
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
#define WIRE_P2_TRANSFER_MAX_BYTES 140U
#elif THREE_BOARD_IP570_STATE3
/* Compact fragments and startup frames must also fit. */
#if WIRE_P2_DRIVE_SHARE_BYTES > WIRE_P2_COMPACT_MAX_BYTES
#define WIRE_P2_TRANSFER_MAX_BYTES WIRE_P2_DRIVE_SHARE_BYTES
#else
#define WIRE_P2_TRANSFER_MAX_BYTES WIRE_P2_COMPACT_MAX_BYTES
#endif
#else
#define WIRE_P2_TRANSFER_MAX_BYTES WIRE_P2_COMPACT_MAX_BYTES
#endif
#define WIRE_P2_COMPACT_STATUS_BYTES (WIRE_P2_COMPACT_OVERHEAD + 12U)
#define WIRE_P2_COMPACT_RESULT_BYTES (WIRE_P2_COMPACT_OVERHEAD + FIELD_BYTES)
enum { WIRE_P2_COMPACT_FRAGMENT = 0x30, WIRE_P2_COMPACT_QUERY = 0x34,
       WIRE_P2_COMPACT_STATUS, WIRE_P2_COMPACT_PERMIT, WIRE_P2_COMPACT_BUSY,
       WIRE_P2_COMPACT_COMMITTED };
uint16_t wire_crc16_ccitt_false(const uint8_t *data, size_t length);
/* The compact envelope borrows body storage on decode. Encode buffers must be disjoint. */
int wire_p2_compact_encode(uint8_t *out, size_t capacity, const uint8_t binding[32],
                           uint8_t tag, uint64_t number, const uint8_t *body, size_t length);
int wire_p2_compact_decode(WireFrame *out, const uint8_t *data, size_t length,
                           const uint8_t binding[32]);
int wire_p2_compact_result_encode(uint8_t *out, size_t capacity, const uint8_t binding[32],
                                  uint64_t step, const FieldElement *value);
int wire_p2_compact_result_decode(FieldElement *out, const uint8_t *data, size_t length,
                                  const uint8_t binding[32], uint64_t step);
/* P2 I2C result envelope; NULL value encodes BUSY, all buffers must be disjoint. */
int wire_p2_result_encode(uint8_t *out, size_t capacity, const uint8_t binding[32],
                          uint64_t step, const FieldElement *value);
/* Returns 1 for committed, 0 for BUSY, -1 for invalid. Only committed writes out. */
int wire_p2_result_decode(FieldElement *out, const uint8_t *data, size_t length,
                          const uint8_t binding[32], uint64_t step);
uint32_t wire_self_test(void);

#endif
