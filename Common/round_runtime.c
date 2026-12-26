#include "round_runtime.h"
#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST && defined(ESP_PLATFORM)
#include "esp_attr.h"
#define RT_IRAM IRAM_ATTR
#else
#define RT_IRAM
#endif
#include <string.h>

enum {
    FAULT, IDLE, PREFIX_TX, PREFIX, INPUT, SUFFIX_TX, SUFFIX, TRUNCATION,
    TRUNCATION_TX, READY, OUTPUT, OUTPUT_TX
};
enum { READY_EXPORTED = 1, READY_SENT = 2, READY_RECEIVED = 4 };

void runtime_abort(RoundRuntime *rt)
{
    if (rt != NULL) {
        rt->phase = FAULT;
        material_abort(rt->pool);
        rt->correction = NULL;
        memset(&rt->compute, 0, sizeof(rt->compute));
        memset(rt->masks, 0, sizeof(rt->masks));
        memset(rt->pending, 0, sizeof(rt->pending));
        memset(&rt->output, 0, sizeof(rt->output));
    }
}

static int fail(RoundRuntime *rt)
{
    runtime_abort(rt);
    return -1;
}

static WireRole peer_role(const RoundRuntime *rt)
{
    return rt->role == WIRE_P1 ? WIRE_P2 : WIRE_P1;
}

static uint8_t party(const RoundRuntime *rt)
{
    return (uint8_t)(rt->role == WIRE_P1 ? 0U : 1U);
}

int runtime_init(RoundRuntime *rt, WireRole role, uint64_t step,
                 const FieldElement *matrix, const FieldElement *state,
                 MaterialPool *pool, const uint8_t binding[WIRE_DIGEST_BYTES])
{
    unsigned i;
    if (rt == NULL) { return -1; }
    memset(rt, 0, sizeof(*rt));
    if ((role != WIRE_P1 && role != WIRE_P2) || matrix == NULL || state == NULL ||
        (role == WIRE_P1 ? pool == NULL || binding == NULL : pool != NULL || binding != NULL)) {
        return -1;
    }
    for (i = 0; i < SC_ROWS * SC_INNER; ++i) {
        if (!field_is_canonical(&matrix[i])) { return -1; }
    }
    for (i = 0; i < SC_STATE; ++i) {
        if (!field_is_canonical(&state[i])) { return -1; }
    }
    memcpy(rt->matrix, matrix, sizeof(rt->matrix));
    memcpy(rt->state, state, sizeof(rt->pending));
#if LIVE52_RECEIPT
    rt->receipt_ready = 1U;
#endif
    rt->role = role;
    rt->pool = pool;
    if (pool != NULL) { material_init(pool, binding, step); }
    rt->step = step;
    rt->state_version = step;
    rt->phase = IDLE;
    return 0;
}

int runtime_ready_to_start(const RoundRuntime *rt)
{
    return rt != NULL && rt->phase == IDLE && rt->step == rt->state_version && rt->step != UINT64_MAX;
}

#if LIVE52_RECEIPT
int runtime_set_receipt(RoundRuntime *rt, uint64_t step, const FieldElement *share)
{
    if (!runtime_ready_to_start(rt) || rt->step != step || rt->receipt_ready ||
        share == NULL || !field_is_canonical(share)) { return -1; }
    rt->state[SC_STATE] = *share;
    rt->receipt_ready = 1U;
    return 0;
}
#endif

int runtime_start_cached(RoundRuntime *rt, uint64_t material_step, const FieldElement *u,
                  const FieldElement *v, uint8_t *tx, size_t cap, size_t *written, const FieldElement *cached)
{
    const FieldElement *prefix;
    if (!runtime_ready_to_start(rt) || material_step != rt->step) {
        return fail(rt);
    }
#if LIVE52_RECEIPT
    if (!rt->receipt_ready) { return fail(rt); }
    rt->receipt_ready = 0U;
#endif
    memset(&rt->compute, 0, sizeof(rt->compute));
    if (rt->pool != NULL) {
        rt->correction = material_claim(rt->pool, rt->step);
        if (rt->correction == NULL) { return fail(rt); }
    }
    if (sc_prefix_cached(&rt->compute.matrix, party(rt), rt->matrix, rt->state, u, v, &prefix,cached) != 0 ||
        wire_encode(tx, cap, written, rt->role, peer_role(rt), WIRE_PREFIX, rt->step,
                    prefix, SC_PREFIX_WORDS) != 0) { return fail(rt); }
    rt->ready_flags = 0;
    rt->phase = PREFIX_TX;
    return 0;
}

int runtime_start(RoundRuntime *rt,uint64_t step,const FieldElement *u,const FieldElement *v,
                  uint8_t *tx,size_t cap,size_t *written)
{ return runtime_start_cached(rt,step,u,v,tx,cap,written,NULL); }

static int input_values(RoundRuntime *rt, const FieldElement *values, const FieldElement *correction,
                        uint8_t *tx, size_t cap, size_t *written)
{
    FieldElement suffix[SC_INPUT];
    const RuntimeCorrection *local = rt->correction;
    const FieldElement *w = local == NULL ? correction : local->w;
    unsigned row, mask;
    for (row = 0; row < SC_STATE; ++row) {
        for (mask = 0; mask < 2U; ++mask) {
            const FieldElement *value = local == NULL
                ? &correction[SC_ROWS + 2U * row + mask] : &local->masks[row][mask];
            if (!field_is_canonical(value)) { return fail(rt); }
            rt->masks[row][mask] = *value;
        }
    }
    if (sc_bind(&rt->compute.matrix, w) != 0 ||
        sc_suffix(&rt->compute.matrix, values, suffix) != 0 ||
        wire_encode(tx, cap, written, rt->role, peer_role(rt), WIRE_SUFFIX, rt->step,
                    suffix, SC_INPUT) != 0) { return fail(rt); }
    if (rt->pool != NULL && material_release(rt->pool, rt->step) != 0) { return fail(rt); }
    rt->correction = NULL;
    rt->phase = SUFFIX_TX;
    return 0;
}

/* wire_decode already checked the route and tag. Only decode into private
 * scratch here. No element is consumed if a later word fails validation. */
static int unpack_scratch(const WireFrame *frame, FieldElement *scratch, size_t count)
{
    size_t i;
    if (frame->body_length != count * FIELD_BYTES) { return -1; }
    for (i = 0U; i < count; ++i) {
        if (field_from_bytes_be(&scratch[i], frame->body + i * FIELD_BYTES) != FIELD_OK) { return -1; }
    }
    return 0;
}

RT_IRAM int runtime_input(RoundRuntime *rt, const uint8_t *rx, size_t len,
                  uint8_t *tx, size_t cap, size_t *written)
{
    WireFrame frame;
    FieldElement scratch[SC_INPUT + RUNTIME_CORRECTION_WORDS];
    size_t count;
    if (rt == NULL || rt->phase != INPUT) { return fail(rt); }
    count = rt->role == WIRE_P1 ? SC_INPUT : SC_INPUT + RUNTIME_CORRECTION_WORDS;
    if (wire_decode(&frame, WIRE_CLIENT, rt->role, rx, len) != 0 ||
        frame.tag != WIRE_INPUT || frame.step != rt->step ||
        unpack_scratch(&frame, scratch, count) != 0) { return fail(rt); }
    return input_values(rt, scratch, scratch + SC_INPUT, tx, cap, written);
}

int runtime_input_p2(RoundRuntime *rt, uint64_t step, const FieldElement values[SC_INPUT],
                     const FieldElement correction[RUNTIME_CORRECTION_WORDS],
                     uint8_t *tx, size_t cap, size_t *written)
{
    if (rt == NULL || rt->phase != INPUT || rt->role != WIRE_P2 || rt->step != step ||
        values == NULL || correction == NULL) { return fail(rt); }
    return input_values(rt, values, correction, tx, cap, written);
}

static int stage_matrix(RoundRuntime *rt, FieldElement scratch[SC_PREFIX_WORDS])
{
    FieldElement raw[SC_ROWS];
    unsigned i;
    if (sc_finish(&rt->compute.matrix, scratch, raw) != 0) { return fail(rt); }
    for (i = 0; i < SC_STATE; ++i) {
        scratch[i] = rt->masks[i][0];
        scratch[SC_STATE + i] = rt->masks[i][1];
    }
    /* 先保存矩阵输出，再将同一块工作区移交给截断阶段。 */
    memset(&rt->compute, 0, sizeof(rt->compute));
    if (sc_trunc_prepare(&rt->compute.truncation, party(rt), raw, scratch,
                         scratch + SC_STATE) != 0) {
        return fail(rt);
    }
    memset(scratch, 0, 2U * SC_STATE * sizeof(FieldElement));
    memset(rt->masks, 0, sizeof(rt->masks));
    rt->output = raw[SC_STATE];
    rt->phase = TRUNCATION;
    return 0;
}

static void commit_if_ready(RoundRuntime *rt)
{
    if ((rt->ready_flags & (READY_SENT | READY_RECEIVED)) == (READY_SENT | READY_RECEIVED)) {
        memcpy(rt->state, rt->pending, sizeof(rt->pending));
        ++rt->state_version;
        /* 保持 step 为已提交轮次，直到该轮输出传输结束。 */
        rt->phase = OUTPUT;
    }
}

RT_IRAM int runtime_peer(RoundRuntime *rt, const uint8_t *rx, size_t len)
{
    WireFrame frame;
    FieldElement scratch[SC_PREFIX_WORDS];
    uint8_t expected_tag;
    size_t count;
    if (rt == NULL) { return -1; }
    switch (rt->phase) {
    case PREFIX: expected_tag = WIRE_PREFIX; count = SC_PREFIX_WORDS; break;
    case SUFFIX: expected_tag = WIRE_SUFFIX; count = SC_INPUT; break;
    case TRUNCATION:
        if (rt->role != WIRE_P1) { return fail(rt); }
        expected_tag = WIRE_TRUNCATION; count = SC_STATE; break;
    case READY:
        if ((rt->ready_flags & READY_RECEIVED) != 0U) { return fail(rt); }
        expected_tag = WIRE_READY; count = 0; break;
    default: return fail(rt);
    }
    if (wire_decode(&frame, peer_role(rt), rt->role, rx, len) != 0 ||
        frame.tag != expected_tag || frame.step != rt->step ||
        unpack_scratch(&frame, scratch, count) != 0) {
        return fail(rt);
    }
    switch (expected_tag) {
    case WIRE_PREFIX:
        if (sc_open_prefix(&rt->compute.matrix, scratch) != 0) { return fail(rt); }
        rt->phase = INPUT;
        return 0;
    case WIRE_SUFFIX: return stage_matrix(rt, scratch);
    case WIRE_TRUNCATION:
        if (sc_trunc_finish(&rt->compute.truncation, scratch, rt->pending) != 0) {
            return fail(rt);
        }
        rt->phase = READY;
        return 0;
    default:
        rt->ready_flags |= READY_RECEIVED;
        commit_if_ready(rt);
        return 0;
    }
}

RT_IRAM int runtime_emit(RoundRuntime *rt, uint8_t tag, uint8_t *tx, size_t cap, size_t *written)
{
    FieldElement scratch[SC_STATE];
    if (rt == NULL) { return -1; }
    if (tag == WIRE_TRUNCATION && rt->phase == TRUNCATION && rt->role == WIRE_P2) {
        if (sc_trunc_p2_message(&rt->compute.truncation, scratch) != 0 ||
            wire_encode(tx, cap, written, rt->role, peer_role(rt), tag, rt->step,
                        scratch, SC_STATE) != 0) { return fail(rt); }
        rt->phase = TRUNCATION_TX;
    } else if (tag == WIRE_READY && rt->phase == READY && (rt->ready_flags & READY_EXPORTED) == 0U) {
        if (wire_encode(tx, cap, written, rt->role, peer_role(rt), tag, rt->step,
                        NULL, 0) != 0) { return fail(rt); }
        rt->ready_flags |= READY_EXPORTED;
    } else if (tag == WIRE_OUTPUT && rt->phase == OUTPUT) {
        if (wire_encode(tx, cap, written, rt->role, WIRE_CLIENT, tag, rt->step,
                        &rt->output, 1) != 0) { return fail(rt); }
        rt->phase = OUTPUT_TX;
    } else {
        return fail(rt);
    }
    return 0;
}

RT_IRAM int runtime_sent(RoundRuntime *rt, uint8_t tag, uint64_t step)
{
    if (rt == NULL || step != rt->step) { return fail(rt); }
    if (tag == WIRE_PREFIX && rt->phase == PREFIX_TX) {
        rt->phase = PREFIX;
    } else if (tag == WIRE_SUFFIX && rt->phase == SUFFIX_TX) {
        rt->phase = SUFFIX;
    } else if (tag == WIRE_TRUNCATION && rt->phase == TRUNCATION_TX) {
        if (sc_trunc_finish(&rt->compute.truncation, NULL, rt->pending) != 0) { return fail(rt); }
        rt->phase = READY;
    } else if (tag == WIRE_READY && rt->phase == READY &&
               (rt->ready_flags & (READY_EXPORTED | READY_SENT)) == READY_EXPORTED) {
        rt->ready_flags |= READY_SENT;
        commit_if_ready(rt);
    } else if (tag == WIRE_OUTPUT && rt->phase == OUTPUT_TX) {
        if (rt->pool != NULL && material_advance(rt->pool, rt->step) != 0) { return fail(rt); }
        rt->step = rt->state_version;
        rt->phase = IDLE;
    } else {
        return fail(rt);
    }
    return 0;
}
