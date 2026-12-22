#include "wire.h"
#include "wire_identity.h"
#include <string.h>

typedef struct {
    uint8_t header[9];
    const uint8_t *body;
    size_t count;
    WireRole sender;
    WireRole recipient;
    uint8_t tag;
    uint64_t step;
    const char *round_id;
} WireKat;

#include "wire_kat.inc"

uint32_t wire_self_test(void)
{
    /* Boot-time buffers fit the configured stack and need no permanent RAM. */
    uint8_t bytes[WIRE_MAX_TX_BYTES];
    FieldElement values[SC_PREFIX_WORDS];
    static const FieldElement expected_values[] = {
        {{0xffffffecU, 0xffffffffU, 0xffffffffU, 0xffffffffU,
          0xffffffffU, 0xffffffffU, 0xffffffffU, 0x7fffffffU}},
        {{0U, 0U, 0U, 0U}},
        {{0x0D0E0F10UL, 0x090A0B0CUL, 0x05060708UL, 0x01020304UL}},
        {{0U, 0U, 1U, 0U}}
    };
    uint32_t errors = 0U;
    size_t index;
    uint8_t context[WIRE_DIGEST_BYTES], binding[WIRE_DIGEST_BYTES];
    if (wire_context_digest(context, "kat-run", "kat-session", "kat-epoch") != 0 ||
        memcmp(context, kat_context_digest, sizeof(context)) != 0 ||
        wire_binding(binding, context, 2U) != 0 ||
        memcmp(binding, kat_binding, sizeof(binding)) != 0) {
        errors |= UINT32_C(1) << 14;
    }
    for (index = 0U; index < sizeof(WIRE_KATS) / sizeof(WIRE_KATS[0]); ++index) {
        const WireKat *kat = &WIRE_KATS[index];
#if LIVE52_COMPACT
        const uint8_t short_header[] = {kat->header[0], kat->header[7], kat->header[8]};
#define KAT_HEADER short_header
#define KAT_STEP (WIRE_FIRST_STEP + (kat->step & 0xffffU))
#else
#define KAT_HEADER kat->header
#define KAT_STEP kat->step
#endif
        size_t length, i;
        size_t count = kat->count;
        if (kat->tag == WIRE_PREFIX) { count = SC_PREFIX_WORDS; }
        if (kat->tag == WIRE_TRUNCATION) { count = SC_STATE; }
        if (kat->tag == WIRE_INPUT && kat->recipient == WIRE_P2) {
            count = SC_INPUT + SC_CORRECTION_WORDS;
        }
        size_t body_length = count * FIELD_BYTES;
        size_t frame_length = WIRE_HEADER_BYTES + body_length;
        WireFrame frame;
        char round_id[WIRE_ROUND_ID_BYTES];
        if (wire_round_id(round_id, "kat-session", kat->step) != 0 ||
            strcmp(round_id, kat->round_id) != 0) {
            errors |= UINT32_C(1) << 15;
        }
        (void)memcpy(bytes, KAT_HEADER, WIRE_HEADER_BYTES);
        (void)memcpy(bytes + WIRE_HEADER_BYTES, kat->body, body_length);
        if (wire_decode(&frame, kat->sender, kat->recipient, bytes, frame_length) != 0 ||
            frame.tag != kat->tag || frame.step != KAT_STEP || frame.body_length != body_length ||
            wire_decode_values(&frame, kat->sender, kat->recipient, values, count) != 0) {
            errors |= UINT32_C(1) << index;
            continue;
        }
        for (i = 0U; i < count; ++i) {
            FieldElement expected = expected_values[i % 4U];
            if (i % 4U == 3U) { expected.limb[0] = (uint32_t)index; }
            if (memcmp(&expected, &values[i], sizeof(expected)) != 0) {
                errors |= UINT32_C(1) << index;
            }
            values[i] = expected;
        }
        if (wire_encode(bytes, sizeof(bytes), &length, kat->sender, kat->recipient,
                        kat->tag, KAT_STEP, values, count) != 0 ||
            length != frame_length || memcmp(bytes, KAT_HEADER, WIRE_HEADER_BYTES) != 0 ||
            memcmp(bytes + WIRE_HEADER_BYTES, kat->body, body_length) != 0) {
            errors |= UINT32_C(1) << index;
        }
    }
#undef KAT_HEADER
#undef KAT_STEP
    {
        WireFrame frame;
        bytes[0] = WIRE_OUTPUT;
        if (wire_decode(&frame, WIRE_P2, WIRE_CLIENT, bytes, WIRE_HEADER_BYTES) != 0 ||
            wire_decode_values(&frame, WIRE_P2, WIRE_CLIENT, values, 1U) == 0 ||
            wire_decode(&frame, WIRE_CLIENT, WIRE_P2, bytes, WIRE_HEADER_BYTES) == 0 ||
            wire_decode(&frame, WIRE_P2, WIRE_CLIENT, bytes, WIRE_HEADER_BYTES - 1U) == 0) {
            errors |= UINT32_C(1) << 11;
        }
        (void)memset(bytes + WIRE_HEADER_BYTES, 0xFF, FIELD_BYTES);
        if (wire_decode(&frame, WIRE_P2, WIRE_CLIENT, bytes, WIRE_HEADER_BYTES + FIELD_BYTES) != 0 ||
            wire_decode_values(&frame, WIRE_P2, WIRE_CLIENT, values, 1U) == 0) {
            errors |= UINT32_C(1) << 12;
        }
        bytes[0] = WIRE_INPUT;
        if (wire_decode(&frame, WIRE_CLIENT, WIRE_P2, bytes, WIRE_HEADER_BYTES + 2U*FIELD_BYTES) == 0 ||
            wire_decode(&frame, WIRE_CLIENT, WIRE_P1, bytes, WIRE_HEADER_BYTES + 2U*FIELD_BYTES + 1U) == 0) {
            errors |= UINT32_C(1) << 13;
        }
    }
    return errors;
}
