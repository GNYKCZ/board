#include "wire.h"
#include <string.h>
#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST && defined(ESP_PLATFORM)
#include "esp_attr.h"
#define WIRE_IRAM IRAM_ATTR
#define WIRE_DRAM DRAM_ATTR
#else
#define WIRE_IRAM
#define WIRE_DRAM
#endif

/* Application frame lengths follow the selected control profile. */
static WIRE_IRAM int value_count(uint8_t tag, WireRole sender, WireRole recipient)
{
    int sender_is_peer = sender == WIRE_P1 || sender == WIRE_P2;
    int recipient_is_peer = recipient == WIRE_P1 || recipient == WIRE_P2;
    if (tag == WIRE_INPUT && sender == WIRE_CLIENT && recipient_is_peer) {
        return recipient == WIRE_P2 ? SC_INPUT + SC_CORRECTION_WORDS : SC_INPUT;
    }
    if (tag == WIRE_OUTPUT && sender_is_peer && recipient == WIRE_CLIENT) { return 1; }
    if (!sender_is_peer || !recipient_is_peer || sender == recipient) { return -1; }
    switch (tag) {
    case WIRE_PREFIX: return SC_PREFIX_WORDS;
    case WIRE_SUFFIX: return 2;
    case WIRE_TRUNCATION: return sender == WIRE_P2 ? (int)SC_STATE : -1;
    case WIRE_READY: return 0;
    default: return -1;
    }
}

WIRE_IRAM int wire_decode(WireFrame *out, WireRole sender, WireRole recipient,
                const uint8_t *data, size_t length)
{
    WireFrame frame;
    size_t i;
    int count;
    if (out == NULL || data == NULL || length < WIRE_HEADER_BYTES) { return -1; }
    frame.tag = data[0];
    count = value_count(frame.tag, sender, recipient);
    if (count < 0) { return -1; }
    frame.body_length = length - WIRE_HEADER_BYTES;
    /* Python在解析提交回执时只检查上界，输出份额的检查留给后续。 */
    if (frame.tag == WIRE_OUTPUT ? frame.body_length > WIRE_REFERENCE_OUTPUT_LIMIT
                                : frame.body_length != (size_t)count * FIELD_BYTES) { return -1; }
    frame.body = data + WIRE_HEADER_BYTES;
    frame.step = 0U;
    for (i = 1U; i < WIRE_HEADER_BYTES; ++i) { frame.step = (frame.step << 8) | data[i]; }
#if LIVE52_COMPACT
    if (frame.step >= WIRE_STEP_COUNT) { return -1; }
    frame.step += WIRE_FIRST_STEP;
#endif
    *out = frame;
    return 0;
}

WIRE_IRAM int wire_encode(uint8_t *out, size_t capacity, size_t *length, WireRole sender,
                WireRole recipient, uint8_t tag, uint64_t step,
                const FieldElement *values, size_t count)
{
    int expected = value_count(tag, sender, recipient);
    size_t i, total;
    if (out == NULL || length == NULL || expected < 0 || count != (size_t)expected ||
        (count != 0U && values == NULL)) { return -1; }
#if LIVE52_COMPACT
    if (!wire_step_valid(step)) { return -1; }
    step -= WIRE_FIRST_STEP;
#endif
    total = WIRE_HEADER_BYTES + count * FIELD_BYTES;
    if (capacity < total) { return -1; }
    for (i = 0U; i < count; ++i) {
        if (!field_is_canonical(&values[i])) { return -1; }
    }
    out[0] = tag;
    for (i = WIRE_HEADER_BYTES - 1U; i != 0U; --i) {
        out[i] = (uint8_t)step;
        step >>= 8;
    }
    for (i = 0U; i < count; ++i) {
        p255_encode(out + WIRE_HEADER_BYTES + i * FIELD_BYTES, &values[i]);
    }
    *length = total;
    return 0;
}

WIRE_IRAM int wire_decode_values(const WireFrame *frame, WireRole sender, WireRole recipient,
                       FieldElement *values, size_t count)
{
    int expected;
    size_t i;
    FieldElement checked;
    if (frame == NULL) { return -1; }
    expected = value_count(frame->tag, sender, recipient);
    if (expected < 0 || count != (size_t)expected || frame->body_length != count * FIELD_BYTES ||
        (count != 0U && (values == NULL || frame->body == NULL))) { return -1; }
#if LIVE52_COMPACT
    if (count == 1U) {
        if (field_from_bytes_be(&checked, frame->body) != FIELD_OK) { return -1; }
        values[0] = checked;
        return 0;
    }
#endif
    /* 全部合法后才写调用方的份额数组。源缓存与目标数组不得重叠。 */
#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST
    if (count <= SC_PREFIX_WORDS) {
        FieldElement tmp[SC_PREFIX_WORDS];
        for (i = 0U; i < count; ++i) {
            if (field_from_bytes_be(&tmp[i], frame->body + i * FIELD_BYTES) != FIELD_OK) { return -1; }
        }
        memcpy(values, tmp, count * sizeof(FieldElement));
        return 0;
    }
#endif
    for (i = 0U; i < count; ++i) {
        if (field_from_bytes_be(&checked, frame->body + i * FIELD_BYTES) != FIELD_OK) { return -1; }
    }
    for (i = 0U; i < count; ++i) {
        (void)field_from_bytes_be(&values[i], frame->body + i * FIELD_BYTES);
    }
    return 0;
}

enum { P2_RESULT_TAG = 0x26, P2_RESULT_TOKEN = 16, P2_RESULT_STEP = 17,
       P2_RESULT_STATUS = 25, P2_RESULT_VALUE = 26, P2_RESULT_CRC = 26 + FIELD_BYTES };

WIRE_IRAM uint16_t wire_crc16_ccitt_false(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xffffU;
    size_t i;
    static const WIRE_DRAM uint16_t table[256]={
        0x0000U,0x1021U,0x2042U,0x3063U,0x4084U,0x50a5U,0x60c6U,0x70e7U,
        0x8108U,0x9129U,0xa14aU,0xb16bU,0xc18cU,0xd1adU,0xe1ceU,0xf1efU,
        0x1231U,0x0210U,0x3273U,0x2252U,0x52b5U,0x4294U,0x72f7U,0x62d6U,
        0x9339U,0x8318U,0xb37bU,0xa35aU,0xd3bdU,0xc39cU,0xf3ffU,0xe3deU,
        0x2462U,0x3443U,0x0420U,0x1401U,0x64e6U,0x74c7U,0x44a4U,0x5485U,
        0xa56aU,0xb54bU,0x8528U,0x9509U,0xe5eeU,0xf5cfU,0xc5acU,0xd58dU,
        0x3653U,0x2672U,0x1611U,0x0630U,0x76d7U,0x66f6U,0x5695U,0x46b4U,
        0xb75bU,0xa77aU,0x9719U,0x8738U,0xf7dfU,0xe7feU,0xd79dU,0xc7bcU,
        0x48c4U,0x58e5U,0x6886U,0x78a7U,0x0840U,0x1861U,0x2802U,0x3823U,
        0xc9ccU,0xd9edU,0xe98eU,0xf9afU,0x8948U,0x9969U,0xa90aU,0xb92bU,
        0x5af5U,0x4ad4U,0x7ab7U,0x6a96U,0x1a71U,0x0a50U,0x3a33U,0x2a12U,
        0xdbfdU,0xcbdcU,0xfbbfU,0xeb9eU,0x9b79U,0x8b58U,0xbb3bU,0xab1aU,
        0x6ca6U,0x7c87U,0x4ce4U,0x5cc5U,0x2c22U,0x3c03U,0x0c60U,0x1c41U,
        0xedaeU,0xfd8fU,0xcdecU,0xddcdU,0xad2aU,0xbd0bU,0x8d68U,0x9d49U,
        0x7e97U,0x6eb6U,0x5ed5U,0x4ef4U,0x3e13U,0x2e32U,0x1e51U,0x0e70U,
        0xff9fU,0xefbeU,0xdfddU,0xcffcU,0xbf1bU,0xaf3aU,0x9f59U,0x8f78U,
        0x9188U,0x81a9U,0xb1caU,0xa1ebU,0xd10cU,0xc12dU,0xf14eU,0xe16fU,
        0x1080U,0x00a1U,0x30c2U,0x20e3U,0x5004U,0x4025U,0x7046U,0x6067U,
        0x83b9U,0x9398U,0xa3fbU,0xb3daU,0xc33dU,0xd31cU,0xe37fU,0xf35eU,
        0x02b1U,0x1290U,0x22f3U,0x32d2U,0x4235U,0x5214U,0x6277U,0x7256U,
        0xb5eaU,0xa5cbU,0x95a8U,0x8589U,0xf56eU,0xe54fU,0xd52cU,0xc50dU,
        0x34e2U,0x24c3U,0x14a0U,0x0481U,0x7466U,0x6447U,0x5424U,0x4405U,
        0xa7dbU,0xb7faU,0x8799U,0x97b8U,0xe75fU,0xf77eU,0xc71dU,0xd73cU,
        0x26d3U,0x36f2U,0x0691U,0x16b0U,0x6657U,0x7676U,0x4615U,0x5634U,
        0xd94cU,0xc96dU,0xf90eU,0xe92fU,0x99c8U,0x89e9U,0xb98aU,0xa9abU,
        0x5844U,0x4865U,0x7806U,0x6827U,0x18c0U,0x08e1U,0x3882U,0x28a3U,
        0xcb7dU,0xdb5cU,0xeb3fU,0xfb1eU,0x8bf9U,0x9bd8U,0xabbbU,0xbb9aU,
        0x4a75U,0x5a54U,0x6a37U,0x7a16U,0x0af1U,0x1ad0U,0x2ab3U,0x3a92U,
        0xfd2eU,0xed0fU,0xdd6cU,0xcd4dU,0xbdaaU,0xad8bU,0x9de8U,0x8dc9U,
        0x7c26U,0x6c07U,0x5c64U,0x4c45U,0x3ca2U,0x2c83U,0x1ce0U,0x0cc1U,
        0xef1fU,0xff3eU,0xcf5dU,0xdf7cU,0xaf9bU,0xbfbaU,0x8fd9U,0x9ff8U,
        0x6e17U,0x7e36U,0x4e55U,0x5e74U,0x2e93U,0x3eb2U,0x0ed1U,0x1ef0U,
    };
    for (i=0U;i<length;++i) {
        crc=(uint16_t)((uint16_t)(crc<<8)^table[((crc>>8)^data[i])&255U]);
    }
    return crc;
}

int wire_p2_result_encode(uint8_t *out, size_t capacity, const uint8_t binding[32],
                          uint64_t step, const FieldElement *value)
{
    size_t i;
    uint16_t crc;
    if (out == NULL || binding == NULL || capacity < WIRE_P2_RESULT_BYTES || step == UINT64_MAX ||
        (value != NULL && !field_is_canonical(value))) { return -1; }
    out[0] = P2_RESULT_TAG;
    memcpy(out + 1U, binding, P2_RESULT_TOKEN);
    for (i = P2_RESULT_STATUS; i > P2_RESULT_STEP; --i) {
        out[i - 1U] = (uint8_t)step;
        step >>= 8;
    }
    out[P2_RESULT_STATUS] = (uint8_t)(value == NULL ? 0U : 1U);
    if (value == NULL) { memset(out + P2_RESULT_VALUE, 0, FIELD_BYTES); }
    else { (void)field_to_bytes_be(out + P2_RESULT_VALUE, value); }
    crc = wire_crc16_ccitt_false(out, P2_RESULT_CRC);
    out[P2_RESULT_CRC] = (uint8_t)(crc >> 8);
    out[P2_RESULT_CRC + 1U] = (uint8_t)crc;
    return 0;
}

int wire_p2_result_decode(FieldElement *out, const uint8_t *data, size_t length,
                          const uint8_t binding[32], uint64_t step)
{
    static const uint8_t zero[FIELD_BYTES] = {0U};
    uint64_t number = 0U;
    uint16_t crc;
    size_t i;
    if (out == NULL || data == NULL || binding == NULL || length != WIRE_P2_RESULT_BYTES ||
        step == UINT64_MAX || data[0] != P2_RESULT_TAG ||
        memcmp(data + 1U, binding, P2_RESULT_TOKEN) != 0) { return -1; }
    crc = (uint16_t)(((uint32_t)data[P2_RESULT_CRC] << 8) | data[P2_RESULT_CRC + 1U]);
    if (crc != wire_crc16_ccitt_false(data, P2_RESULT_CRC)) { return -1; }
    for (i = P2_RESULT_STEP; i < P2_RESULT_STATUS; ++i) { number = (number << 8) | data[i]; }
    if (number != step) { return -1; }
    if (data[P2_RESULT_STATUS] == 0U) {
        return memcmp(data + P2_RESULT_VALUE, zero, sizeof(zero)) == 0 ? 0 : -1;
    }
    if (data[P2_RESULT_STATUS] != 1U) { return -1; }
    return field_from_bytes_be(out, data + P2_RESULT_VALUE) == FIELD_OK ? 1 : -1;
}

enum { COMPACT_TOKEN_BYTES = 8, COMPACT_STEP = 9, COMPACT_HEADER = COMPACT_STEP + WIRE_STEP_BYTES };

WIRE_IRAM int wire_p2_compact_encode(uint8_t *out, size_t capacity, const uint8_t binding[32],
                           uint8_t tag, uint64_t number, const uint8_t *body, size_t length)
{
    size_t i;
    uint16_t crc;
    if (out == NULL || binding == NULL || length > WIRE_P2_COMPACT_MAX_BYTES - WIRE_P2_COMPACT_OVERHEAD ||
        capacity < length + WIRE_P2_COMPACT_OVERHEAD || (length != 0U && body == NULL)) { return -1; }
#if LIVE52_COMPACT
    /* Query IDs count requests independently of the control step. */
    if (tag == WIRE_P2_COMPACT_QUERY || tag == WIRE_P2_COMPACT_STATUS) {
        if (!number || number > UINT16_MAX) { return -1; }
    } else {
        if (!wire_step_valid(number)) { return -1; }
        number -= WIRE_FIRST_STEP;
    }
#endif
    out[0] = tag;
    memcpy(out + 1U, binding, COMPACT_TOKEN_BYTES);
    for (i = COMPACT_HEADER; i > COMPACT_STEP; --i) {
        out[i - 1U] = (uint8_t)number;
        number >>= 8;
    }
    if (length != 0U) { memcpy(out + COMPACT_HEADER, body, length); }
    crc = wire_crc16_ccitt_false(out, COMPACT_HEADER + length);
    out[COMPACT_HEADER + length] = (uint8_t)(crc >> 8);
    out[COMPACT_HEADER + length + 1U] = (uint8_t)crc;
    return 0;
}

WIRE_IRAM int wire_p2_compact_decode(WireFrame *out, const uint8_t *data, size_t length,
                           const uint8_t binding[32])
{
    WireFrame frame;
    uint16_t crc;
    size_t i;
    if (out == NULL || data == NULL || binding == NULL || length < WIRE_P2_COMPACT_OVERHEAD ||
        length > WIRE_P2_COMPACT_MAX_BYTES || memcmp(data + 1U, binding, COMPACT_TOKEN_BYTES) != 0) {
        return -1;
    }
    crc = (uint16_t)(((uint32_t)data[length - 2U] << 8) | data[length - 1U]);
    if (wire_crc16_ccitt_false(data, length - 2U) != crc) { return -1; }
    frame.tag = data[0];
    frame.step = 0U;
    for (i = COMPACT_STEP; i < COMPACT_HEADER; ++i) { frame.step = (frame.step << 8) | data[i]; }
#if LIVE52_COMPACT
    if (frame.tag == WIRE_P2_COMPACT_QUERY || frame.tag == WIRE_P2_COMPACT_STATUS) {
        if (!frame.step) { return -1; }
    } else {
        if (frame.step >= WIRE_STEP_COUNT) { return -1; }
        frame.step += WIRE_FIRST_STEP;
    }
#endif
    frame.body = data + COMPACT_HEADER;
    frame.body_length = length - WIRE_P2_COMPACT_OVERHEAD;
    *out = frame;
    return 0;
}

WIRE_IRAM int wire_p2_compact_result_encode(uint8_t *out, size_t capacity, const uint8_t binding[32],
                                  uint64_t step, const FieldElement *value)
{
    uint8_t body[FIELD_BYTES] = {0U};
    uint8_t tag = WIRE_P2_COMPACT_BUSY;
    if (step == UINT64_MAX) { return -1; }
    if (value != NULL) {
        if (field_to_bytes_be(body, value) != FIELD_OK) { return -1; }
        tag = WIRE_P2_COMPACT_COMMITTED;
    }
    return wire_p2_compact_encode(out, capacity, binding, tag, step, body, sizeof(body));
}

WIRE_IRAM int wire_p2_compact_result_decode(FieldElement *out, const uint8_t *data, size_t length,
                                  const uint8_t binding[32], uint64_t step)
{
    static const uint8_t zero[FIELD_BYTES] = {0U};
    WireFrame frame;
    if (out == NULL || step == UINT64_MAX || length != WIRE_P2_COMPACT_RESULT_BYTES ||
        wire_p2_compact_decode(&frame, data, length, binding) != 0 || frame.step != step) { return -1; }
    if (frame.tag == WIRE_P2_COMPACT_BUSY) {
        return memcmp(frame.body, zero, sizeof(zero)) == 0 ? 0 : -1;
    }
    if (frame.tag != WIRE_P2_COMPACT_COMMITTED) { return -1; }
    return field_from_bytes_be(out, frame.body) == FIELD_OK ? 1 : -1;
}
