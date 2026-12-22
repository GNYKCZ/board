#include "p2_client.h"
#include "inventory_trace.h"
#include <string.h>

enum { EMPTY, FILLING, VALID, SPENT };
enum { READ_NONE, READ_STATUS, READ_BUSY, READ_RESULT };
enum { FRAGMENT = 0x21, QUERY, STATUS, PERMIT = 0x25 };
enum { HEADER_BYTES = 25, CRC_BYTES = 2, CHUNK_BYTES = 72, COMPACT_CHUNK_BYTES = WIRE_P2_COMPACT_CHUNK_BYTES,
       CORRECTION_BYTES = RUNTIME_CORRECTION_WORDS * FIELD_BYTES,
       CHUNKS = (CORRECTION_BYTES + CHUNK_BYTES - 1) / CHUNK_BYTES, COMPACT_CHUNKS = SC_REFILL_FRAGMENTS };

static P2ClientSlot *slot_for(P2Client *client, uint64_t step)
{
    return &client->slots[step % P2_MATERIAL_SLOTS];
}

static void put_u64(uint8_t *bytes, uint64_t value)
{
    unsigned i;
    for (i = 8U; i != 0U; --i) {
        bytes[i - 1U] = (uint8_t)value;
        value >>= 8;
    }
}

static uint64_t get_u64(const uint8_t *bytes)
{
    uint64_t value = 0U;
    unsigned i;
    for (i = 0U; i < 8U; ++i) { value = (value << 8) | bytes[i]; }
    return value;
}

void p2_client_abort(P2Client *client)
{
    if (client == NULL) { return; }
#if LIVE52_INVENTORY_TRACE
    {
        unsigned i;
        for (i = 0U; i < P2_MATERIAL_SLOTS && i < UINT64_MAX - client->base; ++i) {
            uint64_t step = client->base + i;
            if (slot_for(client, step)->phase != EMPTY) { InventoryTrace_Event('X', step); }
        }
    }
#endif
    client->active = 0U;
    client->cached = 0U;
    client->status_pending = 0U;
    client->result_pending = 0U;
    memset(client->key, 0, sizeof(client->key));
    memset(client->input, 0, sizeof(client->input));
    memset(client->cached_measurement, 0, sizeof(client->cached_measurement));
    memset(client->slots, 0, sizeof(client->slots));
    runtime_abort(client->runtime);
}

static int fail(P2Client *client)
{
    p2_client_abort(client);
    return -1;
}

int p2_client_init(P2Client *client, RoundRuntime *runtime, const uint8_t binding[32],
                   const uint8_t key[32])
{
    if (client == NULL || !runtime_ready_to_start(runtime) || runtime->role != WIRE_P2 ||
        binding == NULL || key == NULL) { return -1; }
    memset(client, 0, sizeof(*client));
    client->runtime = runtime;
    client->base = runtime->step;
    memcpy(client->binding, binding, sizeof(client->binding));
    memcpy(client->key, key, sizeof(client->key));
    client->active = 1U;
    InventoryTrace_Begin(client->base);
    return 0;
}

int p2_client_init_compact(P2Client *client, RoundRuntime *runtime, const uint8_t binding[32],
                           const uint8_t key[32])
{
    if (p2_client_init(client, runtime, binding, key) != 0) { return -1; }
    client->compact = 1U;
    return 0;
}

int p2_client_prepare_measurement(P2Client *client, uint64_t step)
{
    uint64_t next;
    if (client == NULL || !client->active || step == UINT64_MAX) { return -1; }
    next = client->base;
    if (slot_for(client, next)->phase == SPENT) { ++next; }
    if (step != next) { return -1; }
    if (client->cached && client->cached_step == step) { return 0; }
    if (wire_seeded_measurement_shares(client->cached_measurement, client->key, client->binding, step) != 0) {
        return fail(client);
    }
    client->cached_step = step;
    client->cached = 1U;
    return 0;
}

static int stage_status(P2Client *client, uint64_t query)
{
    uint8_t *bytes = client->status;
    uint8_t packed[8U + MATERIAL_SLOTS];
    uint16_t crc;
    unsigned i;
    put_u64(packed, client->base);
    bytes[33] = bytes[34] = 0U;
    for (i = 0U; i < MATERIAL_SLOTS; ++i) {
        unsigned phase = SPENT;
        uint8_t bitmap = 0U;
        if (i < UINT64_MAX - client->base) {
            /* Keep the four status entries on the wire. Unallocated entries
             * are empty, and only physical slots contribute to free credit. */
            phase = EMPTY;
            if (i < P2_MATERIAL_SLOTS) {
                P2ClientSlot *slot = slot_for(client, client->base + i);
                phase = slot->phase;
                bitmap = slot->bitmap;
            }
        }
        if (phase == EMPTY && i < P2_MATERIAL_SLOTS) { ++bytes[33]; }
        bytes[34] |= (uint8_t)(phase << (2U * i));
        bytes[35U + i] = bitmap;
        packed[8U + i] = (uint8_t)((phase << 6) | bitmap);
    }
    if (client->compact) {
        if (wire_p2_compact_encode(bytes, sizeof(client->status), client->binding,
                                   WIRE_P2_COMPACT_STATUS, query, packed, sizeof(packed)) != 0) { return -1; }
    } else {
        bytes[0] = STATUS;
        memcpy(bytes + 1U, client->binding, 16U);
        put_u64(bytes + 17U, query);
        put_u64(bytes + HEADER_BYTES, client->base);
        crc = wire_crc16_ccitt_false(bytes, P2_CLIENT_STATUS_BYTES - CRC_BYTES);
        bytes[39] = (uint8_t)(crc >> 8);
        bytes[40] = (uint8_t)crc;
    }
    client->last_query = query;
    client->query_seen = 1U;
    client->status_pending = 1U;
    return 0;
}

static int stage_fragment(P2ClientSlot *slot, unsigned index, const uint8_t *body, size_t length,
                          size_t chunk, unsigned chunks)
{
    size_t offset, expected, i;
    uint8_t bit;
    uint8_t *raw = (uint8_t *)slot->correction;
    if (index >= chunks || slot->phase >= VALID) { return -1; }
    offset = (size_t)index * chunk;
    expected = CORRECTION_BYTES - offset;
    if (expected > chunk) { expected = chunk; }
    bit = (uint8_t)(1U << index);
    if (length != expected || (slot->bitmap & bit) != 0U) { return -1; }
    memcpy(raw + offset, body, expected);
    slot->bitmap |= bit;
    slot->phase = FILLING;
    if (slot->bitmap == (1U << chunks) - 1U) {
        for (i = 0U; i < RUNTIME_CORRECTION_WORDS; ++i) {
            FieldElement residue;
            if (field_from_bytes_be(&residue, raw + i * FIELD_BYTES) != FIELD_OK) { return -1; }
            slot->correction[i] = residue;
        }
        slot->phase = VALID;
    }
    return 0;
}

static int encode_result(const P2Client *client, uint8_t *out, const FieldElement *value)
{
    if (client->compact) {
        return wire_p2_compact_result_encode(out, WIRE_P2_COMPACT_RESULT_BYTES, client->binding, client->base, value);
    }
    return wire_p2_result_encode(out, WIRE_P2_RESULT_BYTES, client->binding, client->base, value);
}

int p2_client_receive(P2Client *client, const uint8_t *bytes, size_t length)
{
    WireFrame frame;
    uint64_t number;
    uint16_t crc;
    P2ClientSlot *slot;
    if (client == NULL || !client->active) { return -1; }
#if IP570_SCHEDULE_REPLAY
    client->material_accepted_step=UINT64_MAX;
#endif
    if (client->reading || client->status_pending || bytes == NULL) { return fail(client); }
    if (client->compact) {
        if (wire_p2_compact_decode(&frame, bytes, length, client->binding) != 0) { return fail(client); }
    } else {
        if (length < HEADER_BYTES + CRC_BYTES || length > P2_CLIENT_MAX_WRITE_BYTES ||
            memcmp(bytes + 1U, client->binding, 16U) != 0) { return fail(client); }
        crc = (uint16_t)(((uint32_t)bytes[length - 2U] << 8) | bytes[length - 1U]);
        if (wire_crc16_ccitt_false(bytes, length - CRC_BYTES) != crc) { return fail(client); }
        frame.tag = bytes[0];
        frame.step = get_u64(bytes + 17U);
        frame.body = bytes + HEADER_BYTES;
        frame.body_length = length - HEADER_BYTES - CRC_BYTES;
    }
    number = frame.step;
    if (frame.tag == (client->compact ? WIRE_P2_COMPACT_QUERY : QUERY)) {
        if (frame.body_length != 0U || client->result_pending ||
            (client->query_seen && number <= client->last_query)) { return fail(client); }
        return stage_status(client, number) == 0 ? 0 : fail(client);
    }
    if (number == UINT64_MAX || number < client->base || number - client->base >= P2_MATERIAL_SLOTS) {
        return fail(client);
    }
    slot = slot_for(client, number);
    if (client->compact && frame.tag >= WIRE_P2_COMPACT_FRAGMENT &&
        frame.tag < WIRE_P2_COMPACT_FRAGMENT + COMPACT_CHUNKS) {
        if (stage_fragment(slot, (unsigned)frame.tag - WIRE_P2_COMPACT_FRAGMENT, frame.body, frame.body_length,
                           COMPACT_CHUNK_BYTES, COMPACT_CHUNKS) != 0) { return fail(client); }
        InventoryTrace_Event(slot->phase == VALID ? 'A' : 'F', number);
#if IP570_SCHEDULE_REPLAY
        if (slot->phase==VALID) { client->material_accepted_step=number; }
#endif
        return 0;
    }
    if (!client->compact && frame.tag == FRAGMENT) {
        if (frame.body_length == 0U) { return fail(client); }
        return stage_fragment(slot, frame.body[0], frame.body + 1U, frame.body_length - 1U,
                              CHUNK_BYTES, CHUNKS) == 0 ? 0 : fail(client);
    }
    if (frame.tag != (client->compact ? WIRE_P2_COMPACT_PERMIT : PERMIT) ||
        frame.body_length != 0U || number != client->base || slot->phase != VALID ||
        !client->cached || client->cached_step != number ||
        encode_result(client, client->busy, NULL) != 0) {
        return fail(client);
    }
    memcpy(client->input, client->cached_measurement, sizeof(client->input));
    memset(client->cached_measurement, 0, sizeof(client->cached_measurement));
    client->cached = 0U;
    slot->phase = SPENT;
    slot->bitmap = 0U;
    InventoryTrace_Event('C', number);
    return 1;
}

int p2_client_apply_input(P2Client *client, uint8_t *tx, size_t capacity, size_t *written)
{
    P2ClientSlot *slot;
    if (client == NULL || !client->active) { return -1; }
    slot = slot_for(client, client->base);
    if (slot->phase != SPENT || client->applied ||
        runtime_input_p2(client->runtime, client->base, client->input, slot->correction,
                         tx, capacity, written) != 0) { return fail(client); }
    memset(slot->correction, 0, sizeof(slot->correction));
    memset(client->input, 0, sizeof(client->input));
    client->applied = 1U;
    InventoryTrace_Event('E', client->base);
    return 0;
}

int p2_client_publish(P2Client *client)
{
    uint8_t application[WIRE_HEADER_BYTES + FIELD_BYTES];
    size_t length;
#if !LIVE52_COMPACT
    FieldElement output;
#endif
    if (client == NULL || !client->active) { return -1; }
    if (!client->applied || client->status_pending || client->result_pending ||
        runtime_emit(client->runtime, WIRE_OUTPUT, application, sizeof(application), &length) != 0 ||
        length != sizeof(application) ||
#if LIVE52_COMPACT
        /* runtime_emit already encoded and checked the canonical output. */
        !client->compact || client->runtime->step != client->base ||
        wire_p2_compact_encode(client->result, sizeof(client->result), client->binding,
                               WIRE_P2_COMPACT_COMMITTED, client->base,
                               application + WIRE_HEADER_BYTES, FIELD_BYTES) != 0) {
#else
        field_from_bytes_be(&output, application + WIRE_HEADER_BYTES) != FIELD_OK ||
        encode_result(client, client->result, &output) != 0) {
#endif
        return fail(client);
    }
    client->result_pending = 1U;
    return 0;
}

const uint8_t *p2_client_read_begin(P2Client *client, size_t *length)
{
    if (client == NULL || !client->active || length == NULL || client->reading) { return NULL; }
    if (client->status_pending) {
        client->reading = READ_STATUS;
        *length = client->compact ? WIRE_P2_COMPACT_STATUS_BYTES : P2_CLIENT_STATUS_BYTES;
        return client->status;
    }
    if (slot_for(client, client->base)->phase != SPENT) { return NULL; }
    *length = client->compact ? WIRE_P2_COMPACT_RESULT_BYTES : WIRE_P2_RESULT_BYTES;
    client->reading = client->result_pending ? READ_RESULT : READ_BUSY;
    return client->result_pending ? client->result : client->busy;
}

int p2_client_read_end(P2Client *client, size_t transferred, int normal_end)
{
    uint8_t reading;
    size_t expected;
    if (client == NULL || !client->active) { return -1; }
    reading = client->reading;
    client->reading = READ_NONE;
    if (reading == READ_STATUS) {
        expected = client->compact ? WIRE_P2_COMPACT_STATUS_BYTES : P2_CLIENT_STATUS_BYTES;
    } else {
        expected = client->compact ? WIRE_P2_COMPACT_RESULT_BYTES : WIRE_P2_RESULT_BYTES;
    }
    if (!normal_end || reading == READ_NONE || transferred != expected) {
        return fail(client);
    }
    if (reading == READ_STATUS) { client->status_pending = 0U; }
    if (reading != READ_RESULT) { return 0; }
    if (runtime_sent(client->runtime, WIRE_OUTPUT, client->base) != 0) { return fail(client); }
    slot_for(client, client->base)->phase = EMPTY;
    InventoryTrace_Event('R', client->base);
    ++client->base;
    client->applied = 0U;
    client->result_pending = 0U;
    return 1;
}
