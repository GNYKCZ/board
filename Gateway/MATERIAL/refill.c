#include "refill.h"
#include "../../Common/inventory_trace.h"
#include <string.h>

static RefillSlot *slot_for(MaterialRefill *cache, uint64_t step)
{
    return &cache->slots[(unsigned)(step % GW_REFILL_CACHE_SLOTS)];
}

void refill_init(MaterialRefill *cache, uint64_t first, uint64_t end)
{
    memset(cache, 0, sizeof(*cache));
    cache->base = cache->next_generate = cache->next_send = first;
    cache->end = end;
    InventoryTrace_Begin(first);
}

unsigned refill_space(const MaterialRefill *cache)
{
    unsigned i, count = 0U;
    for (i = 0U; i < GW_REFILL_CACHE_SLOTS; ++i) { count += cache->slots[i].state == 0U; }
    return count;
}

int refill_store(MaterialRefill *cache, uint64_t step, const RuntimeCorrection *material)
{
    unsigned i;
    RefillSlot *slot = slot_for(cache, step);
    if (material == NULL || step != cache->next_generate || step >= cache->end || slot->state) { return -1; }
    for (i = 0U; i < SC_CORRECTION_WORDS; ++i) {
        const FieldElement *value = i < SC_ROWS ? &material->w[i] :
                                    &material->masks[(i - SC_ROWS) / 2U][(i - SC_ROWS) & 1U];
        if (field_to_bytes_be(slot->bytes + i * FIELD_BYTES, value) != FIELD_OK) {
            memset(slot, 0, sizeof(*slot));
            return -1;
        }
    }
    slot->step = step;
    slot->state = 1U;
    ++cache->next_generate;
    InventoryTrace_Event('A', step);
    return 0;
}

int refill_encode_fragment(const MaterialRefill *cache, const uint8_t binding[32], uint8_t out[WIRE_P2_COMPACT_MAX_BYTES])
{
    const RefillSlot *slot = &cache->slots[(unsigned)(cache->next_send % GW_REFILL_CACHE_SLOTS)];
    if (cache->awaiting_credit || cache->next_send >= cache->end ||
        cache->next_send < cache->base || cache->next_send - cache->base >= REFILL_SLOTS ||
        slot->state != 1U || slot->step != cache->next_send || cache->fragment >= SC_REFILL_FRAGMENTS) { return -1; }
    return wire_p2_compact_encode(out, WIRE_P2_COMPACT_MAX_BYTES, binding, (uint8_t)(WIRE_P2_COMPACT_FRAGMENT + cache->fragment),
                                  slot->step, slot->bytes + cache->fragment * REFILL_CHUNK, REFILL_CHUNK);
}

int refill_fragment_sent(MaterialRefill *cache)
{
    RefillSlot *slot = slot_for(cache, cache->next_send);
    if (cache->awaiting_credit || slot->state != 1U || slot->step != cache->next_send ||
        cache->fragment >= SC_REFILL_FRAGMENTS || cache->stock + cache->provisional >= REFILL_SLOTS) { return -1; }
    if (++cache->fragment == SC_REFILL_FRAGMENTS) {
        cache->fragment = 0U;
        slot->state = 2U;
        InventoryTrace_Event('H', slot->step);
        ++cache->next_send;
        ++cache->provisional;
    }
    return 0;
}

int refill_encode_query(MaterialRefill *cache, const uint8_t binding[32], uint8_t out[WIRE_P2_COMPACT_OVERHEAD])
{
    if (cache->awaiting_credit || cache->fragment || cache->query == UINT64_MAX ||
        wire_p2_compact_encode(out, WIRE_P2_COMPACT_OVERHEAD, binding, WIRE_P2_COMPACT_QUERY, cache->query + 1U, NULL, 0U) != 0) {
        return -1;
    }
    ++cache->query;
    cache->awaiting_credit = 1U;
    return 0;
}

int refill_credit(MaterialRefill *cache, const uint8_t binding[32], const uint8_t *data, size_t length)
{
    WireFrame decoded;
    uint64_t base = 0U;
    unsigned i, total = cache->stock + cache->provisional;
    if (!cache->awaiting_credit || total > REFILL_SLOTS || length != WIRE_P2_COMPACT_STATUS_BYTES ||
        wire_p2_compact_decode(&decoded, data, length, binding) != 0 ||
        decoded.tag != WIRE_P2_COMPACT_STATUS || decoded.step != cache->query || decoded.body_length != 12U) {
        return -1;
    }
    for (i = 0U; i < 8U; ++i) { base = (base << 8) | decoded.body[i]; }
    if (base != cache->base || base > cache->end || (uint64_t)total > cache->end - base) { return -1; }
    for (i = 0U; i < REFILL_SLOTS; ++i) {
        if (decoded.body[8U + i] != (i < total ? 0x8fU : 0U)) { return -1; }
    }
    for (i = 0U; i < GW_REFILL_CACHE_SLOTS; ++i) {
        if (cache->slots[i].state == 2U) {
            InventoryTrace_Event('R', cache->slots[i].step);
            memset(&cache->slots[i], 0, sizeof(cache->slots[i]));
        }
    }
    cache->stock = total;
    cache->provisional = 0U;
    cache->awaiting_credit = 0U;
    return 0;
}

int refill_consume(MaterialRefill *cache, uint64_t step)
{
    if (cache->awaiting_credit || step != cache->base || cache->stock == 0U || step >= cache->end) { return -1; }
    ++cache->base;
    --cache->stock;
    return 0;
}
