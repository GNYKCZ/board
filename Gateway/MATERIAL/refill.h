#ifndef GATEWAY_REFILL_H
#define GATEWAY_REFILL_H
#include "material_types.h"
#include "wire.h"

#define REFILL_SLOTS 4U /* Peer window and status frame width. */
#ifndef GW_REFILL_CACHE_SLOTS
#define GW_REFILL_CACHE_SLOTS REFILL_SLOTS
#endif
#if GW_REFILL_CACHE_SLOTS < 1U || GW_REFILL_CACHE_SLOTS > REFILL_SLOTS
#error Invalid gateway refill cache capacity
#endif
#define REFILL_BYTES (SC_CORRECTION_WORDS * FIELD_BYTES)
#define REFILL_CHUNK WIRE_P2_COMPACT_CHUNK_BYTES
typedef struct {
    uint64_t step;
    uint8_t bytes[REFILL_BYTES];
    uint8_t state; /* 0 free, 1 generated, 2 sent awaiting credit confirmation */
} RefillSlot;
typedef struct {
    RefillSlot slots[GW_REFILL_CACHE_SLOTS];
    uint64_t base, end, next_generate, next_send, query;
    unsigned stock, provisional, fragment, awaiting_credit;
} MaterialRefill;
void refill_init(MaterialRefill *cache, uint64_t first, uint64_t end);
unsigned refill_space(const MaterialRefill *cache);
int refill_store(MaterialRefill *cache, uint64_t step, const RuntimeCorrection *material);
int refill_encode_fragment(const MaterialRefill *cache, const uint8_t binding[32], uint8_t out[WIRE_P2_COMPACT_MAX_BYTES]);
int refill_fragment_sent(MaterialRefill *cache);
int refill_encode_query(MaterialRefill *cache, const uint8_t binding[32], uint8_t out[WIRE_P2_COMPACT_OVERHEAD]);
int refill_credit(MaterialRefill *cache, const uint8_t binding[32], const uint8_t *data, size_t length);
int refill_consume(MaterialRefill *cache, uint64_t step);
#endif
