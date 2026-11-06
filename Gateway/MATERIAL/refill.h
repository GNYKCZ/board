#ifndef GATEWAY_REFILL_H
#define GATEWAY_REFILL_H
#include "material_types.h"
#include "wire.h"

#define REFILL_SLOTS 4U
#define REFILL_BYTES 208U
#define REFILL_CHUNK 52U
typedef struct {
    uint64_t step;
    uint8_t bytes[REFILL_BYTES];
    uint8_t state; /* 0 free, 1 generated, 2 sent awaiting credit confirmation */
} RefillSlot;
typedef struct {
    RefillSlot slots[REFILL_SLOTS];
    uint64_t base, end, next_generate, next_send, query;
    unsigned stock, provisional, fragment, awaiting_credit;
} MaterialRefill;
void refill_init(MaterialRefill *cache, uint64_t first, uint64_t end);
unsigned refill_space(const MaterialRefill *cache);
int refill_store(MaterialRefill *cache, uint64_t step, const RuntimeCorrection *material);
int refill_encode_fragment(const MaterialRefill *cache, const uint8_t binding[32], uint8_t out[71]);
int refill_fragment_sent(MaterialRefill *cache);
int refill_encode_query(MaterialRefill *cache, const uint8_t binding[32], uint8_t out[19]);
int refill_credit(MaterialRefill *cache, const uint8_t binding[32], const uint8_t *data, size_t length);
int refill_consume(MaterialRefill *cache, uint64_t step);
#endif
