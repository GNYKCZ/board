#include "material_pool.h"
#include "inventory_trace.h"
#include <string.h>

enum { SLOT_EMPTY, SLOT_VALID, SLOT_CLAIMED, SLOT_RELEASED };

static MaterialSlot *slot_for(MaterialPool *pool, uint64_t step)
{
    return &pool->slots[step % MATERIAL_POOL_SLOTS];
}

void material_abort(MaterialPool *pool)
{
    if (pool != NULL) {
#if LIVE52_INVENTORY_TRACE
        unsigned i;
        for (i = 0U; i < MATERIAL_POOL_SLOTS; ++i) {
            if (pool->slots[i].phase != SLOT_EMPTY) { InventoryTrace_Event('X', pool->slots[i].step); }
        }
#endif
        memset(pool, 0, sizeof(*pool));
    }
}

void material_init(MaterialPool *pool, const uint8_t binding[WIRE_DIGEST_BYTES], uint64_t step)
{
    material_abort(pool);
    if (pool == NULL || binding == NULL) { return; }
    memcpy(pool->binding, binding, sizeof(pool->binding));
    pool->next_step = step;
    pool->active = 1;
    InventoryTrace_Begin(step);
}

int material_stage(MaterialPool *pool, const uint8_t binding[WIRE_DIGEST_BYTES],
                   uint64_t step, const RuntimeCorrection *data)
{
    unsigned i;
    MaterialSlot *slot;
    if (pool == NULL || pool->active == 0U || binding == NULL || data == NULL ||
        memcmp(pool->binding, binding, sizeof(pool->binding)) != 0 ||
        step == UINT64_MAX || step < pool->next_step || step - pool->next_step >= MATERIAL_POOL_SLOTS) {
        return -1;
    }
    slot = slot_for(pool, step);
    if (slot->phase != SLOT_EMPTY) { return -1; }
    for (i = 0; i < SC_ROWS; ++i) {
        if (!field_is_canonical(&data->w[i])) { return -1; }
    }
    for (i = 0; i < SC_STATE; ++i) {
        if (!field_is_canonical(&data->masks[i][0]) ||
            !field_is_canonical(&data->masks[i][1])) { return -1; }
    }
    slot->data = *data;
    slot->step = step;
    slot->phase = SLOT_VALID;
    InventoryTrace_Event('A', step);
    return 0;
}

const RuntimeCorrection *material_claim(MaterialPool *pool, uint64_t step)
{
    MaterialSlot *slot;
    if (pool == NULL || pool->active == 0U || step != pool->next_step) { return NULL; }
    slot = slot_for(pool, step);
    if (slot->phase != SLOT_VALID || slot->step != step) { return NULL; }
    slot->phase = SLOT_CLAIMED;
    InventoryTrace_Event('C', step);
    return &slot->data;
}

int material_release(MaterialPool *pool, uint64_t step)
{
    MaterialSlot *slot;
    if (pool == NULL || pool->active == 0U || step != pool->next_step) { return -1; }
    slot = slot_for(pool, step);
    if (slot->phase != SLOT_CLAIMED || slot->step != step) { return -1; }
    memset(&slot->data, 0, sizeof(slot->data));
    slot->phase = SLOT_RELEASED;
    InventoryTrace_Event('E', step);
    return 0;
}

int material_advance(MaterialPool *pool, uint64_t step)
{
    MaterialSlot *slot;
    if (pool == NULL || pool->active == 0U || step == UINT64_MAX ||
        step != pool->next_step) { return -1; }
    slot = slot_for(pool, step);
    if (slot->phase != SLOT_RELEASED || slot->step != step) { return -1; }
    slot->phase = SLOT_EMPTY;
    InventoryTrace_Event('R', step);
    ++pool->next_step;
    return 0;
}

unsigned material_credit(const MaterialPool *pool)
{
    unsigned i, count = 0;
    if (pool == NULL || pool->active == 0U) { return 0; }
    for (i = 0; i < MATERIAL_POOL_SLOTS && i < UINT64_MAX - pool->next_step; ++i) {
        if (pool->slots[(pool->next_step + i) % MATERIAL_POOL_SLOTS].phase == SLOT_EMPTY) {
            ++count;
        }
    }
    return count;
}
