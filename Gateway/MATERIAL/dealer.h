#ifndef CLIENT_DEALER_H
#define CLIENT_DEALER_H

#include "material_types.h"
#include "wire_identity.h"
#include <stddef.h>

/* Supply stream 4's SC_TRUNC_MASK_BYTES bytes for the reserved step, or fail. Never reuse a step. */
typedef int (*DealerRandom)(void *context, uint8_t *out, size_t length);
typedef struct { const uint8_t *key, *digest; } DealerSeed;

typedef struct {
    WireSeedStream stream[2];
    RuntimeCorrection correction;
    FieldElement u[SC_ROWS * SC_INNER], v[SC_INNER], pair;
    DealerRandom random;
    void *random_context;
    unsigned position, retry;
    uint8_t phase, multiply;
} ClientDealer;

/* Initially zero the job. The owner assigns unique session/step pairs and trusted randomness. */
int client_dealer_begin(ClientDealer *job, const DealerSeed seeds[2],
                        uint64_t step, DealerRandom random, void *context);
/* Bounded slice: <=one candidate block plus one 6-product row; final slice reads 64B. */
int client_dealer_poll(ClientDealer *job);
int client_dealer_take(ClientDealer *job, RuntimeCorrection *out);
/* Borrowed until clear/take. Only available after a complete successful group. */
const RuntimeCorrection *client_dealer_peek(const ClientDealer *job);
void client_dealer_clear(ClientDealer *job);
#endif
