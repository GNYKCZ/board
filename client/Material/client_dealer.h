#ifndef CLIENT_DEALER_H
#define CLIENT_DEALER_H

#include "material_pool.h"
#include <stddef.h>

/* Fill the entire buffer with fresh uniform bytes or return failure. */
typedef int (*DealerRandom)(void *context, uint8_t *out, size_t length);
typedef struct { const uint8_t *key, *digest; } DealerSeed;

typedef struct {
    WireSeedStream stream[2];
    RuntimeCorrection correction;
    FieldElement v[SC_INNER], pair;
    DealerRandom random;
    void *random_context;
    unsigned position, retry;
    uint8_t phase, multiply;
} ClientDealer;

/* Initially zero the job. The owner assigns unique session/step pairs and trusted randomness. */
int client_dealer_begin(ClientDealer *job, const DealerSeed seeds[2],
                        uint64_t step, DealerRandom random, void *context);
/* At most one candidate HMAC or field multiply per call. Accepted masks also draw bytes. */
int client_dealer_poll(ClientDealer *job);
int client_dealer_take(ClientDealer *job, RuntimeCorrection *out);
void client_dealer_clear(ClientDealer *job);
#endif
