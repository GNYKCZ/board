#ifndef SECURE_CONTROL_P2_CLIENT_H
#define SECURE_CONTROL_P2_CLIENT_H

#include "round_runtime.h"

#define P2_CLIENT_MAX_WRITE_BYTES 100U
#define P2_CLIENT_COMPACT_MAX_WRITE_BYTES WIRE_P2_COMPACT_MAX_BYTES
#define P2_CLIENT_STATUS_BYTES 41U
#ifndef P2_MATERIAL_SLOTS
#define P2_MATERIAL_SLOTS MATERIAL_SLOTS
#endif
#if P2_MATERIAL_SLOTS < 1U || P2_MATERIAL_SLOTS > MATERIAL_SLOTS
#error Invalid P2 material capacity
#endif

typedef struct {
    FieldElement correction[RUNTIME_CORRECTION_WORDS];
    uint8_t phase;
    uint8_t bitmap;
} P2ClientSlot;

typedef struct {
    RoundRuntime *runtime;
    P2ClientSlot slots[P2_MATERIAL_SLOTS];
    uint8_t binding[WIRE_DIGEST_BYTES];
    uint8_t key[32];
    FieldElement cached_measurement[SC_INPUT];
    FieldElement input[SC_INPUT];
    uint64_t base;
    uint64_t cached_step;
    uint64_t last_query;
#if IP570_SCHEDULE_REPLAY
    uint64_t material_accepted_step;
#endif
    uint8_t status[P2_CLIENT_STATUS_BYTES];
    uint8_t busy[WIRE_P2_RESULT_BYTES];
    uint8_t result[WIRE_P2_RESULT_BYTES];
    uint8_t active;
    uint8_t cached;
    uint8_t query_seen;
    uint8_t status_pending;
    uint8_t applied;
    uint8_t result_pending;
    uint8_t reading;
    uint8_t compact;
} P2Client;

/* Main-loop owner. Runtime, key and full seeded binding are provisioned by the session owner. */
int p2_client_init(P2Client *client, RoundRuntime *runtime, const uint8_t binding[WIRE_DIGEST_BYTES],
                   const uint8_t key[32]);
int p2_client_init_compact(P2Client *client, RoundRuntime *runtime, const uint8_t binding[WIRE_DIGEST_BYTES],
                           const uint8_t key[32]);
int p2_client_prepare_measurement(P2Client *client, uint64_t step);
/* A completed write. Returns 1 for a latched permit, 0 for material/credit, -1 for fault. */
int p2_client_receive(P2Client *client, const uint8_t *bytes, size_t length);
/* Call after both the permit and the peer prefix are ready. Produces the SPI suffix. */
int p2_client_apply_input(P2Client *client, uint8_t *tx, size_t capacity, size_t *written);
/* Call after the runtime has committed via both READY events. */
int p2_client_publish(P2Client *client);
/* Borrows an immutable prebuilt frame until the driver relinquishes DMA ownership.
 * Init/reuse requires DMA stopped. Abort leaves any borrowed frame bytes untouched. */
const uint8_t *p2_client_read_begin(P2Client *client, size_t *length);
/* Call only after the driver releases DMA ownership and knows the bus termination.
 * Returns 1 when a committed result advanced the step, 0 for status/busy, -1 for fault. */
int p2_client_read_end(P2Client *client, size_t transferred, int normal_end);
void p2_client_abort(P2Client *client);

#endif
