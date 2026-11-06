#ifndef THREE_CLIENT_H
#define THREE_CLIENT_H

#include "client_replay.h"

typedef struct {
    uint32_t completed, failure, link_error, address_retries, max_round_ms;
    uint32_t i2c_hz, credit_queries, replenished, min_stock, max_client_ready_ms;
    uint32_t ready_completed;
    uint16_t result_ms[CLIENT_REPLAY_STEPS], client_ready_ms[CLIENT_REPLAY_STEPS];
    int64_t output_q32[CLIENT_REPLAY_STEPS];
} ThreeClientRecords;

/* Bounded, foreground functional acceptance using the public fixture. */
int three_client_run(const volatile uint32_t *ticks, volatile ThreeClientRecords *records, uint32_t i2c_hz);
void three_client_export(const volatile ThreeClientRecords *records, void (*send)(const char *));

#endif
