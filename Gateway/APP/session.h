#ifndef GATEWAY_SESSION_H
#define GATEWAY_SESSION_H
#include "wire_identity.h"
#include "dealer.h"
typedef struct {
    const char *run, *identity, *epoch;
    uint64_t first_step, steps;
    int64_t output_limit_q32;
    uint32_t round_budget_ms, startup_budget_ms, maintenance_budget_ms;
    uint8_t dealer_keys[2][32], measurement_key[32];
    DealerRandom random;
    void *random_context;
} GatewaySessionConfig;
typedef struct {
    uint8_t binding[WIRE_DIGEST_BYTES];
    uint64_t first_step;
    unsigned active;
    uint8_t dealer_keys[2][32], dealer_digests[2][32], measurement_key[32];
    uint64_t end_step;
    int64_t output_limit_q32;
    uint32_t round_budget_ms, startup_budget_ms, maintenance_budget_ms;
    DealerRandom random;
    void *random_context;
} GatewaySession;
int session_load(GatewaySession *session, const char *run, const char *identity,
                 const char *epoch, uint64_t first_step);
void session_stop(GatewaySession *session);
int session_configure(GatewaySession *session, const GatewaySessionConfig *config);
#endif
