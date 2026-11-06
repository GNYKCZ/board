#include "session.h"
#include <string.h>
void session_stop(GatewaySession *session)
{
    volatile uint8_t *bytes = (volatile uint8_t *)session;
    size_t i;
    for (i = 0U; i < sizeof(*session); ++i) { bytes[i] = 0U; }
}
int session_load(GatewaySession *session, const char *run, const char *identity,
                 const char *epoch, uint64_t first_step)
{
    uint8_t context[32], minimal[32], binding[32];
    if (session == NULL || run == NULL || identity == NULL || epoch == NULL) { return -1; }
    if (session->active) { return -1; }
    if (first_step == UINT64_MAX || wire_context_digest(context, run, identity, epoch) != 0 ||
        wire_binding(minimal, context, 4U) != 0 ||
        wire_p2_compact_binding(binding, minimal) != 0) { return -1; }
    memcpy(session->binding, binding, sizeof(binding));
    session->first_step = first_step;
    session->active = 1U;
    return 0;
}

int session_configure(GatewaySession *session, const GatewaySessionConfig *config)
{
    unsigned i;
    if (session == NULL || config == NULL || session->active || config->random == NULL ||
        config->steps == 0U || config->steps > 1048576U || config->first_step >= UINT64_MAX ||
        config->steps > UINT64_MAX - config->first_step || config->output_limit_q32 <= 0 ||
        config->round_budget_ms == 0U || config->round_budget_ms >= 0x80000000UL ||
        config->startup_budget_ms == 0U || config->startup_budget_ms >= 0x80000000UL ||
        config->maintenance_budget_ms == 0U || config->maintenance_budget_ms >= 0x80000000UL ||
        memcmp(config->dealer_keys[0], config->dealer_keys[1], 32U) == 0) { return -1; }
    if (session_load(session, config->run, config->identity, config->epoch, config->first_step) != 0) { return -1; }
    for (i = 0U; i < 2U; ++i) {
        if (wire_context_digest_role(session->dealer_digests[i], config->run, config->identity, config->epoch, i) != 0) {
            session_stop(session); return -1;
        }
    }
    memcpy(session->dealer_keys, config->dealer_keys, sizeof(session->dealer_keys));
    memcpy(session->measurement_key, config->measurement_key, sizeof(session->measurement_key));
    session->end_step = config->first_step + config->steps;
    session->output_limit_q32 = config->output_limit_q32;
    session->round_budget_ms = config->round_budget_ms;
    session->startup_budget_ms = config->startup_budget_ms;
    session->maintenance_budget_ms = config->maintenance_budget_ms;
    session->random = config->random;
    session->random_context = config->random_context;
    return 0;
}
