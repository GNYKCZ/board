#ifndef CLIENT_REPLAY_H
#define CLIENT_REPLAY_H

#include "control_round.h"

#define CLIENT_REPLAY_STEPS 24U
#define CLIENT_REPLAY_PERIOD_MS 25U

enum ClientReplayError {
    REPLAY_OK, REPLAY_IDENTITY, REPLAY_MEASUREMENT, REPLAY_INPUT,
    REPLAY_RESULT, REPLAY_OUTPUT
};

int client_replay_init(ClientRound *round);
int client_replay_prepare(ClientRound *round);
int client_replay_vector(unsigned row, int32_t y_q16[2], int64_t *expected_q32);
/* The mock transport supplies reference frames. This is a public KAT only. */
int client_replay_step(ClientRound *round, unsigned row, uint32_t sample_ms, int64_t *output_q32);

#endif
