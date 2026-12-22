/* This standalone 25 ms fixture contains frozen, full-width wire images. */
#include "public_replay.h"
#if !LIVE52_COMPACT
#include "wire_identity.h"
#include "session.h"
#include <string.h>

typedef struct {
    int32_t y_q16[2];
    int64_t output_q32;
    uint8_t p1_input[CLIENT_P1_INPUT_BYTES];
    uint8_t p2_permit[WIRE_P2_COMPACT_OVERHEAD];
    uint8_t p1_result[CLIENT_P1_RESULT_BYTES];
    uint8_t p2_busy[WIRE_P2_COMPACT_RESULT_BYTES];
    uint8_t p2_result[WIRE_P2_COMPACT_RESULT_BYTES];
} ReplayRow;

#include "client_fixture.inc"

int client_replay_init(ClientRound *round)
{
    GatewaySession session = {0};
    if (session_load(&session, replay_run, replay_session, replay_epoch, replay_first) != 0 ||
        memcmp(session.binding, replay_binding, sizeof(session.binding)) != 0) {
        session_stop(&session);
        return REPLAY_IDENTITY;
    }
    client_round_init(round, session.binding, session.first_step);
    session_stop(&session);
    return REPLAY_OK;
}

int client_replay_prepare(ClientRound *round)
{
    return client_round_prepare(round, replay_key) == 0 ? REPLAY_OK : REPLAY_INPUT;
}

int client_replay_vector(unsigned row, int32_t y_q16[2], int64_t *expected_q32)
{
    if (row >= CLIENT_REPLAY_STEPS) { return -1; }
    memcpy(y_q16, replay_rows[row].y_q16, sizeof(replay_rows[row].y_q16));
    *expected_q32 = replay_rows[row].output_q32;
    return 0;
}

int client_replay_step(ClientRound *round, unsigned row, uint32_t sample_ms, int64_t *output_q32)
{
    const ReplayRow *kat;
    ClientInputFrames frames;
    int32_t encoded[2];
    int64_t output;
    unsigned i;
    if (row >= CLIENT_REPLAY_STEPS || round->step != replay_first + row) { return REPLAY_INPUT; }
    kat = &replay_rows[row];
    for (i = 0U; i < 2U; ++i) {
        if (client_encode_q16(kat->y_q16[i] / 65536.0, &encoded[i]) != 0 ||
            encoded[i] != kat->y_q16[i]) { return REPLAY_MEASUREMENT; }
    }
    if (client_round_begin(round, encoded, sample_ms, CLIENT_REPLAY_PERIOD_MS, &frames) != 0 ||
        memcmp(frames.p1, kat->p1_input, sizeof(frames.p1)) != 0 ||
        memcmp(frames.p2, kat->p2_permit, sizeof(frames.p2)) != 0) {
        return REPLAY_INPUT;
    }
    if ((row & 1U) == 0U) {
        if (client_round_result(round, WIRE_P2, kat->p2_busy, sizeof(kat->p2_busy), 1, sample_ms) != 0 ||
            client_round_result(round, WIRE_P1, kat->p1_result, sizeof(kat->p1_result), 1, sample_ms) != 1 ||
            client_round_take(round, sample_ms, replay_limit_q32, &output) != 0 ||
            client_round_result(round, WIRE_P2, kat->p2_result, sizeof(kat->p2_result), 1, sample_ms) != 1) {
            return REPLAY_RESULT;
        }
    } else {
        if (client_round_result(round, WIRE_P2, kat->p2_result, sizeof(kat->p2_result), 1, sample_ms) != 1 ||
            client_round_take(round, sample_ms, replay_limit_q32, &output) != 0 ||
            client_round_result(round, WIRE_P1, kat->p1_result, sizeof(kat->p1_result), 1, sample_ms) != 1) {
            return REPLAY_RESULT;
        }
    }
    if (client_round_take(round, sample_ms, replay_limit_q32, &output) != 1 ||
        output != kat->output_q32 ||
        client_round_take(round, sample_ms, replay_limit_q32, &output) != 0) {
        return REPLAY_OUTPUT;
    }
    *output_q32 = output;
    return REPLAY_OK;
}
#endif
