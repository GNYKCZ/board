#include "control_round.h"
#include "wire_identity.h"
#include <string.h>

static int fail(ClientRound *round, enum ClientFault reason)
{
    if (round->fault == CLIENT_OK) {
        round->fault = reason;
        round->active = 0U;
        round->prepared = 0U;
        memset(round->measurement_mask, 0, sizeof(round->measurement_mask));
        memset(round->output_share, 0, sizeof(round->output_share));
    }
    return -1;
}

void client_round_init(ClientRound *round, const uint8_t binding[32], uint64_t first)
{
    memset(round, 0, sizeof(*round));
    memcpy(round->binding, binding, sizeof(round->binding));
    round->step = first;
}

int client_encode_q16(double value, int32_t *encoded)
{
    double rounded;
    int64_t integer;
    if (encoded == NULL || !(value >= -32768.0 && value < 32768.0)) { return -1; }
    rounded = value * 65536.0 + 0.5;
    integer = (int64_t)rounded;
    if ((double)integer > rounded) { --integer; }
    if (integer > INT32_MAX) { return -1; }
    *encoded = (int32_t)integer;
    return 0;
}

int client_round_prepare(ClientRound *round, const uint8_t key[32])
{
    if (round->fault != CLIENT_OK) { return -1; }
    if (round->active || round->step == UINT64_MAX) { return fail(round, CLIENT_SEQUENCE); }
    if (!round->prepared) {
        if (wire_seeded_measurement_shares(round->measurement_mask, key, round->binding, round->step) != 0) {
            return fail(round, CLIENT_NUMERIC);
        }
        round->prepared = 1U;
    }
    return 0;
}

int client_round_begin(ClientRound *round, const int32_t y_q16[2],
                       uint32_t sample_ms, uint32_t budget_ms, ClientInputFrames *frames)
{
    FieldElement shares[2];
    size_t length;
    unsigned i;
    if (round->fault != CLIENT_OK) { return -1; }
    if (round->active || !round->prepared || budget_ms == 0U || budget_ms >= 0x80000000UL) {
        return fail(round, CLIENT_SEQUENCE);
    }
    for (i = 0U; i < 2U; ++i) {
        if (field_from_i64(&shares[i], y_q16[i]) != FIELD_OK ||
            field_sub(&shares[i], &shares[i], &round->measurement_mask[i]) != FIELD_OK) {
            return fail(round, CLIENT_NUMERIC);
        }
    }
    if (wire_encode(frames->p1, sizeof(frames->p1), &length, WIRE_CLIENT, WIRE_P1,
                    WIRE_INPUT, round->step, shares, 2U) != 0 || length != sizeof(frames->p1) ||
        wire_p2_compact_encode(frames->p2, sizeof(frames->p2), round->binding,
                               WIRE_P2_COMPACT_PERMIT, round->step, NULL, 0U) != 0) {
        return fail(round, CLIENT_FRAME);
    }
    memset(round->measurement_mask, 0, sizeof(round->measurement_mask));
    round->prepared = 0U;
    round->active = 1U;
    round->received = 0U;
    round->p2_reads = 0U;
    round->sample_ms = sample_ms;
    round->budget_ms = budget_ms;
    return 0;
}

int client_round_poll(ClientRound *round, uint32_t now_ms)
{
    if (round->fault != CLIENT_OK) { return -1; }
    if (round->active && now_ms - round->sample_ms >= round->budget_ms) {
        return fail(round, CLIENT_DEADLINE);
    }
    return 0;
}

int client_round_result(ClientRound *round, WireRole peer, const uint8_t *frame,
                        size_t length, int normal_end, uint32_t now_ms)
{
    WireFrame decoded;
    int status;
    unsigned index;
    if (client_round_poll(round, now_ms) != 0) { return -1; }
    if (!round->active || (peer != WIRE_P1 && peer != WIRE_P2)) {
        return fail(round, CLIENT_SEQUENCE);
    }
    index = peer == WIRE_P1 ? 0U : 1U;
    if (round->received & (1U << index)) { return fail(round, CLIENT_SEQUENCE); }
    if (!normal_end) { return fail(round, CLIENT_TRANSPORT); }
    if (peer == WIRE_P1) {
        if (length != CLIENT_P1_RESULT_BYTES ||
            wire_decode(&decoded, WIRE_P1, WIRE_CLIENT, frame, length) != 0 ||
            decoded.tag != WIRE_OUTPUT || decoded.step != round->step ||
            wire_decode_values(&decoded, WIRE_P1, WIRE_CLIENT, &round->output_share[0], 1U) != 0) {
            return fail(round, CLIENT_FRAME);
        }
    } else {
        status = wire_p2_compact_result_decode(&round->output_share[1], frame, length,
                                              round->binding, round->step);
        if (status < 0) { return fail(round, CLIENT_FRAME); }
        ++round->p2_reads;
        if (status == 0) {
            return round->p2_reads == 2U ? fail(round, CLIENT_BUSY_LIMIT) : 0;
        }
    }
    round->received |= (uint8_t)(1U << index);
    return 1;
}

int client_round_take(ClientRound *round, uint32_t now_ms, int64_t limit_q32, int64_t *output_q32)
{
    FieldElement value;
    int64_t centered;
    if (client_round_poll(round, now_ms) != 0) { return -1; }
    if (!round->active || round->received != 3U) { return 0; }
    if (limit_q32 <= 0 ||
        field_add(&value, &round->output_share[0], &round->output_share[1]) != FIELD_OK ||
        field_to_i64(&centered, &value) != FIELD_OK || centered < -limit_q32 || centered > limit_q32) {
        return fail(round, CLIENT_NUMERIC);
    }
    *output_q32 = centered;
    memset(round->output_share, 0, sizeof(round->output_share));
    round->active = 0U;
    ++round->step;
    return 1;
}
