#ifndef CLIENT_ROUND_H
#define CLIENT_ROUND_H

#include "wire.h"

#define CLIENT_P1_INPUT_BYTES (WIRE_HEADER_BYTES + 2U * FIELD_BYTES)
#define CLIENT_P1_RESULT_BYTES (WIRE_HEADER_BYTES + FIELD_BYTES)

enum ClientFault {
    CLIENT_OK, CLIENT_SEQUENCE, CLIENT_DEADLINE, CLIENT_FRAME,
    CLIENT_TRANSPORT, CLIENT_BUSY_LIMIT, CLIENT_NUMERIC
};

typedef struct {
    uint64_t step;
    uint32_t sample_ms;
    uint32_t budget_ms;
    FieldElement measurement_mask[2];
    FieldElement output_share[2];
    uint8_t binding[32];
    uint8_t prepared, active, received, p2_reads;
    enum ClientFault fault;
} ClientRound;

typedef struct {
    uint8_t p1[CLIENT_P1_INPUT_BYTES];
    uint8_t p2[WIRE_P2_COMPACT_OVERHEAD];
} ClientInputFrames;

/* Trusted session owner supplies the verified full compact binding. */
void client_round_init(ClientRound *round, const uint8_t binding[32], uint64_t first);
int client_round_prepare(ClientRound *round, const uint8_t key[32]);
int client_encode_q16(double value, int32_t *encoded);
int client_round_begin(ClientRound *round, const int32_t y_q16[2],
                       uint32_t sample_ms, uint32_t budget_ms, ClientInputFrames *frames);
int client_round_poll(ClientRound *round, uint32_t now_ms);
/* Caller supplies the current session's link and the driver's normal-end fact. */
int client_round_result(ClientRound *round, WireRole peer, const uint8_t *frame,
                        size_t length, int normal_end, uint32_t now_ms);
/* 1: one-shot output, 0: still waiting, -1: terminal fault. */
int client_round_take(ClientRound *round, uint32_t now_ms, int64_t limit_q32, int64_t *output_q32);

#endif
