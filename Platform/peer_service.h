#ifndef PEER_SERVICE_H
#define PEER_SERVICE_H
#include <stdint.h>
#include "control_dimensions.h"
typedef struct {
    unsigned phase, row, failure, frames, input_pending, bound, terminal;
    unsigned max_round_ms, uart_phase, gateway_phase;
    unsigned boot_state, boot_error;
    unsigned ahead_prefix_hits;
    unsigned prefix_before_input, prefix_after_input;
} PeerServiceDiagnostics;
#if IP570_SCHEDULE_REPLAY
enum PeerScheduleEvent {
    PEER_SCHEDULE_MATERIAL, PEER_SCHEDULE_STATE, PEER_SCHEDULE_INPUT,
    PEER_SCHEDULE_MATRIX, PEER_SCHEDULE_PREFIX_BEGIN, PEER_SCHEDULE_PREFIX_END,
    PEER_SCHEDULE_MATERIAL_ACCEPTED,
    PEER_SCHEDULE_EVENT_COUNT
};
#define PEER_SCHEDULE_ROWS 24U
typedef struct {
    uint16_t row, flags;
    uint32_t tick[PEER_SCHEDULE_EVENT_COUNT];
} PeerScheduleRow;
typedef struct {
    uint16_t mode, completed;
    uint16_t cache_hits, before_input, after_input, failure;
    PeerScheduleRow trace[PEER_SCHEDULE_ROWS];
} PeerScheduleExport;
extern PeerScheduleExport g_peer_schedule;
#endif
extern volatile PeerServiceDiagnostics g_peer_service;
void PeerService_Init(void);
int PeerService_Poll(void);
#endif
