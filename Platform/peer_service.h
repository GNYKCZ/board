#ifndef PEER_SERVICE_H
#define PEER_SERVICE_H
typedef struct {
    unsigned phase, row, failure, frames, input_pending, bound, terminal;
    unsigned max_round_ms, uart_phase, gateway_phase;
    unsigned boot_state, boot_error;
    unsigned ahead_prefix_hits;
} PeerServiceDiagnostics;
extern volatile PeerServiceDiagnostics g_peer_service;
void PeerService_Init(void);
int PeerService_Poll(void);
#endif
