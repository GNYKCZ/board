/* Last modified: 2026-11-07 15:27:04 UTC+8. */
#ifndef GATEWAY_HARDWARE_LINKS_H
#define GATEWAY_HARDWARE_LINKS_H
#include "gateway_link.h"
#include "session_wire.h"
int GatewayLinks_Configure(const uint8_t binding[32], uint64_t first,
                            const uint8_t fingerprints[2][32]);
const GatewayLinkDriver *GatewayLinks_Driver(void);
int GatewayLinks_TerminalBegin(uint64_t last, const uint8_t manifest[32], unsigned passed,
                                unsigned count, uint32_t error, uint32_t now);
int GatewayLinks_TerminalPoll(uint32_t now);
int GatewayLinks_Busy(void);
void GatewayLinks_SetBootEpoch(uint32_t boot_id);
uint64_t GatewayLinks_BootEpoch(void);
int GatewayLinks_ReadyToRun(void);
int GatewayLinks_StartupLost(void);
void GatewayLinks_CommitStartup(void);
void GatewayLinks_RequestStart(uint32_t now);
int GatewayLinks_SeedInitial(const uint8_t p2_state[INIT_STATE_BYTES], uint64_t nonce, uint32_t now);
#if THREE_BOARD_IP570_DRIVE
typedef struct {
    const char *event;
    unsigned stage, port, state, error;
} GatewayBootIssue;
GatewayBootIssue GatewayLinks_BootIssue(void);
GatewayBootIssue GatewayLinks_BootRetry(void);
GatewayBootIssue GatewayLinks_FirstReadyLoss(void);
unsigned GatewayLinks_BootStage(void);
/* Marks: seed queued, P2 LO echo, P2 HI echo, P1 prefix ACK, P2 ready. */
void GatewayLinks_InitialTiming(uint16_t ticks[5], uint16_t attempts[4], uint32_t *stage);
#endif
#endif
