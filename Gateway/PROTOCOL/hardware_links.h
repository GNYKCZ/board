#ifndef GATEWAY_HARDWARE_LINKS_H
#define GATEWAY_HARDWARE_LINKS_H
#include "gateway_link.h"
int GatewayLinks_Configure(const uint8_t binding[32], uint64_t first,
                            const uint8_t fingerprints[2][32]);
const GatewayLinkDriver *GatewayLinks_Driver(void);
int GatewayLinks_TerminalBegin(uint64_t last, const uint8_t manifest[32], unsigned passed,
                                unsigned count, uint32_t error, uint32_t now);
int GatewayLinks_TerminalPoll(uint32_t now);
int GatewayLinks_Busy(void);
void GatewayLinks_SetBootEpoch(uint32_t boot_id);
int GatewayLinks_ReadyToRun(void);
int GatewayLinks_StartupLost(void);
void GatewayLinks_CommitStartup(void);
void GatewayLinks_RequestStart(uint32_t now);
#endif
