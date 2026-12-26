#ifndef WIFI_REPLAY_IDENTITY_H
#define WIFI_REPLAY_IDENTITY_H
#include "stm32f10x.h"
#include "replay_guard.h"
#if !IP570_SCHEDULE_REPLAY
#error Replay identity requires motor-disabled schedule replay
#endif
static void ReplayText(const char *p)
{
    while (*p) {
        while (!(USART1->SR & (1U<<7))) {}
        USART1->DR=(uint8_t)*p++;
    }
}
static void ReplayIdentity(const char *role,const char *state)
{
#if IP570_PEER_WIRED
    ReplayText("\nWHYB2 ");
#elif WIFI_TURN
    ReplayText("\nWTURNL1 ");
#elif WIFI_IRQ && WIFI_LATENCY_REPLAY
    ReplayText("\nWIRQL1 ");
#elif WIFI_IRQ
    ReplayText("\nWIRQ1 ");
#elif WIFI_COMPACT && WIFI_LATENCY_REPLAY
    ReplayText("\nWCOMPL1 ");
#elif WIFI_COMPACT
    ReplayText("\nWCOMP1 ");
#elif WIFI_BURST && WIFI_LATENCY_REPLAY
    ReplayText("\nWBURSTL1 ");
#elif WIFI_BURST
    ReplayText("\nWBURST1 ");
#elif WIFI_REFILL_WINDOW && WIFI_LATENCY_REPLAY
    ReplayText("\nWWINL1 ");
#elif WIFI_REFILL_WINDOW
    ReplayText("\nWWIN1 ");
#elif WIFI_PIPELINE && WIFI_LATENCY_REPLAY
    ReplayText("\nWFASTL1 ");
#elif WIFI_PIPELINE
    ReplayText("\nWFAST1 ");
#elif WIFI_LATENCY_REPLAY
    ReplayText("\nWLATENCY1 ");
#else
    ReplayText("\nWREPLAY1 ");
#endif
    ReplayText(role); ReplayText(" ");
    ReplayText(state); ReplayText("\n");
}
static int ReplayRecovery(uint8_t cmd,const char *role,unsigned locked,unsigned blocked,uint32_t now)
{
    static ReplayReset reset;
    if (replayResetCommand(&reset,cmd,!locked && !blocked,now,1000U))
        NVIC_SystemReset();
    if (cmd!=WR_HOLD && cmd!=WR_PREPARE) return 0;
    ReplayText("\nWR2 "); ReplayText(role);
    ReplayText(locked?" STARTED\n":blocked?" BLOCKED\n":" SAFE\n");
    return 1;
}
#endif
