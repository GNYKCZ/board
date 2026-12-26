#ifndef WIFI_REPLAY_GUARD_H
#define WIFI_REPLAY_GUARD_H
#if !WIFI_REPLAY_WIZARD || !IP570_SCHEDULE_REPLAY
#error Only the motor-disabled seven-port replay uses the recovery protocol
#endif
#include <stdint.h>

/* Dedicated USART1 opcodes. Never send these over a business link.
 * Reset requires two consecutive commands and an independent local check. */
enum { WR_HOLD=0xe0, WR_RESET=0xe1, WR_ARM=0xe2, WR_RENEW=0xe3, WR_PREPARE=0xe4 };
typedef struct { uint8_t prepared; uint32_t at; } ReplayReset;
static int replayResetCommand(ReplayReset *r, unsigned cmd, unsigned allowed,
                              uint32_t now, uint32_t window)
{
    unsigned reset=cmd==WR_RESET && allowed && r->prepared && now-r->at<window;
    r->prepared=(uint8_t)(allowed && cmd==WR_PREPARE);
    r->at=now;
    return reset;
}

#if defined(REPLAY_M_GUARD)
/* M owns the only transition from waiting to executing. Acquire once, then
 * renew while all links are healthy. A lost PC cannot leave PA5 armed. */
typedef struct {
    uint32_t renewed, lastG;
    uint8_t armed, accepted, seenG;
} ReplayGate;
static int replayLease(ReplayGate *g, uint32_t now)
{
    if (now-g->lastG>=20U) g->seenG=0; /* 400 ms without MR_ARMED */
    if (!g->seenG || now-g->renewed>=75U) g->armed=0; /* 1.5 s without PC */
    return g->armed && !g->accepted;
}
static const char *replayGateCommand(ReplayGate *g,unsigned cmd,uint32_t now,
                                     unsigned ready,unsigned released)
{
    if (g->accepted) return "\nWR2 M STARTED\n";
    replayLease(g,now);
    if (cmd==WR_HOLD || cmd==WR_PREPARE) {
        g->armed=0;
        return "\nWR2 M SAFE\n";
    }
    if (!ready || !g->seenG) g->armed=0;
    else if (cmd==WR_ARM && released) g->armed=1;
    if (!g->armed) return "\nWR2 M WAIT\n";
    g->renewed=now;
    return "\nWR2 M ARMED\n";
}
#endif
#endif
