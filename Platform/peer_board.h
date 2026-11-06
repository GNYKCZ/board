#ifndef PEER_BOARD_H
#define PEER_BOARD_H
#include "board.h"
uint32_t PeerBoard_Init(void);
uint32_t PeerBoard_CheckIdle(void);
uint16_t PeerBoard_Microseconds(void);
/* Exception path: quiesce clocked links without invoking the business owner. */
void PeerBoard_StopHardware(void);
#endif
