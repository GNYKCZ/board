#ifndef OLED_H
#define OLED_H
#include "board.h"
#include "oled_graphics.h"

#define OLED_STATUS_NOT_RUN 0U
#define OLED_STATUS_WRITTEN 1U /* SPI has no readback/ACK; this is not panel detection. */

extern uint8_t g_oled_frame[OLED_PAGES][OLED_WIDTH];
void OLED_ShowBootRole(void);
/* 0 INIT, 1 WAIT phase, 5 RUN completed count; 2/3/4 DONE/PASS/FAIL. */
void OLED_RequestStatus(unsigned status, unsigned code);
void OLED_StatusPoll(void);
void OLED_ShowTestStatus(unsigned status, unsigned failure);
#endif
