/* Last modified: 2026-11-08 12:21:33 UTC+8. */
#ifndef GATEWAY_THREE_BOARD_TEST_H
#define GATEWAY_THREE_BOARD_TEST_H
#include <stdint.h>
void ThreeBoardTest_Cancel(void);
int ThreeBoardTest_Prepare(uint32_t now);
int ThreeBoardTest_Start(uint32_t now);
unsigned ThreeBoardTest_RandomBytes(void);
#if THREE_BOARD_IP570_STATE3
#if !LIVE52_RECEIPT
int ThreeBoardTest_DriveThirdCorrection(unsigned index, int64_t requested_q32,
                                       int32_t delta_q16, int32_t applied_q16, int32_t *r_delta_q16);
#endif
#else
int ThreeBoardTest_Poll(uint32_t now);
int ThreeBoardTest_CheckOutput(unsigned index, int64_t actual);
int ThreeBoardTest_CheckMeasurementOutput(unsigned index, const int32_t y[2], int64_t actual);
int ThreeBoardTest_SetInitialState(const int32_t state[4]);
int ThreeBoardTest_ApplyDriveCorrection(int32_t delta_q16, int32_t applied_q16, int32_t *r_delta_q16);
void ThreeBoardTest_EstimatedVelocity(const int32_t y[2], int32_t velocity[2]);
#endif
#endif
