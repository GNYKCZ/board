#ifndef TWO_BOARD_TEST_H
#define TWO_BOARD_TEST_H
#ifndef BOARD_TWO_BOARD_TEST
#define BOARD_TWO_BOARD_TEST 0
#endif
typedef struct {
    unsigned phase, row, failure, frames, max_round_ms, overruns;
} TwoBoardTestDiagnostics;
extern volatile TwoBoardTestDiagnostics g_two_board_test;
void TwoBoardTest_Init(void);
void TwoBoardTest_Poll(void);
#endif
