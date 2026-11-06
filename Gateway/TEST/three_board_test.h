#ifndef GATEWAY_THREE_BOARD_TEST_H
#define GATEWAY_THREE_BOARD_TEST_H
#include <stdint.h>
int ThreeBoardTest_Prepare(uint32_t now);
int ThreeBoardTest_Start(uint32_t now);
int ThreeBoardTest_Poll(uint32_t now);
#endif
