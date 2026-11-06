#ifndef GATEWAY_DEALER_TEST_H
#define GATEWAY_DEALER_TEST_H
#include <stdint.h>
typedef struct {
    uint32_t completed, failure, max_group_ms, total_ms, max_polls;
} DealerTestRecords;
extern volatile DealerTestRecords g_dealer_test;
int DealerTest_Init(uint32_t now);
int DealerTest_Poll(uint32_t now);
#endif
