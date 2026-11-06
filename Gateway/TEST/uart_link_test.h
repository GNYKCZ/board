#ifndef GATEWAY_UART_LINK_TEST_H
#define GATEWAY_UART_LINK_TEST_H
#include <stdint.h>
void UartLinkTest_Init(uint32_t now);
int UartLinkTest_Poll(uint32_t now);
unsigned UartLinkTest_Completed(void);
#endif
