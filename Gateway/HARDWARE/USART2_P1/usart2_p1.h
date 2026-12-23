#ifndef GATEWAY_UART2_H
#define GATEWAY_UART2_H

#include <stdint.h>

enum GatewayUartState { GW_UART_IDLE, GW_UART_ACTIVE, GW_UART_DONE };
enum GatewayUartError {
    GW_UART_OK, GW_UART_DMA, GW_UART_LINE, GW_UART_SHORT, GW_UART_EXTRA
};

/* Buffers remain owned by DMA until DONE, a fault, or Stop. */
int GatewayUart2_Init(void);
int GatewayUart2_Receive(uint8_t *data, uint16_t length);
int GatewayUart2_Send(const uint8_t *data, uint16_t length);
void GatewayUart2_Stop(void);
extern volatile enum GatewayUartState g_gateway_uart_rx, g_gateway_uart_tx;
extern volatile enum GatewayUartError g_gateway_uart_error;
extern volatile uint32_t g_gateway_uart_fault[4]; /* SR, DMA flags, RX/TX remaining */
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
extern volatile uint16_t g_gateway_uart_rx_received;
#endif
void GatewayUart2_RxIRQ(void);
void GatewayUart2_TxIRQ(void);
void GatewayUart2_USARTIRQ(void);

#endif
