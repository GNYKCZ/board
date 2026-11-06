#ifndef BOARD_TRANSPORT_H
#define BOARD_TRANSPORT_H
#include "board.h"

enum { TRANSPORT_IDLE, TRANSPORT_ARMED, TRANSPORT_ACTIVE, TRANSPORT_DONE, TRANSPORT_FAULT };
enum { TRANSPORT_SPI, TRANSPORT_CLIENT_RX, TRANSPORT_CLIENT_TX, TRANSPORT_LANES };
enum { TRANSPORT_ERROR_DMA = 1, TRANSPORT_ERROR_LENGTH, TRANSPORT_ERROR_BUS,
       TRANSPORT_ERROR_TIMEOUT, TRANSPORT_ERROR_ORDER };

typedef struct {
    volatile uint32_t state;
    volatile uint32_t error;
    volatile uint32_t transferred;
    uint32_t started_ms;
    uint32_t timeout_ms;
    uint16_t expected;
} TransportLane;

extern volatile TransportLane g_transport[TRANSPORT_LANES];
/* Init after Board_CheckIdleConfiguration; all arm/release/poll calls belong to main loop.
 * Buffers are the board's static g_* arrays, owned until DONE/FAULT and release.
 * SPI uses exact pre-agreed length and simultaneous DMA RX/TX, dummy bytes included.
 * BOARD_GATEWAY_LINK builds own SPI1 only. Legacy ClientReceive/Send reject calls;
 * USART2/SPI2 belong to GatewayUart2_* and PeerSPI2_* respectively.
 * Legacy builds retain USART1 / I2C1 for historical host regression only.
 * Timeouts include waiting for the peer, are <2^31 ms and are checked by Poll. */
void Transport_Init(void);
int Transport_SPI_Arm(uint16_t length, uint32_t timeout_ms);
int Transport_ClientReceive(uint16_t length, uint32_t timeout_ms);
int Transport_ClientSend(uint16_t length, uint32_t timeout_ms);
int Transport_Release(unsigned lane);
void Transport_Poll(void);
void Transport_Stop(void);
int Transport_Quiescent(void);
void Transport_DMA_IRQHandler(unsigned channel);
void Transport_SPI_IRQHandler(void);
void Transport_CS_IRQHandler(void);
void Transport_Ready_IRQHandler(void);
void Transport_USART_IRQHandler(void);
void Transport_I2C_Event_IRQHandler(void);
void Transport_I2C_Error_IRQHandler(void);
#endif
