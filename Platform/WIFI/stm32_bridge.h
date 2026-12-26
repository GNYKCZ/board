#ifndef IP570_STM32_BRIDGE_H
#define IP570_STM32_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

enum BridgeBoard { BRIDGE_G, BRIDGE_P1, BRIDGE_P2 };
enum BridgeState { BRIDGE_IDLE, BRIDGE_BUSY, BRIDGE_DONE, BRIDGE_FAULT };

/* Call after the board clock has reached 72 MHz, with APB1 divided by two. */
int BridgeSPI_Init(enum BridgeBoard board);
/* Both buffers remain owned by DMA until Poll reports DONE or FAULT. */
int BridgeSPI_Start(const uint8_t *tx, uint8_t *rx, size_t length, uint16_t now, uint16_t timeout_us);
enum BridgeState BridgeSPI_Poll(uint16_t now);
void BridgeSPI_Stop(void);
#if WIFI_PIPELINE
#if WIFI_IRQ
int BridgeSPI_Arm(const uint8_t *tx,uint8_t *rx,size_t length,uint16_t timeout);
void TIM2_IRQHandler(void);
#endif
void BridgeSPI_DmaIRQ(void);
void BridgeSPI_ReadyIRQ(void);
#endif

#endif
