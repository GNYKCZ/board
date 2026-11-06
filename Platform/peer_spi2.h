#ifndef PEER_SPI2_H
#define PEER_SPI2_H
#include <stdint.h>
#include "session_wire.h"
#include <stddef.h>
enum PeerSpi2State { PEER_SPI2_IDLE, PEER_SPI2_ARMED, PEER_SPI2_ACTIVE, PEER_SPI2_DONE, PEER_SPI2_FAULT };
enum PeerSpi2Error { PEER_SPI2_OK, PEER_SPI2_ORDER, PEER_SPI2_LENGTH, PEER_SPI2_DMA, PEER_SPI2_BUS };
typedef struct {
    volatile enum PeerSpi2State state;
    volatile unsigned error, received, transmitting, expected;
    volatile uint32_t status, dma_flags;
} PeerSpi2Diagnostics;
extern volatile PeerSpi2Diagnostics g_peer_spi2;
int PeerSPI2_Init(void);
int PeerSPI2_Receive(void);
int PeerSPI2_Listen(const uint8_t reply[BOOT_BYTES]);
int PeerSPI2_Send(const uint8_t *bytes, size_t length);
const uint8_t *PeerSPI2_Data(void);
int PeerSPI2_Release(void);
void PeerSPI2_Stop(void);
void PeerSPI2_CSIRQ(void);
void PeerSPI2_RxIRQ(void);
void PeerSPI2_TxIRQ(void);
void PeerSPI2_ErrorIRQ(void);
#endif
