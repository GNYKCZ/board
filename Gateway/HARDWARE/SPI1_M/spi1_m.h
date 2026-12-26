#ifndef GATEWAY_SPI1_M_H
#define GATEWAY_SPI1_M_H
#include <stdint.h>
typedef struct {
    uint32_t error, transactions, received, dma_flags, spi_status, max_rearm_us;
    uint32_t idle_cs_edges, cs_fault_kind, cs_rx_left;
} GmDiagnostics;
extern volatile GmDiagnostics g_gm;
int GmInit(void);
void GmStop(void);
#if LIVE52_GUARD
void GmFreeze(unsigned reason, unsigned phase, unsigned row);
#endif
int GmTake(uint8_t frame[64]);
int GmReply(const uint8_t frame[64], int result_ready);
void GmCSIRQ(void);
void GmDmaIRQ(void);
void GmErrorIRQ(void);
#endif
