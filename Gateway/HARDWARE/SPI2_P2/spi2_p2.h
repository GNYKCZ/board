#ifndef GATEWAY_SPI2_P2_H
#define GATEWAY_SPI2_P2_H
#include <stdint.h>
#include "gateway_config.h"

#if GW_P2_READY_PIN_NUMBER == 8U
#define GW_P2_READY_PIN GPIO_Pin_8
#define GW_P2_READY_EXTI EXTI_Line8
#define GW_P2_READY_SOURCE GPIO_PinSource8
#define GW_P2_READY_IRQ EXTI9_5_IRQn
#elif GW_P2_READY_PIN_NUMBER == 0U
#define GW_P2_READY_PIN GPIO_Pin_0
#define GW_P2_READY_EXTI EXTI_Line0
#define GW_P2_READY_SOURCE GPIO_PinSource0
#define GW_P2_READY_IRQ EXTI0_IRQn
#else
#error G P2 READY supports PA8 or PA0 only
#endif
enum Spi2State { SPI2_IDLE, SPI2_WAIT_READY, SPI2_SELECTED, SPI2_ACTIVE, SPI2_DONE, SPI2_FAULT };
enum Spi2Error { SPI2_OK, SPI2_DMA_ERROR, SPI2_BUS_ERROR, SPI2_LENGTH_ERROR,
                 SPI2_READY_ERROR, SPI2_TIMEOUT };
typedef struct {
    volatile enum Spi2State state;
    volatile enum Spi2Error error;
    volatile uint32_t ready_fell;
    uint32_t started, budget, selected_us;
    uint16_t length, transferred;
    unsigned synchronized;
    unsigned needs_poll;
    uint32_t fault_sr, fault_dma_flags, fault_rx_remaining, fault_tx_remaining;
} Spi2Diagnostics;
extern volatile Spi2Diagnostics g_spi2_p2;
int SPI2P2_Init(void);
int SPI2P2_Start(const uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t now, uint32_t budget);
void SPI2P2_Poll(uint32_t now);
void SPI2P2_Stop(void);
void SPI2P2_RxIRQ(void);
void SPI2P2_TxIRQ(void);
void SPI2P2_ErrorIRQ(void);
void SPI2P2_ReadyIRQ(void);
#endif
