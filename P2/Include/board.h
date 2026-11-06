#ifndef BOARD_H
#define BOARD_H

#include "stm32f10x.h"
#include "board_config.h"

/* This phase prepares hardware only; no DMA channel or transfer is started. */
#define BOARD_ERROR_CLOCK        (1UL << 0)
#define BOARD_ERROR_REMAP        (1UL << 1)
#define BOARD_ERROR_GPIO         (1UL << 2)
#define BOARD_ERROR_SPI          (1UL << 3)
#define BOARD_ERROR_DMA          (1UL << 4)
#define BOARD_ERROR_CLIENT       (1UL << 5)
#define BOARD_ERROR_OLED         (1UL << 6)
#define BOARD_ERROR_SYSTICK      (1UL << 7)
#define BOARD_ERROR_FIELD        (1UL << 8)
#define BOARD_ERROR_WIRE         (1UL << 9)

typedef struct {
    uint32_t initialized;       /* 1 only after all readback checks pass */
    uint32_t errors;            /* BOARD_ERROR_* bit mask */
    uint32_t hclk_hz;
    uint32_t pclk1_hz;
    uint32_t pclk2_hz;
    uint32_t systick_ms;
    uint32_t fault;             /* exception number; 0 = no recorded fault */
    uint32_t assert_line;
    uint32_t assert_file;
    uint32_t oled_status;       /* 0 not attempted; 1 SPI writes completed (no ACK). */
    uint32_t field_self_test_errors; /* Zero on success. Check initialized as well. */
    uint32_t wire_self_test_errors; /* Bits 0..10 valid frames, 11..13 negative cases. */
} BoardDiagnostics;

extern volatile BoardDiagnostics g_board;
extern uint8_t g_spi_rx[BOARD_SPI_BUFFER_SIZE];
extern uint8_t g_spi_tx[BOARD_SPI_BUFFER_SIZE];
extern uint8_t g_client_rx[BOARD_CLIENT_RX_BUFFER_SIZE];
extern uint8_t g_client_tx[BOARD_DMA_BUFFER_SIZE];

uint32_t Board_Init(void);
uint32_t Board_CheckIdleConfiguration(void);
void Board_Fault(uint32_t exception);

#endif
